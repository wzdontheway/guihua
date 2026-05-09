/*
 * vision_grasp_ros2.cpp
 *
 * ROS2 集成的视觉抓取控制节点：
 *   - 订阅 /vision/target_left (左臂目标位姿)
 *   - 订阅 /vision/target_right (右臂目标位姿)
 *   - 执行双臂协同运动 + 导纳力控
 *
 * 完整流程:
 *   1. 接收视觉检测结果 (相机坐标系)
 *   2. 手眼坐标变换 (cam → base)
 *   3. 双臂碰撞检测 (如果目标会导致碰撞则报警)
 *   4. 速度自适应 APPROACH → INSERT → FORCE_CONTROL
 *   5. 撤回初始位置
 *
 * ROS2 参数:
 *   /vision_grasp_ros2/robot_ip
 *   /vision_grasp_ros2/local_ip
 *   /vision_grasp_ros2/grasp_height_offset   (抓取高度偏移, mm)
 *   /vision_grasp_ros2/enable_collision_check  (启用碰撞检测)
 *   /vision_grasp_ros2/enable_force_control    (启用导纳力控)
 *
 * 话题:
 *   订阅: /vision/target_left    (左臂目标 PoseArray)
 *         /vision/target_right   (右臂目标 PoseArray)
 *         /camera/color/image_raw (调试用)
 *
 * 启动:
 *   ros2 run kargo_ws vision_grasp_ros2
 *   或 launch 文件
 */

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <std_msgs/msg/string.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <mutex>
#include <atomic>
#include <vector>
#include <cmath>

#include "src/include/JAKAZuRobot.h"
#include "SJTU-CARGO.h"
#include "src/vision/handeye_transform.hpp"
#include "src/vision/vision_module.hpp"
#include "src/planning/speed_adaptive.hpp"
#include "src/planning/motion_planner.hpp"
#include "src/control/force_controller.hpp"
#include "src/control/edg_interface.hpp"
#include "src/utils/robot_utils.hpp"

#define rad2deg(x) ((x) * 180.0 / M_PI)
#define deg2rad(x) ((x) * M_PI / 180.0)

namespace {
    volatile std::sig_atomic_t g_stop = 0;
    std::atomic<int> g_phase(0);
    std::atomic<int> g_step(0);
    std::mutex g_robot_mtx;
}

void handle_sigint(int) { g_stop = 1; }

// ==================== ROS2 节点 ====================
class VisionGraspRos2 : public rclcpp::Node {
public:
    VisionGraspRos2()
        : Node("vision_grasp_ros2_node"),
          grasp_height_offset_(80.0),  // mm, 预抓取高度
          enable_collision_check_(true),
          enable_force_control_(true),
          target_received_(false),
          vision_ready_(false) {

        // -------------------- 参数 --------------------
        this->declare_parameter("robot_ip", "192.168.16.132");
        this->declare_parameter("local_ip", "192.168.16.107");
        this->declare_parameter("grasp_height_offset", 80.0);
        this->declare_parameter("enable_collision_check", true);
        this->declare_parameter("enable_force_control", true);
        this->declare_parameter("ext_id", 0);

        this->get_parameter("robot_ip", robot_ip_);
        this->get_parameter("local_ip", local_ip_);
        this->get_parameter("grasp_height_offset", grasp_height_offset_);
        this->get_parameter("enable_collision_check", enable_collision_check_);
        this->get_parameter("enable_force_control", enable_force_control_);
        this->get_parameter("ext_id", ext_id_);

        RCLCPP_INFO(this->get_logger(), "============================================================");
        RCLCPP_INFO(this->get_logger(), " Vision Grasp ROS2 Node");
        RCLCPP_INFO(this->get_logger(), " Robot IP: %s | Local IP: %s", robot_ip_.c_str(), local_ip_.c_str());
        RCLCPP_INFO(this->get_logger(), " Grasp height offset: %.1f mm", grasp_height_offset_);
        RCLCPP_INFO(this->get_logger(), " Collision check: %s",
                    enable_collision_check_ ? "ON" : "OFF");
        RCLCPP_INFO(this->get_logger(), " Force control: %s",
                    enable_force_control_ ? "ON" : "OFF");
        RCLCPP_INFO(this->get_logger(), "============================================================");

        // -------------------- 订阅 --------------------
        target_left_sub_ = this->create_subscription<geometry_msgs::msg::PoseArray>(
            "/vision/target_left", 10,
            std::bind(&VisionGraspRos2::targetLeftCallback, this, std::placeholders::_1));

        target_right_sub_ = this->create_subscription<geometry_msgs::msg::PoseArray>(
            "/vision/target_right", 10,
            std::bind(&VisionGraspRos2::targetRightCallback, this, std::placeholders::_1));

        // -------------------- 初始化 --------------------
        initRobot();
        initModules();

        // -------------------- 定时器 --------------------
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(100),
            std::bind(&VisionGraspRos2::timerCallback, this));
    }

    ~VisionGraspRos2() {
        if (robot_.login_in(robot_ip_.c_str()) == ERR_SUCC) {
            robot_.login_out();
        }
    }

private:
    // ==================== 初始化 ====================
    void initRobot() {
        RCLCPP_INFO(this->get_logger(), "\n[1] 登录机器人...");
        if (robot_.login_in(robot_ip_.c_str()) != 0) {
            RCLCPP_ERROR(this->get_logger(), "登录失败!");
            return;
        }

        RCLCPP_INFO(this->get_logger(), "[2] 初始化EDG...");
        if (robot_.edg_init(true, local_ip_.c_str()) != 0) {
            RCLCPP_ERROR(this->get_logger(), "EDG初始化失败!");
            return;
        }

        RCLCPP_INFO(this->get_logger(), "[3] 上电...");
        robot_.power_on();
        std::this_thread::sleep_for(std::chrono::milliseconds(500));

        RCLCPP_INFO(this->get_logger(), "[4] 使能机械臂...");
        robot_.enable_robot();
        std::this_thread::sleep_for(std::chrono::milliseconds(500));

        RCLCPP_INFO(this->get_logger(), "[5] 使能外部轴...");
        robot_.enable_ext(ext_id_);
        std::this_thread::sleep_for(std::chrono::milliseconds(500));

        robot_initialized_ = true;
        RCLCPP_INFO(this->get_logger(), "机器人初始化完成!");
    }

    void initModules() {
        RCLCPP_INFO(this->get_logger(), "\n[6] 初始化规划模块...");

        handeye_.load_calibration("configs/cam0_handeye_result.json");
        RCLCPP_INFO(this->get_logger(), "  - 手眼标定: %s",
                    handeye_.is_calibrated() ? "OK" : "FAILED");

        SpeedAdaptive::Config cfg;
        cfg.high_speed = 60.0; cfg.mid_speed = 20.0; cfg.low_speed = 5.0;
        cfg.force_ctrl_speed = 2.0;
        cfg.threshold_high = 150.0; cfg.threshold_mid = 80.0; cfg.threshold_low = 30.0;
        speed_adaptive_ = std::make_unique<SpeedAdaptive>(cfg);

        planner_ = std::make_unique<MotionPlanner>(robot_, handeye_);
        force_ctrl_ = std::make_unique<ForceController>(robot_);
        edg_ = std::make_unique<EDGInterface>(robot_);
        edg_->init(true, local_ip_);

        // 初始位置
        init_joints_[0].jVal[0] = deg2rad(-40.247);
        init_joints_[0].jVal[1] = deg2rad(-23.208);
        init_joints_[0].jVal[2] = deg2rad(26.689);
        init_joints_[0].jVal[3] = deg2rad(-55.731);
        init_joints_[0].jVal[4] = deg2rad(86.249);
        init_joints_[0].jVal[5] = deg2rad(-81.741);
        init_joints_[0].jVal[6] = deg2rad(78.769);
        init_joints_[1].jVal[0] = deg2rad(34.394);
        init_joints_[1].jVal[1] = deg2rad(-25.522);
        init_joints_[1].jVal[2] = deg2rad(-10.627);
        init_joints_[1].jVal[3] = deg2rad(-74.526);
        init_joints_[1].jVal[4] = deg2rad(83.444);
        init_joints_[1].jVal[5] = deg2rad(-98.445);
        init_joints_[1].jVal[6] = deg2rad(-144.971);

        modules_initialized_ = true;
    }

    // ==================== 视觉回调 ====================
    void targetLeftCallback(const geometry_msgs::msg::PoseArray::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(target_mutex_);
        if (msg->poses.empty()) return;

        const auto& pose = msg->poses[0];
        left_target_cam_.tran.x = pose.position.x * 1000.0;  // m → mm
        left_target_cam_.tran.y = pose.position.y * 1000.0;
        left_target_cam_.tran.z = pose.position.z * 1000.0;
        left_target_cam_.rpy.rx = 0;
        left_target_cam_.rpy.ry = 0;
        left_target_cam_.rpy.rz = 0;

        target_received_ = true;
        vision_ready_ = true;

        RCLCPP_DEBUG(this->get_logger(),
                    "Left target received: (%.1f, %.1f, %.1f) mm",
                    left_target_cam_.tran.x, left_target_cam_.tran.y, left_target_cam_.tran.z);
    }

    void targetRightCallback(const geometry_msgs::msg::PoseArray::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(target_mutex_);
        if (msg->poses.empty()) return;

        const auto& pose = msg->poses[0];
        right_target_cam_.tran.x = pose.position.x * 1000.0;
        right_target_cam_.tran.y = pose.position.y * 1000.0;
        right_target_cam_.tran.z = pose.position.z * 1000.0;
        right_target_cam_.rpy.rx = 0;
        right_target_cam_.rpy.ry = 0;
        right_target_cam_.rpy.rz = 0;

        right_target_received_ = true;
        vision_ready_ = true;
    }

    // ==================== 主循环 ====================
    void timerCallback() {
        if (!vision_ready_ || !robot_initialized_ || !modules_initialized_) return;

        std::lock_guard<std::mutex> lock(target_mutex_);
        if (!target_received_) return;

        // 仅处理左臂目标（单臂抓取模式）
        CartesianPose target_in_base = handeye_.compute_target_in_base(
            left_target_cam_, current_joint_, robot_);

        RCLCPP_INFO(this->get_logger(),
                    "目标在基坐标系下: (%.1f, %.1f, %.1f) mm",
                    target_in_base.tran.x, target_in_base.tran.y, target_in_base.tran.z);

        // 碰撞检测
        if (enable_collision_check_) {
            if (checkCollision(target_in_base)) {
                RCLCPP_WARN(this->get_logger(), "碰撞风险! 目标位置会导致双臂碰撞!");
                target_received_ = false;
                return;
            }
        }

        executeGraspSequence(target_in_base);
        target_received_ = false;
    }

    // ==================== 碰撞检测 ====================
    bool checkCollision(const CartesianPose& target_left,
                        const CartesianPose& target_right) {
        // 双臂碰撞检测：检查两个目标位置之间的最小距离
        double dx = target_left.tran.x - target_right.tran.x;
        double dy = target_left.tran.y - target_right.tran.y;
        double dz = target_left.tran.z - target_right.tran.z;
        double dist = std::sqrt(dx*dx + dy*dy + dz*dz);

        // 如果距离小于 100mm 认为有碰撞风险
        const double kMinSafeDistance = 100.0;
        if (dist < kMinSafeDistance) {
            RCLCPP_WARN(this->get_logger(),
                        "双臂距离过近: %.1f mm < 安全距离 %.1f mm",
                        dist, kMinSafeDistance);
            return true;
        }
        return false;
    }

    bool checkSelfCollision(int robot_id, const JointValue& target_joints) {
        // 自碰撞检测：检查关节角度是否越限
        for (int i = 0; i < 6; i++) {
            double deg = rad2deg(target_joints.jVal[i]);
            if (deg < -180.0 || deg > 180.0) {
                RCLCPP_WARN(this->get_logger(),
                            "臂%d 关节%d角度越限: %.1f°", robot_id, i+1, deg);
                return true;
            }
        }

        // 检查关节间可能的碰撞（简化版：检查相邻关节角度和）
        // 例如 J2 和 J3 角度之和不能太大
        if (robot_id == 0) {
            double j23_sum = rad2deg(target_joints.jVal[1]) +
                             rad2deg(target_joints.jVal[2]);
            if (j23_sum > 150.0 || j23_sum < -150.0) {
                RCLCPP_WARN(this->get_logger(),
                            "臂%d J2+J3 和越限: %.1f°", robot_id, j23_sum);
                return true;
            }
        }

        return false;
    }

    // ==================== 抓取序列 ====================
    void executeGraspSequence(const CartesianPose& target_in_base) {
        RCLCPP_INFO(this->get_logger(),
                    "\n============================================================");
        RCLCPP_INFO(this->get_logger(), "开始抓取序列");
        RCLCPP_INFO(this->get_logger(),
                    "============================================================");

        // 获取当前位姿
        robot_.edg_recv();
        robot_.edg_get_stat(0, &current_joint_, &current_pose_);

        // -------------------- 阶段1: 高速接近 --------------------
        RCLCPP_INFO(this->get_logger(), "\n[阶段1] 高速接近 (APPROACH)");
        g_phase.store(1); g_step.store(1);

        CartesianPose approach_pose = target_in_base;
        approach_pose.tran.z += grasp_height_offset_;  // 上方 80mm

        JointValue approach_joints;
        robot_.kine_inverse(&current_joint_, &approach_pose, &approach_joints);

        if (checkSelfCollision(0, approach_joints)) {
            RCLCPP_ERROR(this->get_logger(), "APPROACH 自碰撞风险，停止!");
            return;
        }

        if (singleArmMove(0, approach_joints, 30.0, 15.0) != 0) {
            RCLCPP_ERROR(this->get_logger(), "APPROACH 运动失败!");
            return;
        }

        // -------------------- 阶段2: 低速接近 --------------------
        RCLCPP_INFO(this->get_logger(), "\n[阶段2] 低速接近 (INSERT)");
        g_phase.store(2); g_step.store(1);

        JointValue insert_joints;
        robot_.kine_inverse(&current_joint_, &target_in_base, &insert_joints);

        if (checkSelfCollision(0, insert_joints)) {
            RCLCPP_ERROR(this->get_logger(), "INSERT 自碰撞风险，停止!");
            return;
        }

        if (singleArmMove(0, insert_joints, 5.0, 5.0) != 0) {
            RCLCPP_ERROR(this->get_logger(), "INSERT 运动失败!");
            return;
        }

        // -------------------- 阶段3: 力控插入 --------------------
        if (enable_force_control_) {
            RCLCPP_INFO(this->get_logger(), "\n[阶段3] 导纳力控 (FORCE_CONTROL)");
            g_phase.store(3); g_step.store(1);

            force_ctrl_->enter_force_control(
                10.0, 5.0, 2.0,
                20.0, 20.0, 30.0,
                5.0, 5.0, 5.0);

            // 极低速微步逼近
            for (int i = 0; i < 20 && !g_stop; i++) {
                CartesianPose next = current_pose_;
                next.tran.z -= 1.0;  // 每次下降1mm

                JointValue next_joints;
                robot_.kine_inverse(&current_joint_, &next, &next_joints);

                MultiMovInfoList mov;
                mov.count = 1;
                mov.info[0].motion_unit_type = 0;
                mov.info[0].motion_unit_id = 0;
                mov.info[0].move_type = JOINT_MOVE;
                mov.info[0].move_mode = ABS;
                for (int j = 0; j < 6; j++) {
                    mov.info[0].movej_info.end_pos[j] = next_joints.jVal[j];
                }
                mov.info[0].movej_info.j_vel = deg2rad(1.0);
                mov.info[0].movej_info.j_acc = deg2rad(2.0);
                mov.info[0].movej_info.j_jerk = 0;
                mov.info[0].movej_info.blend_tol = 0;

                robot_.multi_mov_with_ext(&mov, true, nullptr, 0);
                std::this_thread::sleep_for(std::chrono::milliseconds(50));

                // 检查接触力
                robot_.edg_recv();
                JointValue torque;
                CartesianPose ft;
                robot_.edg_get_stat(0, &current_joint_, &current_pose_, &ft, &torque);

                double total_force = std::sqrt(
                    ft.tran.x*ft.tran.x + ft.tran.y*ft.tran.y + ft.tran.z*ft.tran.z);

                RCLCPP_DEBUG(this->get_logger(), "接触力: %.1f N", total_force);

                if (total_force > 25.0) {
                    RCLCPP_INFO(this->get_logger(), "接触力过大，停止插入");
                    break;
                }

                current_joint_ = next_joints;
            }

            force_ctrl_->exit_force_control();
        }

        // -------------------- 阶段4: 撤回 --------------------
        RCLCPP_INFO(this->get_logger(), "\n[阶段4] 撤回 (RETRACT)");
        g_phase.store(4); g_step.store(1);

        double vel[2] = {20, 20}, acc[2] = {20, 20}, tol[2] = {0.05, 0.05};
        kargo_init_pose(robot_, init_joints_, vel, acc, tol, 0.01, 50, 30000);

        RCLCPP_INFO(this->get_logger(), "\n============================================================");
        RCLCPP_INFO(this->get_logger(), "抓取序列完成!");
        RCLCPP_INFO(this->get_logger(), "============================================================");
    }

    // ==================== 运动封装 ====================
    int singleArmMove(int robot_id, const JointValue& target,
                      double vel, double acc, int timeout_ms = 30000) {
        MultiMovInfoList mov;
        mov.count = 1;
        mov.info[0].motion_unit_type = 0;
        mov.info[0].motion_unit_id = robot_id;
        mov.info[0].move_type = JOINT_MOVE;
        mov.info[0].move_mode = ABS;
        for (int i = 0; i < 6; i++) {
            mov.info[0].movej_info.end_pos[i] = target.jVal[i];
        }
        mov.info[0].movej_info.j_vel = deg2rad(vel);
        mov.info[0].movej_info.j_acc = deg2rad(acc);
        mov.info[0].movej_info.j_jerk = 0;
        mov.info[0].movej_info.blend_tol = 0;

        errno_t ret = robot_.multi_mov_with_ext(&mov, true, nullptr, 0);
        if (ret != ERR_SUCC) return ret;

        // 等待到位
        const int poll_ms = 50;
        int waited_ms = 0;
        const double threshold = 0.02;

        while (waited_ms < timeout_ms) {
            std::this_thread::sleep_for(std::chrono::milliseconds(poll_ms));
            waited_ms += poll_ms;

            JointValue current;
            CartesianPose pose;
            robot_.edg_recv();
            if (robot_.edg_get_stat(robot_id, &current, &pose) != 0) continue;

            bool done = true;
            for (int i = 0; i < 6; i++) {
                if (std::fabs(current.jVal[i] - target.jVal[i]) > threshold) {
                    done = false; break;
                }
            }
            if (done) return 0;
        }
        return -1;
    }

    // -------------------- 成员 --------------------
    rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr target_left_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr target_right_sub_;
    rclcpp::TimerBase::SharedPtr timer_;

    JAKAZuRobot robot_;
    std::unique_ptr<HandEyeTransform> handeye_;
    std::unique_ptr<SpeedAdaptive> speed_adaptive_;
    std::unique_ptr<MotionPlanner> planner_;
    std::unique_ptr<ForceController> force_ctrl_;
    std::unique_ptr<EDGInterface> edg_;

    JointValue init_joints_[2];
    JointValue current_joint_;
    CartesianPose current_pose_;
    CartesianPose left_target_cam_;
    CartesianPose right_target_cam_;

    std::mutex target_mutex_;
    bool target_received_;
    bool right_target_received_;
    bool vision_ready_;
    bool robot_initialized_ = false;
    bool modules_initialized_ = false;

    std::string robot_ip_;
    std::string local_ip_;
    int ext_id_;
    double grasp_height_offset_;
    bool enable_collision_check_;
    bool enable_force_control_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<VisionGraspRos2>();

    std::signal(SIGINT, handle_sigint);

    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
