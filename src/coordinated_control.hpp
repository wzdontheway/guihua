/*
 * File: coordinated_control.hpp
 * Purpose: 双臂协同控制 - 松耦合与紧耦合协同
 * 协同模式:
 *   1. 松耦合: 左右臂共享时间轴,各自独立目标,共享碰撞环境
 *   2. 紧耦合: object-centric规划,两臂共同操作同一物体
 */

#ifndef COORDINATED_CONTROL_HPP
#define COORDINATED_CONTROL_HPP

#include <vector>
#include <array>
#include <memory>
#include <functional>
#include "JAKAZuRobot.h"
#include "src/utils/robot_utils.hpp"
#include "src/trajectory_generator.hpp"
#include "src/collision_checker.hpp"

/**
 * 协同模式枚举
 */
enum class CoordinationMode {
    LOOSE耦合,    // 松耦合: 共享时间轴,独立目标
    TIGHT耦合     // 紧耦合: object-centric协同
};

/**
 * 单臂轨迹点
 */
struct ArmTrajectoryPoint {
    JointValue joints;           // 关节角度 (rad)
    CartesianPose cartesian;     // 笛卡尔位姿 (mm, rad)
    double time_from_start;      // 时间戳 (s)
};

/**
 * 双臂协同轨迹
 */
struct CoordinatedTrajectory {
    std::vector<ArmTrajectoryPoint> left_arm;   // 左臂轨迹
    std::vector<ArmTrajectoryPoint> right_arm;   // 右臂轨迹
    std::vector<double> lift_positions;          // 升降柱位置 (mm)
    std::vector<double> time_points;             // 统一时间轴
    double total_duration;                        // 总时长 (s)
};

/**
 * 紧耦合协同约束
 */
struct BimanualConstraint {
    // 相对位姿约束: 右臂相对于左臂的姿态
    std::array<double, 6> relative_pose_offset;  // [x, y, z, rx, ry, rz]
    double max_relative_error;                    // 最大相对误差 (mm/rad)

    // 距离约束
    double min_distance;   // 两末端最小距离 (mm)
    double max_distance;   // 两末端最大距离 (mm)

    // 抓取姿态约束
    bool gripper_opposite;  // 两夹爪是否需要对向
};

/**
 * 协同控制核心类
 */
class CoordinatedControl {
public:
    /**
     * @param robot JAKA机器人API引用
     * @param collision_checker 碰撞检测器
     */
    explicit CoordinatedControl(JAKAZuRobot& robot,
                               std::shared_ptr<CollisionChecker> collision_checker = nullptr);

    /*
     * ================================
     * 松耦合协同 - 共享时间轴轨迹执行
     * ================================
     * 两臂各自独立目标,但在同一时间轴上运动
     */

    /**
     * @brief 执行松耦合协同轨迹
     * @param left_traj 左臂关节轨迹
     * @param right_traj 右臂关节轨迹
     * @param lift_positions 升降柱位置序列 (可为空,表示不控制升降柱)
     * @param time_points 时间轴
     * @param blend_radius 过渡半径 (mm),用于平滑连续轨迹点
     * @return 0成功, 负值失败
     */
    int execute_loose_coupled_trajectory(
        const std::vector<JointValue>& left_traj,
        const std::vector<JointValue>& right_traj,
        const std::vector<double>& lift_positions,
        const std::vector<double>& time_points,
        double blend_radius = 5.0);

    /**
     * @brief 生成并执行双手中点圆轨迹 (松耦合示例)
     * @param center 中点圆心位置 (mm)
     * @param radius 圆半径 (mm)
     * @param plane_normal 圆平面法向量 (默认Z轴向上)
     * @param num_points 轨迹点数
     * @param duration 总时长 (s)
     */
    int execute_circle_demo_loose(
        const CartesianPose& center,
        double radius,
        const std::array<double, 3>& plane_normal = {0, 0, 1},
        int num_points = 100,
        double duration = 10.0);

    /*
     * ================================
     * 紧耦合协同 - Object-Centric规划
     * ================================
     * 两臂协同操作同一物体,保持相对位姿约束
     */

    /**
     * @brief 执行紧耦合协同轨迹
     * @param object_trajectory 物体(参考点)轨迹
     * @param left_grasp_offset 左夹爪相对于物体的抓取偏移
     * @param right_grasp_offset 右夹爪相对于物体的抓取偏移
     * @param constraint 协同约束
     * @param blend_radius 过渡半径
     */
    int execute_tight_coupled_trajectory(
        const std::vector<CartesianPose>& object_trajectory,
        const CartesianPose& left_grasp_offset,
        const CartesianPose& right_grasp_offset,
        const BimanualConstraint& constraint,
        double blend_radius = 5.0);

    /**
     * @brief 双手搬运箱子走圆 (紧耦合示例)
     * @param box_center 箱子中心轨迹
     * @param box_radius 圆半径
     * @param left_offset 左夹爪相对于箱子中心的偏移
     * @param right_offset 右夹爪相对于箱子中心的偏移
     */
    int execute_box_circle_tight(
        const CartesianPose& box_center,
        double box_radius,
        const CartesianPose& left_offset,
        const CartesianPose& right_offset);

    /*
     * ================================
     * 轨迹重规划 (避障触发)
     * ================================
     */

    /**
     * @brief 检测到障碍后重新规划
     * @param current_left 左臂当前位置
     * @param current_right 右臂当前位置
     * @param target_left 目标左臂位置
     * @param target_right 目标右臂位置
     * @param obstacle_pose 障碍物位置
     * @return 重规划后的轨迹
     */
    CoordinatedTrajectory replan_around_obstacle(
        const JointValue& current_left,
        const JointValue& current_right,
        const JointValue& target_left,
        const JointValue& target_right,
        const CartesianPose& obstacle_pose);

    /*
     * ================================
     * 全身协同 - 双臂+升降柱
     * ================================
     */

    /**
     * @brief 升降柱参与的双臂圆轨迹
     * @param center 中点
     * @param radius 半径
     * @param lift_amplitude 升降幅度 (mm)
     * @param duration 总时长
     */
    int execute_whole_body_circle(
        const CartesianPose& center,
        double radius,
        double lift_amplitude,
        double duration);

    // 设置协同模式
    void set_mode(CoordinationMode mode) { mode_ = mode; }
    CoordinationMode mode() const { return mode_; }

    // 设置碰撞检测器
    void set_collision_checker(std::shared_ptr<CollisionChecker> checker) {
        collision_checker_ = checker;
    }

private:
    /**
     * @brief 内部: 发送单臂伺服点
     */
    errno_t send_servo_point(unsigned char robot_id,
                            const JointValue& target,
                            double time_from_start);

    /**
     * @brief 内部: 发送升降柱位置
     */
    errno_t send_lift_position(double position, double time_from_start);

    /**
     * @brief 内部: 逆运动学求解(调用SDK)
     */
    bool solve_ik(unsigned char robot_id,
                  const CartesianPose& target_cart,
                  const JointValue& current_joint,
                  JointValue& output_joint);

    /**
     * @brief 内部: 碰撞检查
     */
    bool check_collision(const JointValue& left_joints,
                        const JointValue& right_joints,
                        double lift_position);

    JAKAZuRobot& robot_;
    std::shared_ptr<CollisionChecker> collision_checker_;
    TrajectoryGenerator trajectory_gen_;
    CoordinationMode mode_{CoordinationMode::LOOSE耦合};

    // 关节限位
    static constexpr double JOINT_LIMIT_TOL = 0.05;  // rad
    std::array<double, 6> left_joint_limits_{
        {-2.09, -2.09, -2.09, -2.09, -2.09, -2.09},  // min
        { 2.09,  2.09,  2.09,  2.09,  2.09,  2.09}   // max
    };
    std::array<double, 6> right_joint_limits_{
        {-2.09, -2.09, -2.09, -2.09, -2.09, -2.09},
        { 2.09,  2.09,  2.09,  2.09,  2.09,  2.09}
    };
};

#endif  // COORDINATED_CONTROL_HPP
