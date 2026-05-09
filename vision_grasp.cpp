/*
 * =============================================================================
 * 视觉引导双臂抓取系统 - 完整实现
 * =============================================================================

 * 流程:
 *   1. 视觉检测 → 目标在相机下的位姿
 *   2. 手眼变换 → 目标在基坐标系下的位姿
 *   3. 速度自适应规划 → APPROACH/INSERT/FORCE_CONTROL/RETRACT
 *   4. 双臂协同运动 + 外部轴升降
 *   5. 导纳力控插入
 * =============================================================================
 */

#include <iostream>
#include <chrono>
#include <thread>
#include <csignal>
#include <atomic>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <string>
#include <mutex>
#include <cmath>
#include <opencv2/opencv.hpp>
#include <opencv2/highgui.hpp>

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

// ==================== 全局状态 ====================
namespace {
    volatile std::sig_atomic_t g_stop = 0;
    std::atomic<int> g_phase(0);   // 0=视觉检测, 1=APPROACH, 2=INSERT, 3=FORCE_CTRL, 4=RETRACT
    std::atomic<int> g_step(0);
    std::mutex g_robot_mtx;
}

void handle_sigint(int) { g_stop = 1; }

// ==================== 数据记录器 ====================
class DataLogger {
public:
    DataLogger(const std::string& path, JAKAZuRobot& robot, int ext_id)
        : robot_(robot), ext_id_(ext_id), count_(0) {
        out_.open(path, std::ios::out | std::ios::trunc);
        if (out_.is_open()) write_header();
    }

    ~DataLogger() {
        if (out_.is_open()) { out_.flush(); out_.close(); }
    }

    void write_header() {
        out_ << "# timestamp,epoch_ms,phase,step,"
             << "left_j1..left_j7,right_j1..right_j7,"
             << "left_x,y,z,rx,ry,rz,right_x,y,z,rx,ry,rz\n";
    }

    void log_sample() {
        if (!out_.is_open()) return;

        auto now = std::chrono::system_clock::now();
        auto tt = std::chrono::system_clock::to_time_t(now);
        auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()) % 1000;
        std::tm tm_buf{}; localtime_r(&tt, &tm_buf);

        std::lock_guard<std::mutex> lk(g_robot_mtx);
        robot_.edg_recv();

        JointValue lj, rj;
        CartesianPose lp, rp, lf, rf;
        JointValue ljt, rjt;

        int lr = robot_.edg_get_stat(0, &lj, &lp, &lf, &ljt);
        int rr = robot_.edg_get_stat(1, &rj, &rp, &rf, &rjt);

        out_ << std::put_time(&tm_buf, "%Y-%m-%d %H:%M:%S")
             << "." << std::setw(3) << std::setfill('0') << ms.count() << ","
             << std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()).count()
             << "," << g_phase.load() << "," << g_step.load();

        for (int i = 0; i < 7; ++i) out_ << "," << (lr==0 ? lj.jVal[i] : NAN);
        for (int i = 0; i < 7; ++i) out_ << "," << (rr==0 ? rj.jVal[i] : NAN);

        out_ << "," << (lr==0?lp.tran.x:NAN) << "," << (lr==0?lp.tran.y:NAN) << "," << (lr==0?lp.tran.z:NAN)
             << "," << (lr==0?lp.rpy.rx:NAN) << "," << (lr==0?lp.rpy.ry:NAN) << "," << (lr==0?lp.rpy.rz:NAN)
             << "," << (rr==0?rp.tran.x:NAN) << "," << (rr==0?rp.tran.y:NAN) << "," << (rr==0?rp.tran.z:NAN)
             << "," << (rr==0?rp.rpy.rx:NAN) << "," << (rr==0?rp.rpy.ry:NAN) << "," << (rr==0?rp.rpy.rz:NAN)
             << "\n";

        if (++count_ % 20 == 0) out_.flush();
    }

    int count() const { return count_; }

private:
    JAKAZuRobot& robot_;
    int ext_id_;
    std::ofstream out_;
    int count_;
};

void sampler_loop(DataLogger* logger, int interval_ms) {
    int n = 0;
    while (!g_stop) {
        logger->log_sample();
        if (n % 10 == 0) std::cout << "\r已采样 " << n << " 条" << std::flush;
        ++n;
        std::this_thread::sleep_for(std::chrono::milliseconds(interval_ms));
    }
    std::cout << "\n采样结束: " << logger->count() << " 条\n";
}

// ==================== 双臂运动封装 ====================

/**
 * @brief 执行双臂+外部轴组合运动
 *
 * @param robot      机器人API
 * @param left_joints   左臂目标关节角 (rad)
 * @param right_joints  右臂目标关节角 (rad)
 * @param left_vel      左臂速度 (deg/s)
 * @param right_vel     右臂速度 (deg/s)
 * @param left_acc      左臂加速度 (deg/s^2)
 * @param right_acc     右臂加速度 (deg/s^2)
 * @param ext_pos_mm    外部轴目标位置 (mm, -1表示不移动)
 * @param ext_vel       外部轴速度
 * @param timeout_ms    超时时间
 * @return 0 成功, -1 超时
 */
int dual_arm_ext_move(JAKAZuRobot& robot,
                      const JointValue& left_joints,
                      const JointValue& right_joints,
                      double left_vel, double right_vel,
                      double left_acc, double right_acc,
                      double ext_pos_mm, double ext_vel,
                      int timeout_ms = 30000) {
    MultiMovInfoList mov_list;
    mov_list.count = 0;

    int idx = 0;

    // 左臂
    mov_list.info[idx].motion_unit_type = 0;
    mov_list.info[idx].motion_unit_id = 0;
    mov_list.info[idx].move_type = JOINT_MOVE;
    mov_list.info[idx].move_mode = ABS;
    for (int i = 0; i < 7; ++i) {
        mov_list.info[idx].movej_info.end_pos[i] = left_joints.jVal[i];
    }
    mov_list.info[idx].movej_info.j_vel = deg2rad(left_vel);
    mov_list.info[idx].movej_info.j_acc = deg2rad(left_acc);
    mov_list.info[idx].movej_info.j_jerk = 0.0;
    mov_list.info[idx].movej_info.blend_tol = 0.0;
    mov_list.count++; idx++;

    // 右臂
    mov_list.info[idx].motion_unit_type = 0;
    mov_list.info[idx].motion_unit_id = 1;
    mov_list.info[idx].move_type = JOINT_MOVE;
    mov_list.info[idx].move_mode = ABS;
    for (int i = 0; i < 7; ++i) {
        mov_list.info[idx].movej_info.end_pos[i] = right_joints.jVal[i];
    }
    mov_list.info[idx].movej_info.j_vel = deg2rad(right_vel);
    mov_list.info[idx].movej_info.j_acc = deg2rad(right_acc);
    mov_list.info[idx].movej_info.j_jerk = 0.0;
    mov_list.info[idx].movej_info.blend_tol = 0.0;
    mov_list.count++; idx++;

    // 外部轴
    if (ext_pos_mm >= 0) {
        mov_list.info[idx].motion_unit_type = 1;
        mov_list.info[idx].motion_unit_id = 0;
        mov_list.info[idx].move_type = JOINT_MOVE;
        mov_list.info[idx].move_mode = ABS;
        mov_list.info[idx].movej_info.end_pos[0] = ext_pos_mm;
        mov_list.info[idx].movej_info.j_vel = ext_vel;
        mov_list.info[idx].movej_info.j_acc = 20.0;
        mov_list.info[idx].movej_info.j_jerk = 0.0;
        mov_list.info[idx].movej_info.blend_tol = 0.0;
        mov_list.count++; idx++;
    }

    errno_t ret = robot.multi_mov_with_ext(&mov_list, true, nullptr, 0);
    if (ret != ERR_SUCC) {
        std::cerr << "[dual_arm_ext_move] multi_mov_with_ext failed: " << ret << "\n";
        return ret;
    }

    // 等待到位
    const int poll_ms = 100;
    int waited_ms = 0;
    const double threshold = 0.15;  // rad（放宽）

    while (waited_ms < timeout_ms) {
        std::this_thread::sleep_for(std::chrono::milliseconds(poll_ms));
        waited_ms += poll_ms;

        JointValue lj, rj;
        CartesianPose lp, rp;
        robot.edg_recv();
        bool left_ok = (robot.edg_get_stat(0, &lj, &lp) == 0);
        bool right_ok = (robot.edg_get_stat(1, &rj, &rp) == 0);

        if (!left_ok || !right_ok) {
            std::cout << "\r[dual_arm_ext_move] 等待... left_ok=" << left_ok << " right_ok=" << right_ok << std::flush;
            continue;
        }

        bool left_done = true;
        bool right_done = true;
        for (int i = 0; i < 7; ++i) {
            if (std::fabs(lj.jVal[i] - left_joints.jVal[i]) > threshold) left_done = false;
            if (std::fabs(rj.jVal[i] - right_joints.jVal[i]) > threshold) right_done = false;
        }
        std::cout << "\r[dual_arm_ext_move] left_done=" << left_done << " right_done=" << right_done
                  << " (" << waited_ms << "ms)" << std::flush;

        if (left_done && right_done) {
            std::cout << "\n[dual_arm_ext_move] 到位: " << waited_ms << " ms\n";
            return 0;
        }
    }

    std::cerr << "\n[dual_arm_ext_move] 等待超时: " << waited_ms << " ms\n";
    return -1;
}

/**
 * @brief 单臂运动（带到位等待）
 */
int single_arm_move(JAKAZuRobot& robot, int robot_id,
                    const JointValue& target_joints,
                    double vel, double acc,
                    int timeout_ms = 30000) {
    MultiMovInfoList mov_list;
    mov_list.count = 1;
    mov_list.info[0].motion_unit_type = 0;
    mov_list.info[0].motion_unit_id = robot_id;
    mov_list.info[0].move_type = JOINT_MOVE;
    mov_list.info[0].move_mode = ABS;
    for (int i = 0; i < 6; ++i) {
        mov_list.info[0].movej_info.end_pos[i] = target_joints.jVal[i];
    }
    mov_list.info[0].movej_info.j_vel = deg2rad(vel);
    mov_list.info[0].movej_info.j_acc = deg2rad(acc);
    mov_list.info[0].movej_info.j_jerk = 0.0;
    mov_list.info[0].movej_info.blend_tol = 0.0;

    errno_t ret = robot.multi_mov_with_ext(&mov_list, true, nullptr, 0);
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
        robot.edg_recv();
        if (robot.edg_get_stat(robot_id, &current, &pose) != 0) continue;

        bool done = true;
        for (int i = 0; i < 6; ++i) {
            if (std::fabs(current.jVal[i] - target_joints.jVal[i]) > threshold) {
                done = false; break;
            }
        }
        if (done) return 0;
    }
    return -1;
}

/**
 * @brief 外部轴单独运动
 */
int ext_axis_move(JAKAZuRobot& robot, int ext_id,
                  double target_pos_mm, double vel,
                  int timeout_ms = 20000) {
    MultiMovInfoList mov_list;
    mov_list.count = 1;
    mov_list.info[0].motion_unit_type = 1;
    mov_list.info[0].motion_unit_id = ext_id;
    mov_list.info[0].move_type = JOINT_MOVE;
    mov_list.info[0].move_mode = ABS;
    mov_list.info[0].movej_info.end_pos[0] = target_pos_mm;
    mov_list.info[0].movej_info.j_vel = vel;
    mov_list.info[0].movej_info.j_acc = 20.0;
    mov_list.info[0].movej_info.j_jerk = 0.0;
    mov_list.info[0].movej_info.blend_tol = 0.0;

    errno_t ret = robot.multi_mov_with_ext(&mov_list, true, nullptr, 0);
    if (ret != ERR_SUCC) return ret;

    const int poll_ms = 100;
    int waited_ms = 0;
    const double pos_tol = 1.0;

    while (waited_ms < timeout_ms) {
        std::this_thread::sleep_for(std::chrono::milliseconds(poll_ms));
        waited_ms += poll_ms;

        ExtAxisStatusList st;
        if (robot.get_ext_status(&st, ext_id) == 0 && st.count > 0) {
            if (std::fabs(st.status[0].pos_fdb - target_pos_mm) < pos_tol) {
                return 0;
            }
        }
    }
    return -1;
}

// ==================== 主程序 ====================
int main(int argc, char** argv) {
    std::signal(SIGINT, handle_sigint);

    // -------------------- 配置 --------------------
    std::string robot_ip = "192.168.16.132";
    std::string local_ip = "192.168.16.107";
    int ext_id = 0;

    // 目标抓取位置 (基坐标系下, mm)
    double target_x = 200.0, target_y = 0.0, target_z = 400.0;
    double target_rx = M_PI, target_ry = 0.0, target_rz = 0.0;

    if (argc > 1) robot_ip = argv[1];
    if (argc > 2) local_ip = argv[2];
    if (argc > 5) {
        target_x = std::atof(argv[3]);
        target_y = std::atof(argv[4]);
        target_z = std::atof(argv[5]);
    }
    if (argc > 8) {
        target_rx = std::atof(argv[6]);
        target_ry = std::atof(argv[7]);
        target_rz = std::atof(argv[8]);
    }

    // --base 模式：跳过手眼变换，直接用目标作为基坐标系位置
    bool use_base_frame = false;
    // --camera 模式：使用真实相机 + ArUco 检测
    bool use_camera = false;
    // --aruco-id: 指定要追踪的 ArUco 标记 ID
    int aruco_marker_id = -1;
    // --camera-device: 相机设备号 (默认0)
    int camera_device = 0;
    // --yolo 模式：使用 YOLO 检测 + 深度图
    bool use_yolo = false;
    // --crate 模式：使用深度边缘检测网格筐
    bool use_crate = false;
    // --target-class: YOLO 检测的目标类别名 (如 "bottle", "cup")
    std::string target_class_name = "bottle";
    // --detect-only: 只测试YOLO检测，不连机器人不控制臂
    bool detect_only = false;
    // --junior-6d: 使用师弟的6D位姿算法（等师弟实现后替换）
    bool use_junior_6d = false;

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--base") {
            use_base_frame = true;
        } else if (arg == "--camera") {
            use_camera = true;
        } else if (arg == "--aruco-id" && i + 1 < argc) {
            aruco_marker_id = std::atoi(argv[++i]);
        } else if (arg == "--cam-device" && i + 1 < argc) {
            camera_device = std::atoi(argv[++i]);
        } else if (arg == "--yolo") {
            use_yolo = true;
        } else if (arg == "--crate") {
            use_crate = true;
        } else if (arg == "--target-class" && i + 1 < argc) {
            target_class_name = argv[++i];
        } else if (arg == "--detect-only") {
            detect_only = true;
        } else if (arg == "--junior-6d") {
            use_junior_6d = true;
        }
    }

    std::cout << "╔══════════════════════════════════════════════════════════════╗\n";
    std::cout << "║         视觉引导双臂抓取系统 - Vision Grasp System           ║\n";
    std::cout << "╚══════════════════════════════════════════════════════════════╝\n";
    std::cout << "Robot IP: " << robot_ip << " | Local IP: " << local_ip << "\n";
    std::cout << "Target: (" << target_x << ", " << target_y << ", " << target_z << ") mm\n";

    std::string mode_str;
    if (detect_only) mode_str = "DETECT_ONLY (不连机器人，只测检测)";
    else if (use_crate) mode_str = "GRID_CRATE_DETECTION";
    else if (use_base_frame) mode_str = "BASE_FRAME";
    else if (use_junior_6d) mode_str = "JUNIOR_6D (师弟的6D位姿)";
    else if (use_yolo) mode_str = "YOLO_DETECTION";
    else if (use_camera) mode_str = "ARUCO_CAMERA";
    else mode_str = "CAMERA_FRAME";
    std::cout << "模式: " << mode_str << "\n";
    if (use_yolo) {
        std::cout << "YOLO目标类别: " << target_class_name << "\n";
    }
    if (use_camera) {
        std::cout << "相机设备: /dev/video" << camera_device << "\n";
        if (aruco_marker_id >= 0) {
            std::cout << "ArUco标记ID: " << aruco_marker_id << "\n";
        }
    }

    // ==================== DETECT ONLY 模式 ====================
    // 不连机器人，只测试视觉检测功能
    if (detect_only || use_crate) {
        std::cout << "\n========== DETECT ONLY 模式 ==========\n";
        std::cout << "不连接机器人，仅测试视觉检测\n";

        cv::VideoCapture cap(camera_device);
        if (!cap.isOpened()) {
            std::cerr << "[错误] 无法打开相机 /dev/video" << camera_device << "\n";
            return -1;
        }

        std::cout << "相机打开成功\n";

        // -------------------- 网格筐检测模式 --------------------
        if (use_crate) {
            std::cout << "\n使用网格筐检测模式\n";
            GridCrateDetector crate_detector;
            // 设置相机内参 (Orbbec Gemini实际值 - 根据实际相机调整)
            crate_detector.setCameraIntrinsics(456.0f, 456.0f, 320.0f, 240.0f);
            // 设置筐尺寸 (mm)
            crate_detector.setCrateSize(400.0f, 300.0f);

            std::cout << "\n开始检测网格筐，每30帧自动保存一张图片\n";
            std::cout << "按 'q' 退出\n";
            std::cout << "----------------------------------------------\n";

            cv::Mat rgb_frame, depth_frame;
            int frame_count = 0;
            while (true) {
                cap >> rgb_frame;
                if (rgb_frame.empty()) {
                    std::cerr << "[警告] 图像为空，尝试重新打开相机\n";
                    cap.release();
                    cap.open(camera_device);
                    continue;
                }
                frame_count++;

                // 确保是BGR 3通道
                if (rgb_frame.channels() == 1) {
                    cv::cvtColor(rgb_frame, rgb_frame, cv::COLOR_GRAY2BGR);
                } else if (rgb_frame.channels() == 4) {
                    cv::cvtColor(rgb_frame, rgb_frame, cv::COLOR_BGRA2BGR);
                }

                // 模拟深度图（实际使用时需要从Orbbec获取真实深度）
                cv::Mat depth_sim(rgb_frame.rows, rgb_frame.cols, CV_32F, cv::Scalar(400.0f));

                // 检测网格筐
                auto result = crate_detector.detect(rgb_frame, depth_sim);

                // 每30帧保存一张图片
                if (frame_count % 30 == 0) {
                    std::string fname = cv::format("crate_%05d.jpg", frame_count);
                    cv::imwrite(fname, rgb_frame);
                    std::cout << "\n保存: " << fname << " (帧" << frame_count << ")\n";
                }

                char key = (char)cv::waitKey(30);
                if (key == 'q' || key == 'Q') break;

                if (result.detected) {
                    std::cout << "\r帧" << frame_count << " | 检测到网格筐"
                              << " 3D=(" << result.pos_3d.x << "," << result.pos_3d.y
                              << "," << result.pos_3d.z << ") mm"
                              << " Rz=" << (result.rz * 180.0 / M_PI) << "deg    "
                              << std::flush;
                } else {
                    std::cout << "\r帧" << frame_count << " | 未检测到网格筐"
                              << " (确保筐在相机视野内，深度图有清晰边缘)" << std::flush;
                }
            }

            std::cout << "\n检测结束，共处理 " << frame_count << " 帧\n";
            cap.release();
            return 0;
        }

        // -------------------- YOLO检测模式 --------------------
        std::cout << "\n使用YOLO检测模式\n";

        // 加载YOLO
        std::string yolo_cfg = "../configs/yolov3-tiny.cfg";
        std::string yolo_weights = "../configs/yolov3-tiny.weights";
        std::string yolo_names = "../configs/coco.names";

        GraspDetector grasp;
        if (!grasp.loadYOLO(yolo_cfg, yolo_weights, yolo_names)) {
            std::cerr << "[错误] YOLO模型加载失败!\n";
            return -1;
        }
        grasp.setDepthCamera(615.9, 615.9, 640.3, 361.1);
        grasp.selectTarget(target_class_name);

        std::cout << "YOLO模型加载成功，目标类别: " << target_class_name << "\n";

        std::cout << "\n开始检测，按 'q' 退出，'s' 保存当前帧\n";
        std::cout << "----------------------------------------------\n";

        cv::Mat frame, depth_sim;
        int frame_count = 0;
        while (true) {
            cap >> frame;
            if (frame.empty()) {
                std::cerr << "[警告] 图像为空\n";
                break;
            }
            frame_count++;

            // 确保是BGR 3通道（Orbbec可能返回不同格式）
            if (frame.channels() == 1) {
                cv::cvtColor(frame, frame, cv::COLOR_GRAY2BGR);
            } else if (frame.channels() == 4) {
                cv::cvtColor(frame, frame, cv::COLOR_BGRA2BGR);
            }

            // 模拟深度图（实际使用时替换为Orbbec真实深度）
            cv::Mat depth_sim(frame.rows, frame.cols, CV_32F, cv::Scalar(400.0f));

            // YOLO检测
            int n = grasp.detect(frame, depth_sim);
            cv::Point3f p3d = grasp.getTarget3D();

            // 在图像上画检测结果
            cv::Mat display = frame.clone();
            for (const auto& det : grasp.getDetections()) {
                int x1 = (int)(det.x * display.cols);
                int y1 = (int)(det.y * display.rows);
                int w = (int)(det.w * display.cols);
                int h = (int)(det.h * display.rows);
                cv::rectangle(display, cv::Rect(x1, y1, w, h), cv::Scalar(0, 255, 0), 2);
                std::string label = cv::format("%s:%.2f", det.class_name.c_str(), det.confidence);
                cv::putText(display, label, cv::Point(x1, y1-5),
                           cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 255, 0), 2);
            }

            // 显示
            cv::imshow("YOLO Detection", display);
            char key = (char)cv::waitKey(1);
            if (key == 'q' || key == 'Q') break;
            if (key == 's' || key == 'S') {
                cv::imwrite(cv::format("frame_%05d.jpg", frame_count), frame);
                std::cout << "保存: frame_" << std::setw(5) << std::setfill('0') << frame_count << ".jpg\n";
            }

            // 打印检测结果
            if (n > 0) {
                const auto& det = grasp.getBestDetection();
                std::cout << "\r帧" << frame_count << " | 检测到: " << det.class_name
                          << " 置信=" << det.confidence
                          << " 3D=(" << p3d.x << "," << p3d.y << "," << p3d.z << ") mm    "
                          << std::flush;
            } else {
                std::cout << "\r帧" << frame_count << " | 未检测到目标: " << target_class_name
                          << " (确保目标在相机视野内)" << std::flush;
            }
        }

        std::cout << "\n检测结束，共处理 " << frame_count << " 帧\n";
        cap.release();
        cv::destroyAllWindows();
        return 0;
    }

    // ==================== 机器人连接 ====================

    // -------------------- 机器人初始化 --------------------
    JAKAZuRobot robot;

    std::cout << "\n[1] 登录机器人...\n";
    if (robot.login_in(robot_ip.c_str()) != 0) {
        std::cerr << "登录失败!\n"; return -1;
    }

    std::cout << "[2] 初始化EDG...\n";
    if (robot.edg_init(true, local_ip.c_str()) != 0) {
        std::cerr << "EDG初始化失败!\n"; robot.login_out(); return -1;
    }

    std::cout << "[3] 上电...\n";
    if (robot.power_on() != ERR_SUCC) {
        std::cerr << "上电失败!\n"; robot.login_out(); return -1;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(500));

    std::cout << "[4] 使能机械臂...\n";
    if (robot.enable_robot() != ERR_SUCC) {
        std::cerr << "使能失败!\n"; robot.login_out(); return -1;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(500));

    std::cout << "[5] 使能外部轴...\n";
    if (robot.enable_ext(ext_id) != ERR_SUCC) {
        std::cerr << "外部轴使能失败，将继续无外部轴运行\n";
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(500));

    // -------------------- 初始化模块 --------------------
    std::cout << "\n[6] 初始化规划模块...\n";

    HandEyeTransform handeye;
    handeye.load_calibration("../configs/cam0_handeye_result.json");
    std::cout << "  - 手眼标定: " << (handeye.is_calibrated() ? "OK" : "FAILED") << "\n";

    SpeedAdaptive::Config speed_cfg;
    speed_cfg.high_speed = 60.0;
    speed_cfg.mid_speed = 20.0;
    speed_cfg.low_speed = 5.0;
    speed_cfg.force_ctrl_speed = 2.0;
    speed_cfg.threshold_high = 150.0;
    speed_cfg.threshold_mid = 80.0;
    speed_cfg.threshold_low = 30.0;
    SpeedAdaptive speed_adaptive(speed_cfg);

    MotionPlanner planner(robot, handeye);
    ForceController force_ctrl(robot);
    EDGInterface edg(robot);
    edg.init(true, local_ip);

    // 视觉估计器
    SimulatedPoseEstimator sim_vision;
    ArucoPoseEstimator aruco_vision;
    PoseEstimator* vision_ptr = nullptr;
    GraspDetector grasp_detector;

    if (use_yolo) {
        // 使用 YOLO 检测 + 深度图
        std::string yolo_cfg = "../configs/yolov3-tiny.cfg";
        std::string yolo_weights = "../configs/yolov3-tiny.weights";
        std::string yolo_names = "../configs/coco.names";

        if (grasp_detector.loadYOLO(yolo_cfg, yolo_weights, yolo_names)) {
            grasp_detector.setDepthCamera(615.9, 615.9, 640.3, 361.1);
            grasp_detector.selectTarget(target_class_name);
            std::cout << "[视觉] YOLO 检测器已加载，目标类别: " << target_class_name << "\n";
            std::cout << "[视觉] 等待从相机读取图像...\n";
        } else {
            std::cerr << "[视觉] YOLO 模型加载失败，回退到模拟模式\n";
            sim_vision.set_target_pose(target_x, target_y, target_z, target_rx, target_ry, target_rz);
            vision_ptr = &sim_vision;
        }
    } else if (use_camera) {
        // 使用 ArUco 相机检测
        aruco_vision.set_camera_params(
            615.906, 615.912, 640.312, 361.063,
            -0.0226, 0.0160, 0.00038, 0.00060
        );
        aruco_vision.set_marker_length(50.0f);
        aruco_vision.set_marker_to_obj(0, 0, 0);

        if (aruco_vision.open_camera(camera_device)) {
            vision_ptr = &aruco_vision;
            std::cout << "[视觉] ArUco相机已初始化\n";
        } else {
            std::cerr << "[视觉] ArUco相机打开失败，回退到模拟模式\n";
            sim_vision.set_target_pose(target_x, target_y, target_z, target_rx, target_ry, target_rz);
            vision_ptr = &sim_vision;
        }
    } else if (use_junior_6d) {
        // ==================== 师弟的6D位姿接口 ====================
        // TODO: 师弟实现后，在这里替换为实际代码
        // 师弟需要提供:JuniorPoseEstimator 类
        // 接口形式:
        //   JuniorPoseEstimator junior;
        //   junior.init("/path/to/junior/model");
        //   CartesianPose pose6d = junior.estimate();  // 相机坐标系下的6D位姿
        //
        // 输出格式: CartesianPose { tran{x,y,z}, rpy{rx,ry,rz} }
        // 单位: mm 和 rad
        std::cerr << "[错误] 师弟的6D位姿模块尚未实现!\n";
        std::cerr << "[提示] 请师弟实现JuniorPoseEstimator类后，在此处替换代码\n";
        std::cerr << "[提示] 参考接口: CartesianPose estimate() 返回6D位姿\n";
        return -1;
    } else {
        // 使用模拟视觉
        sim_vision.set_target_pose(target_x, target_y, target_z, target_rx, target_ry, target_rz);
        vision_ptr = &sim_vision;
    }

    // -------------------- 初始位置（双臂 + 升降柱） --------------------
    std::cout << "\n[7] 移动到初始位置（双臂 + 升降柱）...\n";

    JointValue init_joints[2];
    init_joints[0].jVal[0] = deg2rad(-40.247);
    init_joints[0].jVal[1] = deg2rad(-23.208);
    init_joints[0].jVal[2] = deg2rad(26.689);
    init_joints[0].jVal[3] = deg2rad(-55.731);
    init_joints[0].jVal[4] = deg2rad(86.249);
    init_joints[0].jVal[5] = deg2rad(-81.741);
    init_joints[0].jVal[6] = deg2rad(78.769);
    init_joints[1].jVal[0] = deg2rad(34.394);
    init_joints[1].jVal[1] = deg2rad(-25.522);
    init_joints[1].jVal[2] = deg2rad(-10.627);
    init_joints[1].jVal[3] = deg2rad(-74.526);
    init_joints[1].jVal[4] = deg2rad(83.444);
    init_joints[1].jVal[5] = deg2rad(-98.445);
    init_joints[1].jVal[6] = deg2rad(-144.971);

    // 升降柱初始位置 (mm)，可根据实际高度调整
    double init_ext_pos = 400.0;

    std::cout << "  升降柱目标: " << init_ext_pos << " mm\n";
    std::cout << "  左臂姿态: [-40.2, -23.2, 26.7, -55.7, 86.2, -81.7, 78.8] deg\n";
    std::cout << "  右臂姿态: [34.4, -25.5, -10.6, -74.5, 83.4, -98.4, -145.0] deg\n";

    if (dual_arm_ext_move(robot, init_joints[0], init_joints[1],
                          20, 20, 20, 20, init_ext_pos, 20.0, 30000) != 0) {
        std::cerr << "移动到初始位置失败!\n"; robot.login_out(); return -1;
    }

    std::cout << "  初始位置到位，停顿 3 秒...\n";
    std::this_thread::sleep_for(std::chrono::seconds(3));
    std::cout << "  停顿结束，开始视觉检测\n";

    // -------------------- 启动数据采集 --------------------
    std::cout << "\n[8] 启动数据采集...\n";
    DataLogger logger("vision_grasp_log.csv", robot, ext_id);
    std::thread sampler(sampler_loop, &logger, 50);
    g_phase.store(0); g_step.store(0);

    // ==================== 主流程 ====================
    bool success = false;

    do {
        // ═══════════════════════════════════════════════════
        // 阶段 0: 视觉检测
        // ═══════════════════════════════════════════════════
        std::cout << "\n============================================================\n";
        std::cout << "【阶段 0】视觉检测\n";
        std::cout << "============================================================\n";
        g_phase.store(0); g_step.store(1);

        JointValue current_joint;
        CartesianPose current_pose;
        {
            std::lock_guard<std::mutex> lk(g_robot_mtx);
            robot.edg_recv();
            robot.edg_get_stat(0, &current_joint, &current_pose);
        }

        // 视觉检测
        CartesianPose cam_target;

        if (use_yolo && grasp_detector.isInitialized()) {
            // YOLO 模式：从相机读取RGB + 深度图
            cv::VideoCapture cap(camera_device);
            if (!cap.isOpened()) {
                std::cerr << "[YOLO] 无法打开相机 /dev/video" << camera_device << "\n"; break;
            }

            cv::Mat rgb_frame, depth_frame;
            cap >> rgb_frame;
            if (rgb_frame.empty()) {
                std::cerr << "[YOLO] 无法读取图像\n"; break;
            }

            // 深度图：使用相机SDK或模拟 (这里用RGB分辨率归一化的模拟深度)
            // 实际使用时需要从 Orbbec 相机获取真实深度图
            depth_frame = cv::Mat(480, 640, CV_32F, cv::Scalar(400.0f));  // 模拟深度 400mm

            int n_det = grasp_detector.detect(rgb_frame, depth_frame);
            if (n_det <= 0 || !grasp_detector.hasTarget()) {
                std::cerr << "[YOLO] 未检测到目标: " << target_class_name << "\n";
                std::cerr << "[YOLO] 请确保目标在相机视野内，或使用 --target-class 指定正确类别\n";
                break;
            }

            cv::Point3f p3d = grasp_detector.getTarget3D();
            cam_target.tran.x = p3d.x;
            cam_target.tran.y = p3d.y;
            cam_target.tran.z = p3d.z;
            cam_target.rpy.rx = 0;
            cam_target.rpy.ry = 0;
            cam_target.rpy.rz = 0;

            const auto& det = grasp_detector.getBestDetection();
            std::cout << "[YOLO] 检测到 " << det.class_name
                      << " 置信=" << det.confidence
                      << " 3D位置=(" << p3d.x << ", " << p3d.y << ", " << p3d.z << ") mm\n";

            cap.release();
        } else {
            // 使用 PoseEstimator (ArUco 或 Simulated)
            if (!vision_ptr->estimate(cam_target)) {
                std::cerr << "视觉检测失败!\n"; break;
            }
        }

        std::cout << "检测到目标 (相机下): "
                  << "X=" << cam_target.tran.x << " Y=" << cam_target.tran.y
                  << " Z=" << cam_target.tran.z << " mm\n";

        // 坐标变换: cam → base
        CartesianPose target_in_base;
        if (use_base_frame) {
            target_in_base = cam_target;
            std::cout << "【BASE模式】跳过手眼变换，直接使用基坐标系目标\n";
        } else {
            target_in_base = handeye.compute_target_in_base(cam_target, current_joint, robot);
        }
        std::cout << "目标在基坐标系下: "
                  << "X=" << target_in_base.tran.x
                  << " Y=" << target_in_base.tran.y
                  << " Z=" << target_in_base.tran.z << " mm\n";

        // 目标合理性检查
        if (target_in_base.tran.z < 0) {
            std::cerr << "  【警告】目标Z=" << target_in_base.tran.z << " < 0，可能不合理！\n";
        }
        if (std::abs(target_in_base.tran.x) > 1500 || std::abs(target_in_base.tran.y) > 1500 || std::abs(target_in_base.tran.z) > 1500) {
            std::cerr << "  【警告】目标超出工作空间范围 (|x|,|y|,|z| 应 < 1500mm)！\n";
        }

        // ═══════════════════════════════════════════════════
        // 阶段 1: APPROACH - 高速接近
        // ═══════════════════════════════════════════════════
        std::cout << "\n============================================================\n";
        std::cout << "【阶段 1】高速接近 - APPROACH\n";
        std::cout << "============================================================\n";
        g_phase.store(1); g_step.store(1);

        // 计算预抓取位姿（目标上方 80mm）
        CartesianPose approach_pose = target_in_base;
        approach_pose.tran.z += 80.0;

        double dist = RobotUtils::distance(current_pose, approach_pose);
        double speed = speed_adaptive.compute_adaptive_speed(dist);

        std::cout << "预抓取位置: (" << approach_pose.tran.x << ", "
                  << approach_pose.tran.y << ", " << approach_pose.tran.z << ") mm\n";
        std::cout << "距离: " << dist << " mm | 速度: " << speed << " mm/s\n";

        // 逆运动学求解
        JointValue approach_joints;
        robot.kine_inverse(&current_joint, &approach_pose, &approach_joints);

        // 左臂运动到预抓取位姿，右臂保持初始姿态
        JointValue right_hold = init_joints[1];
        std::cout << "执行 APPROACH 运动...\n";
        if (single_arm_move(robot, 0, approach_joints, speed, 20.0, 30000) != 0) {
            std::cerr << "APPROACH 运动失败!\n"; break;
        }

        // 强制等待并更新实际到位后的状态
        {
            std::lock_guard<std::mutex> lk(g_robot_mtx);
            robot.edg_recv();
            for (int retry = 0; retry < 10; retry++) {
                if (robot.edg_get_stat(0, &current_joint, &current_pose) == 0) break;
                std::this_thread::sleep_for(std::chrono::milliseconds(20));
            }
        }
        std::cout << "APPROACH 到位后实际位置: "
                  << "X=" << current_pose.tran.x << " Y=" << current_pose.tran.y
                  << " Z=" << current_pose.tran.z << " mm\n";

        // ═══════════════════════════════════════════════════
        // 阶段 2: INSERT - 低速接近
        // ═══════════════════════════════════════════════════
        std::cout << "\n============================================================\n";
        std::cout << "【阶段 2】低速接近 - INSERT\n";
        std::cout << "============================================================\n";
        g_phase.store(2); g_step.store(1);

        dist = RobotUtils::distance(current_pose, target_in_base);
        std::cout << "当前到目标距离: " << dist << " mm\n";

        // 安全检查：INSERT 距离太大则跳过（防止 IK 求出不合理的解）
        if (dist > 500.0) {
            std::cerr << "INSERT 目标距离过大 (" << dist << " mm)，可能是 IK 解异常，跳过运动\n";
            // 直接进入力控阶段（当前实际位置）
        } else {
            speed = speed_adaptive.compute_adaptive_speed(dist);
            std::cout << "距离: " << dist << " mm | 速度: " << speed << " mm/s\n";

            // 逆运动学求解目标位姿（从当前实际关节位置）
            JointValue insert_joints;
            robot.kine_inverse(&current_joint, &target_in_base, &insert_joints);

            std::cout << "执行 INSERT 运动...\n";
            if (single_arm_move(robot, 0, insert_joints, std::max(speed, 5.0), 10.0, 30000) != 0) {
                std::cerr << "INSERT 运动失败!\n";
            }
            // 更新到位后状态
            {
                std::lock_guard<std::mutex> lk(g_robot_mtx);
                robot.edg_recv();
                robot.edg_get_stat(0, &current_joint, &current_pose);
            }
        }

        // ═══════════════════════════════════════════════════
        // 阶段 3: FORCE_CONTROL - 导纳力控插入
        // ═══════════════════════════════════════════════════
        std::cout << "\n============================================================\n";
        std::cout << "【阶段 3】力控插入 - FORCE_CONTROL\n";
        std::cout << "============================================================\n";
        g_phase.store(3); g_step.store(1);

        std::cout << "进入导纳力控模式...\n";
        force_ctrl.enter_force_control(
            10.0, 5.0, 2.0,   // ftUser, ftConstant, ftRebound
            20.0, 20.0, 30.0, // max_fx, max_fy, max_fz
            5.0, 5.0, 5.0     // max_tx, max_ty, max_tz
        );

        // 力控模式下极低速运动（使用当前关节角目标，保持接触）
        JointValue force_ctrl_joints;
        robot.edg_recv();
        robot.edg_get_stat(0, &force_ctrl_joints, &current_pose);

        // 在力控模式下以极慢速度接近
        std::cout << "执行力控插入 (2mm/s)...\n";
        for (int i = 0; i < 10; ++i) {
            if (g_stop) break;

            // 每次微小运动
            CartesianPose delta_pose;
            delta_pose.tran.x = 0; delta_pose.tran.y = 0; delta_pose.tran.z = -2.0;
            delta_pose.rpy.rx = 0; delta_pose.rpy.ry = 0; delta_pose.rpy.rz = 0;

            CartesianPose next_target = current_pose;
            next_target.tran.z -= 2.0;  // 每次下降2mm

            JointValue next_joints;
            robot.kine_inverse(&current_joint, &next_target, &next_joints);

            MultiMovInfoList fc_mov;
            fc_mov.count = 1;
            fc_mov.info[0].motion_unit_type = 0;
            fc_mov.info[0].motion_unit_id = 0;
            fc_mov.info[0].move_type = JOINT_MOVE;
            fc_mov.info[0].move_mode = ABS;
            for (int j = 0; j < 6; ++j) {
                fc_mov.info[0].movej_info.end_pos[j] = next_joints.jVal[j];
            }
            fc_mov.info[0].movej_info.j_vel = deg2rad(2.0);
            fc_mov.info[0].movej_info.j_acc = deg2rad(5.0);
            fc_mov.info[0].movej_info.j_jerk = 0;
            fc_mov.info[0].movej_info.blend_tol = 0;

            robot.multi_mov_with_ext(&fc_mov, true, nullptr, 0);
            std::this_thread::sleep_for(std::chrono::milliseconds(100));

            // 检查力矩
            JointValue torque;
            CartesianPose ft;
            robot.edg_recv();
            robot.edg_get_stat(0, &current_joint, &current_pose, &ft, &torque);

            double total_force = std::sqrt(ft.tran.x*ft.tran.x + ft.tran.y*ft.tran.y + ft.tran.z*ft.tran.z);
            std::cout << "接触力: " << total_force << " N\n";

            if (total_force > 25.0) {
                std::cout << "检测到接触力过大，停止插入\n";
                break;
            }

            current_joint = next_joints;
        }

        std::cout << "退出导纳力控模式...\n";
        force_ctrl.exit_force_control();

        // ═══════════════════════════════════════════════════
        // 阶段 4: RETRACT - 撤回初始位置
        // ═══════════════════════════════════════════════════
        std::cout << "\n============================================================\n";
        std::cout << "【阶段 4】撤回 - RETRACT\n";
        std::cout << "============================================================\n";
        g_phase.store(4); g_step.store(1);

        std::cout << "撤回初始位置...\n";
        dual_arm_ext_move(robot, init_joints[0], init_joints[1],
                          20, 20, 20, 20, init_ext_pos, 20.0, 30000);

        success = true;

    } while (false);

    // ==================== 结束 ====================
    std::cout << "\n============================================================\n";
    std::cout << "【流程结束】" << (success ? "成功" : "失败") << "\n";
    std::cout << "============================================================\n";

    g_stop = 1;
    if (sampler.joinable()) sampler.join();

    std::cout << "采集数据: " << logger.count() << " 条\n";
    std::cout << "日志文件: vision_grasp_log.csv\n";

    robot.login_out();
    return success ? 0 : -1;
}

// ============================================================================
// 6D位姿读取函数 - 读取师弟的pose_latest.json (简单字符串解析版)
// ============================================================================

struct Pose6D {
    double x, y, z;      // 位置 (mm)
    double rx, ry, rz;  // 旋转 (rad)
    bool valid;
};

/*
 * @brief 从JSON文件读取6D位姿 (不依赖外部JSON库)
 * @param json_path师弟输出的pose_latest.json路径
 * @return Pose6D结构体
 *
 * 支持两种格式：
 * 1. {"x": 0.123, "y": 0.456, "z": 0.789, "rz": 0.1}
 * 2. 4x4矩阵格式
 */
Pose6D read_6d_pose_from_json(const std::string& json_path) {
    Pose6D pose = {0, 0, 0, 0, 0, 0, false};

    std::ifstream file(json_path);
    if (!file.is_open()) {
        std::cerr << "[6D] 无法打开文件: " << json_path << "\n";
        return pose;
    }

    // 读取文件内容到字符串
    std::stringstream buffer;
    buffer << file.rdbuf();
    std::string content = buffer.str();

    // 简单字符串解析 - 查找 "x", "y", "z", "rz" 字段
    auto find_value = [](const std::string& str, const std::string& key) -> double {
        std::string pattern = "\"" + key + "\":";
        size_t pos = str.find(pattern);
        if (pos == std::string::npos) return 0.0;

        // 跳过 key 和 ":"
        pos += pattern.length();

        // 跳过空白
        while (pos < str.length() && isspace(str[pos])) pos++;

        // 读取数字 (支持负数和小数)
        bool negative = false;
        if (pos < str.length() && str[pos] == '-') {
            negative = true;
            pos++;
        }

        double value = 0.0;
        while (pos < str.length() && (isdigit(str[pos]) || str[pos] == '.')) {
            if (str[pos] == '.') {
                pos++;
                double fraction = 0.1;
                while (pos < str.length() && isdigit(str[pos])) {
                    value += (str[pos] - '0') * fraction;
                    fraction *= 0.1;
                    pos++;
                }
                break;
            }
            value = value * 10 + (str[pos] - '0');
            pos++;
        }

        return negative ? -value : value;
    };

    pose.x = find_value(content, "x");
    pose.y = find_value(content, "y");
    pose.z = find_value(content, "z");
    pose.rz = find_value(content, "rz");
    pose.rx = find_value(content, "rx");
    pose.ry = find_value(content, "ry");

    // 检查是否读取到有效数据
    if (pose.x != 0 || pose.y != 0 || pose.z != 0) {
        // 单位转换：如果值 < 10，认为是米，转成mm
        if (std::abs(pose.x) < 10) pose.x *= 1000.0;
        if (std::abs(pose.y) < 10) pose.y *= 1000.0;
        if (std::abs(pose.z) < 10) pose.z *= 1000.0;

        pose.valid = true;
        std::cout << "[6D] 读取到位姿: (" << pose.x << ", " << pose.y << ", " << pose.z
                  << " mm) rz=" << (pose.rz * 180.0 / M_PI) << "deg\n";
    } else {
        std::cerr << "[6D] 未能解析到位姿\n";
    }

    return pose;
}

// ============================================================================
// ObjectCentricTaskModel - 根据物体位姿计算抓取Cartesian目标
// ============================================================================

/*
 * @brief 计算抓取位姿
 * @param box_pose 物体在相机下的6D位姿 (x,y,z,rx,ry,rz)
 * @param grasp_offset 抓取偏移 (默认: z轴往下40mm为抓取位, 140mm为预抓取位)
 * @return 目标Cartesian位姿
 */
CartesianPose compute_grasp_pose(const Pose6D& box_pose,
                                  double grasp_z_low = 40.0,
                                  double grasp_z_high = 140.0) {
    CartesianPose target;

    // 抓取位 = 物体位置 + 偏移
    target.tran.x = box_pose.x;
    target.tran.y = box_pose.y;
    target.tran.z = box_pose.z + grasp_z_low;  // 40mm低

    // 旋转继承物体的rz (绕z轴)
    target.rpy.rx = 0;
    target.rpy.ry = 0;
    target.rpy.rz = box_pose.rz;

    return target;
}

/*
 * @brief 计算预抓取位姿 (高于抓取位100mm)
 */
CartesianPose compute_pregrasp_pose(const Pose6D& box_pose,
                                     double grasp_z_low = 40.0,
                                     double grasp_z_high = 140.0) {
    CartesianPose target;

    target.tran.x = box_pose.x;
    target.tran.y = box_pose.y;
    target.tran.z = box_pose.z + grasp_z_high;  // 140mm高

    target.rpy.rx = 0;
    target.rpy.ry = 0;
    target.rpy.rz = box_pose.rz;

    return target;
}
