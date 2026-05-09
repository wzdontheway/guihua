/*
 * File: robot_utils.hpp
 * Purpose: 机器人工具函数
 */

#ifndef ROBOT_UTILS_HPP
#define ROBOT_UTILS_HPP

#include <chrono>
#include <thread>
#include <cmath>
#include <atomic>
#include "JAKAZuRobot.h"

#define rad2deg(x) ((x) * 180.0 / M_PI)
#define deg2rad(x) ((x) * M_PI / 180.0)

class RobotUtils {
public:
    /*
     * @brief 等待机械臂关节到位
     * @param robot 机器人API引用
     * @param robot_id 机械臂ID (0=左, 1=右)
     * @param target 目标关节角 (rad)
     * @param threshold_rad 到位阈值 (rad)
     * @param timeout_ms 超时时间 (ms)
     * @param stop_flag 停止标志 (可传入 g_stop)
     * @return true 到位, false 超时或停止
     */
    static bool wait_joint_in_position(
        JAKAZuRobot& robot,
        unsigned char robot_id,
        const JointValue& target,
        double threshold_rad = 0.01,
        int timeout_ms = 30000,
        std::atomic<bool>* stop_flag = nullptr
    ) {
        const auto deadline = std::chrono::steady_clock::now() +
                              std::chrono::milliseconds(timeout_ms);

        while (!RobotUtils::should_continue(stop_flag)) {
            if (std::chrono::steady_clock::now() >= deadline) {
                return false;
            }

            JointValue current;
            CartesianPose pose;
            if (robot.edg_get_stat(robot_id, &current, &pose) == ERR_SUCC) {
                bool all_in_position = true;
                for (int i = 0; i < 6; ++i) {
                    if (std::fabs(current.jVal[i] - target.jVal[i]) > threshold_rad) {
                        all_in_position = false;
                        break;
                    }
                }
                if (all_in_position) {
                    return true;
                }
            }

            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        return false;
    }

    /*
     * @brief 等待笛卡尔位置到位
     */
    static bool wait_cartesian_in_position(
        JAKAZuRobot& robot,
        unsigned char robot_id,
        const CartesianPose& target,
        double pos_threshold_mm = 1.0,
        double ori_threshold_rad = 0.05,
        int timeout_ms = 30000,
        std::atomic<bool>* stop_flag = nullptr
    ) {
        const auto deadline = std::chrono::steady_clock::now() +
                              std::chrono::milliseconds(timeout_ms);

        while (!RobotUtils::should_continue(stop_flag)) {
            if (std::chrono::steady_clock::now() >= deadline) {
                return false;
            }

            JointValue joint;
            CartesianPose current_pose;
            if (robot.edg_get_stat(robot_id, &joint, &current_pose) == ERR_SUCC) {
                double dx = std::fabs(current_pose.tran.x - target.tran.x);
                double dy = std::fabs(current_pose.tran.y - target.tran.y);
                double dz = std::fabs(current_pose.tran.z - target.tran.z);
                double dro = std::fabs(current_pose.rpy.rx - target.rpy.rx);

                if (dx < pos_threshold_mm && dy < pos_threshold_mm && dz < pos_threshold_mm
                    && dro < ori_threshold_rad) {
                    return true;
                }
            }

            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        return false;
    }

    /*
     * @brief 获取当前末端位姿
     */
    static bool get_current_pose(JAKAZuRobot& robot,
                                 unsigned char robot_id,
                                 CartesianPose& out_pose) {
        JointValue joint;
        return robot.edg_get_stat(robot_id, &joint, &out_pose) == ERR_SUCC;
    }

    /*
     * @brief 计算两点之间距离
     */
    static double distance(const CartesianPose& a, const CartesianPose& b) {
        double dx = a.tran.x - b.tran.x;
        double dy = a.tran.y - b.tran.y;
        double dz = a.tran.z - b.tran.z;
        return std::sqrt(dx*dx + dy*dy + dz*dz);
    }

    /*
     * @brief 计算两点之间距离（仅使用位置）
     */
    static double distance(double x1, double y1, double z1,
                          double x2, double y2, double z2) {
        double dx = x2 - x1;
        double dy = y2 - y1;
        double dz = z2 - z1;
        return std::sqrt(dx*dx + dy*dy + dz*dz);
    }

    /*
     * @brief 打印位姿信息
     */
    static void print_pose(const std::string& name, const CartesianPose& pose) {
        std::cout << name << ": "
                  << "X=" << pose.tran.x << " Y=" << pose.tran.y << " Z=" << pose.tran.z
                  << " RX=" << pose.rpy.rx << " RY=" << pose.rpy.ry << " RZ=" << pose.rpy.rz
                  << std::endl;
    }

    /*
     * @brief 打印关节角信息
     */
    static void print_joints(const std::string& name, const JointValue& joint, int num_joints = 6) {
        std::cout << name << ": ";
        for (int i = 0; i < num_joints; ++i) {
            std::cout << "J" << (i+1) << "=" << rad2deg(joint.jVal[i]) << "° ";
        }
        std::cout << std::endl;
    }

    /*
     * @brief 安全休眠
     */
    static void safe_sleep(int ms, std::atomic<bool>* stop_flag = nullptr) {
        int elapsed = 0;
        while (!RobotUtils::should_continue(stop_flag) && elapsed < ms) {
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            elapsed += 20;
        }
    }

private:
    static bool should_continue(std::atomic<bool>* stop_flag) {
        return stop_flag && stop_flag->load();
    }
};

#endif  // ROBOT_UTILS_HPP
