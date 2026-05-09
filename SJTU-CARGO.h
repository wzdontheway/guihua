/*
 * File: SJTU-CARGO.h
 * Purpose: Utility helpers for dual-arm status printing, joint in-position checks,
 *          dual-arm initialization motion, and external-axis motion/in-position checks.
 * Author: Racheus Zhao, Junhui Zhu (SJTU)
 * Version: v1.0
 */

#ifndef SJTU_CARGO_H
#define SJTU_CARGO_H


#include <iostream>
#include <chrono>
#include <thread>
#include <cmath>
#include "src/include/JAKAZuRobot.h"

/**
 * @brief 打印左右机械臂当前关节角与末端位姿。
 * @param demo 机器人 API 对象引用，用于接收 EDG 数据并查询左右臂状态。
 */
inline void print_current_status(JAKAZuRobot& demo) {
    JointValue left_joint, right_joint;
    CartesianPose left_cartesian, right_cartesian;

    // 触发内部接收事件并刷新缓存
    // FIX: 循环接收多次，以确保同时刷收到左臂(id=0)和右臂(id=1)的数据包
    for (int i = 0; i < 20; ++i) {
        demo.edg_recv();
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }

    // 获取左臂数据（robot_index = 0）
    if (demo.edg_get_stat(0, &left_joint, &left_cartesian) == 0) {
        std::cout << "========== [左臂状态] ==========" << std::endl;
        std::cout << "关节角度(rad): ";
        for (int j = 0; j < 6; ++j) std::cout << "J" << j + 1 << ":" << left_joint.jVal[j] << " ";
        std::cout << std::endl;

        std::cout << "末端位姿(mm/rad): "
                  << "X:" << left_cartesian.tran.x << " Y:" << left_cartesian.tran.y << " Z:" << left_cartesian.tran.z
                  << " RX:" << left_cartesian.rpy.rx << " RY:" << left_cartesian.rpy.ry << " RZ:" << left_cartesian.rpy.rz << std::endl;
    } else {
        std::cerr << "获取左臂数据失败！" << std::endl;
    }

    // 获取右臂数据（robot_index = 1）
    if (demo.edg_get_stat(1, &right_joint, &right_cartesian) == 0) {
        std::cout << "========== [右臂状态] ==========" << std::endl;
        std::cout << "关节角度(rad): ";
        for (int j = 0; j < 6; ++j) std::cout << "J" << j + 1 << ":" << right_joint.jVal[j] << " ";
        std::cout << std::endl;

        std::cout << "末端位姿(mm/rad): "
                  << "X:" << right_cartesian.tran.x << " Y:" << right_cartesian.tran.y << " Z:" << right_cartesian.tran.z
                  << " RX:" << right_cartesian.rpy.rx << " RY:" << right_cartesian.rpy.ry << " RZ:" << right_cartesian.rpy.rz << std::endl;
    } else {
        std::cerr << "获取右臂数据失败！" << std::endl;
    }
    std::cout << "----------------------------------------" << std::endl;
}

/**
 * @brief 判断指定机械臂的关节是否到达目标关节位置。
 * @param demo 机器人 API 对象引用，用于查询指定机械臂实时关节数据。
 * @param robot_index 机械臂索引，0 表示左臂，1 表示右臂。
 * @param target_joint 目标关节角（单位 rad），用于与当前关节角逐轴比较。
 * @param threshold 单关节允许误差阈值（单位 rad）。
 * @return true 表示所有关节都在阈值范围内；false 表示未到位或状态读取失败。
 */
inline bool is_arm_joint_in_position(JAKAZuRobot& demo, int robot_index, const JointValue& target_joint, double threshold) {
    JointValue current_joint;
    CartesianPose cart;

    if (demo.edg_get_stat(robot_index, &current_joint, &cart) != 0) {
        return false;
    }

    for (int j = 0; j < 6; ++j) {
        if (std::abs(current_joint.jVal[j] - target_joint.jVal[j]) > threshold) {
            // std::cout<<"j =  "<<j<<"    "<<current_joint.jVal[j]<<"      "<<target_joint.jVal[j]<<std::endl;
            // std::cout<<"minus = "<<current_joint.jVal[j] - target_joint.jVal[j]<<std::endl;
            return false;
        }
    }
    return true;
}

/**
 * @brief 双臂执行关节初始化到指定目标位姿，并等待到位。
 * @param demo 机器人 API 对象引用。
 * @param target_joints 双臂目标关节角数组，索引 0 为左臂，1 为右臂。
 * @param vel 双臂速度(rad/s)数组，索引 0 为左臂，1 为右臂。
 * @param acc 双臂加速度(rad/s^2)数组，索引 0 为左臂，1 为右臂。
 * @param tol 双臂运动指令终点容差(rad)数组，索引 0 为左臂，1 为右臂。
 * @param threshold 到位判定阈值(rad)，默认 0.01。
 * @param wait_interval_ms 轮询等待周期(ms)，默认 50。
 * @param max_wait_ms 最大等待时长(ms)，默认 30000。
 * @return 0 表示成功到位；负值表示等待超时；其他值为 SDK 返回错误码。
 */
inline int kargo_init_pose(JAKAZuRobot& demo,
                     const JointValue (&target_joints)[2],
                     const double (&vel)[2],
                     const double (&acc)[2],
                     const double (&tol)[2],
                     double threshold = 0.01,
                     int wait_interval_ms = 50,
                     int max_wait_ms = 30000) {
    MoveMode move_mode[2] = {ABS, ABS};

    int ret = demo.robot_run_multi_movj(-1, move_mode, false, target_joints, vel, acc, tol);
    if (ret != 0) {
        return ret;
    }

    bool left_done = false;
    bool right_done = false;
    int waited_ms = 0;

    while (!(left_done && right_done)) {
        demo.edg_recv();

        if (!left_done) {
            left_done = is_arm_joint_in_position(demo, 0, target_joints[0], threshold);
        }
        if (!right_done) {
            right_done = is_arm_joint_in_position(demo, 1, target_joints[1], threshold);
        }

        std::cout << ">>> 左臂就绪: " << (left_done ? "YES" : "NO ")
                  << " | 右臂就绪: " << (right_done ? "YES" : "NO ") << "\r" << std::flush;

        if (left_done && right_done) {
            break;
        }

        if (waited_ms >= max_wait_ms) {
            std::cout << std::endl;
            return -1001;
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(wait_interval_ms));
        waited_ms += wait_interval_ms;
    }

    std::cout << std::endl;
    return 0;
}

/**
 * @brief 判断外部轴是否到达目标位置。
 * @param demo 机器人 API 对象引用。
 * @param ext_id 外部轴 ID。
 * @param target_pos 目标位置（mm）。
 * @param pos_tol 位置误差阈值（mm）。
 * @param require_inpos_flag 是否要求控制器 is_inpos 标志为 true。
 * @return true 表示到位；false 表示未到位或状态读取失败。
 */
inline bool is_ext_inpos(JAKAZuRobot& demo,
                         int ext_id,
                         double target_pos,
                         double pos_tol = 0.5,
                         bool require_inpos_flag = false) {
    ExtAxisStatusList st{};
    if (demo.get_ext_status(&st, ext_id) != 0 || st.count <= 0) {
        return false;
    }

    const ExtAxisStatus& s = st.status[0];
    const bool cmd_close = std::fabs(s.pos_cmd - target_pos) <= pos_tol;
    const bool fdb_close = std::fabs(s.pos_fdb - target_pos) <= pos_tol;
    const bool pos_close = cmd_close || fdb_close;

    if (require_inpos_flag) {
        return pos_close && s.is_inpos;
    }
    return pos_close || s.is_inpos;
}

/**
 * @brief 外部轴运动封装：支持 INCR/ABS，自动等待到位。
 * @param demo 机器人 API 对象引用。
 * @param ext_id 外部轴 ID。
 * @param move_value INCR 模式下表示增量(mm)；ABS 模式下表示目标位(mm)。
 * @param move_mode 运动模式，INCR 或 ABS。
 * @param j_vel 关节速度参数。
 * @param j_acc 关节加速度参数。
 * @param blend_tol 轨迹过渡容差。
 * @param pos_tol 到位判定阈值(mm)。
 * @param wait_interval_ms 轮询周期(ms)。
 * @param max_wait_ms 最大等待时长(ms)。
 * @param verbose 是否打印进度日志。
 * @return 0 成功到位；-1002 等待超时；其他为 SDK 错误码。
 */
inline int kargo_extmove(JAKAZuRobot& demo,
                         int ext_id,
                         double move_value,
                         MoveMode move_mode = INCR,
                         double j_vel = 20.0,
                         double j_acc = 20.0,
                         double blend_tol = 0.0,
                         double pos_tol = 0.5,
                         int wait_interval_ms = 100,
                         int max_wait_ms = 15000,
                         bool verbose = true) {
    ExtAxisStatusList before_status{};
    int ret = demo.get_ext_status(&before_status, ext_id);
    if (ret != 0 || before_status.count <= 0) {
        return (ret != 0) ? ret : -1003;
    }

    const double start_pos = before_status.status[0].pos_fdb;
    const double target_pos = (move_mode == ABS) ? move_value : (start_pos + move_value);

    MultiMovInfoList ext_move_list{};
    ext_move_list.count = 1;

    // ext_move_list.info[0] 字段说明：
    // motion_unit_type: 运动单元类型，1 表示外部轴。
    ext_move_list.info[0].motion_unit_type = 1;
    // motion_unit_id: 外部轴编号（即 ext_id）。
    ext_move_list.info[0].motion_unit_id = ext_id;
    // move_type: 运动类型，JOINT_MOVE 表示关节运动模式。
    ext_move_list.info[0].move_type = JOINT_MOVE;
    // move_mode: 运动模式，ABS 为绝对运动，INCR 为增量运动。
    ext_move_list.info[0].move_mode = move_mode;
    // movej_info.j_vel: 外部轴运动速度参数。
    ext_move_list.info[0].movej_info.j_vel = j_vel;
    // movej_info.j_acc: 外部轴运动加速度参数。
    ext_move_list.info[0].movej_info.j_acc = j_acc;
    // movej_info.j_jerk: 冲击参数，通常可设为 0。
    ext_move_list.info[0].movej_info.j_jerk = 0.0;
    // movej_info.blend_tol: 轨迹过渡容差。
    ext_move_list.info[0].movej_info.blend_tol = blend_tol;
    // movej_info.end_pos[0]: 外部轴目标位。
    // - ABS: 绝对目标位置(mm)
    // - INCR: 增量位移(mm)
    ext_move_list.info[0].movej_info.end_pos[0] = move_value;

    ret = demo.multi_mov_with_ext(&ext_move_list, true, nullptr, 0);
    if (ret != 0) {
        return ret;
    }

    int waited_ms = 0;
    while (waited_ms <= max_wait_ms) {
        ExtAxisStatusList cur{};
        int st_ret = demo.get_ext_status(&cur, ext_id);
        if (st_ret == 0 && cur.count > 0) {
            const ExtAxisStatus& s = cur.status[0];

            if (verbose) {
                std::cout << "ext_id=" << ext_id
                          << " | target=" << target_pos
                          << " | inpos=" << s.is_inpos
                          << " | on_limit=" << s.is_on_limit
                          << " | pos_cmd=" << s.pos_cmd
                          << " | pos_fdb=" << s.pos_fdb << "\r" << std::flush;
            }

            if (is_ext_inpos(demo, ext_id, target_pos, pos_tol, false)) {
                if (verbose) {
                    std::cout << std::endl;
                }
                return 0;
            }
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(wait_interval_ms));
        waited_ms += wait_interval_ms;
    }

    if (verbose) {
        std::cout << std::endl;
    }
    return -1002;
}

#endif
