/*
 * File: motion_planner.hpp
 * Purpose: 运动规划器 - 生成多段运动指令
 */

#ifndef MOTION_PLANNER_HPP
#define MOTION_PLANNER_HPP

#include <vector>
#include "JAKAZuRobot.h"
#include "../vision/handeye_transform.hpp"
#include "../control/force_controller.hpp"
#include "../control/edg_interface.hpp"
#include "../utils/robot_utils.hpp"

enum class MotionPhase {
    IDLE = 0,
    APPROACH,     // 高速接近
    INSERT,       // 低速接近
    FORCE_CONTROL, // 力控插入
    RETRACT      // 撤回
};

struct MotionPlan {
    MotionPhase phase = MotionPhase::IDLE;
    CartesianPose target_pose;     // 笛卡尔目标位姿
    JointValue target_joint;       // 关节目标 (逆解结果)
    double velocity = 20.0;        // 运动速度 (deg/s for joint, mm/s for linear)
    double acceleration = 50.0;    // 加速度
    double blend_radius = 0.0;      // 过渡半径
    MoveType move_type = JOINT_MOVE;
    MoveMode move_mode = ABS;
};

class MotionPlanner {
public:
    explicit MotionPlanner(JAKAZuRobot& robot, HandEyeTransform& handeye)
        : robot_(robot), handeye_(handeye), current_phase_(MotionPhase::IDLE) {}

    /*
     * @brief 规划接近运动（高速）
     * @param target_in_base 目标在基坐标系下的位姿
     * @param current_joint 当前关节角
     * @param velocity 运动速度 (mm/s)
     * @param move_type 运动类型 (JOINT_MOVE 或 LINEAR_MOVE)
     * @return MotionPlan
     */
    MotionPlan plan_approach(const CartesianPose& target_in_base,
                             const JointValue& current_joint,
                             double velocity = 80.0,
                             MoveType move_type = LINEAR_MOVE) {
        MotionPlan plan;
        plan.phase = MotionPhase::APPROACH;
        plan.target_pose = target_in_base;

        // 逆运动学求解
        robot_.kine_inverse(&current_joint, &target_in_base, &plan.target_joint);

        plan.velocity = velocity;
        plan.move_type = move_type;
        plan.move_mode = ABS;

        return plan;
    }

    /*
     * @brief 规划插入运动（低速）
     */
    MotionPlan plan_insert(const CartesianPose& target_in_base,
                          const JointValue& current_joint,
                          double velocity = 10.0) {
        MotionPlan plan;
        plan.phase = MotionPhase::INSERT;
        plan.target_pose = target_in_base;

        robot_.kine_inverse(&current_joint, &target_in_base, &plan.target_joint);

        plan.velocity = velocity;
        plan.move_type = JOINT_MOVE;
        plan.move_mode = ABS;

        return plan;
    }

    /*
     * @brief 规划力控插入
     */
    MotionPlan plan_force_control(const CartesianPose& target_in_base,
                                  const JointValue& current_joint) {
        MotionPlan plan;
        plan.phase = MotionPhase::FORCE_CONTROL;
        plan.target_pose = target_in_base;

        robot_.kine_inverse(&current_joint, &target_in_base, &plan.target_joint);

        plan.velocity = 3.0;  // 极低速
        plan.move_type = JOINT_MOVE;
        plan.move_mode = ABS;

        return plan;
    }

    /*
     * @brief 规划撤回运动
     * @param retreat_pose 撤回目标位姿（通常是初始安全位置）
     */
    MotionPlan plan_retract(const CartesianPose& retreat_pose,
                           const JointValue& current_joint,
                           double velocity = 30.0) {
        MotionPlan plan;
        plan.phase = MotionPhase::RETRACT;
        plan.target_pose = retreat_pose;

        robot_.kine_inverse(&current_joint, &retreat_pose, &plan.target_joint);

        plan.velocity = velocity;
        plan.move_type = JOINT_MOVE;
        plan.move_mode = ABS;

        return plan;
    }

    /*
     * @brief 执行单段运动（阻塞等待）
     */
    errno_t execute_plan(const MotionPlan& plan,
                         int robot_id = 0,
                         int timeout_ms = 60000) {
        MultiMovInfoList mov_list;
        mov_list.count = 1;
        mov_list.info[0].motion_unit_type = 0;  // 机械臂
        mov_list.info[0].motion_unit_id = robot_id;
        mov_list.info[0].move_type = plan.move_type;
        mov_list.info[0].move_mode = plan.move_mode;
        mov_list.info[0].movej_info.blend_tol = plan.blend_radius;

        if (plan.move_type == JOINT_MOVE) {
            for (int i = 0; i < 6; ++i) {
                mov_list.info[0].movej_info.end_pos[i] = plan.target_joint.jVal[i];
            }
            mov_list.info[0].movej_info.j_vel = deg2rad(plan.velocity);
            mov_list.info[0].movej_info.j_acc = deg2rad(plan.acceleration);
            mov_list.info[0].movej_info.j_jerk = 0.0;
        } else if (plan.move_type == LINEAR_MOVE) {
            mov_list.info[0].movel_info.vel = plan.velocity;
            mov_list.info[0].movel_info.acc = plan.acceleration;
            mov_list.info[0].movel_info.end_pos.tran.x = plan.target_pose.tran.x;
            mov_list.info[0].movel_info.end_pos.tran.y = plan.target_pose.tran.y;
            mov_list.info[0].movel_info.end_pos.tran.z = plan.target_pose.tran.z;
            mov_list.info[0].movel_info.end_pos.rpy.rx = plan.target_pose.rpy.rx;
            mov_list.info[0].movel_info.end_pos.rpy.ry = plan.target_pose.rpy.ry;
            mov_list.info[0].movel_info.end_pos.rpy.rz = plan.target_pose.rpy.rz;
            mov_list.info[0].movel_info.ori_vel = 3.14;
            mov_list.info[0].movel_info.ori_acc = 12.56;
        }

        current_phase_ = plan.phase;

        errno_t ret = robot_.multi_mov_with_ext(&mov_list, true, nullptr, 0);
        if (ret != ERR_SUCC) {
            std::cerr << "[MotionPlanner] multi_mov_with_ext failed: " << ret << std::endl;
            return ret;
        }

        // 等待到位
        if (plan.move_type == JOINT_MOVE) {
            RobotUtils::wait_joint_in_position(robot_, robot_id, plan.target_joint,
                                               0.01, timeout_ms);
        } else {
            RobotUtils::wait_cartesian_in_position(robot_, robot_id, plan.target_pose,
                                                   1.0, 0.05, timeout_ms);
        }

        return ERR_SUCC;
    }

    MotionPhase current_phase() const { return current_phase_; }

    const char* phase_name(MotionPhase phase) const {
        switch (phase) {
            case MotionPhase::IDLE: return "IDLE";
            case MotionPhase::APPROACH: return "APPROACH";
            case MotionPhase::INSERT: return "INSERT";
            case MotionPhase::FORCE_CONTROL: return "FORCE_CONTROL";
            case MotionPhase::RETRACT: return "RETRACT";
            default: return "UNKNOWN";
        }
    }

private:
    JAKAZuRobot& robot_;
    HandEyeTransform& handeye_;
    MotionPhase current_phase_;
};

#endif  // MOTION_PLANNER_HPP
