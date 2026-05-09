/*
 * File: coordinated_control.cpp
 */

#include "coordinated_control.hpp"
#include "whole_body_kinematics.hpp"
#include <iostream>
#include <thread>
#include <chrono>
#include <cmath>

using namespace std;

CoordinatedControl::CoordinatedControl(
    JAKAZuRobot& robot,
    std::shared_ptr<CollisionChecker> collision_checker)
    : robot_(robot),
      collision_checker_(collision_checker),
      trajectory_gen_(TrajectoryGenerator()) {}

bool CoordinatedControl::solve_ik(unsigned char robot_id,
                                  const CartesianPose& target_cart,
                                  const JointValue& current_joint,
                                  JointValue& output_joint) {
    JointValue seed = current_joint;
    int ret = robot_.kine_inverse(&seed, &target_cart, &output_joint);
    return (ret == 0);
}

bool CoordinatedControl::check_collision(const JointValue& left_joints,
                                         const JointValue& right_joints,
                                         double lift_position) {
    if (collision_checker_) {
        auto result = collision_checker_->check_collision(
            left_joints, right_joints, lift_position);
        return result.collision;
    }
    return false;
}

errno_t CoordinatedControl::send_servo_point(unsigned char robot_id,
                                             const JointValue& target,
                                             double time_from_start) {
    unsigned int steps = static_cast<unsigned int>(time_from_start * 125);
    return robot_.edg_servo_j(robot_id, &target, ABS, steps);
}

errno_t CoordinatedControl::send_lift_position(double position, double time_from_start) {
    return 0;
}

int CoordinatedControl::execute_loose_coupled_trajectory(
    const std::vector<JointValue>& left_traj,
    const std::vector<JointValue>& right_traj,
    const std::vector<double>& lift_positions,
    const std::vector<double>& time_points,
    double blend_radius) {

    if (left_traj.size() != right_traj.size() ||
        left_traj.size() != time_points.size()) {
        cerr << "[CoordinatedControl] Trajectory size mismatch" << endl;
        return -1;
    }

    if (collision_checker_) {
        for (size_t i = 0; i < left_traj.size(); i += max(1, (int)left_traj.size()/10)) {
            double lift = lift_positions.empty() ? 0 : lift_positions[i];
            if (collision_checker_->check_self_collision(left_traj[i], right_traj[i])) {
                cerr << "[CoordinatedControl] Collision detected at point " << i << endl;
                return -2;
            }
        }
    }

    for (size_t i = 0; i < left_traj.size(); ++i) {
        MultiMovInfoList mov_list;
        mov_list.count = 2;

        mov_list.info[0].motion_unit_type = 0;
        mov_list.info[0].motion_unit_id = 0;
        mov_list.info[0].move_type = JOINT_MOVE;
        mov_list.info[0].move_mode = ABS;
        mov_list.info[0].movej_info.blend_tol = blend_radius;
        for (int j = 0; j < 6; ++j) {
            mov_list.info[0].movej_info.end_pos[j] = left_traj[i].jVal[j];
        }
        mov_list.info[0].movej_info.j_vel = 0.5;
        mov_list.info[0].movej_info.j_acc = 1.0;

        mov_list.info[1].motion_unit_type = 0;
        mov_list.info[1].motion_unit_id = 1;
        mov_list.info[1].move_type = JOINT_MOVE;
        mov_list.info[1].move_mode = ABS;
        mov_list.info[1].movej_info.blend_tol = blend_radius;
        for (int j = 0; j < 6; ++j) {
            mov_list.info[1].movej_info.end_pos[j] = right_traj[i].jVal[j];
        }
        mov_list.info[1].movej_info.j_vel = 0.5;
        mov_list.info[1].movej_info.j_acc = 1.0;

        if (!lift_positions.empty()) {
            mov_list.count = 3;
            mov_list.info[2].motion_unit_type = 1;
            mov_list.info[2].motion_unit_id = 0;
            mov_list.info[2].move_type = JOINT_MOVE;
            mov_list.info[2].move_mode = ABS;
            mov_list.info[2].movej_info.end_pos[0] = lift_positions[i];
            mov_list.info[2].movej_info.j_vel = 20.0;
            mov_list.info[2].movej_info.j_acc = 20.0;
        }

        int ret = robot_.multi_mov_with_ext(&mov_list, i > 0, nullptr, 0);
        if (ret != 0) {
            cerr << "[CoordinatedControl] multi_mov_with_ext failed at " << i << ": " << ret << endl;
            return ret;
        }

        if (i < time_points.size() - 1) {
            double dt = time_points[i+1] - time_points[i];
            this_thread::sleep_for(chrono::milliseconds(static_cast<int>(dt * 1000)));
        }
    }

    return 0;
}

int CoordinatedControl::execute_circle_demo_loose(
    const CartesianPose& center,
    double radius,
    const array<double, 3>& plane_normal,
    int num_points,
    double duration) {

    CircleParameters params;
    params.center = {center.tran.x, center.tran.y, center.tran.z};
    params.plane_normal = plane_normal;
    params.radius = radius;
    params.num_points = num_points;

    auto circle_points = TrajectoryGenerator::generate_circle(params, duration);

    vector<JointValue> left_joints, right_joints;

    JointValue current_left, current_right;
    robot_.edg_get_stat(0, &current_left, nullptr);
    robot_.edg_get_stat(1, &current_right, nullptr);

    for (const auto& pt : circle_points) {
        CartesianPose left_target = pt.to_cartesian();
        left_target.tran.y += radius;

        CartesianPose right_target = pt.to_cartesian();
        right_target.tran.y -= radius;

        JointValue lj, rj;
        if (solve_ik(0, left_target, current_left, lj) &&
            solve_ik(1, right_target, current_right, rj)) {
            left_joints.push_back(lj);
            right_joints.push_back(rj);
            current_left = lj;
            current_right = rj;
        }
    }

    if (left_joints.empty()) {
        cerr << "[CoordinatedControl] IK failed for all points" << endl;
        return -3;
    }

    vector<double> time_points;
    for (int i = 0; i <= num_points; ++i) {
        time_points.push_back(static_cast<double>(i) / num_points * duration);
    }

    return execute_loose_coupled_trajectory(left_joints, right_joints, {}, time_points, 5.0);
}

int CoordinatedControl::execute_tight_coupled_trajectory(
    const vector<CartesianPose>& object_trajectory,
    const CartesianPose& left_grasp_offset,
    const CartesianPose& right_grasp_offset,
    const BimanualConstraint& constraint,
    double blend_radius) {

    vector<CartesianPose> left_targets, right_targets;

    for (const auto& obj_pose : object_trajectory) {
        CartesianPose lt = obj_pose;
        lt.tran.x += left_grasp_offset.tran.x;
        lt.tran.y += left_grasp_offset.tran.y;
        lt.tran.z += left_grasp_offset.tran.z;

        CartesianPose rt = obj_pose;
        rt.tran.x += right_grasp_offset.tran.x;
        rt.tran.y += right_grasp_offset.tran.y;
        rt.tran.z += right_grasp_offset.tran.z;

        left_targets.push_back(lt);
        right_targets.push_back(rt);
    }

    vector<JointValue> left_joints, right_joints;
    JointValue current_left, current_right;
    robot_.edg_get_stat(0, &current_left, nullptr);
    robot_.edg_get_stat(1, &current_right, nullptr);

    for (size_t i = 0; i < left_targets.size(); ++i) {
        JointValue lj, rj;
        if (solve_ik(0, left_targets[i], current_left, lj) &&
            solve_ik(1, right_targets[i], current_right, rj)) {
            left_joints.push_back(lj);
            right_joints.push_back(rj);
            current_left = lj;
            current_right = rj;
        }
    }

    vector<double> time_points(object_trajectory.size());
    double dt = 0.1;
    for (size_t i = 0; i < time_points.size(); ++i) {
        time_points[i] = i * dt;
    }

    return execute_loose_coupled_trajectory(left_joints, right_joints, {}, time_points, blend_radius);
}

int CoordinatedControl::execute_box_circle_tight(
    const CartesianPose& box_center,
    double box_radius,
    const CartesianPose& left_offset,
    const CartesianPose& right_offset) {

    CircleParameters params;
    params.center = {box_center.tran.x, box_center.tran.y, box_center.tran.z};
    params.radius = box_radius;
    params.num_points = 100;

    auto circle_points = TrajectoryGenerator::generate_circle(params, 10.0);

    vector<CartesianPose> object_traj;
    for (const auto& pt : circle_points) {
        CartesianPose cp = pt.to_cartesian();
        object_traj.push_back(cp);
    }

    BimanualConstraint constraint;
    constraint.relative_pose_offset = {
        right_offset.tran.x - left_offset.tran.x,
        right_offset.tran.y - left_offset.tran.y,
        right_offset.tran.z - left_offset.tran.z,
        0, 0, 0
    };
    constraint.max_relative_error = 10.0;

    return execute_tight_coupled_trajectory(object_traj, left_offset, right_offset, constraint, 5.0);
}

CoordinatedTrajectory CoordinatedControl::replan_around_obstacle(
    const JointValue& current_left,
    const JointValue& current_right,
    const JointValue& target_left,
    const JointValue& target_right,
    const CartesianPose& obstacle_pose) {

    CoordinatedTrajectory replanned;

    int num_mid_points = 5;

    for (int i = 0; i <= num_mid_points; ++i) {
        double t = static_cast<double>(i) / num_mid_points;

        JointValue lj, rj;
        for (int j = 0; j < 6; ++j) {
            lj.jVal[j] = current_left.jVal[j] + t * (target_left.jVal[j] - current_left.jVal[j]);
            rj.jVal[j] = current_right.jVal[j] + t * (target_right.jVal[j] - current_right.jVal[j]);
        }

        ArmTrajectoryPoint lp, rp;
        lp.joints = lj;
        rp.joints = rj;
        lp.time_from_start = t * 10.0;
        rp.time_from_start = t * 10.0;

        replanned.left_arm.push_back(lp);
        replanned.right_arm.push_back(rp);
        replanned.time_points.push_back(t * 10.0);
    }

    replanned.total_duration = 10.0;
    return replanned;
}

int CoordinatedControl::execute_whole_body_circle(
    const CartesianPose& center,
    double radius,
    double lift_amplitude,
    double duration) {

    CircleParameters params;
    params.center = {center.tran.x, center.tran.y, center.tran.z};
    params.radius = radius;
    params.num_points = 100;

    auto circle_points = TrajectoryGenerator::generate_circle(params, duration);

    vector<double> lift_positions(circle_points.size());

    JointValue current_left, current_right;
    robot_.edg_get_stat(0, &current_left, nullptr);
    robot_.edg_get_stat(1, &current_right, nullptr);

    ExtAxisStatusList ext_st;
    robot_.get_ext_status(&ext_st, 0);
    double lift_start = ext_st.count > 0 ? ext_st.status[0].pos_fdb : 0;

    for (size_t i = 0; i < circle_points.size(); ++i) {
        double t = static_cast<double>(i) / circle_points.size();
        lift_positions[i] = lift_start + lift_amplitude * sin(t * 2 * M_PI);

        CartesianPose left_target = circle_points[i].to_cartesian();
        left_target.tran.y += radius;
        CartesianPose right_target = circle_points[i].to_cartesian();
        right_target.tran.y -= radius;

        JointValue lj, rj;
        if (solve_ik(0, left_target, current_left, lj) &&
            solve_ik(1, right_target, current_right, rj)) {
            current_left = lj;
            current_right = rj;
        }
    }

    vector<JointValue> left_joints, right_joints;
    for (size_t i = 0; i < circle_points.size(); ++i) {
        CartesianPose left_target = circle_points[i].to_cartesian();
        left_target.tran.y += radius;
        CartesianPose right_target = circle_points[i].to_cartesian();
        right_target.tran.y -= radius;

        JointValue lj, rj;
        solve_ik(0, left_target, current_left, lj);
        solve_ik(1, right_target, current_right, rj);

        left_joints.push_back(lj);
        right_joints.push_back(rj);
        current_left = lj;
        current_right = rj;
    }

    vector<double> time_points(circle_points.size());
    for (size_t i = 0; i < time_points.size(); ++i) {
        time_points[i] = static_cast<double>(i) / circle_points.size() * duration;
    }

    return execute_loose_coupled_trajectory(left_joints, right_joints, lift_positions, time_points, 5.0);
}
