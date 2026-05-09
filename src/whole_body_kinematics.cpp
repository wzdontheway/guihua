/*
 * File: whole_body_kinematics.cpp
 */

#include "whole_body_kinematics.hpp"
#include <cmath>
#include <algorithm>

using namespace std;

WholeBodyCartesian WholeBodyKinematics::forward(const WholeBodyJoints& joints) {
    WholeBodyCartesian result;
    // 需要调用SDK正运动学获取末端
    return result;
}

array<double, 3> WholeBodyKinematics::compute_midpoint(const WholeBodyJoints& joints) {
    auto cart = forward(joints);
    return {
        (cart.left_ee.tran.x + cart.right_ee.tran.x) / 2,
        (cart.left_ee.tran.y + cart.right_ee.tran.y) / 2,
        (cart.left_ee.tran.z + cart.right_ee.tran.z) / 2
    };
}

CartesianPose WholeBodyKinematics::compute_midpoint_orientation(const WholeBodyJoints& joints) {
    auto cart = forward(joints);
    CartesianPose mid;
    mid.tran.x = (cart.left_ee.tran.x + cart.right_ee.tran.x) / 2;
    mid.tran.y = (cart.left_ee.tran.y + cart.right_ee.tran.y) / 2;
    mid.tran.z = (cart.left_ee.tran.z + cart.right_ee.tran.z) / 2;
    mid.rpy.rx = (cart.left_ee.rpy.rx + cart.right_ee.rpy.rx) / 2;
    mid.rpy.ry = (cart.left_ee.rpy.ry + cart.right_ee.rpy.ry) / 2;
    mid.rpy.rz = (cart.left_ee.rpy.rz + cart.right_ee.rpy.rz) / 2;
    return mid;
}

bool WholeBodyKinematics::solve_single_arm_ik(unsigned char robot_id,
                                              const CartesianPose& target,
                                              const JointValue& current_joints,
                                              JointValue& output) {
    JointValue seed = current_joints;
    int ret = robot_.kine_inverse(&seed, &target, &output);
    return (ret == 0);
}

bool WholeBodyKinematics::inverse(
    const CartesianPose& target_left,
    const CartesianPose& target_right,
    const WholeBodyJoints& current_joints,
    WholeBodyJoints& output,
    double lift_target) {

    bool left_ok = solve_single_arm_ik(0, target_left, current_joints.left_arm, output.left_arm);
    bool right_ok = solve_single_arm_ik(1, target_right, current_joints.right_arm, output.right_arm);

    if (lift_target >= 0) {
        output.lift_position = lift_target;
    } else {
        output.lift_position = current_joints.lift_position;
    }

    for (int i = 0; i < 6; ++i) {
        if (output.left_arm.jVal[i] < -2.09 || output.left_arm.jVal[i] > 2.09) return false;
        if (output.right_arm.jVal[i] < -2.09 || output.right_arm.jVal[i] > 2.09) return false;
    }
    if (output.lift_position < config_.lift_min || output.lift_position > config_.lift_max) return false;

    return left_ok && right_ok;
}

bool WholeBodyKinematics::inverse_midpoint(
    const CartesianPose& midpoint,
    double radius,
    const WholeBodyJoints& current_joints,
    WholeBodyJoints& output) {

    CartesianPose target_left = midpoint;
    CartesianPose target_right = midpoint;
    target_left.tran.y += radius;
    target_right.tran.y -= radius;

    return inverse(target_left, target_right, current_joints, output);
}

bool WholeBodyKinematics::solve_iteration(
    const CartesianPose& target_left,
    const CartesianPose& target_right,
    WholeBodyJoints& joints) {

    CartesianPose current_left, current_right;

    double error_left[6], error_right[6];
    error_left[0] = target_left.tran.x - current_left.tran.x;
    error_left[1] = target_left.tran.y - current_left.tran.y;
    error_left[2] = target_left.tran.z - current_left.tran.z;

    error_right[0] = target_right.tran.x - current_right.tran.x;
    error_right[1] = target_right.tran.y - current_right.tran.y;
    error_right[2] = target_right.tran.z - current_right.tran.z;

    double max_error = 0;
    for (int i = 0; i < 3; ++i) {
        max_error = max(max_error, abs(error_left[i]));
        max_error = max(max_error, abs(error_right[i]));
    }

    if (max_error < config_.tolerance) {
        return true;
    }

    double alpha = config_.step_size;
    for (int i = 0; i < 6; ++i) {
        joints.left_arm.jVal[i] += alpha * error_left[i % 3] * 0.1;
        joints.right_arm.jVal[i] += alpha * error_right[i % 3] * 0.1;
    }

    return false;
}

bool WholeBodyKinematics::inverse_with_constraint(
    const CartesianPose& target_center,
    const array<double, 6>& relative_pose,
    const WholeBodyJoints& current_joints,
    WholeBodyJoints& output) {

    CartesianPose target_left = target_center;
    CartesianPose target_right = target_center;

    target_right.tran.x = target_center.tran.x + relative_pose[0];
    target_right.tran.y = target_center.tran.y + relative_pose[1];
    target_right.tran.z = target_center.tran.z + relative_pose[2];
    target_right.rpy.rx = target_center.rpy.rx + relative_pose[3];
    target_right.rpy.ry = target_center.rpy.ry + relative_pose[4];
    target_right.rpy.rz = target_center.rpy.rz + relative_pose[5];

    return inverse(target_left, target_right, current_joints, output);
}

void WholeBodyKinematics::compute_jacobian(
    const WholeBodyJoints& joints,
    double jacobian[6][13]) {

    for (int i = 0; i < 6; ++i) {
        for (int j = 0; j < 13; ++j) {
            jacobian[i][j] = 0;
        }
    }
}

array<double, 13> WholeBodyKinematics::compute_collision_gradient(
    const WholeBodyJoints& joints,
    const array<double, 3>& obstacle_pos) {

    array<double, 13> gradient = {0};

    auto cart = forward(joints);

    double dx = cart.center.tran.x - obstacle_pos[0];
    double dy = cart.center.tran.y - obstacle_pos[1];
    double dz = cart.center.tran.z - obstacle_pos[2];
    double dist = sqrt(dx*dx + dy*dy + dz*dz);

    if (dist > 0.1) {
        gradient[0] = dx / dist;
        gradient[1] = dy / dist;
        gradient[6] = dx / dist;
        gradient[7] = dy / dist;
    }

    return gradient;
}
