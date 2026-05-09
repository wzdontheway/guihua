/*
 * File: collision_checker.cpp
 */

#include "collision_checker.hpp"
#include <cmath>
#include <algorithm>

using namespace std;

CollisionChecker::CollisionChecker() {
    Obstacle floor;
    floor.name = "floor";
    floor.position = {0, 0, 0};
    floor.size = {2000, 2000, 10};
    floor.type = Obstacle::Type::BOX;
    obstacles_.push_back(floor);
}

void CollisionChecker::add_static_obstacle(const Obstacle& obs) {
    obstacles_.push_back(obs);
}

void CollisionChecker::add_dynamic_obstacle(const Obstacle& obs) {
    dynamic_obstacles_.push_back(obs);
}

void CollisionChecker::remove_obstacle(const std::string& name) {
    obstacles_.erase(
        remove_if(obstacles_.begin(), obstacles_.end(),
                  [&name](const Obstacle& o) { return o.name == name; }),
        obstacles_.end());
    dynamic_obstacles_.erase(
        remove_if(dynamic_obstacles_.begin(), dynamic_obstacles_.end(),
                  [&name](const Obstacle& o) { return o.name == name; }),
        dynamic_obstacles_.end());
}

void CollisionChecker::clear_obstacles() {
    obstacles_.clear();
    dynamic_obstacles_.clear();
}

void CollisionChecker::update_dynamic_obstacles(double current_time) {
    for (auto& obs : dynamic_obstacles_) {
        if (obs.predict_position) {
            obs.position = obs.predict_position(current_time);
        }
    }
}

double CollisionChecker::distance_3d(const array<double, 3>& a,
                                   const array<double, 3>& b) {
    double dx = a[0] - b[0];
    double dy = a[1] - b[1];
    double dz = a[2] - b[2];
    return sqrt(dx*dx + dy*dy + dz*dz);
}

bool CollisionChecker::sphere_collision(const array<double, 3>& p1, double r1,
                                       const array<double, 3>& p2, double r2) {
    return distance_3d(p1, p2) < (r1 + r2);
}

bool CollisionChecker::sphere_box_collision(const array<double, 3>& sphere_pos, double radius,
                                            const array<double, 3>& box_center,
                                            const array<double, 3>& box_size) {
    array<double, 3> closest;
    for (int i = 0; i < 3; ++i) {
        closest[i] = max(box_center[i] - box_size[i]/2,
                        min(sphere_pos[i], box_center[i] + box_size[i]/2));
    }
    return distance_3d(sphere_pos, closest) < radius;
}

double CollisionChecker::compute_arm_extent(const JointValue& joints) {
    double extent = 0;
    for (int i = 0; i < 6; ++i) {
        extent += abs(joints.jVal[i]) * 100;
    }
    return min(extent, 800.0);
}

CollisionCheckResult CollisionChecker::check_collision(
    const JointValue& left_joints,
    const JointValue& right_joints,
    double lift_position,
    double lookahead_time) {

    CollisionCheckResult result;

    result.joint_limit_violation = !check_joint_limits(left_joints, right_joints, lift_position);
    result.self_collision = check_self_collision(left_joints, right_joints);
    result.collision = result.self_collision || result.environment_collision;

    if (result.collision) {
        result.risk = CollisionCheckResult::RiskLevel::DANGER;
    } else if (result.distance_to_collision < caution_distance_) {
        result.risk = CollisionCheckResult::RiskLevel::CAUTION;
    } else {
        result.risk = CollisionCheckResult::RiskLevel::SAFE;
    }

    return result;
}

bool CollisionChecker::check_self_collision(
    const JointValue& left_joints,
    const JointValue& right_joints) {
    double left_sum = 0, right_sum = 0;
    for (int i = 0; i < 6; ++i) {
        left_sum += abs(left_joints.jVal[i]);
        right_sum += abs(right_joints.jVal[i]);
    }

    if (left_sum > 3.0 && right_sum > 3.0) {
        double phase_left = left_joints.jVal[0] * left_joints.jVal[1];
        double phase_right = right_joints.jVal[0] * right_joints.jVal[1];
        if (phase_left * phase_right < 0) {
            return true;
        }
    }
    return false;
}

bool CollisionChecker::check_end_effector_collision(
    const CartesianPose& left_ee_pose,
    const CartesianPose& right_ee_pose) {
    double dx = left_ee_pose.tran.x - right_ee_pose.tran.x;
    double dy = left_ee_pose.tran.y - right_ee_pose.tran.y;
    double dz = left_ee_pose.tran.z - right_ee_pose.tran.z;
    double dist = sqrt(dx*dx + dy*dy + dz*dz);

    return dist < safety_distance_;
}

bool CollisionChecker::check_joint_limits(
    const JointValue& left_joints,
    const JointValue& right_joints,
    double lift_position) {

    for (int i = 0; i < 6; ++i) {
        if (left_joints.jVal[i] < JOINT_MIN || left_joints.jVal[i] > JOINT_MAX)
            return false;
        if (right_joints.jVal[i] < JOINT_MIN || right_joints.jVal[i] > JOINT_MAX)
            return false;
    }

    if (lift_position < LIFT_MIN || lift_position > LIFT_MAX)
        return false;

    return true;
}

array<double, 3> CollisionChecker::compute_avoidance_direction(
    const CartesianPose& current_ee_pose,
    const string& obstacle_name) {

    array<double, 3> direction = {0, 0, 0};

    for (const auto& obs : obstacles_) {
        if (obs.name == obstacle_name) {
            double dx = current_ee_pose.tran.x - obs.position[0];
            double dy = current_ee_pose.tran.y - obs.position[1];
            double dz = current_ee_pose.tran.z - obs.position[2];
            double dist = sqrt(dx*dx + dy*dy + dz*dz);
            if (dist > 0.1) {
                direction = {dx/dist, dy/dist, dz/dist};
            }
            break;
        }
    }

    return direction;
}

bool CollisionChecker::check_path_collision(
    const JointValue& start_left,
    const JointValue& end_left,
    const JointValue& start_right,
    const JointValue& end_right,
    double lift_start,
    double lift_end,
    int num_samples) {

    for (int i = 0; i <= num_samples; ++i) {
        double t = static_cast<double>(i) / num_samples;

        JointValue left_sample, right_sample;
        double lift_sample;

        for (int j = 0; j < 6; ++j) {
            left_sample.jVal[j] = start_left.jVal[j] + t * (end_left.jVal[j] - start_left.jVal[j]);
            right_sample.jVal[j] = start_right.jVal[j] + t * (end_right.jVal[j] - start_right.jVal[j]);
        }
        lift_sample = lift_start + t * (lift_end - lift_start);

        if (check_self_collision(left_sample, right_sample)) {
            return true;
        }
        if (!check_joint_limits(left_sample, right_sample, lift_sample)) {
            return true;
        }
    }

    return false;
}
