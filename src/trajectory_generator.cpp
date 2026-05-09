/*
 * File: trajectory_generator.cpp
 */

#include "trajectory_generator.hpp"
#include <algorithm>

using namespace std;

array<double, 3> TrajectoryGenerator::point_on_circle(
    const CircleParameters& params, double angle) {
    // 在圆平面内计算正交基
    array<double, 3> n = params.plane_normal;
    double n_len = sqrt(n[0]*n[0] + n[1]*n[1] + n[2]*n[2]);
    n[0] /= n_len; n[1] /= n_len; n[2] /= n_len;

    // 找一个不平行于n的向量u0
    array<double, 3> u0 = {1, 0, 0};
    if (fabs(n[0]) > 0.9) u0 = {0, 1, 0};

    // 正交化: u = u0 - (u0·n)n
    array<double, 3> u;
    double dot = u0[0]*n[0] + u0[1]*n[1] + u0[2]*n[2];
    u[0] = u0[0] - dot*n[0];
    u[1] = u0[1] - dot*n[1];
    u[2] = u0[2] - dot*n[2];
    double u_len = sqrt(u[0]*u[0] + u[1]*u[1] + u[2]*u[2]);
    u[0] /= u_len; u[1] /= u_len; u[2] /= u_len;

    // v = n × u
    array<double, 3> v = {n[1]*u[2] - n[2]*u[1],
                          n[2]*u[0] - n[0]*u[2],
                          n[0]*u[1] - n[1]*u[0]};

    double total_angle = params.start_angle + angle;
    return {
        params.center[0] + params.radius * (cos(total_angle)*u[0] + sin(total_angle)*v[0]),
        params.center[1] + params.radius * (cos(total_angle)*u[1] + sin(total_angle)*v[1]),
        params.center[2] + params.radius * (cos(total_angle)*u[2] + sin(total_angle)*v[2])
    };
}

vector<TaskSpacePoint> TrajectoryGenerator::generate_circle(
    const CircleParameters& params, double duration) {

    vector<TaskSpacePoint> points;
    int n = params.num_points > 0 ? params.num_points : 100;
    points.reserve(n);

    for (int i = 0; i <= n; ++i) {
        double t = static_cast<double>(i) / n;
        double angle = params.start_angle + t * (params.end_angle - params.start_angle);
        auto pos = point_on_circle(params, angle);

        TaskSpacePoint p;
        p.x = pos[0];
        p.y = pos[1];
        p.z = pos[2];
        p.rx = 0; p.ry = 0; p.rz = 0;
        p.time = t * duration;
        points.push_back(p);
    }

    return points;
}

vector<TaskSpacePoint> TrajectoryGenerator::generate_line(
    const TaskSpacePoint& start,
    const TaskSpacePoint& end,
    int num_points,
    double duration,
    bool constant_orientation) {

    vector<TaskSpacePoint> points;
    points.reserve(num_points);

    for (int i = 0; i <= num_points; ++i) {
        double t = static_cast<double>(i) / num_points;
        TaskSpacePoint p;
        p.x = start.x + t * (end.x - start.x);
        p.y = start.y + t * (end.y - start.y);
        p.z = start.z + t * (end.z - start.z);

        if (constant_orientation) {
            p.rx = start.rx; p.ry = start.ry; p.rz = start.rz;
        } else {
            p.rx = start.rx + t * (end.rx - start.rx);
            p.ry = start.ry + t * (end.ry - start.ry);
            p.rz = start.rz + t * (end.rz - start.rz);
        }
        p.time = t * duration;
        points.push_back(p);
    }

    return points;
}

vector<TaskSpacePoint> TrajectoryGenerator::generate_spiral(
    const array<double, 3>& center,
    double radius,
    double height,
    double num_revolutions,
    int num_points,
    double duration) {

    vector<TaskSpacePoint> points;
    points.reserve(num_points);

    for (int i = 0; i <= num_points; ++i) {
        double t = static_cast<double>(i) / num_points;
        double angle = t * num_revolutions * 2 * M_PI;
        double z = t * height;

        TaskSpacePoint p;
        p.x = center[0] + radius * cos(angle);
        p.y = center[1] + radius * sin(angle);
        p.z = center[2] + z;
        p.rx = 0; p.ry = 0; p.rz = angle;
        p.time = t * duration;
        points.push_back(p);
    }

    return points;
}

vector<TaskSpacePoint> TrajectoryGenerator::time_parameterize(
    const vector<TaskSpacePoint>& raw_points,
    double max_velocity,
    double max_acceleration) {

    if (raw_points.size() < 2) return raw_points;

    vector<TaskSpacePoint> result;
    result.reserve(raw_points.size());

    result.push_back(raw_points[0]);
    result[0].time = 0;

    double accumulated_time = 0;

    for (size_t i = 1; i < raw_points.size(); ++i) {
        const auto& prev = raw_points[i - 1];
        const auto& curr = raw_points[i];

        double dx = curr.x - prev.x;
        double dy = curr.y - prev.y;
        double dz = curr.z - prev.z;
        double dist = sqrt(dx*dx + dy*dy + dz*dz);

        double segment_time = dist / max_velocity;
        accumulated_time += segment_time;

        TaskSpacePoint p = curr;
        p.time = accumulated_time;
        result.push_back(p);
    }

    return result;
}

array<double, 3> TrajectoryGenerator::interpolate_rpy(
    const array<double, 3>& start,
    const array<double, 3>& end,
    double t) {
    return {
        start[0] + t * (end[0] - start[0]),
        start[1] + t * (end[1] - start[1]),
        start[2] + t * (end[2] - start[2])
    };
}

void TrajectoryGenerator::smooth_orientations(vector<TaskSpacePoint>& points) {
    if (points.size() < 3) return;

    for (size_t i = 1; i < points.size() - 1; ++i) {
        points[i].rx = (points[i-1].rx + points[i].rx + points[i+1].rx) / 3.0;
        points[i].ry = (points[i-1].ry + points[i].ry + points[i+1].ry) / 3.0;
        points[i].rz = (points[i-1].rz + points[i].rz + points[i+1].rz) / 3.0;
    }
}

pair<vector<TaskSpacePoint>, vector<TaskSpacePoint>>
TrajectoryGenerator::generate_dual_arm_circle(
    const array<double, 3>& center,
    double radius,
    const array<double, 3>& left_offset,
    const array<double, 3>& right_offset,
    int num_points,
    double duration) {

    CircleParameters params;
    params.center = center;
    params.radius = radius;
    params.num_points = num_points;

    vector<TaskSpacePoint> left_traj, right_traj;

    for (int i = 0; i <= num_points; ++i) {
        double t = static_cast<double>(i) / num_points;
        double angle = t * 2 * M_PI;
        double x = center[0] + radius * cos(angle);
        double y = center[1] + radius * sin(angle);
        double z = center[2];

        TaskSpacePoint lp, rp;
        lp.x = x + left_offset[0];
        lp.y = y + left_offset[1];
        lp.z = z + left_offset[2];
        lp.rx = 0; lp.ry = 0; lp.rz = 0;
        lp.time = t * duration;

        rp.x = x + right_offset[0];
        rp.y = y + right_offset[1];
        rp.z = z + right_offset[2];
        rp.rx = 0; rp.ry = 0; rp.rz = 0;
        rp.time = t * duration;

        left_traj.push_back(lp);
        right_traj.push_back(rp);
    }

    return {left_traj, right_traj};
}

pair<vector<TaskSpacePoint>, vector<TaskSpacePoint>>
TrajectoryGenerator::generate_bimanual_grasp_trajectory(
    const vector<TaskSpacePoint>& box_trajectory,
    const array<double, 6>& left_grasp_offset,
    const array<double, 6>& right_grasp_offset) {

    vector<TaskSpacePoint> left_traj, right_traj;
    left_traj.reserve(box_trajectory.size());
    right_traj.reserve(box_trajectory.size());

    for (const auto& box : box_trajectory) {
        TaskSpacePoint lp;
        lp.x = box.x + left_grasp_offset[0];
        lp.y = box.y + left_grasp_offset[1];
        lp.z = box.z + left_grasp_offset[2];
        lp.rx = box.rx + left_grasp_offset[3];
        lp.ry = box.ry + left_grasp_offset[4];
        lp.rz = box.rz + left_grasp_offset[5];
        lp.time = box.time;
        left_traj.push_back(lp);

        TaskSpacePoint rp;
        rp.x = box.x + right_grasp_offset[0];
        rp.y = box.y + right_grasp_offset[1];
        rp.z = box.z + right_grasp_offset[2];
        rp.rx = box.rx + right_grasp_offset[3];
        rp.ry = box.ry + right_grasp_offset[4];
        rp.rz = box.rz + right_grasp_offset[5];
        rp.time = box.time;
        right_traj.push_back(rp);
    }

    return {left_traj, right_traj};
}

double TrajectoryGenerator::max_distance_between_trajectories(
    const vector<TaskSpacePoint>& traj1,
    const vector<TaskSpacePoint>& traj2) {

    double max_dist = 0;
    size_t n = min(traj1.size(), traj2.size());

    for (size_t i = 0; i < n; ++i) {
        double dx = traj1[i].x - traj2[i].x;
        double dy = traj1[i].y - traj2[i].y;
        double dz = traj1[i].z - traj2[i].z;
        double dist = sqrt(dx*dx + dy*dy + dz*dz);
        max_dist = max(max_dist, dist);
    }

    return max_dist;
}

double TrajectoryGenerator::min_pass_distance(
    const vector<TaskSpacePoint>& traj,
    const array<double, 3>& obstacle_pos,
    double obstacle_radius) {

    double min_dist = 1e9;

    for (const auto& p : traj) {
        double dx = p.x - obstacle_pos[0];
        double dy = p.y - obstacle_pos[1];
        double dz = p.z - obstacle_pos[2];
        double dist = sqrt(dx*dx + dy*dy + dz*dz) - obstacle_radius;
        min_dist = min(min_dist, dist);
    }

    return min_dist;
}
