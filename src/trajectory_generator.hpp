/*
 * File: trajectory_generator.hpp
 * Purpose: 任务空间轨迹生成器
 * 支持: 圆、直线、插值、姿态平滑
 */

#ifndef TRAJECTORY_GENERATOR_HPP
#define TRAJECTORY_GENERATOR_HPP

#include <vector>
#include <array>
#include <cmath>
#include "JAKAZuRobot.h"

/**
 * 轨迹点 (任务空间)
 */
struct TaskSpacePoint {
    double x, y, z;           // 位置 (mm)
    double rx, ry, rz;       // 姿态 RPY (rad)
    double time;              // 时间戳 (s)

    CartesianPose to_cartesian() const {
        CartesianPose p;
        p.tran.x = x;
        p.tran.y = y;
        p.tran.z = z;
        p.rpy.rx = rx;
        p.rpy.ry = ry;
        p.rpy.rz = rz;
        return p;
    }

    static TaskSpacePoint from_cartesian(const CartesianPose& cart, double t = 0) {
        TaskSpacePoint p;
        p.x = cart.tran.x;
        p.y = cart.tran.y;
        p.z = cart.tran.z;
        p.rx = cart.rpy.rx;
        p.ry = cart.rpy.ry;
        p.rz = cart.rpy.rz;
        p.time = t;
        return p;
    }
};

/**
 * 圆轨迹参数
 */
struct CircleParameters {
    std::array<double, 3> center;      // 圆心
    std::array<double, 3> plane_normal; // 平面法向量
    double radius;                     // 半径
    double start_angle;                // 起始角度 (rad)
    double end_angle;                  // 终止角度 (rad)
    int num_points;                    // 轨迹点数

    CircleParameters()
        : center{0, 0, 0}
        , plane_normal{0, 0, 1}
        , radius(100)
        , start_angle(0)
        , end_angle(6.28318)  // 2*PI
        , num_points(100) {}
};

/**
 * 轨迹生成器
 */
class TrajectoryGenerator {
public:
    TrajectoryGenerator() = default;

    /*
     * ================================
     * 基础轨迹生成
     * ================================
     */

    /**
     * @brief 生成圆轨迹
     * @param params 圆参数
     * @param duration 总时长 (s)
     * @return 任务空间轨迹点序列
     */
    static std::vector<TaskSpacePoint> generate_circle(
        const CircleParameters& params,
        double duration);

    /**
     * @brief 生成线段轨迹 (带姿态约束)
     * @param start 起点
     * @param end 终点
     * @param num_points 点数
     * @param duration 总时长
     * @param constant_orientation 姿态保持方式 (true=保持起点姿态,false=插值)
     */
    static std::vector<TaskSpacePoint> generate_line(
        const TaskSpacePoint& start,
        const TaskSpacePoint& end,
        int num_points,
        double duration,
        bool constant_orientation = false);

    /**
     * @brief 生成螺旋轨迹 (圆+Z向)
     * @param center 圆心
     * @param radius 半径
     * @param height 总高度
     * @param num_revolutions 圈数
     * @param num_points 总点数
     * @param duration 总时长
     */
    static std::vector<TaskSpacePoint> generate_spiral(
        const std::array<double, 3>& center,
        double radius,
        double height,
        double num_revolutions,
        int num_points,
        double duration);

    /**
     * @brief 时间参数化: 根据速度约束重新分布轨迹点
     * @param raw_points 原始轨迹点 (等间距)
     * @param max_velocity 最大速度 (mm/s 或 rad/s)
     * @param max_acceleration 最大加速度 (mm/s^2 或 rad/s^2)
     * @return 带实际时间戳的轨迹点
     */
    static std::vector<TaskSpacePoint> time_parameterize(
        const std::vector<TaskSpacePoint>& raw_points,
        double max_velocity,
        double max_acceleration);

    /*
     * ================================
     * 姿态插值
     * ================================
     */

    /**
     * @brief RPY姿态线性插值
     */
    static std::array<double, 3> interpolate_rpy(
        const std::array<double, 3>& start,
        const std::array<double, 3>& end,
        double t);  // t in [0, 1]

    /**
     * @brief 姿态平滑 (避免奇异)
     */
    static void smooth_orientations(std::vector<TaskSpacePoint>& points);

    /*
     * ================================
     * 双臂协同轨迹生成
     * ================================
     */

    /**
     * @brief 生成双手中点圆轨迹
     * @param center 中点圆心
     * @param radius 半径
     * @param left_offset 左臂相对于中点的偏移
     * @param right_offset 右臂相对于中点的偏移
     * @param num_points 点数
     * @param duration 总时长
     * @return 左右臂轨迹
     */
    static std::pair<std::vector<TaskSpacePoint>, std::vector<TaskSpacePoint>>
    generate_dual_arm_circle(
        const std::array<double, 3>& center,
        double radius,
        const std::array<double, 3>& left_offset,
        const std::array<double, 3>& right_offset,
        int num_points,
        double duration);

    /**
     * @brief 生成搬运箱子的紧耦合轨迹
     * @param box_trajectory 箱子(参考点)轨迹
     * @param left_grasp_offset 左夹爪相对箱子偏移
     * @param right_grasp_offset 右夹爪相对箱子偏移
     * @return 左右臂轨迹
     */
    static std::pair<std::vector<TaskSpacePoint>, std::vector<TaskSpacePoint>>
    generate_bimanual_grasp_trajectory(
        const std::vector<TaskSpacePoint>& box_trajectory,
        const std::array<double, 6>& left_grasp_offset,
        const std::array<double, 6>& right_grasp_offset);

    /*
     * ================================
     * 碰撞检测辅助
     * ================================
     */

    /**
     * @brief 计算两轨迹点之间的最大距离 (用于碰撞风险评估)
     */
    static double max_distance_between_trajectories(
        const std::vector<TaskSpacePoint>& traj1,
        const std::vector<TaskSpacePoint>& traj2);

    /**
     * @brief 计算轨迹的最小通过距离
     */
    static double min_pass_distance(
        const std::vector<TaskSpacePoint>& traj,
        const std::array<double, 3>& obstacle_pos,
        double obstacle_radius);

private:
    // 计算圆上某角度对应的点
    static std::array<double, 3> point_on_circle(
        const CircleParameters& params,
        double angle);
};

#endif  // TRAJECTORY_GENERATOR_HPP
