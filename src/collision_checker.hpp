/*
 * File: collision_checker.hpp
 * Purpose: 简化碰撞检测层
 * 功能:
 *   1. 自身碰撞检测 (两臂之间)
 *   2. 环境障碍检测
 *   3. 关节限位检测
 * 注意: 这是简化版,适合静态/半动态场景
 *       完整版需要MoveIt或类似规划器
 */

#ifndef COLLISION_CHECKER_HPP
#define COLLISION_CHECKER_HPP

#include <vector>
#include <array>
#include <memory>
#include "JAKAZuRobot.h"
#include "jktypes.h"

/**
 * 障碍物信息
 */
struct Obstacle {
    std::string name;
    std::array<double, 3> position;   // 中心位置 (mm)
    std::array<double, 3> size;       // 尺寸 (mm) [x, y, z] 或半径
    enum class Type { BOX, SPHERE, CYLINDER } type;
    bool is_dynamic = false;          // 是否动态障碍

    // 用于动态障碍的预测位置回调
    std::function<std::array<double, 3>(double time)> predict_position;
};

/**
 * 碰撞检测结果
 */
struct CollisionCheckResult {
    bool collision = false;
    bool self_collision = false;
    bool environment_collision = false;
    bool joint_limit_violation = false;

    std::string colliding_pair;       // 碰撞对描述
    double distance_to_collision = 0; // 到碰撞的距离 (mm)

    // 碰撞风险等级
    enum class RiskLevel { SAFE, CAUTION, DANGER } risk;
};

/**
 * 简化碰撞检测器
 */
class CollisionChecker {
public:
    CollisionChecker();

    /*
     * ================================
     * 障碍物管理
     * ================================
     */

    /**
     * @brief 添加静态障碍物
     */
    void add_static_obstacle(const Obstacle& obs);

    /**
     * @brief 添加动态障碍物
     */
    void add_dynamic_obstacle(const Obstacle& obs);

    /**
     * @brief 移除障碍物
     */
    void remove_obstacle(const std::string& name);

    /**
     * @brief 清空所有障碍物
     */
    void clear_obstacles();

    /**
     * @brief 更新动态障碍位置
     */
    void update_dynamic_obstacles(double current_time);

    /*
     * ================================
     * 碰撞检测
     * ================================
     */

    /**
     * @brief 检测双臂+升降柱的碰撞状态
     * @param left_joints 左臂关节角
     * @param right_joints 右臂关节角
     * @param lift_position 升降柱位置 (mm)
     * @param lookahead_time 预测时间 (s),用于动态障碍
     * @return 碰撞检测结果
     */
    CollisionCheckResult check_collision(
        const JointValue& left_joints,
        const JointValue& right_joints,
        double lift_position,
        double lookahead_time = 0);

    /**
     * @brief 快速碰撞检测 (仅自身碰撞)
     */
    bool check_self_collision(
        const JointValue& left_joints,
        const JointValue& right_joints);

    /**
     * @brief 末端与环境碰撞检测
     */
    bool check_end_effector_collision(
        const CartesianPose& left_ee_pose,
        const CartesianPose& right_ee_pose);

    /**
     * @brief 检测关节限位
     */
    bool check_joint_limits(
        const JointValue& left_joints,
        const JointValue& right_joints,
        double lift_position);

    /*
     * ================================
     * 避障辅助
     * ================================
     */

    /**
     * @brief 计算避障方向 (梯度下降方向)
     */
    std::array<double, 3> compute_avoidance_direction(
        const CartesianPose& current_ee_pose,
        const std::string& obstacle_name);

    /**
     * @brief 检查路径是否有碰撞 (采样检测)
     */
    bool check_path_collision(
        const JointValue& start_left,
        const JointValue& end_left,
        const JointValue& start_right,
        const JointValue& end_right,
        double lift_start,
        double lift_end,
        int num_samples = 10);

    /*
     * ================================
     * 碰撞阈值配置
     * ================================
     */

    void set_safety_distance(double dist) { safety_distance_ = dist; }
    void set_caution_distance(double dist) { caution_distance_ = dist; }

    // 获取当前所有障碍物
    const std::vector<Obstacle>& obstacles() const { return obstacles_; }

private:
    // 双臂连杆简化模型检测
    double compute_arm_extent(const JointValue& joints);

    // 两点距离
    double distance_3d(const std::array<double, 3>& a,
                       const std::array<double, 3>& b);

    // 球-球碰撞
    bool sphere_collision(const std::array<double, 3>& p1, double r1,
                         const std::array<double, 3>& p2, double r2);

    // 球-盒碰撞
    bool sphere_box_collision(const std::array<double, 3>& sphere_pos, double radius,
                            const std::array<double, 3>& box_center,
                            const std::array<double, 3>& box_size);

    std::vector<Obstacle> obstacles_;
    std::vector<Obstacle> dynamic_obstacles_;

    double safety_distance_ = 30.0;   // 安全距离 (mm)
    double caution_distance_ = 60.0; // 警戒距离 (mm)

    // 关节限位 (示例值,实际从URDF读取)
    static constexpr double LIFT_MIN = 0.0;
    static constexpr double LIFT_MAX = 1200.0;
    static constexpr double JOINT_MIN = -2.09;
    static constexpr double JOINT_MAX = 2.09;
};

#endif  // COLLISION_CHECKER_HPP
