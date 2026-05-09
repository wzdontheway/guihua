/*
 * File: whole_body_kinematics.hpp
 * Purpose: 全身运动学 - 双臂+升降柱联合求解
 * 核心思路:
 *   升降柱不是单独控制,而是作为全身IK的一个自由度
 *   统一求解双臂+升降柱的逆运动学
 */

#ifndef WHOLE_BODY_KINEMATICS_HPP
#define WHOLE_BODY_KINEMATICS_HPP

#include <array>
#include "JAKAZuRobot.h"

/**
 * 全身运动学配置
 */
struct WholeBodyConfig {
    // 左臂基座位置 (相对于升降柱顶部)
    std::array<double, 3> left_arm_base_offset{0, 350, 0};   // Y+ 左臂
    // 右臂基座位置 (相对于升降柱顶部)
    std::array<double, 3> right_arm_base_offset{0, -350, 0};  // Y- 右臂

    // 升降柱范围
    double lift_min = 0.0;      // mm
    double lift_max = 1200.0;   // mm

    // IK求解参数
    int max_iterations = 100;
    double tolerance = 1e-3;   // mm/rad
    double step_size = 0.5;
};

/**
 * 全身关节状态
 */
struct WholeBodyJoints {
    JointValue left_arm;    // 左臂 6关节
    JointValue right_arm;   // 右臂 6关节
    double lift_position;  // 升降柱位置 (mm)

    // 工厂方法
    static WholeBodyJoints zero() {
        WholeBodyJoints wb;
        for (int i = 0; i < 6; ++i) {
            wb.left_arm.jVal[i] = 0;
            wb.right_arm.jVal[i] = 0;
        }
        wb.lift_position = 0;
        return wb;
    }
};

/**
 * 全身笛卡尔状态
 */
struct WholeBodyCartesian {
    CartesianPose left_ee;   // 左臂末端
    CartesianPose right_ee;   // 右臂末端
    CartesianPose center;     // 两臂中点 (virtual)
    std::array<double, 3> lift_position_3d; // 升降柱位置
};

/**
 * 全身运动学求解器
 */
class WholeBodyKinematics {
public:
    explicit WholeBodyKinematics(JAKAZuRobot& robot)
        : robot_(robot), config_(WholeBodyConfig()) {}

    /*
     * ================================
     * 正运动学
     * ================================
     */

    /**
     * @brief 正运动学: 关节 -> 笛卡尔
     * @param joints 全身关节状态
     * @return 笛卡尔状态
     */
    WholeBodyCartesian forward(const WholeBodyJoints& joints);

    /**
     * @brief 获取两臂中点位置
     */
    std::array<double, 3> compute_midpoint(const WholeBodyJoints& joints);

    /**
     * @brief 获取两臂中点姿态
     */
    CartesianPose compute_midpoint_orientation(const WholeBodyJoints& joints);

    /*
     * ================================
     * 逆运动学
     * ================================
     */

    /**
     * @brief 全身逆解: 给定目标末端位姿,求解关节
     * @param target_left 左臂目标末端
     * @param target_right 右臂目标末端
     * @param current_joints 当前关节状态
     * @param lift_target 升降柱目标位置 (可选)
     * @return 求解后的关节状态 (失败时返回false)
     */
    bool inverse(
        const CartesianPose& target_left,
        const CartesianPose& target_right,
        const WholeBodyJoints& current_joints,
        WholeBodyJoints& output,
        double lift_target = -1);  // -1表示不控制升降柱

    /**
     * @brief 中点逆解: 给定中点和偏移,求解双臂关节
     * @param midpoint 中点目标
     * @param radius 两臂到中点的距离
     * @param current_joints 当前关节
     * @param output 输出关节
     */
    bool inverse_midpoint(
        const CartesianPose& midpoint,
        double radius,
        const WholeBodyJoints& current_joints,
        WholeBodyJoints& output);

    /**
     * @brief 单步迭代求解 (用于数值IK)
     */
    bool solve_iteration(
        const CartesianPose& target_left,
        const CartesianPose& target_right,
        WholeBodyJoints& joints);

    /*
     * ================================
     * 协同约束求解
     * ================================
     */

    /**
     * @brief 带相对位姿约束的逆解
     * @param target_center 目标中心点
     * @param relative_pose 右臂相对于左臂的位姿
     * @param current_joints 当前关节
     * @param output 输出关节
     */
    bool inverse_with_constraint(
        const CartesianPose& target_center,
        const std::array<double, 6>& relative_pose,
        const WholeBodyJoints& current_joints,
        WholeBodyJoints& output);

    /*
     * ================================
     * 碰撞相关
     * ================================
     */

    /**
     * @brief 计算雅可比矩阵 (用于避障梯度)
     */
    void compute_jacobian(
        const WholeBodyJoints& joints,
        double jacobian[6][13]);  // 6x13 (6末端 x 13自由度)

    /**
     * @brief 计算避障梯度
     */
    std::array<double, 13> compute_collision_gradient(
        const WholeBodyJoints& joints,
        const std::array<double, 3>& obstacle_pos);

    /*
     * ================================
     * 配置
     * ================================
     */
    void set_config(const WholeBodyConfig& config) { config_ = config; }
    const WholeBodyConfig& config() const { return config_; }

private:
    JAKAZuRobot& robot_;
    WholeBodyConfig config_;

    // 内部: 调用SDK求解单臂IK
    bool solve_single_arm_ik(unsigned char robot_id,
                            const CartesianPose& target,
                            const JointValue& current_joints,
                            JointValue& output);
};

#endif  // WHOLE_BODY_KINEMATICS_HPP
