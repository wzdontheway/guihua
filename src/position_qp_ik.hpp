/**
 * @file position_qp_ik.hpp
 * @brief 位置QP-IK求解器：基于SDK运动学 + QP迭代优化
 *
 * 思路：
 * 1. 用SDK的kine_forward计算当前末端位置
 * 2. 用数值法计算雅可比矩阵（3×7）
 * 3. QP迭代优化：主要任务到达目标位置，次要任务优化关节限位
 *
 * 零空间：7-3=4维，用于关节限位优化
 */

#ifndef POSITION_QP_IK_HPP
#define POSITION_QP_IK_HPP

#include <JAKAZuRobot.h>
#include <Eigen/Dense>
#include <vector>
#include <cmath>

namespace qp_ik {

// 关节限位结构
struct JointLimits {
    std::vector<double> q_min;  // 关节角度下限 (rad)
    std::vector<double> q_max;  // 关节角度上限 (rad)
    std::vector<double> dq_max; // 关节速度上限 (rad/s)

    JointLimits() {
        // JAKA 7轴关节限位默认值
        // 这些值需要根据你的机器人标定
        q_min = {-2.88, -2.02, -2.53, -2.88, -2.53, -2.66, -2.53};
        q_max = { 2.88,  2.02,  2.53,  2.88,  2.53,  2.66,  2.53};
        dq_max = {2.0, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0};  // rad/s
    }
};

// 目标点结构
struct TargetPose3D {
    double x, y, z;  // 目标位置 (mm)
    // 姿态不控制，让零空间自动调整
};

// 求解结果
struct QPIKResult {
    std::vector<double> q_solution;  // 最终关节角
    bool converged;                   // 是否收敛
    int iterations;                  // 迭代次数
    double position_error_mm;         // 最终位置误差 (mm)
    double min_joint_margin;          // 最小关节限位裕度 (rad)
};

class PositionQPIKSolver {
public:
    PositionQPIKSolver(JAKAZuRobot& robot, const JointLimits& limits)
        : robot_(robot), limits_(limits), dof_(7) {}

    /**
     * @brief 位置QP-IK求解
     * @param target_pos 目标位置 (x, y, z) 单位mm
     * @param q_init 初始关节角（最好用当前关节角作为seed）
     * @param max_iterations 最大迭代次数
     * @param tolerance_mm 位置误差容限 (mm)
     * @return QPIKResult 求解结果
     */
    QPIKResult solve(
        const TargetPose3D& target_pos,
        const std::vector<double>& q_init,
        int max_iterations = 100,
        double tolerance_mm = 0.5) {

        QPIKResult result;
        result.q_solution = q_init;
        result.converged = false;
        result.iterations = 0;

        std::vector<double> q = q_init;
        double learning_rate = 0.5;

        for (int iter = 0; iter < max_iterations; iter++) {
            result.iterations++;

            // 1. 计算当前末端位置（调用SDK的kine_forward）
            CartesianPose current_pose;
            robot_.kine_forward(convert_to_jointvalue(q), &current_pose);

            Eigen::Vector3d current_pos(
                current_pose.tran.x,
                current_pose.tran.y,
                current_pose.tran.z
            );

            // 2. 计算位置误差
            Eigen::Vector3d target_vec(target_pos.x, target_pos.y, target_pos.z);
            Eigen::Vector3d error = target_vec - current_pos;
            double pos_error_mm = error.norm();

            result.position_error_mm = pos_error_mm;

            // 3. 检查收敛
            if (pos_error_mm < tolerance_mm) {
                result.converged = true;
                result.q_solution = q;
                break;
            }

            // 4. 计算雅可比矩阵（数值法）
            Eigen::Matrix3Xd J = compute_jacobian_numerical(q);

            // 5. 主要任务：雅可比转置法更新（向目标位置移动）
            Eigen::VectorXd dq_main = J.colPivHouseholderQr().solve(error);

            // 6. 次要任务：零空间投影（关节限位优化）
            // 计算零空间投影矩阵: P_null = I - J^T(JJ^T)^{-1}J
            Eigen::MatrixXd JJT = J * J.transpose();
            Eigen::MatrixXd J_pinv = J.transpose() * JJT.inverse();  // 伪逆
            Eigen::MatrixXd P_null = Eigen::MatrixXd::Identity(dof_, dof_) - J_pinv * J;

            // 关节限位优化目标：让关节角往中间靠
            Eigen::VectorXd q_mid(dof_), dq_null(dof_);
            for (int i = 0; i < dof_; i++) {
                q_mid(i) = (limits_.q_min[i] + limits_.q_max[i]) / 2.0;
            }
            dq_null = P_null * (q_mid - Eigen::Map<Eigen::VectorXd>(q.data(), dof_));

            // 7. 组合更新（主要任务 + 权重*次要任务）
            double null_space_weight = 0.1;  // 可调
            Eigen::VectorXd dq = dq_main + null_space_weight * dq_null;

            // 8. 更新关节角
            for (int i = 0; i < dof_; i++) {
                q[i] += dq(i) * learning_rate;
            }

            // 9. 关节限位clamping
            clamp_joint_limits(q);
        }

        // 计算最小关节限位裕度
        result.min_joint_margin = compute_min_joint_margin(q);
        result.q_solution = q;

        return result;
    }

private:
    JAKAZuRobot& robot_;
    JointLimits limits_;
    int dof_;

    /**
     * @brief 计算数值雅可比矩阵（3×7）
     * @param q 当前关节角
     * @return J 雅可比矩阵
     */
    Eigen::Matrix3Xd compute_jacobian_numerical(const std::vector<double>& q) {
        const double eps = 0.001;  // 微扰动量

        Eigen::Matrix3Xd J(3, dof_);

        CartesianPose pose0;
        robot_.kine_forward(convert_to_jointvalue(q), &pose0);
        Eigen::Vector3d pos0(pose0.tran.x, pose0.tran.y, pose0.tran.z);

        for (int i = 0; i < dof_; i++) {
            std::vector<double> q_plus = q;
            q_plus[i] += eps;

            CartesianPose pose_plus;
            robot_.kine_forward(convert_to_jointvalue(q_plus), &pose_plus);
            Eigen::Vector3d pos_plus(pose_plus.tran.x, pose_plus.tran.y, pose_plus.tran.z);

            // 偏导数
            J.col(i) = (pos_plus - pos0) / eps;
        }

        return J;
    }

    /**
     * @brief 关节限位clamping
     */
    void clamp_joint_limits(std::vector<double>& q) {
        for (int i = 0; i < dof_; i++) {
            if (q[i] < limits_.q_min[i]) q[i] = limits_.q_min[i];
            if (q[i] > limits_.q_max[i]) q[i] = limits_.q_max[i];
        }
    }

    /**
     * @brief 计算最小关节限位裕度
     */
    double compute_min_joint_margin(const std::vector<double>& q) {
        double min_margin = 1e10;
        for (int i = 0; i < dof_; i++) {
            double margin_low = q[i] - limits_.q_min[i];
            double margin_high = limits_.q_max[i] - q[i];
            double margin = std::min(margin_low, margin_high);
            min_margin = std::min(min_margin, margin);
        }
        return min_margin;
    }

    /**
     * @brief 转换vector到JointValue
     */
    JointValue convert_to_jointvalue(const std::vector<double>& q) {
        JointValue jv;
        for (int i = 0; i < dof_ && i < 7; i++) {
            jv.jVal[i] = q[i];
        }
        return jv;
    }
};

/**
 * @brief 对比实验：SDK IK vs QP-IK
 */
struct ComparisonResult {
    // SDK IK结果
    bool sdk_success;
    std::vector<double> sdk_q;
    double sdk_pos_error_mm;
    double sdk_min_joint_margin;

    // QP-IK结果
    QPIKResult qp_result;
};

ComparisonResult compare_ik_methods(
    JAKAZuRobot& robot,
    const TargetPose3D& target,
    const std::vector<double>& q_current) {

    ComparisonResult result;

    // ============ 方法1：SDK 6DOF IK ============
    CartesianPose target_pose_6d;
    target_pose_6d.tran.x = target.x;
    target_pose_6d.tran.y = target.y;
    target_pose_6d.tran.z = target.z;
    // 姿态给一个固定值（随便给的）
    target_pose_6d.rpy.rx = 0.0;
    target_pose_6d.rpy.ry = 0.0;
    target_pose_6d.rpy.rz = 0.0;

    JointValue ref_pos = convert_to_jv(q_current);
    JointValue sdk_result;

    errno_t ret = robot.kine_inverse(0, &ref_pos, &target_pose_6d, &sdk_result);
    result.sdk_success = (ret == 0);

    if (result.sdk_success) {
        result.sdk_q.resize(7);
        for (int i = 0; i < 7; i++) result.sdk_q[i] = sdk_result.jVal[i];

        // 验证SDK IK结果
        CartesianPose check_pose;
        robot.kine_forward(&sdk_result, &check_pose);
        result.sdk_pos_error_mm = std::sqrt(
            std::pow(check_pose.tran.x - target.x, 2) +
            std::pow(check_pose.tran.y - target.y, 2) +
            std::pow(check_pose.tran.z - target.z, 2)
        );

        // 计算最小关节限位裕度
        JointLimits limits;
        result.sdk_min_joint_margin = compute_margin(sdk_result, limits);
    }

    // ============ 方法2：QP-IK ============
    JointLimits limits;
    PositionQPIKSolver solver(robot, limits);
    result.qp_result = solver.solve(target, q_current);

    return result;
}

}  // namespace qp_ik

#endif  // POSITION_QP_IK_HPP
