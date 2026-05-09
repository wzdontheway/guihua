/**
 * @file test_qp_ik.cpp
 * @brief 单臂位置QP-IK测试程序
 */

#include <JAKAZuRobot.h>
#include <Eigen/Dense>
#include <iostream>
#include <iomanip>
#include <cmath>
#include <chrono>
#include <string>

#define deg2rad(x) ((x) * M_PI / 180.0)
#define rad2deg(x) ((x) * 180.0 / M_PI)

using namespace std;

// 关节限位（JAKA 7轴）
const double Q_MIN[7] = {-2.88, -2.02, -2.53, -2.88, -2.53, -2.66, -2.53};
const double Q_MAX[7] = { 2.88,  2.02,  2.53,  2.88,  2.53,  2.66,  2.53};

// 雅可比矩阵计算（数值法）
Eigen::Matrix3Xd compute_jacobian_numerical(JAKAZuRobot& robot, const double q[7]) {
    const double eps = 0.001;
    Eigen::Matrix3Xd J(3, 7);

    JointValue qj;
    for (int i = 0; i < 7; i++) qj.jVal[i] = q[i];

    CartesianPose pose0;
    robot.kine_forward(&qj, &pose0);
    Eigen::Vector3d pos0(pose0.tran.x, pose0.tran.y, pose0.tran.z);

    for (int i = 0; i < 7; i++) {
        double q_plus[7];
        for (int j = 0; j < 7; j++) q_plus[j] = q[j];
        q_plus[i] += eps;

        JointValue qj_plus;
        for (int j = 0; j < 7; j++) qj_plus.jVal[j] = q_plus[j];

        CartesianPose pose_plus;
        robot.kine_forward(&qj_plus, &pose_plus);
        Eigen::Vector3d pos_plus(pose_plus.tran.x, pose_plus.tran.y, pose_plus.tran.z);

        J.col(i) = (pos_plus - pos0) / eps;
    }

    return J;
}

// 关节限位clamp
void clamp_joint(double q[7]) {
    for (int i = 0; i < 7; i++) {
        if (q[i] < Q_MIN[i]) q[i] = Q_MIN[i];
        if (q[i] > Q_MAX[i]) q[i] = Q_MAX[i];
    }
}

// 位置QP-IK求解（简化版，避免复杂矩阵运算）
bool solve_position_qp_ik(
    JAKAZuRobot& robot,
    double target_x, double target_y, double target_z,
    double q_init[7],
    double q_result[7],
    double& final_error_mm,
    int& iterations) {

    const double tolerance_mm = 0.5;
    const int max_iter = 200;
    const double alpha = 0.3;  // 学习率

    double q[7];
    for (int i = 0; i < 7; i++) q[i] = q_init[i];

    Eigen::Vector3d target(target_x, target_y, target_z);

    for (iterations = 0; iterations < max_iter; iterations++) {
        JointValue qj;
        for (int i = 0; i < 7; i++) qj.jVal[i] = q[i];

        CartesianPose pose;
        robot.kine_forward(&qj, &pose);
        Eigen::Vector3d current(pose.tran.x, pose.tran.y, pose.tran.z);

        Eigen::Vector3d error = target - current;
        double error_mm = error.norm();

        if (error_mm < tolerance_mm) {
            final_error_mm = error_mm;
            for (int i = 0; i < 7; i++) q_result[i] = q[i];
            return true;
        }

        // 雅可比矩阵
        Eigen::Matrix3Xd J = compute_jacobian_numerical(robot, q);

        // 使用伪逆求解（更稳定）
        // dq = J_pinv * error, 其中 J_pinv = J^T * (J*J^T)^-1
        Eigen::Matrix3Xd JJT = J * J.transpose();
        Eigen::Matrix3Xd JJT_inv = JJT.inverse();
        Eigen::MatrixXd J_pinv = J.transpose() * JJT_inv;  // 7×3

        Eigen::VectorXd dq = J_pinv * error;  // 7×1

        // 更新
        for (int i = 0; i < 7; i++) {
            q[i] += dq(i) * alpha;
        }

        clamp_joint(q);
    }

    final_error_mm = 999.0;
    for (int i = 0; i < 7; i++) q_result[i] = q[i];
    return false;
}

// 主程序
int main(int argc, char* argv[]) {
    cout << "========================================" << endl;
    cout << "单臂位置QP-IK测试" << endl;
    cout << "========================================" << endl;

    JAKAZuRobot robot;

    string robot_ip = "10.5.5.100";
    if (argc > 1) robot_ip = argv[1];

    cout << "连接机器人 " << robot_ip << " ..." << endl;
    int ret = robot.login_in(robot_ip.c_str());
    if (ret != ERR_SUCC) {
        cout << "连接失败: " << ret << endl;
        return 1;
    }
    cout << "连接成功" << endl;

    double current_q[7];
    cout << "\n请输入当前关节角(7个值，单位deg，空格分隔):" << endl;
    for (int i = 0; i < 7; i++) {
        double deg;
        cin >> deg;
        current_q[i] = deg2rad(deg);
    }

    double target_x, target_y, target_z;
    cout << "\n请输入目标位置(x y z，单位mm):" << endl;
    cin >> target_x >> target_y >> target_z;

    cout << "\n========== 开始测试 ==========" << endl;
    cout << "目标位置: (" << target_x << ", " << target_y << ", " << target_z << ")" << endl;

    // 方法1：SDK 6DOF IK
    cout << "\n--- 方法1: SDK 6DOF IK ---" << endl;

    CartesianPose target_pose;
    target_pose.tran.x = target_x;
    target_pose.tran.y = target_y;
    target_pose.tran.z = target_z;
    target_pose.rpy.rx = deg2rad(-177);
    target_pose.rpy.ry = deg2rad(0);
    target_pose.rpy.rz = deg2rad(50);

    JointValue ref_joint;
    for (int i = 0; i < 7; i++) ref_joint.jVal[i] = current_q[i];
    JointValue sdk_result;

    auto t0 = chrono::high_resolution_clock::now();
    errno_t sdk_ret = robot.kine_inverse(0, &ref_joint, &target_pose, &sdk_result);
    auto t1 = chrono::high_resolution_clock::now();
    double sdk_time_ms = chrono::duration<double, milli>(t1 - t0).count();

    if (sdk_ret == 0) {
        cout << "SDK IK成功" << endl;
        cout << "耗时: " << sdk_time_ms << " ms" << endl;

        CartesianPose check_pose;
        robot.kine_forward(&sdk_result, &check_pose);
        double verify_error = sqrt(
            pow(check_pose.tran.x - target_x, 2) +
            pow(check_pose.tran.y - target_y, 2) +
            pow(check_pose.tran.z - target_z, 2)
        );
        cout << "末端位置: (" << check_pose.tran.x << ", " << check_pose.tran.y << ", " << check_pose.tran.z << ")" << endl;
        cout << "验证误差: " << verify_error << " mm" << endl;

        double min_margin = 1e10;
        for (int i = 0; i < 7; i++) {
            double margin = min(sdk_result.jVal[i] - Q_MIN[i], Q_MAX[i] - sdk_result.jVal[i]);
            min_margin = min(min_margin, margin);
        }
        cout << "最小关节限位裕度: " << rad2deg(min_margin) << " deg" << endl;

        cout << "关节角(deg): ";
        for (int i = 0; i < 7; i++) {
            cout << rad2deg(sdk_result.jVal[i]) << " ";
        }
        cout << endl;
    } else {
        cout << "SDK IK失败: " << sdk_ret << endl;
    }

    // 方法2：位置QP-IK
    cout << "\n--- 方法2: 位置QP-IK ---" << endl;

    double qp_result[7];
    double final_error;
    int iterations;

    t0 = chrono::high_resolution_clock::now();
    bool qp_success = solve_position_qp_ik(
        robot,
        target_x, target_y, target_z,
        current_q,
        qp_result,
        final_error,
        iterations
    );
    t1 = chrono::high_resolution_clock::now();
    double qp_time_ms = chrono::duration<double, milli>(t1 - t0).count();

    cout << "QP-IK " << (qp_success ? "成功" : "失败") << endl;
    cout << "耗时: " << qp_time_ms << " ms" << endl;
    cout << "迭代次数: " << iterations << endl;
    cout << "最终误差: " << final_error << " mm" << endl;

    if (qp_success) {
        JointValue qj_result;
        for (int i = 0; i < 7; i++) qj_result.jVal[i] = qp_result[i];
        CartesianPose check_pose;
        robot.kine_forward(&qj_result, &check_pose);
        cout << "末端位置: (" << check_pose.tran.x << ", " << check_pose.tran.y << ", " << check_pose.tran.z << ")" << endl;

        double min_margin = 1e10;
        for (int i = 0; i < 7; i++) {
            double margin = min(qp_result[i] - Q_MIN[i], Q_MAX[i] - qp_result[i]);
            min_margin = min(min_margin, margin);
        }
        cout << "最小关节限位裕度: " << rad2deg(min_margin) << " deg" << endl;

        cout << "关节角(deg): ";
        for (int i = 0; i < 7; i++) {
            cout << rad2deg(qp_result[i]) << " ";
        }
        cout << endl;
    }

    robot.login_out();
    cout << "\n测试完成" << endl;

    return 0;
}