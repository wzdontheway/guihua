/**
 * @file test_qp_ik_path.cpp
 * @brief 单臂位置优先路径IK验证：任务空间插补 + 差分IK + 约束指标输出
 *
 * 这个程序只做规划验证，不向机器人发送运动命令。
 */

#include <JAKAZuRobot.h>
#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <numeric>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

using namespace std;

static double deg2rad(double x) { return x * M_PI / 180.0; }
static double rad2deg(double x) { return x * 180.0 / M_PI; }

// JAKA 7轴关节限位。论文实验前建议再用机器人配置文件或SDK接口核对一次。
const double Q_MIN[7] = {-2.88, -2.02, -2.53, -2.88, -2.53, -2.66, -2.53};
const double Q_MAX[7] = { 2.88,  2.02,  2.53,  2.88,  2.53,  2.66,  2.53};
const double DQ_MAX[7] = {2.0, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0};      // rad/s
const double DDQ_MAX[7] = {4.0, 4.0, 4.0, 4.0, 4.0, 4.0, 4.0};    // rad/s^2

const double kToleranceMm = 0.5;
const int kMaxIkIter = 80;
const double kDamping = 1e-2;
const double kTaskGain = 0.55;
const double kNullSpaceWeight = 0.12;
const double kMaxInnerStepDeg = 4.0;
const double kMinMarginDeg = 5.0;
const double kSoftMarginDeg = 20.0;
const double kMaxWaypointJointStepDeg = 10.0;

struct StepMetrics {
    int step = 0;
    double s = 0.0;
    Eigen::Vector3d target = Eigen::Vector3d::Zero();
    Eigen::Vector3d actual = Eigen::Vector3d::Zero();
    double error_mm = 0.0;
    int ik_iterations = 0;
    double min_margin_deg = 0.0;
    double max_delta_deg = 0.0;
    double max_vel_deg_s = 0.0;
    double max_acc_deg_s2 = 0.0;
    double required_dt_vel_s = 0.0;
    double required_dt_acc_s = 0.0;
    double sigma_min = 0.0;
    double condition = 0.0;
    array<double, 7> q_deg{};
};

JointValue to_joint_value(const double q[7])
{
    JointValue out{};
    for (int i = 0; i < 7; ++i) {
        out.jVal[i] = q[i];
    }
    return out;
}

void from_joint_value(const JointValue& jv, double q[7])
{
    for (int i = 0; i < 7; ++i) {
        q[i] = jv.jVal[i];
    }
}

bool joint_plausible(const JointValue& jv)
{
    for (int i = 0; i < 7; ++i) {
        if (!std::isfinite(jv.jVal[i]) || std::abs(jv.jVal[i]) > deg2rad(220.0)) {
            return false;
        }
    }
    return true;
}

bool joint_near_zero(const double q[7])
{
    double max_abs_deg = 0.0;
    for (int i = 0; i < 7; ++i) {
        max_abs_deg = std::max(max_abs_deg, std::abs(rad2deg(q[i])));
    }
    return max_abs_deg < 0.01;
}

bool pose_plausible(const CartesianPose& pose)
{
    const double values[6] = {
        pose.tran.x, pose.tran.y, pose.tran.z,
        pose.rpy.rx, pose.rpy.ry, pose.rpy.rz
    };
    for (double v : values) {
        if (!std::isfinite(v)) {
            return false;
        }
    }

    const double pos_norm = std::sqrt(
        pose.tran.x * pose.tran.x +
        pose.tran.y * pose.tran.y +
        pose.tran.z * pose.tran.z);
    return pos_norm > 1.0;
}

bool fk_from_joint(JAKAZuRobot& robot,
                   int arm_id,
                   const JointValue& jv,
                   CartesianPose& pose)
{
    if (!joint_plausible(jv)) {
        return false;
    }
    if (robot.kine_forward(arm_id, &jv, &pose) != 0) {
        return false;
    }
    return pose_plausible(pose);
}

void clamp_joint(double q[7])
{
    for (int i = 0; i < 7; ++i) {
        q[i] = std::max(Q_MIN[i], std::min(Q_MAX[i], q[i]));
    }
}

double min_joint_margin_rad(const double q[7])
{
    double min_margin = std::numeric_limits<double>::infinity();
    for (int i = 0; i < 7; ++i) {
        const double margin = std::min(q[i] - Q_MIN[i], Q_MAX[i] - q[i]);
        min_margin = std::min(min_margin, margin);
    }
    return min_margin;
}

double max_delta_deg(const double a[7], const double b[7])
{
    double out = 0.0;
    for (int i = 0; i < 7; ++i) {
        out = std::max(out, std::abs(rad2deg(b[i] - a[i])));
    }
    return out;
}

double max_velocity_deg_s(const double q_prev[7], const double q_curr[7], double dt)
{
    double out = 0.0;
    for (int i = 0; i < 7; ++i) {
        out = std::max(out, std::abs(rad2deg((q_curr[i] - q_prev[i]) / dt)));
    }
    return out;
}

double required_dt_for_velocity(const double q_prev[7], const double q_curr[7])
{
    double required = 0.0;
    for (int i = 0; i < 7; ++i) {
        required = std::max(required, std::abs(q_curr[i] - q_prev[i]) / DQ_MAX[i]);
    }
    return required;
}

double max_acceleration_deg_s2(const double q_prev2[7],
                               const double q_prev[7],
                               const double q_curr[7],
                               double dt)
{
    double out = 0.0;
    for (int i = 0; i < 7; ++i) {
        const double acc = (q_curr[i] - 2.0 * q_prev[i] + q_prev2[i]) / (dt * dt);
        out = std::max(out, std::abs(rad2deg(acc)));
    }
    return out;
}

double required_dt_for_acceleration(const double q_prev2[7],
                                    const double q_prev[7],
                                    const double q_curr[7])
{
    double required = 0.0;
    for (int i = 0; i < 7; ++i) {
        const double second_diff = std::abs(q_curr[i] - 2.0 * q_prev[i] + q_prev2[i]);
        required = std::max(required, std::sqrt(second_diff / DDQ_MAX[i]));
    }
    return required;
}

bool velocity_ok(const double q_prev[7], const double q_curr[7], double dt)
{
    for (int i = 0; i < 7; ++i) {
        if (std::abs((q_curr[i] - q_prev[i]) / dt) > DQ_MAX[i]) {
            return false;
        }
    }
    return true;
}

bool acceleration_ok(const double q_prev2[7],
                     const double q_prev[7],
                     const double q_curr[7],
                     double dt)
{
    for (int i = 0; i < 7; ++i) {
        const double acc = (q_curr[i] - 2.0 * q_prev[i] + q_prev2[i]) / (dt * dt);
        if (std::abs(acc) > DDQ_MAX[i]) {
            return false;
        }
    }
    return true;
}

bool compute_jacobian_numerical(JAKAZuRobot& robot,
                                int arm_id,
                                const double q[7],
                                Eigen::Matrix<double, 3, 7>& J)
{
    const double eps = 1e-4;

    for (int i = 0; i < 7; ++i) {
        double q_plus[7];
        double q_minus[7];
        for (int j = 0; j < 7; ++j) {
            q_plus[j] = q[j];
            q_minus[j] = q[j];
        }
        q_plus[i] += eps;
        q_minus[i] -= eps;
        clamp_joint(q_plus);
        clamp_joint(q_minus);

        const double denom = q_plus[i] - q_minus[i];
        if (std::abs(denom) < 1e-9) {
            return false;
        }

        CartesianPose pose_plus{};
        CartesianPose pose_minus{};
        JointValue jv_plus = to_joint_value(q_plus);
        JointValue jv_minus = to_joint_value(q_minus);
        if (robot.kine_forward(arm_id, &jv_plus, &pose_plus) != 0 ||
            robot.kine_forward(arm_id, &jv_minus, &pose_minus) != 0) {
            return false;
        }

        J(0, i) = (pose_plus.tran.x - pose_minus.tran.x) / denom;
        J(1, i) = (pose_plus.tran.y - pose_minus.tran.y) / denom;
        J(2, i) = (pose_plus.tran.z - pose_minus.tran.z) / denom;
    }
    return true;
}

void jacobian_metrics(const Eigen::Matrix<double, 3, 7>& J,
                      double& sigma_min,
                      double& condition)
{
    Eigen::JacobiSVD<Eigen::Matrix<double, 3, 7>> svd(J);
    const auto singular = svd.singularValues();
    const double sigma_max = singular(0);
    sigma_min = singular(singular.size() - 1);
    condition = sigma_min > 1e-9
        ? sigma_max / sigma_min
        : std::numeric_limits<double>::infinity();
}

Eigen::Matrix<double, 7, 1> joint_center_objective(const double q[7])
{
    Eigen::Matrix<double, 7, 1> z;
    for (int i = 0; i < 7; ++i) {
        const double q_mid = 0.5 * (Q_MIN[i] + Q_MAX[i]);
        const double range = std::max(1e-6, Q_MAX[i] - Q_MIN[i]);
        z(i) = (q_mid - q[i]) / range;

        const double lower_margin_deg = rad2deg(q[i] - Q_MIN[i]);
        const double upper_margin_deg = rad2deg(Q_MAX[i] - q[i]);
        if (upper_margin_deg < kSoftMarginDeg) {
            z(i) -= deg2rad(kSoftMarginDeg - upper_margin_deg) / range;
        }
        if (lower_margin_deg < kSoftMarginDeg) {
            z(i) += deg2rad(kSoftMarginDeg - lower_margin_deg) / range;
        }
    }
    return z;
}

bool solve_position_waypoint(JAKAZuRobot& robot,
                             int arm_id,
                             const Eigen::Vector3d& target,
                             const double q_seed[7],
                             double q_result[7],
                             double& final_error_mm,
                             int& iterations,
                             double& sigma_min,
                             double& condition)
{
    double q[7];
    for (int i = 0; i < 7; ++i) {
        q[i] = q_seed[i];
    }

    iterations = 0;
    sigma_min = 0.0;
    condition = 0.0;

    for (int iter = 0; iter < kMaxIkIter; ++iter) {
        iterations = iter + 1;

        JointValue jv = to_joint_value(q);
        CartesianPose pose{};
        if (robot.kine_forward(arm_id, &jv, &pose) != 0) {
            return false;
        }

        const Eigen::Vector3d current(pose.tran.x, pose.tran.y, pose.tran.z);
        const Eigen::Vector3d error = target - current;
        final_error_mm = error.norm();
        if (final_error_mm < kToleranceMm) {
            Eigen::Matrix<double, 3, 7> J;
            if (compute_jacobian_numerical(robot, arm_id, q, J)) {
                jacobian_metrics(J, sigma_min, condition);
            }
            for (int i = 0; i < 7; ++i) {
                q_result[i] = q[i];
            }
            return true;
        }

        Eigen::Matrix<double, 3, 7> J;
        if (!compute_jacobian_numerical(robot, arm_id, q, J)) {
            return false;
        }
        jacobian_metrics(J, sigma_min, condition);

        const Eigen::Matrix3d A =
            J * J.transpose() + kDamping * kDamping * Eigen::Matrix3d::Identity();
        Eigen::LDLT<Eigen::Matrix3d> ldlt(A);
        if (ldlt.info() != Eigen::Success) {
            return false;
        }

        const Eigen::Matrix<double, 7, 3> J_pinv = J.transpose() * ldlt.solve(Eigen::Matrix3d::Identity());
        const Eigen::Matrix<double, 7, 7> N =
            Eigen::Matrix<double, 7, 7>::Identity() - J_pinv * J;

        Eigen::Matrix<double, 7, 1> dq =
            kTaskGain * (J_pinv * error) +
            kNullSpaceWeight * (N * joint_center_objective(q));

        double max_step_deg = 0.0;
        for (int i = 0; i < 7; ++i) {
            max_step_deg = std::max(max_step_deg, std::abs(rad2deg(dq(i))));
        }
        if (max_step_deg > kMaxInnerStepDeg) {
            dq *= kMaxInnerStepDeg / max_step_deg;
        }

        for (int i = 0; i < 7; ++i) {
            q[i] += dq(i);
        }
        clamp_joint(q);
    }

    for (int i = 0; i < 7; ++i) {
        q_result[i] = q[i];
    }
    return false;
}

double smoothstep5(double u)
{
    return u * u * u * (10.0 - 15.0 * u + 6.0 * u * u);
}

bool read_current_joint(JAKAZuRobot& robot,
                        int arm_id,
                        double q[7],
                        CartesianPose& pose)
{
    robot.edg_recv();

    JointValue jv{};
    CartesianPose sensor_torque{};
    JointValue joint_torque{};
    const int ret = robot.edg_get_stat(static_cast<unsigned char>(arm_id),
                                       &jv,
                                       &pose,
                                       &sensor_torque,
                                       &joint_torque);
    CartesianPose fk_pose{};
    const bool edg_valid = (ret == 0 && fk_from_joint(robot, arm_id, jv, fk_pose));

    JointValue fallback_jv{};
    CartesianPose fallback_pose{};
    bool fallback_valid = false;
    if (arm_id == 0) {
        const int fallback_ret = robot.get_actual_joint_position(&fallback_jv);
        fallback_valid = (fallback_ret == 0 && fk_from_joint(robot, arm_id, fallback_jv, fallback_pose));
    }

    if (edg_valid) {
        double edg_q[7];
        from_joint_value(jv, edg_q);
        if (fallback_valid) {
            double fallback_q[7];
            from_joint_value(fallback_jv, fallback_q);
            if (joint_near_zero(edg_q) && !joint_near_zero(fallback_q)) {
                cout << "EDG反馈接近全0，改用普通关节反馈。" << endl;
                from_joint_value(fallback_jv, q);
                pose = fallback_pose;
                return true;
            }
        }

        from_joint_value(jv, q);
        pose = fk_pose;
        return true;
    }

    if (fallback_valid) {
        cout << "EDG反馈无效，改用普通关节反馈。" << endl;
        from_joint_value(fallback_jv, q);
        pose = fallback_pose;
        return true;
    }

    if (arm_id == 0) {
        fallback_jv = JointValue{};
        const int fallback_ret = robot.get_actual_joint_position(&fallback_jv);
        if (fallback_ret == 0 && fk_from_joint(robot, arm_id, fallback_jv, fallback_pose)) {
            from_joint_value(fallback_jv, q);
            pose = fallback_pose;
            return true;
        }
    }

    return false;
}

void prompt_manual_joint(double q[7])
{
    cout << "自动读取当前关节角失败，请手动输入7个关节角(deg):" << endl;
    for (int i = 0; i < 7; ++i) {
        double deg = 0.0;
        cin >> deg;
        q[i] = deg2rad(deg);
    }
}

void write_csv(const string& path, const vector<StepMetrics>& rows)
{
    ofstream out(path);
    out << "step,s,target_x,target_y,target_z,actual_x,actual_y,actual_z,"
        << "error_mm,ik_iterations,min_margin_deg,max_delta_deg,"
        << "max_vel_deg_s,max_acc_deg_s2,required_dt_vel_s,required_dt_acc_s,"
        << "sigma_min,condition";
    for (int i = 0; i < 7; ++i) {
        out << ",q" << (i + 1) << "_deg";
    }
    out << "\n";

    out << fixed << setprecision(6);
    for (const StepMetrics& r : rows) {
        out << r.step << "," << r.s
            << "," << r.target.x() << "," << r.target.y() << "," << r.target.z()
            << "," << r.actual.x() << "," << r.actual.y() << "," << r.actual.z()
            << "," << r.error_mm
            << "," << r.ik_iterations
            << "," << r.min_margin_deg
            << "," << r.max_delta_deg
            << "," << r.max_vel_deg_s
            << "," << r.max_acc_deg_s2
            << "," << r.required_dt_vel_s
            << "," << r.required_dt_acc_s
            << "," << r.sigma_min
            << "," << r.condition;
        for (double q_deg : r.q_deg) {
            out << "," << q_deg;
        }
        out << "\n";
    }
}

void print_usage(const char* exe)
{
    cout << "用法:" << endl;
    cout << "  " << exe << " [robot_ip] [arm_id] [target_x target_y target_z] [N] [dt_s] [csv_path] [local_ip] [STRICT]" << endl;
    cout << "示例:" << endl;
    cout << "  " << exe << " 10.5.5.100 0 800 -30 420 120 0.08 path_ik_log.csv 10.5.5.200" << endl;
}

int main(int argc, char* argv[])
{
    cout << "========================================" << endl;
    cout << "单臂位置优先路径IK验证" << endl;
    cout << "========================================" << endl;
    print_usage(argv[0]);

    string robot_ip = argc > 1 ? argv[1] : "10.5.5.100";
    int arm_id = argc > 2 ? std::stoi(argv[2]) : 0;
    string local_ip = argc > 9 ? argv[9] : "10.5.5.200";
    const bool strict_time_limits = (argc > 10 && string(argv[10]) == "STRICT");
    if (arm_id != 0 && arm_id != 1) {
        cerr << "arm_id只能是0或1" << endl;
        return 1;
    }

    JAKAZuRobot robot;
    cout << "\n连接机器人 " << robot_ip << " ..." << endl;
    const int login_ret = robot.login_in(robot_ip.c_str());
    if (login_ret != ERR_SUCC) {
        cerr << "连接失败: " << login_ret << endl;
        return 1;
    }
    cout << "连接成功，当前验证臂: " << arm_id << endl;

    const int edg_ret = robot.edg_init(true, local_ip.c_str());
    cout << "edg_init(" << local_ip << ") ret=" << edg_ret << endl;
    if (edg_ret != ERR_SUCC) {
        cout << "警告: EDG反馈初始化失败，将尝试普通关节反馈或手动输入。" << endl;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(200));

    double q_start[7];
    CartesianPose pose_start{};
    if (!read_current_joint(robot, arm_id, q_start, pose_start)) {
        cout << "警告: 自动读取关节角失败或数据无效，请手动输入当前关节角。" << endl;
        prompt_manual_joint(q_start);
        JointValue jv_start = to_joint_value(q_start);
        if (robot.kine_forward(arm_id, &jv_start, &pose_start) != 0) {
            cerr << "手动关节角FK失败" << endl;
            robot.login_out();
            return 1;
        }
    }
    if (joint_near_zero(q_start)) {
        cout << "警告: 当前反馈关节角接近全0。若真机不在零位，请停止本次测试并检查反馈。" << endl;
    }

    cout << fixed << setprecision(4);
    cout << "\n当前关节角(deg): ";
    for (int i = 0; i < 7; ++i) {
        cout << rad2deg(q_start[i]) << " ";
    }
    cout << endl;
    cout << "当前末端位置(mm): ("
         << pose_start.tran.x << ", "
         << pose_start.tran.y << ", "
         << pose_start.tran.z << ")" << endl;

    double target_x = 0.0;
    double target_y = 0.0;
    double target_z = 0.0;
    if (argc > 5) {
        target_x = std::stod(argv[3]);
        target_y = std::stod(argv[4]);
        target_z = std::stod(argv[5]);
    } else {
        cout << "\n请输入目标位置 x y z (mm):" << endl;
        cin >> target_x >> target_y >> target_z;
    }

    int waypoint_count = argc > 6 ? std::stoi(argv[6]) : 100;
    double dt = argc > 7 ? std::stod(argv[7]) : 0.08;
    string csv_path = argc > 8 ? argv[8] : "path_ik_log.csv";
    waypoint_count = std::max(1, waypoint_count);
    dt = std::max(1e-3, dt);

    const Eigen::Vector3d p_start(pose_start.tran.x, pose_start.tran.y, pose_start.tran.z);
    const Eigen::Vector3d p_target(target_x, target_y, target_z);

    cout << "\n========== 开始路径IK规划验证 ==========" << endl;
    cout << "目标位置(mm): (" << target_x << ", " << target_y << ", " << target_z << ")" << endl;
    cout << "插值点数: " << waypoint_count << ", dt: " << dt << " s" << endl;
    cout << "CSV输出: " << csv_path << endl;
    cout << "时间约束模式: " << (strict_time_limits ? "STRICT硬失败" : "宽松记录/建议时间缩放") << endl;

    vector<StepMetrics> rows;
    rows.reserve(static_cast<size_t>(waypoint_count));

    double q_prev2[7];
    double q_prev[7];
    double q_curr[7];
    for (int i = 0; i < 7; ++i) {
        q_prev2[i] = q_start[i];
        q_prev[i] = q_start[i];
        q_curr[i] = q_start[i];
    }

    bool ok = true;
    string fail_reason;
    int velocity_warning_count = 0;
    int acceleration_warning_count = 0;

    for (int step = 1; step <= waypoint_count; ++step) {
        const double u = static_cast<double>(step) / waypoint_count;
        const double s = smoothstep5(u);
        const Eigen::Vector3d p_des = p_start + s * (p_target - p_start);

        double q_next[7];
        double err = 0.0;
        int ik_iters = 0;
        double sigma_min = 0.0;
        double condition = 0.0;

        const bool solved = solve_position_waypoint(robot,
                                                    arm_id,
                                                    p_des,
                                                    q_curr,
                                                    q_next,
                                                    err,
                                                    ik_iters,
                                                    sigma_min,
                                                    condition);
        if (!solved) {
            std::ostringstream oss;
            oss << "第 " << step << " 个 waypoint IK未收敛，最终误差 " << err << " mm";
            fail_reason = oss.str();
            ok = false;
            break;
        }

        JointValue jv_next = to_joint_value(q_next);
        CartesianPose pose_next{};
        if (robot.kine_forward(arm_id, &jv_next, &pose_next) != 0) {
            fail_reason = "规划结果FK验证失败";
            ok = false;
            break;
        }

        StepMetrics row;
        row.step = step;
        row.s = s;
        row.target = p_des;
        row.actual = Eigen::Vector3d(pose_next.tran.x, pose_next.tran.y, pose_next.tran.z);
        row.error_mm = (row.target - row.actual).norm();
        row.ik_iterations = ik_iters;
        row.min_margin_deg = rad2deg(min_joint_margin_rad(q_next));
        row.max_delta_deg = max_delta_deg(q_curr, q_next);
        row.max_vel_deg_s = max_velocity_deg_s(q_curr, q_next, dt);
        row.max_acc_deg_s2 = step > 1 ? max_acceleration_deg_s2(q_prev2, q_curr, q_next, dt) : 0.0;
        row.required_dt_vel_s = required_dt_for_velocity(q_curr, q_next);
        row.required_dt_acc_s = step > 1 ? required_dt_for_acceleration(q_prev2, q_curr, q_next) : 0.0;
        row.sigma_min = sigma_min;
        row.condition = condition;
        for (int i = 0; i < 7; ++i) {
            row.q_deg[i] = rad2deg(q_next[i]);
        }
        rows.push_back(row);

        if (row.min_margin_deg < kMinMarginDeg) {
            std::ostringstream oss;
            oss << "第 " << step << " 个 waypoint 关节限位裕度过小: "
                << row.min_margin_deg << " deg";
            fail_reason = oss.str();
            ok = false;
            break;
        }
        if (row.max_delta_deg > kMaxWaypointJointStepDeg) {
            std::ostringstream oss;
            oss << "第 " << step << " 个 waypoint 关节跳变过大: "
                << row.max_delta_deg << " deg";
            fail_reason = oss.str();
            ok = false;
            break;
        }
        if (!velocity_ok(q_curr, q_next, dt)) {
            velocity_warning_count++;
            std::ostringstream oss;
            oss << "第 " << step << " 个 waypoint 关节速度超限，最大速度 "
                << row.max_vel_deg_s << " deg/s";
            if (strict_time_limits) {
                fail_reason = oss.str();
                ok = false;
                break;
            }
        }
        if (step > 1 && !acceleration_ok(q_prev2, q_curr, q_next, dt)) {
            acceleration_warning_count++;
            std::ostringstream oss;
            oss << "第 " << step << " 个 waypoint 关节加速度超限，最大加速度 "
                << row.max_acc_deg_s2 << " deg/s^2";
            if (strict_time_limits) {
                fail_reason = oss.str();
                ok = false;
                break;
            }
        }

        for (int i = 0; i < 7; ++i) {
            q_prev2[i] = q_curr[i];
            q_curr[i] = q_next[i];
            q_prev[i] = q_next[i];
        }

        if (step <= 5 || step % 20 == 0 || step == waypoint_count) {
            cout << "step " << setw(3) << step << "/" << waypoint_count
                 << " err=" << setw(8) << row.error_mm << " mm"
                 << " margin=" << setw(8) << row.min_margin_deg << " deg"
                 << " jump=" << setw(8) << row.max_delta_deg << " deg"
                 << " cond=" << setw(8) << row.condition
                 << endl;
        }
    }

    write_csv(csv_path, rows);

    cout << "\n========== 规划验证结果 ==========" << endl;
    if (ok) {
        cout << "路径IK规划通过，未执行真实运动。" << endl;
    } else {
        cout << "路径IK规划失败: " << fail_reason << endl;
        cout << "已保留成功规划到的前 " << rows.size() << " 个 waypoint。" << endl;
    }

    if (!rows.empty()) {
        vector<double> margins;
        vector<double> errors;
        vector<double> jumps;
        vector<double> velocities;
        vector<double> accelerations;
        vector<double> required_dt_values;
        margins.reserve(rows.size());
        errors.reserve(rows.size());
        jumps.reserve(rows.size());
        velocities.reserve(rows.size());
        accelerations.reserve(rows.size());
        required_dt_values.reserve(rows.size());
        for (const StepMetrics& r : rows) {
            margins.push_back(r.min_margin_deg);
            errors.push_back(r.error_mm);
            jumps.push_back(r.max_delta_deg);
            velocities.push_back(r.max_vel_deg_s);
            accelerations.push_back(r.max_acc_deg_s2);
            required_dt_values.push_back(std::max(r.required_dt_vel_s, r.required_dt_acc_s));
        }

        const double avg_margin =
            std::accumulate(margins.begin(), margins.end(), 0.0) / margins.size();

        cout << "成功waypoint数: " << rows.size() << "/" << waypoint_count << endl;
        cout << "最小关节限位裕度: " << *std::min_element(margins.begin(), margins.end()) << " deg" << endl;
        cout << "平均关节限位裕度: " << avg_margin << " deg" << endl;
        cout << "最大末端位置误差: " << *std::max_element(errors.begin(), errors.end()) << " mm" << endl;
        cout << "最大单步关节跳变: " << *std::max_element(jumps.begin(), jumps.end()) << " deg" << endl;
        cout << "最大关节速度估计: " << *std::max_element(velocities.begin(), velocities.end()) << " deg/s" << endl;
        cout << "最大关节加速度估计: " << *std::max_element(accelerations.begin(), accelerations.end()) << " deg/s^2" << endl;
        cout << "速度超限waypoint数: " << velocity_warning_count << endl;
        cout << "加速度超限waypoint数: " << acceleration_warning_count << endl;
        cout << "建议最小dt: " << *std::max_element(required_dt_values.begin(), required_dt_values.end()) << " s" << endl;

        const StepMetrics& last = rows.back();
        cout << "最终关节角(deg): ";
        for (double q_deg : last.q_deg) {
            cout << q_deg << " ";
        }
        cout << endl;
        cout << "最终末端位置(mm): ("
             << last.actual.x() << ", "
             << last.actual.y() << ", "
             << last.actual.z() << ")" << endl;
    }

    cout << "CSV已写入: " << csv_path << endl;

    robot.login_out();
    return ok ? 0 : 2;
}
