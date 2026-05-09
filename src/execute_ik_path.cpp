/**
 * @file execute_ik_path.cpp
 * @brief 读取路径IK CSV，低速逐点 movej 执行。
 *
 * 默认 dry-run，不发送运动命令。最后一个参数必须是 EXECUTE 才会运动机器人。
 */

#include <JAKAZuRobot.h>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

using namespace std;

static double deg2rad(double x) { return x * M_PI / 180.0; }
static double rad2deg(double x) { return x * 180.0 / M_PI; }

const double Q_MIN[7] = {-2.88, -2.02, -2.53, -2.88, -2.53, -2.66, -2.53};
const double Q_MAX[7] = { 2.88,  2.02,  2.53,  2.88,  2.53,  2.66,  2.53};

struct PathPoint {
    int step = 0;
    double q[7] = {};
};

vector<string> split_csv_line(const string& line)
{
    vector<string> cells;
    string cell;
    std::stringstream ss(line);
    while (std::getline(ss, cell, ',')) {
        cells.push_back(cell);
    }
    return cells;
}

int find_column(const vector<string>& header, const string& name)
{
    for (size_t i = 0; i < header.size(); ++i) {
        if (header[i] == name) {
            return static_cast<int>(i);
        }
    }
    return -1;
}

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
        if (!std::isfinite(jv.jVal[i]) || std::abs(rad2deg(jv.jVal[i])) > 220.0) {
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

bool read_current_joint(JAKAZuRobot& robot, int arm_id, double q[7])
{
    robot.edg_recv();

    JointValue edg_jv{};
    CartesianPose pose{};
    CartesianPose torque{};
    JointValue joint_torque{};
    const int edg_ret = robot.edg_get_stat(static_cast<unsigned char>(arm_id),
                                           &edg_jv,
                                           &pose,
                                           &torque,
                                           &joint_torque);

    JointValue fallback_jv{};
    bool fallback_valid = false;
    if (arm_id == 0) {
        const int fallback_ret = robot.get_actual_joint_position(&fallback_jv);
        fallback_valid = (fallback_ret == 0 && joint_plausible(fallback_jv));
    }

    if (edg_ret == 0 && joint_plausible(edg_jv)) {
        double edg_q[7];
        from_joint_value(edg_jv, edg_q);
        if (fallback_valid) {
            double fallback_q[7];
            from_joint_value(fallback_jv, fallback_q);
            double max_diff_deg = 0.0;
            for (int i = 0; i < 7; ++i) {
                max_diff_deg = std::max(max_diff_deg, std::abs(rad2deg(edg_q[i] - fallback_q[i])));
            }
            if (!joint_near_zero(fallback_q) &&
                (joint_near_zero(edg_q) || max_diff_deg > 5.0)) {
                cout << "EDG反馈与普通关节反馈不一致，max_diff="
                     << max_diff_deg << " deg，改用普通关节反馈。" << endl;
                from_joint_value(fallback_jv, q);
                return true;
            }
        }
        from_joint_value(edg_jv, q);
        return true;
    }

    if (fallback_valid) {
        cout << "EDG反馈无效，改用普通关节反馈。" << endl;
        from_joint_value(fallback_jv, q);
        return true;
    }

    return false;
}

double min_joint_margin_deg(const double q[7])
{
    double min_margin = std::numeric_limits<double>::infinity();
    for (int i = 0; i < 7; ++i) {
        const double margin = std::min(q[i] - Q_MIN[i], Q_MAX[i] - q[i]);
        min_margin = std::min(min_margin, rad2deg(margin));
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

bool load_path_csv(const string& csv_path, vector<PathPoint>& path)
{
    ifstream in(csv_path);
    if (!in.is_open()) {
        cerr << "无法打开CSV: " << csv_path << endl;
        return false;
    }

    string line;
    if (!std::getline(in, line)) {
        cerr << "CSV为空: " << csv_path << endl;
        return false;
    }

    const vector<string> header = split_csv_line(line);
    int step_col = find_column(header, "step");
    int q_cols[7] = {};
    for (int i = 0; i < 7; ++i) {
        std::ostringstream name;
        name << "q" << (i + 1) << "_deg";
        q_cols[i] = find_column(header, name.str());
        if (q_cols[i] < 0) {
            cerr << "CSV缺少列: " << name.str() << endl;
            return false;
        }
    }

    path.clear();
    while (std::getline(in, line)) {
        if (line.empty()) {
            continue;
        }
        const vector<string> cells = split_csv_line(line);
        PathPoint point;
        if (step_col >= 0 && step_col < static_cast<int>(cells.size())) {
            point.step = std::atoi(cells[step_col].c_str());
        } else {
            point.step = static_cast<int>(path.size()) + 1;
        }

        for (int i = 0; i < 7; ++i) {
            if (q_cols[i] >= static_cast<int>(cells.size())) {
                cerr << "CSV第 " << point.step << " 行列数不足" << endl;
                return false;
            }
            const double q_deg = std::atof(cells[q_cols[i]].c_str());
            if (!std::isfinite(q_deg)) {
                cerr << "CSV第 " << point.step << " 行关节角非法" << endl;
                return false;
            }
            point.q[i] = deg2rad(q_deg);
        }
        path.push_back(point);
    }

    if (path.empty()) {
        cerr << "CSV没有路径点" << endl;
        return false;
    }
    return true;
}

bool validate_path(const vector<PathPoint>& path,
                   double min_margin_limit_deg,
                   double max_step_limit_deg)
{
    double min_margin = std::numeric_limits<double>::infinity();
    double max_step = 0.0;

    for (size_t i = 0; i < path.size(); ++i) {
        const double margin = min_joint_margin_deg(path[i].q);
        min_margin = std::min(min_margin, margin);
        if (margin < min_margin_limit_deg) {
            cerr << "路径第 " << path[i].step
                 << " 个点关节限位裕度过小: " << margin << " deg" << endl;
            return false;
        }

        if (i > 0) {
            const double step = max_delta_deg(path[i - 1].q, path[i].q);
            max_step = std::max(max_step, step);
            if (step > max_step_limit_deg) {
                cerr << "路径第 " << path[i].step
                     << " 个点关节跳变过大: " << step << " deg" << endl;
                return false;
            }
        }
    }

    cout << "路径安全检查通过: 点数=" << path.size()
         << ", 最小限位裕度=" << min_margin << " deg"
         << ", 最大相邻跳变=" << max_step << " deg" << endl;
    return true;
}

int move_single_arm(JAKAZuRobot& robot,
                    int arm_id,
                    const double q_target[7],
                    double vel_deg,
                    double acc_deg)
{
    MultiMovInfoList mov{};
    mov.count = 1;
    mov.info[0].motion_unit_type = 0;
    mov.info[0].motion_unit_id = arm_id;
    mov.info[0].move_type = JOINT_MOVE;
    mov.info[0].move_mode = ABS;
    for (int i = 0; i < 7; ++i) {
        mov.info[0].movej_info.end_pos[i] = q_target[i];
    }
    mov.info[0].movej_info.j_vel = deg2rad(vel_deg);
    mov.info[0].movej_info.j_acc = deg2rad(acc_deg);
    mov.info[0].movej_info.j_jerk = 0.0;
    mov.info[0].movej_info.blend_tol = 0.0;
    return robot.multi_mov_with_ext(&mov, true, nullptr, 0);
}

void print_usage(const char* exe)
{
    cout << "用法:" << endl;
    cout << "  " << exe << " <csv_path> [robot_ip] [local_ip] [arm_id] [vel_deg] [acc_deg] [EXECUTE]" << endl;
    cout << "示例 dry-run:" << endl;
    cout << "  " << exe << " build/path_ik_800_0_400.csv 10.5.5.100 10.5.5.200 0 3 6" << endl;
    cout << "示例真机执行:" << endl;
    cout << "  " << exe << " build/path_ik_800_0_400.csv 10.5.5.100 10.5.5.200 0 3 6 EXECUTE" << endl;
}

int main(int argc, char* argv[])
{
    cout << "========================================" << endl;
    cout << "IK路径CSV低速执行器" << endl;
    cout << "========================================" << endl;

    if (argc < 2) {
        print_usage(argv[0]);
        return 2;
    }

    const string csv_path = argv[1];
    const string robot_ip = argc > 2 ? argv[2] : "10.5.5.100";
    const string local_ip = argc > 3 ? argv[3] : "10.5.5.200";
    const int arm_id = argc > 4 ? std::atoi(argv[4]) : 0;
    const double vel_deg = argc > 5 ? std::atof(argv[5]) : 3.0;
    const double acc_deg = argc > 6 ? std::atof(argv[6]) : 6.0;
    const bool execute = (argc > 7 && string(argv[7]) == "EXECUTE");

    if (arm_id != 0 && arm_id != 1) {
        cerr << "arm_id只能是0或1" << endl;
        return 2;
    }
    if (vel_deg <= 0.0 || acc_deg <= 0.0 || vel_deg > 10.0 || acc_deg > 20.0) {
        cerr << "速度/加速度超出低速验证范围。建议 vel<=10 deg/s, acc<=20 deg/s。" << endl;
        return 2;
    }

    vector<PathPoint> path;
    if (!load_path_csv(csv_path, path)) {
        return 3;
    }
    cout << "已读取CSV路径: " << csv_path << ", 点数=" << path.size() << endl;

    if (!validate_path(path, 5.0, 5.0)) {
        return 4;
    }

    JAKAZuRobot robot;
    int ret = robot.login_in(robot_ip.c_str());
    cout << "login ret=" << ret << endl;
    if (ret != ERR_SUCC) {
        return 5;
    }

    ret = robot.edg_init(true, local_ip.c_str());
    cout << "edg_init ret=" << ret << endl;
    if (ret != ERR_SUCC) {
        robot.login_out();
        return 6;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(200));

    double q_current[7] = {};
    if (!read_current_joint(robot, arm_id, q_current)) {
        cerr << "无法读取当前关节角，拒绝执行。" << endl;
        robot.login_out();
        return 7;
    }

    cout << fixed << setprecision(4);
    cout << "当前关节角(deg): ";
    for (int i = 0; i < 7; ++i) {
        cout << rad2deg(q_current[i]) << " ";
    }
    cout << endl;

    const double start_error = max_delta_deg(q_current, path.front().q);
    cout << "当前关节与CSV首点最大差值: " << start_error << " deg" << endl;
    if (start_error > 5.0) {
        cerr << "当前机器人状态与CSV路径起点差距过大，拒绝执行。" << endl;
        robot.login_out();
        return 8;
    }

    if (!execute) {
        cout << "DRY-RUN完成：未发送运动命令。最后加 EXECUTE 才会执行。" << endl;
        robot.login_out();
        return 0;
    }

    cout << "开始低速逐点执行: vel=" << vel_deg << " deg/s, acc=" << acc_deg << " deg/s^2" << endl;
    for (size_t i = 0; i < path.size(); ++i) {
        ret = move_single_arm(robot, arm_id, path[i].q, vel_deg, acc_deg);
        if (ret != ERR_SUCC) {
            cerr << "第 " << path[i].step << " 个路径点 movej 失败，ret=" << ret << endl;
            robot.login_out();
            return 9;
        }

        if ((i + 1) % 20 == 0 || i + 1 == path.size()) {
            cout << "已执行 " << (i + 1) << "/" << path.size() << endl;
        }
    }

    double q_final[7] = {};
    if (read_current_joint(robot, arm_id, q_final)) {
        cout << "执行后关节角(deg): ";
        for (int i = 0; i < 7; ++i) {
            cout << rad2deg(q_final[i]) << " ";
        }
        cout << endl;
        cout << "执行后与CSV终点最大差值: "
             << max_delta_deg(q_final, path.back().q) << " deg" << endl;
    }

    robot.login_out();
    cout << "执行完成" << endl;
    return 0;
}
