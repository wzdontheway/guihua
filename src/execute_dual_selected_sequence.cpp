/**
 * @file execute_dual_selected_sequence.cpp
 * @brief Dry-run / execute a dual-arm selected sequence from cg_ikso_optimize.py.
 *
 * Safety:
 * - Default mode is DRY-RUN and sends no motion commands.
 * - EXECUTE must be passed explicitly as the last argument.
 * - Current left/right joints must match the first CSV waypoint.
 */

#include <JAKAZuRobot.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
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

struct DualPoint {
    int step = 0;
    double left[7] = {};
    double right[7] = {};
};

vector<string> split_csv_line(const string& line)
{
    vector<string> cells;
    string cell;
    stringstream ss(line);
    while (getline(ss, cell, ',')) {
        if (!cell.empty() && cell.back() == '\r') {
            cell.pop_back();
        }
        cells.push_back(cell);
    }
    return cells;
}

int find_column(const vector<string>& header, const string& name)
{
    for (size_t i = 0; i < header.size(); ++i) {
        if (header[i] == name) return static_cast<int>(i);
    }
    return -1;
}

bool load_sequence(const string& path, vector<DualPoint>& seq)
{
    ifstream in(path);
    if (!in.is_open()) {
        cerr << "无法打开CSV: " << path << endl;
        return false;
    }

    string line;
    if (!getline(in, line)) {
        cerr << "CSV为空" << endl;
        return false;
    }

    const vector<string> header = split_csv_line(line);
    const int step_col = find_column(header, "step");
    int left_cols[7];
    int right_cols[7];
    for (int i = 0; i < 7; ++i) {
        ostringstream l;
        ostringstream r;
        l << "left_q" << (i + 1) << "_deg";
        r << "right_q" << (i + 1) << "_deg";
        left_cols[i] = find_column(header, l.str());
        right_cols[i] = find_column(header, r.str());
        if (left_cols[i] < 0 || right_cols[i] < 0) {
            cerr << "CSV缺少列: " << l.str() << " 或 " << r.str() << endl;
            return false;
        }
    }

    seq.clear();
    while (getline(in, line)) {
        if (line.empty()) continue;
        const vector<string> cells = split_csv_line(line);
        DualPoint p;
        p.step = step_col >= 0 ? atoi(cells[step_col].c_str()) : static_cast<int>(seq.size() + 1);
        for (int i = 0; i < 7; ++i) {
            p.left[i] = deg2rad(atof(cells[left_cols[i]].c_str()));
            p.right[i] = deg2rad(atof(cells[right_cols[i]].c_str()));
        }
        seq.push_back(p);
    }
    return !seq.empty();
}

double max_delta_deg(const double a[7], const double b[7])
{
    double out = 0.0;
    for (int i = 0; i < 7; ++i) {
        out = max(out, abs(rad2deg(a[i] - b[i])));
    }
    return out;
}

void joint_value_to_array(const JointValue& q, double out[7])
{
    for (int i = 0; i < 7; ++i) out[i] = q.jVal[i];
}

bool read_current_dual(JAKAZuRobot& robot, double left[7], double right[7])
{
    for (int i = 0; i < 5; ++i) {
        robot.edg_recv();
        this_thread::sleep_for(chrono::milliseconds(50));
    }

    JointValue q_left{};
    JointValue q_right{};
    CartesianPose pose{};
    CartesianPose torque_pose{};
    JointValue torque_joint{};
    const int lret = robot.edg_get_stat(0, &q_left, &pose, &torque_pose, &torque_joint);
    const int rret = robot.edg_get_stat(1, &q_right, &pose, &torque_pose, &torque_joint);
    if (lret != 0 || rret != 0) {
        cerr << "读取当前双臂关节失败: " << lret << "/" << rret << endl;
        return false;
    }
    joint_value_to_array(q_left, left);
    joint_value_to_array(q_right, right);
    return true;
}

bool ensure_robot_ready(JAKAZuRobot& robot)
{
    RobotStatus_simple status{};
    int ret = robot.get_robot_status_simple(&status);
    cout << "status before power/enable: err=" << ret
         << ", powered_on=" << status.powered_on
         << ", enabled=" << status.enabled << endl;

    if (ret != 0) {
        cerr << "读取机器人状态失败 ret=" << ret << endl;
        return false;
    }

    if (!status.powered_on) {
        ret = robot.power_on();
        cout << "power_on ret=" << ret << endl;
        if (ret != 0) return false;
        this_thread::sleep_for(chrono::milliseconds(1000));
    }

    if (!status.enabled) {
        ret = robot.enable_robot();
        cout << "enable_robot ret=" << ret << endl;
        if (ret != 0) return false;
        this_thread::sleep_for(chrono::milliseconds(1000));
    }

    RobotStatus_simple after{};
    ret = robot.get_robot_status_simple(&after);
    cout << "status after power/enable: err=" << ret
         << ", powered_on=" << after.powered_on
         << ", enabled=" << after.enabled << endl;
    return ret == 0 && after.powered_on && after.enabled;
}

bool wait_dual_target(JAKAZuRobot& robot,
                      const double left_target[7],
                      const double right_target[7],
                      double tol_deg,
                      int timeout_ms,
                      double* out_left_err_deg,
                      double* out_right_err_deg)
{
    const auto deadline = chrono::steady_clock::now() + chrono::milliseconds(timeout_ms);
    double left_err = numeric_limits<double>::infinity();
    double right_err = numeric_limits<double>::infinity();

    while (chrono::steady_clock::now() < deadline) {
        double left_now[7];
        double right_now[7];
        if (read_current_dual(robot, left_now, right_now)) {
            left_err = max_delta_deg(left_now, left_target);
            right_err = max_delta_deg(right_now, right_target);
            if (left_err <= tol_deg && right_err <= tol_deg) {
                if (out_left_err_deg) *out_left_err_deg = left_err;
                if (out_right_err_deg) *out_right_err_deg = right_err;
                return true;
            }
        }
        this_thread::sleep_for(chrono::milliseconds(50));
    }

    if (out_left_err_deg) *out_left_err_deg = left_err;
    if (out_right_err_deg) *out_right_err_deg = right_err;
    return false;
}

int move_dual(JAKAZuRobot& robot,
              const double left[7],
              const double right[7],
              double vel_deg,
              double acc_deg)
{
    MultiMovInfoList mov{};
    mov.count = 2;
    for (int arm = 0; arm < 2; ++arm) {
        mov.info[arm].motion_unit_type = 0;
        mov.info[arm].motion_unit_id = arm;
        mov.info[arm].move_type = JOINT_MOVE;
        mov.info[arm].move_mode = ABS;
        const double* q = arm == 0 ? left : right;
        for (int j = 0; j < 7; ++j) {
            mov.info[arm].movej_info.end_pos[j] = q[j];
        }
        mov.info[arm].movej_info.j_vel = deg2rad(vel_deg);
        mov.info[arm].movej_info.j_acc = deg2rad(acc_deg);
        mov.info[arm].movej_info.j_jerk = 0.0;
        mov.info[arm].movej_info.blend_tol = 0.0;
    }
    return robot.multi_mov_with_ext(&mov, true, nullptr, 0);
}

void print_usage(const char* exe)
{
    cout << "用法:" << endl;
    cout << "  " << exe << " <selected_sequence.csv> <robot_ip> <local_ip> <vel_deg> <acc_deg> [EXECUTE]" << endl;
    cout << "默认dry-run，不发送运动命令。" << endl;
}

int main(int argc, char* argv[])
{
    if (argc < 6) {
        print_usage(argv[0]);
        return 2;
    }

    const string csv_path = argv[1];
    const string robot_ip = argv[2];
    const string local_ip = argv[3];
    const double vel_deg = atof(argv[4]);
    const double acc_deg = atof(argv[5]);
    const bool execute = argc > 6 && string(argv[6]) == "EXECUTE";
    const double start_tol_deg = 0.5;
    const double max_step_limit_deg = 5.0;

    vector<DualPoint> seq;
    if (!load_sequence(csv_path, seq)) {
        return 3;
    }

    double max_step = 0.0;
    for (size_t i = 1; i < seq.size(); ++i) {
        max_step = max(max_step, max_delta_deg(seq[i - 1].left, seq[i].left));
        max_step = max(max_step, max_delta_deg(seq[i - 1].right, seq[i].right));
    }
    cout << fixed << setprecision(6);
    cout << "loaded selected sequence: points=" << seq.size()
         << ", max adjacent joint step=" << max_step << " deg" << endl;
    if (max_step > max_step_limit_deg) {
        cerr << "拒绝执行：相邻关节跳变过大" << endl;
        return 4;
    }

    JAKAZuRobot robot;
    int ret = robot.login_in(robot_ip.c_str());
    cout << "login ret=" << ret << endl;
    if (ret != 0) return 5;

    ret = robot.edg_init(true, local_ip.c_str());
    cout << "edg_init ret=" << ret << endl;
    if (ret != 0) {
        robot.login_out();
        return 6;
    }

    double cur_left[7];
    double cur_right[7];
    if (!read_current_dual(robot, cur_left, cur_right)) {
        robot.login_out();
        return 7;
    }

    const double left_start_diff = max_delta_deg(cur_left, seq.front().left);
    const double right_start_diff = max_delta_deg(cur_right, seq.front().right);
    cout << "current vs CSV first point max diff: left="
         << left_start_diff << " deg, right=" << right_start_diff << " deg" << endl;

    if (left_start_diff > start_tol_deg || right_start_diff > start_tol_deg) {
        cout << "DRY-RUN/EXECUTE拒绝：当前机器人不在selected sequence起点。" << endl;
        cout << "需要先安全移动到起点，或用当前姿态重新生成轨迹。" << endl;
        robot.login_out();
        return 8;
    }

    if (!execute) {
        cout << "DRY-RUN完成：起点匹配，未发送运动命令。最后加 EXECUTE 才会执行。" << endl;
        robot.login_out();
        return 0;
    }

    if (!ensure_robot_ready(robot)) {
        cerr << "拒绝执行：机器人未处于上电+使能就绪状态。" << endl;
        robot.login_out();
        return 10;
    }

    cout << "开始执行双臂selected sequence: vel=" << vel_deg
         << " deg/s acc=" << acc_deg << " deg/s^2" << endl;
    for (size_t i = 1; i < seq.size(); ++i) {
        ret = move_dual(robot, seq[i].left, seq[i].right, vel_deg, acc_deg);
        if (ret != 0) {
            cerr << "第 " << seq[i].step << " 个点执行失败 ret=" << ret << endl;
            robot.login_out();
            return 9;
        }
        double left_err = numeric_limits<double>::infinity();
        double right_err = numeric_limits<double>::infinity();
        const bool reached = wait_dual_target(
            robot, seq[i].left, seq[i].right, 0.3, 15000, &left_err, &right_err);
        if (!reached) {
            cerr << "第 " << seq[i].step
                 << " 个点等待到位超时: left_err=" << left_err
                 << " deg, right_err=" << right_err << " deg" << endl;
            robot.login_out();
            return 11;
        }
        if ((i + 1) % 5 == 0 || i + 1 == seq.size()) {
            cout << "已执行 " << (i + 1) << "/" << seq.size() << endl;
        }
    }

    cout << "执行完成" << endl;
    robot.login_out();
    return 0;
}
