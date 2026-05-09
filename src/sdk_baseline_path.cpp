/**
 * @file sdk_baseline_path.cpp
 * @brief SDK kine_inverse baseline for an existing QP path CSV.
 *
 * This tool does not send motion commands. It reconstructs each waypoint pose
 * from the QP joint solution, keeps the original requested target position,
 * and asks the SDK IK to solve the same waypoint sequence.
 */

#include <JAKAZuRobot.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <sstream>
#include <string>
#include <vector>

using namespace std;

static double deg2rad(double x) { return x * M_PI / 180.0; }
static double rad2deg(double x) { return x * 180.0 / M_PI; }

const double Q_MIN[7] = {-2.88, -2.02, -2.53, -2.88, -2.53, -2.66, -2.53};
const double Q_MAX[7] = { 2.88,  2.02,  2.53,  2.88,  2.53,  2.66,  2.53};

struct QpRow {
    int step = 0;
    double target_x = 0.0;
    double target_y = 0.0;
    double target_z = 0.0;
    array<double, 7> q_rad{};
};

vector<string> split_csv_line(const string& line)
{
    vector<string> cells;
    string cell;
    stringstream ss(line);
    while (getline(ss, cell, ',')) {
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

double parse_double(const string& value)
{
    char* end = nullptr;
    const double out = strtod(value.c_str(), &end);
    return end == value.c_str() ? numeric_limits<double>::quiet_NaN() : out;
}

JointValue to_joint_value(const array<double, 7>& q)
{
    JointValue out{};
    for (int i = 0; i < 7; ++i) {
        out.jVal[i] = q[i];
    }
    return out;
}

array<double, 7> from_joint_value(const JointValue& q)
{
    array<double, 7> out{};
    for (int i = 0; i < 7; ++i) {
        out[i] = q.jVal[i];
    }
    return out;
}

bool load_qp_csv(const string& path, vector<QpRow>& rows)
{
    ifstream in(path);
    if (!in.is_open()) {
        cerr << "无法打开QP路径CSV: " << path << endl;
        return false;
    }

    string line;
    if (!getline(in, line)) {
        cerr << "CSV为空: " << path << endl;
        return false;
    }

    const vector<string> header = split_csv_line(line);
    const int step_col = find_column(header, "step");
    const int target_x_col = find_column(header, "target_x");
    const int target_y_col = find_column(header, "target_y");
    const int target_z_col = find_column(header, "target_z");
    int q_cols[7] = {};
    for (int i = 0; i < 7; ++i) {
        ostringstream name;
        name << "q" << (i + 1) << "_deg";
        q_cols[i] = find_column(header, name.str());
    }

    if (target_x_col < 0 || target_y_col < 0 || target_z_col < 0) {
        cerr << "CSV缺少 target_x/target_y/target_z 列" << endl;
        return false;
    }
    for (int i = 0; i < 7; ++i) {
        if (q_cols[i] < 0) {
            cerr << "CSV缺少 q" << (i + 1) << "_deg 列" << endl;
            return false;
        }
    }

    rows.clear();
    while (getline(in, line)) {
        if (line.empty()) {
            continue;
        }
        const vector<string> cells = split_csv_line(line);
        QpRow row;
        row.step = step_col >= 0 && step_col < static_cast<int>(cells.size())
            ? atoi(cells[step_col].c_str())
            : static_cast<int>(rows.size()) + 1;
        if (target_x_col >= static_cast<int>(cells.size()) ||
            target_y_col >= static_cast<int>(cells.size()) ||
            target_z_col >= static_cast<int>(cells.size())) {
            cerr << "CSV第 " << row.step << " 行目标列不足" << endl;
            return false;
        }

        row.target_x = parse_double(cells[target_x_col]);
        row.target_y = parse_double(cells[target_y_col]);
        row.target_z = parse_double(cells[target_z_col]);
        if (!isfinite(row.target_x) || !isfinite(row.target_y) || !isfinite(row.target_z)) {
            cerr << "CSV第 " << row.step << " 行目标位置非法" << endl;
            return false;
        }

        for (int i = 0; i < 7; ++i) {
            if (q_cols[i] >= static_cast<int>(cells.size())) {
                cerr << "CSV第 " << row.step << " 行关节列不足" << endl;
                return false;
            }
            const double q_deg = parse_double(cells[q_cols[i]]);
            if (!isfinite(q_deg)) {
                cerr << "CSV第 " << row.step << " 行关节角非法" << endl;
                return false;
            }
            row.q_rad[i] = deg2rad(q_deg);
        }
        rows.push_back(row);
    }

    if (rows.empty()) {
        cerr << "CSV没有路径点" << endl;
        return false;
    }
    return true;
}

double position_error_mm(const CartesianPose& a, const CartesianPose& b)
{
    const double dx = a.tran.x - b.tran.x;
    const double dy = a.tran.y - b.tran.y;
    const double dz = a.tran.z - b.tran.z;
    return sqrt(dx * dx + dy * dy + dz * dz);
}

double max_delta_deg(const array<double, 7>& a, const array<double, 7>& b)
{
    double out = 0.0;
    for (int i = 0; i < 7; ++i) {
        out = max(out, abs(rad2deg(b[i] - a[i])));
    }
    return out;
}

double total_delta_deg(const array<double, 7>& a, const array<double, 7>& b)
{
    double sum_sq = 0.0;
    for (int i = 0; i < 7; ++i) {
        const double d = rad2deg(b[i] - a[i]);
        sum_sq += d * d;
    }
    return sqrt(sum_sq);
}

double min_joint_margin_deg(const array<double, 7>& q)
{
    double min_margin = numeric_limits<double>::infinity();
    for (int i = 0; i < 7; ++i) {
        min_margin = min(min_margin, rad2deg(min(q[i] - Q_MIN[i], Q_MAX[i] - q[i])));
    }
    return min_margin;
}

void write_header(ofstream& out)
{
    out << "step,target_x,target_y,target_z,"
        << "sdk_ik_success,ik_ret,fk_ret,sdk_fk_pos_err_mm,"
        << "sdk_min_margin_deg,sdk_max_delta_from_prev_deg,"
        << "sdk_total_delta_from_qp_start_deg,sdk_max_delta_from_qp_deg";
    for (int i = 0; i < 7; ++i) {
        out << ",sdk_q" << (i + 1) << "_deg";
    }
    out << "\n";
}

void print_usage(const char* exe)
{
    cout << "用法:" << endl;
    cout << "  " << exe << " <qp_path_csv> <out_csv> [robot_ip] [arm_id]" << endl;
    cout << "示例:" << endl;
    cout << "  " << exe << " build/path_photo_far2_820_120_390.csv build/sdk_baseline_photo_far2.csv 10.5.5.100 0" << endl;
}

int main(int argc, char* argv[])
{
    if (argc < 3) {
        print_usage(argv[0]);
        return 2;
    }

    const string qp_csv = argv[1];
    const string out_csv = argv[2];
    const string robot_ip = argc > 3 ? argv[3] : "10.5.5.100";
    const int arm_id = argc > 4 ? atoi(argv[4]) : 0;
    if (arm_id != 0 && arm_id != 1) {
        cerr << "arm_id只能是0或1" << endl;
        return 2;
    }

    vector<QpRow> rows;
    if (!load_qp_csv(qp_csv, rows)) {
        return 3;
    }

    ofstream out(out_csv);
    if (!out.is_open()) {
        cerr << "无法写入: " << out_csv << endl;
        return 4;
    }
    out << fixed << setprecision(6);
    write_header(out);

    JAKAZuRobot robot;
    const int login_ret = robot.login_in(robot_ip.c_str());
    cout << "login ret=" << login_ret << endl;
    if (login_ret != 0) {
        return 5;
    }

    array<double, 7> qp_start = rows.front().q_rad;
    array<double, 7> sdk_prev = rows.front().q_rad;
    int success_count = 0;
    double max_pos_err = 0.0;
    double min_margin = numeric_limits<double>::infinity();
    double max_step = 0.0;
    double max_qp_diff = 0.0;

    for (size_t i = 0; i < rows.size(); ++i) {
        const QpRow& row = rows[i];
        const JointValue qp_joint = to_joint_value(row.q_rad);
        CartesianPose target{};
        const int qp_fk_ret = robot.kine_forward(arm_id, &qp_joint, &target);
        if (qp_fk_ret == 0) {
            target.tran.x = row.target_x;
            target.tran.y = row.target_y;
            target.tran.z = row.target_z;
        }

        JointValue seed = to_joint_value(sdk_prev);
        JointValue sdk_joint{};
        CartesianPose sdk_fk{};
        int ik_ret = -1;
        int fk_ret = -1;
        double pos_err = numeric_limits<double>::quiet_NaN();
        double margin = numeric_limits<double>::quiet_NaN();
        double step = numeric_limits<double>::quiet_NaN();
        double total = numeric_limits<double>::quiet_NaN();
        double qp_diff = numeric_limits<double>::quiet_NaN();
        array<double, 7> sdk_q{};

        if (qp_fk_ret == 0) {
            ik_ret = robot.kine_inverse(arm_id, &seed, &target, &sdk_joint);
            if (ik_ret == 0) {
                fk_ret = robot.kine_forward(arm_id, &sdk_joint, &sdk_fk);
                if (fk_ret == 0) {
                    sdk_q = from_joint_value(sdk_joint);
                    pos_err = position_error_mm(sdk_fk, target);
                    margin = min_joint_margin_deg(sdk_q);
                    step = max_delta_deg(sdk_prev, sdk_q);
                    total = total_delta_deg(qp_start, sdk_q);
                    qp_diff = max_delta_deg(row.q_rad, sdk_q);
                    sdk_prev = sdk_q;

                    ++success_count;
                    max_pos_err = max(max_pos_err, pos_err);
                    min_margin = min(min_margin, margin);
                    max_step = max(max_step, step);
                    max_qp_diff = max(max_qp_diff, qp_diff);
                }
            }
        } else {
            fk_ret = qp_fk_ret;
        }

        out << row.step << ","
            << row.target_x << ","
            << row.target_y << ","
            << row.target_z << ","
            << (ik_ret == 0 && fk_ret == 0 ? 1 : 0) << ","
            << ik_ret << ","
            << fk_ret << ","
            << pos_err << ","
            << margin << ","
            << step << ","
            << total << ","
            << qp_diff;
        for (int j = 0; j < 7; ++j) {
            out << "," << (ik_ret == 0 && fk_ret == 0 ? rad2deg(sdk_q[j]) : numeric_limits<double>::quiet_NaN());
        }
        out << "\n";

        if (i < 5 || (i + 1) % 20 == 0 || i + 1 == rows.size()) {
            cout << "step " << setw(3) << (i + 1) << "/" << rows.size()
                 << " success=" << (ik_ret == 0 && fk_ret == 0 ? 1 : 0)
                 << " pos_err=" << pos_err
                 << " margin=" << margin
                 << " sdk_step=" << step
                 << " qp_diff=" << qp_diff
                 << endl;
        }
    }

    robot.login_out();

    cout << "\n========== SDK baseline结果 ==========" << endl;
    cout << "输入QP路径: " << qp_csv << endl;
    cout << "输出CSV: " << out_csv << endl;
    cout << "成功waypoint数: " << success_count << "/" << rows.size() << endl;
    if (success_count > 0) {
        cout << "最大SDK FK位置误差: " << max_pos_err << " mm" << endl;
        cout << "最小SDK关节限位裕度: " << min_margin << " deg" << endl;
        cout << "最大SDK相邻关节跳变: " << max_step << " deg" << endl;
        cout << "SDK解相对QP解最大差值: " << max_qp_diff << " deg" << endl;
    }

    return success_count == static_cast<int>(rows.size()) ? 0 : 1;
}
