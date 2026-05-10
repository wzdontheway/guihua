/**
 * @file joint_interp_baseline.cpp
 * @brief Joint-space interpolation baseline for a Cartesian waypoint path.
 *
 * This tool does not send motion commands. It uses the first QP joint waypoint
 * and the final SDK IK joint waypoint, linearly interpolates joint angles, then
 * verifies the resulting TCP path with SDK forward kinematics.
 */

#include <JAKAZuRobot.h>

#include <array>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

using namespace std;

static double deg2rad(double x) { return x * M_PI / 180.0; }
static double rad2deg(double x) { return x * 180.0 / M_PI; }

struct PathRow {
    int step = 0;
    double s = 0.0;
    double target_x = 0.0;
    double target_y = 0.0;
    double target_z = 0.0;
    double qp_error_mm = 0.0;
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

double parse_double(const string& text)
{
    char* end = nullptr;
    const double value = strtod(text.c_str(), &end);
    return end == text.c_str() ? numeric_limits<double>::quiet_NaN() : value;
}

JointValue to_joint_value(const array<double, 7>& q)
{
    JointValue out{};
    for (int i = 0; i < 7; ++i) {
        out.jVal[i] = q[i];
    }
    return out;
}

bool load_qp_path(const string& path, vector<PathRow>& rows)
{
    ifstream in(path);
    if (!in.is_open()) {
        cerr << "无法打开QP路径CSV: " << path << endl;
        return false;
    }

    string line;
    if (!getline(in, line)) {
        cerr << "QP路径CSV为空: " << path << endl;
        return false;
    }

    const vector<string> header = split_csv_line(line);
    const int step_col = find_column(header, "step");
    const int s_col = find_column(header, "s");
    const int x_col = find_column(header, "target_x");
    const int y_col = find_column(header, "target_y");
    const int z_col = find_column(header, "target_z");
    const int err_col = find_column(header, "error_mm");
    int q_cols[7] = {};
    for (int i = 0; i < 7; ++i) {
        ostringstream name;
        name << "q" << (i + 1) << "_deg";
        q_cols[i] = find_column(header, name.str());
    }

    if (step_col < 0 || s_col < 0 || x_col < 0 || y_col < 0 || z_col < 0 || err_col < 0) {
        cerr << "QP CSV缺少 step/s/target/error 列" << endl;
        return false;
    }
    for (int i = 0; i < 7; ++i) {
        if (q_cols[i] < 0) {
            cerr << "QP CSV缺少 q" << (i + 1) << "_deg 列" << endl;
            return false;
        }
    }

    rows.clear();
    while (getline(in, line)) {
        if (line.empty()) {
            continue;
        }
        const vector<string> cells = split_csv_line(line);
        PathRow row;
        row.step = atoi(cells[step_col].c_str());
        row.s = parse_double(cells[s_col]);
        row.target_x = parse_double(cells[x_col]);
        row.target_y = parse_double(cells[y_col]);
        row.target_z = parse_double(cells[z_col]);
        row.qp_error_mm = parse_double(cells[err_col]);
        for (int i = 0; i < 7; ++i) {
            row.q_rad[i] = deg2rad(parse_double(cells[q_cols[i]]));
        }
        rows.push_back(row);
    }

    return !rows.empty();
}

bool load_final_sdk_joint(const string& path, array<double, 7>& q_final)
{
    ifstream in(path);
    if (!in.is_open()) {
        cerr << "无法打开SDK baseline CSV: " << path << endl;
        return false;
    }

    string line;
    if (!getline(in, line)) {
        cerr << "SDK baseline CSV为空: " << path << endl;
        return false;
    }
    const vector<string> header = split_csv_line(line);
    int q_cols[7] = {};
    for (int i = 0; i < 7; ++i) {
        ostringstream name;
        name << "sdk_q" << (i + 1) << "_deg";
        q_cols[i] = find_column(header, name.str());
        if (q_cols[i] < 0) {
            cerr << "SDK baseline CSV缺少 " << name.str() << " 列" << endl;
            return false;
        }
    }

    vector<string> last_cells;
    while (getline(in, line)) {
        if (!line.empty()) {
            last_cells = split_csv_line(line);
        }
    }
    if (last_cells.empty()) {
        cerr << "SDK baseline CSV没有数据行" << endl;
        return false;
    }

    for (int i = 0; i < 7; ++i) {
        q_final[i] = deg2rad(parse_double(last_cells[q_cols[i]]));
    }
    return true;
}

double position_error_mm(const CartesianPose& pose, const PathRow& row)
{
    const double dx = pose.tran.x - row.target_x;
    const double dy = pose.tran.y - row.target_y;
    const double dz = pose.tran.z - row.target_z;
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

void print_usage(const char* exe)
{
    cout << "用法:" << endl;
    cout << "  " << exe << " <qp_path_csv> <sdk_baseline_csv> <out_csv> [robot_ip] [arm_id]" << endl;
}

int main(int argc, char* argv[])
{
    if (argc < 4) {
        print_usage(argv[0]);
        return 2;
    }

    const string qp_csv = argv[1];
    const string sdk_csv = argv[2];
    const string out_csv = argv[3];
    const string robot_ip = argc > 4 ? argv[4] : "10.5.5.100";
    const int arm_id = argc > 5 ? atoi(argv[5]) : 0;

    vector<PathRow> rows;
    array<double, 7> q_final{};
    if (!load_qp_path(qp_csv, rows) || !load_final_sdk_joint(sdk_csv, q_final)) {
        return 3;
    }

    ofstream out(out_csv);
    if (!out.is_open()) {
        cerr << "无法写入: " << out_csv << endl;
        return 4;
    }
    out << fixed << setprecision(6);
    out << "step,s,target_x,target_y,target_z,interp_x,interp_y,interp_z,"
        << "qp_error_mm,joint_interp_error_mm,joint_interp_step_deg\n";

    JAKAZuRobot robot;
    const int login_ret = robot.login_in(robot_ip.c_str());
    cout << "login ret=" << login_ret << endl;
    if (login_ret != 0) {
        return 5;
    }

    const array<double, 7> q_start = rows.front().q_rad;
    array<double, 7> q_prev = q_start;
    double max_interp_error = 0.0;
    double max_qp_error = 0.0;
    double max_interp_step = 0.0;

    for (size_t i = 0; i < rows.size(); ++i) {
        const PathRow& row = rows[i];
        array<double, 7> q_interp{};
        for (int j = 0; j < 7; ++j) {
            q_interp[j] = q_start[j] + row.s * (q_final[j] - q_start[j]);
        }

        const JointValue jv = to_joint_value(q_interp);
        CartesianPose pose{};
        const int fk_ret = robot.kine_forward(arm_id, &jv, &pose);
        if (fk_ret != 0) {
            cerr << "第 " << row.step << " 个关节插值点FK失败, ret=" << fk_ret << endl;
            robot.login_out();
            return 6;
        }

        const double interp_error = position_error_mm(pose, row);
        const double interp_step = i == 0 ? 0.0 : max_delta_deg(q_prev, q_interp);
        max_interp_error = max(max_interp_error, interp_error);
        max_qp_error = max(max_qp_error, row.qp_error_mm);
        max_interp_step = max(max_interp_step, interp_step);

        out << row.step << ","
            << row.s << ","
            << row.target_x << ","
            << row.target_y << ","
            << row.target_z << ","
            << pose.tran.x << ","
            << pose.tran.y << ","
            << pose.tran.z << ","
            << row.qp_error_mm << ","
            << interp_error << ","
            << interp_step << "\n";

        q_prev = q_interp;
    }

    robot.login_out();

    cout << "输出CSV: " << out_csv << endl;
    cout << "QP最大FK验证误差: " << max_qp_error << " mm" << endl;
    cout << "关节空间插值最大笛卡尔偏差: " << max_interp_error << " mm" << endl;
    cout << "关节空间插值最大相邻关节步长: " << max_interp_step << " deg" << endl;
    return 0;
}
