/**
 * @file collect_dual_ik_candidates.cpp
 * @brief Collect multi-seed SDK IK candidates for dual-arm 6D pose waypoints.
 *
 * This tool does not send motion commands. It only calls SDK kine_inverse and
 * kine_forward, then writes candidate and unique-count CSV files for research.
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

static const double kJointLowerDeg[7] = {
    -360.0, -105.0, -360.0, -145.0, -360.0, -105.0, -360.0
};

static const double kJointUpperDeg[7] = {
    360.0, 105.0, 360.0, 30.0, 360.0, 105.0, 360.0
};

static const double kLeftSafeSeedDeg[7] = {
    -25, -5, 0, -40, 100, -60, 15
};

static const double kRightSafeSeedDeg[7] = {
    25, -10, 0, -40, -100, 36, 0
};

struct PoseWaypoint {
    int step = 0;
    double s = 0.0;
    CartesianPose left{};
    CartesianPose right{};
};

struct SeedSpec {
    string name;
    JointValue joint{};
};

struct Candidate {
    int step = 0;
    string arm;
    string seed_name;
    int ik_ret = -1;
    int fk_ret = -1;
    bool valid = false;
    bool unique = false;
    double fk_pos_err_mm = numeric_limits<double>::quiet_NaN();
    double fk_rot_err_rad = numeric_limits<double>::quiet_NaN();
    double min_margin_deg = numeric_limits<double>::quiet_NaN();
    double seed_delta_max_deg = numeric_limits<double>::quiet_NaN();
    JointValue seed{};
    JointValue q{};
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

JointValue joint_from_deg(const double* q_deg)
{
    JointValue q{};
    for (int i = 0; i < 7; ++i) {
        q.jVal[i] = deg2rad(q_deg[i]);
    }
    return q;
}

double clamp_joint_rad(int index, double value)
{
    return max(deg2rad(kJointLowerDeg[index]),
               min(deg2rad(kJointUpperDeg[index]), value));
}

JointValue make_mid_joint()
{
    JointValue q{};
    for (int i = 0; i < 7; ++i) {
        q.jVal[i] = deg2rad(0.5 * (kJointLowerDeg[i] + kJointUpperDeg[i]));
    }
    return q;
}

JointValue make_perturbed_joint(const JointValue& base, const double* offset_deg)
{
    JointValue q = base;
    for (int i = 0; i < 7; ++i) {
        q.jVal[i] = clamp_joint_rad(i, base.jVal[i] + deg2rad(offset_deg[i]));
    }
    return q;
}

double wrap_angle_rad(double angle)
{
    while (angle > M_PI) angle -= 2.0 * M_PI;
    while (angle < -M_PI) angle += 2.0 * M_PI;
    return angle;
}

double pose_position_error_mm(const CartesianPose& a, const CartesianPose& b)
{
    const double dx = a.tran.x - b.tran.x;
    const double dy = a.tran.y - b.tran.y;
    const double dz = a.tran.z - b.tran.z;
    return sqrt(dx * dx + dy * dy + dz * dz);
}

double pose_rpy_error_rad(const CartesianPose& a, const CartesianPose& b)
{
    const double drx = wrap_angle_rad(a.rpy.rx - b.rpy.rx);
    const double dry = wrap_angle_rad(a.rpy.ry - b.rpy.ry);
    const double drz = wrap_angle_rad(a.rpy.rz - b.rpy.rz);
    return sqrt(drx * drx + dry * dry + drz * drz);
}

double max_joint_delta_deg(const JointValue& a, const JointValue& b)
{
    double out = 0.0;
    for (int i = 0; i < 7; ++i) {
        out = max(out, abs(rad2deg(b.jVal[i] - a.jVal[i])));
    }
    return out;
}

double min_joint_margin_deg(const JointValue& q)
{
    double out = numeric_limits<double>::infinity();
    for (int i = 0; i < 7; ++i) {
        const double q_deg = rad2deg(q.jVal[i]);
        out = min(out, min(q_deg - kJointLowerDeg[i], kJointUpperDeg[i] - q_deg));
    }
    return out;
}

bool joint_near(const JointValue& a, const JointValue& b, double tol_deg)
{
    return max_joint_delta_deg(a, b) < tol_deg;
}

string joint_csv_deg(const JointValue& q)
{
    ostringstream oss;
    oss << fixed << setprecision(6);
    for (int i = 0; i < 7; ++i) {
        if (i > 0) {
            oss << ",";
        }
        oss << rad2deg(q.jVal[i]);
    }
    return oss.str();
}

bool load_waypoints(const string& path, vector<PoseWaypoint>& waypoints)
{
    ifstream in(path);
    if (!in.is_open()) {
        cerr << "无法打开 waypoint CSV: " << path << endl;
        return false;
    }

    string line;
    if (!getline(in, line)) {
        cerr << "waypoint CSV为空: " << path << endl;
        return false;
    }

    const vector<string> header = split_csv_line(line);
    map<string, int> col;
    for (size_t i = 0; i < header.size(); ++i) {
        col[header[i]] = static_cast<int>(i);
    }

    const char* required[] = {
        "step", "s",
        "left_x", "left_y", "left_z", "left_rx", "left_ry", "left_rz",
        "right_x", "right_y", "right_z", "right_rx", "right_ry", "right_rz"
    };
    for (size_t i = 0; i < sizeof(required) / sizeof(required[0]); ++i) {
        if (col.find(required[i]) == col.end()) {
            cerr << "waypoint CSV缺少列: " << required[i] << endl;
            return false;
        }
    }

    waypoints.clear();
    while (getline(in, line)) {
        if (line.empty()) {
            continue;
        }
        const vector<string> cells = split_csv_line(line);
        PoseWaypoint wp;
        wp.step = atoi(cells[col["step"]].c_str());
        wp.s = parse_double(cells[col["s"]]);
        wp.left.tran.x = parse_double(cells[col["left_x"]]);
        wp.left.tran.y = parse_double(cells[col["left_y"]]);
        wp.left.tran.z = parse_double(cells[col["left_z"]]);
        wp.left.rpy.rx = parse_double(cells[col["left_rx"]]);
        wp.left.rpy.ry = parse_double(cells[col["left_ry"]]);
        wp.left.rpy.rz = parse_double(cells[col["left_rz"]]);
        wp.right.tran.x = parse_double(cells[col["right_x"]]);
        wp.right.tran.y = parse_double(cells[col["right_y"]]);
        wp.right.tran.z = parse_double(cells[col["right_z"]]);
        wp.right.rpy.rx = parse_double(cells[col["right_rx"]]);
        wp.right.rpy.ry = parse_double(cells[col["right_ry"]]);
        wp.right.rpy.rz = parse_double(cells[col["right_rz"]]);
        waypoints.push_back(wp);
    }

    if (waypoints.empty()) {
        cerr << "waypoint CSV没有数据行" << endl;
        return false;
    }
    return true;
}

vector<SeedSpec> make_seed_set(int arm_id)
{
    const JointValue safe = joint_from_deg(arm_id == 0 ? kLeftSafeSeedDeg : kRightSafeSeedDeg);
    const JointValue mid = make_mid_joint();
    const double offset_a[7] = {5, -5, 5, -5, 5, -5, 5};
    const double offset_b[7] = {-5, 5, -5, 5, -5, 5, -5};
    const double offset_c[7] = {10, 0, -10, 0, 10, 0, -10};
    const double offset_d[7] = {-10, 0, 10, 0, -10, 0, 10};
    const double offset_e[7] = {0, 10, 0, -10, 0, 10, 0};
    const double offset_f[7] = {15, -8, 12, -6, 10, -5, 8};
    const double offset_g[7] = {-15, 8, -12, 6, -10, 5, -8};

    vector<SeedSpec> seeds;
    seeds.push_back({"safe_seed", safe});
    seeds.push_back({"joint_mid", mid});
    seeds.push_back({"safe_plus_a", make_perturbed_joint(safe, offset_a)});
    seeds.push_back({"safe_plus_b", make_perturbed_joint(safe, offset_b)});
    seeds.push_back({"safe_plus_c", make_perturbed_joint(safe, offset_c)});
    seeds.push_back({"safe_plus_d", make_perturbed_joint(safe, offset_d)});
    seeds.push_back({"safe_plus_e", make_perturbed_joint(safe, offset_e)});
    seeds.push_back({"safe_plus_f", make_perturbed_joint(safe, offset_f)});
    seeds.push_back({"safe_plus_g", make_perturbed_joint(safe, offset_g)});
    return seeds;
}

void append_current_seed_set(vector<SeedSpec>& seeds, const JointValue& current)
{
    const double offset_a[7] = {2, -2, 2, -2, 2, -2, 2};
    const double offset_b[7] = {-2, 2, -2, 2, -2, 2, -2};
    const double offset_c[7] = {5, 0, -5, 0, 5, 0, -5};
    const double offset_d[7] = {-5, 0, 5, 0, -5, 0, 5};
    const double offset_e[7] = {0, 5, 0, -5, 0, 5, 0};

    seeds.push_back({"current", current});
    seeds.push_back({"current_plus_a", make_perturbed_joint(current, offset_a)});
    seeds.push_back({"current_plus_b", make_perturbed_joint(current, offset_b)});
    seeds.push_back({"current_plus_c", make_perturbed_joint(current, offset_c)});
    seeds.push_back({"current_plus_d", make_perturbed_joint(current, offset_d)});
    seeds.push_back({"current_plus_e", make_perturbed_joint(current, offset_e)});
}

vector<Candidate> collect_for_arm(JAKAZuRobot& robot,
                                  int arm_id,
                                  const string& arm_name,
                                  int step,
                                  const CartesianPose& target,
                                  const vector<SeedSpec>& seeds,
                                  double pos_tol_mm,
                                  double rot_tol_rad,
                                  double unique_tol_deg)
{
    vector<Candidate> out;
    vector<JointValue> unique_joints;

    for (size_t i = 0; i < seeds.size(); ++i) {
        Candidate c;
        c.step = step;
        c.arm = arm_name;
        c.seed_name = seeds[i].name;
        c.seed = seeds[i].joint;

        c.ik_ret = robot.kine_inverse(arm_id, &seeds[i].joint, &target, &c.q);
        if (c.ik_ret == 0) {
            CartesianPose check{};
            c.fk_ret = robot.kine_forward(arm_id, &c.q, &check);
            if (c.fk_ret == 0) {
                c.fk_pos_err_mm = pose_position_error_mm(check, target);
                c.fk_rot_err_rad = pose_rpy_error_rad(check, target);
                c.min_margin_deg = min_joint_margin_deg(c.q);
                c.seed_delta_max_deg = max_joint_delta_deg(seeds[i].joint, c.q);
                c.valid = c.fk_pos_err_mm <= pos_tol_mm &&
                          c.fk_rot_err_rad <= rot_tol_rad &&
                          c.min_margin_deg > 0.0;
            }
        }

        if (c.valid) {
            c.unique = true;
            for (size_t j = 0; j < unique_joints.size(); ++j) {
                if (joint_near(c.q, unique_joints[j], unique_tol_deg)) {
                    c.unique = false;
                    break;
                }
            }
            if (c.unique) {
                unique_joints.push_back(c.q);
            }
        }
        out.push_back(c);
    }

    return out;
}

void write_candidate_header(ofstream& out)
{
    out << "step,arm,seed_name,ik_ret,fk_ret,valid,unique,"
        << "fk_pos_err_mm,fk_rot_err_rad,min_margin_deg,seed_delta_max_deg,"
        << "seed_q1_deg,seed_q2_deg,seed_q3_deg,seed_q4_deg,seed_q5_deg,seed_q6_deg,seed_q7_deg,"
        << "q1_deg,q2_deg,q3_deg,q4_deg,q5_deg,q6_deg,q7_deg\n";
}

void write_candidate(ofstream& out, const Candidate& c)
{
    out << c.step << ","
        << c.arm << ","
        << c.seed_name << ","
        << c.ik_ret << ","
        << c.fk_ret << ","
        << (c.valid ? 1 : 0) << ","
        << (c.unique ? 1 : 0) << ","
        << c.fk_pos_err_mm << ","
        << c.fk_rot_err_rad << ","
        << c.min_margin_deg << ","
        << c.seed_delta_max_deg << ","
        << joint_csv_deg(c.seed) << ","
        << joint_csv_deg(c.q) << "\n";
}

void print_usage(const char* exe)
{
    cout << "用法:" << endl;
    cout << "  " << exe << " <dual_pose_waypoints.csv> <candidate_csv> <summary_csv> [robot_ip] [local_ip] [USE_CURRENT]" << endl;
    cout << "CSV列: step,s,left_x,left_y,left_z,left_rx,left_ry,left_rz,right_x,right_y,right_z,right_rx,right_ry,right_rz" << endl;
    cout << "USE_CURRENT会读取当前左右臂关节并追加 current/current_plus_* seeds，不发送运动命令。" << endl;
}

int main(int argc, char* argv[])
{
    if (argc < 4) {
        print_usage(argv[0]);
        return 2;
    }

    const string waypoint_csv = argv[1];
    const string candidate_csv = argv[2];
    const string summary_csv = argv[3];
    const string robot_ip = argc > 4 ? argv[4] : "10.5.5.100";
    const string local_ip = argc > 5 ? argv[5] : "";
    const bool use_current_seed = argc > 6 && string(argv[6]) == "USE_CURRENT";
    const double pos_tol_mm = 2.0;
    const double rot_tol_rad = deg2rad(2.0);
    const double unique_tol_deg = 0.1;

    vector<PoseWaypoint> waypoints;
    if (!load_waypoints(waypoint_csv, waypoints)) {
        return 3;
    }

    ofstream candidate_out(candidate_csv.c_str(), ios::out | ios::trunc);
    ofstream summary_out(summary_csv.c_str(), ios::out | ios::trunc);
    if (!candidate_out.is_open() || !summary_out.is_open()) {
        cerr << "无法打开输出CSV" << endl;
        return 4;
    }
    candidate_out << fixed << setprecision(6);
    summary_out << fixed << setprecision(6);
    write_candidate_header(candidate_out);
    summary_out << "step,left_valid,left_unique,right_valid,right_unique,pair_unique\n";

    JAKAZuRobot robot;
    const int login_ret = robot.login_in(robot_ip.c_str());
    cout << "login ret=" << login_ret << endl;
    if (login_ret != 0) {
        return 5;
    }

    vector<SeedSpec> left_seeds = make_seed_set(0);
    vector<SeedSpec> right_seeds = make_seed_set(1);
    if (use_current_seed) {
        if (local_ip.empty()) {
            cerr << "USE_CURRENT需要提供local_ip" << endl;
            robot.login_out();
            return 6;
        }
        const int edg_ret = robot.edg_init(true, local_ip.c_str());
        cout << "edg_init ret=" << edg_ret << endl;
        if (edg_ret != 0) {
            robot.login_out();
            return 7;
        }

        JointValue current_left{};
        JointValue current_right{};
        CartesianPose pose_left{};
        CartesianPose pose_right{};
        CartesianPose torque_pose{};
        JointValue torque_joint{};
        for (int k = 0; k < 5; ++k) {
            robot.edg_recv();
        }
        const int left_state_ret = robot.edg_get_stat(0, &current_left, &pose_left, &torque_pose, &torque_joint);
        const int right_state_ret = robot.edg_get_stat(1, &current_right, &pose_right, &torque_pose, &torque_joint);
        cout << "current seed read ret left/right=" << left_state_ret << "/" << right_state_ret << endl;
        if (left_state_ret == 0 && right_state_ret == 0) {
            append_current_seed_set(left_seeds, current_left);
            append_current_seed_set(right_seeds, current_right);
            cout << "appended current seeds, left seeds=" << left_seeds.size()
                 << " right seeds=" << right_seeds.size() << endl;
        } else {
            robot.login_out();
            return 8;
        }
    }

    for (size_t i = 0; i < waypoints.size(); ++i) {
        const PoseWaypoint& wp = waypoints[i];
        vector<Candidate> left = collect_for_arm(robot, 0, "left", wp.step, wp.left,
                                                 left_seeds, pos_tol_mm, rot_tol_rad, unique_tol_deg);
        vector<Candidate> right = collect_for_arm(robot, 1, "right", wp.step, wp.right,
                                                  right_seeds, pos_tol_mm, rot_tol_rad, unique_tol_deg);

        int left_valid = 0;
        int left_unique = 0;
        int right_valid = 0;
        int right_unique = 0;
        for (size_t j = 0; j < left.size(); ++j) {
            write_candidate(candidate_out, left[j]);
            if (left[j].valid) ++left_valid;
            if (left[j].unique) ++left_unique;
        }
        for (size_t j = 0; j < right.size(); ++j) {
            write_candidate(candidate_out, right[j]);
            if (right[j].valid) ++right_valid;
            if (right[j].unique) ++right_unique;
        }

        const int pair_unique = left_unique * right_unique;
        summary_out << wp.step << ","
                    << left_valid << ","
                    << left_unique << ","
                    << right_valid << ","
                    << right_unique << ","
                    << pair_unique << "\n";

        cout << "step " << wp.step
             << " left unique=" << left_unique
             << " right unique=" << right_unique
             << " pair=" << pair_unique << endl;
    }

    robot.login_out();
    cout << "candidate CSV: " << candidate_csv << endl;
    cout << "summary CSV: " << summary_csv << endl;
    return 0;
}
