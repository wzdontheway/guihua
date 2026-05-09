#include <JAKAZuRobot.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define deg2rad(x) ((x) * M_PI / 180.0)
#define rad2deg(x) ((x) * 180.0 / M_PI)

static const char* kDefaultSummaryCsv =
    "/home/rx01268/jaka_ws/kargo_safety_ik/results/manual_targets_method_summary.csv";
static const char* kDefaultMetricsCsv =
    "/home/rx01268/jaka_ws/kargo_safety_ik/results/manual_targets_sdk_metrics.csv";
static const char* kDefaultLogDir =
    "/home/rx01268/jaka_ws/kargo_safety_ik/results/real_robot_logs";

static const double kLeftSafeDeg[7] = {-25, -5, 0, -40, 100, -60, 15};
static const double kRightSafeDeg[7] = {25, -10, 0, -40, -100, 36, 0};
static const double kJointLowerDeg[7] = {
    -359.9951, -89.9945, -359.9951, -134.9946, -359.9951, -89.9945, -359.9951
};
static const double kJointUpperDeg[7] = {
    359.9951, 89.9945, 359.9951, 29.9943, 359.9951, 89.9945, 359.9951
};

std::atomic<bool> g_stop(false);
std::mutex g_robot_mtx;

static const double kMaxWaypointStepDeg = 8.0;
static const double kReachToleranceDeg = 1.5;
static const int kSampleMs = 100;
static const double kMarginThresholdDeg = 20.0;
static const double kMaxPathLengthRatio = 1.25;
static const double kDlsOrientationWeightMm = 120.0;
static const double kDlsDamping = 0.08;
static const double kDlsMaxStepDeg = 2.0;
static const int kDlsMaxIterations = 400;

struct TargetRow
{
    std::string target_id;
    std::string arm;
    std::string method;
    std::string seed_name;
    JointValue q_start{};
    JointValue q_goal{};
    CartesianPose target_pose{};
    bool have_q_start = false;
    bool have_target_pose = false;
};

void handle_sigint(int)
{
    g_stop.store(true);
}

std::string trim(const std::string& value)
{
    size_t begin = 0;
    while (begin < value.size() &&
           (value[begin] == ' ' || value[begin] == '\t' ||
            value[begin] == '\r' || value[begin] == '\n')) {
        ++begin;
    }

    size_t end = value.size();
    while (end > begin &&
           (value[end - 1] == ' ' || value[end - 1] == '\t' ||
            value[end - 1] == '\r' || value[end - 1] == '\n')) {
        --end;
    }
    return value.substr(begin, end - begin);
}

std::vector<std::string> split_csv_line(const std::string& line)
{
    std::vector<std::string> fields;
    std::string field;
    bool in_quotes = false;
    for (size_t i = 0; i < line.size(); ++i) {
        const char c = line[i];
        if (c == '"') {
            if (in_quotes && i + 1 < line.size() && line[i + 1] == '"') {
                field.push_back('"');
                ++i;
            } else {
                in_quotes = !in_quotes;
            }
        } else if (c == ',' && !in_quotes) {
            fields.push_back(field);
            field.clear();
        } else {
            field.push_back(c);
        }
    }
    fields.push_back(field);
    return fields;
}

bool parse_joint_deg(const std::string& text, JointValue& out)
{
    std::istringstream iss(trim(text));
    for (int i = 0; i < 7; ++i) {
        double deg = 0.0;
        if (!(iss >> deg)) {
            return false;
        }
        out.jVal[i] = deg2rad(deg);
    }
    return true;
}

JointValue joint_from_deg(const double* deg)
{
    JointValue out{};
    for (int i = 0; i < 7; ++i) {
        out.jVal[i] = deg2rad(deg[i]);
    }
    return out;
}

std::string joint_to_deg_string(const JointValue& q)
{
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(4);
    for (int i = 0; i < 7; ++i) {
        if (i > 0) oss << " ";
        oss << rad2deg(q.jVal[i]);
    }
    return oss.str();
}

long long now_epoch_ms()
{
    const auto now = std::chrono::system_clock::now();
    return std::chrono::duration_cast<std::chrono::milliseconds>(
               now.time_since_epoch())
        .count();
}

std::string timestamp_for_filename()
{
    const auto now = std::chrono::system_clock::now();
    const std::time_t tt = std::chrono::system_clock::to_time_t(now);
    std::tm tm_buf{};
    localtime_r(&tt, &tm_buf);

    std::ostringstream oss;
    oss << std::put_time(&tm_buf, "%Y%m%d_%H%M%S");
    return oss.str();
}

std::string sanitize_name(std::string value)
{
    for (size_t i = 0; i < value.size(); ++i) {
        const char c = value[i];
        if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
              (c >= '0' && c <= '9') || c == '_' || c == '-')) {
            value[i] = '_';
        }
    }
    return value;
}

bool load_target_row(const std::string& csv_path,
                     const std::string& target_id,
                     const std::string& method,
                     TargetRow& out)
{
    std::ifstream in(csv_path.c_str());
    if (!in.is_open()) {
        std::cerr << "无法打开 summary csv: " << csv_path << std::endl;
        return false;
    }

    std::string header_line;
    if (!std::getline(in, header_line)) {
        std::cerr << "summary csv 为空: " << csv_path << std::endl;
        return false;
    }

    std::vector<std::string> header = split_csv_line(header_line);
    std::map<std::string, size_t> col;
    for (size_t i = 0; i < header.size(); ++i) {
        col[trim(header[i])] = i;
    }

    const char* required[] = {"target_id", "arm", "method", "seed_name", "q_deg"};
    for (size_t i = 0; i < sizeof(required) / sizeof(required[0]); ++i) {
        if (col.find(required[i]) == col.end()) {
            std::cerr << "summary csv 缺少列: " << required[i] << std::endl;
            return false;
        }
    }

    std::string line;
    while (std::getline(in, line)) {
        if (trim(line).empty()) continue;
        std::vector<std::string> row = split_csv_line(line);
        if (row.size() < header.size()) continue;

        const std::string row_target = trim(row[col["target_id"]]);
        const std::string row_method = trim(row[col["method"]]);
        if (row_target != target_id || row_method != method) {
            continue;
        }

        TargetRow target{};
        target.target_id = row_target;
        target.arm = trim(row[col["arm"]]);
        target.method = row_method;
        target.seed_name = trim(row[col["seed_name"]]);
        if (!parse_joint_deg(row[col["q_deg"]], target.q_goal)) {
            std::cerr << "q_deg 解析失败: target=" << target_id
                      << ", method=" << method << std::endl;
            return false;
        }
        out = target;
        return true;
    }

    std::cerr << "没有找到 target/method: " << target_id
              << " / " << method << std::endl;
    return false;
}

bool load_start_row(const std::string& csv_path,
                    const std::string& target_id,
                    JointValue& out)
{
    std::ifstream in(csv_path.c_str());
    if (!in.is_open()) {
        std::cerr << "无法打开 metrics csv: " << csv_path << std::endl;
        return false;
    }

    std::string header_line;
    if (!std::getline(in, header_line)) {
        return false;
    }

    std::vector<std::string> header = split_csv_line(header_line);
    std::map<std::string, size_t> col;
    for (size_t i = 0; i < header.size(); ++i) {
        col[trim(header[i])] = i;
    }
    if (col.find("target_id") == col.end() || col.find("q_current_deg") == col.end()) {
        return false;
    }

    std::string line;
    while (std::getline(in, line)) {
        std::vector<std::string> row = split_csv_line(line);
        if (row.size() < header.size()) continue;
        if (trim(row[col["target_id"]]) != target_id) continue;
        return parse_joint_deg(row[col["q_current_deg"]], out);
    }
    return false;
}

bool load_metrics_row(const std::string& csv_path,
                      const std::string& target_id,
                      TargetRow& target)
{
    std::ifstream in(csv_path.c_str());
    if (!in.is_open()) {
        std::cerr << "无法打开 metrics csv: " << csv_path << std::endl;
        return false;
    }

    std::string header_line;
    if (!std::getline(in, header_line)) {
        return false;
    }

    std::vector<std::string> header = split_csv_line(header_line);
    std::map<std::string, size_t> col;
    for (size_t i = 0; i < header.size(); ++i) {
        col[trim(header[i])] = i;
    }

    const char* required[] = {
        "target_id", "q_current_deg", "x_mm", "y_mm", "z_mm",
        "roll_rad", "pitch_rad", "yaw_rad"
    };
    for (size_t i = 0; i < sizeof(required) / sizeof(required[0]); ++i) {
        if (col.find(required[i]) == col.end()) {
            std::cerr << "metrics csv 缺少列: " << required[i] << std::endl;
            return false;
        }
    }

    std::string line;
    while (std::getline(in, line)) {
        std::vector<std::string> row = split_csv_line(line);
        if (row.size() < header.size()) continue;
        if (trim(row[col["target_id"]]) != target_id) continue;

        if (parse_joint_deg(row[col["q_current_deg"]], target.q_start)) {
            target.have_q_start = true;
        }

        target.target_pose.tran.x = std::atof(row[col["x_mm"]].c_str());
        target.target_pose.tran.y = std::atof(row[col["y_mm"]].c_str());
        target.target_pose.tran.z = std::atof(row[col["z_mm"]].c_str());
        target.target_pose.rpy.rx = std::atof(row[col["roll_rad"]].c_str());
        target.target_pose.rpy.ry = std::atof(row[col["pitch_rad"]].c_str());
        target.target_pose.rpy.rz = std::atof(row[col["yaw_rad"]].c_str());
        target.have_target_pose = true;
        return true;
    }

    std::cerr << "metrics csv 没有找到 target: " << target_id << std::endl;
    return false;
}

bool is_high_risk_target(const std::string& target_id)
{
    return target_id == "T05" || target_id == "T07";
}

void write_log_header(std::ofstream& out)
{
    out << "epoch_ms,stage,recv_ret,left_ret,right_ret,left_j1,left_j2,left_j3,left_j4,left_j5,left_j6,left_j7,"
           "right_j1,right_j2,right_j3,right_j4,right_j5,right_j6,right_j7,"
           "left_x,left_y,left_z,left_rx,left_ry,left_rz,"
           "right_x,right_y,right_z,right_rx,right_ry,right_rz,"
           "active_arm_error_deg\n";
}

bool joint_plausible(const JointValue& joint)
{
    for (int i = 0; i < 7; ++i) {
        const double deg = rad2deg(joint.jVal[i]);
        if (!std::isfinite(deg) || std::abs(deg) > 1000.0) {
            return false;
        }
    }
    return true;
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
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

double pose_rpy_error_rad(const CartesianPose& a, const CartesianPose& b)
{
    const double drx = wrap_angle_rad(a.rpy.rx - b.rpy.rx);
    const double dry = wrap_angle_rad(a.rpy.ry - b.rpy.ry);
    const double drz = wrap_angle_rad(a.rpy.rz - b.rpy.rz);
    return std::sqrt(drx * drx + dry * dry + drz * drz);
}

double pose_rotation_span_rad(const CartesianPose& a, const CartesianPose& b)
{
    const double drx = wrap_angle_rad(b.rpy.rx - a.rpy.rx);
    const double dry = wrap_angle_rad(b.rpy.ry - a.rpy.ry);
    const double drz = wrap_angle_rad(b.rpy.rz - a.rpy.rz);
    return std::sqrt(drx * drx + dry * dry + drz * drz);
}

CartesianPose interpolate_pose(const CartesianPose& a,
                               const CartesianPose& b,
                               double s)
{
    CartesianPose out{};
    out.tran.x = (1.0 - s) * a.tran.x + s * b.tran.x;
    out.tran.y = (1.0 - s) * a.tran.y + s * b.tran.y;
    out.tran.z = (1.0 - s) * a.tran.z + s * b.tran.z;

    out.rpy.rx = a.rpy.rx + s * wrap_angle_rad(b.rpy.rx - a.rpy.rx);
    out.rpy.ry = a.rpy.ry + s * wrap_angle_rad(b.rpy.ry - a.rpy.ry);
    out.rpy.rz = a.rpy.rz + s * wrap_angle_rad(b.rpy.rz - a.rpy.rz);
    return out;
}

double max_joint_error_deg(const JointValue& current, const JointValue& target)
{
    double max_err = 0.0;
    for (int i = 0; i < 7; ++i) {
        max_err = std::max(max_err, std::abs(rad2deg(current.jVal[i] - target.jVal[i])));
    }
    return max_err;
}

struct RobotSample
{
    int recv_ret = -1;
    int left_ret = -1;
    int right_ret = -1;
    JointValue left_joint{};
    JointValue right_joint{};
    CartesianPose left_pose{};
    CartesianPose right_pose{};

    bool valid_arm(int arm_id) const
    {
        if (arm_id == 0) {
            return left_ret == 0 && joint_plausible(left_joint);
        }
        return right_ret == 0 && joint_plausible(right_joint);
    }

    const JointValue& arm_joint(int arm_id) const
    {
        return arm_id == 0 ? left_joint : right_joint;
    }
};

RobotSample read_robot_sample(JAKAZuRobot& robot)
{
    RobotSample sample{};
    CartesianPose left_sensor_torque{};
    CartesianPose right_sensor_torque{};
    JointValue left_joint_torque{};
    JointValue right_joint_torque{};
    sample.recv_ret = robot.edg_recv();
    sample.left_ret = robot.edg_get_stat(0,
                                         &sample.left_joint,
                                         &sample.left_pose,
                                         &left_sensor_torque,
                                         &left_joint_torque);
    sample.right_ret = robot.edg_get_stat(1,
                                          &sample.right_joint,
                                          &sample.right_pose,
                                          &right_sensor_torque,
                                          &right_joint_torque);
    return sample;
}

void write_log_sample(JAKAZuRobot& robot,
                      std::ofstream& out,
                      const std::string& stage,
                      int active_arm_id,
                      const JointValue* active_target)
{
    RobotSample sample = read_robot_sample(robot);

    double active_error = std::numeric_limits<double>::quiet_NaN();
    if (active_target != nullptr && sample.valid_arm(active_arm_id)) {
        active_error = max_joint_error_deg(sample.arm_joint(active_arm_id), *active_target);
    }

    out << now_epoch_ms() << "," << stage
        << "," << sample.recv_ret
        << "," << sample.left_ret
        << "," << sample.right_ret;

    if (sample.left_ret == 0 && joint_plausible(sample.left_joint)) {
        for (int i = 0; i < 7; ++i) out << "," << rad2deg(sample.left_joint.jVal[i]);
    } else {
        for (int i = 0; i < 7; ++i) out << ",nan";
    }
    if (sample.right_ret == 0 && joint_plausible(sample.right_joint)) {
        for (int i = 0; i < 7; ++i) out << "," << rad2deg(sample.right_joint.jVal[i]);
    } else {
        for (int i = 0; i < 7; ++i) out << ",nan";
    }

    if (sample.left_ret == 0 && joint_plausible(sample.left_joint)) {
        out << "," << sample.left_pose.tran.x
            << "," << sample.left_pose.tran.y
            << "," << sample.left_pose.tran.z
            << "," << sample.left_pose.rpy.rx
            << "," << sample.left_pose.rpy.ry
            << "," << sample.left_pose.rpy.rz;
    } else {
        out << ",nan,nan,nan,nan,nan,nan";
    }
    if (sample.right_ret == 0 && joint_plausible(sample.right_joint)) {
        out << "," << sample.right_pose.tran.x
            << "," << sample.right_pose.tran.y
            << "," << sample.right_pose.tran.z
            << "," << sample.right_pose.rpy.rx
            << "," << sample.right_pose.rpy.ry
            << "," << sample.right_pose.rpy.rz;
    } else {
        out << ",nan,nan,nan,nan,nan,nan";
    }
    out << "," << active_error << "\n";
}

int move_single_arm(JAKAZuRobot& robot,
                    int arm_id,
                    const JointValue& target,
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
        mov.info[0].movej_info.end_pos[i] = target.jVal[i];
    }
    mov.info[0].movej_info.j_vel = deg2rad(vel_deg);
    mov.info[0].movej_info.j_acc = deg2rad(acc_deg);
    mov.info[0].movej_info.j_jerk = 0.0;
    mov.info[0].movej_info.blend_tol = 0.0;

    // Match cargo.cpp behavior: blocking movej for each waypoint.
    return robot.multi_mov_with_ext(&mov, true, nullptr, 0);
}

double max_delta_deg(const JointValue& q0, const JointValue& q1)
{
    double out = 0.0;
    for (int i = 0; i < 7; ++i) {
        out = std::max(out, std::abs(rad2deg(q1.jVal[i] - q0.jVal[i])));
    }
    return out;
}

double joint_margin_deg(const JointValue& q)
{
    double min_margin = std::numeric_limits<double>::infinity();
    for (int i = 0; i < 7; ++i) {
        const double q_deg = rad2deg(q.jVal[i]);
        const double margin = std::min(q_deg - kJointLowerDeg[i], kJointUpperDeg[i] - q_deg);
        min_margin = std::min(min_margin, margin);
    }
    return min_margin;
}

double joint_motion_norm_deg(const JointValue& q0, const JointValue& q1)
{
    double sq = 0.0;
    for (int i = 0; i < 7; ++i) {
        const double d = rad2deg(q1.jVal[i] - q0.jVal[i]);
        sq += d * d;
    }
    return std::sqrt(sq);
}

double path_length_deg(const std::vector<JointValue>& controls)
{
    double length = 0.0;
    for (size_t i = 1; i < controls.size(); ++i) {
        double sq = 0.0;
        for (int j = 0; j < 7; ++j) {
            const double d = rad2deg(controls[i].jVal[j] - controls[i - 1].jVal[j]);
            sq += d * d;
        }
        length += std::sqrt(sq);
    }
    return length;
}

JointValue interpolate_joint(const JointValue& q0, const JointValue& q1, double a)
{
    JointValue out{};
    for (int i = 0; i < 7; ++i) {
        out.jVal[i] = (1.0 - a) * q0.jVal[i] + a * q1.jVal[i];
    }
    return out;
}

JointValue clamp_joint(const JointValue& q)
{
    JointValue out = q;
    for (int i = 0; i < 7; ++i) {
        const double q_deg = rad2deg(out.jVal[i]);
        const double clipped = std::max(kJointLowerDeg[i], std::min(kJointUpperDeg[i], q_deg));
        out.jVal[i] = deg2rad(clipped);
    }
    return out;
}

std::vector<JointValue> make_waypoints(const JointValue& q0,
                                       const JointValue& q1,
                                       double max_step_deg)
{
    const double delta = max_delta_deg(q0, q1);
    const int steps = std::max(1, static_cast<int>(std::ceil(delta / std::max(1.0, max_step_deg))));
    std::vector<JointValue> waypoints;
    waypoints.reserve(steps);
    for (int i = 1; i <= steps; ++i) {
        waypoints.push_back(interpolate_joint(q0, q1, static_cast<double>(i) / steps));
    }
    return waypoints;
}

std::vector<JointValue> densify_controls(const std::vector<JointValue>& controls,
                                         double max_step_deg)
{
    std::vector<JointValue> out;
    for (size_t i = 1; i < controls.size(); ++i) {
        std::vector<JointValue> segment = make_waypoints(controls[i - 1], controls[i], max_step_deg);
        out.insert(out.end(), segment.begin(), segment.end());
    }
    return out;
}

double min_margin_along_controls(const std::vector<JointValue>& controls)
{
    double min_margin = std::numeric_limits<double>::infinity();
    for (size_t i = 1; i < controls.size(); ++i) {
        for (int k = 0; k <= 50; ++k) {
            const JointValue q = interpolate_joint(controls[i - 1], controls[i], static_cast<double>(k) / 50.0);
            min_margin = std::min(min_margin, joint_margin_deg(q));
        }
    }
    return min_margin;
}

JointValue joint_mid()
{
    JointValue q{};
    for (int i = 0; i < 7; ++i) {
        q.jVal[i] = deg2rad(0.5 * (kJointLowerDeg[i] + kJointUpperDeg[i]));
    }
    return q;
}

JointValue offset_toward_mid(const JointValue& q_base,
                             const JointValue& q_mid,
                             double amplitude_deg,
                             double sign)
{
    double norm_sq = 0.0;
    double direction_deg[7] = {0};
    for (int i = 0; i < 7; ++i) {
        direction_deg[i] = rad2deg(q_mid.jVal[i] - q_base.jVal[i]);
        norm_sq += direction_deg[i] * direction_deg[i];
    }
    const double norm = std::sqrt(norm_sq);
    if (norm < 1e-9) {
        return q_base;
    }

    JointValue out = q_base;
    for (int i = 0; i < 7; ++i) {
        const double q_deg = rad2deg(q_base.jVal[i]) + sign * amplitude_deg * direction_deg[i] / norm;
        out.jVal[i] = deg2rad(q_deg);
    }
    return clamp_joint(out);
}

std::vector<JointValue> plan_risk_aware_controls(const JointValue& q_start,
                                                 const JointValue& q_goal)
{
    std::vector<JointValue> base = {q_start, q_goal};
    const double base_margin = min_margin_along_controls(base);
    const double base_length = std::max(1e-6, path_length_deg(base));

    if (base_margin >= kMarginThresholdDeg) {
        return base;
    }

    int worst_idx = 0;
    double worst_margin = std::numeric_limits<double>::infinity();
    for (int k = 0; k <= 100; ++k) {
        const JointValue q = interpolate_joint(q_start, q_goal, static_cast<double>(k) / 100.0);
        const double margin = joint_margin_deg(q);
        if (margin < worst_margin) {
            worst_margin = margin;
            worst_idx = k;
        }
    }

    const double s_bad = static_cast<double>(worst_idx) / 100.0;
    const JointValue q_bad = interpolate_joint(q_start, q_goal, s_bad);
    const JointValue q_mid = joint_mid();

    std::vector<JointValue> best = base;
    double best_margin = base_margin;
    double best_score = base_margin - 0.05 * base_length;

    const double amplitudes[] = {5.0, 10.0, 15.0, 20.0, 25.0, 30.0};
    const double widths[] = {0.10, 0.15, 0.20};
    const double signs[] = {1.0, -1.0};

    for (double sign : signs) {
        for (double width : widths) {
            for (double amp : amplitudes) {
                const double s1 = std::max(0.0, s_bad - width);
                const double s2 = std::max(0.0, s_bad - 0.5 * width);
                const double s3 = s_bad;
                const double s4 = std::min(1.0, s_bad + 0.5 * width);
                const double s5 = std::min(1.0, s_bad + width);

                std::vector<JointValue> controls;
                controls.push_back(q_start);

                const double ss[] = {s1, s2, s3, s4, s5};
                const double ww[] = {0.0, 0.5, 1.0, 0.5, 0.0};
                double last_s = -1.0;
                for (int i = 0; i < 5; ++i) {
                    const double s = ss[i];
                    if (s <= 0.0 || s >= 1.0 || std::abs(s - last_s) < 1e-9) {
                        last_s = s;
                        continue;
                    }
                    JointValue q_line = interpolate_joint(q_start, q_goal, s);
                    JointValue q_via = offset_toward_mid(q_line, q_mid, amp * ww[i], sign);
                    controls.push_back(q_via);
                    last_s = s;
                }
                controls.push_back(q_goal);

                const double length = path_length_deg(controls);
                if (length / base_length > kMaxPathLengthRatio) {
                    continue;
                }
                const double margin = min_margin_along_controls(controls);
                const double score = margin - 0.05 * length;
                if (score > best_score && margin >= best_margin) {
                    best = controls;
                    best_margin = margin;
                    best_score = score;
                }
            }
        }
    }

    return best;
}

JointValue make_single_joint_offset(const JointValue& base,
                                    int joint_index,
                                    double offset_deg)
{
    JointValue out = base;
    if (joint_index >= 0 && joint_index < 7) {
        out.jVal[joint_index] += deg2rad(offset_deg);
    }
    return clamp_joint(out);
}

struct IkStepCandidate
{
    std::string seed_name;
    errno_t ik_ret = -1;
    errno_t fk_ret = -1;
    bool valid = false;
    JointValue q{};
    CartesianPose check_pose{};
    double pos_err_mm = std::numeric_limits<double>::infinity();
    double rot_err_rad = std::numeric_limits<double>::infinity();
    double motion_deg = std::numeric_limits<double>::infinity();
    double max_delta_deg = std::numeric_limits<double>::infinity();
    double margin_deg = -std::numeric_limits<double>::infinity();
    double score = std::numeric_limits<double>::infinity();
};

void score_ik_step_candidate(IkStepCandidate& c,
                             const JointValue& q_prev,
                             const CartesianPose& target_pose)
{
    c.pos_err_mm = pose_position_error_mm(c.check_pose, target_pose);
    c.rot_err_rad = pose_rpy_error_rad(c.check_pose, target_pose);
    c.motion_deg = joint_motion_norm_deg(q_prev, c.q);
    c.max_delta_deg = max_delta_deg(q_prev, c.q);
    c.margin_deg = joint_margin_deg(c.q);

    if (c.pos_err_mm > 2.0 || c.rot_err_rad > 0.03) {
        c.valid = false;
        c.score = std::numeric_limits<double>::infinity();
        return;
    }

    const double margin_risk = (c.margin_deg > 0.0) ? 1.0 / (c.margin_deg + 1.0) : 1e3;
    c.score = 1.0 * c.motion_deg
            + 8.0 * c.max_delta_deg
            + 300.0 * margin_risk
            + 20.0 * c.pos_err_mm
            + 100.0 * c.rot_err_rad;
}

bool solve_cartesian_step_ik(JAKAZuRobot& robot,
                             int arm_id,
                             const CartesianPose& target_pose,
                             const JointValue& q_prev,
                             JointValue& q_out,
                             IkStepCandidate* best_out = nullptr)
{
    std::vector<std::pair<std::string, JointValue>> seeds;
    seeds.push_back({"prev_q", q_prev});
    seeds.push_back({"prev_j2_plus_3", make_single_joint_offset(q_prev, 1, 3.0)});
    seeds.push_back({"prev_j2_minus_3", make_single_joint_offset(q_prev, 1, -3.0)});
    seeds.push_back({"prev_j3_plus_3", make_single_joint_offset(q_prev, 2, 3.0)});
    seeds.push_back({"prev_j3_minus_3", make_single_joint_offset(q_prev, 2, -3.0)});
    seeds.push_back({"prev_j4_plus_3", make_single_joint_offset(q_prev, 3, 3.0)});
    seeds.push_back({"prev_j4_minus_3", make_single_joint_offset(q_prev, 3, -3.0)});
    seeds.push_back({"toward_mid_5", offset_toward_mid(q_prev, joint_mid(), 5.0, 1.0)});

    IkStepCandidate best{};
    bool have_best = false;

    for (const auto& seed : seeds) {
        IkStepCandidate c{};
        c.seed_name = seed.first;
        c.ik_ret = robot.kine_inverse(arm_id, &seed.second, &target_pose, &c.q);
        if (c.ik_ret != 0) {
            continue;
        }
        c.fk_ret = robot.kine_forward(arm_id, &c.q, &c.check_pose);
        if (c.fk_ret != 0) {
            continue;
        }
        c.valid = true;
        score_ik_step_candidate(c, q_prev, target_pose);
        if (c.valid && (!have_best || c.score < best.score)) {
            best = c;
            have_best = true;
        }
    }

    if (!have_best) {
        return false;
    }

    q_out = best.q;
    if (best_out != nullptr) {
        *best_out = best;
    }
    return true;
}

std::vector<CartesianPose> make_cartesian_waypoints(const CartesianPose& start_pose,
                                                    const CartesianPose& target_pose,
                                                    int forced_steps = 0)
{
    int steps = forced_steps;
    if (steps <= 0) {
        const double pos_dist = pose_position_error_mm(start_pose, target_pose);
        const double rot_dist = rad2deg(pose_rotation_span_rad(start_pose, target_pose));
        const int pos_steps = static_cast<int>(std::ceil(pos_dist / 15.0));
        const int rot_steps = static_cast<int>(std::ceil(rot_dist / 3.0));
        steps = std::max(1, std::min(80, std::max(pos_steps, rot_steps)));
    }

    std::vector<CartesianPose> waypoints;
    waypoints.reserve(steps);
    for (int i = 1; i <= steps; ++i) {
        waypoints.push_back(interpolate_pose(start_pose,
                                             target_pose,
                                             static_cast<double>(i) / steps));
    }
    return waypoints;
}

bool solve_linear_6(double a[6][6], const double b[6], double x[6])
{
    double aug[6][7] = {};
    for (int i = 0; i < 6; ++i) {
        for (int j = 0; j < 6; ++j) {
            aug[i][j] = a[i][j];
        }
        aug[i][6] = b[i];
    }

    for (int col = 0; col < 6; ++col) {
        int pivot = col;
        double best = std::abs(aug[col][col]);
        for (int r = col + 1; r < 6; ++r) {
            const double v = std::abs(aug[r][col]);
            if (v > best) {
                best = v;
                pivot = r;
            }
        }
        if (best < 1e-12) {
            return false;
        }
        if (pivot != col) {
            for (int c = col; c < 7; ++c) {
                std::swap(aug[col][c], aug[pivot][c]);
            }
        }

        const double div = aug[col][col];
        for (int c = col; c < 7; ++c) {
            aug[col][c] /= div;
        }

        for (int r = 0; r < 6; ++r) {
            if (r == col) continue;
            const double factor = aug[r][col];
            for (int c = col; c < 7; ++c) {
                aug[r][c] -= factor * aug[col][c];
            }
        }
    }

    for (int i = 0; i < 6; ++i) {
        x[i] = aug[i][6];
    }
    return true;
}

void pose_error_vector(const CartesianPose& current,
                       const CartesianPose& target,
                       double e[6])
{
    e[0] = target.tran.x - current.tran.x;
    e[1] = target.tran.y - current.tran.y;
    e[2] = target.tran.z - current.tran.z;
    e[3] = kDlsOrientationWeightMm * wrap_angle_rad(target.rpy.rx - current.rpy.rx);
    e[4] = kDlsOrientationWeightMm * wrap_angle_rad(target.rpy.ry - current.rpy.ry);
    e[5] = kDlsOrientationWeightMm * wrap_angle_rad(target.rpy.rz - current.rpy.rz);
}

bool compute_numeric_jacobian(JAKAZuRobot& robot,
                              int arm_id,
                              const JointValue& q,
                              double jac[6][7])
{
    const double eps = 1e-4;
    for (int j = 0; j < 7; ++j) {
        JointValue qp = q;
        JointValue qm = q;
        qp.jVal[j] += eps;
        qm.jVal[j] -= eps;
        qp = clamp_joint(qp);
        qm = clamp_joint(qm);

        CartesianPose pp{};
        CartesianPose pm{};
        if (robot.kine_forward(arm_id, &qp, &pp) != 0 ||
            robot.kine_forward(arm_id, &qm, &pm) != 0) {
            return false;
        }

        const double denom = qp.jVal[j] - qm.jVal[j];
        if (std::abs(denom) < 1e-9) {
            return false;
        }

        jac[0][j] = (pp.tran.x - pm.tran.x) / denom;
        jac[1][j] = (pp.tran.y - pm.tran.y) / denom;
        jac[2][j] = (pp.tran.z - pm.tran.z) / denom;
        jac[3][j] = kDlsOrientationWeightMm * wrap_angle_rad(pp.rpy.rx - pm.rpy.rx) / denom;
        jac[4][j] = kDlsOrientationWeightMm * wrap_angle_rad(pp.rpy.ry - pm.rpy.ry) / denom;
        jac[5][j] = kDlsOrientationWeightMm * wrap_angle_rad(pp.rpy.rz - pm.rpy.rz) / denom;
    }
    return true;
}

bool compute_dls_velocity_step(JAKAZuRobot& robot,
                               int arm_id,
                               const JointValue& q,
                               const CartesianPose& current_pose,
                               const CartesianPose& target_pose,
                               JointValue& q_next)
{
    double jac[6][7] = {};
    if (!compute_numeric_jacobian(robot, arm_id, q, jac)) {
        return false;
    }

    double err[6] = {};
    pose_error_vector(current_pose, target_pose, err);

    double a[6][6] = {};
    for (int r = 0; r < 6; ++r) {
        for (int c = 0; c < 6; ++c) {
            double v = 0.0;
            for (int j = 0; j < 7; ++j) {
                v += jac[r][j] * jac[c][j];
            }
            a[r][c] = v;
        }
        a[r][r] += kDlsDamping * kDlsDamping;
    }

    double y[6] = {};
    if (!solve_linear_6(a, err, y)) {
        return false;
    }

    double dq_task[7] = {};
    for (int j = 0; j < 7; ++j) {
        for (int r = 0; r < 6; ++r) {
            dq_task[j] += jac[r][j] * y[r];
        }
    }

    double jp_j[7][7] = {};
    for (int col = 0; col < 7; ++col) {
        double rhs[6] = {};
        for (int r = 0; r < 6; ++r) {
            rhs[r] = jac[r][col];
        }

        double a_copy[6][6] = {};
        for (int r = 0; r < 6; ++r) {
            for (int c = 0; c < 6; ++c) {
                a_copy[r][c] = a[r][c];
            }
        }

        double y_col[6] = {};
        if (!solve_linear_6(a_copy, rhs, y_col)) {
            return false;
        }
        for (int row = 0; row < 7; ++row) {
            for (int r = 0; r < 6; ++r) {
                jp_j[row][col] += jac[r][row] * y_col[r];
            }
        }
    }

    double z[7] = {};
    for (int j = 0; j < 7; ++j) {
        const double q_mid = deg2rad(0.5 * (kJointLowerDeg[j] + kJointUpperDeg[j]));
        const double range = deg2rad(kJointUpperDeg[j] - kJointLowerDeg[j]);
        z[j] = (q_mid - q.jVal[j]) / std::max(1e-6, range);

        const double margin_lower = rad2deg(q.jVal[j]) - kJointLowerDeg[j];
        const double margin_upper = kJointUpperDeg[j] - rad2deg(q.jVal[j]);
        if (margin_upper < 20.0) {
            z[j] -= deg2rad(20.0 - margin_upper) / std::max(1e-6, range);
        }
        if (margin_lower < 20.0) {
            z[j] += deg2rad(20.0 - margin_lower) / std::max(1e-6, range);
        }
    }

    double nz[7] = {};
    for (int row = 0; row < 7; ++row) {
        nz[row] = z[row];
        for (int col = 0; col < 7; ++col) {
            nz[row] -= jp_j[row][col] * z[col];
        }
    }

    double dq[7] = {};
    double max_abs_deg = 0.0;
    for (int j = 0; j < 7; ++j) {
        dq[j] = dq_task[j] + 0.35 * nz[j];
        max_abs_deg = std::max(max_abs_deg, std::abs(rad2deg(dq[j])));
    }

    const double scale = (max_abs_deg > kDlsMaxStepDeg)
        ? (kDlsMaxStepDeg / max_abs_deg)
        : 1.0;

    q_next = q;
    for (int j = 0; j < 7; ++j) {
        q_next.jVal[j] += scale * dq[j];
    }
    q_next = clamp_joint(q_next);
    return true;
}

bool plan_dls_velocity_ik_path(JAKAZuRobot& robot,
                               int arm_id,
                               const JointValue& q_start,
                               const CartesianPose& target_pose,
                               std::vector<JointValue>& q_path,
                               JointValue& q_goal)
{
    q_path.clear();
    JointValue q = q_start;
    double best_pos = std::numeric_limits<double>::infinity();

    std::cout << "fallback: numerical DLS velocity IK" << std::endl;
    for (int iter = 0; iter < kDlsMaxIterations; ++iter) {
        CartesianPose cur{};
        if (robot.kine_forward(arm_id, &q, &cur) != 0) {
            std::cerr << "DLS FK failed at iter " << iter << std::endl;
            return false;
        }

        const double pos_err = pose_position_error_mm(cur, target_pose);
        const double rot_err = pose_rpy_error_rad(cur, target_pose);
        best_pos = std::min(best_pos, pos_err);
        if (pos_err < 2.0 && rot_err < 0.03) {
            q_goal = q;
            return !q_path.empty();
        }

        JointValue q_next{};
        if (!compute_dls_velocity_step(robot, arm_id, q, cur, target_pose, q_next)) {
            std::cerr << "DLS step failed at iter " << iter << std::endl;
            return false;
        }

        if (joint_margin_deg(q_next) < 3.0) {
            std::cerr << "DLS path too close to joint limit at iter " << iter
                      << ", margin=" << joint_margin_deg(q_next) << std::endl;
            return false;
        }

        const double step_deg = max_delta_deg(q, q_next);
        if (step_deg < 1e-4) {
            std::cerr << "DLS step too small at iter " << iter
                      << ", best_pos_err=" << best_pos << std::endl;
            return false;
        }

        q_path.push_back(q_next);
        if (iter % 20 == 0 || iter < 10) {
            std::cout << "dls step " << iter
                      << " pos_err=" << pos_err
                      << " rot_err=" << rot_err
                      << " margin=" << joint_margin_deg(q_next)
                      << " q=" << joint_to_deg_string(q_next)
                      << std::endl;
        }
        q = q_next;
    }

    CartesianPose cur{};
    robot.kine_forward(arm_id, &q, &cur);
    std::cerr << "DLS did not converge, final pos_err="
              << pose_position_error_mm(cur, target_pose)
              << ", rot_err=" << pose_rpy_error_rad(cur, target_pose)
              << std::endl;
    return false;
}

bool plan_cartesian_iterative_ik_path(JAKAZuRobot& robot,
                                      int arm_id,
                                      const JointValue& q_start,
                                      const CartesianPose& target_pose,
                                      std::vector<JointValue>& q_path,
                                      JointValue& q_goal,
                                      CartesianPose& start_pose)
{
    errno_t fk_ret = robot.kine_forward(arm_id, &q_start, &start_pose);
    if (fk_ret != 0) {
        std::cerr << "起点 FK 失败，错误码: " << fk_ret << std::endl;
        return false;
    }

    const std::vector<CartesianPose> initial_waypoints =
        make_cartesian_waypoints(start_pose, target_pose);
    const int base_steps = static_cast<int>(initial_waypoints.size());
    std::vector<int> attempts;
    attempts.push_back(base_steps);
    attempts.push_back(std::max(base_steps * 2, 40));
    attempts.push_back(std::max(base_steps * 4, 80));
    attempts.push_back(std::max(base_steps * 8, 160));

    int last_steps = -1;
    std::string last_failure;
    for (int steps : attempts) {
        steps = std::min(240, std::max(1, steps));
        if (steps == last_steps) {
            continue;
        }
        last_steps = steps;

        const std::vector<CartesianPose> cart_waypoints =
            make_cartesian_waypoints(start_pose, target_pose, steps);

        std::vector<JointValue> trial_path;
        JointValue q_prev = q_start;
        bool ok = true;
        last_failure.clear();

        std::cout << "cartesian waypoints attempt: " << cart_waypoints.size()
                  << std::endl;
        for (size_t i = 0; i < cart_waypoints.size(); ++i) {
            JointValue q_next{};
            IkStepCandidate best{};
            if (!solve_cartesian_step_ik(robot,
                                         arm_id,
                                         cart_waypoints[i],
                                         q_prev,
                                         q_next,
                                         &best)) {
                std::ostringstream oss;
                oss << "第 " << (i + 1) << "/" << cart_waypoints.size()
                    << " 个笛卡尔 waypoint IK 失败";
                last_failure = oss.str();
                ok = false;
                break;
            }

            if (best.max_delta_deg > 15.0) {
                std::ostringstream oss;
                oss << "第 " << (i + 1)
                    << " 个 waypoint 关节跳变过大: "
                    << best.max_delta_deg << " deg";
                last_failure = oss.str();
                ok = false;
                break;
            }
            if (best.margin_deg < 5.0) {
                std::ostringstream oss;
                oss << "第 " << (i + 1)
                    << " 个 waypoint 太接近关节限位: "
                    << best.margin_deg << " deg";
                last_failure = oss.str();
                ok = false;
                break;
            }

            std::cout << "ik step " << (i + 1) << "/" << cart_waypoints.size()
                      << " seed=" << best.seed_name
                      << " max_delta=" << best.max_delta_deg
                      << " margin=" << best.margin_deg
                      << " pos_err=" << best.pos_err_mm
                      << " q=" << joint_to_deg_string(q_next)
                      << std::endl;

            trial_path.push_back(q_next);
            q_prev = q_next;
        }

        if (ok && !trial_path.empty()) {
            q_path = trial_path;
            q_goal = q_path.back();
            return true;
        }

        std::cerr << "attempt " << steps << " failed: "
                  << (last_failure.empty() ? "unknown" : last_failure)
                  << "，继续加密 waypoint 重试" << std::endl;
    }

    std::cerr << "加密到 " << last_steps << " 个笛卡尔 waypoint 后仍失败: "
              << (last_failure.empty() ? "unknown" : last_failure)
              << std::endl;
    std::cerr << "切换到数值 Jacobian DLS 速度层 IK fallback" << std::endl;
    return plan_dls_velocity_ik_path(robot,
                                     arm_id,
                                     q_start,
                                     target_pose,
                                     q_path,
                                     q_goal);
}

int estimate_wait_ms(const JointValue& q0,
                     const JointValue& q1,
                     double vel_deg,
                     double acc_deg)
{
    const double delta = max_delta_deg(q0, q1);
    const double v = std::max(0.1, vel_deg);
    const double a = std::max(0.1, acc_deg);
    const double seconds = delta / v + v / a;
    return static_cast<int>(std::ceil((seconds * 1.35 + 0.8) * 1000.0));
}

bool sample_for_duration(JAKAZuRobot& robot,
                         std::ofstream& log,
                         const std::string& stage,
                         int arm_id,
                         const JointValue& target,
                         int duration_ms)
{
    const auto start = std::chrono::steady_clock::now();
    bool reached_once = false;
    while (!g_stop.load()) {
        write_log_sample(robot, log, stage, arm_id, &target);
        RobotSample sample = read_robot_sample(robot);
        if (sample.valid_arm(arm_id)) {
            const double err = max_joint_error_deg(sample.arm_joint(arm_id), target);
            if (err <= kReachToleranceDeg) {
                reached_once = true;
            }
        }

        const auto now = std::chrono::steady_clock::now();
        const int elapsed_ms = static_cast<int>(
            std::chrono::duration_cast<std::chrono::milliseconds>(now - start).count());
        if (elapsed_ms >= duration_ms) {
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(kSampleMs));
    }
    return reached_once;
}

bool execute_waypoint_path(JAKAZuRobot& robot,
                           std::ofstream& log,
                           int arm_id,
                           const std::string& stage_prefix,
                           const JointValue& q_start,
                           const JointValue& q_goal,
                           double vel_deg,
                           double acc_deg)
{
    std::vector<JointValue> waypoints = make_waypoints(q_start, q_goal, kMaxWaypointStepDeg);
    std::cout << stage_prefix << " waypoints=" << waypoints.size()
              << ", max_step_deg=" << kMaxWaypointStepDeg << std::endl;

    JointValue prev = q_start;
    for (size_t i = 0; i < waypoints.size(); ++i) {
        const JointValue& wp = waypoints[i];
        std::cout << stage_prefix << " waypoint " << (i + 1) << "/"
                  << waypoints.size() << ": " << joint_to_deg_string(wp) << std::endl;
        const int ret = move_single_arm(robot, arm_id, wp, vel_deg, acc_deg);
        std::cout << stage_prefix << " waypoint ret=" << ret << std::endl;
        if (ret != ERR_SUCC) {
            return false;
        }

        const int wait_ms = estimate_wait_ms(prev, wp, vel_deg, acc_deg);
        sample_for_duration(robot, log, stage_prefix + "_wp" + std::to_string(i + 1), arm_id, wp, wait_ms);
        prev = wp;
    }
    return true;
}

void print_usage(const char* argv0)
{
    std::cout
        << "Usage:\n"
        << "  " << argv0 << " <target_id> [method] [summary_csv] [robot_ip] [local_ip] [log_csv] [vel_deg] [acc_deg] [ALLOW_RISKY]\n\n"
        << "Direct joint mode:\n"
        << "  " << argv0 << " JOINT <left|right> <q1_deg> <q2_deg> <q3_deg> <q4_deg> <q5_deg> <q6_deg> <q7_deg> [robot_ip] [local_ip] [vel_deg] [acc_deg]\n\n"
        << "Direct pose mode:\n"
        << "  " << argv0 << " POSE <left|right> <x_mm> <y_mm> <z_mm> <rx_deg> <ry_deg> <rz_deg> [robot_ip] [local_ip]\n\n"
        << "Cargo-style safe-start pose mode:\n"
        << "  " << argv0 << " POSE_SAFE <left|right> <x_mm> <y_mm> <z_mm> <rx_deg> <ry_deg> <rz_deg> [robot_ip] [local_ip]\n\n"
        << "Example safe targets:\n"
        << "  " << argv0 << " T03\n"
        << "  " << argv0 << " T04\n"
        << "  " << argv0 << " T06\n\n"
        << "Example direct joint safe start:\n"
        << "  " << argv0 << " JOINT left -25 -5 0 -40 100 -60 15\n\n"
        << "Example direct pose:\n"
        << "  " << argv0 << " POSE left 600 405 110 -150 -5 40\n\n"
        << "Example cargo-style safe-start pose:\n"
        << "  " << argv0 << " POSE_SAFE left 600 360 220 -177 0 50\n\n"
        << "Defaults:\n"
        << "  method      = Proposed score\n"
        << "  summary_csv = " << kDefaultSummaryCsv << "\n"
        << "  metrics_csv = " << kDefaultMetricsCsv << "\n"
        << "  robot_ip    = 10.5.5.100\n"
        << "  local_ip    = 10.5.5.119\n"
        << "  vel_deg     = 5\n"
        << "  acc_deg     = 10\n";
}

int main(int argc, char** argv)
{
    std::signal(SIGINT, handle_sigint);

    if (argc < 2) {
        print_usage(argv[0]);
        return 1;
    }

    TargetRow target{};
    std::string target_id = argv[1];
    std::string method = "Proposed score";
    std::string summary_csv = kDefaultSummaryCsv;
    std::string robot_ip = "10.5.5.100";
    std::string local_ip = "10.5.5.119";
    std::string log_csv;
    double vel_deg = 5.0;
    double acc_deg = 10.0;
    bool allow_risky = false;
    bool direct_joint_mode = false;
    bool move_to_safe_before_pose = false;

    if (target_id == "JOINT") {
        if (argc < 10) {
            print_usage(argv[0]);
            return 2;
        }
        target.target_id = "JOINT";
        target.arm = argv[2];
        target.method = "Joint-space waypoint plan";
        target.seed_name = "runtime_joint_goal";
        for (int i = 0; i < 7; ++i) {
            target.q_goal.jVal[i] = deg2rad(std::atof(argv[3 + i]));
        }
        direct_joint_mode = true;
        method = target.method;
        robot_ip = (argc > 10) ? argv[10] : "10.5.5.100";
        local_ip = (argc > 11) ? argv[11] : "10.5.5.119";
        if (argc > 12) vel_deg = std::atof(argv[12]);
        if (argc > 13) acc_deg = std::atof(argv[13]);
    } else if (target_id == "POSE" || target_id == "POSE_SAFE") {
        if (argc < 9) {
            print_usage(argv[0]);
            return 2;
        }
        target.target_id = target_id;
        target.arm = argv[2];
        move_to_safe_before_pose = (target_id == "POSE_SAFE");
        target.method = move_to_safe_before_pose
                      ? "Safe-start Cartesian iterative IK"
                      : "Cartesian iterative IK";
        target.seed_name = "runtime_current";
        method = target.method;
        target.target_pose.tran.x = std::atof(argv[3]);
        target.target_pose.tran.y = std::atof(argv[4]);
        target.target_pose.tran.z = std::atof(argv[5]);
        target.target_pose.rpy.rx = deg2rad(std::atof(argv[6]));
        target.target_pose.rpy.ry = deg2rad(std::atof(argv[7]));
        target.target_pose.rpy.rz = deg2rad(std::atof(argv[8]));
        target.have_target_pose = true;
        robot_ip = (argc > 9) ? argv[9] : "10.5.5.100";
        local_ip = (argc > 10) ? argv[10] : "10.5.5.119";
        if (argc > 11) vel_deg = std::atof(argv[11]);
        if (argc > 12) acc_deg = std::atof(argv[12]);
    } else {
        method = (argc > 2) ? argv[2] : "Proposed score";
        summary_csv = (argc > 3) ? argv[3] : kDefaultSummaryCsv;
        robot_ip = (argc > 4) ? argv[4] : "10.5.5.100";
        local_ip = (argc > 5) ? argv[5] : "10.5.5.119";
        log_csv = (argc > 6) ? argv[6] : "";
        vel_deg = (argc > 7) ? std::atof(argv[7]) : 5.0;
        acc_deg = (argc > 8) ? std::atof(argv[8]) : 10.0;
        allow_risky = (argc > 9 && std::string(argv[9]) == "ALLOW_RISKY");

        if (is_high_risk_target(target_id) && !allow_risky) {
            std::cerr << "拒绝执行高风险目标 " << target_id
                      << "。如确需执行，最后一个参数必须显式传 ALLOW_RISKY。" << std::endl;
            return 2;
        }

        if (!load_target_row(summary_csv, target_id, method, target)) {
            return 3;
        }
        if (!load_metrics_row(kDefaultMetricsCsv, target_id, target) ||
            !target.have_target_pose) {
            std::cerr << "无法从 metrics csv 读取目标笛卡尔位姿，拒绝执行" << std::endl;
            return 4;
        }
    }

    if (target.arm != "left" && target.arm != "right") {
        std::cerr << "未知 arm: " << target.arm << std::endl;
        return 4;
    }

    const int arm_id = (target.arm == "left") ? 0 : 1;

    if (log_csv.empty()) {
        log_csv = std::string(kDefaultLogDir) + "/" +
                  target_id + "_" + sanitize_name(target.method) + "_" +
                  timestamp_for_filename() + ".csv";
    }

    std::cout << "========== IK Single Target Replay ==========\n";
    std::cout << "target_id: " << target.target_id << "\n";
    std::cout << "arm: " << target.arm << " (id=" << arm_id << ")\n";
    std::cout << "method: " << target.method << "\n";
    std::cout << "seed_name: " << target.seed_name << "\n";
    if (direct_joint_mode) {
        std::cout << "joint goal q deg: " << joint_to_deg_string(target.q_goal) << "\n";
    } else {
        std::cout << "target pose(mm/rad): "
                  << target.target_pose.tran.x << " "
                  << target.target_pose.tran.y << " "
                  << target.target_pose.tran.z << " "
                  << target.target_pose.rpy.rx << " "
                  << target.target_pose.rpy.ry << " "
                  << target.target_pose.rpy.rz << "\n";
        std::cout << "csv q_current fallback deg: " << joint_to_deg_string(target.q_start)
                  << (target.have_q_start ? "" : " (missing)") << "\n";
        std::cout << "csv one-shot goal q deg: " << joint_to_deg_string(target.q_goal) << "\n";
    }
    std::cout << "vel/acc deg: " << vel_deg << " / " << acc_deg << "\n";
    std::cout << "log: " << log_csv << "\n";

    std::ofstream log(log_csv.c_str(), std::ios::out | std::ios::trunc);
    if (!log.is_open()) {
        std::cerr << "无法打开日志文件: " << log_csv << std::endl;
        return 5;
    }
    write_log_header(log);

    JAKAZuRobot robot;
    int ret = robot.login_in(robot_ip.c_str());
    std::cout << "login ret=" << ret << std::endl;
    if (ret != ERR_SUCC) return 6;

    ret = robot.edg_init(true, local_ip.c_str());
    std::cout << "edg_init ret=" << ret << std::endl;
    if (ret != ERR_SUCC) {
        robot.login_out();
        return 7;
    }

    ret = robot.power_on();
    std::cout << "power_on ret=" << ret << std::endl;
    if (ret != ERR_SUCC) {
        robot.login_out();
        return 8;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));

    ret = robot.enable_robot();
    std::cout << "enable_robot ret=" << ret << std::endl;
    if (ret != ERR_SUCC) {
        robot.login_out();
        return 9;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));

    RobotSample initial_sample = read_robot_sample(robot);
    JointValue q_start = target.q_start;
    if (initial_sample.valid_arm(arm_id)) {
        std::cout << "feedback current q deg: " << joint_to_deg_string(initial_sample.arm_joint(arm_id)) << std::endl;
        q_start = initial_sample.arm_joint(arm_id);
    } else {
        std::cout << "warning: EDG current joint invalid; fallback to csv q_current" << std::endl;
        if (!target.have_q_start) {
            q_start = joint_from_deg((arm_id == 0) ? kLeftSafeDeg : kRightSafeDeg);
            std::cout << "warning: csv q_current missing; fallback to hard-coded safe seed" << std::endl;
        }
    }

    if (move_to_safe_before_pose) {
        const JointValue safe_start =
            joint_from_deg((arm_id == 0) ? kLeftSafeDeg : kRightSafeDeg);
        std::cout << "pre-stage: move active arm to cargo safe joint start" << std::endl;
        std::cout << "cargo safe q deg: " << joint_to_deg_string(safe_start) << std::endl;
        write_log_sample(robot, log, "before_safe_start", arm_id, &safe_start);
        if (!execute_waypoint_path(robot,
                                   log,
                                   arm_id,
                                   "move_to_safe_start",
                                   q_start,
                                   safe_start,
                                   vel_deg,
                                   acc_deg)) {
            std::cerr << "安全起点移动失败，停止执行" << std::endl;
            robot.login_out();
            return 10;
        }
        q_start = safe_start;
        write_log_sample(robot, log, "after_safe_start", arm_id, &q_start);
    }

    CartesianPose start_pose{};
    std::vector<JointValue> trajectory;
    JointValue planned_goal{};
    if (direct_joint_mode) {
        planned_goal = target.q_goal;
        trajectory = make_waypoints(q_start, planned_goal, kMaxWaypointStepDeg);
        const errno_t fk_ret = robot.kine_forward(arm_id, &q_start, &start_pose);
        if (fk_ret != 0) {
            start_pose = CartesianPose{};
            std::cout << "warning: joint mode start FK failed, ret=" << fk_ret << std::endl;
        }
    } else {
        if (!plan_cartesian_iterative_ik_path(robot,
                                              arm_id,
                                              q_start,
                                              target.target_pose,
                                              trajectory,
                                              planned_goal,
                                              start_pose)) {
            std::cerr << "笛卡尔分段 IK 轨迹规划失败，未发送任何运动指令" << std::endl;
            robot.login_out();
            return 10;
        }
    }

    std::vector<JointValue> controls;
    controls.push_back(q_start);
    controls.insert(controls.end(), trajectory.begin(), trajectory.end());
    const double planned_min_margin = min_margin_along_controls(controls);
    const double planned_length = path_length_deg(controls);
    if (planned_min_margin < 1.0) {
        std::cerr << "规划路径过于接近关节限位，min_margin="
                  << planned_min_margin << " deg，未发送任何运动指令" << std::endl;
        robot.login_out();
        return 10;
    }
    std::cout << "A q_start deg: " << joint_to_deg_string(q_start) << "\n";
    std::cout << "A start pose(mm/rad): "
              << start_pose.tran.x << " "
              << start_pose.tran.y << " "
              << start_pose.tran.z << " "
              << start_pose.rpy.rx << " "
              << start_pose.rpy.ry << " "
              << start_pose.rpy.rz << "\n";
    std::cout << "planned goal q deg: " << joint_to_deg_string(planned_goal) << "\n";
    std::cout << "trajectory waypoints: " << trajectory.size() << "\n";
    std::cout << "planned min margin deg: " << planned_min_margin
              << ", planned path length deg: " << planned_length << "\n";

    write_log_sample(robot, log, "before_plan", arm_id, &q_start);

    std::cout << "execute planned A-to-B trajectory..." << std::endl;
    JointValue prev = q_start;
    for (size_t i = 0; i < trajectory.size(); ++i) {
        const JointValue& wp = trajectory[i];
        std::cout << "traj waypoint " << (i + 1) << "/" << trajectory.size()
                  << ": " << joint_to_deg_string(wp) << std::endl;
        const int move_ret = move_single_arm(robot, arm_id, wp, vel_deg, acc_deg);
        std::cout << "traj waypoint ret=" << move_ret << std::endl;
        if (move_ret != ERR_SUCC) {
            robot.login_out();
            return 10;
        }
        const int wait_ms = estimate_wait_ms(prev, wp, vel_deg, acc_deg);
        sample_for_duration(robot, log, "traj_wp" + std::to_string(i + 1), arm_id, wp, wait_ms);
        prev = wp;
    }

    sample_for_duration(robot, log, "goal_settle", arm_id, planned_goal, 2000);
    write_log_sample(robot, log, "final", arm_id, &planned_goal);

    RobotSample final_sample = read_robot_sample(robot);
    if (final_sample.valid_arm(arm_id)) {
        const double final_err = max_joint_error_deg(final_sample.arm_joint(arm_id), planned_goal);
        std::cout << "final active arm max joint error deg=" << final_err << std::endl;
        if (final_err > kReachToleranceDeg) {
            std::cout << "warning: final error exceeds tolerance " << kReachToleranceDeg << " deg" << std::endl;
        }
    } else {
        std::cout << "warning: final EDG joint feedback invalid; check log ret columns" << std::endl;
    }

    g_stop.store(true);
    robot.login_out();
    log.close();

    std::cout << "done. log saved: " << log_csv << std::endl;
    return 0;
}
