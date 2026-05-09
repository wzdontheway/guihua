#include <JAKAZuRobot.h>

#include <algorithm>
#include <chrono>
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

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define deg2rad(x) ((x) * M_PI / 180.0)
#define rad2deg(x) ((x) * 180.0 / M_PI)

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

struct SeedSpec
{
    std::string name;
    JointValue joint;
};

struct ProbeTiming
{
    double baseline_ik_ms = std::numeric_limits<double>::quiet_NaN();
    double all_candidates_ms = std::numeric_limits<double>::quiet_NaN();
    int candidate_count = 0;
};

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

double to_double(const std::string& value, double fallback = 0.0)
{
    char* end = nullptr;
    const std::string cleaned = trim(value);
    const double out = std::strtod(cleaned.c_str(), &end);
    return end == cleaned.c_str() ? fallback : out;
}

JointValue joint_from_deg(const double* joint_deg)
{
    JointValue joint{};
    for (int i = 0; i < 7; ++i) {
        joint.jVal[i] = deg2rad(joint_deg[i]);
    }
    return joint;
}

double clamp_joint_rad(int index, double value)
{
    return std::max(deg2rad(kJointLowerDeg[index]),
                    std::min(deg2rad(kJointUpperDeg[index]), value));
}

bool parse_joint_deg_text(const std::string& text, JointValue& joint)
{
    std::istringstream iss(trim(text));
    double value = 0.0;
    for (int i = 0; i < 7; ++i) {
        if (!(iss >> value)) {
            return false;
        }
        joint.jVal[i] = clamp_joint_rad(i, deg2rad(value));
    }
    return true;
}

JointValue make_mid_joint()
{
    JointValue joint{};
    for (int i = 0; i < 7; ++i) {
        joint.jVal[i] = deg2rad(0.5 * (kJointLowerDeg[i] + kJointUpperDeg[i]));
    }
    return joint;
}

bool joint_close(const JointValue& a, const JointValue& b)
{
    for (int i = 0; i < 7; ++i) {
        if (std::abs(a.jVal[i] - b.jVal[i]) > deg2rad(1e-3)) {
            return false;
        }
    }
    return true;
}

JointValue make_perturbed_joint(const JointValue& base, const double* offset_deg)
{
    JointValue joint = base;
    for (int i = 0; i < 7; ++i) {
        joint.jVal[i] = clamp_joint_rad(i, base.jVal[i] + deg2rad(offset_deg[i]));
    }
    return joint;
}

void add_seed(std::vector<SeedSpec>& seeds, const std::string& name, const JointValue& joint)
{
    for (size_t i = 0; i < seeds.size(); ++i) {
        if (joint_close(seeds[i].joint, joint)) {
            return;
        }
    }
    seeds.push_back({name, joint});
}

JointValue make_single_joint_offset(const JointValue& base, int joint_index, double offset_deg)
{
    JointValue joint = base;
    joint.jVal[joint_index] = clamp_joint_rad(joint_index, joint.jVal[joint_index] + deg2rad(offset_deg));
    return joint;
}

std::vector<SeedSpec> make_seed_set(const JointValue& safe_seed,
                                    const JointValue& q_current,
                                    const bool have_prev_best,
                                    const JointValue& q_prev_best)
{
    const double coupled_a[7] = {5, -5, 5, -5, 5, -5, 5};
    const double coupled_b[7] = {-5, 5, -5, 5, -5, 5, -5};
    const double coupled_c[7] = {10, 0, -10, 0, 10, 0, -10};
    const double random_local_a[7] = {12, -7, 4, -9, 6, -5, 8};
    const double random_local_b[7] = {-11, 6, -8, 7, -5, 4, -9};

    std::vector<SeedSpec> seeds;
    add_seed(seeds, "current", q_current);
    add_seed(seeds, "safe_seed", safe_seed);
    add_seed(seeds, "joint_mid", make_mid_joint());

    // Local redundancy search around q_current. Use J3/J4/J5 first because
    // these joints usually change the arm posture substantially on 7DOF arms.
    const int posture_joints[] = {2, 3, 4};
    for (size_t i = 0; i < sizeof(posture_joints) / sizeof(posture_joints[0]); ++i) {
        const int j = posture_joints[i];
        add_seed(seeds, "current_j" + std::to_string(j + 1) + "_plus_5",
                 make_single_joint_offset(q_current, j, 5.0));
        add_seed(seeds, "current_j" + std::to_string(j + 1) + "_minus_5",
                 make_single_joint_offset(q_current, j, -5.0));
    }
    for (size_t i = 0; i < sizeof(posture_joints) / sizeof(posture_joints[0]); ++i) {
        const int j = posture_joints[i];
        add_seed(seeds, "current_j" + std::to_string(j + 1) + "_plus_10",
                 make_single_joint_offset(q_current, j, 10.0));
        add_seed(seeds, "current_j" + std::to_string(j + 1) + "_minus_10",
                 make_single_joint_offset(q_current, j, -10.0));
    }

    add_seed(seeds, "current_coupled_a", make_perturbed_joint(q_current, coupled_a));
    add_seed(seeds, "current_coupled_b", make_perturbed_joint(q_current, coupled_b));
    add_seed(seeds, "current_coupled_c", make_perturbed_joint(q_current, coupled_c));
    add_seed(seeds, "current_rand_local_a", make_perturbed_joint(q_current, random_local_a));
    add_seed(seeds, "current_rand_local_b", make_perturbed_joint(q_current, random_local_b));

    if (have_prev_best) {
        add_seed(seeds, "prev_best", q_prev_best);
        add_seed(seeds, "prev_j4_plus_5", make_single_joint_offset(q_prev_best, 3, 5.0));
        add_seed(seeds, "prev_j4_minus_5", make_single_joint_offset(q_prev_best, 3, -5.0));
    }

    return seeds;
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

void motion_metrics(const JointValue& q0,
                    const JointValue& q1,
                    double& total_motion_deg,
                    double& max_delta_deg,
                    double& min_margin_deg)
{
    double norm_sq = 0.0;
    max_delta_deg = 0.0;
    min_margin_deg = 1e100;

    for (int i = 0; i < 7; ++i) {
        const double delta_deg = std::abs(rad2deg(q1.jVal[i] - q0.jVal[i]));
        norm_sq += delta_deg * delta_deg;
        max_delta_deg = std::max(max_delta_deg, delta_deg);

        const double q_deg = rad2deg(q1.jVal[i]);
        const double margin = std::min(q_deg - kJointLowerDeg[i], kJointUpperDeg[i] - q_deg);
        min_margin_deg = std::min(min_margin_deg, margin);
    }

    total_motion_deg = std::sqrt(norm_sq);
}

std::string joint_to_string_deg(const JointValue& joint)
{
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(4);
    for (int i = 0; i < 7; ++i) {
        if (i > 0) oss << " ";
        oss << rad2deg(joint.jVal[i]);
    }
    return oss.str();
}

std::string csv_quote(const std::string& value)
{
    std::string out = "\"";
    for (size_t i = 0; i < value.size(); ++i) {
        if (value[i] == '"') out += "\"\"";
        else out += value[i];
    }
    out += "\"";
    return out;
}

double csv_nan()
{
    return std::numeric_limits<double>::quiet_NaN();
}

int main(int argc, char** argv)
{
    std::string input_csv = "/home/rx01268/jaka_ws/kargo_safety_ik/results/hard_target_shortlist.csv";
    std::string output_csv = "/home/rx01268/jaka_ws/kargo_safety_ik/results/target_pool_sdk_metrics.csv";
    std::string candidates_csv = "/home/rx01268/jaka_ws/kargo_safety_ik/results/target_pool_sdk_candidates.csv";
    std::string timing_csv = "/home/rx01268/jaka_ws/kargo_safety_ik/results/target_pool_sdk_timing.csv";
    std::string robot_ip = "10.5.5.100";

    if (argc > 1) input_csv = argv[1];
    if (argc > 2) output_csv = argv[2];
    if (argc > 3) robot_ip = argv[3];
    if (argc > 4) candidates_csv = argv[4];
    if (argc > 5) timing_csv = argv[5];

    std::ifstream in(input_csv.c_str());
    if (!in.is_open()) {
        std::cerr << "cannot open input csv: " << input_csv << std::endl;
        return 1;
    }

    std::string header_line;
    if (!std::getline(in, header_line)) {
        std::cerr << "empty input csv: " << input_csv << std::endl;
        return 2;
    }

    const std::vector<std::string> header = split_csv_line(header_line);
    std::map<std::string, size_t> col;
    for (size_t i = 0; i < header.size(); ++i) {
        col[trim(header[i])] = i;
    }

    const char* required[] = {
        "target_id", "arm", "x_mm", "y_mm", "z_mm", "roll_rad", "pitch_rad", "yaw_rad"
    };
    for (size_t i = 0; i < sizeof(required) / sizeof(required[0]); ++i) {
        if (col.find(required[i]) == col.end()) {
            std::cerr << "missing required column: " << required[i] << std::endl;
            return 3;
        }
    }

    std::ofstream out(output_csv.c_str(), std::ios::out | std::ios::trunc);
    if (!out.is_open()) {
        std::cerr << "cannot open output csv: " << output_csv << std::endl;
        return 4;
    }

    std::ofstream cand_out(candidates_csv.c_str(), std::ios::out | std::ios::trunc);
    if (!cand_out.is_open()) {
        std::cerr << "cannot open candidates csv: " << candidates_csv << std::endl;
        return 6;
    }

    std::ofstream timing_out(timing_csv.c_str(), std::ios::out | std::ios::trunc);
    if (!timing_out.is_open()) {
        std::cerr << "cannot open timing csv: " << timing_csv << std::endl;
        return 7;
    }

    JAKAZuRobot robot;
    const int login_ret = robot.login_in(robot_ip.c_str());
    std::cout << "login ret=" << login_ret << std::endl;
    if (login_ret != 0) {
        return 5;
    }

    out << "target_id,arm,robot_ip,q_current_deg,x_mm,y_mm,z_mm,roll_rad,pitch_rad,yaw_rad,"
           "sdk_ik_success,ik_ret,fk_ret,sdk_fk_pos_err_mm,sdk_fk_rot_err_rad,"
           "sdk_max_joint_delta_deg,sdk_total_motion_deg,sdk_min_joint_margin_deg,"
           "sdk_q_deg\n";

    cand_out << "target_id,arm,robot_ip,q_current_deg,x_mm,y_mm,z_mm,roll_rad,pitch_rad,yaw_rad,"
                "seed_name,seed_q_deg,ik_success,ik_ret,fk_ret,fk_pos_err_mm,fk_rot_err_rad,"
                "max_joint_delta_deg,total_motion_deg,min_joint_margin_deg,q_deg\n";

    timing_out << "target_id,arm,robot_ip,candidate_count,total_candidate_count,"
                  "elapsed_ms,avg_ms_per_candidate,note\n";

    std::string line;
    int count = 0;
    while (std::getline(in, line)) {
        if (line.empty()) continue;
        const std::vector<std::string> row = split_csv_line(line);
        if (row.size() < header.size()) continue;

        const std::string target_id = row[col["target_id"]];
        const std::string arm = row[col["arm"]];
        if (arm != "left" && arm != "right") {
            continue;
        }
        const int arm_id = (arm == "left") ? 0 : 1;
        const double* seed_deg = (arm_id == 0) ? kLeftSafeSeedDeg : kRightSafeSeedDeg;
        const JointValue safe_seed = joint_from_deg(seed_deg);

        JointValue q_current = safe_seed;
        if (col.find("q_current_deg") != col.end()) {
            const std::string q_current_text = row[col["q_current_deg"]];
            if (!trim(q_current_text).empty()) {
                if (!parse_joint_deg_text(q_current_text, q_current)) {
                    std::cerr << "invalid q_current_deg for " << target_id
                              << ", fallback to safe seed" << std::endl;
                    q_current = safe_seed;
                }
            }
        }

        JointValue q_prev_best{};
        bool have_prev_best = false;
        if (col.find("q_prev_best_deg") != col.end()) {
            const std::string q_prev_text = row[col["q_prev_best_deg"]];
            if (!trim(q_prev_text).empty()) {
                have_prev_best = parse_joint_deg_text(q_prev_text, q_prev_best);
                if (!have_prev_best) {
                    std::cerr << "invalid q_prev_best_deg for " << target_id
                              << ", ignore previous-best seed" << std::endl;
                }
            }
        }
        const std::string q_current_text = joint_to_string_deg(q_current);

        CartesianPose target{};
        target.tran.x = to_double(row[col["x_mm"]]);
        target.tran.y = to_double(row[col["y_mm"]]);
        target.tran.z = to_double(row[col["z_mm"]]);
        target.rpy.rx = to_double(row[col["roll_rad"]]);
        target.rpy.ry = to_double(row[col["pitch_rad"]]);
        target.rpy.rz = to_double(row[col["yaw_rad"]]);

        JointValue result{};
        CartesianPose check{};

        const auto baseline_t0 = std::chrono::steady_clock::now();
        const int ik_ret = robot.kine_inverse(arm_id, &safe_seed, &target, &result);
        int fk_ret = -1;
        double pos_err = csv_nan();
        double rot_err = csv_nan();
        double total_motion = csv_nan();
        double max_delta = csv_nan();
        double min_margin = csv_nan();
        std::string q_text;

        if (ik_ret == 0) {
            fk_ret = robot.kine_forward(arm_id, &result, &check);
            if (fk_ret == 0) {
                pos_err = pose_position_error_mm(check, target);
                rot_err = pose_rpy_error_rad(check, target);
                motion_metrics(q_current, result, total_motion, max_delta, min_margin);
                q_text = joint_to_string_deg(result);
            }
        }
        const auto baseline_t1 = std::chrono::steady_clock::now();
        const double baseline_ms =
            std::chrono::duration<double, std::milli>(baseline_t1 - baseline_t0).count();

        const int success = (ik_ret == 0 && fk_ret == 0 && pos_err < 5.0 && rot_err < 0.05) ? 1 : 0;
        out << target_id << ","
            << arm << ","
            << robot_ip << ","
            << csv_quote(q_current_text) << ","
            << target.tran.x << ","
            << target.tran.y << ","
            << target.tran.z << ","
            << target.rpy.rx << ","
            << target.rpy.ry << ","
            << target.rpy.rz << ","
            << success << ","
            << ik_ret << ","
            << fk_ret << ","
            << pos_err << ","
            << rot_err << ","
            << max_delta << ","
            << total_motion << ","
            << min_margin << ","
            << csv_quote(q_text) << "\n";

        const std::vector<SeedSpec> seeds = make_seed_set(safe_seed, q_current, have_prev_best, q_prev_best);
        double cumulative_candidate_ms = 0.0;
        std::vector<std::pair<int, double> > timing_points;
        for (size_t i = 0; i < seeds.size(); ++i) {
            JointValue cand_result{};
            CartesianPose cand_check{};
            const auto cand_t0 = std::chrono::steady_clock::now();
            const int cand_ik_ret = robot.kine_inverse(arm_id, &seeds[i].joint, &target, &cand_result);
            int cand_fk_ret = -1;
            double cand_pos_err = csv_nan();
            double cand_rot_err = csv_nan();
            double cand_total_motion = csv_nan();
            double cand_max_delta = csv_nan();
            double cand_min_margin = csv_nan();
            std::string cand_q_text;
            if (cand_ik_ret == 0) {
                cand_fk_ret = robot.kine_forward(arm_id, &cand_result, &cand_check);
                if (cand_fk_ret == 0) {
                    cand_pos_err = pose_position_error_mm(cand_check, target);
                    cand_rot_err = pose_rpy_error_rad(cand_check, target);
                    motion_metrics(q_current, cand_result, cand_total_motion, cand_max_delta, cand_min_margin);
                    cand_q_text = joint_to_string_deg(cand_result);
                }
            }
            const auto cand_t1 = std::chrono::steady_clock::now();
            cumulative_candidate_ms +=
                std::chrono::duration<double, std::milli>(cand_t1 - cand_t0).count();

            const int candidate_count = static_cast<int>(i) + 1;
            if (candidate_count == 1 ||
                candidate_count == 5 ||
                candidate_count == 10 ||
                candidate_count == static_cast<int>(seeds.size())) {
                timing_points.push_back(std::make_pair(candidate_count, cumulative_candidate_ms));
            }

            const int cand_success =
                (cand_ik_ret == 0 && cand_fk_ret == 0 && cand_pos_err < 5.0 && cand_rot_err < 0.05) ? 1 : 0;

            cand_out << target_id << ","
                     << arm << ","
                     << robot_ip << ","
                     << csv_quote(q_current_text) << ","
                     << target.tran.x << ","
                     << target.tran.y << ","
                     << target.tran.z << ","
                     << target.rpy.rx << ","
                     << target.rpy.ry << ","
                     << target.rpy.rz << ","
                     << seeds[i].name << ","
                     << csv_quote(joint_to_string_deg(seeds[i].joint)) << ","
                     << cand_success << ","
                     << cand_ik_ret << ","
                     << cand_fk_ret << ","
                     << cand_pos_err << ","
                     << cand_rot_err << ","
                     << cand_max_delta << ","
                     << cand_total_motion << ","
                     << cand_min_margin << ","
                     << csv_quote(cand_q_text) << "\n";
        }

        timing_out << target_id << ","
                   << arm << ","
                   << robot_ip << ","
                   << 1 << ","
                   << seeds.size() << ","
                   << baseline_ms << ","
                   << baseline_ms << ","
                   << "baseline_safe_seed"
                   << "\n";

        for (size_t i = 0; i < timing_points.size(); ++i) {
            const int candidate_count = timing_points[i].first;
            const double elapsed_ms = timing_points[i].second;
            timing_out << target_id << ","
                       << arm << ","
                       << robot_ip << ","
                       << candidate_count << ","
                       << seeds.size() << ","
                       << elapsed_ms << ","
                       << (elapsed_ms / candidate_count) << ","
                       << "candidate_ik_fk_eval"
                       << "\n";
        }

        ++count;
    }

    robot.login_out();
    std::cout << "wrote " << output_csv << ", rows=" << count << std::endl;
    std::cout << "wrote " << candidates_csv << std::endl;
    std::cout << "wrote " << timing_csv << std::endl;
    return 0;
}
