#include <JAKAZuRobot.h>
#include <chrono>
#include <thread>
#include <iostream>
#include <cmath>
#include <csignal>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <string>
#include <algorithm>
#include <array>
#include <cstdlib>
#include <atomic>
#include <mutex>
#include <limits>

#define deg2rad(x) ((x) * M_PI / 180.0)
#define rad2deg(x) ((x) * 180.0 / M_PI)

#ifndef GETDATA_OUTPUT_DIR
#define GETDATA_OUTPUT_DIR "."
#endif

volatile std::sig_atomic_t g_stop = 0;
std::atomic<int> g_step(0);
std::atomic<int> g_phase(0);
std::mutex g_robot_mtx;
std::mutex g_action_mtx;
std::string g_episode_id = "episode_unknown";
std::string g_task_id = "task_unknown";

constexpr int kMotionPollMs = 20;
constexpr int kMotionTimeoutMs = 60000;
constexpr int kMotionTimeoutErr = -1002;
constexpr int kMotionInterruptedErr = -1003;
constexpr double kJointInposTolRad = deg2rad(0.5);
constexpr double kExtInposTolMm = 0.5;

struct MotionSnapshot {
    JointValue left_joint{};
    JointValue right_joint{};
    ExtAxisStatusList ext_status{};
    bool have_left = false;
    bool have_right = false;
    bool have_ext = false;
};

void sleep_abortable_ms(int wait_ms);

struct SampleTimestamp {
    std::string text;
    long long epoch_ms = 0;
};

struct ActionLabel {
    std::string action_name;
    std::string action_type;
    bool has_left_target = false;
    bool has_right_target = false;
    bool has_ext_target = false;
    double left_target_deg[JAKA_ROBOT_MAX_JOINT];
    double right_target_deg[JAKA_ROBOT_MAX_JOINT];
    double ext_target_mm = std::numeric_limits<double>::quiet_NaN();
    double left_vel_deg_s = std::numeric_limits<double>::quiet_NaN();
    double right_vel_deg_s = std::numeric_limits<double>::quiet_NaN();
    double ext_vel_mm_s = std::numeric_limits<double>::quiet_NaN();
    long long command_epoch_ms = 0;

    ActionLabel()
    {
        reset();
    }

    void reset()
    {
        action_name = "idle";
        action_type = "none";
        has_left_target = false;
        has_right_target = false;
        has_ext_target = false;
        std::fill(left_target_deg, left_target_deg + JAKA_ROBOT_MAX_JOINT,
                  std::numeric_limits<double>::quiet_NaN());
        std::fill(right_target_deg, right_target_deg + JAKA_ROBOT_MAX_JOINT,
                  std::numeric_limits<double>::quiet_NaN());
        ext_target_mm = std::numeric_limits<double>::quiet_NaN();
        left_vel_deg_s = std::numeric_limits<double>::quiet_NaN();
        right_vel_deg_s = std::numeric_limits<double>::quiet_NaN();
        ext_vel_mm_s = std::numeric_limits<double>::quiet_NaN();
        command_epoch_ms = 0;
    }
};

struct EpisodeMetadata {
    std::string episode_id;
    std::string task_id;
    std::string task_text;
    std::string output_file;
    std::string metadata_file;
    std::string robot_ip;
    std::string local_ip;
    int sample_ms = 0;
    int ext_id = 0;
    std::string start_time;
    long long start_epoch_ms = 0;
    std::string end_time;
    long long end_epoch_ms = 0;
    bool success = false;
    std::string failure_reason;
    bool step1_success = false;
    bool step2_success = false;
    bool step3a_success = false;
    bool step3b_success = false;
    bool step4_success = false;
};

ActionLabel g_action_label;

void handle_sigint(int)
{
    g_stop = 1;
}

std::string sanitize_csv_token(const std::string &value)
{
    std::string token = value;
    std::replace(token.begin(), token.end(), ',', '_');
    std::replace(token.begin(), token.end(), '\n', '_');
    std::replace(token.begin(), token.end(), '\r', '_');
    return token;
}

std::string json_escape(const std::string &value)
{
    std::ostringstream oss;
    for (size_t i = 0; i < value.size(); ++i) {
        const char c = value[i];
        switch (c) {
        case '\\':
            oss << "\\\\";
            break;
        case '"':
            oss << "\\\"";
            break;
        case '\n':
            oss << "\\n";
            break;
        case '\r':
            oss << "\\r";
            break;
        case '\t':
            oss << "\\t";
            break;
        default:
            oss << c;
            break;
        }
    }
    return oss.str();
}

std::string compact_now_string()
{
    const auto now = std::chrono::system_clock::now();
    const std::time_t tt = std::chrono::system_clock::to_time_t(now);
    std::tm tm_buf{};
    localtime_r(&tt, &tm_buf);

    std::ostringstream oss;
    oss << std::put_time(&tm_buf, "%Y%m%d_%H%M%S");
    return oss.str();
}

std::string make_metadata_path(const std::string &output_file)
{
    const size_t slash_pos = output_file.find_last_of("/\\");
    const size_t dot_pos = output_file.find_last_of('.');
    if (dot_pos == std::string::npos ||
        (slash_pos != std::string::npos && dot_pos < slash_pos)) {
        return output_file + "_meta.json";
    }
    return output_file.substr(0, dot_pos) + "_meta.json";
}

void set_action_label(const std::string &action_name,
                      const std::string &action_type,
                      const double *left_target_deg,
                      const double *right_target_deg,
                      const double *ext_target_mm,
                      const double *robot_vel_deg,
                      const double *ext_vel)
{
    ActionLabel next;
    next.action_name = action_name;
    next.action_type = action_type;
    next.command_epoch_ms =
        std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::system_clock::now().time_since_epoch())
            .count();

    if (left_target_deg) {
        next.has_left_target = true;
        std::copy(left_target_deg,
                  left_target_deg + JAKA_ROBOT_MAX_JOINT,
                  next.left_target_deg);
    }
    if (right_target_deg) {
        next.has_right_target = true;
        std::copy(right_target_deg,
                  right_target_deg + JAKA_ROBOT_MAX_JOINT,
                  next.right_target_deg);
    }
    if (ext_target_mm) {
        next.has_ext_target = true;
        next.ext_target_mm = ext_target_mm[0];
    }
    if (robot_vel_deg) {
        next.left_vel_deg_s = robot_vel_deg[0];
        next.right_vel_deg_s = robot_vel_deg[1];
    }
    if (ext_vel) {
        next.ext_vel_mm_s = ext_vel[0];
    }

    std::lock_guard<std::mutex> lk(g_action_mtx);
    g_action_label = next;
}

ActionLabel get_action_label_snapshot()
{
    std::lock_guard<std::mutex> lk(g_action_mtx);
    return g_action_label;
}

void clear_action_label()
{
    std::lock_guard<std::mutex> lk(g_action_mtx);
    g_action_label.reset();
}

bool joints_in_position(const JointValue &joint, const double *target_deg)
{
    for (int i = 0; i < JAKA_ROBOT_MAX_JOINT; ++i) {
        if (std::fabs(joint.jVal[i] - deg2rad(target_deg[i])) > kJointInposTolRad) {
            return false;
        }
    }
    return true;
}

bool ext_in_position(const ExtAxisStatusList &ext_status, double target_pos)
{
    if (ext_status.count <= 0) {
        return false;
    }

    const ExtAxisStatus &status = ext_status.status[0];
    const bool fdb_close = std::fabs(status.pos_fdb - target_pos) <= kExtInposTolMm;
    const bool cmd_close = std::fabs(status.pos_cmd - target_pos) <= kExtInposTolMm;
    return fdb_close || (cmd_close && status.is_inpos);
}

void read_motion_snapshot(JAKAZuRobot &robot,
                          int ext_id,
                          bool need_left,
                          bool need_right,
                          bool need_ext,
                          MotionSnapshot *snapshot)
{
    CartesianPose left_pose{};
    CartesianPose right_pose{};

    std::lock_guard<std::mutex> lk(g_robot_mtx);
    robot.edg_recv();

    if (need_left) {
        snapshot->have_left = (robot.edg_get_stat(0, &snapshot->left_joint, &left_pose) == ERR_SUCC);
    }
    if (need_right) {
        snapshot->have_right = (robot.edg_get_stat(1, &snapshot->right_joint, &right_pose) == ERR_SUCC);
    }
    if (need_ext) {
        snapshot->have_ext = (robot.get_ext_status(&snapshot->ext_status, ext_id) == ERR_SUCC) &&
                             (snapshot->ext_status.count > 0);
    }
}

int submit_multi_motion(JAKAZuRobot &robot, MultiMovInfoList *movej_info)
{
    const auto start = std::chrono::steady_clock::now();
    int ret = -1;
    std::lock_guard<std::mutex> lk(g_robot_mtx);
    ret = robot.multi_mov_with_ext(movej_info, false, nullptr, 0);
    const auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                std::chrono::steady_clock::now() - start)
                                .count();
    std::cout << "[submit_multi_motion] ret=" << ret
              << " elapsed_ms=" << elapsed_ms << std::endl;
    return ret;
}

int wait_for_motion_targets(JAKAZuRobot &robot,
                            const double *left_target_deg,
                            const double *right_target_deg,
                            bool wait_left,
                            bool wait_right,
                            int ext_id,
                            const double *ext_target,
                            bool wait_ext,
                            int timeout_ms = kMotionTimeoutMs)
{
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);

    while (!g_stop) {
        MotionSnapshot snapshot{};
        read_motion_snapshot(robot, ext_id, wait_left, wait_right, wait_ext, &snapshot);

        const bool left_done = !wait_left || (snapshot.have_left && joints_in_position(snapshot.left_joint, left_target_deg));
        const bool right_done = !wait_right || (snapshot.have_right && joints_in_position(snapshot.right_joint, right_target_deg));
        const bool ext_done = !wait_ext || (snapshot.have_ext && ext_in_position(snapshot.ext_status, ext_target[0]));

        if (left_done && right_done && ext_done) {
            return ERR_SUCC;
        }

        if (std::chrono::steady_clock::now() >= deadline) {
            return kMotionTimeoutErr;
        }

        sleep_abortable_ms(kMotionPollMs);
    }

    return kMotionInterruptedErr;
}

std::string now_string()
{
    const auto now = std::chrono::system_clock::now();
    const std::time_t tt = std::chrono::system_clock::to_time_t(now);
    const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        now.time_since_epoch()) % 1000;

    std::tm tm_buf{};
    localtime_r(&tt, &tm_buf);

    std::ostringstream oss;
    oss << std::put_time(&tm_buf, "%Y-%m-%d %H:%M:%S")
        << "." << std::setw(3) << std::setfill('0') << ms.count();
    return oss.str();
}

long long now_epoch_ms()
{
    const auto now = std::chrono::system_clock::now();
    return std::chrono::duration_cast<std::chrono::milliseconds>(
               now.time_since_epoch())
        .count();
}

SampleTimestamp capture_timestamp()
{
    const auto now = std::chrono::system_clock::now();
    const std::time_t tt = std::chrono::system_clock::to_time_t(now);
    const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        now.time_since_epoch()) % 1000;

    std::tm tm_buf{};
    localtime_r(&tt, &tm_buf);

    std::ostringstream oss;
    oss << std::put_time(&tm_buf, "%Y-%m-%d %H:%M:%S")
        << "." << std::setw(3) << std::setfill('0') << ms.count();

    SampleTimestamp ts;
    ts.text = oss.str();
    ts.epoch_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                      now.time_since_epoch())
                      .count();
    return ts;
}

void write_episode_metadata(const EpisodeMetadata &meta)
{
    std::ofstream out(meta.metadata_file.c_str(), std::ios::out | std::ios::trunc);
    if (!out.is_open()) {
        std::cerr << "无法打开元数据文件: " << meta.metadata_file << std::endl;
        return;
    }

    out << "{\n"
        << "  \"episode_id\": \"" << json_escape(meta.episode_id) << "\",\n"
        << "  \"task_id\": \"" << json_escape(meta.task_id) << "\",\n"
        << "  \"task_text\": \"" << json_escape(meta.task_text) << "\",\n"
        << "  \"output_file\": \"" << json_escape(meta.output_file) << "\",\n"
        << "  \"robot_ip\": \"" << json_escape(meta.robot_ip) << "\",\n"
        << "  \"local_ip\": \"" << json_escape(meta.local_ip) << "\",\n"
        << "  \"sample_ms\": " << meta.sample_ms << ",\n"
        << "  \"ext_id\": " << meta.ext_id << ",\n"
        << "  \"start_time\": \"" << json_escape(meta.start_time) << "\",\n"
        << "  \"start_epoch_ms\": " << meta.start_epoch_ms << ",\n"
        << "  \"end_time\": \"" << json_escape(meta.end_time) << "\",\n"
        << "  \"end_epoch_ms\": " << meta.end_epoch_ms << ",\n"
        << "  \"success\": " << (meta.success ? "true" : "false") << ",\n"
        << "  \"failure_reason\": \"" << json_escape(meta.failure_reason) << "\",\n"
        << "  \"step1_success\": " << (meta.step1_success ? "true" : "false") << ",\n"
        << "  \"step2_success\": " << (meta.step2_success ? "true" : "false") << ",\n"
        << "  \"step3a_success\": " << (meta.step3a_success ? "true" : "false") << ",\n"
        << "  \"step3b_success\": " << (meta.step3b_success ? "true" : "false") << ",\n"
        << "  \"step4_success\": " << (meta.step4_success ? "true" : "false") << "\n"
        << "}\n";
}

void write_header(std::ofstream &out)
{
    out << "# timestamp,epoch_ms,episode_id,task_id,step,phase,"
           "action_name,action_type,action_cmd_epoch_ms,"
           "action_has_left_target,action_has_right_target,action_has_ext_target,"
           "cmd_left_j1,cmd_left_j2,cmd_left_j3,cmd_left_j4,cmd_left_j5,cmd_left_j6,cmd_left_j7,"
           "cmd_right_j1,cmd_right_j2,cmd_right_j3,cmd_right_j4,cmd_right_j5,cmd_right_j6,cmd_right_j7,"
           "cmd_ext_pos,cmd_left_vel,cmd_right_vel,cmd_ext_vel,"
           "left_j1,left_j2,left_j3,left_j4,left_j5,left_j6,left_j7,"
           "right_j1,right_j2,right_j3,right_j4,right_j5,right_j6,right_j7,"
           "left_ft_fx,left_ft_fy,left_ft_fz,left_ft_tx,left_ft_ty,left_ft_tz,"
           "right_ft_fx,right_ft_fy,right_ft_fz,right_ft_tx,right_ft_ty,right_ft_tz,"
           "left_jt1,left_jt2,left_jt3,left_jt4,left_jt5,left_jt6,left_jt7,"
           "right_jt1,right_jt2,right_jt3,right_jt4,right_jt5,right_jt6,right_jt7,"
           "ext_count,ext0_enabled,ext0_inpos,ext0_on_limit,ext0_pos_cmd,ext0_pos_fdb"
        << '\n';
}

void log_one_sample(JAKAZuRobot &robot, std::ofstream &out, int ext_id)
{
    JointValue left_joint{};
    JointValue right_joint{};
    CartesianPose left_pose{};
    CartesianPose right_pose{};
    CartesianPose left_sensor_torque{};
    CartesianPose right_sensor_torque{};
    JointValue left_joint_torque{};
    JointValue right_joint_torque{};

    ExtAxisStatusList ext_status{};
    int left_ret = -1;
    int right_ret = -1;
    int ext_ret = -1;

    {
        std::lock_guard<std::mutex> lk(g_robot_mtx);
        robot.edg_recv();
        left_ret = robot.edg_get_stat(0, &left_joint, &left_pose, &left_sensor_torque, &left_joint_torque);
        right_ret = robot.edg_get_stat(1, &right_joint, &right_pose, &right_sensor_torque, &right_joint_torque);
        ext_ret = robot.get_ext_status(&ext_status, ext_id);
    }

    const SampleTimestamp ts = capture_timestamp();
    const ActionLabel action = get_action_label_snapshot();

    out << ts.text << "," << ts.epoch_ms
        << "," << sanitize_csv_token(g_episode_id)
        << "," << sanitize_csv_token(g_task_id)
        << "," << g_step.load()
        << "," << g_phase.load()
        << "," << sanitize_csv_token(action.action_name)
        << "," << sanitize_csv_token(action.action_type)
        << "," << action.command_epoch_ms
        << "," << action.has_left_target
        << "," << action.has_right_target
        << "," << action.has_ext_target;

    if (action.has_left_target) {
        for (int i = 0; i < JAKA_ROBOT_MAX_JOINT; ++i) out << "," << action.left_target_deg[i];
    } else {
        for (int i = 0; i < JAKA_ROBOT_MAX_JOINT; ++i) out << ",nan";
    }

    if (action.has_right_target) {
        for (int i = 0; i < JAKA_ROBOT_MAX_JOINT; ++i) out << "," << action.right_target_deg[i];
    } else {
        for (int i = 0; i < JAKA_ROBOT_MAX_JOINT; ++i) out << ",nan";
    }

    out << "," << (action.has_ext_target ? action.ext_target_mm : std::numeric_limits<double>::quiet_NaN())
        << "," << action.left_vel_deg_s
        << "," << action.right_vel_deg_s
        << "," << action.ext_vel_mm_s;

    if (left_ret == 0) {
        for (int i = 0; i < JAKA_ROBOT_MAX_JOINT; ++i) out << "," << left_joint.jVal[i];
    } else {
        for (int i = 0; i < JAKA_ROBOT_MAX_JOINT; ++i) out << ",nan";
    }

    if (right_ret == 0) {
        for (int i = 0; i < JAKA_ROBOT_MAX_JOINT; ++i) out << "," << right_joint.jVal[i];
    } else {
        for (int i = 0; i < JAKA_ROBOT_MAX_JOINT; ++i) out << ",nan";
    }

    if (left_ret == 0) {
        out << "," << left_sensor_torque.tran.x
            << "," << left_sensor_torque.tran.y
            << "," << left_sensor_torque.tran.z
            << "," << left_sensor_torque.rpy.rx
            << "," << left_sensor_torque.rpy.ry
            << "," << left_sensor_torque.rpy.rz;
    } else {
        out << ",nan,nan,nan,nan,nan,nan";
    }

    if (right_ret == 0) {
        out << "," << right_sensor_torque.tran.x
            << "," << right_sensor_torque.tran.y
            << "," << right_sensor_torque.tran.z
            << "," << right_sensor_torque.rpy.rx
            << "," << right_sensor_torque.rpy.ry
            << "," << right_sensor_torque.rpy.rz;
    } else {
        out << ",nan,nan,nan,nan,nan,nan";
    }

    if (left_ret == 0) {
        for (int i = 0; i < JAKA_ROBOT_MAX_JOINT; ++i) out << "," << left_joint_torque.jVal[i];
    } else {
        for (int i = 0; i < JAKA_ROBOT_MAX_JOINT; ++i) out << ",nan";
    }

    if (right_ret == 0) {
        for (int i = 0; i < JAKA_ROBOT_MAX_JOINT; ++i) out << "," << right_joint_torque.jVal[i];
    } else {
        for (int i = 0; i < JAKA_ROBOT_MAX_JOINT; ++i) out << ",nan";
    }

    if (ext_ret == 0 && ext_status.count > 0) {
        const ExtAxisStatus &s = ext_status.status[0];
        out << "," << ext_status.count
            << "," << s.is_enabled
            << "," << s.is_inpos
            << "," << s.is_on_limit
            << "," << s.pos_cmd
            << "," << s.pos_fdb;
    } else {
        out << ",0,nan,nan,nan,nan,nan";
    }

    out << '\n';
}

void sleep_abortable_ms(int wait_ms)
{
    int elapsed = 0;
    while (!g_stop && elapsed < wait_ms) {
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        elapsed += 20;
    }
}

void sampler_loop(JAKAZuRobot *robot, std::ofstream *out, int ext_id, int sample_ms)
{
    int sample_count = 0;
    while (!g_stop) {
        log_one_sample(*robot, *out, ext_id);
        ++sample_count;
        // Batch flushes reduce disk I/O contention when RGBD recording is active.
        if (sample_count % 20 == 0) {
            out->flush();
        }
        if (sample_count % 10 == 0) {
            std::cout << "已采样 " << sample_count << " 条" << "\r" << std::flush;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(sample_ms));
    }
    out->flush();
    std::cout << std::endl;
    std::cout << "采样线程结束, 共 " << sample_count << " 条" << std::endl;
}

// IK函数：用位置算关节角
std::array<double, 7> ik_for_target(
    JAKAZuRobot &robot,
    int robot_id,
    const std::array<double, 3> &target_mm,
    const std::array<double, 7> &ref_joint_deg)
{
    std::array<double, 7> result;
    result.fill(std::numeric_limits<double>::quiet_NaN());

    CartesianPose tcp{};
    tcp.tran.x = target_mm[0];
    tcp.tran.y = target_mm[1];
    tcp.tran.z = target_mm[2];
    tcp.rpy.rx = 0.0;
    tcp.rpy.ry = 0.0;
    tcp.rpy.rz = 0.0;

    // 工具坐标系 = 0 (默认TCP)
    CartesianPose tool{};
    tool.tran.x = 0; tool.tran.y = 0; tool.tran.z = 0;
    tool.rpy.rx = 0; tool.rpy.ry = 0; tool.rpy.rz = 0;

    // 用户坐标系 = 0 (默认基座标系)
    CartesianPose userFrame{};
    userFrame.tran.x = 0; userFrame.tran.y = 0; userFrame.tran.z = 0;
    userFrame.rpy.rx = 0; userFrame.rpy.ry = 0; userFrame.rpy.rz = 0;

    JointValue ref_rad{};
    for (int i = 0; i < 7; ++i) {
        ref_rad.jVal[i] = deg2rad(ref_joint_deg[i]);
    }

    JointValue out{};
    // 用带tool和userFrame参数的版本 (5个参数)
    const int ret = robot.kine_inverse(&ref_rad, &tcp, &out, &tool, &userFrame);

    if (ret == ERR_SUCC) {
        for (int i = 0; i < 7; ++i) {
            result[i] = out.jVal[i] * 180.0 / M_PI;
        }
    } else {
        std::cerr << "[IK] ret=" << ret << std::endl;
    }
    return result;
}

// 双臂 + 外部轴组合运动
int dual_robot_and_ext_move(JAKAZuRobot &robot,
                            int ext_id,
                            const double* robot_pos_deg,
                            const double* robot_vel_deg,
                            const double* robot_acc_deg,
                            const double* ext_pos,
                            const double* ext_vel,
                            const double* ext_acc)
{
    MultiMovInfoList movej_info{};
    movej_info.count = 3;

    // 左臂
    movej_info.info[0].motion_unit_type = 0;
    movej_info.info[0].move_type = JOINT_MOVE;
    movej_info.info[0].motion_unit_id = 0;
    movej_info.info[0].move_mode = ABS;
    for (int i = 0; i < 7; ++i) {
        movej_info.info[0].movej_info.end_pos[i] = deg2rad(robot_pos_deg[i]);
    }
    movej_info.info[0].movej_info.j_vel = deg2rad(robot_vel_deg[0]);
    movej_info.info[0].movej_info.j_acc = deg2rad(robot_acc_deg[0]);
    movej_info.info[0].movej_info.blend_tol = 0;

    // 右臂
    movej_info.info[1].motion_unit_type = 0;
    movej_info.info[1].move_type = JOINT_MOVE;
    movej_info.info[1].motion_unit_id = 1;
    movej_info.info[1].move_mode = ABS;
    for (int i = 0; i < 7; ++i) {
        movej_info.info[1].movej_info.end_pos[i] = deg2rad(robot_pos_deg[7 + i]);
    }
    movej_info.info[1].movej_info.j_vel = deg2rad(robot_vel_deg[1]);
    movej_info.info[1].movej_info.j_acc = deg2rad(robot_acc_deg[1]);
    movej_info.info[1].movej_info.blend_tol = 0;

    // 外部轴0
    movej_info.info[2].motion_unit_type = 1;
    movej_info.info[2].move_type = JOINT_MOVE;
    movej_info.info[2].motion_unit_id = ext_id;
    movej_info.info[2].move_mode = ABS;
    movej_info.info[2].movej_info.end_pos[0] = ext_pos[0];
    movej_info.info[2].movej_info.j_vel = ext_vel[0];
    movej_info.info[2].movej_info.j_acc = ext_acc[0];
    movej_info.info[2].movej_info.blend_tol = 0;

    set_action_label("dual_robot_ext_abs",
                     "joint_abs",
                     robot_pos_deg,
                     robot_pos_deg + JAKA_ROBOT_MAX_JOINT,
                     ext_pos,
                     robot_vel_deg,
                     ext_vel);
    int ret = submit_multi_motion(robot, &movej_info);
    if (ret == ERR_SUCC) {
        ret = wait_for_motion_targets(robot,
                                      robot_pos_deg,
                                      robot_pos_deg + JAKA_ROBOT_MAX_JOINT,
                                      true,
                                      true,
                                      ext_id,
                                      ext_pos,
                                      true);
    }
    clear_action_label();
    std::cout << "组合运动结果: " << ret << std::endl;
    return ret;
}

// 仅外部轴运动
int ext_only_move(JAKAZuRobot &robot,
                  int ext_id,
                  const double* ext_pos,
                  const double* ext_vel,
                  const double* ext_acc)
{
    MultiMovInfoList movej_info{};
    movej_info.count = 1;

    movej_info.info[0].motion_unit_type = 1;
    movej_info.info[0].move_type = JOINT_MOVE;
    movej_info.info[0].motion_unit_id = ext_id;
    movej_info.info[0].move_mode = ABS;
    movej_info.info[0].movej_info.end_pos[0] = ext_pos[0];
    movej_info.info[0].movej_info.j_vel = ext_vel[0];
    movej_info.info[0].movej_info.j_acc = ext_acc[0];
    movej_info.info[0].movej_info.blend_tol = 0;

    set_action_label("ext_only_abs",
                     "joint_abs",
                     nullptr,
                     nullptr,
                     ext_pos,
                     nullptr,
                     ext_vel);
    int ret = submit_multi_motion(robot, &movej_info);
    if (ret == ERR_SUCC) {
        ret = wait_for_motion_targets(robot,
                                      nullptr,
                                      nullptr,
                                      false,
                                      false,
                                      ext_id,
                                      ext_pos,
                                      true);
    }
    clear_action_label();
    std::cout << "外部轴单独运动结果: " << ret << std::endl;
    return ret;
}

// 仅双臂运动
int dual_robot_only_move(JAKAZuRobot &robot,
                         int ext_id,
                         const double* robot_pos_deg,
                         const double* robot_vel_deg,
                         const double* robot_acc_deg)
{
    MultiMovInfoList movej_info{};
    movej_info.count = 2;

    // 左臂
    movej_info.info[0].motion_unit_type = 0;
    movej_info.info[0].move_type = JOINT_MOVE;
    movej_info.info[0].motion_unit_id = 0;
    movej_info.info[0].move_mode = ABS;
    for (int i = 0; i < 7; ++i) {
        movej_info.info[0].movej_info.end_pos[i] = deg2rad(robot_pos_deg[i]);
    }
    movej_info.info[0].movej_info.j_vel = deg2rad(robot_vel_deg[0]);
    movej_info.info[0].movej_info.j_acc = deg2rad(robot_acc_deg[0]);
    movej_info.info[0].movej_info.blend_tol = 0;

    // 右臂
    movej_info.info[1].motion_unit_type = 0;
    movej_info.info[1].move_type = JOINT_MOVE;
    movej_info.info[1].motion_unit_id = 1;
    movej_info.info[1].move_mode = ABS;
    for (int i = 0; i < 7; ++i) {
        movej_info.info[1].movej_info.end_pos[i] = deg2rad(robot_pos_deg[7 + i]);
    }
    movej_info.info[1].movej_info.j_vel = deg2rad(robot_vel_deg[1]);
    movej_info.info[1].movej_info.j_acc = deg2rad(robot_acc_deg[1]);
    movej_info.info[1].movej_info.blend_tol = 0;

    set_action_label("dual_robot_abs",
                     "joint_abs",
                     robot_pos_deg,
                     robot_pos_deg + JAKA_ROBOT_MAX_JOINT,
                     nullptr,
                     robot_vel_deg,
                     nullptr);
    int ret = submit_multi_motion(robot, &movej_info);
    if (ret == ERR_SUCC) {
        ret = wait_for_motion_targets(robot,
                                      robot_pos_deg,
                                      robot_pos_deg + JAKA_ROBOT_MAX_JOINT,
                                      true,
                                      true,
                                      ext_id,
                                      nullptr,
                                      false);
    }
    clear_action_label();
    std::cout << "双臂单独运动结果: " << ret << std::endl;
    return ret;
}

int main(int argc, char **argv)
{
    std::signal(SIGINT, handle_sigint);

    JAKAZuRobot robot;
    std::thread sampler;
    bool sampler_started = false;
    bool logged_in = false;
    int exit_code = 0;

    std::string robot_ip = "10.5.5.100";
    // edg_init expects the SDK client/local PC IP, not the subnet broadcast address.
    std::string local_ip = "10.5.5.10";
    std::string output_file = std::string(GETDATA_OUTPUT_DIR) + "/joint_ext_log.csv";
    int sample_ms = 50;
    int ext_id = 0;
    std::string task_id = "dual_arm_ext_script_v1";
    std::string task_text = "Move both arms and the external axis through the scripted four-step sequence.";
    std::string episode_id_override;

    if (argc > 1) robot_ip = argv[1];
    if (argc > 2) local_ip = argv[2];
    if (argc > 3) output_file = argv[3];
    if (argc > 4) sample_ms = std::max(1, std::atoi(argv[4]));
    if (argc > 5) ext_id = std::atoi(argv[5]);
    if (argc > 6) task_id = argv[6];
    if (argc > 7) task_text = argv[7];
    if (argc > 8) episode_id_override = argv[8];

    const SampleTimestamp start_ts = capture_timestamp();
    EpisodeMetadata episode_meta;
    episode_meta.episode_id = episode_id_override.empty() ?
        ("episode_" + compact_now_string()) : episode_id_override;
    episode_meta.task_id = task_id;
    episode_meta.task_text = task_text;
    episode_meta.output_file = output_file;
    episode_meta.metadata_file = make_metadata_path(output_file);
    episode_meta.robot_ip = robot_ip;
    episode_meta.local_ip = local_ip;
    episode_meta.sample_ms = sample_ms;
    episode_meta.ext_id = ext_id;
    episode_meta.start_time = start_ts.text;
    episode_meta.start_epoch_ms = start_ts.epoch_ms;

    g_episode_id = episode_meta.episode_id;
    g_task_id = episode_meta.task_id;
    clear_action_label();

    std::ofstream out(output_file.c_str(), std::ios::out | std::ios::trunc);
    if (!out.is_open()) {
        std::cerr << "无法打开输出文件: " << output_file << std::endl;
        return -1;
    }
    write_header(out);
    std::cout << "========== 四步顺序动作测试开始 ==========" << std::endl;

    int ret = 0;
    do {
        // 1. 登录
        ret = robot.login_in(robot_ip.c_str());
        std::cout << "[1] 登录结果: " << ret << std::endl;
        if (ret != ERR_SUCC) {
            exit_code = -2;
            episode_meta.failure_reason = "login_failed";
            break;
        }
        logged_in = true;

        ret = robot.edg_init(true, local_ip.c_str());
        std::cout << "[1.1] edge初始化结果: " << ret << std::endl;
        if (ret != ERR_SUCC) {
            exit_code = -3;
            episode_meta.failure_reason = "edg_init_failed";
            break;
        }

        ret = robot.set_torque_sensor_mode(1);
        if (ret != ERR_SUCC) {
            std::cout << "[1.2] set_torque_sensor_mode(1)失败，仍继续运动并记录关节/外轴数据" << std::endl;
        }

        // 2. 上电
        ret = robot.power_on();
        std::cout << "[2] 上电结果: " << ret << std::endl;
        if (ret != ERR_SUCC) {
            exit_code = -4;
            episode_meta.failure_reason = "power_on_failed";
            break;
        }

        sleep_abortable_ms(1000);

        // 3. 双臂使能
        ret = robot.enable_robot();
        std::cout << "[3] 双臂使能结果: " << ret << std::endl;
        if (ret != ERR_SUCC) {
            exit_code = -5;
            episode_meta.failure_reason = "enable_robot_failed";
            break;
        }

        sleep_abortable_ms(1000);

        // 4. 外部轴0使能
        ret = robot.enable_ext(ext_id);
        std::cout << "[4] 外部轴" << ext_id << "使能结果: " << ret << std::endl;
        if (ret != ERR_SUCC) {
            exit_code = -6;
            episode_meta.failure_reason = "enable_ext_failed";
            break;
        }

        sleep_abortable_ms(500);

        sampler = std::thread(sampler_loop, &robot, &out, ext_id, sample_ms);
        sampler_started = true;

        // 公共速度/加速度
        double robot_vel[2] = {20, 20};
        double robot_acc[2] = {20, 20};
        double ext_vel[1]   = {20};
        double ext_acc[1]   = {20};

        // =========================================================
        // 第一步：外部轴到400，机械臂到0位
        // =========================================================
        std::cout << "\n========== 第一步：外部轴到400，机械臂到0位 ==========" << std::endl;

        double robot_pos_step1[14] = {
            0, 0, 0, 0, 0, 0, 0,
            0, 0, 0, 0, 0, 0, 0
        };
        double ext_pos_step1[1] = {400};

        g_step.store(1);
        g_phase.store(1);
        ret = dual_robot_and_ext_move(robot,
                                      ext_id,
                                      robot_pos_step1,
                                      robot_vel,
                                      robot_acc,
                                      ext_pos_step1,
                                      ext_vel,
                                      ext_acc);
        if (ret != ERR_SUCC || g_stop) {
            exit_code = (ret == ERR_SUCC) ? kMotionInterruptedErr : ret;
            episode_meta.failure_reason = (exit_code == kMotionInterruptedErr) ? "interrupted" : "step1_failed";
            break;
        }
        episode_meta.step1_success = true;
        g_phase.store(2);

        sleep_abortable_ms(3000);
        if (g_stop) {
            exit_code = kMotionInterruptedErr;
            episode_meta.failure_reason = "interrupted";
            break;
        }

        // =========================================================
        // 第二步：用IK移动到目标位置（用FK验证过的可达位置）
        // =========================================================
        std::cout << "\n========== 第二步：IK求解并移动 ==========" << std::endl;

        // 目标位置（从FK测试得到）
        std::array<double, 3> target_left = {597.5, 337.9, 221.8};
        std::array<double, 3> target_right = {692.0, 358.2, -522.6};

        // 参考关节角度（用可达的关节角度作为参考）
        std::array<double, 7> ref_left = {24.418, -43.756, -3.467, -17.341, -99.253, 55.264, 131.554};
        std::array<double, 7> ref_right = {-27.453, -41.173, 20.005, -13.424, -96.117, 58.410, 52.398};

        // 求IK
        std::array<double, 7> left_joints = ik_for_target(robot, 0, target_left, ref_left);
        std::array<double, 7> right_joints = ik_for_target(robot, 1, target_right, ref_right);

        if (std::isnan(left_joints[0]) || std::isnan(right_joints[0])) {
            std::cerr << "[ERROR] IK求解失败" << std::endl;
            exit_code = -10;
            episode_meta.failure_reason = "ik_failed";
            break;
        }

        std::cout << "[IK] 左臂关节: ";
        for (int i = 0; i < 7; ++i) std::cout << left_joints[i] << " ";
        std::cout << std::endl;
        std::cout << "[IK] 右臂关节: ";
        for (int i = 0; i < 7; ++i) std::cout << right_joints[i] << " ";
        std::cout << std::endl;

        double robot_pos_step2[14];
        for (int i = 0; i < 7; ++i) {
            robot_pos_step2[i] = left_joints[i];
            robot_pos_step2[7 + i] = right_joints[i];
        }
        double ext_pos_step2[1] = {400};

        g_step.store(2);
        g_phase.store(1);
        ret = dual_robot_and_ext_move(robot,
                                      ext_id,
                                      robot_pos_step2,
                                      robot_vel,
                                      robot_acc,
                                      ext_pos_step2,
                                      ext_vel,
                                      ext_acc);
        if (ret != ERR_SUCC || g_stop) {
            exit_code = (ret == ERR_SUCC) ? kMotionInterruptedErr : ret;
            episode_meta.failure_reason = (exit_code == kMotionInterruptedErr) ? "interrupted" : "step2_failed";
            break;
        }
        episode_meta.step2_success = true;
        g_phase.store(2);

        sleep_abortable_ms(3000);
        if (g_stop) {
            exit_code = kMotionInterruptedErr;
            episode_meta.failure_reason = "interrupted";
            break;
        }

        // =========================================================
        // 第三步：外部轴到237，等1秒后机械臂到某位置（你自己输入）
        // =========================================================
        std::cout << "\n========== 第三步-A：外部轴到237，机械臂不动 ==========" << std::endl;

        g_step.store(3);
        g_phase.store(1);
        double ext_pos_step3a[1] = {237};
        ret = ext_only_move(robot, ext_id, ext_pos_step3a, ext_vel, ext_acc);
        if (ret != ERR_SUCC || g_stop) {
            exit_code = (ret == ERR_SUCC) ? kMotionInterruptedErr : ret;
            episode_meta.failure_reason = (exit_code == kMotionInterruptedErr) ? "interrupted" : "step3a_failed";
            break;
        }
        episode_meta.step3a_success = true;
        g_phase.store(2);

        sleep_abortable_ms(1000);
        if (g_stop) {
            exit_code = kMotionInterruptedErr;
            episode_meta.failure_reason = "interrupted";
            break;
        }

        std::cout << "\n========== 第三步-B：IK求解并移动 ==========" << std::endl;

        // 目标位置（从FK测试得到）
        std::array<double, 3> target_left3b = {597.0, 297.0, 212.6};
        std::array<double, 3> target_right3b = {596.0, 430.1, -544.9};

        // 用step2的关节角度作为参考（更接近目标姿态）
        std::array<double, 7> ref_left3b = {24.233, -48.211, -3.467, -15.493, -99.214, 55.463, 131.551};
        std::array<double, 7> ref_right3b = {-27.372, -49.614, 20.004, -17.209, -96.009, 56.849, 52.397};

        std::array<double, 7> left_joints3b = ik_for_target(robot, 0, target_left3b, ref_left3b);
        std::array<double, 7> right_joints3b = ik_for_target(robot, 1, target_right3b, ref_right3b);

        if (std::isnan(left_joints3b[0]) || std::isnan(right_joints3b[0])) {
            std::cerr << "[ERROR] IK求解失败" << std::endl;
            exit_code = -10;
            episode_meta.failure_reason = "ik_failed";
            break;
        }

        std::cout << "[IK] 左臂关节: ";
        for (int i = 0; i < 7; ++i) std::cout << left_joints3b[i] << " ";
        std::cout << std::endl;
        std::cout << "[IK] 右臂关节: ";
        for (int i = 0; i < 7; ++i) std::cout << right_joints3b[i] << " ";
        std::cout << std::endl;

        double robot_pos_step3b[14];
        for (int i = 0; i < 7; ++i) {
            robot_pos_step3b[i] = left_joints3b[i];
            robot_pos_step3b[7 + i] = right_joints3b[i];
        }

        g_phase.store(3);
        ret = dual_robot_only_move(robot,
                                   ext_id,
                                   robot_pos_step3b,
                                   robot_vel,
                                   robot_acc);
        if (ret != ERR_SUCC || g_stop) {
            exit_code = (ret == ERR_SUCC) ? kMotionInterruptedErr : ret;
            episode_meta.failure_reason = (exit_code == kMotionInterruptedErr) ? "interrupted" : "step3b_failed";
            break;
        }
        episode_meta.step3b_success = true;
        g_phase.store(4);

        sleep_abortable_ms(3000);
        if (g_stop) {
            exit_code = kMotionInterruptedErr;
            episode_meta.failure_reason = "interrupted";
            break;
        }

        // =========================================================
        // 第四步：外部轴升到600，机械臂不动
        // =========================================================
        std::cout << "\n========== 第四步：外部轴升到600，机械臂不动 ==========" << std::endl;

        g_step.store(4);
        g_phase.store(1);
        double ext_pos_step4[1] = {600};
        ret = ext_only_move(robot, ext_id, ext_pos_step4, ext_vel, ext_acc);
        if (ret != ERR_SUCC || g_stop) {
            exit_code = (ret == ERR_SUCC) ? kMotionInterruptedErr : ret;
            episode_meta.failure_reason = (exit_code == kMotionInterruptedErr) ? "interrupted" : "step4_failed";
            break;
        }
        episode_meta.step4_success = true;
        g_phase.store(2);

        sleep_abortable_ms(3000);
        if (g_stop) {
            exit_code = kMotionInterruptedErr;
            episode_meta.failure_reason = "interrupted";
            break;
        }
    } while (false);

    g_step.store(999);
    g_phase.store(0);
    g_stop = 1;
    clear_action_label();
    if (sampler_started && sampler.joinable()) {
        sampler.join();
    }

    if (exit_code == 0) {
        std::cout << "\n========== 四步顺序动作测试结束 ==========" << std::endl;
    } else {
        std::cerr << "\n========== 流程提前结束，错误码: " << exit_code << " ==========" << std::endl;
    }

    if (logged_in) {
        robot.login_out();
    }
    out.close();
    const SampleTimestamp end_ts = capture_timestamp();
    episode_meta.end_time = end_ts.text;
    episode_meta.end_epoch_ms = end_ts.epoch_ms;
    episode_meta.success = (exit_code == 0);
    if (episode_meta.success) {
        episode_meta.failure_reason.clear();
    } else if (episode_meta.failure_reason.empty()) {
        episode_meta.failure_reason = "run_failed";
    }
    write_episode_metadata(episode_meta);
    std::cout << "日志已写入: " << output_file << std::endl;
    std::cout << "元数据已写入: " << episode_meta.metadata_file << std::endl;
    return exit_code;
}