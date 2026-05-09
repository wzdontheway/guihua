/*#include <JAKAZuRobot.h>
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
#include <cstdlib>
#include <atomic>
#include <mutex>

#define deg2rad(x) ((x) * M_PI / 180.0)

#ifndef GETDATA_OUTPUT_DIR
#define GETDATA_OUTPUT_DIR "."
#endif

errno_t ret;
MultiMovInfoList movej_info;
volatile std::sig_atomic_t g_stop = 0;
std::atomic<int> g_step(0);
std::atomic<int> g_phase(0);
std::mutex g_robot_mtx;

void handle_sigint(int)
{
    g_stop = 1;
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

void write_header(std::ofstream &out)
{
    out << "# timestamp,epoch_ms,step,phase,left_j1,left_j2,left_j3,left_j4,left_j5,left_j6,left_j7,"
           "right_j1,right_j2,right_j3,right_j4,right_j5,right_j6,right_j7,"
           "left_ft_fx,left_ft_fy,left_ft_fz,left_ft_tx,left_ft_ty,left_ft_tz,"
           "right_ft_fx,right_ft_fy,right_ft_fz,right_ft_tx,right_ft_ty,right_ft_tz,"
           "left_jt1,left_jt2,left_jt3,left_jt4,left_jt5,left_jt6,left_jt7,"
           "right_jt1,right_jt2,right_jt3,right_jt4,right_jt5,right_jt6,right_jt7,"
           "ext_count,ext0_enabled,ext0_inpos,ext0_on_limit,ext0_pos_cmd,ext0_pos_fdb"
        << std::endl;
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

    out << now_string() << "," << now_epoch_ms()
        << "," << g_step.load()
        << "," << g_phase.load();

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

    out << std::endl;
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
        if (sample_count % 10 == 0) {
            std::cout << "已采样 " << sample_count << " 条" << "\r" << std::flush;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(sample_ms));
    }
    std::cout << std::endl;
    std::cout << "采样线程结束, 共 " << sample_count << " 条" << std::endl;
}

// 双臂 + 外部轴0 组合运动
void dual_robot_and_ext0_move(JAKAZuRobot &robot,
                              const double* robot_pos_deg,
                              const double* robot_vel_deg,
                              const double* robot_acc_deg,
                              const double* ext_pos,
                              const double* ext_vel,
                              const double* ext_acc)
{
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
    movej_info.info[2].motion_unit_id = 0;
    movej_info.info[2].move_mode = ABS;
    movej_info.info[2].movej_info.end_pos[0] = ext_pos[0];
    movej_info.info[2].movej_info.j_vel = ext_vel[0];
    movej_info.info[2].movej_info.j_acc = ext_acc[0];
    movej_info.info[2].movej_info.blend_tol = 0;

    {
        std::lock_guard<std::mutex> lk(g_robot_mtx);
        ret = robot.multi_mov_with_ext(&movej_info);
    }
    std::cout << "组合运动结果: " << ret << std::endl;
}

// 仅外部轴0运动
void ext0_only_move(JAKAZuRobot &robot,
                    const double* ext_pos,
                    const double* ext_vel,
                    const double* ext_acc)
{
    movej_info.count = 1;

    movej_info.info[0].motion_unit_type = 1;
    movej_info.info[0].move_type = JOINT_MOVE;
    movej_info.info[0].motion_unit_id = 0;
    movej_info.info[0].move_mode = ABS;
    movej_info.info[0].movej_info.end_pos[0] = ext_pos[0];
    movej_info.info[0].movej_info.j_vel = ext_vel[0];
    movej_info.info[0].movej_info.j_acc = ext_acc[0];
    movej_info.info[0].movej_info.blend_tol = 0;

    {
        std::lock_guard<std::mutex> lk(g_robot_mtx);
        ret = robot.multi_mov_with_ext(&movej_info);
    }
    std::cout << "外部轴单独运动结果: " << ret << std::endl;
}

// 仅双臂运动
void dual_robot_only_move(JAKAZuRobot &robot,
                          const double* robot_pos_deg,
                          const double* robot_vel_deg,
                          const double* robot_acc_deg)
{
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

    {
        std::lock_guard<std::mutex> lk(g_robot_mtx);
        ret = robot.multi_mov_with_ext(&movej_info);
    }
    std::cout << "双臂单独运动结果: " << ret << std::endl;
}

int main(int argc, char **argv)
{
    std::signal(SIGINT, handle_sigint);

    JAKAZuRobot robot;

    std::string robot_ip = "10.5.5.100";
    std::string local_ip = "10.5.5.119";
    std::string output_file = std::string(GETDATA_OUTPUT_DIR) + "/joint_ext_log.txt";
    int sample_ms = 100;
    int ext_id = 0;

    if (argc > 1) robot_ip = argv[1];
    if (argc > 2) local_ip = argv[2];
    if (argc > 3) output_file = argv[3];
    if (argc > 4) sample_ms = std::max(1, std::atoi(argv[4]));
    if (argc > 5) ext_id = std::atoi(argv[5]);

    std::ofstream out(output_file.c_str(), std::ios::out | std::ios::trunc);
    if (!out.is_open()) {
        std::cerr << "无法打开输出文件: " << output_file << std::endl;
        return -1;
    }
    write_header(out);
    std::cout << "========== 四步顺序动作测试开始 ==========" << std::endl;

    // 1. 登录
    ret = robot.login_in(robot_ip.c_str());
    std::cout << "[1] 登录结果: " << ret << std::endl;
    if (ret != ERR_SUCC) return -2;

    ret = robot.edg_init(true, local_ip.c_str());
    std::cout << "[1.1] edge初始化结果: " << ret << std::endl;
    if (ret != ERR_SUCC) {
        robot.login_out();
        return -3;
    }

    ret = robot.set_torque_sensor_mode(1);
    if (ret != ERR_SUCC) {
        std::cout << "[1.2] set_torque_sensor_mode(1)失败，仍继续运动并记录关节/外轴数据" << std::endl;
    }

    // 2. 上电
    ret = robot.power_on();
    std::cout << "[2] 上电结果: " << ret << std::endl;
    if (ret != ERR_SUCC) {
        robot.login_out();
        return -4;
    }

    sleep_abortable_ms(1000);

    // 3. 双臂使能
    ret = robot.enable_robot();
    std::cout << "[3] 双臂使能结果: " << ret << std::endl;
    if (ret != ERR_SUCC) {
        robot.login_out();
        return -5;
    }

    sleep_abortable_ms(1000);

    // 4. 外部轴0使能
    ret = robot.enable_ext(0);
    std::cout << "[4] 外部轴0使能结果: " << ret << std::endl;
    if (ret != ERR_SUCC) {
        robot.login_out();
        return -6;
    }

    sleep_abortable_ms(500);

    std::thread sampler(sampler_loop, &robot, &out, ext_id, sample_ms);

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
    dual_robot_and_ext0_move(robot,
                             robot_pos_step1,
                             robot_vel,
                             robot_acc,
                             ext_pos_step1,
                             ext_vel,
                             ext_acc);
    g_phase.store(2);

    sleep_abortable_ms(3000);

    // =========================================================
    // 第二步：机械臂到某位置（你自己输入），外部轴保持400
    // =========================================================
    std::cout << "\n========== 第二步：机械臂到自定义位置 ==========" << std::endl;

    double robot_pos_step2[14] = {
        // 左臂 7 个关节角（单位：度）——你自己改
        24.418,-43.756 , -3.467, -17.341, -99.253, 55.264, 131.554,

        // 右臂 7 个关节角（单位：度）——你自己改
        -27.453, -41.173, 20.005, -13.424, -96.117, 58.410, 52.398
    };
    double ext_pos_step2[1] = {400};

    g_step.store(2);
    g_phase.store(1);
    dual_robot_and_ext0_move(robot,
                             robot_pos_step2,
                             robot_vel,
                             robot_acc,
                             ext_pos_step2,
                             ext_vel,
                             ext_acc);
    g_phase.store(2);

    sleep_abortable_ms(3000);

    // =========================================================
    // 第三步：外部轴到200，等1秒后机械臂到某位置（你自己输入）
    // =========================================================
    std::cout << "\n========== 第三步-A：外部轴到237，机械臂不动 ==========" << std::endl;

    g_step.store(3);
    g_phase.store(1);
    double ext_pos_step3a[1] = {237};
    ext0_only_move(robot, ext_pos_step3a, ext_vel, ext_acc);
    g_phase.store(2);

    sleep_abortable_ms(1000);

    std::cout << "\n========== 第三步-B：机械臂到自定义位置，外部轴保持200 ==========" << std::endl;

    double robot_pos_step3b[14] = {
        // 左臂 7 个关节角（单位：度）——你自己改
        24.233, -48.211, -3.467, -15.493, -99.214, 55.463, 131.551,

        // 右臂 7 个关节角（单位：度）——你自己改
        -27.372, -49.614, 20.004, -17.209, -96.009, 56.849, 52.397
    };

    g_phase.store(3);
    dual_robot_only_move(robot,
                         robot_pos_step3b,
                         robot_vel,
                         robot_acc);
    g_phase.store(4);

    sleep_abortable_ms(3000);

    // =========================================================
    // 第四步：外部轴升到400，机械臂不动
    // =========================================================
    std::cout << "\n========== 第四步：外部轴升到600，机械臂不动 ==========" << std::endl;

    g_step.store(4);
    g_phase.store(1);
    double ext_pos_step4[1] = {600};
    ext0_only_move(robot, ext_pos_step4, ext_vel, ext_acc);
    g_phase.store(2);

    sleep_abortable_ms(3000);

    g_step.store(999);
    g_phase.store(0);
    g_stop = 1;
    if (sampler.joinable()) {
        sampler.join();
    }

    std::cout << "\n========== 四步顺序动作测试结束 ==========" << std::endl;

    robot.login_out();
    out.close();
    std::cout << "日志已写入: " << output_file << std::endl;
    return 0;
}
*/#include <JAKAZuRobot.h>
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
#include <cstdlib>
#include <atomic>
#include <mutex>
#include <vector>
#include <cctype>

// 确保 JK_PI 和转换系数定义准确
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#define deg2rad(x) ((x) * M_PI / 180.0)
#define rad2deg(x) ((x) * 180.0 / M_PI) 

#ifndef GETDATA_OUTPUT_DIR
#define GETDATA_OUTPUT_DIR "."
#endif

errno_t ret;
MultiMovInfoList movej_info;
volatile std::sig_atomic_t g_stop = 0;
std::atomic<int> g_step(0);
std::atomic<int> g_phase(0);
std::mutex g_robot_mtx;

static const char* kGraspCandidateJsonPath =
    "/home/rx01268/jaka_ws/pose_estimation/known_object_pose/output/grasp_candidate.json";
static const char* kHandeyeYamlPath =
    "/home/rx01268/jaka_ws/KARGO_Bimanual/src/calib_result.yaml";
static const char* kHeadPoseYamlPath =
    "/home/rx01268/jaka_ws/KARGO_Bimanual/eyetohand_kargo04_head/poses.yaml";
static const char* kVisionGraspBaseOutputPath =
    "/home/rx01268/jaka_ws/pose_estimation/known_object_pose/output/grasp_base_latest.txt";

// calib_result.yaml 里 gripper_frame_name=head_ud：
// T_base_grasp = T_base_head_ud * T_head_ud_cam * T_cam_grasp。
// head_ud 的标定位姿来自 eyetohand_kargo04_head/poses.yaml，并按当前外部轴高度修正 z。
static const int kVisionReferenceArmId = 0;
static const int kVisionExtAxisId = 0;
static const double kHeadPoseReferenceExtMm = 597.982338;

static const double kWideApproachExtraMm = 80.0;

struct Matrix4
{
    double m[4][4];

    Matrix4()
    {
        for (int i = 0; i < 4; ++i) {
            for (int j = 0; j < 4; ++j) {
                m[i][j] = (i == j) ? 1.0 : 0.0;
            }
        }
    }
};

struct VisionGraspTargets
{
    CartesianPose left_grasp_cam{};
    CartesianPose right_grasp_cam{};
    CartesianPose left_pregrasp{};
    CartesianPose right_pregrasp{};
    CartesianPose left_grasp{};
    CartesianPose right_grasp{};
    bool valid = false;
};

void handle_sigint(int)
{
    g_stop = 1;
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

double now_epoch_sec()
{
    const auto now = std::chrono::system_clock::now();
    return std::chrono::duration_cast<std::chrono::duration<double>>(
               now.time_since_epoch())
        .count();
}

bool read_text_file(const std::string& path, std::string& content)
{
    std::ifstream in(path.c_str());
    if (!in.is_open()) {
        return false;
    }

    std::ostringstream ss;
    ss << in.rdbuf();
    content = ss.str();
    return true;
}

bool is_number_start(char c)
{
    return std::isdigit(static_cast<unsigned char>(c)) || c == '-' || c == '+' || c == '.';
}

bool extract_matrix_after_key(const std::string& text, const std::string& key, Matrix4& out)
{
    size_t key_pos = text.find(key);
    if (key_pos == std::string::npos) {
        return false;
    }

    size_t bracket_pos = text.find('[', key_pos);
    if (bracket_pos == std::string::npos) {
        return false;
    }

    std::vector<double> values;
    values.reserve(16);

    const char* begin = text.c_str();
    const char* p = begin + bracket_pos;
    while (*p != '\0' && values.size() < 16) {
        if (is_number_start(*p)) {
            char* end = nullptr;
            double value = std::strtod(p, &end);
            if (end != p) {
                values.push_back(value);
                p = end;
                continue;
            }
        }
        ++p;
    }

    if (values.size() < 16) {
        return false;
    }

    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
            out.m[i][j] = values[i * 4 + j];
        }
    }
    return true;
}

bool extract_double_after_key(const std::string& text, const std::string& key, double& out)
{
    size_t key_pos = text.find(key);
    if (key_pos == std::string::npos) {
        return false;
    }

    size_t colon_pos = text.find(':', key_pos);
    if (colon_pos == std::string::npos) {
        return false;
    }

    const char* p = text.c_str() + colon_pos + 1;
    while (*p != '\0' && std::isspace(static_cast<unsigned char>(*p))) {
        ++p;
    }

    char* end = nullptr;
    double value = std::strtod(p, &end);
    if (end == p) {
        return false;
    }

    out = value;
    return true;
}

bool extract_pose_after_key(const std::string& text, const std::string& key, CartesianPose& out)
{
    size_t key_pos = text.find(key);
    if (key_pos == std::string::npos) {
        return false;
    }

    size_t bracket_pos = text.find('[', key_pos);
    if (bracket_pos == std::string::npos) {
        return false;
    }

    std::vector<double> values;
    values.reserve(6);

    const char* begin = text.c_str();
    const char* p = begin + bracket_pos;
    while (*p != '\0' && values.size() < 6) {
        if (is_number_start(*p)) {
            char* end = nullptr;
            double value = std::strtod(p, &end);
            if (end != p) {
                values.push_back(value);
                p = end;
                continue;
            }
        }
        ++p;
    }

    if (values.size() < 6) {
        return false;
    }

    out.tran.x = values[0];
    out.tran.y = values[1];
    out.tran.z = values[2];
    out.rpy.rx = values[3];
    out.rpy.ry = values[4];
    out.rpy.rz = values[5];
    return true;
}

bool extract_matrix_after_key_from(const std::string& text,
                                   const std::string& key,
                                   size_t start_pos,
                                   Matrix4& out)
{
    size_t key_pos = text.find(key, start_pos);
    if (key_pos == std::string::npos) {
        return false;
    }

    size_t bracket_pos = text.find('[', key_pos);
    if (bracket_pos == std::string::npos) {
        return false;
    }

    std::vector<double> values;
    values.reserve(16);

    const char* begin = text.c_str();
    const char* p = begin + bracket_pos;
    while (*p != '\0' && values.size() < 16) {
        if (is_number_start(*p)) {
            char* end = nullptr;
            double value = std::strtod(p, &end);
            if (end != p) {
                values.push_back(value);
                p = end;
                continue;
            }
        }
        ++p;
    }

    if (values.size() < 16) {
        return false;
    }

    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
            out.m[i][j] = values[i * 4 + j];
        }
    }
    return true;
}

bool read_grasp_candidate_timestamp(double& timestamp_sec)
{
    std::string text;
    if (!read_text_file(kGraspCandidateJsonPath, text)) {
        return false;
    }
    return extract_double_after_key(text, "\"timestamp\"", timestamp_sec);
}

bool wait_for_fresh_grasp_candidate(double min_timestamp_sec, int timeout_ms)
{
    const auto start = std::chrono::steady_clock::now();
    while (!g_stop) {
        double timestamp_sec = 0.0;
        if (read_grasp_candidate_timestamp(timestamp_sec) &&
            timestamp_sec >= min_timestamp_sec) {
            std::cout << "[视觉] 已拿到新的抓取数据，timestamp="
                      << timestamp_sec << std::endl;
            return true;
        }

        const auto now = std::chrono::steady_clock::now();
        const int elapsed_ms = static_cast<int>(
            std::chrono::duration_cast<std::chrono::milliseconds>(now - start).count());
        if (elapsed_ms >= timeout_ms) {
            std::cerr << "[视觉] 等待新的 grasp_candidate.json 超时" << std::endl;
            return false;
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    return false;
}

void convert_translation_to_mm_if_needed(Matrix4& transform)
{
    double max_abs_translation = 0.0;
    for (int i = 0; i < 3; ++i) {
        max_abs_translation = std::max(max_abs_translation, std::abs(transform.m[i][3]));
    }

    if (max_abs_translation < 10.0) {
        for (int i = 0; i < 3; ++i) {
            transform.m[i][3] *= 1000.0;
        }
    }
}

bool load_pose_latest_matrix(const std::string& path, Matrix4& t_cam_obj_mm)
{
    std::string text;
    if (!read_text_file(path, text)) {
        std::cerr << "[视觉] 无法打开 6D 位姿文件: " << path << std::endl;
        return false;
    }

    if (extract_matrix_after_key(text, "\"T_ob_in_cam_mm\"", t_cam_obj_mm) ||
        extract_matrix_after_key(text, "\"T_cam_obj_mm\"", t_cam_obj_mm)) {
        return true;
    }

    if (extract_matrix_after_key(text, "\"T_ob_in_cam_m\"", t_cam_obj_mm) ||
        extract_matrix_after_key(text, "\"T_cam_obj_m\"", t_cam_obj_mm) ||
        extract_matrix_after_key(text, "\"T_cam_obj\"", t_cam_obj_mm)) {
        convert_translation_to_mm_if_needed(t_cam_obj_mm);
        return true;
    }

    std::cerr << "[视觉] pose_latest.json 中没有找到 T_ob_in_cam_mm/T_ob_in_cam_m 矩阵" << std::endl;
    return false;
}

bool extract_grasp_matrix(const std::string& text, const std::string& object_key, Matrix4& out)
{
    size_t object_pos = text.find(object_key);
    if (object_pos == std::string::npos) {
        return false;
    }

    size_t colon_pos = text.find(':', object_pos);
    if (colon_pos == std::string::npos) {
        return false;
    }

    size_t value_pos = colon_pos + 1;
    while (value_pos < text.size() &&
           std::isspace(static_cast<unsigned char>(text[value_pos]))) {
        ++value_pos;
    }

    if (value_pos >= text.size() || text[value_pos] != '{') {
        return false;
    }

    return extract_matrix_after_key_from(text, "\"T_grasp_in_cam_m\"", value_pos, out);
}

bool load_grasp_candidate_matrices(const std::string& path,
                                   Matrix4& left_grasp_cam_mm,
                                   Matrix4& right_grasp_cam_mm,
                                   bool verbose = true)
{
    std::string text;
    if (!read_text_file(path, text)) {
        std::cerr << "[视觉] 无法打开抓取点文件: " << path << std::endl;
        return false;
    }

    bool used_left_avg = extract_grasp_matrix(text, "\"grasp_left_avg\"", left_grasp_cam_mm);
    if (!used_left_avg &&
        !extract_grasp_matrix(text, "\"grasp_left\"", left_grasp_cam_mm)) {
        std::cerr << "[视觉] grasp_candidate.json 中没有找到 grasp_left.T_grasp_in_cam_m" << std::endl;
        return false;
    }

    bool used_right_avg = extract_grasp_matrix(text, "\"grasp_right_avg\"", right_grasp_cam_mm);
    if (!used_right_avg &&
        !extract_grasp_matrix(text, "\"grasp_right\"", right_grasp_cam_mm)) {
        std::cerr << "[视觉] grasp_candidate.json 中没有找到 grasp_right.T_grasp_in_cam_m" << std::endl;
        return false;
    }

    convert_translation_to_mm_if_needed(left_grasp_cam_mm);
    convert_translation_to_mm_if_needed(right_grasp_cam_mm);

    if (verbose) {
        std::cout << "[视觉] 抓取点来源: "
                  << (used_left_avg ? "left_avg" : "left_raw")
                  << ", "
                  << (used_right_avg ? "right_avg" : "right_raw")
                  << std::endl;
    }
    return true;
}

bool load_handeye_matrix(const std::string& path, Matrix4& t_gripper_cam_mm)
{
    std::string text;
    if (!read_text_file(path, text)) {
        std::cerr << "[视觉] 无法打开手眼标定文件: " << path << std::endl;
        return false;
    }

    if (!extract_matrix_after_key(text, "T_gripper_cam", t_gripper_cam_mm)) {
        std::cerr << "[视觉] calib_result.yaml 中没有找到 T_gripper_cam 矩阵" << std::endl;
        return false;
    }

    convert_translation_to_mm_if_needed(t_gripper_cam_mm);
    return true;
}

Matrix4 multiply_matrix(const Matrix4& a, const Matrix4& b)
{
    Matrix4 c;
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
            c.m[i][j] = 0.0;
            for (int k = 0; k < 4; ++k) {
                c.m[i][j] += a.m[i][k] * b.m[k][j];
            }
        }
    }
    return c;
}

Matrix4 pose_to_matrix(const CartesianPose& pose)
{
    Matrix4 out;
    double cx = std::cos(pose.rpy.rx);
    double sx = std::sin(pose.rpy.rx);
    double cy = std::cos(pose.rpy.ry);
    double sy = std::sin(pose.rpy.ry);
    double cz = std::cos(pose.rpy.rz);
    double sz = std::sin(pose.rpy.rz);

    out.m[0][0] = cz * cy;
    out.m[0][1] = cz * sy * sx - sz * cx;
    out.m[0][2] = cz * sy * cx + sz * sx;
    out.m[0][3] = pose.tran.x;

    out.m[1][0] = sz * cy;
    out.m[1][1] = sz * sy * sx + cz * cx;
    out.m[1][2] = sz * sy * cx - cz * sx;
    out.m[1][3] = pose.tran.y;

    out.m[2][0] = -sy;
    out.m[2][1] = cy * sx;
    out.m[2][2] = cy * cx;
    out.m[2][3] = pose.tran.z;

    out.m[3][0] = 0.0;
    out.m[3][1] = 0.0;
    out.m[3][2] = 0.0;
    out.m[3][3] = 1.0;
    return out;
}

CartesianPose matrix_to_pose(const Matrix4& matrix)
{
    CartesianPose pose{};
    pose.tran.x = matrix.m[0][3];
    pose.tran.y = matrix.m[1][3];
    pose.tran.z = matrix.m[2][3];

    pose.rpy.ry = std::asin(-matrix.m[2][0]);
    if (std::abs(std::cos(pose.rpy.ry)) > 1e-6) {
        pose.rpy.rx = std::atan2(matrix.m[2][1], matrix.m[2][2]);
        pose.rpy.rz = std::atan2(matrix.m[1][0], matrix.m[0][0]);
    } else {
        pose.rpy.rx = 0.0;
        pose.rpy.rz = std::atan2(-matrix.m[0][1], matrix.m[1][1]);
    }

    return pose;
}

CartesianPose make_pose_deg(double x, double y, double z, double rx_deg, double ry_deg, double rz_deg)
{
    CartesianPose pose{};
    pose.tran.x = x;
    pose.tran.y = y;
    pose.tran.z = z;
    pose.rpy.rx = deg2rad(rx_deg);
    pose.rpy.ry = deg2rad(ry_deg);
    pose.rpy.rz = deg2rad(rz_deg);
    return pose;
}

void print_pose(const std::string& label, const CartesianPose& pose)
{
    std::cout << label
              << " x=" << pose.tran.x
              << ", y=" << pose.tran.y
              << ", z=" << pose.tran.z
              << ", rx=" << pose.rpy.rx
              << ", ry=" << pose.rpy.ry
              << ", rz=" << pose.rpy.rz
              << std::endl;
}

void write_pose_line(std::ofstream& out, const std::string& label, const CartesianPose& pose)
{
    out << label
        << ": x=" << pose.tran.x
        << ", y=" << pose.tran.y
        << ", z=" << pose.tran.z
        << ", rx=" << pose.rpy.rx
        << ", ry=" << pose.rpy.ry
        << ", rz=" << pose.rpy.rz
        << "\n";
}

bool load_head_ud_reference_pose(CartesianPose& head_pose, double& reference_ext_mm)
{
    std::string text;
    if (!read_text_file(kHeadPoseYamlPath, text)) {
        std::cerr << "[视觉] 无法打开 head_ud 位姿文件: " << kHeadPoseYamlPath << std::endl;
        return false;
    }

    if (!extract_pose_after_key(text, "\"head_ud\"", head_pose)) {
        std::cerr << "[视觉] head_ud 位姿文件中没有找到 head_ud" << std::endl;
        return false;
    }

    reference_ext_mm = kHeadPoseReferenceExtMm;
    CartesianPose lift_pose{};
    if (extract_pose_after_key(text, "\"lift\"", lift_pose)) {
        reference_ext_mm = lift_pose.tran.z;
    }
    return true;
}

bool read_ext_axis_position(JAKAZuRobot& robot, double& ext_pos_mm)
{
    ExtAxisStatusList ext_status{};
    errno_t ext_ret = -1;
    {
        std::lock_guard<std::mutex> lk(g_robot_mtx);
        robot.edg_recv();
        ext_ret = robot.get_ext_status(&ext_status, kVisionExtAxisId);
    }

    if (ext_ret != 0 || ext_status.count <= 0) {
        std::cerr << "[视觉] 获取外部轴" << kVisionExtAxisId
                  << "位置失败，错误码: " << ext_ret << std::endl;
        return false;
    }

    ext_pos_mm = ext_status.status[0].pos_fdb;
    return true;
}

bool get_vision_reference_pose(JAKAZuRobot& robot, CartesianPose& ref_pose, bool verbose = true)
{
    double reference_ext_mm = kHeadPoseReferenceExtMm;
    if (load_head_ud_reference_pose(ref_pose, reference_ext_mm)) {
        double current_ext_mm = 0.0;
        if (read_ext_axis_position(robot, current_ext_mm)) {
            ref_pose.tran.z += current_ext_mm - reference_ext_mm;
            if (verbose) {
                std::cout << "[视觉] 使用 head_ud 标定位姿，并按外部轴补偿 z: calib_ext="
                          << reference_ext_mm << ", current_ext=" << current_ext_mm << std::endl;
            }
        } else {
            if (verbose) {
                std::cerr << "[视觉] 未拿到外部轴反馈，先使用未补偿的 head_ud 标定位姿" << std::endl;
            }
        }
        return true;
    }

    JointValue ref_joint{};
    errno_t stat_ret = -1;
    errno_t fk_ret = -1;
    {
        std::lock_guard<std::mutex> lk(g_robot_mtx);
        robot.edg_recv();
        stat_ret = robot.edg_get_stat(kVisionReferenceArmId, &ref_joint, nullptr);
        if (stat_ret == 0) {
            fk_ret = robot.kine_forward(kVisionReferenceArmId, &ref_joint, &ref_pose);
        }
    }

    if (stat_ret != 0) {
        std::cerr << "[视觉] 获取备用参考 arm " << kVisionReferenceArmId
                  << " 当前关节失败，错误码: " << stat_ret << std::endl;
        return false;
    }
    if (fk_ret != 0) {
        std::cerr << "[视觉] 备用参考 arm " << kVisionReferenceArmId
                  << " kine_forward 失败，错误码: " << fk_ret << std::endl;
        return false;
    }

    if (verbose) {
        std::cerr << "[视觉] 警告：未能读取 head_ud 标定位姿，临时使用 arm "
                  << kVisionReferenceArmId << " 当前 FK 作为参考" << std::endl;
    }
    return true;
}

bool compute_visual_grasp_targets(JAKAZuRobot& robot,
                                  VisionGraspTargets& targets,
                                  bool used_fresh_candidate,
                                  bool verbose = true);

void save_visual_grasp_pose_debug(const VisionGraspTargets& targets,
                                  const CartesianPose& reference_pose,
                                  double candidate_timestamp_sec,
                                  bool used_fresh_candidate)
{
    std::ofstream out(kVisionGraspBaseOutputPath, std::ios::out | std::ios::trunc);
    if (!out.is_open()) {
        std::cerr << "[视觉] 无法写入抓取位姿调试文件: "
                  << kVisionGraspBaseOutputPath << std::endl;
        return;
    }

    out << "source_json: " << kGraspCandidateJsonPath << "\n";
    out << "handeye_yaml: " << kHandeyeYamlPath << "\n";
    out << "head_pose_yaml: " << kHeadPoseYamlPath << "\n";
    out << "candidate_timestamp: " << candidate_timestamp_sec << "\n";
    out << "used_fresh_candidate: " << (used_fresh_candidate ? 1 : 0) << "\n";
    write_pose_line(out, "reference_head_ud_in_base_mm_rad", reference_pose);
    write_pose_line(out, "left_grasp_in_camera_mm_rad", targets.left_grasp_cam);
    write_pose_line(out, "right_grasp_in_camera_mm_rad", targets.right_grasp_cam);
    write_pose_line(out, "left_wide_in_base_mm_rad", targets.left_pregrasp);
    write_pose_line(out, "right_wide_in_base_mm_rad", targets.right_pregrasp);
    write_pose_line(out, "left_grasp_in_base_mm_rad", targets.left_grasp);
    write_pose_line(out, "right_grasp_in_base_mm_rad", targets.right_grasp);
}

bool acquire_visual_grasp_targets(JAKAZuRobot& robot,
                                  VisionGraspTargets& vision_targets,
                                  int timeout_ms)
{
    const double vision_min_timestamp_sec = now_epoch_sec();
    bool used_fresh_candidate = wait_for_fresh_grasp_candidate(vision_min_timestamp_sec, timeout_ms);
    bool has_candidate_file = used_fresh_candidate;
    if (!used_fresh_candidate) {
        double latest_timestamp_sec = 0.0;
        if (read_grasp_candidate_timestamp(latest_timestamp_sec)) {
            has_candidate_file = true;
            std::cerr << "[视觉] 没等到新文件，先使用现有 grasp_candidate.json，timestamp="
                      << latest_timestamp_sec << std::endl;
        }
    }

    if (!has_candidate_file) {
        std::cerr << "[视觉] 没有可用的 grasp_candidate.json" << std::endl;
        return false;
    }

    if (!compute_visual_grasp_targets(robot, vision_targets, used_fresh_candidate)) {
        std::cerr << "[视觉] 抓取点读取或坐标转换失败" << std::endl;
        return false;
    }

    std::cout << "[视觉] 已锁定左右抓取目标；第三步只走宽位姿，第四步才执行目标抓取位" << std::endl;
    return true;
}

bool pose_in_workspace(const CartesianPose& pose)
{
    return std::abs(pose.tran.x) <= 1500.0 &&
           std::abs(pose.tran.y) <= 1500.0 &&
           pose.tran.z >= 0.0 &&
           pose.tran.z <= 1500.0;
}

void make_wide_approach_targets(VisionGraspTargets& targets)
{
    targets.left_pregrasp = targets.left_grasp;
    targets.right_pregrasp = targets.right_grasp;

    double dx = targets.left_grasp.tran.x - targets.right_grasp.tran.x;
    double dy = targets.left_grasp.tran.y - targets.right_grasp.tran.y;
    double norm = std::sqrt(dx * dx + dy * dy);

    if (norm < 1e-6) {
        dx = 0.0;
        dy = 1.0;
        norm = 1.0;
    }

    const double ux = dx / norm;
    const double uy = dy / norm;

    targets.left_pregrasp.tran.x += ux * kWideApproachExtraMm;
    targets.left_pregrasp.tran.y += uy * kWideApproachExtraMm;
    targets.right_pregrasp.tran.x -= ux * kWideApproachExtraMm;
    targets.right_pregrasp.tran.y -= uy * kWideApproachExtraMm;
}

bool compute_visual_grasp_targets(JAKAZuRobot& robot,
                                  VisionGraspTargets& targets,
                                  bool used_fresh_candidate,
                                  bool verbose)
{
    Matrix4 left_grasp_cam_mm;
    Matrix4 right_grasp_cam_mm;
    Matrix4 t_gripper_cam_mm;
    double candidate_timestamp_sec = 0.0;

    if (!load_grasp_candidate_matrices(kGraspCandidateJsonPath, left_grasp_cam_mm, right_grasp_cam_mm, verbose) ||
        !load_handeye_matrix(kHandeyeYamlPath, t_gripper_cam_mm)) {
        return false;
    }
    read_grasp_candidate_timestamp(candidate_timestamp_sec);

    targets.left_grasp_cam = matrix_to_pose(left_grasp_cam_mm);
    targets.right_grasp_cam = matrix_to_pose(right_grasp_cam_mm);

    CartesianPose ref_pose{};
    if (!get_vision_reference_pose(robot, ref_pose, verbose)) {
        return false;
    }

    Matrix4 t_base_head_ud = pose_to_matrix(ref_pose);
    Matrix4 t_base_cam = multiply_matrix(t_base_head_ud, t_gripper_cam_mm);
    Matrix4 t_base_left_grasp = multiply_matrix(t_base_cam, left_grasp_cam_mm);
    Matrix4 t_base_right_grasp = multiply_matrix(t_base_cam, right_grasp_cam_mm);

    targets.left_grasp = matrix_to_pose(t_base_left_grasp);
    targets.right_grasp = matrix_to_pose(t_base_right_grasp);
    make_wide_approach_targets(targets);

    if (verbose) {
        std::cout << "\n========== Vision Grasp Debug ==========" << std::endl;
        std::cout << "[视觉] grasp json: " << kGraspCandidateJsonPath << std::endl;
        std::cout << "[视觉] handeye yaml: " << kHandeyeYamlPath << std::endl;
        std::cout << "[视觉] head pose yaml: " << kHeadPoseYamlPath << std::endl;
        std::cout << "[视觉] candidate timestamp: " << candidate_timestamp_sec
                  << ", fresh=" << (used_fresh_candidate ? 1 : 0) << std::endl;
        print_pose("[视觉] reference head_ud in base(mm/rad):", ref_pose);
        print_pose("[视觉] left grasp in camera(mm/rad):", targets.left_grasp_cam);
        print_pose("[视觉] right grasp in camera(mm/rad):", targets.right_grasp_cam);
    }

    if (!pose_in_workspace(targets.left_pregrasp) ||
        !pose_in_workspace(targets.right_pregrasp) ||
        !pose_in_workspace(targets.left_grasp) ||
        !pose_in_workspace(targets.right_grasp)) {
        if (verbose) {
            print_pose("[视觉] left grasp in base(mm/rad, out of workspace):", targets.left_grasp);
            print_pose("[视觉] right grasp in base(mm/rad, out of workspace):", targets.right_grasp);
        }
        save_visual_grasp_pose_debug(targets, ref_pose, candidate_timestamp_sec, used_fresh_candidate);
        if (verbose) {
            std::cerr << "[视觉] 转到基坐标后的抓取点超出工作空间，保留原硬编码点位" << std::endl;
        }
        return false;
    }

    targets.valid = true;
    if (verbose) {
        print_pose("[视觉] left wide in base(mm/rad):", targets.left_pregrasp);
        print_pose("[视觉] right wide in base(mm/rad):", targets.right_pregrasp);
        print_pose("[视觉] left grasp in base(mm/rad):", targets.left_grasp);
        print_pose("[视觉] right grasp in base(mm/rad):", targets.right_grasp);
    }
    save_visual_grasp_pose_debug(targets, ref_pose, candidate_timestamp_sec, used_fresh_candidate);
    if (verbose) {
        std::cout << "[视觉] 左右抓取点位姿已写入: " << kVisionGraspBaseOutputPath << std::endl;
    }
    return true;
}

// =========================================================================
// 核心修正：按照 Demo 逻辑修改逆解封装
// =========================================================================
bool get_joints_from_cartesian(
    JAKAZuRobot &robot,
    int arm_id,
    const CartesianPose &target_pose,
    double* out_joints_deg)
{
    JointValue start_j{};
    JointValue result_j{};
    CartesianPose seed_pose{};

    // 按你给的安全初始点作为 IK 初值，单位：度
    double left_seed_deg[7] = {
        -25, -5, 0, -40, 100, -60, 15
    };

    double right_seed_deg[7] = {
        25, -10, 0, -40, -100, 36, 0
    };

    const double* seed_deg = nullptr;

    if (arm_id == 0) {
        seed_deg = left_seed_deg;
    } else {
        seed_deg = right_seed_deg;
    }

    for (int i = 0; i < 7; ++i) {
        start_j.jVal[i] = deg2rad(seed_deg[i]);
    }

    // 先正解一下初始点，和 SDK 示例保持一致，方便确认初值是否合理
    errno_t fk_ret = robot.kine_forward(arm_id, &start_j, &seed_pose);
    if (fk_ret != 0) {
        std::cerr << "臂 " << arm_id << " kine_forward 失败，错误码: " << fk_ret << std::endl;
        return false;
    }

    std::cout << "\n========== IK Debug: arm " << arm_id << " ==========" << std::endl;

    std::cout << "seed joint deg: ";
    for (int i = 0; i < 7; ++i) {
        std::cout << seed_deg[i] << " ";
    }
    std::cout << std::endl;

    std::cout << "seed pose: "
              << "x=" << seed_pose.tran.x
              << ", y=" << seed_pose.tran.y
              << ", z=" << seed_pose.tran.z
              << ", rx=" << seed_pose.rpy.rx
              << ", ry=" << seed_pose.rpy.ry
              << ", rz=" << seed_pose.rpy.rz
              << std::endl;

    std::cout << "target pose: "
              << "x=" << target_pose.tran.x
              << ", y=" << target_pose.tran.y
              << ", z=" << target_pose.tran.z
              << ", rx=" << target_pose.rpy.rx
              << ", ry=" << target_pose.rpy.ry
              << ", rz=" << target_pose.rpy.rz
              << std::endl;

    // 按 SDK 示例：kine_inverse(arm_id, 初始关节角, 目标位姿, 输出关节角)
    errno_t inv_ret = robot.kine_inverse(
        arm_id,
        &start_j,
        &target_pose,
        &result_j
    );

    if (inv_ret != 0) {
        std::cerr << "臂 " << arm_id << " kine_inverse 失败，错误码: " << inv_ret << std::endl;
        return false;
    }

    CartesianPose check_pose{};
    errno_t check_ret = robot.kine_forward(arm_id, &result_j, &check_pose);
    if (check_ret == 0) {
        std::cout << "check pose after IK: "
                  << "x=" << check_pose.tran.x
                  << ", y=" << check_pose.tran.y
                  << ", z=" << check_pose.tran.z
                  << ", rx=" << check_pose.rpy.rx
                  << ", ry=" << check_pose.rpy.ry
                  << ", rz=" << check_pose.rpy.rz
                  << std::endl;
    }

    std::cout << "IK result joint deg: ";
    for (int i = 0; i < 7; ++i) {
        out_joints_deg[i] = rad2deg(result_j.jVal[i]);
        std::cout << out_joints_deg[i] << " ";
    }
    std::cout << std::endl;

    return true;
}
// =========================================================================

void write_header(std::ofstream &out)
{
    out << "# timestamp,epoch_ms,step,phase,left_j1,left_j2,left_j3,left_j4,left_j5,left_j6,left_j7,"
           "right_j1,right_j2,right_j3,right_j4,right_j5,right_j6,right_j7,"
           "left_ft_fx,left_ft_fy,left_ft_fz,left_ft_tx,left_ft_ty,left_ft_tz,"
           "right_ft_fx,right_ft_fy,right_ft_fz,right_ft_tx,right_ft_ty,right_ft_tz,"
           "left_jt1,left_jt2,left_jt3,left_jt4,left_jt5,left_jt6,left_jt7,"
           "right_jt1,right_jt2,right_jt3,right_jt4,right_jt5,right_jt6,right_jt7,"
           "ext_count,ext0_enabled,ext0_inpos,ext0_on_limit,ext0_pos_cmd,ext0_pos_fdb"
        << std::endl;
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

    out << now_string() << "," << now_epoch_ms()
        << "," << g_step.load()
        << "," << g_phase.load();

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

    out << std::endl;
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
        if (sample_count % 10 == 0) {
            std::cout << "已采样 " << sample_count << " 条" << "\r" << std::flush;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(sample_ms));
    }
    std::cout << std::endl;
    std::cout << "采样线程结束, 共 " << sample_count << " 条" << std::endl;
}

void dual_robot_and_ext0_move(JAKAZuRobot &robot, const double* robot_pos_deg, const double* robot_vel_deg, const double* robot_acc_deg, const double* ext_pos, const double* ext_vel, const double* ext_acc) {
    movej_info.count = 3;
    movej_info.info[0].motion_unit_type = 0; movej_info.info[0].move_type = JOINT_MOVE; movej_info.info[0].motion_unit_id = 0; movej_info.info[0].move_mode = ABS;
    for (int i = 0; i < 7; ++i) movej_info.info[0].movej_info.end_pos[i] = deg2rad(robot_pos_deg[i]);
    movej_info.info[0].movej_info.j_vel = deg2rad(robot_vel_deg[0]); movej_info.info[0].movej_info.j_acc = deg2rad(robot_acc_deg[0]); movej_info.info[0].movej_info.blend_tol = 0;

    movej_info.info[1].motion_unit_type = 0; movej_info.info[1].move_type = JOINT_MOVE; movej_info.info[1].motion_unit_id = 1; movej_info.info[1].move_mode = ABS;
    for (int i = 0; i < 7; ++i) movej_info.info[1].movej_info.end_pos[i] = deg2rad(robot_pos_deg[7 + i]);
    movej_info.info[1].movej_info.j_vel = deg2rad(robot_vel_deg[1]); movej_info.info[1].movej_info.j_acc = deg2rad(robot_acc_deg[1]); movej_info.info[1].movej_info.blend_tol = 0;

    movej_info.info[2].motion_unit_type = 1; movej_info.info[2].move_type = JOINT_MOVE; movej_info.info[2].motion_unit_id = 0; movej_info.info[2].move_mode = ABS;
    movej_info.info[2].movej_info.end_pos[0] = ext_pos[0]; movej_info.info[2].movej_info.j_vel = ext_vel[0]; movej_info.info[2].movej_info.j_acc = ext_acc[0]; movej_info.info[2].movej_info.blend_tol = 0;

    { std::lock_guard<std::mutex> lk(g_robot_mtx); ret = robot.multi_mov_with_ext(&movej_info); }
    std::cout << "组合运动结果: " << ret << std::endl;
}

void ext0_only_move(JAKAZuRobot &robot, const double* ext_pos, const double* ext_vel, const double* ext_acc) {
    movej_info.count = 1;
    movej_info.info[0].motion_unit_type = 1; movej_info.info[0].move_type = JOINT_MOVE; movej_info.info[0].motion_unit_id = 0; movej_info.info[0].move_mode = ABS;
    movej_info.info[0].movej_info.end_pos[0] = ext_pos[0]; movej_info.info[0].movej_info.j_vel = ext_vel[0]; movej_info.info[0].movej_info.j_acc = ext_acc[0]; movej_info.info[0].movej_info.blend_tol = 0;
    { std::lock_guard<std::mutex> lk(g_robot_mtx); ret = robot.multi_mov_with_ext(&movej_info); }
    std::cout << "外部轴单独运动结果: " << ret << std::endl;
}

void dual_robot_only_move(JAKAZuRobot &robot, const double* robot_pos_deg, const double* robot_vel_deg, const double* robot_acc_deg) {
    movej_info.count = 2;
    movej_info.info[0].motion_unit_type = 0; movej_info.info[0].move_type = JOINT_MOVE; movej_info.info[0].motion_unit_id = 0; movej_info.info[0].move_mode = ABS;
    for (int i = 0; i < 7; ++i) movej_info.info[0].movej_info.end_pos[i] = deg2rad(robot_pos_deg[i]);
    movej_info.info[0].movej_info.j_vel = deg2rad(robot_vel_deg[0]); movej_info.info[0].movej_info.j_acc = deg2rad(robot_acc_deg[0]); movej_info.info[0].movej_info.blend_tol = 0;

    movej_info.info[1].motion_unit_type = 0; movej_info.info[1].move_type = JOINT_MOVE; movej_info.info[1].motion_unit_id = 1; movej_info.info[1].move_mode = ABS;
    for (int i = 0; i < 7; ++i) movej_info.info[1].movej_info.end_pos[i] = deg2rad(robot_pos_deg[7 + i]);
    movej_info.info[1].movej_info.j_vel = deg2rad(robot_vel_deg[1]); movej_info.info[1].movej_info.j_acc = deg2rad(robot_acc_deg[1]); movej_info.info[1].movej_info.blend_tol = 0;

    { std::lock_guard<std::mutex> lk(g_robot_mtx); ret = robot.multi_mov_with_ext(&movej_info); }
    std::cout << "双臂单独运动结果: " << ret << std::endl;
}

int main(int argc, char **argv)
{
    std::signal(SIGINT, handle_sigint);

    JAKAZuRobot robot;

    std::string robot_ip = "10.5.5.100";
    std::string local_ip = "10.5.5.119";
    std::string output_file = std::string(GETDATA_OUTPUT_DIR) + "/joint_ext_log.txt";
    int sample_ms = 100;
    int ext_id = 0;

    if (argc > 1) robot_ip = argv[1];
    if (argc > 2) local_ip = argv[2];
    if (argc > 3) output_file = argv[3];
    if (argc > 4) sample_ms = std::max(1, std::atoi(argv[4]));
    if (argc > 5) ext_id = std::atoi(argv[5]);

    std::ofstream out(output_file.c_str(), std::ios::out | std::ios::trunc);
    if (!out.is_open()) {
        std::cerr << "无法打开输出文件: " << output_file << std::endl;
        return -1;
    }
    write_header(out);
    std::cout << "========== 四步顺序动作测试开始 (笛卡尔位姿控制版) ==========" << std::endl;

    ret = robot.login_in(robot_ip.c_str());
    std::cout << "[1] 登录结果: " << ret << std::endl;
    if (ret != ERR_SUCC) return -2;

    ret = robot.edg_init(true, local_ip.c_str());
    std::cout << "[1.1] edge初始化结果: " << ret << std::endl;
    if (ret != ERR_SUCC) {
        robot.login_out();
        return -3;
    }

    ret = robot.set_torque_sensor_mode(1);
    if (ret != ERR_SUCC) {
        std::cout << "[1.2] set_torque_sensor_mode(1)失败，仍继续运动并记录关节/外轴数据" << std::endl;
    }

    ret = robot.power_on();
    std::cout << "[2] 上电结果: " << ret << std::endl;
    if (ret != ERR_SUCC) {
        robot.login_out();
        return -4;
    }

    sleep_abortable_ms(1000);

    ret = robot.enable_robot();
    std::cout << "[3] 双臂使能结果: " << ret << std::endl;
    if (ret != ERR_SUCC) {
        robot.login_out();
        return -5;
    }

    sleep_abortable_ms(1000);

    ret = robot.enable_ext(0);
    std::cout << "[4] 外部轴0使能结果: " << ret << std::endl;
    if (ret != ERR_SUCC) {
        robot.login_out();
        return -6;
    }

    sleep_abortable_ms(500);

    std::thread sampler(sampler_loop, &robot, &out, ext_id, sample_ms);

    double robot_vel[2] = {20, 20};
    double robot_acc[2] = {20, 20};
    double ext_vel[1]   = {20};
    double ext_acc[1]   = {20};

    // 第一步：到安全初始关节角
    std::cout << "\n========== 第一步：外部轴到400，机械臂到安全初始位 ==========" << std::endl;
    double robot_pos_step1[14] = {
        // 左臂，单位：度
        -25, -5, 0, -40, 100, -60, 15,

        // 右臂，单位：度
        25, -10, 0, -40, -100, 36, 0
    };
    double ext_pos_step1[1] = {400};
    g_step.store(1);
    g_phase.store(1);
    dual_robot_and_ext0_move(robot, robot_pos_step1, robot_vel, robot_acc, ext_pos_step1, ext_vel, ext_acc);
    g_phase.store(2);
    sleep_abortable_ms(3000);

    // 视觉目标一开始就读取并锁定；后面第三步只走宽位姿，第四步才执行抓取目标点。
    std::mutex vision_latest_mtx;
    VisionGraspTargets latest_vision_targets{};
    bool have_latest_vision_targets = false;
    double latest_vision_timestamp_sec = 0.0;
    std::atomic<int> vision_update_count(0);

    std::cout << "\n========== 视觉读取：提前锁定左右抓取点 ==========" << std::endl;
    VisionGraspTargets initial_vision_targets{};
    if (acquire_visual_grasp_targets(robot, initial_vision_targets, 10000)) {
        double initial_timestamp_sec = 0.0;
        read_grasp_candidate_timestamp(initial_timestamp_sec);
        {
            std::lock_guard<std::mutex> lk(vision_latest_mtx);
            latest_vision_targets = initial_vision_targets;
            have_latest_vision_targets = true;
            latest_vision_timestamp_sec = initial_timestamp_sec;
        }
        vision_update_count.store(1);
    } else {
        std::cerr << "[视觉] 开始阶段没有拿到可用检测数据，后续第三步使用原固定宽位姿，第四步跳过目标抓取" << std::endl;
    }

    std::thread vision_thread([&]() {
        double last_seen_timestamp_sec = latest_vision_timestamp_sec;
        while (!g_stop) {
            double timestamp_sec = 0.0;
            if (read_grasp_candidate_timestamp(timestamp_sec) &&
                (last_seen_timestamp_sec <= 0.0 ||
                 timestamp_sec > last_seen_timestamp_sec + 1e-6)) {
                VisionGraspTargets updated_targets{};
                if (compute_visual_grasp_targets(robot, updated_targets, true, false)) {
                    {
                        std::lock_guard<std::mutex> lk(vision_latest_mtx);
                        latest_vision_targets = updated_targets;
                        have_latest_vision_targets = true;
                        latest_vision_timestamp_sec = timestamp_sec;
                    }

                    const int count = ++vision_update_count;
                    std::cout << "[视觉] 持续更新第 " << count
                              << " 帧，timestamp=" << timestamp_sec
                              << ", left_base=(" << updated_targets.left_grasp.tran.x
                              << ", " << updated_targets.left_grasp.tran.y
                              << ", " << updated_targets.left_grasp.tran.z
                              << "), right_base=(" << updated_targets.right_grasp.tran.x
                              << ", " << updated_targets.right_grasp.tran.y
                              << ", " << updated_targets.right_grasp.tran.z
                              << ")" << std::endl;
                }
                last_seen_timestamp_sec = timestamp_sec;
            }

            std::this_thread::sleep_for(std::chrono::milliseconds(300));
        }
    });

    auto get_latest_vision_targets = [&](
        VisionGraspTargets& out_targets,
        double& out_timestamp_sec) -> bool {
        std::lock_guard<std::mutex> lk(vision_latest_mtx);
        if (!have_latest_vision_targets) {
            return false;
        }
        out_targets = latest_vision_targets;
        out_timestamp_sec = latest_vision_timestamp_sec;
        return true;
    };

    CartesianPose target_pose_l_step2 = {{600.0, 360.0, 220.0}, {deg2rad(-177), deg2rad(0), deg2rad(50)}};
    CartesianPose target_pose_r_step2 = {{600.0, -360.0, 220.0}, {deg2rad(-177), deg2rad(0), deg2rad(125)}};
    CartesianPose target_pose_l_step3b = {{600.0, 300.0, 47.0}, {deg2rad(-178), deg2rad(0), deg2rad(50)}};
    CartesianPose target_pose_r_step3b = {{600.0, -270.0, 47.0}, {deg2rad(-178), deg2rad(0), deg2rad(125)}};

    // 第二步：末端位姿控制
    std::cout << "\n========== 第二步：机械臂到指定末端位姿 ==========" << std::endl;

    double robot_pos_step2[14] = {0}; 
    double ext_pos_step2[1] = {400};

    bool ok_l_2 = get_joints_from_cartesian(robot, 0, target_pose_l_step2, &robot_pos_step2[0]);
    bool ok_r_2 = get_joints_from_cartesian(robot, 1, target_pose_r_step2, &robot_pos_step2[7]);

    if (ok_l_2 && ok_r_2) {
        g_step.store(2);
        g_phase.store(1);
        dual_robot_and_ext0_move(robot, robot_pos_step2, robot_vel, robot_acc, ext_pos_step2, ext_vel, ext_acc);
        g_phase.store(2);
    } else {
        std::cerr << "第二步位姿逆解失败，跳过运动！" << std::endl;
    }
    sleep_abortable_ms(3000);

    // 第三步：只走已经锁定的目标宽位姿，不再重新读取视觉
    std::cout << "\n========== 第三步-A：外部轴到237，准备走目标宽位姿 ==========" << std::endl;
    g_step.store(3);
    g_phase.store(1);
    double ext_pos_step3a[1] = {237};
    ext0_only_move(robot, ext_pos_step3a, ext_vel, ext_acc);
    g_phase.store(2);
    sleep_abortable_ms(1000);

    VisionGraspTargets step3_vision_targets{};
    double step3_vision_timestamp_sec = 0.0;
    bool have_step3_vision_targets = get_latest_vision_targets(
        step3_vision_targets,
        step3_vision_timestamp_sec);

    if (have_step3_vision_targets) {
        std::cout << "[视觉] 第三步使用最新视觉宽位姿，timestamp="
                  << step3_vision_timestamp_sec << std::endl;
    } else {
        std::cout << "[视觉] 第三步没有锁定视觉目标，使用原固定宽位姿" << std::endl;
    }

    std::cout << "\n========== 第三步-B：机械臂到目标宽位姿，外部轴保持237 ==========" << std::endl;

    double robot_pos_step3b[14] = {0};
    CartesianPose target_pose_l_step3_wide = have_step3_vision_targets ? step3_vision_targets.left_pregrasp : target_pose_l_step3b;
    CartesianPose target_pose_r_step3_wide = have_step3_vision_targets ? step3_vision_targets.right_pregrasp : target_pose_r_step3b;
    bool ok_l_3 = get_joints_from_cartesian(robot, 0, target_pose_l_step3_wide, &robot_pos_step3b[0]);
    bool ok_r_3 = get_joints_from_cartesian(robot, 1, target_pose_r_step3_wide, &robot_pos_step3b[7]);

    if (ok_l_3 && ok_r_3) {
        g_phase.store(3);
        dual_robot_only_move(robot, robot_pos_step3b, robot_vel, robot_acc);
        g_phase.store(4);
    } else {
        std::cerr << "第三步位姿逆解失败，跳过运动！" << std::endl;
    }
    sleep_abortable_ms(3000);

    // 第四步：双臂从宽位姿靠近到真正抓取位
    std::cout << "\n========== 第四步：双臂靠近到视觉抓取位 ==========" << std::endl;
    VisionGraspTargets step4_vision_targets{};
    double step4_vision_timestamp_sec = 0.0;
    bool have_step4_vision_targets = get_latest_vision_targets(
        step4_vision_targets,
        step4_vision_timestamp_sec);
    if (have_step4_vision_targets) {
        std::cout << "[视觉] 第四步使用最新视觉抓取位，timestamp="
                  << step4_vision_timestamp_sec << std::endl;
        double robot_pos_step4[14] = {0};
        bool ok_l_4 = get_joints_from_cartesian(robot, 0, step4_vision_targets.left_grasp, &robot_pos_step4[0]);
        bool ok_r_4 = get_joints_from_cartesian(robot, 1, step4_vision_targets.right_grasp, &robot_pos_step4[7]);

        if (ok_l_4 && ok_r_4) {
            g_step.store(4);
            g_phase.store(1);
            dual_robot_only_move(robot, robot_pos_step4, robot_vel, robot_acc);
            g_phase.store(2);
            sleep_abortable_ms(3000);
        } else {
            std::cerr << "第四步视觉抓取位逆解失败，跳过双臂靠近！" << std::endl;
        }
    } else {
        std::cerr << "[视觉] 无有效视觉目标，第四步双臂靠近跳过" << std::endl;
    }

    g_step.store(999);
    g_phase.store(0);
    g_stop = 1;
    if (vision_thread.joinable()) vision_thread.join();
    if (sampler.joinable()) sampler.join();

    std::cout << "\n========== 四步顺序动作测试结束 ==========" << std::endl;
    robot.login_out();
    out.close();
    return 0;
}
