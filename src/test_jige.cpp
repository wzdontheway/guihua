#include <JAKAZuRobot.h>
#include <chrono>
#include <thread>
#include <iostream>
#include <cmath>

#define deg2rad(x) ((x) * M_PI / 180.0)

errno_t ret;
MultiMovInfoList movej_info;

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

    ret = robot.multi_mov_with_ext(&movej_info);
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

    ret = robot.multi_mov_with_ext(&movej_info);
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

    ret = robot.multi_mov_with_ext(&movej_info);
    std::cout << "双臂单独运动结果: " << ret << std::endl;
}

int main()
{
    JAKAZuRobot robot;

    std::cout << "========== 四步顺序动作测试开始 ==========" << std::endl;

    // 1. 登录
    ret = robot.login_in("10.5.5.100");
    std::cout << "[1] 登录结果: " << ret << std::endl;
    if (ret != ERR_SUCC) return -1;

    // 2. 上电
    ret = robot.power_on();
    std::cout << "[2] 上电结果: " << ret << std::endl;
    if (ret != ERR_SUCC) return -1;

    std::this_thread::sleep_for(std::chrono::milliseconds(1000));

    // 3. 双臂使能
    ret = robot.enable_robot();
    std::cout << "[3] 双臂使能结果: " << ret << std::endl;
    if (ret != ERR_SUCC) return -1;

    std::this_thread::sleep_for(std::chrono::milliseconds(1000));

    // 4. 外部轴0使能
    ret = robot.enable_ext(0);
    std::cout << "[4] 外部轴0使能结果: " << ret << std::endl;
    if (ret != ERR_SUCC) return -1;

    std::this_thread::sleep_for(std::chrono::milliseconds(500));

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

    dual_robot_and_ext0_move(robot,
                             robot_pos_step1,
                             robot_vel,
                             robot_acc,
                             ext_pos_step1,
                             ext_vel,
                             ext_acc);

    std::this_thread::sleep_for(std::chrono::seconds(3));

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

    dual_robot_and_ext0_move(robot,
                             robot_pos_step2,
                             robot_vel,
                             robot_acc,
                             ext_pos_step2,
                             ext_vel,
                             ext_acc);

    std::this_thread::sleep_for(std::chrono::seconds(3));

    // =========================================================
    // 第三步：外部轴到200，等1秒后机械臂到某位置（你自己输入）
    // =========================================================
    std::cout << "\n========== 第三步-A：外部轴到237，机械臂不动 ==========" << std::endl;

    double ext_pos_step3a[1] = {237};
    ext0_only_move(robot, ext_pos_step3a, ext_vel, ext_acc);

    std::this_thread::sleep_for(std::chrono::seconds(1));

    std::cout << "\n========== 第三步-B：机械臂到自定义位置，外部轴保持200 ==========" << std::endl;

    double robot_pos_step3b[14] = {
        // 左臂 7 个关节角（单位：度）——你自己改
        24.233, -48.211, -3.467, -15.493, -99.214, 55.463, 131.551,

        // 右臂 7 个关节角（单位：度）——你自己改
        -27.372, -49.614, 20.004, -17.209, -96.009, 56.849, 52.397
    };

    dual_robot_only_move(robot,
                         robot_pos_step3b,
                         robot_vel,
                         robot_acc);

    std::this_thread::sleep_for(std::chrono::seconds(3));

    // =========================================================
    // 第四步：外部轴升到400，机械臂不动
    // =========================================================
    std::cout << "\n========== 第四步：外部轴升到600，机械臂不动 ==========" << std::endl;

    double ext_pos_step4[1] = {600};
    ext0_only_move(robot, ext_pos_step4, ext_vel, ext_acc);

    std::this_thread::sleep_for(std::chrono::seconds(3));

    std::cout << "\n========== 四步顺序动作测试结束 ==========" << std::endl;
    return 0;
}