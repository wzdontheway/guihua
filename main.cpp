#include <iostream>
#include <chrono>
#include <thread>
#include <cmath>
#include "src/include/JAKAZuRobot.h"
#include "SJTU-CARGO.h"

#define rad2deg(x) ((x)*180.0/M_PI)
#define deg2rad(x) ((x)*M_PI/180.0)


int main() {
    // 1. 实例化 API 对象
    JAKAZuRobot demo;
    
    // 2. 登录控制器（请替换为你实际的控制器 IP）
    std::cout << "正在连接机器人..." << std::endl;
    if (demo.login_in("192.168.16.132") != 0) {
        std::cerr << "登录失败，请检查网络连接或 IP 地址！" << std::endl;
        return -1;
    }
    
    // 3. 机械臂上电与上使能（运动与状态获取的基础）
    std::cout << "正在上电与使能..." << std::endl;
    demo.power_on();
    demo.enable_robot();
    
    // 4. 初始化 EDG 功能（必须开启才能调用 edg_get_stat）
    std::cout << "初始化 EDG 模块..." << std::endl;
    // 跟随本机IP地址，EDG广播地址为该网段最后一位，记得检测控制器内edg.ini配置xxxxxxx
    if (demo.edg_init(true,"192.168.16.107") != 0) {
        std::cerr << "EDG 初始化失败！" << std::endl;
        demo.login_out();
        return -1;
    }
    print_current_status(demo);

    // 留出一点时间让控制器和底层服务就绪
    std::this_thread::sleep_for(std::chrono::milliseconds(500));

    // 5. 定义初始关节位置 (根据用户提供的当前状态)
    JointValue init_joints_pos[2];
    
    // 左臂位置
    init_joints_pos[0].jVal[0] = deg2rad(-40.247);
    init_joints_pos[0].jVal[1] = deg2rad(-23.208);
    init_joints_pos[0].jVal[2] = deg2rad(26.689);
    init_joints_pos[0].jVal[3] = deg2rad(-55.731);
    init_joints_pos[0].jVal[4] = deg2rad(86.249);
    init_joints_pos[0].jVal[5] = deg2rad(-81.741);
    init_joints_pos[0].jVal[6] = deg2rad(78.769);
    
    // 右臂位置
    init_joints_pos[1].jVal[0] = deg2rad(34.394);
    init_joints_pos[1].jVal[1] = deg2rad(-25.522);
    init_joints_pos[1].jVal[2] = deg2rad(-10.627);
    init_joints_pos[1].jVal[3] = deg2rad(-74.526);
    init_joints_pos[1].jVal[4] = deg2rad(83.444);
    init_joints_pos[1].jVal[5] = deg2rad(-98.445);
    init_joints_pos[1].jVal[6] = deg2rad(-144.971);

    // 左右臂可独立配置速度、加速度、容差
    double vel[2] = {0.5, 0.45};
    double acc[2] = {0.2, 0.18};
    double tol[2] = {0.05, 0.05};

    // 6. 执行双臂同时复位操作（封装函数）
    std::cout << "开始执行双臂同时复位..." << std::endl;
    int ret = kargo_init_pose(demo, init_joints_pos, vel, acc, tol, 0.01, 50, 30000);

    if (ret == 0) {
        std::cout << "双臂已全部到达目标位置！" << std::endl;
    } else if (ret == -1001) {
        std::cerr << "双臂到位等待超时！" << std::endl;
    } else {
        std::cerr << "双臂运动指令下发失败！错误码: " << ret << std::endl;
    }

    // 7. 外部轴抬升示例（ext_id = 0）
    const int ext_id = 0;
    int ext_ret = demo.enable_ext(ext_id);
    if (ext_ret != 0) {
        std::cerr << "外部轴使能失败，错误码: " << ext_ret << std::endl;
    } else {
        std::cout << "enable_ext 返回成功，等待外部轴进入 enabled 状态..." << std::endl;

        bool ext_enabled = false;
        const int enable_poll_ms = 100;
        const int enable_timeout_ms = 30000;
        int enable_waited_ms = 0;

        while (enable_waited_ms <= enable_timeout_ms) {
            ExtAxisStatusList st{};
            int st_ret = demo.get_ext_status(&st, ext_id);
            if (st_ret == 0 && st.count > 0) {
                const ExtAxisStatus& s = st.status[0];
                std::cout << "使能中: enabled=" << s.is_enabled
                          << " powered=" << s.is_powered
                          << " powering=" << s.is_powering
                          << " enabling=" << s.is_enabling
                          << " inpos=" << s.is_inpos
                          << " on_limit=" << s.is_on_limit
                          << " pos_fdb=" << s.pos_fdb << "\r" << std::flush;

                if (s.is_enabled) {
                    ext_enabled = true;
                    std::cout << std::endl;
                    break;
                }
            }

            std::this_thread::sleep_for(std::chrono::milliseconds(enable_poll_ms));
            enable_waited_ms += enable_poll_ms;
        }

        if (!ext_enabled) {
            std::cout << std::endl;
            std::cerr << "外部轴在超时时间内未进入 enabled 状态，已跳过运动。" << std::endl;
        } else {
            ExtAxisStatusList ext_status{};
            ext_ret = demo.get_ext_status(&ext_status, ext_id);
            if (ext_ret != 0 || ext_status.count <= 0) {
                std::cerr << "读取外部轴状态失败，错误码: " << ext_ret << "，已跳过运动。" << std::endl;
            } else {
                const double start_pos = ext_status.status[0].pos_fdb;
                const double ext_lift_delta_mm = 800.0;
                const double target = start_pos - ext_lift_delta_mm;

                std::cout << "外部轴初始位置: " << start_pos
                          << "，计划抬升: +" << ext_lift_delta_mm
                          << "，目标: " << target << std::endl;

                MultiMovInfoList ext_move_list{};
                ext_move_list.count = 1;
                ext_move_list.info[0].motion_unit_type = 1;  // 1: 外部轴
                ext_move_list.info[0].motion_unit_id = ext_id;
                ext_move_list.info[0].move_type = JOINT_MOVE;
                ext_move_list.info[0].move_mode = INCR;
                ext_move_list.info[0].movej_info.j_vel = 20.0;
                ext_move_list.info[0].movej_info.j_acc = 20.0;
                ext_move_list.info[0].movej_info.j_jerk = 0.0;
                ext_move_list.info[0].movej_info.blend_tol = 0.0;
                ext_move_list.info[0].movej_info.end_pos[0] = 1000;

                ext_ret = demo.multi_mov_with_ext(&ext_move_list, true, nullptr, 0);
                std::cout << "multi_mov_with_ext 返回: " << ext_ret << std::endl;
                if (ext_ret != 0) {
                    std::cerr << "multi_mov_with_ext 抬升失败，尝试 jog_ext(ABS) 到目标位..." << std::endl;
                    ext_ret = demo.jog_ext(ext_id, 0, 10.0, target);
                    std::cout << "jog_ext 返回: " << ext_ret << std::endl;
                }

                bool reached = false;
                const int poll_ms = 100;
                const int max_wait_ms = 15000;
                int waited_ms = 0;
                const double pos_tol = 0.5;

                while (waited_ms <= max_wait_ms) {
                    ExtAxisStatusList current_status{};
                    int stat_ret = demo.get_ext_status(&current_status, ext_id);
                    if (stat_ret == 0 && current_status.count > 0) {
                        const ExtAxisStatus& s = current_status.status[0];
                        std::cout << "抬升目标 " << target
                                  << " | inpos=" << s.is_inpos
                                  << " | on_limit=" << s.is_on_limit
                                  << " | pos_cmd=" << s.pos_cmd
                                  << " | pos_fdb=" << s.pos_fdb << "\r" << std::flush;

                        const bool cmd_close = std::fabs(s.pos_cmd - target) < pos_tol;
                        const bool fdb_close = std::fabs(s.pos_fdb - target) < pos_tol;
                        if (cmd_close || fdb_close) {
                            reached = true;
                            std::cout << std::endl;
                            break;
                        }
                    }

                    std::this_thread::sleep_for(std::chrono::milliseconds(poll_ms));
                    waited_ms += poll_ms;
                }

                if (!reached) {
                    std::cout << std::endl;
                    std::cerr << "外部轴抬升未到目标，请检查控制器外部轴功能与运行模式。" << std::endl;
                }
            }
        }

        int dis_ret = demo.disable_ext(ext_id);
        if (dis_ret != 0) {
            std::cerr << "外部轴去使能失败，错误码: " << dis_ret << std::endl;
        }
    }

    // 8. 获取双臂数据确认位置
    std::cout << "最终状态确认：" << std::endl;
    print_current_status(demo);

    // 9. 断开连接
    std::cout << "数据获取完毕，断开连接。" << std::endl;
    demo.login_out();

    return 0;
}
