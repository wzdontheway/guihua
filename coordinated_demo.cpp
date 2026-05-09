/*
 * File: coordinated_demo.cpp
 * Purpose: 双臂协同控制示例程序
 *
 * 演示:
 * 1. 松耦合圆轨迹 (双手中点走圆)
 * 2. 紧耦合搬运轨迹 (双手搬运箱子走圆)
 * 3. 全身协同 (双臂+升降柱)
 */

#include <iostream>
#include <memory>
#include "coordinated_control.hpp"
#include "collision_checker.hpp"
#include "whole_body_kinematics.hpp"
#include "src/include/JAKAZuRobot.h"

void print_usage() {
    std::cout << "=== 双臂协同控制示例 ===" << std::endl;
    std::cout << "1 - 松耦合圆轨迹 (双手中点走圆)" << std::endl;
    std::cout << "2 - 紧耦合搬运轨迹 (双手搬箱子走圆)" << std::endl;
    std::cout << "3 - 全身协同 (双臂+升降柱圆轨迹)" << std::endl;
    std::cout << "0 - 退出" << std::endl;
    std::cout << "选择模式: ";
}

int main(int argc, char** argv) {
    int mode = 0;
    if (argc > 1) {
        mode = std::atoi(argv[1]);
    }

    std::string robot_ip = "192.168.16.132";
    std::string local_ip = "192.168.16.107";

    std::cout << "连接机器人 " << robot_ip << " ..." << std::endl;

    JAKAZuRobot robot;
    int ret = robot.robot_connect(&robot_ip[0], &local_ip[0]);
    if (ret != 0) {
        std::cerr << "连接失败: " << ret << std::endl;
        return 1;
    }
    std::cout << "连接成功" << std::endl;

    robot.robot_set_user_frame("world");
    robot.robot_set_tool_frame("tool");
    robot.robot_set_payload(0.5, {0, 0, 0});
    robot.edg_init(true, local_ip.c_str());

    auto collision_checker = std::make_shared<CollisionChecker>();

    Obstacle table;
    table.name = "table";
    table.position = {0, 0, 0};
    table.size = {800, 600, 50};
    table.type = Obstacle::Type::BOX;
    collision_checker->add_static_obstacle(table);

    Obstacle lift_column;
    lift_column.name = "lift_column";
    lift_column.position = {0, 350, 400};
    lift_column.size = {100, 100, 800};
    lift_column.type = Obstacle::Type::BOX;
    collision_checker->add_static_obstacle(lift_column);

    CoordinatedControl controller(robot, collision_checker);
    WholeBodyKinematics wb_kin(robot);

    if (mode == 0) {
        print_usage();
        int choice;
        std::cin >> choice;
        mode = choice;
    }

    CartesianPose circle_center;
    circle_center.tran.x = 0;
    circle_center.tran.y = 0;
    circle_center.tran.z = 300;
    circle_center.rpy.rx = 3.14159;
    circle_center.rpy.ry = 0;
    circle_center.rpy.rz = 0;

    switch (mode) {
        case 1: {
            std::cout << "\n=== 松耦合圆轨迹 ===" << std::endl;
            ret = controller.execute_circle_demo_loose(
                circle_center,
                100.0,
                {0, 0, 1},
                100,
                10.0);
            if (ret == 0) std::cout << "圆轨迹执行完成" << std::endl;
            else std::cerr << "执行失败: " << ret << std::endl;
            break;
        }
        case 2: {
            std::cout << "\n=== 紧耦合搬运轨迹 ===" << std::endl;
            CartesianPose box_center = circle_center;
            box_center.tran.z = 200;
            CartesianPose left_offset, right_offset;
            left_offset.tran.y = 100;
            right_offset.tran.y = -100;
            ret = controller.execute_box_circle_tight(box_center, 80.0, left_offset, right_offset);
            if (ret == 0) std::cout << "紧耦合轨迹执行完成" << std::endl;
            else std::cerr << "执行失败: " << ret << std::endl;
            break;
        }
        case 3: {
            std::cout << "\n=== 全身协同轨迹 ===" << std::endl;
            ret = controller.execute_whole_body_circle(circle_center, 100.0, 50.0, 15.0);
            if (ret == 0) std::cout << "全身协同轨迹执行完成" << std::endl;
            else std::cerr << "执行失败: " << ret << std::endl;
            break;
        }
        default:
            std::cout << "无效模式" << std::endl;
            break;
    }

    robot.robot_disconnect();
    std::cout << "已断开连接" << std::endl;
    return 0;
}
