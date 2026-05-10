/**
 * @file debug_edg_feedback.cpp
 * @brief 对比 EDG 反馈和普通关节反馈，定位 EDG 读数异常。
 *
 * 只读取状态，不发送运动命令。
 */

#include <JAKAZuRobot.h>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <string>
#include <thread>

using namespace std;

static double rad2deg(double x) { return x * 180.0 / M_PI; }

void print_joint_rad_as_deg(const char* label, const JointValue& q)
{
    cout << label;
    for (int i = 0; i < 7; ++i) {
        cout << " " << rad2deg(q.jVal[i]);
    }
    cout << endl;
}

void print_joint_raw(const char* label, const JointValue& q)
{
    cout << label;
    for (int i = 0; i < 7; ++i) {
        cout << " " << q.jVal[i];
    }
    cout << endl;
}

void sample_once(JAKAZuRobot& robot, int index)
{
    JointValue edg_left{};
    JointValue edg_right{};
    EDGState edg_state_left{};
    EDGState edg_state_right{};
    CartesianPose pose_left{};
    CartesianPose pose_right{};
    CartesianPose torque_pose{};
    JointValue torque_joint{};

    const int recv_ret = robot.edg_recv();
    const int left_ret = robot.edg_get_stat(0, &edg_left, &pose_left, &torque_pose, &torque_joint);
    const int right_ret = robot.edg_get_stat(1, &edg_right, &pose_right, &torque_pose, &torque_joint);
    const int state_left_ret = robot.edg_get_stat(&edg_state_left, 0);
    const int state_right_ret = robot.edg_get_stat(&edg_state_right, 1);

    JointValue actual_left{};
    const int actual_ret = robot.get_actual_joint_position(&actual_left);

    cout << "\n--- sample " << index << " ---" << endl;
    cout << "ret recv/left/right/state_left/state_right/actual = "
         << recv_ret << "/" << left_ret << "/" << right_ret << "/"
         << state_left_ret << "/" << state_right_ret << "/" << actual_ret << endl;

    cout << fixed << setprecision(6);
    print_joint_raw("edg left raw:", edg_left);
    print_joint_rad_as_deg("edg left deg:", edg_left);
    print_joint_raw("edg right raw:", edg_right);
    print_joint_rad_as_deg("edg right deg:", edg_right);
    print_joint_raw("EDGState left raw:", edg_state_left.jointVal);
    print_joint_rad_as_deg("EDGState left deg:", edg_state_left.jointVal);
    print_joint_raw("EDGState right raw:", edg_state_right.jointVal);
    print_joint_rad_as_deg("EDGState right deg:", edg_state_right.jointVal);
    print_joint_raw("actual raw:", actual_left);
    print_joint_rad_as_deg("actual deg:", actual_left);

    cout << "edg left pose(mm/rad): "
         << pose_left.tran.x << " " << pose_left.tran.y << " " << pose_left.tran.z << " "
         << pose_left.rpy.rx << " " << pose_left.rpy.ry << " " << pose_left.rpy.rz << endl;
    cout << "edg right pose(mm/rad): "
         << pose_right.tran.x << " " << pose_right.tran.y << " " << pose_right.tran.z << " "
         << pose_right.rpy.rx << " " << pose_right.rpy.ry << " " << pose_right.rpy.rz << endl;
}

int main(int argc, char* argv[])
{
    const string robot_ip = argc > 1 ? argv[1] : "10.5.5.100";
    const string local_ip = argc > 2 ? argv[2] : "10.5.5.200";
    const bool enable_robot_state = (argc > 3 && string(argv[3]) == "ENABLE");

    cout << "========== EDG feedback debug ==========" << endl;
    cout << "robot_ip=" << robot_ip << ", local_ip=" << local_ip
         << ", enable=" << (enable_robot_state ? "true" : "false") << endl;

    JAKAZuRobot robot;
    int ret = robot.login_in(robot_ip.c_str());
    cout << "login ret=" << ret << endl;
    if (ret != ERR_SUCC) return 1;

    ret = robot.edg_init(true, local_ip.c_str());
    cout << "edg_init ret=" << ret << endl;
    if (ret != ERR_SUCC) {
        robot.login_out();
        return 2;
    }

    if (enable_robot_state) {
        ret = robot.power_on();
        cout << "power_on ret=" << ret << endl;
        std::this_thread::sleep_for(std::chrono::milliseconds(1000));
        ret = robot.enable_robot();
        cout << "enable_robot ret=" << ret << endl;
        std::this_thread::sleep_for(std::chrono::milliseconds(1000));
        ret = robot.enable_ext(0);
        cout << "enable_ext(0) ret=" << ret << endl;
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
    }

    for (int i = 1; i <= 10; ++i) {
        sample_once(robot, i);
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }

    robot.login_out();
    return 0;
}
