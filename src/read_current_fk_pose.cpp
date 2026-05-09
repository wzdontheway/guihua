/**
 * @file read_current_fk_pose.cpp
 * @brief Read current EDG joint feedback and compute SDK FK pose.
 *
 * Safety: this tool does not power on, enable, or send any motion command.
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

static void print_joint_deg(const char* label, const JointValue& q)
{
    cout << label;
    for (int i = 0; i < 7; ++i) {
        cout << (i == 0 ? "" : ",") << rad2deg(q.jVal[i]);
    }
    cout << endl;
}

static void print_pose(const char* label, const CartesianPose& p)
{
    cout << label
         << p.tran.x << "," << p.tran.y << "," << p.tran.z << ","
         << p.rpy.rx << "," << p.rpy.ry << "," << p.rpy.rz << endl;
}

int main(int argc, char* argv[])
{
    const string robot_ip = argc > 1 ? argv[1] : "10.5.5.100";
    const string local_ip = argc > 2 ? argv[2] : "10.5.5.194";

    cout << fixed << setprecision(6);
    cout << "robot_ip=" << robot_ip << ", local_ip=" << local_ip << endl;

    JAKAZuRobot robot;
    int ret = robot.login_in(robot_ip.c_str());
    cout << "login ret=" << ret << endl;
    if (ret != 0) {
        return 1;
    }

    ret = robot.edg_init(true, local_ip.c_str());
    cout << "edg_init ret=" << ret << endl;
    if (ret != 0) {
        robot.login_out();
        return 2;
    }

    JointValue left{};
    JointValue right{};
    CartesianPose edg_pose_left{};
    CartesianPose edg_pose_right{};
    CartesianPose torque_pose{};
    JointValue torque_joint{};

    for (int i = 0; i < 5; ++i) {
        robot.edg_recv();
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    const int left_ret = robot.edg_get_stat(0, &left, &edg_pose_left, &torque_pose, &torque_joint);
    const int right_ret = robot.edg_get_stat(1, &right, &edg_pose_right, &torque_pose, &torque_joint);
    cout << "edg_get_stat left/right ret=" << left_ret << "/" << right_ret << endl;

    CartesianPose fk_left{};
    CartesianPose fk_right{};
    const int fk_left_ret = robot.kine_forward(0, &left, &fk_left);
    const int fk_right_ret = robot.kine_forward(1, &right, &fk_right);
    cout << "kine_forward left/right ret=" << fk_left_ret << "/" << fk_right_ret << endl;

    print_joint_deg("left_joint_deg=", left);
    print_joint_deg("right_joint_deg=", right);
    print_pose("edg_left_pose_raw=", edg_pose_left);
    print_pose("edg_right_pose_raw=", edg_pose_right);
    print_pose("fk_left_pose_sdk=", fk_left);
    print_pose("fk_right_pose_sdk=", fk_right);

    robot.login_out();
    return 0;
}
