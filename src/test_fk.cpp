/*
 * 测试FK正运动学：用关节角度算出末端位置
 */
#include <JAKAZuRobot.h>
#include <iostream>
#include <iomanip>
#include <cmath>

#define deg2rad(x) ((x) * M_PI / 180.0)
#define rad2deg(x) ((x) * 180.0 / M_PI)

int main() {
    JAKAZuRobot robot;

    // 连接机器人
    int ret = robot.login_in("10.5.5.100");
    std::cout << "[登录] ret=" << ret << std::endl;
    if (ret != 0) return -1;

    ret = robot.power_on();
    std::cout << "[上电] ret=" << ret << std::endl;
    if (ret != 0) return -1;

    ret = robot.enable_robot();
    std::cout << "[使能] ret=" << ret << std::endl;
    if (ret != 0) return -1;

    // 几个关键点位的关节角度
    double left_step2[7] = {24.418, -43.756, -3.467, -17.341, -99.253, 55.264, 131.554};
    double right_step2[7] = {-27.453, -41.173, 20.005, -13.424, -96.117, 58.410, 52.398};

    double left_step3b[7] = {24.233, -48.211, -3.467, -15.493, -99.214, 55.463, 131.551};
    double right_step3b[7] = {-27.372, -49.614, 20.004, -17.209, -96.009, 56.849, 52.397};

    // 用FK计算末端位置
    auto compute_fk = [&](double* joints_deg, int robot_id, const char* name) {
        JointValue jv{};
        for (int i = 0; i < 7; ++i) {
            jv.jVal[i] = deg2rad(joints_deg[i]);
        }

        CartesianPose pose{};
        int ret = robot.kine_forward(robot_id, &jv, &pose);
        if (ret == 0) {
            std::cout << "[" << name << "] X=" << pose.tran.x
                      << " Y=" << pose.tran.y
                      << " Z=" << pose.tran.z << " mm" << std::endl;
        } else {
            std::cout << "[" << name << "] FK失败 ret=" << ret << std::endl;
        }
    };

    std::cout << "\n========== FK正运动学测试 ==========\n";

    std::cout << "\n--- Step2 关节角度对应的末端位置 ---\n";
    compute_fk(left_step2, 0, "左臂 Step2");
    compute_fk(right_step2, 1, "右臂 Step2");

    std::cout << "\n--- Step3b 关节角度对应的末端位置 ---\n";
    compute_fk(left_step3b, 0, "左臂 Step3b");
    compute_fk(right_step3b, 1, "右臂 Step3b");

    robot.login_out();
    std::cout << "\n完成\n";
    return 0;
}
