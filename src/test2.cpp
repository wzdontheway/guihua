#include "JAKAZuRobot.h"
#include <iostream>
#include <cmath>

using namespace std;
#define deg2rad(x) ((x) * M_PI / 180.0)
#define pi 3.14159265358979323846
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

    CartesianPose pose_left, pose_right;
    JointValue joints_left, joints_right;
    ret = robot.edg_init(true, "10.5.5.255");
    std::cout<<"开启EDG"<<std::endl;

    ret = robot.edg_get_stat(0, &joints_left,&pose_left);
    ret = robot.edg_get_stat(1, &joints_right,&pose_right);
    std::cout<<"Pose left: "<<std::endl;
    std::cout<<pose_left.tran.x<<" ";
    std::cout<<pose_left.tran.y<<" "<<pose_left.tran.z<<" ";
    std::cout<<pose_left.rpy.rx<<" "<<pose_left.rpy.ry<<" "<<pose_left.rpy.rz<<" "<<std::endl;
    //记得输出的角度改成弧度

    CartesianPose target_pose[2];
    MoveMode target_moveop[2] = {MoveMode::ABS,MoveMode::ABS};
    double target_vel[2]={20.0,20.0};
    double target_acc[2]={20.0,20.0};

    pose_left.rpy.rx = deg2rad(pose_left.rpy.rx);
    pose_left.rpy.ry = deg2rad(pose_left.rpy.ry);
    pose_left.rpy.rz = deg2rad(pose_left.rpy.rz);
    pose_right.rpy.rx = deg2rad(pose_right.rpy.rx);
    pose_right.rpy.ry = deg2rad(pose_right.rpy.ry);
    pose_right.rpy.rz = deg2rad(pose_right.rpy.rz);


// ---------------- Step 1: lift 到 600 ----------------
    std::cout << "\n[Step 1] move lift to 600" << std::endl;

    MultiMovInfoList ext_info1{};
    ext_info1.count = 1;
    ext_info1.info[0].motion_unit_type = 1;   // 外部轴
    ext_info1.info[0].move_type = JOINT_MOVE;
    ext_info1.info[0].motion_unit_id = 0;     // lift 轴 ID
    ext_info1.info[0].move_mode = ABS;
    ext_info1.info[0].movej_info.end_pos[0] = 600;
    ext_info1.info[0].movej_info.j_vel = 20;
    ext_info1.info[0].movej_info.j_acc = 20;
    ext_info1.info[0].movej_info.blend_tol = 0;

    ret = robot.multi_mov_with_ext(&ext_info1, TRUE, nullptr, 0);
    std::cout << "[Step 1 ret] " << ret << std::endl;
    if (ret != 0) return -1;

   
    // ---------------- Step 2: 到 position_start ----------------

    pose_left.tran.x = 800;
    pose_left.tran.y = 250;
    pose_left.tran.z = 1200;
    pose_left.rpy.rx =  pi/6;
    pose_left.rpy.ry =  pi/3;
    pose_left.rpy.rz =  0;


    pose_right.tran.x = 800;
    pose_right.tran.y = -250;
    pose_right.tran.z = 1200;
    pose_right.rpy.rx =  pi/6;
    pose_right.rpy.ry =  pi/3;
    pose_right.rpy.rz = 5*pi/12;

    target_pose[0] = pose_left;  
    target_pose[1] = pose_right;
    std::cout<<"Start moving"<<endl;

    ret = robot.robot_run_multi_movl(-1,target_moveop,TRUE,target_pose,target_vel, target_acc);

// ---------------- Step 3: 到 position_target ----------------
    pose_left.tran.x = 750;
    pose_left.tran.y = 350;
    pose_left.tran.z = 400;
    pose_left.rpy.rx = -pi;
    pose_left.rpy.ry = 0;
    pose_left.rpy.rz = pi / 4;

    pose_right.tran.x = 750;
    pose_right.tran.y = -350;
    pose_right.tran.z = 400;
    pose_right.rpy.rx = -pi;
    pose_right.rpy.ry = 0;
    pose_right.rpy.rz = 3 * pi / 4;
target_pose[0] = pose_left;  
    target_pose[1] = pose_right;
    std::cout<<"Start moving"<<endl;

    ret = robot.robot_run_multi_movl(-1,target_moveop,TRUE,target_pose,target_vel, target_acc);


// ---------------- Step 4-1: lift 到 30 ----------------
    std::cout << "\n[Step 4-1] move lift to 30" << std::endl;

    MultiMovInfoList ext_info2{};
    ext_info2.count = 1;
    ext_info2.info[0].motion_unit_type = 1;   // 外部轴
    ext_info2.info[0].move_type = JOINT_MOVE;
    ext_info2.info[0].motion_unit_id = 0;     // lift 轴 ID
    ext_info2.info[0].move_mode = ABS;
    ext_info2.info[0].movej_info.end_pos[0] = 30;
    ext_info2.info[0].movej_info.j_vel = 20;
    ext_info2.info[0].movej_info.j_acc = 20;
    ext_info2.info[0].movej_info.blend_tol = 0;

    ret = robot.multi_mov_with_ext(&ext_info2, TRUE, nullptr, 0);
    std::cout << "[Step 4-1 ret] " << ret << std::endl;
    if (ret != 0) return -1;




        // ---------------- Step 4-2: waist 到 45° ----------------
    std::cout << "\n[Step 4-2] move waist to 45 deg" << std::endl;

    MultiMovInfoList ext_info3{};
    ext_info3.count = 1;
    ext_info3.info[0].motion_unit_type = 1;   // 外部轴
    ext_info3.info[0].move_type = JOINT_MOVE;
    ext_info3.info[0].motion_unit_id = 1;     // waist 轴 ID
    ext_info3.info[0].move_mode = ABS;
    ext_info3.info[0].movej_info.end_pos[0] = deg2rad(45);
    ext_info3.info[0].movej_info.j_vel = deg2rad(20);
    ext_info3.info[0].movej_info.j_acc = deg2rad(20);
    ext_info3.info[0].movej_info.blend_tol = 0;

    ret = robot.multi_mov_with_ext(&ext_info3, TRUE, nullptr, 0);
    std::cout << "[Step 4-2 ret] " << ret << std::endl;
    if (ret != 0) return -1;

     // ---------------- Step 5: 到 position_closer ----------------
    pose_left.tran.x = 750;
    pose_left.tran.y = 275;
    pose_left.tran.z = 85;
    pose_left.rpy.rx = -pi;
    pose_left.rpy.ry = 0;
    pose_left.rpy.rz = pi / 4;

    pose_right.tran.x = 750;
    pose_right.tran.y = -275;
    pose_right.tran.z = 85;
    pose_right.rpy.rx = -pi;
    pose_right.rpy.ry = 0;
    pose_right.rpy.rz = 3 * pi / 4;

    target_pose[0] = pose_left;
    target_pose[1] = pose_right;

    target_pose[0] = pose_left;  
    target_pose[1] = pose_right;
    std::cout<<"Start moving"<<endl;

    ret = robot.robot_run_multi_movl(-1,target_moveop,TRUE,target_pose,target_vel, target_acc);

// ---------------- Step 6: lift 到 500 ----------------
    std::cout << "\n[Step 6] move lift to 500" << std::endl;

    MultiMovInfoList ext_info4{};
    ext_info4.count = 1;
    ext_info4.info[0].motion_unit_type = 1;   // 外部轴
    ext_info4.info[0].move_type = JOINT_MOVE;
    ext_info4.info[0].motion_unit_id = 0;     // lift 轴 ID
    ext_info4.info[0].move_mode = ABS;
    ext_info4.info[0].movej_info.end_pos[0] = 500;
    ext_info4.info[0].movej_info.j_vel = 20;
    ext_info4.info[0].movej_info.j_acc = 20;
    ext_info4.info[0].movej_info.blend_tol = 0;

    ret = robot.multi_mov_with_ext(&ext_info4, TRUE, nullptr, 0);
    std::cout << "[Step 6 ret] " << ret << std::endl;
    if (ret != 0) return -1;


  robot.login_out();
    return 0;
}

    







    pose_left.tran.x = 750;
    pose_left.tran.y = 275;
    pose_left.tran.z = 85;
    pose_left.rpy.rx =  -pi;
    pose_left.rpy.ry =  0;
    pose_left.rpy.rz =  pi/4;


    pose_right.tran.x = 750;
    pose_right.tran.y = -275;
    pose_right.tran.z = 85;
    pose_right.rpy.rx =  -pi;
    pose_right.rpy.ry =  0;
    pose_right.rpy.rz = 3*pi/4;


    //  pose_left.tran.x -= 5;
    //  pose_left.tran.y -= 100;
    // pose_left.tran.z += 100;
    // pose_left.rpy.rx +=  0.1;
    // pose_left.rpy.ry +=  0.1;
    // pose_left.rpy.rz +=  0.1;


    // pose_right.tran.x += 5;
    // pose_right.tran.y -= 100;
    // // pose_right.tran.z += 100;
    // pose_right.rpy.rx +=  0.1;
    // pose_right.rpy.ry +=  0.1;
    // pose_right.rpy.rz -=  0.1;

    target_pose[0] = pose_left;  
    target_pose[1] = pose_right;
    std::cout<<"Start moving"<<endl;

    ret = robot.robot_run_multi_movl(-1,target_moveop,TRUE,target_pose,target_vel, target_acc);
    cout<<"FINISH Moving"<<endl;

    // cout<<ret<<endl;



    return 0;
}


/*
positon_start
    pose_left.tran.x = 800;
    pose_left.tran.y = 250;
    pose_left.tran.z = 1200;
    pose_left.rpy.rx =  pi/6;
    pose_left.rpy.ry =  pi/3;
    pose_left.rpy.rz =  0;


    pose_right.tran.x = 800;
    pose_right.tran.y = -250;
    pose_right.tran.z = 1200;
    pose_right.rpy.rx =  pi/6;
    pose_right.rpy.ry =  pi/3;
    pose_right.rpy.rz = 5*pi/12;

positon_target
    pose_left.tran.x = 750;
    pose_left.tran.y = 350;
    pose_left.tran.z = 400;
    pose_left.rpy.rx =  -pi;
    pose_left.rpy.ry =  0;
    pose_left.rpy.rz =  pi/4;


    pose_right.tran.x = 750;
    pose_right.tran.y = -350;
    pose_right.tran.z = 400;
    pose_right.rpy.rx =  -pi;
    pose_right.rpy.ry =  0;
    pose_right.rpy.rz = 3*pi/4;

lift
    30

waist
    45

position_closer
    pose_left.tran.x = 750;
    pose_left.tran.y = 275;
    pose_left.tran.z = 85;
    pose_left.rpy.rx =  -pi;
    pose_left.rpy.ry =  0;
    pose_left.rpy.rz =  pi/4;


    pose_right.tran.x = 750;
    pose_right.tran.y = -275;
    pose_right.tran.z = 85;
    pose_right.rpy.rx =  -pi;
    pose_right.rpy.ry =  0;
    pose_right.rpy.rz = 3*pi/4;

lift
    500
*/