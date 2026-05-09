/*
 * File: handeye_transform.hpp
 * Purpose: 手眼标定坐标变换
 *         T_base_obj = T_base_gripper × T_gripper_cam × T_cam_obj
 *
 * 标定类型: eye_in_hand (相机固定在末端执行器上)
 * T_gripper_cam: 相机相对于工具坐标系的位置和姿态
 */
#ifndef HANDEYE_TRANSFORM_HPP
#define HANDEYE_TRANSFORM_HPP

#include <string>
#include <cmath>
#include "JAKAZuRobot.h"

class HandEyeTransform {
public:
    HandEyeTransform() = default;

    bool load_calibration(const std::string& json_path);

    /*
     * @brief 相机坐标 → 基坐标
     *        T_base_obj = T_base_gripper × T_gripper_cam × T_cam_obj
     */
    CartesianPose cam_to_base(const CartesianPose& cam_pose,
                              const JointValue& current_joint,
                              JAKAZuRobot& robot);

    CartesianPose compute_target_in_base(const CartesianPose& cam_obj_pose,
                                         const JointValue& current_joint,
                                         JAKAZuRobot& robot);

    static double distance(const CartesianPose& a, const CartesianPose& b);

    bool is_calibrated() const { return calibrated_; }

private:
    struct Matrix4 {
        double m[4][4];
        Matrix4() { for (int i = 0; i < 4; ++i) for (int j = 0; j < 4; ++j) m[i][j] = (i==j) ? 1.0 : 0.0; }
    };

    Matrix4 pose_to_matrix(const CartesianPose& pose) const;
    CartesianPose matrix_to_pose(const Matrix4& matrix) const;
    Matrix4 rpy_to_rotation(double rx, double ry, double rz) const;
    void rotation_to_rpy(const Matrix4& rot, double& rx, double& ry, double& rz) const;
    Matrix4 multiply(const Matrix4& a, const Matrix4& b) const;

    bool calibrated_ = false;
    Matrix4 T_gripper_cam_;  // 手眼标定结果 (mm)
};

inline bool HandEyeTransform::load_calibration(const std::string& json_path) {
    (void)json_path;  // TODO: 使用 JSON 库解析，当前用硬编码
    calibrated_ = false;

    // 手眼标定结果: T_gripper_cam (单位: m → mm)
    // 原始矩阵来自 configs/cam0_handeye_result.json
    // yaml中为 T_gripper_cam，标定类型 eye_in_hand
    //
    // 矩阵含义: 将点从相机坐标系变换到工具(夹爪)坐标系
    // 变换链: T_base_obj = T_base_gripper × T_gripper_cam × T_cam_obj
    //
    // T_gripper_cam 平移部分 (mm):
    //   x = 48.97, y = -55.71, z = 24.35
    // 这表示相机在夹爪坐标系下的位置

    // 单位转换: 米 → 毫米 (第4列乘1000)
    T_gripper_cam_.m[0][0] = 0.018655706905132838;
    T_gripper_cam_.m[0][1] = 0.02880151466368841;
    T_gripper_cam_.m[0][2] = 0.9994110547218059;
    T_gripper_cam_.m[0][3] = 48.97045050117821;   // tx (mm)

    T_gripper_cam_.m[1][0] = 0.006008811109360652;
    T_gripper_cam_.m[1][1] = 0.9995637505437052;
    T_gripper_cam_.m[1][2] = -0.028918066695139577;
    T_gripper_cam_.m[1][3] = -55.71317432012168;  // ty (mm)

    T_gripper_cam_.m[2][0] = -0.9998079297532992;
    T_gripper_cam_.m[2][1] = 0.006544760565095002;
    T_gripper_cam_.m[2][2] = 0.018474504668311256;
    T_gripper_cam_.m[2][3] = 24.351137527293142;  // tz (mm)

    T_gripper_cam_.m[3][0] = 0.0;
    T_gripper_cam_.m[3][1] = 0.0;
    T_gripper_cam_.m[3][2] = 0.0;
    T_gripper_cam_.m[3][3] = 1.0;

    calibrated_ = true;
    return true;
}

inline CartesianPose HandEyeTransform::cam_to_base(const CartesianPose& cam_pose,
                                                    const JointValue& current_joint,
                                                    JAKAZuRobot& robot) {
    // 1. 正运动学: 计算当前工具在基坐标系下的位姿
    CartesianPose gripper_pose;
    robot.kine_forward(&current_joint, &gripper_pose);

    // 2. 工具 → 相机: T_base_cam = T_base_gripper × T_gripper_cam
    Matrix4 T_base_gripper = pose_to_matrix(gripper_pose);
    Matrix4 T_base_cam = multiply(T_base_gripper, T_gripper_cam_);

    // 3. 相机 → 目标: T_base_obj = T_base_cam × T_cam_obj
    Matrix4 T_cam_obj = pose_to_matrix(cam_pose);
    Matrix4 T_base_obj = multiply(T_base_cam, T_cam_obj);

    return matrix_to_pose(T_base_obj);
}

inline CartesianPose HandEyeTransform::compute_target_in_base(const CartesianPose& cam_obj_pose,
                                                               const JointValue& current_joint,
                                                               JAKAZuRobot& robot) {
    return cam_to_base(cam_obj_pose, current_joint, robot);
}

inline double HandEyeTransform::distance(const CartesianPose& a, const CartesianPose& b) {
    double dx = a.tran.x - b.tran.x;
    double dy = a.tran.y - b.tran.y;
    double dz = a.tran.z - b.tran.z;
    return std::sqrt(dx*dx + dy*dy + dz*dz);
}

inline HandEyeTransform::Matrix4 HandEyeTransform::pose_to_matrix(const CartesianPose& pose) const {
    Matrix4 result = rpy_to_rotation(pose.rpy.rx, pose.rpy.ry, pose.rpy.rz);
    result.m[0][3] = pose.tran.x;
    result.m[1][3] = pose.tran.y;
    result.m[2][3] = pose.tran.z;
    return result;
}

inline CartesianPose HandEyeTransform::matrix_to_pose(const Matrix4& matrix) const {
    CartesianPose pose;
    pose.tran.x = matrix.m[0][3];
    pose.tran.y = matrix.m[1][3];
    pose.tran.z = matrix.m[2][3];

    double rx, ry, rz;
    rotation_to_rpy(matrix, rx, ry, rz);
    pose.rpy.rx = rx;
    pose.rpy.ry = ry;
    pose.rpy.rz = rz;

    return pose;
}

inline HandEyeTransform::Matrix4 HandEyeTransform::rpy_to_rotation(double rx, double ry, double rz) const {
    // ZYX 欧拉角: R = Rz(rz) * Ry(ry) * Rx(rx)
    // 这是标准的机器人学 ZYX 顺序
    double cx = std::cos(rx), sx = std::sin(rx);
    double cy = std::cos(ry), sy = std::sin(ry);
    double cz = std::cos(rz), sz = std::sin(rz);

    Matrix4 rot;
    rot.m[0][0] = cz*cy;
    rot.m[0][1] = cz*sy*sx - sz*cx;
    rot.m[0][2] = cz*sy*cx + sz*sx;
    rot.m[0][3] = 0;

    rot.m[1][0] = sz*cy;
    rot.m[1][1] = sz*sy*sx + cz*cx;
    rot.m[1][2] = sz*sy*cx - cz*sx;
    rot.m[1][3] = 0;

    rot.m[2][0] = -sy;
    rot.m[2][1] = cy*sx;
    rot.m[2][2] = cy*cx;
    rot.m[2][3] = 0;

    rot.m[3][0] = 0;
    rot.m[3][1] = 0;
    rot.m[3][2] = 0;
    rot.m[3][3] = 1;
    return rot;
}

inline void HandEyeTransform::rotation_to_rpy(const Matrix4& rot, double& rx, double& ry, double& rz) const {
    // 从旋转矩阵提取 ZYX 欧拉角
    ry = std::asin(-rot.m[2][0]);
    if (std::abs(std::cos(ry)) > 1e-6) {
        rx = std::atan2(rot.m[2][1], rot.m[2][2]);
        rz = std::atan2(rot.m[1][0], rot.m[0][0]);
    } else {
        rx = 0;
        rz = std::atan2(-rot.m[0][1], rot.m[1][1]);
    }
}

inline HandEyeTransform::Matrix4 HandEyeTransform::multiply(const Matrix4& a, const Matrix4& b) const {
    Matrix4 c;
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
            c.m[i][j] = 0;
            for (int k = 0; k < 4; ++k) {
                c.m[i][j] += a.m[i][k] * b.m[k][j];
            }
        }
    }
    return c;
}

#endif  // HANDEYE_TRANSFORM_HPP
