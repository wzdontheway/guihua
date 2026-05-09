/*
 * File: edg_interface.hpp
 * Purpose: EDG 实时控制接口封装
 *         提供高速状态获取和伺服控制
 */

#ifndef EDG_INTERFACE_HPP
#define EDG_INTERFACE_HPP

#include <mutex>
#include <atomic>
#include "JAKAZuRobot.h"

class EDGInterface {
public:
    explicit EDGInterface(JAKAZuRobot& robot) : robot_(robot), initialized_(false) {}

    /*
     * @brief 初始化 EDG
     * @param enable 是否使能
     * @param local_ip 本机IP (EDG广播地址)
     * @return ERR_SUCC 成功
     */
    errno_t init(bool enable = true, const std::string& local_ip = "10.5.5.10") {
        errno_t ret = robot_.edg_init(enable, local_ip.c_str());
        if (ret != ERR_SUCC) {
            std::cerr << "[EDGInterface] edg_init failed: " << ret << std::endl;
            return ret;
        }
        initialized_ = true;
        std::cout << "[EDGInterface] EDG initialized, local_ip=" << local_ip << std::endl;
        return ERR_SUCC;
    }

    /*
     * @brief 获取机器人状态（高频调用）
     * @param robot_id 机械臂ID (0=左, 1=右)
     * @param joint 输出: 关节角 (rad)
     * @param cart 输出: 笛卡尔位姿 (mm, rad)
     * @param ft_sensor 输出: 力矩传感器数据 (可选)
     * @param joint_torque 输出: 关节力矩 (可选)
     * @return ERR_SUCC 成功
     */
    errno_t get_state(unsigned char robot_id,
                      JointValue* joint,
                      CartesianPose* cart,
                      CartesianPose* ft_sensor = nullptr,
                      JointValue* joint_torque = nullptr) {
        if (!initialized_) {
            return -1;
        }

        std::lock_guard<std::mutex> lk(mutex_);
        robot_.edg_recv();

        return robot_.edg_get_stat(robot_id, joint, cart, ft_sensor, joint_torque);
    }

    /*
     * @brief 获取力矩传感器数据
     * @param type 数据类型 (1=actTorque)
     * @param data 输出: 力矩数据
     * @return ERR_SUCC 成功
     */
    errno_t get_torque_data(int type, TorqSensorData* data) {
        return robot_.get_torque_sensor_data(type, data);
    }

    /*
     * @brief EDG 关节空间伺服
     * @param robot_id 机械臂ID
     * @param target 目标关节角
     * @param mode 运动模式 (ABS/INCR)
     */
    errno_t edg_servo_j(unsigned char robot_id,
                        const JointValue& target,
                        MoveMode mode = ABS) {
        if (!initialized_) return -1;
        std::lock_guard<std::mutex> lk(mutex_);
        return robot_.edg_servo_j(robot_id, &target, mode);
    }

    /*
     * @brief EDG 笛卡尔空间伺服
     * @param robot_id 机械臂ID
     * @param target 目标笛卡尔位姿
     * @param mode 运动模式 (ABS/INCR)
     */
    errno_t edg_servo_p(unsigned char robot_id,
                        const CartesianPose& target,
                        MoveMode mode = ABS) {
        if (!initialized_) return -1;
        std::lock_guard<std::mutex> lk(mutex_);
        return robot_.edg_servo_p(robot_id, &target, mode);
    }

    /*
     * @brief EDG 关节空间伺服（带步数）
     * @param robot_id 机械臂ID
     * @param target 目标关节角
     * @param mode 运动模式
     * @param step_num 步数 (每步 8ms)
     */
    errno_t edg_servo_j_extend(unsigned char robot_id,
                               const JointValue& target,
                               MoveMode mode,
                               unsigned int step_num) {
        if (!initialized_) return -1;
        std::lock_guard<std::mutex> lk(mutex_);
        return robot_.edg_servo_j(robot_id, &target, mode, step_num);
    }

    /*
     * @brief EDG 笛卡尔空间伺服（带步数）
     */
    errno_t edg_servo_p_extend(unsigned char robot_id,
                               const CartesianPose& target,
                               MoveMode mode,
                               unsigned int step_num) {
        if (!initialized_) return -1;
        std::lock_guard<std::mutex> lk(mutex_);
        return robot_.edg_servo_p(robot_id, &target, mode, step_num);
    }

    bool is_initialized() const { return initialized_; }

private:
    JAKAZuRobot& robot_;
    bool initialized_;
    std::mutex mutex_;
};

#endif  // EDG_INTERFACE_HPP
