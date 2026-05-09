/*
 * File: force_controller.hpp
 * Purpose: 力控控制器 - 封装 JAKA 力控接口
 *
 * 使用方式:
 *   1. ForceController fc(robot);
 *   2. fc.enter_force_control();  // 进入力控
 *   3. ... 运动 ...
 *   4. fc.exit_force_control();   // 退出力控
 */

#ifndef FORCE_CONTROLLER_HPP
#define FORCE_CONTROLLER_HPP

#include <iostream>
#include "JAKAZuRobot.h"

class ForceController {
public:
    explicit ForceController(JAKAZuRobot& robot) : robot_(robot), enabled_(false) {}

    /*
     * @brief 使能力控模式
     * @return ERR_SUCC 成功
     */
    errno_t enable_force_control() {
        errno_t ret = robot_.set_ft_ctrl_mode(TRUE);
        if (ret != ERR_SUCC) {
            std::cerr << "[ForceController] set_ft_ctrl_mode failed: " << ret << std::endl;
            return ret;
        }
        enabled_ = true;
        std::cout << "[ForceController] Force control enabled" << std::endl;
        return ERR_SUCC;
    }

    /*
     * @brief 关闭力控模式
     */
    errno_t disable_force_control() {
        errno_t ret = robot_.set_ft_ctrl_mode(FALSE);
        if (ret != ERR_SUCC) {
            std::cerr << "[ForceController] disable force control failed: " << ret << std::endl;
        }
        enabled_ = false;
        std::cout << "[ForceController] Force control disabled" << std::endl;
        return ret;
    }

    /*
     * @brief 配置单轴导纳控制
     * @param axis 轴号 (0-5: x, y, z, rx, ry, rz)
     * @param enable 是否使能
     * @param ftUser 期望力/力矩 (N 或 Nm)
     * @param ftConstant 恒定力/力矩
     * @param ftRebound 回弹系数
     */
    errno_t config_admittance_axis(int axis, bool enable,
                                   double ftUser = 10.0,
                                   double ftConstant = 5.0,
                                   double ftRebound = 2.0) {
        return robot_.set_admit_ctrl_config(
            axis,
            enable ? 1 : 0,
            ftUser,
            ftConstant,
            0,      // ftNnormalTrack
            ftRebound
        );
    }

    /*
     * @brief 配置所有轴导纳控制（进入力控模式时调用）
     */
    errno_t config_all_admittance(double ftUser = 10.0,
                                  double ftConstant = 5.0,
                                  double ftRebound = 2.0) {
        errno_t ret = ERR_SUCC;
        for (int axis = 0; axis < 6; ++axis) {
            ret = config_admittance_axis(axis, true, ftUser, ftConstant, ftRebound);
            if (ret != ERR_SUCC) {
                std::cerr << "[ForceController] config_admittance_axis(" << axis << ") failed"
                          << std::endl;
                return ret;
            }
        }
        return ret;
    }

    /*
     * @brief 设置力控停止条件
     * @param max_force 各轴最大力/力矩限制
     */
    errno_t set_stop_condition(const FTxyz& max_force) {
        return robot_.set_compliance_condition(&max_force);
    }

    /*
     * @brief 使能导纳控制
     * @param enable true=使能, false=禁用
     */
    errno_t enable_admittance_ctrl(bool enable) {
        errno_t ret = robot_.enable_admittance_ctrl(enable ? 1 : 0);
        if (ret != ERR_SUCC) {
            std::cerr << "[ForceController] enable_admittance_ctrl(" << (enable?1:0)
                      << ") failed: " << ret << std::endl;
        }
        return ret;
    }

    /*
     * @brief 进入力控模式（完整序列）
     *        1. set_ft_ctrl_mode(TRUE)
     *        2. config_all_admittance
     *        3. set_compliance_condition
     *        4. enable_admittance_ctrl(1)
     */
    errno_t enter_force_control(double ftUser = 10.0,
                                double ftConstant = 5.0,
                                double ftRebound = 2.0,
                                double max_fx = 20.0,
                                double max_fy = 20.0,
                                double max_fz = 30.0,
                                double max_tx = 5.0,
                                double max_ty = 5.0,
                                double max_tz = 5.0) {
        std::cout << "[ForceController] Entering force control mode..." << std::endl;

        // 1. 使能力控模式
        errno_t ret = enable_force_control();
        if (ret != ERR_SUCC) return ret;

        // 2. 配置所有轴导纳控制
        ret = config_all_admittance(ftUser, ftConstant, ftRebound);
        if (ret != ERR_SUCC) return ret;

        // 3. 设置力控停止条件
        FTxyz stop_force;
        stop_force.fx = max_fx;
        stop_force.fy = max_fy;
        stop_force.fz = max_fz;
        stop_force.tx = max_tx;
        stop_force.ty = max_ty;
        stop_force.tz = max_tz;
        ret = set_stop_condition(stop_force);
        if (ret != ERR_SUCC) return ret;

        // 4. 使能导纳控制
        ret = enable_admittance_ctrl(true);
        if (ret != ERR_SUCC) return ret;

        std::cout << "[ForceController] Force control mode active" << std::endl;
        return ERR_SUCC;
    }

    /*
     * @brief 退出力控模式（完整序列）
     */
    errno_t exit_force_control() {
        std::cout << "[ForceController] Exiting force control mode..." << std::endl;

        errno_t ret1 = enable_admittance_ctrl(false);
        errno_t ret2 = disable_force_control();

        return (ret1 != ERR_SUCC) ? ret1 : ret2;
    }

    bool is_enabled() const { return enabled_; }

private:
    JAKAZuRobot& robot_;
    bool enabled_;
};

#endif  // FORCE_CONTROLLER_HPP
