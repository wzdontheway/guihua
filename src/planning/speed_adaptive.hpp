/*
 * File: speed_adaptive.hpp
 * Purpose: 速度自适应模块 - 根据距离动态调整速度
 *
 * 速度策略:
 *   distance > threshold_high  →  high_speed (高速接近)
 *   threshold_mid < distance ≤ threshold_high → 线性插值
 *   threshold_low < distance ≤ threshold_mid →  low_speed (低速接近)
 *   distance ≤ threshold_low →  force_control 阈值 (极低速 + 力控准备)
 */

#ifndef SPEED_ADAPTIVE_HPP
#define SPEED_ADAPTIVE_HPP

#include <cmath>

class SpeedAdaptive {
public:
    struct Config {
        double high_speed;
        double mid_speed;
        double low_speed;
        double force_ctrl_speed;
        double threshold_high;
        double threshold_mid;
        double threshold_low;

        Config()
            : high_speed(80.0), mid_speed(30.0), low_speed(10.0), force_ctrl_speed(3.0),
              threshold_high(200.0), threshold_mid(100.0), threshold_low(50.0) {}
    };

    explicit SpeedAdaptive(const Config& config = Config()) : config_(config) {}

    /*
     * @brief 根据距离计算自适应速度
     * @param distance_to_target 目标距离 (mm)
     * @return 自适应速度 (mm/s)
     */
    double compute_adaptive_speed(double distance_to_target) const {
        if (distance_to_target > config_.threshold_high) {
            // 远距离: 高速
            return config_.high_speed;
        } else if (distance_to_target > config_.threshold_mid) {
            // 中距离: 线性插值 (high → mid)
            double ratio = (distance_to_target - config_.threshold_mid) /
                           (config_.threshold_high - config_.threshold_mid);
            return config_.mid_speed + (config_.high_speed - config_.mid_speed) * ratio;
        } else if (distance_to_target > config_.threshold_low) {
            // 近距离: 低速
            return config_.low_speed;
        } else {
            // 极近距离: 力控速度
            return config_.force_ctrl_speed;
        }
    }

    /*
     * @brief 获取当前阶段描述
     */
    const char* get_phase_description(double distance_to_target) const {
        if (distance_to_target > config_.threshold_high) {
            return "APPROACH (高速接近)";
        } else if (distance_to_target > config_.threshold_mid) {
            return "APPROACH (中速过渡)";
        } else if (distance_to_target > config_.threshold_low) {
            return "INSERT (低速接近)";
        } else {
            return "FORCE_CONTROL (力控插入)";
        }
    }

    /*
     * @brief 判断是否应该进入力控阶段
     */
    bool should_enter_force_control(double distance_to_target, double contact_force = 0.0,
                                    double force_threshold = 15.0) const {
        return distance_to_target <= config_.threshold_low || contact_force >= force_threshold;
    }

    /*
     * @brief 判断是否完成接近阶段
     */
    bool is_approach_complete(double distance_to_target) const {
        return distance_to_target <= config_.threshold_mid;
    }

    const Config& config() const { return config_; }
    Config& config() { return config_; }

private:
    Config config_;
};

// 预设配置：安全抓取
namespace PresetProfiles {
    inline SpeedAdaptive::Config safe_grasp() {
        SpeedAdaptive::Config cfg;
        cfg.high_speed = 60.0;
        cfg.mid_speed = 20.0;
        cfg.low_speed = 5.0;
        cfg.force_ctrl_speed = 2.0;
        cfg.threshold_high = 150.0;
        cfg.threshold_mid = 80.0;
        cfg.threshold_low = 30.0;
        return cfg;
    }

    // 快速抓取
    inline SpeedAdaptive::Config fast_grasp() {
        SpeedAdaptive::Config cfg;
        cfg.high_speed = 100.0;
        cfg.mid_speed = 40.0;
        cfg.low_speed = 15.0;
        cfg.force_ctrl_speed = 5.0;
        cfg.threshold_high = 250.0;
        cfg.threshold_mid = 100.0;
        cfg.threshold_low = 50.0;
        return cfg;
    }
}

#endif  // SPEED_ADAPTIVE_HPP
