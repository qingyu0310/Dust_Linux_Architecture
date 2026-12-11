/**
 * @file pitch_down.hpp
 * @author qingyu
 * @brief 下 pitch 力矩律：目标平滑 → 位置环 → 限位单向 → 输出取反
 * @version 0.7
 * @date 2026-12-10
 *
 * @copyright Copyright (c) 2026
 *
 * 从下位机 project/thread/gimbal/pitch/trd_pitch.cpp 的下 pitch 分支搬来，只搬"力矩怎么算"：
 * 量测与目标换成本机 PDO 反馈与壳层目标角，CAN 帧与使能序列仍在下位机。
 *
 * 本轴电机反馈与输出方向都与"逆时针为正"的关节系相反，两次取反都收在本类内：
 * 入参是 PDO 原始值，返回值直接进命令槽。
 */

#pragma once

#include <algorithm>
#include <cmath>
#include "algorithm/controller/pid/pid.hpp"
#include "algorithm/math/angle.hpp"
#include "topic/ecat_rx_pdo/ecat_rx_pdo.hpp"

namespace modules::gimbal
{

/**
 * @brief 下 pitch 控制器：五次多项式平滑目标角 + 位置环 + 限位单向出力
 */
class PitchDown
{
public:
    /**
     * @brief 配置
     */
    struct Config
    {
        float kp;            				// 位置环比例
        float kd;            				// 阻尼增益 N·m·s/rad，乘电机反馈角速度（不对位置做差分）
        float torque_max;    				// 力矩上限 N·m
        float position_min;  				// 关节角下限 rad（零位系）
        float position_max;  				// 关节角上限 rad（零位系）
        float zero_offset;   				// 零位标定：基准姿态下测得的关节角，控制用角 = 量测角 − 本值
    };

    void Init(const Config& config)
    {
        config_ = config;

        alg::pid::Pid::Config pid_config {};

        pid_config.kp     = config.kp;
        pid_config.kd     = 0.0f;   		// 微分不由位置环做：位置的 16 bit 量化台阶会在逐拍差分里变成假速度
        pid_config.outMax = config.torque_max;

        pid_.Init(pid_config);

        Reset();
    }

    /**
     * @brief 单拍：本槽原始反馈 + 目标关节角 → 本槽目标力矩
     *
     * 目标角先经五次多项式平滑成参考角，位置环修参考角与反馈角之差，
     * 阻尼项取电机反馈的角速度（不是位置的逐拍差分，量化台阶不进微分）；
     * 反馈或目标出现非有限值时清环，压在限位上还往外推时本拍不出力。
     *
     * @param motor  本槽电机反馈（PDO 原始值，未取反；只读 position 与 omega）
     * @param target 目标关节角 rad（零位系）
     * @param dt     本拍时间 s
     * @return 本槽目标力矩 N·m（PDO 原始方向，未取反）；不可用时为 0
     */
    float Compute(const topic::ecat_rx_pdo::GimbalFeedback& motor, float target, float dt)
    {
        // 量测取反后扣零位：zero_offset 是基准姿态下的读数，扣掉它该姿态即为 0°
        const float now = -motor.position - config_.zero_offset;

        if (!std::isfinite(now) || !std::isfinite(motor.omega) || !std::isfinite(target))
        {
            Reset();

            return 0.0f;
        }

        const float reference = curve_.Update(target, now, dt);
        const float error     = static_cast<float>(algorithm::math::normalize_radian_pm_pi(static_cast<double>(now - reference)));

        // 关节系角速度 = -omega（now = -position）；阻尼取 -kd·v，故为 +kd·omega
        float torque = pid_.Calc(0.0f, error, dt) + config_.kd * motor.omega;

        torque = std::clamp(torque, -config_.torque_max, config_.torque_max);

        // 压在限位上还往外推：本拍不出力并清位置环，目标回到范围内时曲线仍在原方向上
        const bool push_below_min = now <= config_.position_min && torque < 0.0f;
        const bool push_above_max = now >= config_.position_max && torque > 0.0f;

        if (push_below_min || push_above_max)
        {
            pid_.Reset();

            return 0.0f;
        }

        return -torque;   // 输出取反：回到 PDO 原始方向
    }

    /**
     * @brief 本轴是否已到达目标附近（上 pitch 的接管门禁用）
     *
     * 量测角与目标之差在 ±band 内即认为到位；量测非有限值时判为未到位。
     *
     * @param motor  本槽电机反馈（PDO 原始值，未取反）
     * @param target 目标关节角 rad（零位系）
     * @return true=已在目标附近（±kReachBand 内）
     */
    bool Reached(const topic::ecat_rx_pdo::GimbalFeedback& motor, float target) const
    {
        const float now = -motor.position - config_.zero_offset;

        return std::isfinite(now) && std::fabs(now - target) <= kReachBand;
    }

    void Reset()
    {
        pid_.Reset();
        curve_.Reset();
    }

private:
    /**
     * @brief 五次多项式目标曲线：按 kCurveDuration 把目标角平滑成参考角，
     *        重规划时保持参考角及其一、二阶导数连续
     */
    class Curve
    {
    public:
        /**
         * @brief 平滑一拍
         *
         * 首次运行时以当前角起步、直接输出当前角；目标角变化时按当前参考角的
         * 位置与一、二阶导数重算系数；走满时长后停在目标角上。
         *
         * @param target 目标角 rad
         * @param now    当前关节角 rad，首次运行时作为曲线起点
         * @param dt     本拍时间 s
         * @return 平滑后的参考角 rad
         */
        float Update(float target, float now, float dt)
        {
            if (!initialized_)
            {
                position_       = now;
                target_         = now;
                coefficient_[0] = now;
                initialized_    = true;
            }

            if (target != target_)
            {
                const float delta        = target - position_;
                const float velocity     = velocity_ * kCurveDuration;
                const float acceleration = acceleration_ * kCurveDuration * kCurveDuration;

                coefficient_[0] = position_;
                coefficient_[1] = velocity;
                coefficient_[2] =  0.5f * acceleration;
                coefficient_[3] =  10.0f * delta - 6.0f * velocity - 1.5f * acceleration;
                coefficient_[4] = -15.0f * delta + 8.0f * velocity + 1.5f * acceleration;
                coefficient_[5] =   6.0f * delta - 3.0f * velocity - 0.5f * acceleration;

                target_  = target;
                elapsed_ = 0.0f;
            }

            elapsed_ = std::min(elapsed_ + dt, kCurveDuration);

            if (elapsed_ >= kCurveDuration)
            {
                position_     = target_;
                velocity_     = 0.0f;
                acceleration_ = 0.0f;

                return position_;
            }

            const float u = elapsed_ / kCurveDuration;

            position_     =  coefficient_[0] + u * (coefficient_[1] + u * (coefficient_[2] + u * (coefficient_[3] + u * (coefficient_[4] + u * coefficient_[5]))));
            velocity_     = (coefficient_[1] + u * (2.0f * coefficient_[2] + u * (3.0f * coefficient_[3] + u * (4.0f * coefficient_[4] + u * 5.0f * coefficient_[5])))) / kCurveDuration;
            acceleration_ = (2.0f * coefficient_[2] + u * (6.0f * coefficient_[3] + u * (12.0f * coefficient_[4] + u * 20.0f * coefficient_[5]))) / (kCurveDuration * kCurveDuration);

            return position_;
        }

        void Reset()
        {
            *this = {};
        }

    private:
        float position_     = 0.0f;   				// 参考角
        float velocity_     = 0.0f;   				// 参考角的一阶导
        float acceleration_ = 0.0f;   				// 参考角的二阶导
        float target_       = 0.0f;   				// 当前曲线的终点
        float elapsed_      = 0.0f;   				// 本段曲线已走时长
        float coefficient_[6] {};     				// 多项式系数
        bool  initialized_  = false;  				// 是否已用当前角起步
    };

    static constexpr float kCurveDuration = 2.0f;              			// 目标平滑时长 s
	static constexpr float kDegToRad 	  = 0.017453292519943295f;
    static constexpr float kReachBand     = 10.f * kDegToRad;     		// 到位判据 ±5°（rad），上 pitch 接管门禁用

    Config        config_ {};   										// 静态配置，Init 后不变
    alg::pid::Pid pid_    {};      										// 位置环
    Curve         curve_  {};    										// 目标平滑
};

} // namespace modules::gimbal
