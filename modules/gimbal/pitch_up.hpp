/**
 * @file pitch_up.hpp
 * @author qingyu
 * @brief 上 pitch 力矩律：IMU 俯仰角环 + 重力前馈 + 限位单向
 * @version 0.3
 * @date 2026-12-10
 *
 * @copyright Copyright (c) 2026
 *
 * 从下位机 project/thread/gimbal/pitch/trd_pitch.cpp 的上 pitch 分支搬来，只搬"力矩怎么算"：
 * 量测换成本机 PDO 反馈（下位机已随 TxPDO 传来的 IMU 俯仰角），CAN 帧与使能序列仍在下位机。
 *
 * 本轴电机反馈与输出方向都与"逆时针为正"的关节系一致，不做取反；
 * 控制量是 IMU 俯仰角（不是电机编码器角），所以不扣零位。
 */

#pragma once

#include <algorithm>
#include <cmath>
#include "algorithm/controller/pid/pid.hpp"
#include "algorithm/math/angle.hpp"
#include "topic/ecat_rx_pdo/ecat_rx_pdo.hpp"

namespace modules::gimbal
{

constexpr float kDegToRad = 0.017453292519943295f;   // 度 → 弧度（PDO 的 IMU 角度字段单位为度）

/**
 * @brief 上 pitch 控制器：IMU 俯仰角环 + 重力前馈 + 限位单向出力
 */
class PitchUp
{
public:
    /**
     * @brief 配置
     */
    struct Config
    {
        float kp;            // 位置环比例
        float kd;            // 阻尼增益 N·m·s/rad，乘电机反馈角速度（不对角度做差分）
        float torque_max;    // 力矩上限 N·m
        float position_min;  // 俯仰角下限 rad
        float position_max;  // 俯仰角上限 rad
        float gravity_sin;   // 重力前馈 sin 系数 N·m
        float gravity_cos;   // 重力前馈 cos 系数 N·m
    };

    void Init(const Config& config)
    {
        config_ = config;

        alg::pid::Pid::Config pid_config {};

        pid_config.kp     = config.kp;
        pid_config.kd     = 0.0f;   // 微分不由位置环做：逐拍差分会把量测噪声放大成力矩脉冲
        pid_config.outMax = config.torque_max;

        pid_.Init(pid_config);

        Reset();
    }

    /**
     * @brief 单拍：IMU 反馈 + 本槽电机反馈 + 目标俯仰角 → 本槽目标力矩
     *
     * 位置环修目标角与 IMU 俯仰角之差，再叠加重力前馈与阻尼；
     * 任一输入非有限值时清环，压在限位上还往外推时本拍不出力。
     *
     * @param imu    本帧 IMU 反馈（PDO 原始值；只读 pitch，单位为度）
     * @param motor  本槽电机反馈（PDO 原始值；只读 omega）
     * @param target 目标俯仰角 rad
     * @param dt     本拍时间 s
     * @return 本槽目标力矩 N·m（PDO 原始方向）；不可用时为 0
     */
    float Compute(const topic::ecat_rx_pdo::ImuFeedback& imu, const topic::ecat_rx_pdo::GimbalFeedback& motor, float target, float dt)
    {
        const float now = imu.pitch * kDegToRad;   // 下位机发的是度，换算成 rad

        if (!std::isfinite(now) || !std::isfinite(motor.omega) || !std::isfinite(target))
        {
            Reset();

            return 0.0f;
        }

        // 重力前馈：按当前俯仰角给出抵消重力矩所需力矩
        const float gravity = config_.gravity_sin * std::sin(now) + config_.gravity_cos * std::cos(now);
        const float error   = static_cast<float>(algorithm::math::normalize_radian_pm_pi(static_cast<double>(now - target)));

        // 阻尼：本轴量测是 IMU 俯仰角（不取反），d(now)/dt 与电机 omega 同号，故取 -kd·omega
        float torque = pid_.Calc(0.0f, error, dt) - config_.kd * motor.omega + gravity;

        torque = std::clamp(torque, -config_.torque_max, config_.torque_max);

        // 压在限位上还往外推：本拍不出力并清位置环，目标回到范围内再出力
        const bool push_below_min = now <= config_.position_min && torque < 0.0f;
        const bool push_above_max = now >= config_.position_max && torque > 0.0f;

        if (push_below_min || push_above_max)
        {
            pid_.Reset();

            return 0.0f;
        }

        return torque;   // 本轴方向与关节系一致，不取反
    }

    void Reset()
    {
        pid_.Reset();
    }

private:
    Config        config_ {};   // 静态配置，Init 后不变
    alg::pid::Pid pid_ {};      // 位置环
};

} // namespace modules::gimbal
