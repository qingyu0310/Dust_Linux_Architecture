/**
 * @file pitch_down.hpp
 * @author qingyu
 * @brief 下 pitch 力矩律：目标平滑 → 位置环 → 限位单向（关节系）
 * @version 1.0
 * @date 2026-12-11
 *
 * @copyright Copyright (c) 2026
 *
 * 安装方向与零位由父类 `DmMotor::ToJoint/ToDrive` 处理，本类只写关节系控制律：
 *   五次多项式平滑目标 → 位置环 + 阻尼（电机反馈角速度）→ 限幅 → 限位单向。
 */

#pragma once

#include <cmath>
#include "algorithm/controller/pid/pid.hpp"
#include "algorithm/math/angle.hpp"
#include "algorithm/trajectory/curve.hpp"
#include "modules/motor/dm_motor.hpp"

namespace modules::gimbal
{

/**
 * @brief 下 pitch 每拍额外输入
 */
struct PitchDownInput
{
    float target = 0.0f;   // 目标关节角 rad（零位系）
    float dither = 0.0f;   // 环内力矩叠加激励 N·m（关节系，辨识用）
};

/**
 * @brief 下 pitch 控制器：五次多项式平滑目标角 + 位置环 + 限位单向出力
 */
class PitchDown : public motor::DmMotor<PitchDown, PitchDownInput>
{
public:
    /**
     * @brief 配置
     */
    struct Config
    {
        motor::MotorConfig motor;            // name / direction / zero_offset / torque_max
        float kp;                            // 位置环比例
        float ki;                            // 位置环积分
        float kd;                            // 阻尼增益 N·m·s/rad（乘关节系角速度）
        float i_max;                         // 积分输出上限 N·m（0=无限制）
        float i_separate;                    // 积分分离阈值 rad（|error|>=此值清积分）
        float position_min;                  // 关节角下限 rad（零位系）
        float position_max;                  // 关节角上限 rad（零位系）
        float curve_duration;                // 目标平滑时长 s
        float reach_band;                    // 到位判据 ±band rad（上 pitch 接管门禁用）
        float gravity_cos = 0.0f;            // 重力前馈 cos(q) 系数 N·m
        float gravity_sin = 0.0f;            // 重力前馈 sin(q) 系数 N·m
    };

    void Init(const Config& config)
    {
        config_ = config;
        Configure(config.motor);

        alg::pid::Pid::Config pid_config {};

        pid_config.kp              = config.kp;
        pid_config.ki              = config.ki;
        pid_config.kd              = 0.0f;   		// 微分不由位置环做：位置的 16 bit 量化台阶会在逐拍差分里变成假速度
        pid_config.iOutMax         = config.i_max;
        pid_config.iSeparateThresh = config.i_separate;
        pid_config.outMax          = Motor().torque_max;

        pid_.Init(pid_config);
        curve_.Init(config.curve_duration);

        Reset();
    }

    /**
     * @brief 运行时更新关节软限位（标定后调用）
     */
    void SetLimits(float min_rad, float max_rad)
    {
        config_.position_min = min_rad;
        config_.position_max = max_rad;
    }

    float MinPosition() const { return config_.position_min; }
    float MaxPosition() const { return config_.position_max; }

    /**
     * @brief 本轴是否已到达目标附近（上 pitch 的接管门禁用）
     * @param joint  关节系量测
     * @param target 目标关节角 rad
     * @return true=已在目标 ±reach_band 内
     */
    bool Reached(const motor::Joint& joint, float target) const
    {
        return std::isfinite(joint.position) && std::fabs(joint.position - target) <= config_.reach_band;
    }

    /**
     * @brief 关节系控制律
     * @param joint 关节系量测（方向已对齐、零位已扣）
     * @param in    目标关节角
     * @param dt    控制周期 s
     * @return 关节系目标力矩 N·m
     */
    float OnCompute(const motor::Joint& joint, const PitchDownInput& in, float dt)
    {
        const float reference = curve_.Update(in.target, joint.position, dt);
        const float error     = static_cast<float>(algorithm::math::normalize_radian_pm_pi(static_cast<double>(joint.position - reference)));

        const float gravity = config_.gravity_cos * std::cos(joint.position) + config_.gravity_sin * std::sin(joint.position);

        float torque = pid_.Calc(0.0f, error, dt) - config_.kd * joint.omega + gravity + in.dither;
        torque = Clamp(torque);

        // 限位判据与 joint.position 同在关节系
        if (PushingOutOfLimit(joint.position, torque, config_.position_min, config_.position_max))
        {
            pid_.Reset();   // 原行为：只清位置环，不清曲线

            return 0.0f;
        }

        return torque;
    }

    void OnReset()
    {
        pid_.Reset();
        curve_.Reset();
    }

private:
    Config                          config_ {};   // 静态配置，Init 后不变
    alg::pid::Pid                   pid_    {};   // 位置环
    algorithm::trajectory::Curve    curve_  {};   // 目标平滑
};

} // namespace modules::gimbal
