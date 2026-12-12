/**
 * @file yaw_axis.hpp
 * @author qingyu
 * @brief 云台大/小 Yaw 轴子类（LQR + ESO）与大小 Yaw 协同分配器（小 yaw 优先，超软限再推大 yaw）
 * @version 3.0
 * @date 2026-12-12
 *
 * @copyright Copyright (c) 2026
 */

#pragma once

#include <algorithm>
#include <cmath>
#include <Eigen/Dense>
#include "algorithm/controller/lqr/lqr.hpp"
#include "algorithm/math/angle.hpp"
#include "algorithm/observer/eso/eso.hpp"
#include "modules/motor/dm_motor.hpp"

namespace modules::gimbal
{

/**
 * @brief 大小 yaw 协同分配器：世界角分配 + 小轴软限
 *
 * 小 yaw 软限（±40°）内大 yaw 参考保持不动，全部由小 yaw 快速响应；
 * 仅当需求超出小 yaw 软限时，才把超出部分推给大 yaw 参考。
 */
class YawCoop
{
public:
    static constexpr float kYawRateLimitRad   = 3.141592653589793f;              // 遥控打满世界角速度 rad/s
    static constexpr float kSmallSoftLimitRad = 40.0f * 0.017453292519943295f;   // 小 yaw 软限 ±40°

    void Init(float big_joint, float world_yaw)
    {
        world_ref_ = Wrap(world_yaw);
        big_ref_   = Wrap(big_joint);
        ready_     = true;
    }

    void Reset()
    {
        ready_ = false;
    }

    bool Ready() const
    {
        return ready_;
    }

    void SetWorldTarget(float world_yaw_rad)
    {
        world_ref_ = Wrap(world_yaw_rad);
    }

    float WorldTarget() const
    {
        return world_ref_;
    }

    void Update(float remote_yaw,
                float world_yaw,
                float big_joint,
                float small_joint,
                float dt,
                float& big_target,
                float& small_target,
                float& world_target)
    {
        world_ref_ = Wrap(world_ref_ + remote_yaw * kYawRateLimitRad * dt);

        // 底盘朝向：IMU 世界角减两轴关节角
        const float base     = Wrap(world_yaw - big_joint - small_joint);
        const float body_ref = Wrap(world_ref_ - base);

        // 目标需求给到小轴；超出软限的部分推给大轴参考
        const float small_required  = Wrap(body_ref - big_ref_);
        const float small_allocated = std::clamp(small_required, -kSmallSoftLimitRad, kSmallSoftLimitRad);
        const float excess          = small_required - small_allocated;

        if (excess != 0.0f)
        {
            big_ref_ = Wrap(big_ref_ + excess);
        }

        big_target   = big_ref_;
        small_target = small_allocated;
        world_target = world_ref_;
    }

private:
    static float Wrap(float rad)
    {
        return static_cast<float>(algorithm::math::normalize_radian_pm_pi(static_cast<double>(rad)));
    }

    float world_ref_ = 0.0f;   // 世界目标角 rad
    float big_ref_   = 0.0f;   // 大 yaw 参考关节角 rad
    bool  ready_     = false;  // 是否已用当前姿态初始化
};

/**
 * @brief 大 yaw 每拍额外输入
 */
struct BigYawInput
{
    float big_world_yaw = 0.0f;   // 大 yaw 承载的世界角（world_yaw - small_joint）rad
    float target        = 0.0f;   // 目标世界角（world_target - small_target）rad
    float dither        = 0.0f;   // 环内力矩叠加激励 N·m
};

/**
 * @brief 大 yaw 控制器：LQR(2,1) + 三阶 LESO（基于 1 kHz 电机角无延时估计扰动/静摩擦）
 */
class BigYaw : public motor::DmMotor<BigYaw, BigYawInput>
{
public:
    struct Config
    {
        motor::MotorConfig motor;            // name / direction / zero_offset / torque_max
        float lqr_k[2];                      // LQR 增益 K=[角度项, 角速度项]
        float eso_bandwidth;                 // LESO 带宽 ωo rad/s（<=0 旁路）
        float eso_b0;                        // 控制增益 1/J_big
        float speed_thresh  = 0.05f;         // 零速判据 rad/s
        float deadband      = 0.0f;          // 角度误差死区 rad
        float freeze_div    = 1.0f;          // 停住时 ESO 降频倍数
    };

    void Init(const Config& config)
    {
        config_ = config;
        Configure(config.motor);

        Eigen::Matrix<float, 1, 2> gain;
        gain << config.lqr_k[0], config.lqr_k[1];
        lqr_.SetGain(gain);

        Reset();
    }

    float OnCompute(const motor::Joint& joint, const BigYawInput& in, float dt)
    {
        if (!std::isfinite(in.big_world_yaw) || !std::isfinite(in.target))
        {
            Reset();
            return 0.0f;
        }

        if (!pos_ready_)
        {
            prev_raw_  = joint.position;
            unwrapped_ = joint.position;
            pos_ready_ = true;
        }
        unwrapped_ += Wrap(joint.position - prev_raw_);
        prev_raw_   = joint.position;

        float disturbance = 0.0f;
        if (config_.eso_bandwidth > 0.0f)
        {
            if (!eso_ready_)
            {
                eso_.Init(config_.eso_bandwidth, dt, config_.eso_b0);
                eso_ready_ = true;
            }

            if (std::fabs(joint.omega) >= config_.speed_thresh || ++standstill_div_ >= config_.freeze_div)
            {
                standstill_div_ = 0.0f;
                disturbance     = eso_.Update(unwrapped_, last_torque_);
            }
            else
            {
                disturbance = eso_.GetDisturbance();
            }
        }

        float error = Wrap(in.big_world_yaw - in.target);
        if (std::fabs(error) <= config_.deadband)
        {
            error = 0.0f;
        }

        alg::lqr::Lqr<2, 1>::State state;
        state << error, joint.omega;

        const float torque = Clamp(lqr_.Calc(state)(0, 0) - disturbance / config_.eso_b0 + in.dither);
        last_torque_       = torque;

        return torque;
    }

    void OnReset()
    {
        eso_.Reset();
        pos_ready_      = false;
        eso_ready_      = false;
        last_torque_    = 0.0f;
        standstill_div_ = 0.0f;
    }

private:
    static float Wrap(float rad)
    {
        return static_cast<float>(algorithm::math::normalize_radian_pm_pi(static_cast<double>(rad)));
    }

    Config                config_ {};
    alg::lqr::Lqr<2, 1>   lqr_ {};
    alg::observer::Eso<3> eso_ {};
    float                 prev_raw_       = 0.0f;
    float                 unwrapped_      = 0.0f;
    float                 last_torque_    = 0.0f;
    float                 standstill_div_ = 0.0f;
    bool                  pos_ready_      = false;
    bool                  eso_ready_      = false;
};

/**
 * @brief 小 yaw 每拍额外输入
 */
struct SmallYawInput
{
    float world_yaw = 0.0f;   // IMU 世界偏航角 rad
    float target    = 0.0f;   // 目标世界偏航角 rad
    float dither    = 0.0f;   // 环内力矩叠加激励 N·m
};

/**
 * @brief 小 yaw 控制器：LQR(2,1) + 可选三阶 LESO + 零延时摩擦前馈 + 关节限位保护
 */
class SmallYaw : public motor::DmMotor<SmallYaw, SmallYawInput>
{
public:
    struct Config
    {
        motor::MotorConfig motor;            // name / direction / zero_offset / torque_max
        float lqr_k[2];                      // LQR 增益 K=[角度项, 角速度项]
        float eso_bandwidth;                 // LESO 带宽 ωo rad/s（<=0 旁路）
        float eso_b0;                        // 控制增益 1/J_small
        float position_min;                  // 关节角下限 rad（零位系）
        float position_max;                  // 关节角上限 rad（零位系）
        float speed_thresh  = 0.05f;         // 零速判据 rad/s
        float deadband      = 0.0f;          // 角度误差死区 rad
        float freeze_div    = 1.0f;          // 停住时 ESO 降频倍数
        float fric_coulomb  = 0.0f;          // 零延时库仑摩擦前馈 N·m
        float fric_smooth   = 0.8f;          // 摩擦平滑速度尺度 rad/s
    };

    void Init(const Config& config)
    {
        config_ = config;
        Configure(config.motor);

        Eigen::Matrix<float, 1, 2> gain;
        gain << config.lqr_k[0], config.lqr_k[1];
        lqr_.SetGain(gain);

        Reset();
    }

    float OnCompute(const motor::Joint& joint, const SmallYawInput& in, float dt)
    {
        if (!std::isfinite(in.world_yaw) || !std::isfinite(in.target))
        {
            Reset();
            return 0.0f;
        }

        if (!pos_ready_)
        {
            prev_raw_  = in.world_yaw;
            unwrapped_ = in.world_yaw;
            pos_ready_ = true;
        }
        unwrapped_ += Wrap(in.world_yaw - prev_raw_);
        prev_raw_   = in.world_yaw;

        float disturbance = 0.0f;
        if (config_.eso_bandwidth > 0.0f)
        {
            if (!eso_ready_)
            {
                eso_.Init(config_.eso_bandwidth, dt, config_.eso_b0);
                eso_ready_ = true;
            }

            if (std::fabs(joint.omega) >= config_.speed_thresh || ++standstill_div_ >= config_.freeze_div)
            {
                standstill_div_ = 0.0f;
                disturbance     = eso_.Update(unwrapped_, last_torque_);
            }
            else
            {
                disturbance = eso_.GetDisturbance();
            }
        }

        float error = Wrap(in.world_yaw - in.target);
        if (std::fabs(error) <= config_.deadband)
        {
            error = 0.0f;
        }

        alg::lqr::Lqr<2, 1>::State state;
        state << error, joint.omega;

        const float fric = (config_.fric_smooth > 0.0f)
                         ? config_.fric_coulomb * std::tanh(joint.omega / config_.fric_smooth)
                         : 0.0f;

        const float torque = Clamp(lqr_.Calc(state)(0, 0) - disturbance / config_.eso_b0 + fric + in.dither);

        if (PushingOutOfLimit(joint.position, torque, config_.position_min, config_.position_max))
        {
            Reset();
            return 0.0f;
        }

        last_torque_ = torque;

        return torque;
    }

    void OnReset()
    {
        eso_.Reset();
        pos_ready_      = false;
        eso_ready_      = false;
        last_torque_    = 0.0f;
        standstill_div_ = 0.0f;
    }

private:
    static float Wrap(float rad)
    {
        return static_cast<float>(algorithm::math::normalize_radian_pm_pi(static_cast<double>(rad)));
    }

    Config                config_ {};
    alg::lqr::Lqr<2, 1>   lqr_ {};
    alg::observer::Eso<3> eso_ {};
    float                 prev_raw_       = 0.0f;
    float                 unwrapped_      = 0.0f;
    float                 last_torque_    = 0.0f;
    float                 standstill_div_ = 0.0f;
    bool                  pos_ready_      = false;
    bool                  eso_ready_      = false;
};

} // namespace modules::gimbal
