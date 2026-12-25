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
#include "algorithm/filter/low_pass/low_pass_filter.hpp"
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
    static constexpr float kYawRateLimitRad    = 3.141592653589793f;              // 遥控打满世界角速度 rad/s
    static constexpr float kSmallSoftLimitRad  = 30.0f * 0.017453292519943295f;   // 小 yaw 满额软限 ±30°（留足 ±45° 缓冲）
    static constexpr float kDownPitchFullRad   = 45.0f * 0.017453292519943295f;   // 下 pitch >= 45° 时小 yaw 软限满额，0° 时为 0°

    void Init(float big_joint, float world_yaw)
    {
        world_ref_  = Wrap(world_yaw);
        big_ref_    = Wrap(big_joint);
        base_ready_ = false;
        base_lpf_.Reset(0.0f);
        big_vel_lpf_.Reset(0.0f);
        ready_      = true;
    }

    void Reset()
    {
        ready_      = false;
        base_ready_ = false;
        base_lpf_.Reset(0.0f);
        big_vel_lpf_.Reset(0.0f);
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

    /**
     * @brief 协同分配器每拍输入
     */
    struct Input
    {
        float remote_yaw      = 0.0f;    // 遥控 yaw 轴归一化输入 [-1, 1]
        float world_yaw       = 0.0f;    // IMU 世界偏航角 rad
        float big_joint       = 0.0f;    // 大 yaw 关节角 rad
        float small_joint     = 0.0f;    // 小 yaw 关节角 rad
        float down_pitch      = 0.0f;    // 下 pitch 关节角 rad
        float dt              = 0.0f;    // 周期 s
        bool  lock_small_zero = false;   // 是否强制锁小 yaw 回零
        float chassis_omega   = 0.0f;    // 底盘编码器实测自转角速度 rad/s（前馈抵消底盘旋转）
    };

    /**
     * @brief 协同分配器每拍输出
     */
    struct Output
    {
        float big_target   = 0.0f;   // 大 yaw 目标关节角 rad
        float big_vel      = 0.0f;   // 大 yaw 参考角速度 rad/s
        float small_target = 0.0f;   // 小 yaw 分配偏移角 rad
        float world_target = 0.0f;   // 世界目标偏航角 rad
    };

    Output Update(const Input& in)
    {
        world_ref_ = Wrap(world_ref_ + in.remote_yaw * kYawRateLimitRad * in.dt);

        // 底盘朝向：暂时屏蔽大 yaw 主动抵消底盘旋转，仅保留超软限溢出推大 yaw
        const float base = Wrap(in.world_yaw - in.big_joint - in.small_joint);
        // if (!base_ready_)
        // {
        //     prev_base_  = base;
        //     base_ready_ = true;
        // }
        // const float raw_delta_base = Wrap(base - prev_base_);
        // prev_base_                 = base;
        // const float ff_delta_base  = in.chassis_omega * in.dt;
        // const float slip_delta     = Wrap(raw_delta_base - ff_delta_base);
        // const float comp_slip      = base_lpf_.Update(slip_delta, in.dt);

        const float body_ref = Wrap(world_ref_ - base);

        // 小 yaw 软限随下 pitch 角度线性变化：0° → 0°，≥45° → ±30°；抬升/下降未到位时强制锁 0°
        const float limit_scale = in.lock_small_zero ? 0.0f : std::clamp(in.down_pitch / kDownPitchFullRad, 0.0f, 1.0f);
        const float soft_limit  = kSmallSoftLimitRad * limit_scale;

        // 目标需求给到小轴；超出当前动态软限的部分推给大轴参考
        // const float pre_big_ref     = Wrap(big_ref_ - ff_delta_base - comp_slip);
        const float small_required  = Wrap(body_ref - big_ref_);
        const float small_allocated = std::clamp(small_required, -soft_limit, soft_limit);
        const float excess          = small_required - small_allocated;
        // const float big_step        = -ff_delta_base - comp_slip + excess;

        if (excess != 0.0f)
        {
            big_ref_ = Wrap(big_ref_ + excess);
        }
        const float raw_extra_vel = (in.dt > 1e-5f) ? (excess / in.dt) : 0.0f;
        const float big_vel       = big_vel_lpf_.Update(raw_extra_vel, in.dt);

        return Output { big_ref_, big_vel, small_allocated, world_ref_ };
    }

private:
    static float Wrap(float rad)
    {
        return static_cast<float>(algorithm::math::normalize_radian_pm_pi(static_cast<double>(rad)));
    }

    float                                    world_ref_  = 0.0f;        // 世界目标角 rad
    float                                    big_ref_    = 0.0f;        // 大 yaw 参考关节角 rad
    float                                    prev_base_  = 0.0f;        // 上一拍底盘朝向 rad
    algorithm::filter::CascadeLowPass<2>     base_lpf_    { 1.0f };     // 打滑残差两级 1 Hz 低通（只修慢漂，避开 3 Hz 机架晃动自激）
    algorithm::filter::FirstOrderLowPass     big_vel_lpf_ { 12.0f };    // 超限/打滑参考速度 12 Hz 低通（压 9~11 Hz 耦合微振）
    bool                                     base_ready_  = false;      // 是否已记录上一拍底盘朝向
    bool  ready_      = false;  // 是否已用当前姿态初始化
};

/**
 * @brief 大 yaw 每拍额外输入
 */
struct BigYawInput
{
    float big_world_yaw      = 0.0f;   // 大 yaw 承载的世界角（world_yaw - small_joint）rad
    float target             = 0.0f;   // 目标世界角（world_target - small_target）rad
    float big_world_omega    = 0.0f;   // 大 yaw 世界角速度（-gyro_z - small_omega）rad/s
    float small_joint_torque = 0.0f;   // 小 yaw 关节系出力 N·m（用于反作用前馈抵消）
    float dither             = 0.0f;   // 环内力矩叠加激励 N·m
    float target_vel         = 0.0f;   // 大 yaw 参考角速度 rad/s（由协同器直接给出）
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
        float notch_hz      = 12.5f;         // 速度反馈陷波中心频率 Hz（<=0 关闭，消 12.5 Hz 耦合共振）
        float notch_q       = 2.5f;          // 陷波品质因数 Q
        float omega_lpf_hz  = 40.0f;         // 速度反馈一阶低通截止频率 Hz（<=0 关闭，压 12-bit 量化台阶）
        float fric_coulomb  = 0.0f;          // 库仑摩擦前馈 N·m
        float fric_smooth   = 0.5f;          // 摩擦平滑速度尺度 rad/s
        float ff_vel          = 0.0f;          // 目标角速度前馈 N·m/(rad/s)（抵消 kd·ω 跟随滞后）
        float ff_acc          = 1.0f;          // 角加速度前馈比例（乘以 vision_acc / eso_b0 = J·α）
        float ff_react        = 0.0f;          // 小 yaw 反作用力矩前馈系数（0~1，抵消小 yaw 加速反推）
        float target_vel_max    = 8.0f;          // 目标微分角速度限幅 rad/s
        float target_vel_lpf_hz = 25.0f;         // 目标微分角速度低通截止频率 Hz
        float target_acc_max    = 40.0f;         // 目标微分角加速度限幅 rad/s²
        float target_acc_lpf_hz = 12.0f;         // 目标微分角加速度低通截止频率 Hz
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
        if (!std::isfinite(in.big_world_yaw) || !std::isfinite(in.target) || !std::isfinite(in.big_world_omega))
        {
            Reset();
            return 0.0f;
        }

        if (!unwrap_.ready)
        {
            unwrap_.prev      = joint.position;
            unwrap_.unwrapped = joint.position;
            unwrap_.ready     = true;
        }
        unwrap_.unwrapped += Wrap(joint.position - unwrap_.prev);
        unwrap_.prev       = joint.position;

        float disturbance = 0.0f;
        if (config_.eso_bandwidth > 0.0f)
        {
            if (!eso_state_.ready)
            {
                eso_.Init(config_.eso_bandwidth, dt, config_.eso_b0);
                eso_state_.ready = true;
            }

            if (std::fabs(joint.omega) >= config_.speed_thresh || ++eso_state_.standstill_div >= config_.freeze_div)
            {
                eso_state_.standstill_div = 0.0f;
                disturbance               = eso_.Update(unwrap_.unwrapped, eso_state_.last_torque);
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

        const float omega_filt = FilterOmega(in.big_world_omega, dt);

        const float ref_vel = (config_.target_vel_max > 0.0f)
                                  ? std::clamp(in.target_vel, -config_.target_vel_max, config_.target_vel_max)
                                  : in.target_vel;
        if (!target_vel_.ready)
        {
            target_vel_.prev_vel = ref_vel;
            target_vel_.ready    = true;
        }
        const float raw_acc = (dt > 1e-5f) ? (ref_vel - target_vel_.prev_vel) / dt : 0.0f;
        const float clamped_acc = (config_.target_acc_max > 0.0f)
                                      ? std::clamp(raw_acc, -config_.target_acc_max, config_.target_acc_max)
                                      : raw_acc;
        target_vel_.prev_vel = ref_vel;
        target_vel_.acc_lpf.SetCutoffHz(config_.target_acc_lpf_hz);
        const float target_acc = target_vel_.acc_lpf.Update(clamped_acc, dt);
        const float acc_ff     = (config_.eso_b0 > 0.0f) ? (config_.ff_acc * target_acc / config_.eso_b0) : 0.0f;

        const float ff = config_.ff_vel * ref_vel + acc_ff + config_.ff_react * in.small_joint_torque;
        const float fric = (config_.fric_smooth > 0.0f) ? config_.fric_coulomb * std::tanh(joint.omega / config_.fric_smooth) : 0.0f;

        alg::lqr::Lqr<2, 1>::State state;
        state << error, omega_filt;

        const float raw_torque = lqr_.Calc(state)(0, 0) - disturbance / config_.eso_b0 + ff + fric + in.dither;
        const float torque     = Clamp(NotchTorque(raw_torque, dt));
        eso_state_.last_torque = torque;

        return torque;
    }

    void SetFeedforward(float ff_vel, float ff_acc)
    {
        if (std::isfinite(ff_vel))
        {
            config_.ff_vel = std::clamp(ff_vel, 0.0f, 1.5f);
        }
        if (std::isfinite(ff_acc))
        {
            config_.ff_acc = std::clamp(ff_acc, 0.0f, 5.0f);
        }
    }

    void OnReset()
    {
        eso_.Reset();
        unwrap_     = UnwrapState {};
        eso_state_  = EsoState {};
        filter_     = OmegaFilterState {};
        target_vel_ = TargetVelState {};
    }

private:
    float FilterOmega(float x, float dt)
    {
        float y = x;

        // 一阶低通：压掉 >40 Hz 的 12-bit 电机速度量化台阶
        if (config_.omega_lpf_hz > 0.0f && dt > 0.0f)
        {
            if (!filter_.lpf_ready)
            {
                filter_.lpf_omega = y;
                filter_.lpf_ready = true;
            }
            const float rc    = 1.0f / (6.283185307179586f * config_.omega_lpf_hz);
            const float alpha = dt / (rc + dt);
            filter_.lpf_omega += alpha * (y - filter_.lpf_omega);
            y = filter_.lpf_omega;
        }

        return y;
    }

    float NotchTorque(float u, float dt)
    {
        // 二阶 Biquad 陷波放在输出力矩出口，避免 Kp/ESO/摩擦前馈继续激励结构共振
        if (config_.notch_hz > 0.0f && config_.notch_q > 0.0f && dt > 0.0f)
        {
            if (!filter_.notch_ready)
            {
                const float w0     = 6.283185307179586f * config_.notch_hz * dt;
                const float alpha  = std::sin(w0) / (2.0f * config_.notch_q);
                const float cs     = std::cos(w0);
                const float inv_a0 = 1.0f / (1.0f + alpha);
                filter_.b0          = inv_a0;
                filter_.b1          = -2.0f * cs * inv_a0;
                filter_.b2          = inv_a0;
                filter_.a1          = filter_.b1;
                filter_.a2          = (1.0f - alpha) * inv_a0;
                filter_.z1          = 0.0f;
                filter_.z2          = 0.0f;
                filter_.notch_ready = true;
            }

            const float out = filter_.b0 * u + filter_.z1;
            filter_.z1      = filter_.b1 * u - filter_.a1 * out + filter_.z2;
            filter_.z2      = filter_.b2 * u - filter_.a2 * out;
            return out;
        }

        return u;
    }

    static float Wrap(float rad)
    {
        return static_cast<float>(algorithm::math::normalize_radian_pm_pi(static_cast<double>(rad)));
    }

    struct UnwrapState
    {
        float prev      = 0.0f;    // 上一拍原始角 rad
        float unwrapped = 0.0f;    // 连续解卷角 rad
        bool  ready     = false;   // 是否已初始化基准角
    };

    struct EsoState
    {
        float last_torque    = 0.0f;    // 上一拍限幅后实际力矩 N·m
        float standstill_div = 0.0f;    // 停住降频计数
        bool  ready          = false;   // ESO 是否已按实测 dt 初始化
    };

    struct OmegaFilterState
    {
        float b0          = 1.0f;    // 二阶陷波前向系数 b0
        float b1          = 0.0f;    // 二阶陷波前向系数 b1
        float b2          = 0.0f;    // 二阶陷波前向系数 b2
        float a1          = 0.0f;    // 二阶陷波反馈系数 a1
        float a2          = 0.0f;    // 二阶陷波反馈系数 a2
        float z1          = 0.0f;    // 陷波延迟状态 z1
        float z2          = 0.0f;    // 陷波延迟状态 z2
        float lpf_omega   = 0.0f;    // 角速度一阶低通状态 rad/s
        bool  lpf_ready   = false;   // 低通状态是否已初始化
        bool  notch_ready = false;   // 陷波器是否已按实测 dt 初始化
    };

    struct TargetVelState
    {
        float                                prev_vel = 0.0f;    // 上一拍参考角速度 rad/s
        algorithm::filter::FirstOrderLowPass acc_lpf  { 12.0f }; // 参考角加速度低通 rad/s²
        bool                                 ready    = false;   // 是否已初始化上一拍速度
    };

    Config                config_ {};          // 静态配置，Init 后不变
    alg::lqr::Lqr<2, 1>   lqr_ {};             // 反馈增益（离线整定）
    alg::observer::Eso<3> eso_ {};             // 三阶 LESO：θ / θ̇ / 总扰动
    UnwrapState           unwrap_     {};      // 多圈解卷状态
    EsoState              eso_state_  {};      // ESO 运行状态
    OmegaFilterState      filter_     {};      // 角速度滤波状态（陷波 + 低通）
    TargetVelState        target_vel_ {};      // 目标角速度前馈状态
};

/**
 * @brief 小 yaw 每拍额外输入
 */
struct SmallYawInput
{
    float world_yaw   = 0.0f;   // IMU 世界偏航角 rad
    float target      = 0.0f;   // 目标世界偏航角 rad
    float world_omega = 0.0f;   // 角速度反馈 rad/s（正常模式用 IMU gyro，回零模式用电机角速度）
    float dither      = 0.0f;   // 环内力矩叠加激励 N·m
    float vision_vel  = 0.0f;   // 视觉目标角速度前馈 rad/s（非零时替代目标差分）
    float vision_acc  = 0.0f;   // 视觉目标角加速度前馈 rad/s²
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
        float ff_vel            = 0.0f;          // 目标角速度前馈 N·m/(rad/s)（抵消 kd·ω 跟随滞后）
        float ff_acc            = 1.0f;          // 角加速度前馈比例（乘以 vision_acc / eso_b0 = J·α）
        float target_vel_max    = 8.0f;          // 目标微分角速度限幅 rad/s
        float target_vel_lpf_hz = 20.0f;         // 目标微分角速度低通截止频率 Hz
        float vision_vel_max    = 10.0f;         // 视觉速度前馈限幅 rad/s
        float vision_acc_max    = 100.0f;        // 视觉加速度前馈限幅 rad/s²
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
        if (!std::isfinite(in.world_yaw) || !std::isfinite(in.target) || !std::isfinite(in.world_omega))
        {
            Reset();
            return 0.0f;
        }

        if (!unwrap_.ready)
        {
            unwrap_.prev      = in.world_yaw;
            unwrap_.unwrapped = in.world_yaw;
            unwrap_.ready     = true;
        }
        unwrap_.unwrapped += Wrap(in.world_yaw - unwrap_.prev);
        unwrap_.prev       = in.world_yaw;

        float disturbance = 0.0f;
        if (config_.eso_bandwidth > 0.0f)
        {
            if (!eso_state_.ready)
            {
                eso_.Init(config_.eso_bandwidth, dt, config_.eso_b0);
                eso_state_.ready = true;
            }

            if (std::fabs(joint.omega) >= config_.speed_thresh || ++eso_state_.standstill_div >= config_.freeze_div)
            {
                eso_state_.standstill_div = 0.0f;
                disturbance               = eso_.Update(unwrap_.unwrapped, eso_state_.last_torque);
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
        state << error, in.world_omega;

        if (!target_vel_.ready)
        {
            target_vel_.prev  = in.target;
            target_vel_.lpf   = 0.0f;
            target_vel_.ready = true;
        }
        float raw_target_vel = (dt > 1e-5f) ? Wrap(in.target - target_vel_.prev) / dt : 0.0f;
        if (config_.target_vel_max > 0.0f)
        {
            raw_target_vel = std::clamp(raw_target_vel, -config_.target_vel_max, config_.target_vel_max);
        }
        target_vel_.prev     = in.target;

        if (dt > 0.0f && config_.target_vel_lpf_hz > 0.0f)
        {
            const float rc    = 1.0f / (6.283185307179586f * config_.target_vel_lpf_hz);
            const float alpha = dt / (rc + dt);
            target_vel_.lpf  += alpha * (raw_target_vel - target_vel_.lpf);
        }
        else
        {
            target_vel_.lpf = raw_target_vel;
        }

        const float vis_vel = (config_.vision_vel_max > 0.0f) ? std::clamp(in.vision_vel, -config_.vision_vel_max, config_.vision_vel_max) : in.vision_vel;
        const float vis_acc = (config_.vision_acc_max > 0.0f) ? std::clamp(in.vision_acc, -config_.vision_acc_max, config_.vision_acc_max) : in.vision_acc;
        const float ref_vel = (std::fabs(in.vision_vel) > 1e-4f) ? vis_vel : target_vel_.lpf;
        const float acc_ff  = (config_.eso_b0 > 0.0f) ? (config_.ff_acc * vis_acc / config_.eso_b0) : 0.0f;
        const float ff      = config_.ff_vel * ref_vel + acc_ff;
        const float fric   = (config_.fric_smooth > 0.0f) ? config_.fric_coulomb * std::tanh(joint.omega / config_.fric_smooth) : 0.0f;

        const float torque = Clamp(lqr_.Calc(state)(0, 0) - disturbance / config_.eso_b0 + ff + fric + in.dither);

        if (PushingOutOfLimit(joint.position, torque, config_.position_min, config_.position_max))
        {
            Reset();
            return 0.0f;
        }

        eso_state_.last_torque = torque;

        return torque;
    }

    void SetFeedforward(float ff_vel, float ff_acc)
    {
        if (std::isfinite(ff_vel))
        {
            config_.ff_vel = std::clamp(ff_vel, 0.0f, 1.5f);
        }
        if (std::isfinite(ff_acc))
        {
            config_.ff_acc = std::clamp(ff_acc, 0.0f, 5.0f);
        }
    }

    void OnReset()
    {
        eso_.Reset();
        unwrap_     = UnwrapState {};
        eso_state_  = EsoState {};
        target_vel_ = TargetVelState {};
    }

private:
    static float Wrap(float rad)
    {
        return static_cast<float>(algorithm::math::normalize_radian_pm_pi(static_cast<double>(rad)));
    }

    struct UnwrapState
    {
        float prev      = 0.0f;    				// 上一拍原始角 rad
        float unwrapped = 0.0f;    				// 连续解卷角 rad
        bool  ready     = false;   				// 是否已初始化基准角
    };

    struct EsoState
    {
        float last_torque    = 0.0f;    		// 上一拍限幅后实际力矩 N·m
        float standstill_div = 0.0f;    		// 停住降频计数
        bool  ready          = false;   		// ESO 是否已按实测 dt 初始化
    };

    struct TargetVelState
    {
        float prev  = 0.0f;    					// 上一拍目标角 rad
        float lpf   = 0.0f;    					// 低通后的目标角速度 rad/s
        bool  ready = false;   					// 是否已初始化上一拍目标角
    };

    Config                config_ {};          	// 静态配置，Init 后不变
    alg::lqr::Lqr<2, 1>   lqr_ {};             	// 反馈增益（离线整定）
    alg::observer::Eso<3> eso_ {};             	// 三阶 LESO：θ / θ̇ / 总扰动
    UnwrapState           unwrap_     {};      	// 多圈解卷状态
    EsoState              eso_state_  {};      	// ESO 运行状态
    TargetVelState        target_vel_ {};      	// 目标角速度前馈状态
};

} // namespace modules::gimbal
