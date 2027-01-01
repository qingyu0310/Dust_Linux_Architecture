/**
 * @file down_pitch_calib.cpp
 * @author qingyu
 * @brief 下 pitch 自动碰硬限位标定任务类实现
 * @version 1.0
 * @date 2026-12-22
 *
 * @copyright Copyright (c) 2026
 */

#include "modules/gimbal/tasks/down_pitch_calib.hpp"

#include <algorithm>
#include <cmath>
#include "shell/log/log.hpp"

namespace modules::gimbal
{

DownPitchCalibTask::StepResult DownPitchCalibTask::Step(const TickContext& ctx, GimbalAxes& axes, TickOutput& out, float small_park)
{
    static constexpr float kDownSweepRate     = 0.50f;              		// 慢速扫掠速率 rad/s（约 28.6°/s）
    static constexpr float kDownMaxLead       = 0.25f;              		// 目标相对实测最大超前 rad
    static constexpr float kDownKp            = 26.0f;              		// 与 PitchDown 一致
    static constexpr float kDownKd            = 6.0f;               		// 与 PitchDown 一致
    static constexpr float kDownGravityCos    = 0.839810f;          		// 重力前馈 cos(q)
    static constexpr float kDownGravitySin    = 0.051542f;          		// 重力前馈 sin(q)
    static constexpr float kDownTorqueMax     = 4.50f;              		// 寻位最大推力 N·m（实测升降峰流约 3.05 N·m）
    static constexpr float kDownStallOmega    = 0.05f;              		// 顶死判据 rad/s
    static constexpr float kDownMinSeekTime   = 0.80f;              		// 最短推动时间 s
    static constexpr float kDownStallConfirm  = 0.60f;              		// 连续顶死确认时间 s
    static constexpr float kDownSeekTimeout   = 5.00f;              		// 单向超时保护 s
    static constexpr float kDownMinTravelRad  = 20.0f * kDegToRad;  		// 有效行程下限
    static constexpr float kDownReturnTimeout = 3.00f;              		// 回位超时 s
    static constexpr float kSmallZeroBandRad  = 2.0f * kDegToRad;   		// 小 yaw 回零判据 ±2°
    static constexpr float kSmallZeroTimeout  = 3.00f;              		// 等小 yaw 回零超时 s

    const uint8_t big_yaw   = static_cast<uint8_t>(Slot::BigYaw);
    const uint8_t small_yaw = static_cast<uint8_t>(Slot::SmallYaw);
    const uint8_t down      = static_cast<uint8_t>(Slot::DownPitch);

    StepResult res {};

    auto calc_down_drive = [&](float target_rad)
    {
        const float grav = kDownGravityCos * std::cos(ctx.down_joint.position) + kDownGravitySin * std::sin(ctx.down_joint.position);
        const float tau  = std::clamp(kDownKp * (target_rad - ctx.down_joint.position) - kDownKd * ctx.down_joint.omega + grav, -kDownTorqueMax, kDownTorqueMax);

        return axes.pitch_down.ToDrive(tau);
    };

    auto finish_calib = [&](bool reset_loops)
    {
        if (reset_loops)
        {
            axes.pitch_down.Reset();
            res.reset_coop = true;
        }
        phase_       = Phase::Idle;
        res.finished = true;
    };

    if (phase_ == Phase::Idle)
    {
        big_lock_    = ctx.big_joint.position;
        target_      = ctx.down_joint.position;
        phase_       = Phase::WaitSmallYaw;
        timer_       = 0.0f;
        stall_timer_ = 0.0f;
        DUST_LOG_INF("down_pitch limit calib: start (waiting small_yaw -> %.2f deg)", static_cast<double>(small_park * kRadToDeg));
    }

    // 标定期间锁死大 yaw、小 yaw 强制到抬升停靠角
    out.torque[big_yaw]   = axes.big_yaw.Step(ToMotor(ctx.feedback.motor[big_yaw]),
                                              BigYawInput{ ctx.big_joint.position, big_lock_, ctx.big_joint.omega, 0.0f, 0.0f },
                                              ctx.dt);

    out.torque[small_yaw] = axes.small_yaw.Step(ToMotor(ctx.feedback.motor[small_yaw]),
                                                SmallYawInput{ ctx.small_joint.position, small_park, ctx.small_joint.omega, 0.0f },
                                                ctx.dt);

    if (phase_ == Phase::WaitSmallYaw)
    {
        timer_           += ctx.dt;
        out.torque[down]  = calc_down_drive(target_);

        if (std::fabs(ctx.small_joint.position - small_park) <= kSmallZeroBandRad)
        {
            phase_       = Phase::SeekNeg;
            timer_       = 0.0f;
            stall_timer_ = 0.0f;
            DUST_LOG_INF("down_pitch limit calib: small_yaw at park (%.2f deg), seeking lowest stop", static_cast<double>(ctx.small_joint.position * kRadToDeg));
        }
        else if (timer_ >= kSmallZeroTimeout)
        {
            DUST_LOG_ERR("down_pitch limit calib aborted: small_yaw failed to reach park %.2f deg (sm_j=%.2f deg)",
                         static_cast<double>(small_park * kRadToDeg),
                         static_cast<double>(ctx.small_joint.position * kRadToDeg));
            out.torque[down] = calc_down_drive(target_);
            finish_calib(false);
        }
        return res;
    }

    if (phase_ == Phase::SeekNeg || phase_ == Phase::SeekPos)
    {
        const bool seeking_neg = (phase_ == Phase::SeekNeg);

        target_ += (seeking_neg ? -kDownSweepRate : kDownSweepRate) * ctx.dt;
        target_  = std::clamp(target_, ctx.down_joint.position - kDownMaxLead, ctx.down_joint.position + kDownMaxLead);

        out.torque[down] = calc_down_drive(target_);

        timer_       += ctx.dt;
        stall_timer_  = (timer_ >= kDownMinSeekTime && std::fabs(ctx.down_joint.omega) < kDownStallOmega) ? (stall_timer_ + ctx.dt) : 0.0f;

        if ((timer_ >= kDownMinSeekTime && stall_timer_ >= kDownStallConfirm) || timer_ >= kDownSeekTimeout)
        {
            if (seeking_neg)
            {
                neg_raw_     = ctx.feedback.motor[down].position;
                target_      = ctx.down_joint.position;
                phase_       = Phase::SeekPos;
                timer_       = 0.0f;
                stall_timer_ = 0.0f;
                DUST_LOG_INF("down_pitch limit calib: neg_raw=%.2f deg", static_cast<double>(neg_raw_ * kRadToDeg));
            }
            else
            {
                pos_raw_ = ctx.feedback.motor[down].position;
                const float travel = std::fabs(pos_raw_ - neg_raw_);
                if (travel < kDownMinTravelRad)
                {
                    DUST_LOG_ERR("down_pitch limit calib aborted: travel=%.2f deg (<20 deg), raw=[%.2f, %.2f] deg",
                                 static_cast<double>(travel * kRadToDeg),
                                 static_cast<double>(neg_raw_ * kRadToDeg),
                                 static_cast<double>(pos_raw_ * kRadToDeg));
                    out.torque[down] = calc_down_drive(ctx.down_joint.position);
                    finish_calib(false);
                    return res;
                }

                // 令最低硬限位（neg_raw_）对应关节角 0°
                const float old_zero = axes.pitch_down.ZeroOffset();
                const float new_zero = axes.pitch_down.ToJoint(motor::Feedback{ motor::State::Enabled, neg_raw_, 0.0f, 0.0f }).position + old_zero;
                axes.pitch_down.SetZeroOffset(new_zero);
                const float safe_max = std::max(0.0f, travel - 1.0f * kDegToRad);
                axes.pitch_down.SetLimits(0.0f, safe_max);
                res.calib_dirty = true;

                target_      = axes.pitch_down.ToJoint(ToMotor(ctx.feedback.motor[down])).position;
                phase_       = Phase::ReturnTarget;
                timer_       = 0.0f;
                stall_timer_ = 0.0f;

                DUST_LOG_INF("down_pitch limit calib done: span=[0.00, %.2f] deg (raw=[%.2f, %.2f] deg) -> new zero_offset=%.2f deg (old=%.2f deg)",
                             static_cast<double>(travel * kRadToDeg),
                             static_cast<double>(neg_raw_ * kRadToDeg),
                             static_cast<double>(pos_raw_ * kRadToDeg),
                             static_cast<double>(new_zero * kRadToDeg),
                             static_cast<double>(old_zero * kRadToDeg));
            }
        }
        return res;
    }

    if (phase_ == Phase::ReturnTarget)
    {
        timer_ += ctx.dt;

        const float travel   = std::fabs(pos_raw_ - neg_raw_);
        const float goal_raw = (ctx.lift_cmd != 0) ? (45.0f * kDegToRad) : 0.0f;
        const float goal     = std::clamp(goal_raw, 0.0f, travel);
        const float step     = kDownSweepRate * ctx.dt;

        if (target_ > goal + step)
        {
            target_ -= step;
        }
        else if (target_ < goal - step)
        {
            target_ += step;
        }
        else
        {
            target_ = goal;
        }

        out.torque[down] = calc_down_drive(target_);

        if ((std::fabs(ctx.down_joint.position - goal) < 2.0f * kDegToRad && std::fabs(ctx.down_joint.omega) < 0.10f) || timer_ >= kDownReturnTimeout)
        {
            finish_calib(true);
        }
        return res;
    }

    out.torque[down] = 0.0f;
    return res;
}

bool DownPitchCalibTask::Cleanup(bool keep_active, PitchDown& pitch_down)
{
    if (!keep_active && phase_ != Phase::Idle)
    {
        phase_ = Phase::Idle;
        pitch_down.Reset();
        return true;
    }
    return false;
}

void DownPitchCalibTask::Reset()
{
    phase_       = Phase::Idle;
    big_lock_    = 0.0f;
    target_      = 0.0f;
    timer_       = 0.0f;
    stall_timer_ = 0.0f;
    neg_raw_     = 0.0f;
    pos_raw_     = 0.0f;
}

} // namespace modules::gimbal
