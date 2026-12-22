/**
 * @file small_yaw_calib.cpp
 * @author qingyu
 * @brief 小 yaw 自动碰硬限位标定零点任务类实现
 * @version 1.0
 * @date 2026-12-22
 *
 * @copyright Copyright (c) 2026
 */

#include "modules/gimbal/tasks/small_yaw_calib.hpp"

#include <algorithm>
#include <cmath>
#include "shell/log/log.hpp"

namespace modules::gimbal
{

SmallYawCalibTask::StepResult SmallYawCalibTask::Step(const TickContext& ctx, GimbalAxes& axes, TickOutput& out)
{
    static constexpr float kCalibSweepRate = 1.00f;              // LQR 目标角慢速递增速率 rad/s（约 57°/s）
    static constexpr float kCalibMaxLead   = 0.50f;              // 目标相对实测最大超前 rad（确保顶死时能打满寻位力矩）
    static constexpr float kCalibLqrK1     = 8.00f;              // 与 SmallYaw LQR K[0] 一致
    static constexpr float kCalibLqrK2     = 0.45f;              // 与 SmallYaw LQR K[1] 一致
    static constexpr float kCalibTorqueMax = 3.00f;              // 寻位最大推力 N·m
    static constexpr float kStallOmega     = 0.05f;              // 顶死判据 rad/s
    static constexpr float kMinSeekTime    = 0.80f;              // 最短推动时间 s（满此时间后才开始统计顶死）
    static constexpr float kStallConfirm   = 0.60f;              // 连续顶死确认时间 s
    static constexpr float kSeekTimeout    = 4.50f;              // 单向超时保护 s
    static constexpr float kMinTravelRad   = 20.0f * kDegToRad;  // 有效行程下限，低于此值视为未真正碰全两侧限位
    static constexpr float kReturnTimeout  = 2.00f;              // 回正到新零点超时 s

    const uint8_t big_yaw   = static_cast<uint8_t>(Slot::BigYaw);
    const uint8_t small_yaw = static_cast<uint8_t>(Slot::SmallYaw);

    StepResult res {};

    auto finish_calib = [&](bool reset_loops)
    {
        if (reset_loops)
        {
            axes.small_yaw.Reset();
            res.reset_coop = true;
        }
        phase_                = Phase::Idle;
        out.torque[small_yaw] = 0.0f;
        res.finished          = true;
    };

    if (phase_ == Phase::Idle)
    {
        big_target_   = ctx.big_joint.position;
        small_target_ = ctx.small_joint.position;
        phase_        = Phase::SeekPos;
        timer_        = 0.0f;
        stall_timer_  = 0.0f;
        DUST_LOG_INF("small_yaw zero calib: start (big_yaw locked at %.2f deg)", static_cast<double>(big_target_ * kRadToDeg));
    }

    out.torque[big_yaw] = axes.big_yaw.Step(ToMotor(ctx.feedback.motor[big_yaw]),
                                            BigYawInput{ ctx.big_joint.position, big_target_, ctx.big_joint.omega, 0.0f, 0.0f },
                                            ctx.dt);

    if (phase_ == Phase::SeekPos || phase_ == Phase::SeekNeg)
    {
        const bool seeking_pos = (phase_ == Phase::SeekPos);
        small_target_ += (seeking_pos ? kCalibSweepRate : -kCalibSweepRate) * ctx.dt;
        small_target_  = std::clamp(small_target_, ctx.small_joint.position - kCalibMaxLead, ctx.small_joint.position + kCalibMaxLead);
        const float tau = std::clamp(kCalibLqrK1 * (small_target_ - ctx.small_joint.position) - kCalibLqrK2 * ctx.small_joint.omega,
                                     -kCalibTorqueMax, kCalibTorqueMax);
        timer_       += ctx.dt;
        stall_timer_  = (timer_ >= kMinSeekTime && std::fabs(ctx.small_joint.omega) < kStallOmega)
                      ? (stall_timer_ + ctx.dt) : 0.0f;
        out.torque[small_yaw] = axes.small_yaw.ToDrive(tau);

        if ((timer_ >= kMinSeekTime && stall_timer_ >= kStallConfirm) || timer_ >= kSeekTimeout)
        {
            if (seeking_pos)
            {
                pos_raw_      = ctx.feedback.motor[small_yaw].position;
                small_target_ = ctx.small_joint.position;
                phase_        = Phase::SeekNeg;
                timer_        = 0.0f;
                stall_timer_  = 0.0f;
                DUST_LOG_INF("small_yaw zero calib: pos_raw=%.2f deg", static_cast<double>(pos_raw_ * kRadToDeg));
            }
            else
            {
                neg_raw_ = ctx.feedback.motor[small_yaw].position;
                const float travel = std::fabs(pos_raw_ - neg_raw_);
                if (travel < kMinTravelRad)
                {
                    DUST_LOG_ERR("small_yaw zero calib aborted: travel=%.2f deg (<20 deg), raw=[%.2f, %.2f] deg",
                                 static_cast<double>(travel * kRadToDeg),
                                 static_cast<double>(neg_raw_ * kRadToDeg),
                                 static_cast<double>(pos_raw_ * kRadToDeg));
                    finish_calib(false);
                    return res;
                }

                const float old_zero   = axes.small_yaw.ZeroOffset();
                const float center_raw = 0.5f * (pos_raw_ + neg_raw_);
                const float new_zero   = axes.small_yaw.ToJoint(motor::Feedback{ motor::State::Enabled, center_raw, 0.0f, 0.0f }).position + old_zero;
                axes.small_yaw.SetZeroOffset(new_zero);
                res.calib_dirty = true;

                small_target_         = axes.small_yaw.ToJoint(ToMotor(ctx.feedback.motor[small_yaw])).position;
                phase_                = Phase::ReturnZero;
                timer_                = 0.0f;
                stall_timer_          = 0.0f;
                out.torque[small_yaw] = 0.0f;

                DUST_LOG_INF("small_yaw zero calib done: raw=[%.2f, %.2f] deg (span=%.2f deg) -> new zero_offset=%.2f deg (old=%.2f deg)",
                             static_cast<double>(neg_raw_ * kRadToDeg),
                             static_cast<double>(pos_raw_ * kRadToDeg),
                             static_cast<double>(travel * kRadToDeg),
                             static_cast<double>(new_zero * kRadToDeg),
                             static_cast<double>(old_zero * kRadToDeg));
            }
        }
        return res;
    }

    if (phase_ == Phase::ReturnZero)
    {
        timer_ += ctx.dt;
        const float step = kCalibSweepRate * ctx.dt;
        if (small_target_ > step)
        {
            small_target_ -= step;
        }
        else if (small_target_ < -step)
        {
            small_target_ += step;
        }
        else
        {
            small_target_ = 0.0f;
        }
        const float tau = std::clamp(kCalibLqrK1 * (small_target_ - ctx.small_joint.position) - kCalibLqrK2 * ctx.small_joint.omega,
                                     -kCalibTorqueMax, kCalibTorqueMax);
        out.torque[small_yaw] = axes.small_yaw.ToDrive(tau);

        if ((std::fabs(ctx.small_joint.position) < 2.0f * kDegToRad && std::fabs(ctx.small_joint.omega) < 0.10f) || timer_ >= kReturnTimeout)
        {
            finish_calib(true);
        }
        return res;
    }

    out.torque[small_yaw] = 0.0f;
    return res;
}

bool SmallYawCalibTask::Cleanup(bool keep_active, SmallYaw& small_yaw)
{
    if (!keep_active && phase_ != Phase::Idle)
    {
        phase_ = Phase::Idle;
        small_yaw.Reset();
        return true;
    }
    return false;
}

void SmallYawCalibTask::Reset()
{
    phase_        = Phase::Idle;
    big_target_   = 0.0f;
    small_target_ = 0.0f;
    timer_        = 0.0f;
    stall_timer_  = 0.0f;
    pos_raw_      = 0.0f;
    neg_raw_      = 0.0f;
}

} // namespace modules::gimbal
