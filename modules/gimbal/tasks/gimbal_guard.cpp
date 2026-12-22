/**
 * @file gimbal_guard.cpp
 * @author qingyu
 * @brief 云台安全与力矩保护任务类实现
 * @version 1.0
 * @date 2026-12-22
 *
 * @copyright Copyright (c) 2026
 */

#include "modules/gimbal/tasks/gimbal_guard.hpp"

#include <cmath>
#include "shell/log/log.hpp"

namespace modules::gimbal
{

bool GimbalGuard::CheckInput(bool is_disable, const topic::gimbal::Feedback& feedback, GimbalAxes& axes, TickOutput& out)
{
    if (is_disable)
    {
        over_torque_latch_ = false;
        out.cmd            = topic::gimbal::Cmd::Disable;
        return false;
    }

    // SA 未开：不检查状态、不重试，只发空包
    if (!feedback.remote.IsOn(topic::ecat_rx_pdo::Control::Robot))
    {
        over_torque_latch_ = false;
        out.cmd            = topic::gimbal::Cmd::Normal;
        return false;
    }

    if (over_torque_latch_)
    {
        out.cmd = topic::gimbal::Cmd::Normal;
        return false;
    }

    // 健康检查：按槽位顺序，只记第一个稳定异常槽
    bool    need_enable = false;
    uint8_t need_slot   = 0;

    const auto check = [&](auto& axis, uint8_t slot)
    {
        if (axis.UpdateHealth(ToMotor(feedback.motor[slot]).state) && !need_enable)
        {
            need_enable = true;
            need_slot   = slot;
        }
    };

    check(axes.big_yaw,    static_cast<uint8_t>(Slot::BigYaw));
    check(axes.small_yaw,  static_cast<uint8_t>(Slot::SmallYaw));
    check(axes.pitch_up,   static_cast<uint8_t>(Slot::UpPitch));
    check(axes.pitch_down, static_cast<uint8_t>(Slot::DownPitch));

    // 任意一轴错误锁存：整台云台锁零力矩，不再触发使能重试
    if (axes.AnyFaulted())
    {
        out.cmd = topic::gimbal::Cmd::Normal;
        return false;
    }

    if (need_enable)
    {
        out.need_retry = true;
        out.retry_slot = need_slot;
        out.cmd        = topic::gimbal::Cmd::Normal;

        DUST_LOG_WRN("gimbal retry: st=%u/%u/%u/%u (0=未上电 1=失能 2=使能 3=错误)",
                     static_cast<unsigned>(feedback.motor[0].status), static_cast<unsigned>(feedback.motor[1].status),
                     static_cast<unsigned>(feedback.motor[2].status), static_cast<unsigned>(feedback.motor[3].status));
        return false;
    }

    return true;
}

bool GimbalGuard::ProtectOutput(GimbalAxes& axes, TickOutput& out)
{
    static constexpr uint16_t kSatFramesLimit   = 2000;
    static constexpr float    kOverTorqueFactor = 1.5f;

    for (uint8_t i = 0; i < kSlotCount; ++i)
    {
        float max_torque = 0.0f;
        axes.Visit(i, [&](auto& axis) { max_torque = axis.MaxTorque(); return true; });

        const float tau        = out.torque[i];
        const float abs_tau    = std::fabs(tau);
        const float trip_limit = kOverTorqueFactor * max_torque;

        if (max_torque > 0.0f && abs_tau >= max_torque - 1e-3f)
        {
            if (sat_frames_[i] < kSatFramesLimit)
            {
                ++sat_frames_[i];
            }
        }
        else
        {
            sat_frames_[i] = 0;
        }

        const bool hard_over = !std::isfinite(tau) || (max_torque > 0.0f && abs_tau > trip_limit);
        const bool sat_trip  = (sat_frames_[i] >= kSatFramesLimit);

        if (hard_over || sat_trip)
        {
            const uint16_t sat_count = sat_frames_[i];
            over_torque_latch_       = true;
            for (uint8_t j = 0; j < kSlotCount; ++j)
            {
                out.torque[j] = 0.0f;
            }

            DUST_LOG_ERR("gimbal slot%u over torque limit (%.2f / %.2f, sat=%u), all torques locked to 0",
                         static_cast<unsigned>(i),
                         static_cast<double>(tau),
                         static_cast<double>(max_torque),
                         static_cast<unsigned>(sat_count));
            return true;
        }
    }

    return false;
}

void GimbalGuard::ResetSatFrames()
{
    for (uint8_t i = 0; i < kSlotCount; ++i)
    {
        sat_frames_[i] = 0;
    }
}

} // namespace modules::gimbal
