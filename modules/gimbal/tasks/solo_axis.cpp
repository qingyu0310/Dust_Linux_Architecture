/**
 * @file solo_axis.cpp
 * @author qingyu
 * @brief 云台单轴辨识任务类实现
 * @version 1.0
 * @date 2026-12-22
 *
 * @copyright Copyright (c) 2026
 */

#include "modules/gimbal/tasks/solo_axis.hpp"

namespace modules::gimbal
{

SoloAxisTask::StepResult SoloAxisTask::StepSmallYaw(TickContext& ctx, GimbalAxes& axes, TickOutput& out)
{
    const uint8_t big_yaw   = static_cast<uint8_t>(Slot::BigYaw);
    const uint8_t small_yaw = static_cast<uint8_t>(Slot::SmallYaw);

    StepResult res {};
    if (!small_active_)
    {
        big_lock_             = ctx.big_joint.position;
        small_active_         = true;
        ctx.targets.small_yaw = ctx.small_joint.position;
        axes.small_yaw.Reset();
        res.target_initialized = true;
        res.init_target        = ctx.small_joint.position;
    }

    out.torque[big_yaw]   = axes.big_yaw.Step(ToMotor(ctx.feedback.motor[big_yaw]),
                                              BigYawInput{ ctx.big_joint.position, big_lock_, ctx.big_joint.omega, 0.0f, 0.0f },
                                              ctx.dt);
    out.torque[small_yaw] = axes.small_yaw.Step(ToMotor(ctx.feedback.motor[small_yaw]),
                                                SmallYawInput{ ctx.small_joint.position, ctx.targets.small_yaw, ctx.small_joint.omega, ctx.dithers.small_yaw },
                                                ctx.dt);
    return res;
}

SoloAxisTask::StepResult SoloAxisTask::StepBigYaw(TickContext& ctx, GimbalAxes& axes, TickOutput& out)
{
    const uint8_t big_yaw   = static_cast<uint8_t>(Slot::BigYaw);
    const uint8_t small_yaw = static_cast<uint8_t>(Slot::SmallYaw);

    StepResult res {};
    if (!big_active_)
    {
        big_active_         = true;
        ctx.targets.big_yaw = ctx.big_joint.position;
        axes.big_yaw.Reset();
        axes.small_yaw.Reset();
        res.target_initialized = true;
        res.init_target        = ctx.big_joint.position;
    }

    out.torque[small_yaw] = axes.small_yaw.Step(ToMotor(ctx.feedback.motor[small_yaw]),
                                                SmallYawInput{ ctx.small_joint.position, 0.0f, ctx.small_joint.omega, 0.0f },
                                                ctx.dt);
    out.torque[big_yaw]   = axes.big_yaw.Step(ToMotor(ctx.feedback.motor[big_yaw]),
                                              BigYawInput{ ctx.big_joint.position, ctx.targets.big_yaw, ctx.big_joint.omega, 0.0f, ctx.dithers.big_yaw },
                                              ctx.dt);
    return res;
}

bool SoloAxisTask::Cleanup(bool keep_small, bool keep_big, GimbalAxes& axes)
{
    bool exited = false;
    if (!keep_small && small_active_)
    {
        small_active_ = false;
        axes.small_yaw.Reset();
        exited = true;
    }
    if (!keep_big && big_active_)
    {
        big_active_ = false;
        axes.big_yaw.Reset();
        axes.small_yaw.Reset();
        exited = true;
    }
    return exited;
}

void SoloAxisTask::Reset()
{
    small_active_ = false;
    big_lock_     = 0.0f;
    big_active_   = false;
}

} // namespace modules::gimbal
