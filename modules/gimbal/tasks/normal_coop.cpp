/**
 * @file normal_coop.cpp
 * @author qingyu
 * @brief 云台正常双 yaw 协同与抬升/下降零位门禁任务类实现
 * @version 1.0
 * @date 2026-12-22
 *
 * @copyright Copyright (c) 2026
 */

#include "modules/gimbal/tasks/normal_coop.hpp"

#include <cmath>
#include "algorithm/math/angle.hpp"

namespace modules::gimbal
{

void NormalCoopTask::Step(TickContext& ctx, GimbalAxes& axes, TickOutput& out)
{
    const uint8_t big_yaw   = static_cast<uint8_t>(Slot::BigYaw);
    const uint8_t small_yaw = static_cast<uint8_t>(Slot::SmallYaw);

    const float world_yaw = ctx.attitude.YawRad();

    if (ctx.mode_exited || !yaw_coop_.Ready())
    {
        yaw_coop_.Init(ctx.big_joint.position, world_yaw);
    }

    // 抬升/下降门禁：下 pitch 未到位前先锁大 yaw、让小 yaw 自行回停靠角；进入（±5°）内才允许下 pitch 动作
    static constexpr float kLiftSmallZeroBandRad = 5.0f * kDegToRad;
    const bool down_reached    = axes.pitch_down.Reached(ctx.down_joint, ctx.targets.down);
    const bool lock_small_zero = !down_reached || (ctx.lift_cmd == 0);

    if (!down_reached)
    {
        const float small_err     = static_cast<float>(alg::math::normalize_radian_pm_pi(static_cast<double>(ctx.small_joint.position - lift_small_zero_)));
        const bool  small_at_zero = std::fabs(small_err) <= kLiftSmallZeroBandRad;
        if (!small_at_zero)
        {
            if (!lift_hold_valid_)
            {
                lift_hold_pos_   = std::isfinite(ctx.down_joint.position) ? ctx.down_joint.position : ctx.targets.down;
                lift_hold_valid_ = true;
            }
            ctx.targets.down = lift_hold_pos_;
        }
        else
        {
            lift_hold_valid_ = false;
        }
    }
    else
    {
        lift_hold_valid_ = false;
    }

    if (lock_small_zero)
    {
        if (!small_park_active_)
        {
            park_big_lock_     = ctx.big_joint.position;
            small_park_active_ = true;
        }
        ctx.world_target = world_yaw;

        // 锁大 yaw 原地不动，小 yaw 自己在关节系回到 lift_small_zero_
        out.torque[small_yaw] = axes.small_yaw.Step(ToMotor(ctx.feedback.motor[small_yaw]),
                                                    SmallYawInput{ ctx.small_joint.position, lift_small_zero_, ctx.small_joint.omega, ctx.dithers.small_yaw },
                                                    ctx.dt);

        out.torque[big_yaw]   = axes.big_yaw.Step(ToMotor(ctx.feedback.motor[big_yaw]),
                                                  BigYawInput{ ctx.big_joint.position, park_big_lock_, ctx.big_joint.omega, out.torque[small_yaw], ctx.dithers.big_yaw, 0.0f },
                                                  ctx.dt);
        return;
    }

    if (small_park_active_)
    {
        small_park_active_ = false;
        yaw_coop_.Init(ctx.big_joint.position, world_yaw);
    }

    const YawCoop::Output coop = yaw_coop_.Update(YawCoop::Input {
        ctx.feedback.remote.axis[2],
        world_yaw,
        ctx.big_joint.position,
        ctx.small_joint.position,
        ctx.down_joint.position,
        ctx.dt,
        false,
        ctx.chassis_omega,
        lift_small_zero_,
    });
    ctx.world_target = coop.world_target;

    out.torque[small_yaw] = axes.small_yaw.Step(ToMotor(ctx.feedback.motor[small_yaw]),
                                                SmallYawInput{ world_yaw, ctx.world_target, ctx.attitude.gyro[2], ctx.dithers.small_yaw, ctx.vision_ff.yaw_vel, ctx.vision_ff.yaw_acc },
                                                ctx.dt);

    out.torque[big_yaw]   = axes.big_yaw.Step(ToMotor(ctx.feedback.motor[big_yaw]),
                                              BigYawInput{ ctx.big_joint.position, coop.big_target, ctx.big_joint.omega, out.torque[small_yaw], ctx.dithers.big_yaw, coop.big_vel },
                                              ctx.dt);
}

} // namespace modules::gimbal
