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

    // 临时编码器闭环：规避异常 ICM-42688P-HXY IMU（换芯片后可切回 ctx.attitude.YawRad() / gyro[2]）
    const float world_yaw = static_cast<float>(algorithm::math::normalize_radian_pm_pi(
        static_cast<double>(ctx.big_joint.position + ctx.small_joint.position)));
    const float world_omega = ctx.big_joint.omega + ctx.small_joint.omega;

    if (ctx.mode_exited || !yaw_coop_.Ready())
    {
        yaw_coop_.Init(ctx.big_joint.position, world_yaw);
    }

    // 抬升/下降门禁：下 pitch 未到位前先锁小 yaw 回零；小 yaw 到零点（±5°）内才允许下 pitch 动作
    static constexpr float kLiftSmallZeroBandRad = 5.0f * kDegToRad;
    const bool down_reached    = axes.pitch_down.Reached(ctx.down_joint, ctx.targets.down);
    const bool lock_small_zero = !down_reached || (ctx.lift_cmd == 0);

    const YawCoop::Output coop = yaw_coop_.Update(YawCoop::Input {
        ctx.feedback.remote.axis[2],
        world_yaw,
        ctx.big_joint.position,
        ctx.small_joint.position,
        ctx.down_joint.position,
        ctx.dt,
        lock_small_zero,
        ctx.chassis_omega,
    });
    ctx.world_target = coop.world_target;

    if (!down_reached)
    {
        const bool small_at_zero = std::fabs(ctx.small_joint.position) <= kLiftSmallZeroBandRad;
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

    out.torque[small_yaw] = axes.small_yaw.Step(ToMotor(ctx.feedback.motor[small_yaw]),
                                                SmallYawInput{ world_yaw, ctx.world_target, world_omega, ctx.dithers.small_yaw, ctx.vision_ff.yaw_vel, ctx.vision_ff.yaw_acc },
                                                ctx.dt);

    out.torque[big_yaw]   = axes.big_yaw.Step(ToMotor(ctx.feedback.motor[big_yaw]),
                                              BigYawInput{ ctx.big_joint.position, coop.big_target, ctx.big_joint.omega, out.torque[small_yaw], ctx.dithers.big_yaw, coop.big_vel },
                                              ctx.dt);
}

} // namespace modules::gimbal
