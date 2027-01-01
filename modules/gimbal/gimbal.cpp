/**
 * @file gimbal.cpp
 * @author qingyu
 * @brief 云台总合管理类实现：平台拼装、线程安全接口与按拍调度（具体业务见 tasks/）
 * @version 4.0
 * @date 2026-12-22
 *
 * @copyright Copyright (c) 2026
 */

#include "modules/gimbal/gimbal.hpp"

#include <algorithm>
#include <cmath>
#include "log.hpp"

namespace modules::gimbal
{

bool GimbalManager::Init(const Config& config)
{
    big_yaw_.Init(config.big_yaw);
    small_yaw_.Init(config.small_yaw);
    pitch_up_.Init(config.pitch_up);
    pitch_down_.Init(config.pitch_down);
    coop_task_.SetLiftSmallZero(std::clamp(config.lift_small_zero, -30.0f * kDegToRad, 30.0f * kDegToRad));
    {
        std::lock_guard<std::mutex> lock(control_mutex_);
        lift_up_target_ = std::clamp(config.lift_up_target, config.pitch_up.position_min, config.pitch_up.position_max);
    }

    {
        std::lock_guard<std::mutex> lock(control_mutex_);

        target_.big_yaw   = config.target_big_yaw;
        target_.small_yaw = config.target_small_yaw;
        target_.up        = config.target_up;
        target_.down      = config.target_down;
        dither_           = AxisDithers {};
        vision_ff_        = VisionFeedforward {};
        shell_cmd_        = Cmd::Normal;
    }

    ResetAll();

    return true;
}

void GimbalManager::SetShellCmd(uint8_t cmd)
{
    std::lock_guard<std::mutex> lock(control_mutex_);

    if (cmd == Cmd::LiftUp || cmd == Cmd::LiftDown)
    {
        lift_cmd_    = (cmd == Cmd::LiftUp) ? 1 : 0;
        target_.down = (lift_cmd_ != 0) ? (45.0f * kDegToRad) : 0.0f;
        if (lift_cmd_ == 0)
        {
            target_.up = lift_up_target_;
        }
        coop_task_.ClearLiftHold();
        shell_cmd_   = Cmd::Normal;
        return;
    }

    if (cmd == Cmd::BigYawZero)
    {
        pending_big_yaw_zero_ = true;
        shell_cmd_            = Cmd::Normal;
        return;
    }

    if (cmd == Cmd::UpPitchZero)
    {
        pending_up_pitch_zero_ = true;
        shell_cmd_             = Cmd::Normal;
        return;
    }

    if (cmd == Cmd::LiftSmallZero)
    {
        pending_lift_small_zero_ = true;
        shell_cmd_               = Cmd::Normal;
        return;
    }

    shell_cmd_ = cmd;
}

uint8_t GimbalManager::ShellCmd() const
{
    std::lock_guard<std::mutex> lock(control_mutex_);

    return shell_cmd_;
}

void GimbalManager::SetTarget(Slot slot, float rad)
{
    std::lock_guard<std::mutex> lock(control_mutex_);

    if (slot == Slot::BigYaw)
    {
        target_.big_yaw = rad;
        coop_task_.SetWorldTarget(rad);
    }
    else if (slot == Slot::SmallYaw)
    {
        target_.small_yaw = rad;
        coop_task_.SetWorldTarget(rad);
    }
    else if (slot == Slot::UpPitch)
    {
        target_.up = rad;
    }
    else if (slot == Slot::DownPitch)
    {
        target_.down = rad;
    }
}

void GimbalManager::SetDitherBigYaw(float torque_nm)
{
    std::lock_guard<std::mutex> lock(control_mutex_);

    dither_.big_yaw = std::clamp(torque_nm, -3.0f, 3.0f);
}

void GimbalManager::SetDitherSmallYaw(float torque_nm)
{
    std::lock_guard<std::mutex> lock(control_mutex_);

    dither_.small_yaw = std::clamp(torque_nm, -3.0f, 3.0f);
}

void GimbalManager::SetDitherDown(float torque_nm)
{
    std::lock_guard<std::mutex> lock(control_mutex_);

    dither_.down = std::clamp(torque_nm, -3.0f, 3.0f);
}

void GimbalManager::SetVisionFeedforward(const VisionFeedforward& ff)
{
    std::lock_guard<std::mutex> lock(control_mutex_);

    vision_ff_ = ff;
}

void GimbalManager::SetChassisOmega(float omega_rad_s)
{
    std::lock_guard<std::mutex> lock(control_mutex_);

    chassis_omega_ = std::isfinite(omega_rad_s) ? omega_rad_s : 0.0f;
}

void GimbalManager::SetUpFeedforward(float ff_vel, float ff_acc)
{
    std::lock_guard<std::mutex> lock(control_mutex_);

    pitch_up_.SetFeedforward(ff_vel, ff_acc);
}

void GimbalManager::SetUpLeadMs(float lead_ms)
{
    std::lock_guard<std::mutex> lock(control_mutex_);

    pitch_up_.SetLeadTime(lead_ms * 0.001f);
}

void GimbalManager::SetSmallYawFeedforward(float ff_vel, float ff_acc)
{
    std::lock_guard<std::mutex> lock(control_mutex_);

    small_yaw_.SetFeedforward(ff_vel, ff_acc);
}

void GimbalManager::ConsumeBigYawZeroRequest(const topic::gimbal::Feedback& feedback)
{
    bool do_zero = false;
    {
        std::lock_guard<std::mutex> lock(control_mutex_);
        if (pending_big_yaw_zero_)
        {
            pending_big_yaw_zero_ = false;
            do_zero               = true;
        }
    }
    if (!do_zero)
    {
        return;
    }

    const motor::Feedback big_raw = ToMotor(feedback.motor[static_cast<uint8_t>(Slot::BigYaw)]);
    if (!std::isfinite(big_raw.position))
    {
        return;
    }

    const float old_zero = big_yaw_.ZeroOffset();
    const float new_zero = big_yaw_.ToJoint(motor::Feedback{ motor::State::Enabled, big_raw.position, 0.0f, 0.0f }).position + old_zero;
    big_yaw_.SetZeroOffset(new_zero);
    big_yaw_.Reset();
    coop_task_.Reset();
    calib_dirty_ = true;

    {
        std::lock_guard<std::mutex> lock(control_mutex_);
        target_.big_yaw = 0.0f;
    }

    DUST_LOG_INF("big_yaw zero set: raw=%.2f deg -> new zero_offset=%.2f deg (old=%.2f deg)",
                 static_cast<double>(big_raw.position * kRadToDeg),
                 static_cast<double>(new_zero * kRadToDeg),
                 static_cast<double>(old_zero * kRadToDeg));
}

void GimbalManager::ConsumeUpPitchZeroRequest(const topic::gimbal::Feedback& feedback)
{
    bool do_zero = false;
    {
        std::lock_guard<std::mutex> lock(control_mutex_);
        if (pending_up_pitch_zero_)
        {
            pending_up_pitch_zero_ = false;
            do_zero                = true;
        }
    }
    if (!do_zero)
    {
        return;
    }

    const motor::Feedback up_raw = ToMotor(feedback.motor[static_cast<uint8_t>(Slot::UpPitch)]);
    if (!std::isfinite(up_raw.position))
    {
        return;
    }

    const float old_zero = pitch_up_.ZeroOffset();
    const float new_zero = pitch_up_.ToJoint(motor::Feedback{ motor::State::Enabled, up_raw.position, 0.0f, 0.0f }).position + old_zero;
    pitch_up_.SetZeroOffset(new_zero);
    pitch_up_.Reset();
    calib_dirty_ = true;

    {
        std::lock_guard<std::mutex> lock(control_mutex_);
        target_.up = 0.0f;
    }

    DUST_LOG_INF("up_pitch zero set: raw=%.2f deg -> new zero_offset=%.2f deg (old=%.2f deg)",
                 static_cast<double>(up_raw.position * kRadToDeg),
                 static_cast<double>(new_zero * kRadToDeg),
                 static_cast<double>(old_zero * kRadToDeg));
}

void GimbalManager::SetLiftSmallZero(float rad)
{
    const float clamped = std::clamp(rad, -30.0f * kDegToRad, 30.0f * kDegToRad);
    float old_val = 0.0f;
    {
        std::lock_guard<std::mutex> lock(control_mutex_);
        old_val = coop_task_.LiftSmallZero();
        coop_task_.SetLiftSmallZero(clamped);
        calib_dirty_ = true;
    }
    coop_task_.ClearLiftHold();

    DUST_LOG_INF("lift_small_yaw zero set: %.2f deg (old=%.2f deg)",
                 static_cast<double>(clamped * kRadToDeg),
                 static_cast<double>(old_val * kRadToDeg));
}

void GimbalManager::SetLiftUpTarget(float rad)
{
    const float clamped = std::clamp(rad, -20.0f * kDegToRad, 20.0f * kDegToRad);
    float old_val = 0.0f;
    {
        std::lock_guard<std::mutex> lock(control_mutex_);
        old_val         = lift_up_target_;
        lift_up_target_ = clamped;
        if (lift_cmd_ == 0)
        {
            target_.up = clamped;
        }
        calib_dirty_ = true;
    }

    DUST_LOG_INF("lift_up target set: %.2f deg (old=%.2f deg)",
                 static_cast<double>(clamped * kRadToDeg),
                 static_cast<double>(old_val * kRadToDeg));
}

void GimbalManager::ConsumeLiftSmallZeroRequest(const topic::gimbal::Feedback& feedback)
{
    bool do_zero = false;
    {
        std::lock_guard<std::mutex> lock(control_mutex_);
        if (pending_lift_small_zero_)
        {
            pending_lift_small_zero_ = false;
            do_zero                  = true;
        }
    }
    if (!do_zero)
    {
        return;
    }

    const motor::Feedback small_raw = ToMotor(feedback.motor[static_cast<uint8_t>(Slot::SmallYaw)]);
    if (!std::isfinite(small_raw.position))
    {
        return;
    }

    const float joint_pos = small_yaw_.ToJoint(small_raw).position;
    SetLiftSmallZero(joint_pos);
}

bool GimbalManager::CleanupInactiveModes(uint8_t shell_cmd)
{
    bool mode_exited = false;
    mode_exited |= small_calib_.Cleanup(shell_cmd == Cmd::SmallYawCalib, small_yaw_);
    mode_exited |= down_calib_.Cleanup(shell_cmd == Cmd::DownPitchCalib, pitch_down_);
    mode_exited |= solo_task_.Cleanup(shell_cmd == Cmd::SoloSmallYaw, shell_cmd == Cmd::SoloBigYaw, axes_);
    return mode_exited;
}

void GimbalManager::FinishCalibCommand(uint8_t expected_cmd, bool reset_coop, bool calib_dirty, bool reset_down_target)
{
    if (reset_coop)
    {
        coop_task_.Reset();
    }
    if (calib_dirty)
    {
        calib_dirty_ = true;
    }

    std::lock_guard<std::mutex> lock(control_mutex_);
    if (shell_cmd_ == expected_cmd)
    {
        shell_cmd_ = Cmd::Normal;
    }
    if (reset_down_target)
    {
        target_.down = (lift_cmd_ != 0) ? (45.0f * kDegToRad) : 0.0f;
    }
}

void GimbalManager::LogTickDebug(const TickContext& ctx, const Output& out) const
{
    const uint8_t big_yaw   = static_cast<uint8_t>(Slot::BigYaw);
    const uint8_t small_yaw = static_cast<uint8_t>(Slot::SmallYaw);
    const uint8_t up        = static_cast<uint8_t>(Slot::UpPitch);
    const uint8_t down      = static_cast<uint8_t>(Slot::DownPitch);

    DUST_LOG_DBG("gimbal_yaw",
                 "world_tgt=%.2f imu_yaw=%.2f big_j=%.2f big_w=%.2f big_tau=%.2f sm_j=%.2f sm_w=%.2f sm_tau=%.2f dt=%.3f",
                 static_cast<double>(ctx.world_target * kRadToDeg),
                 static_cast<double>(ctx.attitude.YawRad() * kRadToDeg),
                 static_cast<double>(ctx.big_joint.position * kRadToDeg),
                 static_cast<double>(ctx.big_joint.omega),
                 static_cast<double>(big_yaw_.ToDrive(out.torque[big_yaw])),
                 static_cast<double>(ctx.small_joint.position * kRadToDeg),
                 static_cast<double>(ctx.small_joint.omega),
                 static_cast<double>(small_yaw_.ToDrive(out.torque[small_yaw])),
                 static_cast<double>(ctx.dt));

    DUST_LOG_DBG("gimbal_pitch_down",
                 "target=%.2f now=%.2f omega=%.3f torque=%.2f dt=%.3f",
                 static_cast<double>(ctx.targets.down * kRadToDeg),
                 static_cast<double>(ctx.down_joint.position * kRadToDeg),
                 static_cast<double>(ctx.feedback.motor[down].omega),
                 static_cast<double>(out.torque[down]), static_cast<double>(ctx.dt));

    DUST_LOG_DBG("gimbal_pitch_up",
                 "target=%.2f now=%.2f mpos=%.2f e_deg=%.2f omega=%.3f gyro=%.3f/%.3f/%.3f z3=%.1f torque=%.2f tau_out=%.2f st=%u dt=%.3f",
                 static_cast<double>(ctx.targets.up * kRadToDeg),
                 static_cast<double>(ctx.attitude.pitch),
                 static_cast<double>(ctx.feedback.motor[up].position * kRadToDeg),
                 static_cast<double>(pitch_up_.LastError() * kRadToDeg),
                 static_cast<double>(ctx.feedback.motor[up].omega),
                 static_cast<double>(ctx.attitude.gyro[0]), static_cast<double>(ctx.attitude.gyro[1]), static_cast<double>(ctx.attitude.gyro[2]),
                 static_cast<double>(pitch_up_.LastDisturbance()),
                 static_cast<double>(out.torque[up]),
                 static_cast<double>(ctx.feedback.motor[up].torque),
                 static_cast<unsigned>(ctx.feedback.motor[up].status),
                 static_cast<double>(ctx.dt));

    // 单行同步对比：IMU 姿态 vs 电机编码器（同一拍，零时差）
    const motor::Joint up_j = pitch_up_.ToJoint(ToMotor(ctx.feedback.motor[up]));
    const float enc_yaw_deg = (ctx.big_joint.position + ctx.small_joint.position) * kRadToDeg;
    const float acc_norm    = std::sqrt(ctx.attitude.accel[0] * ctx.attitude.accel[0] +
                                        ctx.attitude.accel[1] * ctx.attitude.accel[1] +
                                        ctx.attitude.accel[2] * ctx.attitude.accel[2]);
    DUST_LOG_DBG("gimbal_cmp",
                 "imu_p=%.2f enc_p=%.2f imu_y=%.2f enc_y=%.2f roll=%.2f g=%.2f/%.2f/%.2f |a|=%.2f",
                 static_cast<double>(ctx.attitude.pitch),
                 static_cast<double>(up_j.position * kRadToDeg),
                 static_cast<double>(ctx.attitude.YawRad() * kRadToDeg),
                 static_cast<double>(enc_yaw_deg),
                 static_cast<double>(ctx.attitude.roll),
                 static_cast<double>(ctx.attitude.gyro[0]),
                 static_cast<double>(ctx.attitude.gyro[1]),
                 static_cast<double>(ctx.attitude.gyro[2]),
                 static_cast<double>(acc_norm));
}

void GimbalManager::Tick(const topic::gimbal::Feedback& feedback, const topic::imu::Attitude& attitude, float dt, Output& out)
{
    out = Output {};

    ConsumeBigYawZeroRequest(feedback);
    ConsumeUpPitchZeroRequest(feedback);
    ConsumeLiftSmallZeroRequest(feedback);

    uint8_t           shell_cmd = 0;
    uint8_t           lift_cmd  = 1;
    AxisTargets       targets {};
    AxisDithers       dithers {};
    VisionFeedforward vision_ff {};
    float             chassis_omega = 0.0f;
    {
        std::lock_guard<std::mutex> lock(control_mutex_);
        shell_cmd     = shell_cmd_;
        lift_cmd      = lift_cmd_;
        targets       = target_;
        dithers       = dither_;
        vision_ff     = vision_ff_;
        chassis_omega = chassis_omega_;
    }

    const uint8_t up   = static_cast<uint8_t>(Slot::UpPitch);
    const uint8_t down = static_cast<uint8_t>(Slot::DownPitch);

    const motor::Feedback down_raw = ToMotor(feedback.motor[down]);

    TickContext ctx {
        feedback,
        attitude,
        big_yaw_.ToJoint(ToMotor(feedback.motor[static_cast<uint8_t>(Slot::BigYaw)])),
        small_yaw_.ToJoint(ToMotor(feedback.motor[static_cast<uint8_t>(Slot::SmallYaw)])),
        pitch_down_.ToJoint(down_raw),
        targets,
        dithers,
        vision_ff,
        0.0f,
        chassis_omega,
        lift_cmd,
        false,
        dt,
    };

    if (!guard_.CheckInput(shell_cmd == Cmd::Disable, feedback, axes_, out))
    {
        ResetAll();
        LogTickDebug(ctx, out);
        return;
    }

    ctx.mode_exited = CleanupInactiveModes(shell_cmd);

    bool skip_down_step = false;
    switch (shell_cmd)
    {
        case Cmd::SmallYawCalib:
        {
            const auto res = small_calib_.Step(ctx, axes_, out);
            if (res.calib_dirty)
            {
                calib_dirty_ = true;
            }
            if (res.finished)
            {
                FinishCalibCommand(Cmd::SmallYawCalib, res.reset_coop, false, false);
            }
            break;
        }
        case Cmd::DownPitchCalib:
        {
            const auto res = down_calib_.Step(ctx, axes_, out, coop_task_.LiftSmallZero());
            if (res.calib_dirty)
            {
                calib_dirty_ = true;
            }
            if (res.finished)
            {
                FinishCalibCommand(Cmd::DownPitchCalib, res.reset_coop, false, true);
            }
            skip_down_step = true;
            break;
        }
        case Cmd::SoloSmallYaw:
        {
            const auto res = solo_task_.StepSmallYaw(ctx, axes_, out);
            if (res.target_initialized)
            {
                std::lock_guard<std::mutex> lock(control_mutex_);
                target_.small_yaw = res.init_target;
            }
            break;
        }
        case Cmd::SoloBigYaw:
        {
            const auto res = solo_task_.StepBigYaw(ctx, axes_, out);
            if (res.target_initialized)
            {
                std::lock_guard<std::mutex> lock(control_mutex_);
                target_.big_yaw = res.init_target;
            }
            break;
        }
        default:
            coop_task_.Step(ctx, axes_, out);
            break;
    }

    if (!skip_down_step)
    {
        out.torque[down] = pitch_down_.Step(down_raw, PitchDownInput{ ctx.targets.down, ctx.dithers.down }, ctx.dt);
    }
    out.torque[up]      = pitch_up_.Step(ToMotor(feedback.motor[up]),
                                         PitchUpInput{ attitude.pitch * kDegToRad, attitude.gyro[1], ctx.targets.up, ctx.vision_ff.pitch_vel, ctx.vision_ff.pitch_acc },
                                         ctx.dt);
    out.down_pitch_done = pitch_down_.Reached(ctx.down_joint, (ctx.lift_cmd != 0) ? (45.0f * kDegToRad) : 0.0f);

    if (guard_.ProtectOutput(axes_, out))
    {
        ResetAll();
    }
    out.cmd = topic::gimbal::Cmd::Normal;

    LogTickDebug(ctx, out);
}

void GimbalManager::ResetAll()
{
    {
        std::lock_guard<std::mutex> lock(control_mutex_);
        target_.up = 0.0f;
    }
    coop_task_.Reset();
    small_calib_.Reset();
    down_calib_.Reset();
    solo_task_.Reset();
    guard_.ResetSatFrames();
    axes_.ForEach([](auto& axis) { axis.Reset(); });
}

GimbalManager::CalibData GimbalManager::GetCalib() const
{
    return CalibData {
        big_yaw_.ZeroOffset()     * kRadToDeg,
        small_yaw_.ZeroOffset()   * kRadToDeg,
        pitch_up_.ZeroOffset()    * kRadToDeg,
        pitch_down_.ZeroOffset()  * kRadToDeg,
        pitch_down_.MinPosition() * kRadToDeg,
        pitch_down_.MaxPosition() * kRadToDeg,
        coop_task_.LiftSmallZero() * kRadToDeg,
        lift_up_target_ * kRadToDeg,
    };
}

bool GimbalManager::ConsumeCalibDirty()
{
    if (!calib_dirty_)
    {
        return false;
    }
    calib_dirty_ = false;
    return true;
}

} // namespace modules::gimbal
