/**
 * @file gimbal.cpp
 * @author qingyu
 * @brief 云台总合管理类实现：门禁、健康、协调与输出（线程/收发在 trd_gimbal）
 * @version 3.0
 * @date 2026-12-11
 *
 * @copyright Copyright (c) 2026
 */

#include "modules/gimbal/gimbal.hpp"
#include "log.hpp"
#include <algorithm>
#include <cmath>

namespace modules::gimbal
{

/**
 * @brief 初始化各轴参数（不使能）
 * @param config 轴参数
 * @return true=成功
 */
bool GimbalManager::Init(const Config& config)
{
    big_yaw_.Init(config.big_yaw);
    small_yaw_.Init(config.small_yaw);
    pitch_up_.Init(config.pitch_up);
    pitch_down_.Init(config.pitch_down);

    {
        std::lock_guard<std::mutex> lock(control_mutex_);

        target_big_yaw_   = config.target_big_yaw;
        target_small_yaw_ = config.target_small_yaw;
        target_up_        = config.target_up;
        target_down_      = config.target_down;
        dither_big_yaw_   = 0.0f;
        dither_small_yaw_ = 0.0f;
        dither_down_      = 0.0f;
        shell_cmd_        = 0;
    }

    ResetAll();

    return true;
}

/**
 * @brief 设置调试命令
 * @param cmd 0=正常 1=失能 2=设置零点
 */
void GimbalManager::SetShellCmd(uint8_t cmd)
{
    std::lock_guard<std::mutex> lock(control_mutex_);

    shell_cmd_ = cmd;
}

/**
 * @brief 读取当前调试命令（线程安全）
 * @return 0=正常 1=失能 2=小 yaw 自动碰限位标定零点
 */
uint8_t GimbalManager::ShellCmd() const
{
    std::lock_guard<std::mutex> lock(control_mutex_);

    return shell_cmd_;
}

/**
 * @brief 设置目标角（线程安全；仅 pitch 两轴生效）
 * @param slot 槽位
 * @param rad  目标角 rad
 */
void GimbalManager::SetTarget(Slot slot, float rad)
{
    std::lock_guard<std::mutex> lock(control_mutex_);

    if (slot == Slot::BigYaw)
    {
        target_big_yaw_ = rad;
        yaw_coop_.SetWorldTarget(rad);
    }
    else if (slot == Slot::SmallYaw)
    {
        target_small_yaw_ = rad;
        yaw_coop_.SetWorldTarget(rad);
    }
    else if (slot == Slot::UpPitch)
    {
        target_up_ = rad;
    }
    else if (slot == Slot::DownPitch)
    {
        target_down_ = rad;
    }
}

/**
 * @brief 设置大 yaw 环内力矩叠加激励（线程安全，辨识用）
 * @param torque_nm 关节系叠加力矩 N·m
 */
void GimbalManager::SetDitherBigYaw(float torque_nm)
{
    std::lock_guard<std::mutex> lock(control_mutex_);

    dither_big_yaw_ = std::clamp(torque_nm, -3.0f, 3.0f);
}

/**
 * @brief 设置小 yaw 环内力矩叠加激励（线程安全，辨识用）
 * @param torque_nm 关节系叠加力矩 N·m
 */
void GimbalManager::SetDitherSmallYaw(float torque_nm)
{
    std::lock_guard<std::mutex> lock(control_mutex_);

    dither_small_yaw_ = std::clamp(torque_nm, -3.0f, 3.0f);
}

/**
 * @brief 设置下 pitch 环内力矩叠加激励（线程安全，辨识用）
 * @param torque_nm 关节系叠加力矩 N·m
 */
void GimbalManager::SetDitherDown(float torque_nm)
{
    std::lock_guard<std::mutex> lock(control_mutex_);

    dither_down_ = std::clamp(torque_nm, -3.0f, 3.0f);
}

/**
 * @brief 单拍：门禁 → 健康 → 协调 → 填输出
 * @param feedback 本拍云台反馈
 * @param attitude 本拍姿态解算结果（新鲜度由调用方判断）
 * @param dt       实测周期 s
 * @param out      本拍输出
 */
void GimbalManager::Tick(const topic::gimbal::Feedback& feedback, const topic::imu::Attitude& attitude, float dt, Output& out)
{
    out = Output {};

    uint8_t shell_cmd        = 0;
    float   target_big_yaw   = 0.0f;
    float   target_small_yaw = 0.0f;
    float   target_up        = 0.0f;
    float   target_down      = 0.0f;
    float   dither_big_yaw   = 0.0f;
    float   dither_small_yaw = 0.0f;
    float   dither_down      = 0.0f;

    {
        std::lock_guard<std::mutex> lock(control_mutex_);

        shell_cmd        = shell_cmd_;
        target_big_yaw   = target_big_yaw_;
        target_small_yaw = target_small_yaw_;
        target_up        = target_up_;
        target_down      = target_down_;
        dither_big_yaw   = dither_big_yaw_;
        dither_small_yaw = dither_small_yaw_;
        dither_down      = dither_down_;
    }

    if (shell_cmd == 1)
    {
        over_torque_latch_ = false;
        ResetAll();

        out.cmd = topic::gimbal::Cmd::Disable;

        return;
    }

    // SA 未开：不检查状态、不重试，只发空包
    if (!feedback.remote.IsOn(topic::ecat_rx_pdo::Control::Robot))
    {
        over_torque_latch_ = false;
        ResetAll();

        out.cmd = topic::gimbal::Cmd::Normal;

        return;
    }

    if (over_torque_latch_)
    {
        ResetAll();

        out.cmd = topic::gimbal::Cmd::Normal;

        return;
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

    check(big_yaw_,    static_cast<uint8_t>(Slot::BigYaw));
    check(small_yaw_,  static_cast<uint8_t>(Slot::SmallYaw));
    check(pitch_up_,   static_cast<uint8_t>(Slot::UpPitch));
    check(pitch_down_, static_cast<uint8_t>(Slot::DownPitch));

    // 任意一轴错误锁存：整台云台锁零力矩，不再触发使能重试
    if (AnyFaulted())
    {
        ResetAll();

        out.cmd = topic::gimbal::Cmd::Normal;

        return;
    }

    if (need_enable)
    {
        ResetAll();

        out.need_retry = true;
        out.retry_slot = need_slot;
        out.cmd        = topic::gimbal::Cmd::Normal;

        DUST_LOG_WRN("gimbal retry: st=%u/%u/%u/%u (0=未上电 1=失能 2=使能 3=错误)",
                     static_cast<unsigned>(feedback.motor[0].status), static_cast<unsigned>(feedback.motor[1].status),
                     static_cast<unsigned>(feedback.motor[2].status), static_cast<unsigned>(feedback.motor[3].status));

        return;
    }

    const uint8_t big_yaw   = static_cast<uint8_t>(Slot::BigYaw);
    const uint8_t small_yaw = static_cast<uint8_t>(Slot::SmallYaw);
    const uint8_t up        = static_cast<uint8_t>(Slot::UpPitch);
    const uint8_t down      = static_cast<uint8_t>(Slot::DownPitch);

    // 大小 yaw 协同：±40° 软限内小 yaw 先动、大 yaw 不动；超软限才推大 yaw
    const motor::Feedback big_raw     = ToMotor(feedback.motor[big_yaw]);
    const motor::Feedback small_raw   = ToMotor(feedback.motor[small_yaw]);
    const motor::Joint    big_joint   = big_yaw_.ToJoint(big_raw);
    const motor::Joint    small_joint = small_yaw_.ToJoint(small_raw);
    const motor::Joint    down_joint  = pitch_down_.ToJoint(ToMotor(feedback.motor[down]));

    const float world_yaw   = static_cast<float>(algorithm::math::normalize_radian_pm_pi(static_cast<double>(attitude.yaw * kDegToRad)));
    const float world_omega = -attitude.gyro[2];   // IMU 倒装（roll≈±180°），gyro_z 与 world_yaw 反向

    float big_target   = 0.0f;
    float small_target = 0.0f;
    float world_target = 0.0f;

    if (shell_cmd == 2)
    {
        if (solo_small_yaw_active_)
        {
            solo_small_yaw_active_ = false;
            small_yaw_.Reset();
        }
        if (solo_big_yaw_active_)
        {
            solo_big_yaw_active_ = false;
            big_yaw_.Reset();
            small_yaw_.Reset();
        }
        StepSmallYawCalib(big_raw, small_raw, big_joint, small_joint, dt, out);
    }
    else if (shell_cmd == 3)
    {
        if (calib_phase_ != CalibPhase::Idle)
        {
            calib_phase_ = CalibPhase::Idle;
            small_yaw_.Reset();
        }
        if (solo_big_yaw_active_)
        {
            solo_big_yaw_active_ = false;
            big_yaw_.Reset();
            small_yaw_.Reset();
        }
        if (!solo_small_yaw_active_)
        {
            solo_big_lock_         = big_joint.position;
            solo_small_yaw_active_ = true;
            {
                std::lock_guard<std::mutex> lock(control_mutex_);
                target_small_yaw_ = small_joint.position;
            }
            target_small_yaw = small_joint.position;
            small_yaw_.Reset();
        }

        // 锁死大 yaw 在当前关节角，小 yaw 脱开 YawCoop 直接按关节角闭环（纯单轴辨识）
        out.torque[big_yaw]   = big_yaw_.Step(big_raw, BigYawInput{ big_joint.position, solo_big_lock_, big_joint.omega, 0.0f, 0.0f }, dt);
        out.torque[small_yaw] = small_yaw_.Step(small_raw, SmallYawInput{ small_joint.position, target_small_yaw, small_joint.omega, dither_small_yaw }, dt);
    }
    else if (shell_cmd == 4)
    {
        if (calib_phase_ != CalibPhase::Idle)
        {
            calib_phase_ = CalibPhase::Idle;
            small_yaw_.Reset();
        }
        if (solo_small_yaw_active_)
        {
            solo_small_yaw_active_ = false;
            small_yaw_.Reset();
        }
        if (!solo_big_yaw_active_)
        {
            solo_big_yaw_active_ = true;
            {
                std::lock_guard<std::mutex> lock(control_mutex_);
                target_big_yaw_ = big_joint.position;
            }
            target_big_yaw = big_joint.position;
            big_yaw_.Reset();
            small_yaw_.Reset();
        }

        // 锁死小 yaw 在 0°，大 yaw 脱开 YawCoop 直接按关节角闭环（纯单轴辨识）
        out.torque[small_yaw] = small_yaw_.Step(small_raw, SmallYawInput{ small_joint.position, 0.0f, small_joint.omega, 0.0f }, dt);
        out.torque[big_yaw]   = big_yaw_.Step(big_raw, BigYawInput{ big_joint.position, target_big_yaw, big_joint.omega, 0.0f, dither_big_yaw }, dt);
    }
    else
    {
        if (calib_phase_ != CalibPhase::Idle)
        {
            calib_phase_ = CalibPhase::Idle;
            small_yaw_.Reset();
            yaw_coop_.Init(big_joint.position, world_yaw);
        }
        if (solo_small_yaw_active_)
        {
            solo_small_yaw_active_ = false;
            small_yaw_.Reset();
            yaw_coop_.Init(big_joint.position, world_yaw);
        }
        if (solo_big_yaw_active_)
        {
            solo_big_yaw_active_ = false;
            big_yaw_.Reset();
            small_yaw_.Reset();
            yaw_coop_.Init(big_joint.position, world_yaw);
        }

        if (!yaw_coop_.Ready())
        {
            yaw_coop_.Init(big_joint.position, world_yaw);
        }

        yaw_coop_.Update(feedback.remote.axis[2], world_yaw, big_joint.position, small_joint.position, down_joint.position, dt, big_target, small_target, world_target);

        out.torque[small_yaw] = small_yaw_.Step(small_raw, SmallYawInput{ world_yaw, world_target, world_omega, dither_small_yaw }, dt);
        out.torque[big_yaw]   = big_yaw_.Step(big_raw, BigYawInput{ big_joint.position, big_target, big_joint.omega, out.torque[small_yaw], dither_big_yaw }, dt);
    }

    out.torque[down] 	  = pitch_down_.Step(ToMotor(feedback.motor[down]), PitchDownInput{ target_down, dither_down }, dt);
    out.torque[up]   	  = pitch_up_.Step(ToMotor(feedback.motor[up]), PitchUpInput{ attitude.pitch * kDegToRad, -attitude.gyro[1], target_up }, dt);
    out.down_pitch_done   = pitch_down_.Reached(down_joint, target_down);

    // 最终发送力矩保护：非有限值 / 严格超限立即锁 0；正常满幅饱和连续超过 200 拍（200 ms）锁 0
    static constexpr uint16_t kSatFramesLimit = 200;

    for (uint8_t i = 0; i < kSlotCount; ++i)
    {
        float max_torque = 0.0f;
        VisitAxis(i, [&](auto& axis) { max_torque = axis.MaxTorque(); return true; });

        const float tau     = out.torque[i];
        const float abs_tau = std::fabs(tau);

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

        const bool hard_over = !std::isfinite(tau) || (max_torque > 0.0f && abs_tau > max_torque + 0.01f);
        const bool sat_trip  = (sat_frames_[i] >= kSatFramesLimit);

        if (hard_over || sat_trip)
        {
            const uint16_t sat_count = sat_frames_[i];
            over_torque_latch_ = true;
            ResetAll();
            for (uint8_t j = 0; j < kSlotCount; ++j)
            {
                out.torque[j] = 0.0f;
            }

            DUST_LOG_ERR("gimbal slot%u over torque limit (%.2f / %.2f, sat=%u), all torques locked to 0",
                         static_cast<unsigned>(i),
                         static_cast<double>(tau),
                         static_cast<double>(max_torque),
                         static_cast<unsigned>(sat_count));
            break;
        }
    }

    out.cmd = topic::gimbal::Cmd::Normal;

    DUST_LOG_DBG("gimbal_yaw",
                 "world_tgt=%.2f imu_yaw=%.2f big_j=%.2f big_w=%.2f big_tau=%.2f sm_j=%.2f sm_w=%.2f sm_tau=%.2f dt=%.3f",
                 static_cast<double>(world_target * kRadToDeg),
                 static_cast<double>(world_yaw * kRadToDeg),
                 static_cast<double>(big_joint.position * kRadToDeg),
                 static_cast<double>(big_joint.omega),
                 static_cast<double>(big_yaw_.ToDrive(out.torque[big_yaw])),
                 static_cast<double>(small_joint.position * kRadToDeg),
                 static_cast<double>(small_joint.omega),
                 static_cast<double>(small_yaw_.ToDrive(out.torque[small_yaw])),
                 static_cast<double>(dt));

    DUST_LOG_DBG("gimbal_pitch_down",
                 "target=%.2f now=%.2f omega=%.3f torque=%.2f dt=%.3f",
                 static_cast<double>(target_down * kRadToDeg),
                 static_cast<double>(down_joint.position * kRadToDeg),
                 static_cast<double>(feedback.motor[down].omega),
                 static_cast<double>(out.torque[down]), static_cast<double>(dt));

    DUST_LOG_DBG("gimbal_pitch_up",
                 "target=%.2f now=%.2f mpos=%.2f e_deg=%.2f omega=%.3f gyro=%.3f/%.3f/%.3f z3=%.1f torque=%.2f tau_out=%.2f st=%u dt=%.3f",
                 static_cast<double>(target_up * kRadToDeg),
                 static_cast<double>(attitude.pitch),
                 static_cast<double>(feedback.motor[up].position * kRadToDeg),
                 static_cast<double>(pitch_up_.LastError() * kRadToDeg),
                 static_cast<double>(feedback.motor[up].omega),
                 static_cast<double>(attitude.gyro[0]), static_cast<double>(attitude.gyro[1]), static_cast<double>(attitude.gyro[2]),
                 static_cast<double>(pitch_up_.LastDisturbance()),
                 static_cast<double>(out.torque[up]),
                 static_cast<double>(feedback.motor[up].torque),
                 static_cast<unsigned>(feedback.motor[up].status),
                 static_cast<double>(dt));
}

/**
 * @brief 协议反馈 → 电机量（唯一协议转换点）
 * @param raw PDO 云台反馈
 * @return 电机原始反馈
 */
motor::Feedback GimbalManager::ToMotor(const topic::ecat_rx_pdo::GimbalFeedback& raw)
{
    return motor::Feedback { static_cast<motor::State>(raw.status), raw.position, raw.omega, raw.torque };
}

/**
 * @brief 复位两轴控制器状态
 */
void GimbalManager::ResetAll()
{
    yaw_coop_.Reset();
    calib_phase_           = CalibPhase::Idle;
    calib_timer_           = 0.0f;
    calib_stall_timer_     = 0.0f;
    solo_small_yaw_active_ = false;
    solo_big_yaw_active_   = false;
    ForEach([](auto& axis) { axis.Reset(); });
    for (uint8_t i = 0; i < kSlotCount; ++i)
    {
        sat_frames_[i] = 0;
    }
}

/**
 * @brief 小 yaw 自动碰硬限位标定零点（锁大 yaw，LQR 慢速递增目标角扫两侧限位后回零退出）
 */
void GimbalManager::StepSmallYawCalib(const motor::Feedback& big_raw, const motor::Feedback& small_raw, const motor::Joint& big_joint, const motor::Joint& small_joint, float dt, Output& out)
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

    auto finish_calib = [&](bool reset_loops)
    {
        if (reset_loops)
        {
            small_yaw_.Reset();
            yaw_coop_.Reset();
        }
        calib_phase_ = CalibPhase::Idle;
        {
            std::lock_guard<std::mutex> lock(control_mutex_);
            if (shell_cmd_ == 2)
            {
                shell_cmd_ = 0;
            }
        }
        out.torque[small_yaw] = 0.0f;
    };

    if (calib_phase_ == CalibPhase::Idle)
    {
        calib_big_target_   = big_joint.position;
        calib_small_target_ = small_joint.position;
        calib_phase_        = CalibPhase::SeekPos;
        calib_timer_        = 0.0f;
        calib_stall_timer_  = 0.0f;
        DUST_LOG_INF("small_yaw zero calib: start (big_yaw locked at %.2f deg)", static_cast<double>(calib_big_target_ * kRadToDeg));
    }

    out.torque[big_yaw] = big_yaw_.Step(big_raw, BigYawInput{big_joint.position, calib_big_target_, big_joint.omega, 0.0f, 0.0f}, dt);

    if (calib_phase_ == CalibPhase::SeekPos || calib_phase_ == CalibPhase::SeekNeg)
    {
        const bool seeking_pos = (calib_phase_ == CalibPhase::SeekPos);
        calib_small_target_ += (seeking_pos ? kCalibSweepRate : -kCalibSweepRate) * dt;
        calib_small_target_  = std::clamp(calib_small_target_, small_joint.position - kCalibMaxLead, small_joint.position + kCalibMaxLead);
        const float tau      = std::clamp(kCalibLqrK1 * (calib_small_target_ - small_joint.position) - kCalibLqrK2 * small_joint.omega, -kCalibTorqueMax, kCalibTorqueMax);
        calib_timer_ += dt;
        calib_stall_timer_ = (calib_timer_ >= kMinSeekTime && std::fabs(small_joint.omega) < kStallOmega)
                           ? (calib_stall_timer_ + dt) : 0.0f;
        out.torque[small_yaw] = small_yaw_.ToDrive(tau);

        if ((calib_timer_ >= kMinSeekTime && calib_stall_timer_ >= kStallConfirm) || calib_timer_ >= kSeekTimeout)
        {
            if (seeking_pos)
            {
                calib_pos_raw_      = small_raw.position;
                calib_small_target_ = small_joint.position;
                calib_phase_        = CalibPhase::SeekNeg;
                calib_timer_        = 0.0f;
                calib_stall_timer_  = 0.0f;
                DUST_LOG_INF("small_yaw zero calib: pos_raw=%.2f deg", static_cast<double>(calib_pos_raw_ * kRadToDeg));
            }
            else
            {
                calib_neg_raw_     = small_raw.position;
                const float travel = std::fabs(calib_pos_raw_ - calib_neg_raw_);
                if (travel < kMinTravelRad)
                {
                    DUST_LOG_ERR("small_yaw zero calib aborted: travel=%.2f deg (<20 deg), raw=[%.2f, %.2f] deg",
                                 static_cast<double>(travel * kRadToDeg),
                                 static_cast<double>(calib_neg_raw_ * kRadToDeg),
                                 static_cast<double>(calib_pos_raw_ * kRadToDeg));
                    finish_calib(false);
                    return;
                }

                const float old_zero   = small_yaw_.ZeroOffset();
                const float center_raw = 0.5f * (calib_pos_raw_ + calib_neg_raw_);
                const float new_zero   = small_yaw_.ToJoint(motor::Feedback{motor::State::Enabled, center_raw, 0.0f, 0.0f}).position + old_zero;
                small_yaw_.SetZeroOffset(new_zero);

                calib_small_target_   = small_yaw_.ToJoint(small_raw).position;
                calib_phase_          = CalibPhase::ReturnZero;
                calib_timer_          = 0.0f;
                calib_stall_timer_    = 0.0f;
                out.torque[small_yaw] = 0.0f;

                DUST_LOG_INF("small_yaw zero calib done: raw=[%.2f, %.2f] deg (span=%.2f deg) -> new zero_offset=%.2f deg (old=%.2f deg)",
                             static_cast<double>(calib_neg_raw_ * kRadToDeg),
                             static_cast<double>(calib_pos_raw_ * kRadToDeg),
                             static_cast<double>(travel * kRadToDeg),
                             static_cast<double>(new_zero * kRadToDeg),
                             static_cast<double>(old_zero * kRadToDeg));
            }
        }
        return;
    }

    if (calib_phase_ == CalibPhase::ReturnZero)
    {
        calib_timer_ += dt;
        const float step = kCalibSweepRate * dt;
        if (calib_small_target_ > step)
        {
            calib_small_target_ -= step;
        }
        else if (calib_small_target_ < -step)
        {
            calib_small_target_ += step;
        }
        else
        {
            calib_small_target_ = 0.0f;
        }
        const float tau = std::clamp(kCalibLqrK1 * (calib_small_target_ - small_joint.position) - kCalibLqrK2 * small_joint.omega, -kCalibTorqueMax, kCalibTorqueMax);
        out.torque[small_yaw] = small_yaw_.ToDrive(tau);

        if ((std::fabs(small_joint.position) < 2.0f * kDegToRad && std::fabs(small_joint.omega) < 0.10f) || calib_timer_ >= kReturnTimeout)
        {
            finish_calib(true);
        }
        return;
    }

    out.torque[small_yaw] = 0.0f;
}

} // namespace modules::gimbal
