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
        disable_          = false;
    }

    ResetAll();

    return true;
}

/**
 * @brief 设置调试失能
 * @param disable true=各轴失能、零力矩
 */
void GimbalManager::SetDisable(bool disable)
{
    std::lock_guard<std::mutex> lock(control_mutex_);

    disable_ = disable;
}

/**
 * @brief 设置目标角（线程安全；仅 pitch 两轴生效）
 * @param slot 槽位
 * @param rad  目标角 rad
 */
void GimbalManager::SetTarget(Slot slot, float rad)
{
    std::lock_guard<std::mutex> lock(control_mutex_);

    if (slot == Slot::BigYaw || slot == Slot::SmallYaw)
    {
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

    bool  disable          = false;
    float target_big_yaw   = 0.0f;
    float target_small_yaw = 0.0f;
    float target_up        = 0.0f;
    float target_down      = 0.0f;
    float dither_big_yaw   = 0.0f;
    float dither_small_yaw = 0.0f;
    float dither_down      = 0.0f;

    {
        std::lock_guard<std::mutex> lock(control_mutex_);

        disable          = disable_;
        target_big_yaw   = target_big_yaw_;
        target_small_yaw = target_small_yaw_;
        target_up        = target_up_;
        target_down      = target_down_;
        dither_big_yaw   = dither_big_yaw_;
        dither_small_yaw = dither_small_yaw_;
        dither_down      = dither_down_;
    }

    if (disable)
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

    const float world_yaw = static_cast<float>(algorithm::math::normalize_radian_pm_pi(static_cast<double>(attitude.yaw * kDegToRad)));

    if (!yaw_coop_.Ready())
    {
        yaw_coop_.Init(big_joint.position, world_yaw);
    }

    float big_target   = 0.0f;
    float small_target = 0.0f;
    float world_target = 0.0f;
    yaw_coop_.Update(feedback.remote.axis[2], world_yaw, big_joint.position, small_joint.position, down_joint.position, dt,
                     big_target, small_target, world_target);

    const float world_omega      = -attitude.gyro[2];   // IMU 倒装（roll≈±180°），gyro_z 与 world_yaw 反向
    const float big_world_omega  = world_omega - small_joint.omega;
    const float big_world_yaw    = static_cast<float>(algorithm::math::normalize_radian_pm_pi(static_cast<double>(world_yaw - small_joint.position)));
    const float big_world_target = static_cast<float>(algorithm::math::normalize_radian_pm_pi(static_cast<double>(world_target - small_target)));

    out.torque[big_yaw]   = big_yaw_.Step(big_raw, BigYawInput{big_world_yaw, big_world_target, big_world_omega, dither_big_yaw}, dt);
    out.torque[small_yaw] = small_yaw_.Step(small_raw, SmallYawInput{world_yaw, world_target, world_omega, dither_small_yaw}, dt);

    out.torque[down] = pitch_down_.Step(ToMotor(feedback.motor[down]), PitchDownInput{target_down, dither_down}, dt);
    out.torque[up]   = pitch_up_.Step(ToMotor(feedback.motor[up]), PitchUpInput{attitude.pitch * kDegToRad, target_up}, dt);
    out.down_pitch_done = pitch_down_.Reached(down_joint, target_down);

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
                 "world_tgt=%.2f imu_yaw=%.2f big_j=%.2f big_w=%.2f big_tau=%.2f sm_j=%.2f sm_w=%.2f sm_tau=%.2f",
                 static_cast<double>(world_target * kRadToDeg),
                 static_cast<double>(world_yaw * kRadToDeg),
                 static_cast<double>(big_joint.position * kRadToDeg),
                 static_cast<double>(big_joint.omega),
                 static_cast<double>(big_yaw_.ToDrive(out.torque[big_yaw])),
                 static_cast<double>(small_joint.position * kRadToDeg),
                 static_cast<double>(small_joint.omega),
                 static_cast<double>(small_yaw_.ToDrive(out.torque[small_yaw])));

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
    ForEach([](auto& axis) { axis.Reset(); });
    for (uint8_t i = 0; i < kSlotCount; ++i)
    {
        sat_frames_[i] = 0;
    }
}

} // namespace modules::gimbal
