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
    pitch_up_.Init(config.pitch_up);
    pitch_down_.Init(config.pitch_down);

    {
        std::lock_guard<std::mutex> lock(control_mutex_);

        target_up_   = config.target_up;
        target_down_ = config.target_down;
        disable_     = false;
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

    if (slot == Slot::UpPitch)
    {
        target_up_ = rad;
    }
    else if (slot == Slot::DownPitch)
    {
        target_down_ = rad;
    }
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

    bool  disable     = false;
    float target_up   = 0.0f;
    float target_down = 0.0f;

    {
        std::lock_guard<std::mutex> lock(control_mutex_);

        disable     = disable_;
        target_up   = target_up_;
        target_down = target_down_;
    }

    if (disable)
    {
        ResetAll();

        out.cmd = topic::gimbal::Cmd::Disable;

        return;
    }

    // SA 未开：不检查状态、不重试，只发空包
    if (!feedback.remote.IsOn(topic::ecat_rx_pdo::Control::Robot))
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

    check(pitch_up_,   static_cast<uint8_t>(Slot::UpPitch));
    check(pitch_down_, static_cast<uint8_t>(Slot::DownPitch));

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

    const uint8_t up   = static_cast<uint8_t>(Slot::UpPitch);
    const uint8_t down = static_cast<uint8_t>(Slot::DownPitch);

    // 大/小 yaw 槽暂未接入：保持零力矩、命令状态照常下发
    out.torque[down] = pitch_down_.Step(ToMotor(feedback.motor[down]), PitchDownInput{target_down}, dt);

    // 上 pitch 接管门禁：下 pitch 关节角到位且姿态新鲜
    const motor::Joint down_joint = pitch_down_.ToJoint(ToMotor(feedback.motor[down]));
    const bool         up_allowed = pitch_down_.Reached(down_joint, target_down);

    if (up_allowed)
    {
        out.torque[up] = pitch_up_.Step(ToMotor(feedback.motor[up]), PitchUpInput{attitude.pitch * kDegToRad, target_up}, dt);
    }
    else
    {
        pitch_up_.Reset();
        out.torque[up] = 0.0f;
    }

    // 错误锁存的槽强制零力矩
    for (uint8_t i = 0; i < kSlotCount; ++i)
    {
        if (VisitAxis(i, [](auto& axis) { return axis.Faulted(); }))
        {
            out.torque[i] = 0.0f;
        }
    }

    out.cmd = topic::gimbal::Cmd::Normal;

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
    return motor::Feedback {
        static_cast<motor::State>(raw.status),
        raw.position,
        raw.omega,
        raw.torque,
    };
}

/**
 * @brief 复位两轴控制器状态
 */
void GimbalManager::ResetAll()
{
    ForEach([](auto& axis) { axis.Reset(); });
}

} // namespace modules::gimbal
