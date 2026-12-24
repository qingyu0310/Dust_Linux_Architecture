/**
 * @file gimbal_types.hpp
 * @author qingyu
 * @brief 云台公共类型与轴引用打包（供 GimbalManager 与各任务类共享）
 * @version 1.0
 * @date 2026-12-22
 *
 * @copyright Copyright (c) 2026
 */

#pragma once

#include <cstdint>
#include "modules/gimbal/pitch_down.hpp"
#include "modules/gimbal/pitch_up.hpp"
#include "modules/gimbal/yaw_axis.hpp"
#include "modules/motor/dm_motor.hpp"
#include "topic/gimbal/gimbal.hpp"
#include "topic/imu/imu.hpp"

namespace modules::gimbal
{

inline constexpr uint8_t kSlotCount = topic::gimbal::kMotorSlots;   // 云台电机槽数（4）
inline constexpr float   kDegToRad  = 0.017453292519943295f;        // 度 → 弧度
inline constexpr float   kRadToDeg  = 57.29577951308232f;           // 弧度 → 度

/**
 * @brief 云台槽位（= PDO 云台块数组下标）
 */
enum class Slot : uint8_t
{
    BigYaw    = 0,   // 大 yaw
    SmallYaw  = 1,   // 小 yaw
    UpPitch   = 2,   // 上 pitch
    DownPitch = 3,   // 下 pitch
};

/**
 * @brief 四轴目标角（线程安全快照用）
 */
struct AxisTargets
{
    float big_yaw   = 0.0f;
    float small_yaw = 0.0f;
    float up        = 0.0f;
    float down      = 0.0f;
};

/**
 * @brief 辨识用环内力矩叠加激励
 */
struct AxisDithers
{
    float big_yaw   = 0.0f;
    float small_yaw = 0.0f;
    float down      = 0.0f;
};

/**
 * @brief 视觉下发的角速度与角加速度前馈
 */
struct VisionFeedforward
{
    float yaw_vel   = 0.0f;   // rad/s
    float yaw_acc   = 0.0f;   // rad/s²
    float pitch_vel = 0.0f;   // rad/s
    float pitch_acc = 0.0f;   // rad/s²
};

/**
 * @brief 单拍输出：四槽力矩 + 命令状态 + 重试请求
 */
struct TickOutput
{
    float              torque[kSlotCount] {};               // 四槽力矩 N·m
    topic::gimbal::Cmd cmd = topic::gimbal::Cmd::Normal;    // 统一命令状态
    bool               need_retry      = false;             // 需要 Retry 使能
    uint8_t            retry_slot      = 0;                 // 触发重试的槽
    bool               down_pitch_done = false;             // 下 pitch 残差是否在 ±1° 内（完成工作）
};

/**
 * @brief 四轴实例引用集合（供任务类直接驱动各轴，零拷贝开销）
 */
struct GimbalAxes
{
    BigYaw&    big_yaw;
    SmallYaw&  small_yaw;
    PitchUp&   pitch_up;
    PitchDown& pitch_down;

    template <typename Fn>
    bool Visit(uint8_t slot, Fn&& fn)
    {
        switch (static_cast<Slot>(slot))
        {
            case Slot::BigYaw:    return fn(big_yaw);
            case Slot::SmallYaw:  return fn(small_yaw);
            case Slot::UpPitch:   return fn(pitch_up);
            case Slot::DownPitch: return fn(pitch_down);
            default:              return false;
        }
    }

    template <typename Fn>
    void ForEach(Fn&& fn)
    {
        fn(big_yaw);
        fn(small_yaw);
        fn(pitch_up);
        fn(pitch_down);
    }

    bool AnyFaulted() const
    {
        return big_yaw.Faulted() || small_yaw.Faulted() || pitch_up.Faulted() || pitch_down.Faulted();
    }
};

/**
 * @brief 单拍控制上下文（供各任务类与调试日志共享）
 */
struct TickContext
{
    const topic::gimbal::Feedback& feedback;
    const topic::imu::Attitude&    attitude;

    motor::Joint big_joint   {};
    motor::Joint small_joint {};
    motor::Joint down_joint  {};

    AxisTargets       targets     {};
    AxisDithers       dithers     {};
    VisionFeedforward vision_ff   {};

    float        world_target  = 0.0f;
    float        chassis_omega = 0.0f;

    uint8_t      lift_cmd      = 1;
    bool         mode_exited  = false;
    float        dt           = 0.0f;
};

/**
 * @brief 协议反馈 → 电机反馈（唯一协议转换点）
 * @param raw PDO 云台反馈
 * @return 电机原始反馈
 */
inline motor::Feedback ToMotor(const topic::ecat_rx_pdo::GimbalFeedback& raw)
{
    return motor::Feedback { static_cast<motor::State>(raw.status), raw.position, raw.omega, raw.torque };
}

} // namespace modules::gimbal
