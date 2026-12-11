/**
 * @file trd_gimbal.hpp
 * @author qingyu
 * @brief 云台上位机侧参数 —— pitch 两轴配置表（yaw 暂未接入）
 * @version 0.24
 * @date 2026-12-11
 *
 * @copyright Copyright (c) 2026
 *
 * 槽位与 RxPDO / TxPDO 的云台块下标一一对应：
 * 0 大 yaw、1 小 yaw、2 上 pitch、3 下 pitch。
 * 当前只接 2/3 两个 pitch 轴；0/1 yaw 槽保留，按零力矩透传。
 */

#pragma once

#include <cstdint>
#include "modules/gimbal/gimbal.hpp"

namespace thread::gimbal
{

constexpr uint8_t kMotorCount = modules::gimbal::kSlotCount;   // 云台电机数

constexpr float   kDegToRad   = modules::gimbal::kDegToRad;    // 度 → 弧度
constexpr float   kRadToDeg   = modules::gimbal::kRadToDeg;    // 弧度 → 度
constexpr float   kControlDT  = 0.001f;                        // 控制周期 s

using Slot = modules::gimbal::Slot;

// 下 pitch 控制器参数：增益照下位机，限位与零位照本机实测
constexpr modules::gimbal::PitchDown::Config kPitchDownConfig
{
    { "down_pitch", -1.0f, -65.40f * kDegToRad, 7.0f },   // motor：方向/零位/力矩上限
     20.0f,                    // kp
     5.0f,                     // kd
     0.0f    * kDegToRad,      // position_min：0°（零位系）
     80.0f   * kDegToRad,      // position_max：80°（零位系）
     2.0f,                     // curve_duration：目标平滑时长 s
     10.0f   * kDegToRad,      // reach_band：到位判据 ±10°（上 pitch 接管门禁）
};

// 上 pitch 控制器参数：LQR + ESO（增益由 scripts/gimbal_lqr_tune.py 离线整定）
constexpr modules::gimbal::PitchUp::Config kPitchUpConfig
{
    { "up_pitch", 1.0f, 0.0f, 7.0f },   // motor：方向/零位/力矩上限
    { 14.395659f, 0.814277f },          // LQR K=[角度项, 角速度项]
     20.0f,                             // ESO 带宽 ωo rad/s
     287.109f,                          // eso_b0 = 1/J
    -20.0f * kDegToRad,                 // position_min
     20.0f * kDegToRad,                 // position_max
     0.05f,                             // speed_thresh：|ω|<0.05 rad/s 视为停住
     0.05f * kDegToRad,                 // deadband：0.05° 误差死区
     1.0f,                              // freeze_div：停住时 ESO 降频倍数（1=不降频）
};

// 各轴总参数 + 默认目标（yaw 暂未接入）
constexpr modules::gimbal::GimbalManager::Config kGimbalConfig
{
    kPitchUpConfig,
    kPitchDownConfig,
};

} // namespace thread::gimbal
