/**
 * @file trd_gimbal.hpp
 * @author qingyu
 * @brief 云台四颗达妙电机的上位机侧参数 —— 槽位、力矩上限、减速比、关节限位
 * @version 0.2
 * @date 2026-12-09
 *
 * @copyright Copyright (c) 2026
 *
 * 槽位与 RxPDO / TxPDO 的云台块下标一一对应：
 * 0 大 yaw、1 小 yaw、2 上 pitch、3 下 pitch。
 */

#pragma once

#include <cstdint>

namespace thread::gimbal
{

constexpr uint8_t kMotorCount = 4;                		 	// 云台电机数

inline float gimbal_disable = 0.0f;   // 1 = 持续给四颗电机发失能命令
constexpr float   kDegToRad   = 0.017453292519943295f;  	// 度 → 弧度
constexpr float   kControlDT  = 0.001f;            			// 控制周期 s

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
 * @brief 单槽上位机参数
 */
struct MotorSpec
{
    float torque_max;      // 本地力矩上限 N·m（主站不能超过）
    float gear_ratio;      // 关节角 → 电机角减速比
    float position_min;    // 关节角下限 rad
    float position_max;    // 关节角上限 rad
};

constexpr MotorSpec kMotorSpecs[kMotorCount] = {
    {4.0f, 10.0f, -3.14159265f, 3.14159265f},              		 // 大 yaw：连续
    {4.0f, 10.0f, -3.14159265f, 3.14159265f},              		 // 小 yaw：连续
    {7.0f,  1.0f, -20.0f * kDegToRad, 60.0f * kDegToRad},        // 上 pitch：[-20°, 60°]
    {4.0f,  1.0f,   0.0f * kDegToRad, 80.0f * kDegToRad},        // 下 pitch：[0°, 80°]
};

// 各槽位置环增益（ki 均为 0）
constexpr float kPidKp[kMotorCount] = {1.2f,  0.8f, 1.2f,   100.0f};   // 大 yaw / 小 yaw / 上 pitch / 下 pitch
constexpr float kPidKd[kMotorCount] = {0.45f, 0.2f, 0.075f, 10.0f};

} // namespace thread::gimbal
