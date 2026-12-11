/**
 * @file ecat_rx_pdo.hpp
 * @author qingyu
 * @brief EtherCAT RxPDO 反馈线格式：下位机 → 上位机的遥控 / IMU / DJI / 达妙电机
 * @version 0.9
 * @date 2026-12-09
 *
 * @copyright Copyright (c) 2026
 *
 * 只描述上位机收进来的那一半载荷结构，不定义偏移；
 * 整帧组装与偏移见 project/thread/ethercat/pdo_layout.hpp。
 */

#pragma once

#include <cstdint>
#include <cstring>
#include <type_traits>

namespace topic::ecat_rx_pdo
{

#pragma pack(push, 1)

/**
 * @brief 遥控开关位（对应 controls 的 bit）
 */
enum class Control : uint8_t
{
    Robot    = 0,   // 整车总开关
    Spin     = 1,   // 底盘 Spin
    Shoot    = 2,   // 射击
    Reload   = 3,   // 装填
    AutoAim  = 4,   // 自瞄
    Supercap = 5,   // 超级电容
    Custom1  = 6,   // 自定义 1
    Custom2  = 7,   // 自定义 2
    Custom3  = 8,   // 自定义 3
    Custom4  = 9,   // 自定义 4
    Custom5  = 10,  // 自定义 5
};

/**
 * @brief TxPDO 遥控反馈
 */
struct RemoteFeedback
{
    uint32_t source_seq;             // 遥控消息帧序号；0 = 还没收到过遥控数据
    uint32_t sample_tick_us;         // 该帧采样时刻，MCU 本地 µs（非 PDO 组帧时刻）
    float    axis[4];                // 归一化 [-1, 1]：chassisx / chassisy / yaw / pitch
    uint16_t controls;               // 开关位，位定义见 Control
    uint8_t  protocol;               // 遥控协议；0 = 未报告
    uint8_t  status;                 // bit0 = 收到过有效遥控帧；bit1 保留

    /**
     * @brief 开关位是否置位
     * @param control 开关位
     * @return true=该位为 1
     */
    bool IsOn(Control control) const
    {
        return (controls & (1u << static_cast<uint8_t>(control))) != 0;
    }
};

/**
 * @brief TxPDO IMU 反馈
 */
struct ImuFeedback
{
    uint32_t source_seq;             // IMU 姿态帧序号；0 = 还没收到过姿态数据
    uint32_t sample_tick_us;         // 该帧采样时刻，MCU 本地 µs
    float    yaw;                    // 偏航角，度
    float    pitch;                  // 俯仰角，度
    float    quaternion[4];          // 姿态四元数 w, x, y, z
    float    gyro[3];                // 角速度，rad/s
    float    accel[3];               // 加速度，m/s²
    uint16_t flags;                  // bit0 = 已产生过姿态；其余保留为 0
};

/**
 * @brief TxPDO DJI 电机反馈（每槽 9 B）
 */
struct DjiMotorFeedback
{
    bool     status;                 // true = 在线（槽位 = 数组下标）
    float    omega;                  // 轮角速度 rad/s
    float    current;                // 实际电流 A
};

/**
 * @brief 达妙电机状态（反馈块 status 字段）
 */
enum class DmState : uint8_t
{
    Unpowered = 0,                  // 未上电：无反馈（超时）
    Disabled  = 1,                  // 已反馈，但处于失能态
    Enabled   = 2,                  // 已使能
    Error     = 3,                  // 错误（具体错误码见驱动）
};

/**
 * @brief TxPDO 达妙电机反馈（每槽 13 B，共 4 槽）
 */
struct GimbalFeedback
{
    DmState status;                  // 电机状态（槽位 = 数组下标）
    float   position;                // 输出轴角度 rad
    float   omega;                   // 输出轴角速度 rad/s
    float   torque;                  // 实际力矩 N·m
};

#pragma pack(pop)

static_assert(sizeof(float) == 4, "PDO requires IEEE 754 binary32");
static_assert(sizeof(RemoteFeedback) == 28, "RemoteFeedback must be 28 bytes");
static_assert(sizeof(ImuFeedback) == 58, "ImuFeedback must be 58 bytes");
static_assert(sizeof(DjiMotorFeedback) == 9, "DjiMotorFeedback must be 9 bytes");
static_assert(sizeof(GimbalFeedback) == 13, "GimbalFeedback must be 13 bytes");
static_assert(std::is_trivially_copyable_v<RemoteFeedback>);
static_assert(std::is_trivially_copyable_v<ImuFeedback>);
static_assert(std::is_trivially_copyable_v<DjiMotorFeedback>);
static_assert(std::is_trivially_copyable_v<GimbalFeedback>);

} // namespace topic::ecat_rx_pdo
