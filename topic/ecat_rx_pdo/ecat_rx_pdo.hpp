/**
 * @file ecat_rx_pdo.hpp
 * @author qingyu
 * @brief EtherCAT RxPDO 反馈线格式：下位机 → 上位机的遥控 / IMU / DJI / 达妙电机
 * @version 1.0
 * @date 2026-12-11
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

#pragma pack(push, 4)

/**
 * @brief 遥控两态开关位（对应 controls 的 bit0~6，即下位机 start1~7）
 */
enum class Control : uint8_t
{
    Robot   = 0,   // 整车总开关（start1）
    Spin    = 1,   // 底盘 Spin（start2）
    Custom1 = 2,   // 自定义 1（start3）
    Custom2 = 3,   // 自定义 2（start4）
    Custom3 = 4,   // 自定义 3（start5）
    Custom4 = 5,   // 自定义 4（start6）
    Custom5 = 6,   // 自定义 5（start7）
};

/**
 * @brief 遥控三态拨杆索引（对应 controls 的 bit7~14，每拨杆占 2 bit，即下位机 switch1~4）
 */
enum class Switch : uint8_t
{
    Nav     = 0,   // SBUS sb / DR16 sw2（switch1，bit7~8：Up=小陀螺, Mid=正常, Down=导航接管）
    Custom2 = 1,   // 自定义拨杆 2（switch2，bit9~10）
    Custom3 = 2,   // 自定义拨杆 3（switch3，bit11~12）
    Custom4 = 3,   // 自定义拨杆 4（switch4，bit13~14）
};

/**
 * @brief 三态拨杆位置
 */
enum class SwitchPos : uint8_t
{
    Up   = 0,
    Mid  = 1,
    Down = 2,
};

/**
 * @brief TxPDO 遥控反馈
 */
struct RemoteFeedback
{
    uint32_t source_seq;             // 遥控消息帧序号；0 = 还没收到过遥控数据
    uint32_t sample_tick_us;         // 该帧采样时刻，MCU 本地 µs（非 PDO 组帧时刻）
    float    axis[4];                // 归一化 [-1, 1]：chassisx / chassisy / yaw / pitch
    uint32_t controls;               // 开关位：bit0~6 start1~7，bit7~14 switch1~4（每开关 2 bit：0=Up, 1=Mid, 2=Down）
    uint8_t  status;                 // bit0 = 收到过有效遥控帧；bit1~7 保留
    uint8_t  reserved[3];            // 4 字节对齐填充

    /**
     * @brief 开关位是否置位
     * @param control 开关位
     * @return true=该位为 1
     */
    bool IsOn(Control control) const
    {
        return (controls & (1u << static_cast<uint8_t>(control))) != 0;
    }

    /**
     * @brief 读取三态拨杆开关状态（switch1~4）
     * @param sw 拨杆枚举
     * @return SwitchPos（Up / Mid / Down）
     */
    SwitchPos GetSwitch(Switch sw) const
    {
        const uint8_t idx = static_cast<uint8_t>(sw);
        return static_cast<SwitchPos>((controls >> (7u + idx * 2u)) & 0x03u);
    }
};

/**
 * @brief TxPDO IMU 反馈（每帧 32 B）
 */
struct ImuFeedback
{
    uint32_t source_seq;             // 采样计数，每读一帧递增
    uint32_t sample_tick_us;         // 该帧采样时刻，MCU 本地 µs
    float    gyro[3];                // 角速度，rad/s
    float    accel[3];               // 加速度，m/s²
};

/**
 * @brief TxPDO DJI 电机反馈（每槽 12 B）
 */
struct DjiMotorFeedback
{
    bool     status;                 // true = 在线（槽位 = 数组下标）
    uint8_t  reserved[3];            // 4 字节对齐填充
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
 * @brief TxPDO 达妙电机反馈（每槽 16 B，共 4 槽）
 */
struct GimbalFeedback
{
    DmState status;                  // 电机状态（槽位 = 数组下标）
    uint8_t reserved[3];             // 4 字节对齐填充
    float   position;                // 输出轴角度 rad
    float   omega;                   // 输出轴角速度 rad/s
    float   torque;                  // 实际力矩 N·m
};

#pragma pack(pop)

static_assert(sizeof(float) == 4, "PDO requires IEEE 754 binary32");
static_assert(sizeof(RemoteFeedback) == 32, "RemoteFeedback must be 32 bytes");
static_assert(sizeof(ImuFeedback) == 32, "ImuFeedback must be 32 bytes");
static_assert(sizeof(DjiMotorFeedback) == 12, "DjiMotorFeedback must be 12 bytes");
static_assert(sizeof(GimbalFeedback) == 16, "GimbalFeedback must be 16 bytes");
static_assert(std::is_trivially_copyable_v<RemoteFeedback>);
static_assert(std::is_trivially_copyable_v<ImuFeedback>);
static_assert(std::is_trivially_copyable_v<DjiMotorFeedback>);
static_assert(std::is_trivially_copyable_v<GimbalFeedback>);

} // namespace topic::ecat_rx_pdo
