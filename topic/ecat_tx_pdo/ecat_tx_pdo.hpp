/**
 * @file ecat_tx_pdo.hpp
 * @author qingyu
 * @brief EtherCAT TxPDO 命令线格式：上位机 → 下位机的底盘电流 / 达妙力矩
 * @version 0.7
 * @date 2026-12-10
 *
 * @copyright Copyright (c) 2026
 *
 * 描述上位机发出去的整帧：命令头 + 两个命令块 + 补齐到 256 B。
 */

#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <type_traits>
#include "topic/channel.hpp"

namespace topic::ecat_tx_pdo
{

constexpr uint16_t kPdoBytes     = 256;         // 整帧长度
constexpr uint32_t kCommandMagic = 0x31434D43;  // "CMC1"

#pragma pack(push, 1)

/**
 * @brief RxPDO 命令头（偏移 0，12 B）
 */
struct CommandHeader
{
    uint32_t magic;                  // 必须 0x31434D43（"CMC1"）
    uint16_t byte_length;            // 必须 256
    uint32_t compute_time_us;        // 主站控制计算耗时，诊断用
    bool     flags;                  // true=允许从站发送控制指令
    uint8_t  node_cmd;               // 节点控制：0=正常，1=软复位进入 Bootloader，2=上位机退出下线

    /**
     * @brief 填命令头
     */
    void Fill()
    {
        magic           = kCommandMagic;
        byte_length     = kPdoBytes;
        compute_time_us = 0;
        flags           = true;   // 放行：允许从站转发控制指令
        node_cmd        = 0;
    }
};

/**
 * @brief 底盘电流命令（RxPDO 偏移 11，8 B）：一帧 C620 控制帧，从站原样转发到 CAN 0x200
 */
struct ChassisCommand
{
    int16_t current[4];              // 四轮目标电流原始值，槽 0–3 ↔ CAN 0x201–0x204
};

/**
 * @brief 达妙力矩命令（RxPDO 偏移 19，4 × f32 + 4 × u8 = 20 B）
 */
struct GimbalCommand
{
    float   torque[4];               // 四槽目标力矩 N·m（下标 = 槽位）
    uint8_t cmd[4];                  // 四槽命令状态（0=无命令 1=正常 2=使能 3=失能，见 topic/gimbal 的 Cmd）
};

/**
 * @brief 摩擦轮电流命令（RxPDO 偏移 20，4 B）：槽 0–1 ↔ CAN3 0x201–0x202
 */
struct FrictionCommand
{
    int16_t current[2];              // 槽 0–1 目标电流原始值，发送至 CAN3 0x200
};

/**
 * @brief 拨弹盘电流命令（RxPDO 偏移 24，2 B）：CAN0 0x200 第 4 槽 ↔ 0x204
 */
struct FeederCommand
{
    int16_t current;                 // 拨弹盘目标电流原始值
};

/**
 * @brief 上位机整帧：RxPDO 命令帧（线格式 256 B）
 */
struct Message
{
    CommandHeader   header;             // 偏移 0
    ChassisCommand  chassis_command;    // 偏移 12
    FrictionCommand friction_command;   // 偏移 20
    FeederCommand   feeder_command;     // 偏移 24
    GimbalCommand   gimbal_command;     // 偏移 26
    uint8_t         padding[kPdoBytes - sizeof(CommandHeader) - sizeof(ChassisCommand) - sizeof(FrictionCommand) - sizeof(FeederCommand) - sizeof(GimbalCommand)];  // 补齐到 256 B

    std::chrono::steady_clock::time_point received_at {};  // 收到时刻（不属于线格式）
};

#pragma pack(pop)

static_assert(sizeof(float) == 4, "PDO requires IEEE 754 binary32");
static_assert(sizeof(CommandHeader) == 12, "CommandHeader must be 12 bytes");
static_assert(sizeof(ChassisCommand) == 8, "ChassisCommand must be 8 bytes");
static_assert(sizeof(GimbalCommand) == 20, "GimbalCommand must be 20 bytes");
static_assert(sizeof(FrictionCommand) == 4, "FrictionCommand must be 4 bytes");
static_assert(sizeof(FeederCommand) == 2, "FeederCommand must be 2 bytes");
static_assert(offsetof(Message, received_at) == kPdoBytes, "RxPDO wire format must be 256 bytes");
static_assert(std::is_trivially_copyable_v<CommandHeader>);
static_assert(std::is_trivially_copyable_v<ChassisCommand>);
static_assert(std::is_trivially_copyable_v<GimbalCommand>);
static_assert(std::is_trivially_copyable_v<FrictionCommand>);

inline Channel<Message> sub_;   // 发布者：ROS 2 线程；订阅者：底盘线程

} // namespace topic::ecat_tx_pdo
