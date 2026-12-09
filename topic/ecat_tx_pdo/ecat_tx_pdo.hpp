/**
 * @file ecat_tx_pdo.hpp
 * @author qingyu
 * @brief EtherCAT TxPDO 命令线格式：上位机 → 下位机的底盘电流 / 达妙力矩
 * @version 0.6
 * @date 2026-12-09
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

constexpr uint16_t kProtoMajor     = 1;           // 协议主版本
constexpr uint16_t kProtoMinor     = 0;           // 协议次版本
constexpr uint16_t kSlotMapVersion = 1;           // 槽位映射版本
constexpr uint16_t kPdoBytes       = 256;         // 整帧长度
constexpr uint32_t kCommandMagic   = 0x31434D43;  // "CMC1"
constexpr uint32_t kLeaseUs        = 100000;      // 租约 100 ms

#pragma pack(push, 1)

/**
 * @brief RxPDO 命令头（偏移 0，23 B）
 */
struct CommandHeader
{
    uint32_t magic;                  // 必须 0x31434D43（"CMC1"）
    uint16_t proto_major;            // 1
    uint16_t proto_minor;            // 0
    uint16_t byte_length;            // 必须 256
    uint16_t slot_map_version;       // 必须 1
    uint16_t host_session;           // 主机会话号，会话生命周期内不变
    uint32_t lease_us;               // 租约上限 µs
    uint32_t compute_time_us;        // 主站控制计算耗时，诊断用
    uint8_t  flags;                  // 1=允许从站发送控制指令，0=不允许

    /**
     * @brief 按协议 v1 填命令头
     * @param session 主机会话号
     */
    void Fill(uint16_t session)
    {
        magic            = kCommandMagic;
        proto_major      = kProtoMajor;
        proto_minor      = kProtoMinor;
        byte_length      = kPdoBytes;
        slot_map_version = kSlotMapVersion;
        host_session     = session;
        lease_us         = kLeaseUs;
        compute_time_us  = 0;
        flags            = 1;   // 放行：允许从站转发控制指令
    }
};

/**
 * @brief 底盘电流命令（RxPDO 偏移 23，8 B）：一帧 C620 控制帧，从站原样转发到 CAN 0x200
 */
struct ChassisCommand
{
    int16_t current[4];              // 四轮目标电流原始值，槽 0–3 ↔ CAN 0x201–0x204
};

/**
 * @brief 达妙力矩命令（RxPDO 偏移 31，4 × f32 = 16 B）
 */
struct GimbalCommand
{
    float   torque[4];               // 四槽目标力矩 N·m（下标 = 槽位）
    uint8_t cmd[4];                  // 四槽命令状态（0=无命令 1=正常 2=使能 3=失能，见 topic/gimbal 的 Cmd）
};

/**
 * @brief 上位机整帧：RxPDO 命令帧（线格式 256 B）
 */
struct Message
{
    CommandHeader  header;             // 偏移 0
    ChassisCommand chassis_command;    // 偏移 23
    GimbalCommand  gimbal_command;     // 偏移 31
    uint8_t        padding[kPdoBytes - sizeof(CommandHeader) - sizeof(ChassisCommand) - sizeof(GimbalCommand)];  // 补齐到 256 B

    std::chrono::steady_clock::time_point received_at {};  // 收到时刻（不属于线格式）
};

#pragma pack(pop)

static_assert(sizeof(float) == 4, "PDO requires IEEE 754 binary32");
static_assert(sizeof(CommandHeader) == 23, "CommandHeader must be 23 bytes");
static_assert(sizeof(ChassisCommand) == 8, "ChassisCommand must be 8 bytes");
static_assert(sizeof(GimbalCommand) == 20, "GimbalCommand must be 20 bytes");
static_assert(offsetof(Message, received_at) == kPdoBytes, "RxPDO wire format must be 256 bytes");
static_assert(std::is_trivially_copyable_v<CommandHeader>);
static_assert(std::is_trivially_copyable_v<ChassisCommand>);
static_assert(std::is_trivially_copyable_v<GimbalCommand>);

inline Channel<Message> channel_;   // 发布者：ROS 2 线程；订阅者：底盘线程

} // namespace topic::ecat_tx_pdo
