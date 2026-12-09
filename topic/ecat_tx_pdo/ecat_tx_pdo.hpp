/**
 * @file ecat_tx_pdo.hpp
 * @author qingyu
 * @brief EtherCAT TxPDO 命令线格式：上位机 → 下位机的底盘电流命令
 * @version 0.1
 * @date 2026-12-09
 *
 * @copyright Copyright (c) 2026
 *
 * 只描述上位机发出去的那一半载荷结构，不定义偏移；
 * 整帧组装与偏移见 project/thread/ethercat/pdo_layout.hpp。
 */

#pragma once

#include <chrono>
#include <cstdint>
#include <type_traits>
#include "topic/channel.hpp"

namespace topic::ecat_tx_pdo
{

#pragma pack(push, 1)

/**
 * @brief 底盘电流命令（RxPDO 偏移 23，8 B）：一帧 C620 控制帧，从站原样转发到 CAN 0x200
 */
struct ChassisCommand
{
    int16_t current[4];              // 四轮目标电流原始值，槽 0–3 ↔ CAN 0x201–0x204
};

#pragma pack(pop)

static_assert(sizeof(float) == 4);
static_assert(sizeof(ChassisCommand) == 8);
static_assert(std::is_trivially_copyable_v<ChassisCommand>);

/**
 * @brief 上位机整帧：ROS 2 下发的 256 B 命令帧
 */
struct Message
{
    uint8_t                               data[256] {};    // 完整 RxPDO 字节
    std::chrono::steady_clock::time_point received_at {};  // 收到时刻
};

inline Channel<Message> channel_;   // 发布者：ROS 2 线程；订阅者：底盘线程

} // namespace topic::ecat_tx_pdo
