/**
 * @file friction.hpp
 * @author qingyu
 * @brief 摩擦轮数据报文 —— 摩擦轮线程与 EtherCAT 线程之间的上下行数据契约
 * @version 1.0
 * @date 2026-12-21
 *
 * @copyright Copyright (c) 2026
 */

#pragma once

#include <chrono>
#include <cstdint>
#include <cstring>
#include "topic/channel.hpp"
#include "topic/ecat_rx_pdo/ecat_rx_pdo.hpp"

namespace topic::friction
{

using namespace ecat_rx_pdo;

constexpr uint8_t kMotorSlots = 2;                                // 摩擦轮槽位数（CAN3 0x201 / 0x202）
constexpr auto    kCommandTimeout = std::chrono::milliseconds(100);   // 命令停更超时

#pragma pack(push, 1)

/**
 * @brief 发射机构下行报文：两路摩擦轮电流 + 一路拨弹盘电流（6 B）
 */
struct Command
{
    int16_t current[kMotorSlots] {};
    int16_t feeder_current {};
};

/**
 * @brief 发射机构上行报文：遥控反馈 + 2 槽摩擦轮 + 1 槽拨弹盘 DJI 电机反馈
 */
struct Feedback
{
    RemoteFeedback   remote {};
    DjiMotorFeedback motor[kMotorSlots] {};
    DjiMotorFeedback feeder {};

    /**
     * @brief 从 TxPDO 填充遥控、两路摩擦轮与拨弹盘反馈
     */
    void Fill(const RemoteFeedback& r, const DjiMotorFeedback (&m)[kMotorSlots], const DjiMotorFeedback& f)
    {
        remote = r;
        std::memcpy(motor, m, sizeof(motor));
        feeder = f;
    }
};

#pragma pack(pop)

inline Channel<Feedback> pub_;                  // 发布者：EtherCAT 线程；订阅者：摩擦轮线程
inline Channel<Command>  sub_{kCommandTimeout}; // 发布者：摩擦轮线程；订阅者：EtherCAT 线程

} // namespace topic::friction
