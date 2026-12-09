/**
 * @file chassis.hpp
 * @author qingyu
 * @brief 底盘数据报文 —— 底盘控制线程与 EtherCAT 线程之间的上下行数据契约
 * @version 1.0
 * @date 2026-12-09
 *
 * @copyright Copyright (c) 2026
 *
 * # 数据流
 *
 * ```text
 * 遥控 / IMU / 电机反馈（从站 TxPDO 载荷结构）
 *        │  EtherCAT 线程发布 feedback_channel_
 *        ▼
 * 底盘控制线程：逆运动学 + 四轮速度环
 *        │  发布 command_channel_
 *        ▼
 * EtherCAT 线程：写 RxPDO 电机命令区
 * ```
 *
 * # 报文布局
 *
 * - 下行：四轮目标电流（8 B），写入 RxPDO 电机命令区（偏移 23），其余全零。
 * - 上行：TxPDO 的遥控反馈 + 4 槽 × 9 B 电机反馈，直接复用线格式结构体。
 */

#pragma once

#include <algorithm>
#include <chrono>
#include <cstdint>
#include "topic/channel.hpp"
#include "topic/ecat_rx_pdo/ecat_rx_pdo.hpp"

namespace topic::chassis
{

using namespace ecat_rx_pdo;

constexpr uint8_t kMotorSlots       = 4;        		// 电机槽位数（四个 C620）
constexpr float   kCurrentRawPerAmp = 819.2f;   		// 电流 A → C620 原始值（±20 A ↔ ±16384）
constexpr float   kCurrentRawLimit  = 16384.0f; 		// C620 原始值上限
constexpr auto    kCommandTimeout  = std::chrono::milliseconds(100);  		// 命令停更超时

#pragma pack(push, 1)

/**
 * @brief 底盘下行报文：四轮目标电流（C620 原始值，8 B）
 *
 * 底盘控制线程每个控制周期发布一次；EtherCAT 线程取最新一帧写入 RxPDO，
 * 停更 100 ms 整区归零。
 */
struct Command
{
    int16_t current[kMotorSlots];

    /**
     * @brief 用四轮目标电流（A）填 C620 原始值，超限按边界截断
     * @param amps 四轮目标电流，单位 A，槽 0–3 ↔ CAN 0x201–0x204
     */
    void Fill(const float (&amps)[kMotorSlots])
    {
        for (uint8_t i = 0; i < kMotorSlots; ++i)
        {
            const float scaled = std::clamp(amps[i] * kCurrentRawPerAmp, -kCurrentRawLimit, kCurrentRawLimit);
            current[i] = static_cast<int16_t>(scaled);
        }
    }
};

/**
 * @brief 底盘上行报文：TxPDO 载荷结构直接拼成，不再复制字段
 *
 * EtherCAT 线程每收到一帧校验通过的 TxPDO 发布一次。
 */
struct Feedback
{
    RemoteFeedback    remote;
    DjiMotorFeedback  motor[kMotorSlots];

    /**
     * @brief 用一帧 TxPDO 的遥控反馈与电机反馈填满
     * @param remote_feedback 本帧遥控反馈
     * @param motor_feedback  本帧四槽电机反馈
     */
    void Fill(const RemoteFeedback& remote_feedback, const DjiMotorFeedback (&motor_feedback)[kMotorSlots])
    {
        remote = remote_feedback;

        for (uint8_t i = 0; i < kMotorSlots; ++i)
        {
            motor[i] = motor_feedback[i];
        }
    }
};

#pragma pack(pop)

inline Channel<Command>  command_channel_ {kCommandTimeout};  	// 命令：停更 100 ms 过期；发布者：底盘控制线程
inline Channel<Feedback> feedback_channel_;                   	 	// 反馈：不过期；发布者：EtherCAT 线程

} // namespace topic::chassis
