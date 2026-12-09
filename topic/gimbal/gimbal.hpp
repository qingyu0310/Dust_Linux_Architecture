/**
 * @file gimbal.hpp
 * @author qingyu
 * @brief 云台数据报文 —— 云台线程与 EtherCAT 线程之间的上下行数据契约
 * @version 0.1
 * @date 2026-12-09
 *
 * @copyright Copyright (c) 2026
 *
 * # 数据流
 *
 * ```text
 * 遥控 / IMU / 云台反馈（从站 TxPDO 载荷）
 *        │  EtherCAT 线程发布 feedback_channel_
 *        ▼
 * 云台线程：yaw 协同 + pitch 平滑/重力补偿
 *        │  发布 command_channel_
 *        ▼
 * EtherCAT 线程：写 RxPDO 云台命令区
 * ```
 */

#pragma once

#include <chrono>
#include <cstdint>
#include "topic/channel.hpp"
#include "topic/ecat_rx_pdo/ecat_rx_pdo.hpp"

namespace topic::gimbal
{

using namespace ecat_rx_pdo;

constexpr uint8_t kMotorSlots = 4;   // 云台达妙电机槽数（大 yaw / 小 yaw / 上 pitch / 下 pitch）

#pragma pack(push, 1)

/**
 * @brief 单槽命令状态
 */
enum class Cmd : uint8_t
{
    None    = 0,   			// 无命令
    Normal  = 1,   			// 正常处理：按目标力矩出力
    Enable  = 2,   			// 请求使能：下位机停发空包，单独执行使能
    Disable = 3,   			// 请求失能：下位机停发空包，单独执行失能
};

/**
 * @brief 云台下行报文：四槽目标力矩（N·m）+ 每槽命令状态
 */
struct Command
{
    float torque[kMotorSlots];
    Cmd   cmd[kMotorSlots] {};    	// 每槽命令状态，见 Cmd

    /**
     * @brief 用四槽目标力矩填满
     * @param torque_nm 四槽目标力矩 N·m（下标 = 槽位）
     */
    void Fill(const float (&torque_nm)[kMotorSlots])
    {
        for (uint8_t i = 0; i < kMotorSlots; ++i)
        {
            torque[i] = torque_nm[i];
        }
    }
};

/**
 * @brief 云台上行报文：TxPDO 的遥控 / IMU / 云台反馈直接拼成
 */
struct Feedback
{
    RemoteFeedback  remote;
    ImuFeedback     imu;
    GimbalFeedback  motor[kMotorSlots];

    /**
     * @brief 用一帧 TxPDO 的三块反馈填满
     * @param remote_feedback 本帧遥控反馈
     * @param imu_feedback    本帧 IMU 反馈
     * @param motor_feedback  本帧四槽云台反馈
     */
    void Fill(const RemoteFeedback& remote_feedback, const ImuFeedback& imu_feedback, const GimbalFeedback (&motor_feedback)[kMotorSlots])
    {
        remote = remote_feedback;
        imu    = imu_feedback;

        for (uint8_t i = 0; i < kMotorSlots; ++i)
        {
            motor[i] = motor_feedback[i];
        }
    }
};

#pragma pack(pop)

inline Channel<Command>  command_channel_ {std::chrono::milliseconds(100)};  	// 命令：停更 100 ms 过期
inline Channel<Feedback> feedback_channel_;                                   			 // 反馈：不过期

} // namespace topic::gimbal
