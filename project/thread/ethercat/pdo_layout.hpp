/**
 * @file pdo_layout.hpp
 * @author qingyu
 * @brief 上位机 PDO 协议 v1 整帧布局 —— RxPDO / TxPDO 各 256 B packed 组装
 * @version 2.0
 * @date 2026-12-09
 *
 * @copyright Copyright (c) 2026
 *
 * 与从站 v1（slot_map_version=1）逐字节对齐：全部 packed、无填充，
 * 字节序按 x86/riscv 的小端直接映射，浮点为 IEEE-754 binary32。
 * 两个方向的承载结构由 topic 提供（ecat_tx_pdo / ecat_rx_pdo），本文件只定整帧。
 */

#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include "topic/chassis/chassis.hpp"
#include "topic/ecat_rx_pdo/ecat_rx_pdo.hpp"
#include "topic/ecat_tx_pdo/ecat_tx_pdo.hpp"
#include "topic/gimbal/gimbal.hpp"

namespace thread::ethercat
{

using topic::ecat_rx_pdo::DjiMotorFeedback;
using topic::ecat_rx_pdo::GimbalFeedback;
using topic::ecat_rx_pdo::ImuFeedback;
using topic::ecat_rx_pdo::RemoteFeedback;
using topic::ecat_tx_pdo::ChassisCommand;
using topic::ecat_tx_pdo::CommandHeader;
using topic::ecat_tx_pdo::GimbalCommand;
using topic::ecat_tx_pdo::kProtoMajor;

constexpr uint32_t kFeedbackMagic = 0x31424450;  // "PDB1"，小端读为 50 44 42 31

#pragma pack(push, 1)

/**
 * @brief TxPDO 反馈头（偏移 0，24 B）
 */
struct FeedbackHeader
{
    uint32_t magic;                  // 固定 0x31424450（"PDB1"）
    uint16_t proto_major;            // 1
    uint16_t proto_minor;            // 0
    uint32_t mcu_boot_id;            // 每次上电重新生成，主站据此判断从站重启
    uint32_t feedback_seq;           // 每 1 ms 自增，溢出回绕
    uint32_t mcu_tick_us;            // 本帧组帧时刻，MCU 本地 µs
    uint16_t accepted_host_session;  // 被接纳的主机会话号；0=无有效会话
    uint16_t status_flags;           // bit0=已接纳会话
};

// 帧内偏移（整帧布局归本层，topic 只描述自己那块）
static constexpr uint16_t kRemoteOffset        = sizeof(FeedbackHeader);
static constexpr uint16_t kImuOffset           = kRemoteOffset + sizeof(RemoteFeedback);
static constexpr uint16_t kMotorFeedbackOffset = kImuOffset + sizeof(ImuFeedback);

static constexpr uint16_t kMotorCommandOffset  = sizeof(CommandHeader);

// 全机 DJI 电机总数；当前只有底盘四个轮电机，后续其他部位的 DJI 电机加进来直接求和
static constexpr uint8_t  kDjiMotorCount = topic::chassis::kMotorSlots;

// 达妙电机槽数
static constexpr uint8_t  kGimbalCount = 4;

static constexpr uint16_t kGimbalFeedbackOffset = kMotorFeedbackOffset + sizeof(DjiMotorFeedback) * kDjiMotorCount;
static constexpr uint16_t kGimbalCommandOffset  = kMotorCommandOffset + sizeof(ChassisCommand);

/**
 * @brief 会话/重启状态：跨帧保存的协议状态
 */
struct SessionState
{
    uint32_t boot_id      = 0;      // 最近一次有效反馈的 mcu_boot_id
    uint16_t host_session = 0;      // 当前主机会话号；0=未建立
    uint32_t command_seq  = 0;      // 新决策计数
    bool     have_boot_id = false;  // 是否已读到过有效反馈
    bool     accepted     = false;  // 从站是否已接纳当前会话
};

/**
 * @brief 一帧 TxPDO 的解析结论
 */
struct RxResult
{
    bool valid            = false;  // magic 与版本通过
    bool boot_changed     = false;  // boot id 变化，已生成新会话
    bool accepted         = false;  // 本帧是否已接纳当前会话
    bool accepted_changed = false;  // 接纳状态是否发生跳变
};

/**
 * @brief TxPDO：从站 → 主站，256 B
 */
struct PdoInputs
{
    FeedbackHeader    header;                          	// 偏移 0
    RemoteFeedback    remote;                          	// 偏移 kRemoteOffset
    ImuFeedback       imu;                             	// 偏移 kImuOffset
    DjiMotorFeedback  motor_feedback[kDjiMotorCount];  	// 偏移 kMotorFeedbackOffset，槽 0–3 对应 CAN ID 0x201–0x204
    GimbalFeedback    gimbal_feedback[kGimbalCount];	// 偏移 kGimbalFeedbackOffset
    uint8_t           padding[66];                    	// 补齐到 256 B

    /**
     * @brief 校验本帧并推进会话状态
     * @param session 跨帧会话状态，就地更新
     * @return 本帧解析结论
     */
    RxResult Accept(SessionState& session) const
    {
        RxResult result {};

        if (header.magic != kFeedbackMagic || header.proto_major != kProtoMajor)
        {
            return result;
        }
        result.valid = true;

        if (!session.have_boot_id || header.mcu_boot_id != session.boot_id)
        {
            result.boot_changed  = session.have_boot_id;
            session.have_boot_id = true;
            session.boot_id      = header.mcu_boot_id;

            ++session.host_session;
            if (session.host_session == 0)
            {
                session.host_session = 1;
            }
            ++session.command_seq;
            session.accepted = false;
        }

        const bool accepted = header.accepted_host_session == session.host_session && (header.status_flags & 0x0001u) != 0;
        result.accepted_changed = (accepted != session.accepted);
        result.accepted         = accepted;
        session.accepted        = accepted;

        return result;
    }
};

/**
 * @brief RxPDO：上位机 → 下位机，256 B
 */
struct PdoOutputs
{
    CommandHeader   header;                                // 偏移 0
    ChassisCommand  chassis_command;                       // 偏移 kMotorCommandOffset
    GimbalCommand   gimbal_command;                        // 偏移 kGimbalCommandOffset，4 × f32
    uint8_t         reserved[205];                         // 补齐到 256 B

    /**
     * @brief 组一帧 RxPDO：命令头 + 底盘电流命令 + 云台力矩命令，预留区保持全零
     * @param command      底盘命令（四路 C620 原始值）
     * @param gimbal       云台命令（四槽力矩 + 命令状态）
     * @param host_session 主机会话号
     */
    void Fill(const topic::chassis::Command& command, const topic::gimbal::Command& gimbal, uint16_t host_session)
    {
        const auto begin = std::chrono::steady_clock::now();

        header.Fill(host_session);
        std::memcpy(chassis_command.current, command.current, sizeof(chassis_command.current));

        for (uint8_t i = 0; i < kGimbalCount; ++i)
        {
            gimbal_command.torque[i] = gimbal.torque[i];
            gimbal_command.cmd[i]    = static_cast<uint8_t>(gimbal.cmd[i]);
        }

        const auto elapsed = std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now() - begin).count();
        header.compute_time_us = static_cast<uint32_t>(elapsed);
    }
};

#pragma pack(pop)

static_assert(sizeof(FeedbackHeader)    == 24, "FeedbackHeader must be 24 bytes");
static_assert(sizeof(CommandHeader)     == 23, "CommandHeader must be 23 bytes");
static_assert(sizeof(GimbalFeedback)   == 13, "GimbalFeedback must be 13 bytes");
static_assert(sizeof(GimbalCommand)    == 20, "GimbalCommand must be 20 bytes");

static_assert(sizeof(PdoInputs)         == 256, "TxPDO must be 256 bytes");
static_assert(sizeof(PdoOutputs)        == 256, "RxPDO must be 256 bytes");

static_assert(offsetof(PdoInputs, remote) == kRemoteOffset, "RemoteFeedback must start at kRemoteOffset");
static_assert(offsetof(PdoInputs, imu)    == kImuOffset, "ImuFeedback must start at kImuOffset");
static_assert(offsetof(PdoInputs, motor_feedback) == kMotorFeedbackOffset, "DjiMotorFeedback must start at kMotorFeedbackOffset");
static_assert(offsetof(PdoInputs, gimbal_feedback) == kGimbalFeedbackOffset, "GimbalFeedback must start at kGimbalFeedbackOffset");
static_assert(offsetof(PdoOutputs, chassis_command)  == kMotorCommandOffset, "chassis command must start at kMotorCommandOffset");
static_assert(offsetof(PdoOutputs, gimbal_command) == kGimbalCommandOffset, "GimbalCommand must start at kGimbalCommandOffset");

static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559, "PDO requires IEEE 754 binary32");

} // namespace thread::ethercat
