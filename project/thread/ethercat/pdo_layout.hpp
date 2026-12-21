/**
 * @file pdo_layout.hpp
 * @author qingyu
 * @brief 上位机 PDO 协议整帧布局 —— RxPDO / TxPDO 各 256 B packed 组装
 * @version 2.2
 * @date 2026-12-22
 *
 * @copyright Copyright (c) 2026
 *
 * 与从站逐字节对齐：全部 packed、无填充，字节序按 x86/riscv 的小端直接映射，
 * 浮点为 IEEE-754 binary32。两个方向的承载结构由 topic 提供，本文件只定整帧。
 */

#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include "topic/boot_state/boot_state.hpp"
#include "topic/chassis/chassis.hpp"
#include "topic/ecat_rx_pdo/ecat_rx_pdo.hpp"
#include "topic/ecat_tx_pdo/ecat_tx_pdo.hpp"
#include "topic/friction/friction.hpp"
#include "topic/gimbal/gimbal.hpp"

namespace thread::ethercat
{

using topic::ecat_rx_pdo::DjiMotorFeedback;
using topic::ecat_rx_pdo::GimbalFeedback;
using topic::ecat_rx_pdo::ImuFeedback;
using topic::ecat_rx_pdo::RemoteFeedback;
using topic::ecat_tx_pdo::ChassisCommand;
using topic::ecat_tx_pdo::CommandHeader;
using topic::ecat_tx_pdo::FeederCommand;
using topic::ecat_tx_pdo::FrictionCommand;
using topic::ecat_tx_pdo::GimbalCommand;
using topic::ecat_tx_pdo::kPdoBytes;
using topic::boot_state::NodeMode;
using topic::boot_state::BootState;
using topic::boot_state::FlashSource;

constexpr uint32_t kFeedbackMagic = 0x31424450;  // "PDB1"，小端读为 50 44 42 31

#pragma pack(push, 1)

/**
 * @brief TxPDO 反馈头（偏移 0，16 B，前 10 B 与 Bootloader 对齐）
 */
struct FeedbackHeader
{
    uint32_t    magic;          // +0: 固定 0x31424450（"PDB1"）
    uint32_t    feedback_seq;   // +4: 每 1 ms 自增，溢出回绕
    NodeMode    node_mode;      // +8: 节点模式（2=App）
    BootState   boot_state;     // +9: 当前持久化状态
    uint16_t    reserved;       // +10: 保留对齐
    uint32_t    mcu_tick_us;    // +12: 本帧组帧时刻，MCU 本地 µs
};

/**
 * @brief EtherCAT 256 B 原始过程数据帧（Bootloader 与 APP 共用）
 */
struct RawPdo
{
    uint8_t bytes[kPdoBytes];
};

// 帧内偏移（整帧布局归本层，topic 只描述自己那块）
static constexpr uint16_t kRemoteOffset         = sizeof(FeedbackHeader);
static constexpr uint16_t kImuOffset            = kRemoteOffset + sizeof(RemoteFeedback);
static constexpr uint16_t kMotorFeedbackOffset  = kImuOffset + sizeof(ImuFeedback);

static constexpr uint16_t kMotorCommandOffset   = sizeof(CommandHeader);

// 全机 DJI 电机槽数：底盘四轮 + 摩擦轮两路 + 拨弹盘一路
static constexpr uint8_t  kDjiMotorCount        = topic::chassis::kMotorSlots;
static constexpr uint8_t  kFrictionCount        = topic::friction::kMotorSlots;
static constexpr uint8_t  kGimbalCount          = topic::gimbal::kMotorSlots;

static constexpr uint16_t kFrictionFeedbackOffset = kMotorFeedbackOffset + sizeof(DjiMotorFeedback) * kDjiMotorCount;
static constexpr uint16_t kFeederFeedbackOffset   = kFrictionFeedbackOffset + sizeof(DjiMotorFeedback) * kFrictionCount;
static constexpr uint16_t kGimbalFeedbackOffset   = kFeederFeedbackOffset + sizeof(DjiMotorFeedback);

static constexpr uint16_t kFrictionCommandOffset  = kMotorCommandOffset + sizeof(ChassisCommand);
static constexpr uint16_t kFeederCommandOffset    = kFrictionCommandOffset + sizeof(FrictionCommand);
static constexpr uint16_t kGimbalCommandOffset    = kFeederCommandOffset + sizeof(FeederCommand);

// 保留区长度：由总长与已用块推导（+192 fw_version +196 git_hash +200 flash_source +201 ota_timestamp 共 17 B）
static constexpr uint16_t kInputsPaddingBytes   = kPdoBytes - kGimbalFeedbackOffset - sizeof(GimbalFeedback) * kGimbalCount - 17;
static constexpr uint16_t kOutputsReservedBytes = kPdoBytes - kGimbalCommandOffset - sizeof(GimbalCommand);

/**
 * @brief TxPDO：从站 → 主站，256 B
 */
struct PdoInputs
{
    FeedbackHeader    header;                            // 偏移 +0
    RemoteFeedback    remote;                            // 偏移 +16
    ImuFeedback       imu;                               // 偏移 +45
	
    DjiMotorFeedback  motor_feedback[kDjiMotorCount];    // 偏移 +77，槽 0–3 对应 CAN1 0x201–0x204
    DjiMotorFeedback  friction_feedback[kFrictionCount]; // 偏移 +113，槽 0–1 对应 CAN3 0x201–0x202
    DjiMotorFeedback  feeder_feedback;                   // 偏移 +131，CAN0 C610 0x204
    GimbalFeedback    gimbal_feedback[kGimbalCount];     // 偏移 +140

    uint32_t          fw_version;                        // 偏移 +192：(dirty<<24)|(major<<16)|(minor<<8)|patch
    uint32_t          git_hash;                          // 偏移 +196：Git 8 位短 hash
    FlashSource       flash_source;                      // 偏移 +200：固件来源（0=Unknown, 1=Ota, 2=Manual）
    uint64_t          ota_timestamp;                     // 偏移 +201：最近一次成功 OTA 的上位机时间戳（Unix 秒）
    uint8_t           padding[kInputsPaddingBytes];      // 偏移 +209，补齐到 256 B

    /**
     * @brief 校验本帧 magic
     * @return true=magic 正确
     */
    bool Accept() const
    {
        return header.magic == kFeedbackMagic;
    }
};

/**
 * @brief RxPDO：上位机 → 下位机，256 B
 */
struct PdoOutputs
{
    CommandHeader     header;                          // 偏移 +0
    ChassisCommand    chassis_command;                 // 偏移 +12
    FrictionCommand   friction_command;                // 偏移 +20
    FeederCommand     feeder_command;                  // 偏移 +24
    GimbalCommand     gimbal_command;                  // 偏移 +26
    uint8_t           reserved[kOutputsReservedBytes]; // 偏移 +46，补齐到 256 B

    /**
     * @brief 组一帧 RxPDO：命令头 + 底盘 + 发射机构（摩擦轮+拨弹盘）+ 云台力矩命令，预留区保持全零
     * @param command  底盘命令（四路 C620 原始值）
     * @param gimbal   云台命令（四槽力矩 + 命令状态）
     * @param friction 发射机构命令（摩擦轮两路 + 拨弹盘一路）
     */
    void Fill(const topic::chassis::Command& command, const topic::gimbal::Command& gimbal, const topic::friction::Command& friction = {})
    {
        const auto begin = std::chrono::steady_clock::now();

        header.Fill();
        std::memcpy(chassis_command.current, command.current, sizeof(chassis_command.current));
        std::memcpy(friction_command.current, friction.current, sizeof(friction_command.current));
        feeder_command.current = friction.feeder_current;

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

static_assert(sizeof(FeedbackHeader)    == 16, "FeedbackHeader must be 16 bytes");
static_assert(sizeof(CommandHeader)     == 12, "CommandHeader must be 12 bytes");
static_assert(sizeof(RawPdo)            == kPdoBytes, "RawPdo must be 256 bytes");

static_assert(sizeof(PdoInputs)         == kPdoBytes, "TxPDO must be 256 bytes");
static_assert(sizeof(PdoOutputs)        == kPdoBytes, "RxPDO must be 256 bytes");

static_assert(offsetof(PdoInputs, remote) == kRemoteOffset, "RemoteFeedback must start at kRemoteOffset");
static_assert(offsetof(PdoInputs, imu)    == kImuOffset, "ImuFeedback must start at kImuOffset");
static_assert(offsetof(PdoInputs, motor_feedback) == kMotorFeedbackOffset, "DjiMotorFeedback must start at kMotorFeedbackOffset");
static_assert(offsetof(PdoInputs, friction_feedback) == 113, "friction_feedback must be at offset 113");
static_assert(offsetof(PdoInputs, feeder_feedback) == 131, "feeder_feedback must be at offset 131");
static_assert(offsetof(PdoInputs, gimbal_feedback) == 140, "GimbalFeedback must start at offset 140");
static_assert(offsetof(PdoInputs, fw_version) == 192, "fw_version must be at offset 192");
static_assert(offsetof(PdoInputs, git_hash) == 196, "git_hash must be at offset 196");
static_assert(offsetof(PdoInputs, flash_source) == 200, "flash_source must be at offset 200");
static_assert(offsetof(PdoInputs, ota_timestamp) == 201, "ota_timestamp must be at offset 201");
static_assert(offsetof(PdoOutputs, chassis_command)  == kMotorCommandOffset, "chassis command must start at kMotorCommandOffset");
static_assert(offsetof(PdoOutputs, friction_command) == 20, "FrictionCommand must be at offset 20");
static_assert(offsetof(PdoOutputs, feeder_command) == 24, "FeederCommand must be at offset 24");
static_assert(offsetof(PdoOutputs, gimbal_command) == 26, "GimbalCommand must be at offset 26");

namespace app
{
void Reset();                                                            // 重置 APP 会话状态
void BuildTx(RawPdo& out);                                               // 组 APP RxPDO
void HandleRx(const RawPdo& in, uint16_t last_wkc, uint16_t expected_wkc); // 处理 APP TxPDO
} // namespace app

namespace boot
{
void Reset();                                                            // 重置 Bootloader 会话状态
void BuildTx(RawPdo& out);                                               // 组 Bootloader RxPDO
void HandleRx(const RawPdo& in);                                         // 处理 Bootloader TxPDO
bool NeedOtaUpdate();                                                    // Bootloader 阶段是否有待烧录固件
bool NeedOtaUpdateForApp(uint32_t mcu_fw_version,
                         uint32_t mcu_git_hash,
                         FlashSource flash_source,
                         uint64_t mcu_ota_timestamp);                    // APP 阶段结合固件来源/时间戳/版本判断是否需要烧录
void RequestOta();                                                       // APP 阶段标记已触发切回 Bootloader 进行烧录
bool IsTrialPending();                                                   // 是否处于新固件试运行待确认期
void ConfirmTrial(uint32_t mcu_fw_version, uint32_t mcu_git_hash);       // APP 确认可用，持久化已烧录记录
} // namespace boot

} // namespace thread::ethercat
