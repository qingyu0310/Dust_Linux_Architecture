/**
 * @file ecat_boot.cpp
 * @author qingyu
 * @brief EtherCAT Bootloader 模式收发处理：状态识别、断点恢复与自动跳转 APP
 * @version 1.0
 * @date 2026-12-18
 *
 * @copyright Copyright (c) 2026
 */

#include "pdo_layout.hpp"
#include "log.hpp"
#include <cstring>

namespace thread::ethercat::boot
{

using topic::boot_state::BootCmd;
using topic::boot_state::BootError;
using topic::boot_state::BootPdoInputs;
using topic::boot_state::BootPdoOutputs;
using topic::boot_state::BootState;
using topic::boot_state::kBootCommandMagic;

static bool     entered_             = false;          // 是否已打印进入 Bootloader 提示
static uint32_t boot_cmd_seq_        = 0;              // 递增命令号，下位机仅在变化时执行一次
static BootCmd  active_boot_cmd_     = BootCmd::None;  // 当前等待应答的 Bootloader 命令
static uint32_t active_boot_cmd_seq_ = 0;              // 当前等待应答的 cmd_seq
static bool     jump_pending_        = false;          // 已发送 JumpApp，等待跳转断链重连
static bool     no_valid_app_warned_ = false;          // 无有效 APP 告警抑制（只报一次）
static bool     interrupted_warned_  = false;          // 上次打断/回退告警抑制（只报一次）

/**
 * @brief 将 BootState 枚举转为日志文本
 */
static const char* BootStateName(BootState state)
{
    switch (state)
    {
        case BootState::Idle:        return "Idle";
        case BootState::Receiving:   return "Receiving";
        case BootState::RxVerified:  return "RxVerified";
        case BootState::FlashingApp: return "FlashingApp";
        case BootState::Trial:       return "Trial";
        case BootState::Reverting:   return "Reverting";
        case BootState::RolledBack:  return "RolledBack";
        case BootState::Confirmed:   return "Confirmed";
        default:                     return "Unknown";
    }
}

/**
 * @brief 分配下一个非零命令号并登记待应答命令
 *
 * @param cmd 待下发的 Bootloader 命令
 */
static void IssueCmd(BootCmd cmd)
{
    ++boot_cmd_seq_;
    if (boot_cmd_seq_ == 0)
    {
        boot_cmd_seq_ = 1;  // 协议要求 cmd_seq != 0
    }

    active_boot_cmd_     = cmd;
    active_boot_cmd_seq_ = boot_cmd_seq_;
}

/**
 * @brief 重置 Bootloader 会话状态（切入 APP 或断链重建时调用）
 */
void Reset()
{
    entered_             = false;
    active_boot_cmd_     = BootCmd::None;
    active_boot_cmd_seq_ = 0;
    jump_pending_        = false;
    no_valid_app_warned_ = false;
    interrupted_warned_  = false;
}

/**
 * @brief 组一帧 Bootloader RxPDO（等待应答期间保持同一 cmd_seq 与 cmd）
 *
 * @param out 待发送的 256 B 原始输出缓冲
 */
void BuildTx(RawPdo& out)
{
    BootPdoOutputs boot_out {};
    boot_out.magic   = kBootCommandMagic;
    boot_out.cmd_seq = active_boot_cmd_seq_;
    boot_out.cmd     = active_boot_cmd_;

    std::memcpy(&out, &boot_out, sizeof(boot_out));
}

/**
 * @brief 处理一帧 Bootloader TxPDO：检查应答、恢复中断交换或自动跳转 APP
 *
 * @param in 收到的 256 B 原始输入缓冲
 */
void HandleRx(const RawPdo& in)
{
    BootPdoInputs boot_in {};
    std::memcpy(&boot_in, &in, sizeof(boot_in));

    if (!entered_)
    {
        entered_      = true;
        jump_pending_ = false;
        DUST_LOG_INF("ecat: entered Bootloader mode state=%s(%u) app_valid=%u interrupted=0x%02x",
                     BootStateName(boot_in.boot_state),
                     static_cast<unsigned>(boot_in.boot_state),
                     static_cast<unsigned>(boot_in.app_valid),
                     static_cast<unsigned>(boot_in.interrupted));
    }

    if (boot_in.interrupted != 0 && !interrupted_warned_)
    {
        interrupted_warned_ = true;
        DUST_LOG_WRN("ecat: bootloader interrupted=0x%02x (state=%s)",
                     static_cast<unsigned>(boot_in.interrupted),
                     BootStateName(boot_in.boot_state));
    }

    // 有命令在途时先等待 ack_cmd_seq 匹配，不重复发新命令
    if (active_boot_cmd_ != BootCmd::None)
    {
        if (boot_in.ack_cmd_seq == active_boot_cmd_seq_)
        {
            if (boot_in.last_error != BootError::None)
            {
                DUST_LOG_ERR("ecat: boot cmd=%u seq=%u failed error=%u state=%s",
                             static_cast<unsigned>(active_boot_cmd_),
                             static_cast<unsigned>(active_boot_cmd_seq_),
                             static_cast<unsigned>(boot_in.last_error),
                             BootStateName(boot_in.boot_state));
            }
            else
            {
                DUST_LOG_OK("ecat: boot cmd=%u seq=%u acked state=%s",
                            static_cast<unsigned>(active_boot_cmd_),
                            static_cast<unsigned>(active_boot_cmd_seq_),
                            BootStateName(boot_in.boot_state));
            }
            active_boot_cmd_ = BootCmd::None;
        }
        return;
    }

    // 上次 scratch 交换被打断时禁止直接跳转，先重发 FlashApp 完成恢复
    if (boot_in.boot_state == BootState::FlashingApp)
    {
        DUST_LOG_WRN("ecat: bootloader in FlashingApp state, resuming FlashApp");
        IssueCmd(BootCmd::FlashApp);
    }
    else if (boot_in.app_valid == 1 && !jump_pending_)
    {
        DUST_LOG_INF("ecat: bootloader app_valid=1, sending JumpApp");
        jump_pending_ = true;
        IssueCmd(BootCmd::JumpApp);
    }
    else if (boot_in.app_valid == 0 && !no_valid_app_warned_)
    {
        no_valid_app_warned_ = true;
        DUST_LOG_WRN("ecat: bootloader app_valid=0, staying in Bootloader");
    }
}

} // namespace thread::ethercat::boot
