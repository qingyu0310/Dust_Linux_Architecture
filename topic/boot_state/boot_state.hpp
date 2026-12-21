/**
 * @file boot_state.hpp
 * @author qingyu
 * @brief Bootloader 与 APP 共用的节点模式、状态枚举与 Bootloader 256 B PDO 线格式
 * @version 0.1
 * @date 2026-12-18
 *
 * @copyright Copyright (c) 2026
 */

#pragma once

#include <cstdint>
#include <type_traits>

namespace topic::boot_state
{

inline constexpr uint32_t kBootFeedbackMagic = 0x544F4F42;  // "BOOT"
inline constexpr uint32_t kBootCommandMagic  = 0x444D4342;  // "BCMD"
inline constexpr uint16_t kBootPdoBytes      = 256;
inline constexpr uint16_t kBootChunkMaxBytes = 224;
inline constexpr uint32_t kBootAppMaxBytes   = 320u * 1024u;

/**
 * @brief 节点当前运行模式（TxPDO 公共头偏移 +8）
 */
enum class NodeMode : uint8_t
{
    Unknown    = 0,
    Bootloader = 1,
    App        = 2,
};

/**
 * @brief 持久化烧录与试运行状态（TxPDO 公共头偏移 +9）
 */
enum class BootState : uint8_t
{
    Idle        = 0,
    Receiving   = 1,
    RxVerified  = 2,
    FlashingApp = 3,
    Trial       = 4,
    Reverting   = 5,
    RolledBack  = 6,
    Confirmed   = 7,
};

/**
 * @brief Bootloader 命令错误码（BootPdoInputs +10）
 */
enum class BootError : uint8_t
{
    None           = 0,
    NoValidApp     = 1,
    FlashError     = 2,
    SizeInvalid    = 3,
    OffsetMismatch = 4,
    CrcMismatch    = 5,
    InvalidState   = 6,
    RevertFailed   = 7,
    Blacklisted    = 8,
    NoBackupSlot   = 9,
};

/**
 * @brief 当前 slot0 固件来源（TxPDO 偏移 +29 / APP +173）
 */
enum class FlashSource : uint8_t
{
    Unknown = 0,
    Ota     = 1,
    Manual  = 2,
};

/**
 * @brief Bootloader 下行命令（BootPdoOutputs +8）
 */
enum class BootCmd : uint8_t
{
    None        = 0,
    JumpApp     = 1,
    StartUpdate = 2,
    WriteChunk  = 3,
    VerifyRx    = 4,
    FlashApp    = 5,
    Abort       = 6,
};

#pragma pack(push, 1)

/**
 * @brief TxPDO 前 10 字节公共头（Bootloader 与 APP 对齐）
 */
struct CommonTxHeader
{
    uint32_t  magic;         // +0: "BOOT" 或 "PDB1"
    uint32_t  feedback_seq;  // +4: 递增帧号
    NodeMode  node_mode;     // +8: 1=Bootloader, 2=App
    BootState boot_state;    // +9: 当前持久状态
};

/**
 * @brief Bootloader TxPDO（下位机 → 上位机，256 B）
 */
struct BootPdoInputs
{
    uint32_t  magic;          // +0:  固定 kBootFeedbackMagic ("BOOT")
    uint32_t  feedback_seq;   // +4:  每帧递增
    NodeMode  node_mode;      // +8:  固定 NodeMode::Bootloader (1)
    BootState boot_state;     // +9:  当前状态
    BootError last_error;     // +10: 最近一次命令执行错误码
    uint8_t   app_valid;      // +11: 1=正常区可跳转，0=不可跳转
    uint32_t  ack_cmd_seq;    // +12: 最近一次已处理完成的 cmd_seq
    uint32_t  rx_bytes;       // +16: 接收区当前已写入字节数
    uint32_t  target_size;    // +20: 目标固件总字节数
    uint32_t  target_crc32;   // +24: 目标固件整包 IEEE CRC32
    uint8_t     interrupted;    // +28: bit0=接收被打断，bit1=写入被打断，bit2=试运行卡死已回退，bit3=调试固件看门狗卡死
    FlashSource flash_source;   // +29: 当前 slot0 固件来源
    uint8_t     reserved0[2];   // +30: 对齐保留
    uint64_t    ota_timestamp;  // +32: 最近一次成功 OTA 的上位机时间戳（Unix 秒）
    uint8_t     reserved[216];  // +40: 保留（0）
};

/**
 * @brief Bootloader RxPDO（上位机 → 下位机，256 B）
 */
struct BootPdoOutputs
{
    uint32_t magic;                        // +0:  必须填 kBootCommandMagic ("BCMD")
    uint32_t cmd_seq;                      // +4:  递增命令号（!= 0），下位机仅在变化时执行一次
    BootCmd  cmd;                          // +8:  命令类型
    uint8_t  reserved0;                    // +9:  填 0
    uint16_t len;                          // +10: WriteChunk 有效数据长度（1 ~ 224）
    uint32_t offset;                       // +12: WriteChunk 写入偏移（须等于当前 rx_bytes）
    uint32_t target_size;                  // +16: StartUpdate 目标固件总字节数（最大 320 KiB）
    uint32_t target_crc32;                 // +20: StartUpdate 目标固件整包 IEEE CRC32
    uint8_t  payload[kBootChunkMaxBytes];  // +24: 固件二进制分片
    uint64_t ota_timestamp;                // +248: StartUpdate 上位机传入的烧录时间戳（Unix 秒）
};

#pragma pack(pop)

static_assert(sizeof(CommonTxHeader) == 10, "CommonTxHeader must be 10 bytes");
static_assert(sizeof(BootPdoInputs)  == kBootPdoBytes, "BootPdoInputs must be 256 bytes");
static_assert(sizeof(BootPdoOutputs) == kBootPdoBytes, "BootPdoOutputs must be 256 bytes");
static_assert(std::is_trivially_copyable_v<CommonTxHeader>);
static_assert(std::is_trivially_copyable_v<BootPdoInputs>);
static_assert(std::is_trivially_copyable_v<BootPdoOutputs>);

} // namespace topic::boot_state
