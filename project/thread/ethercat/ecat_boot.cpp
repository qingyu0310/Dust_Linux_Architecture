/**
 * @file ecat_boot.cpp
 * @author qingyu
 * @brief EtherCAT Bootloader 模式收发处理：状态识别、断点恢复、自动 OTA 烧录与跳转 APP
 * @version 2.0
 * @date 2026-12-19
 *
 * @copyright Copyright (c) 2026
 */

#include "pdo_layout.hpp"
#include "log.hpp"
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

namespace thread::ethercat::boot
{

using topic::boot_state::BootCmd;
using topic::boot_state::BootError;
using topic::boot_state::BootPdoInputs;
using topic::boot_state::BootPdoOutputs;
using topic::boot_state::BootState;
using topic::boot_state::kBootAppMaxBytes;
using topic::boot_state::kBootChunkMaxBytes;
using topic::boot_state::kBootCommandMagic;

/**
 * @brief OTA 在线升级状态机阶段
 */
enum class OtaState : uint8_t
{
    Idle          = 0,   // 空闲（未启动升级）
    Starting      = 1,   // 已发 StartUpdate 等待应答
    SendingChunks = 2,   // 正在分片下发 WriteChunk
    Verifying     = 3,   // 已发 VerifyRx 等待整包 CRC32 校验
    Flashing      = 4,   // 已发 FlashApp 等待 scratch 交换写入正常区
    Done          = 5,   // 烧录完成，已发 JumpApp 试运行
    Failed        = 6,   // 升级失败（退回普通启动判断）
};

static bool                 entered_             = false;          // 是否已打印进入 Bootloader 提示
static uint32_t             boot_cmd_seq_        = 0;              // 递增命令号，下位机仅在变化时执行一次
static BootCmd              active_boot_cmd_     = BootCmd::None;  // 当前等待应答的 Bootloader 命令
static uint32_t             active_boot_cmd_seq_ = 0;              // 当前等待应答的 cmd_seq
static bool                 jump_pending_        = false;          // 已发送 JumpApp，等待跳转断链重连
static bool                 no_valid_app_warned_ = false;          // 无有效 APP 告警抑制（只报一次）
static bool                 interrupted_warned_  = false;          // 上次打断/回退告警抑制（只报一次）
static bool                 failed_skip_warned_  = false;          // 跳过坏固件告警抑制（只报一次）

static bool                 fw_checked_          = false;          // 是否已加载过本地固件
static bool                 fw_valid_            = false;          // 本地 zephyr.bin 是否有效
static std::vector<uint8_t> fw_bytes_            {};               // 本地固件内容
static uint32_t             fw_crc32_            = 0;              // 本地固件 IEEE CRC32
static bool                 has_flashed_crc_     = false;          // 是否已读到 flashed.crc32
static uint32_t             flashed_crc32_       = 0;              // 已确认成功运行的固件 CRC32
static bool                 has_flashed_mcu_id_  = false;          // flashed.crc32 是否附带下位机上报的 fw_version/git_hash
static uint32_t             flashed_mcu_ver_     = 0;              // 已确认固件在下位机侧上报的 fw_version
static uint32_t             flashed_mcu_git_     = 0;              // 已确认固件在下位机侧上报的 git_hash
static bool                 has_failed_crc_      = false;          // 是否已读到 failed.crc32
static uint32_t             failed_crc32_        = 0;              // 试运行回退过的坏固件 CRC32
static bool                 has_fw_tag_ver_      = false;          // 是否已从 release.meta 解析出版本号
static uint32_t             fw_tag_version_      = 0;              // release.meta 里解析出的版本号 (major<<16)|(minor<<8)|patch
static bool                 ota_requested_       = false;          // APP 已通过版本比对请求切回 Bootloader 烧录
static bool                 trial_pending_       = false;          // 本次刚烧录并跳转，等待 APP 确认

static OtaState             ota_state_           = OtaState::Idle; // 当前 OTA 状态机阶段
static uint32_t             ota_offset_          = 0;              // 当前已写入/待发送分片偏移（字节）
static uint16_t             ota_chunk_len_       = 0;              // 当前在途 WriteChunk 长度（字节）
static uint8_t              ota_last_pct_        = 0;              // 上次打印进度的百分比（每 10% 打印一次）

/**
 * @brief 计算标准 IEEE 802.3 CRC32
 *
 * @param data 数据指针
 * @param len  数据长度（字节）
 * @return 32 位 CRC32 校验值
 */
static uint32_t Crc32Ieee(const uint8_t* data, size_t len)
{
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; ++i)
    {
        crc ^= data[i];
        for (uint8_t b = 0; b < 8; ++b)
        {
            const uint32_t mask = (crc & 1u) ? 0xEDB88320u : 0u;
            crc = (crc >> 1) ^ mask;
        }
    }
    return ~crc;
}

/**
 * @brief 获取固件与状态缓存目录（优先读 DUST_FW_DIR，默认 "firmware"）
 */
static std::string FirmwareDir()
{
    const char* env = std::getenv("DUST_FW_DIR");
    return (env != nullptr && env[0] != '\0') ? std::string(env) : std::string("firmware");
}

/**
 * @brief 从文本文件读取十六进制 CRC32（如 0x339a2707）
 *
 * @param path 文件路径
 * @param out  读取到的 CRC32 值
 * @return true=读取成功
 */
static bool ReadHexCrc(const std::string& path, uint32_t& out)
{
    std::ifstream in(path);
    if (!in.is_open())
    {
        return false;
    }
    std::string line;
    std::getline(in, line);
    if (line.empty())
    {
        return false;
    }
    char* end = nullptr;
    const unsigned long val = std::strtoul(line.c_str(), &end, 16);
    if (end == line.c_str())
    {
        return false;
    }
    out = static_cast<uint32_t>(val);
    return true;
}

/**
 * @brief 将十六进制 CRC32 持久化写入文件
 *
 * @param path 目标文件路径
 * @param val  待写入的 CRC32 值
 */
static void WriteHexCrc(const std::string& path, uint32_t val)
{
    std::ofstream out(path, std::ios::trunc);
    if (!out.is_open())
    {
        return;
    }
    char buf[16];
    std::snprintf(buf, sizeof(buf), "0x%08x\n", static_cast<unsigned>(val));
    out << buf;
}

/**
 * @brief 从 release.meta（格式 id|tag|updated_at）解析目标固件版本号
 *
 * @param path    release.meta 路径
 * @param out_ver 打包后的版本号 (major<<16)|(minor<<8)|patch
 * @return true=解析成功
 */
static bool ReadFlashedRecord(const std::string& path, uint32_t& out_crc, bool& has_mcu_id, uint32_t& out_ver, uint32_t& out_git)
{
    std::ifstream in(path);
    if (!in.is_open())
    {
        return false;
    }
    std::string line;
    std::getline(in, line);
    if (line.empty())
    {
        return false;
    }
    unsigned crc = 0, ver = 0, git = 0;
    const int n = std::sscanf(line.c_str(), "%x|%x|%x", &crc, &ver, &git);
    if (n < 1)
    {
        return false;
    }
    out_crc    = static_cast<uint32_t>(crc);
    has_mcu_id = (n == 3);
    out_ver    = static_cast<uint32_t>(ver);
    out_git    = static_cast<uint32_t>(git);
    return true;
}

static void WriteFlashedRecord(const std::string& path, uint32_t crc, uint32_t ver, uint32_t git)
{
    std::ofstream out(path, std::ios::trunc);
    if (!out.is_open())
    {
        return;
    }
    char buf[48];
    std::snprintf(buf, sizeof(buf), "0x%08x|0x%08x|0x%08x\n",
                  static_cast<unsigned>(crc), static_cast<unsigned>(ver), static_cast<unsigned>(git));
    out << buf;
}
static bool ReadReleaseTagVersion(const std::string& path, uint32_t& out_ver)
{
    std::ifstream in(path);
    if (!in.is_open())
    {
        return false;
    }
    std::string line;
    std::getline(in, line);
    const size_t p1 = line.find('|');
    const size_t p2 = (p1 != std::string::npos) ? line.find('|', p1 + 1) : std::string::npos;
    if (p1 == std::string::npos || p2 == std::string::npos)
    {
        return false;
    }
    std::string tag = line.substr(p1 + 1, p2 - p1 - 1);
    if (!tag.empty() && (tag[0] == 'v' || tag[0] == 'V'))
    {
        tag.erase(0, 1);
    }
    unsigned major = 0, minor = 0, patch = 0;
    if (std::sscanf(tag.c_str(), "%u.%u.%u", &major, &minor, &patch) != 3)
    {
        return false;
    }
    out_ver = ((major & 0xffu) << 16) | ((minor & 0xffu) << 8) | (patch & 0xffu);
    return true;
}

/**
 * @brief 懒加载本地 firmware/zephyr.bin 与已烧录/失败 CRC32 记录
 */
static void EnsureFirmwareLoaded()
{
    if (fw_checked_)
    {
        return;
    }
    fw_checked_ = true;

    const std::string dir = FirmwareDir();
    has_flashed_crc_ = ReadFlashedRecord(dir + "/flashed.crc32", flashed_crc32_, has_flashed_mcu_id_, flashed_mcu_ver_, flashed_mcu_git_);
    has_failed_crc_  = ReadHexCrc(dir + "/failed.crc32", failed_crc32_);
    has_fw_tag_ver_  = ReadReleaseTagVersion(dir + "/release.meta", fw_tag_version_);

    std::ifstream bin(dir + "/zephyr.bin", std::ios::binary | std::ios::ate);
    if (!bin.is_open())
    {
        return;
    }
    const std::streamsize size = bin.tellg();
    if (size <= 0 || static_cast<uint64_t>(size) > kBootAppMaxBytes)
    {
        DUST_LOG_WRN("ecat: invalid firmware size %lld bytes", static_cast<long long>(size));
        return;
    }

    bin.seekg(0, std::ios::beg);
    fw_bytes_.resize(static_cast<size_t>(size));
    if (!bin.read(reinterpret_cast<char*>(fw_bytes_.data()), size))
    {
        fw_bytes_.clear();
        return;
    }

    fw_crc32_ = Crc32Ieee(fw_bytes_.data(), fw_bytes_.size());
    fw_valid_ = true;
    DUST_LOG_INF("ecat: loaded firmware %s/zephyr.bin (%zu B, crc32=0x%08x)",
                 dir.c_str(), fw_bytes_.size(), static_cast<unsigned>(fw_crc32_));
}

/**
 * @brief 检查本地固件是否有效且未被标记为回退坏版本
 *
 * @return true=本地固件可用作 OTA 候选
 */
static bool IsFirmwareEligible()
{
    EnsureFirmwareLoaded();
    if (!fw_valid_)
    {
        return false;
    }
    if (has_failed_crc_ && fw_crc32_ == failed_crc32_)
    {
        if (!failed_skip_warned_)
        {
            failed_skip_warned_ = true;
            DUST_LOG_WRN("ecat: skipping firmware crc32=0x%08x (marked failed after rollback; remove firmware/failed.crc32 to retry)", static_cast<unsigned>(fw_crc32_));
        }
        return false;
    }
    return true;
}

/**
 * @brief Bootloader 阶段判断是否需要执行 OTA 烧录
 */
bool NeedOtaUpdate()
{
    if (!IsFirmwareEligible())
    {
        return false;
    }
    return ota_requested_ || !has_flashed_crc_ || fw_crc32_ != flashed_crc32_;
}

/**
 * @brief APP 阶段结合下位机上报版本号判断是否需要切回 Bootloader 烧录
 *
 * @param mcu_fw_version 下位机 TxPDO 上报的 fw_version
 */
bool NeedOtaUpdateForApp(uint32_t mcu_fw_version, uint32_t mcu_git_hash)
{
    if (!IsFirmwareEligible())
    {
        return false;
    }
    if (has_flashed_crc_ && fw_crc32_ == flashed_crc32_)
    {
        // 本地这包已经成功烧过：仅当板子被换成不同 fw_version/git_hash 时才重烧
        if (has_flashed_mcu_id_)
        {
            return mcu_fw_version != flashed_mcu_ver_ || mcu_git_hash != flashed_mcu_git_;
        }
        if (has_fw_tag_ver_ && mcu_fw_version != fw_tag_version_)
        {
            return true;
        }
        return false;
    }
    return true;
}

/**
 * @brief APP 阶段标记已请求切回 Bootloader 进行 OTA 烧录
 */
void RequestOta()
{
    ota_requested_ = true;
}

/**
 * @brief 查询是否处于新固件试运行待确认期
 */
bool IsTrialPending()
{
    return trial_pending_;
}

/**
 * @brief APP 确认试运行成功，持久化已烧录 CRC32 与下位机上报版本指纹
 */
void ConfirmTrial(uint32_t mcu_fw_version, uint32_t mcu_git_hash)
{
    trial_pending_ = false;
    ota_requested_ = false;
    if (fw_valid_)
    {
        flashed_crc32_      = fw_crc32_;
        has_flashed_crc_    = true;
        flashed_mcu_ver_    = mcu_fw_version;
        flashed_mcu_git_    = mcu_git_hash;
        has_flashed_mcu_id_ = true;
        WriteFlashedRecord(FirmwareDir() + "/flashed.crc32", fw_crc32_, mcu_fw_version, mcu_git_hash);
        DUST_LOG_OK("ecat: firmware update confirmed (crc32=0x%08x fw=0x%08x git=0x%07x)",
                    static_cast<unsigned>(fw_crc32_),
                    static_cast<unsigned>(mcu_fw_version),
                    static_cast<unsigned>(mcu_git_hash));
    }
}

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
 * @brief 按当前 ota_offset_ 计算分片长度并下发下一帧 WriteChunk
 */
static void IssueNextChunk()
{
    const uint32_t remain = static_cast<uint32_t>(fw_bytes_.size()) - ota_offset_;
    ota_chunk_len_ = static_cast<uint16_t>(std::min<uint32_t>(remain, kBootChunkMaxBytes));
    IssueCmd(BootCmd::WriteChunk);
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
    ota_state_           = OtaState::Idle;
    ota_offset_          = 0;
    ota_chunk_len_       = 0;
    ota_last_pct_        = 0;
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

    if (active_boot_cmd_ == BootCmd::StartUpdate && fw_valid_)
    {
        boot_out.target_size  = static_cast<uint32_t>(fw_bytes_.size());
        boot_out.target_crc32 = fw_crc32_;
    }
    else if (active_boot_cmd_ == BootCmd::WriteChunk && fw_valid_ && ota_chunk_len_ > 0)
    {
        boot_out.offset = ota_offset_;
        boot_out.len    = ota_chunk_len_;
        std::memcpy(boot_out.payload, fw_bytes_.data() + ota_offset_, ota_chunk_len_);
    }

    std::memcpy(&out, &boot_out, sizeof(boot_out));
}

/**
 * @brief 处理一帧 Bootloader TxPDO：检查应答、恢复中断交换、执行 OTA 或自动跳转 APP
 *
 * @param in 收到的 256 B 原始输入缓冲
 */
void HandleRx(const RawPdo& in)
{
    BootPdoInputs boot_in {};
    std::memcpy(&boot_in, &in, sizeof(boot_in));
    EnsureFirmwareLoaded();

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

    // 试运行看门狗回退或跳转后直接掉回 Bootloader（app_valid=0）：记录坏版本 CRC32，避免死循环重刷
    const bool bounced_from_trial = trial_pending_ && (boot_in.boot_state != BootState::Trial);
    if (bounced_from_trial ||
        ((boot_in.boot_state == BootState::RolledBack || (boot_in.interrupted & 0x04u) != 0) &&
         (trial_pending_ || (fw_valid_ && boot_in.target_crc32 == fw_crc32_))))
    {
        trial_pending_ = false;
        if (fw_valid_ && (!has_failed_crc_ || failed_crc32_ != fw_crc32_))
        {
            failed_crc32_   = fw_crc32_;
            has_failed_crc_ = true;
            WriteHexCrc(FirmwareDir() + "/failed.crc32", fw_crc32_);
            DUST_LOG_ERR("ecat: firmware crc32=0x%08x trial failed (state=%s app_valid=%u), marked as failed",
                         static_cast<unsigned>(fw_crc32_),
                         BootStateName(boot_in.boot_state),
                         static_cast<unsigned>(boot_in.app_valid));
        }
    }

    // 有命令在途时先等待 ack_cmd_seq 匹配
    if (active_boot_cmd_ != BootCmd::None)
    {
        if (boot_in.ack_cmd_seq != active_boot_cmd_seq_)
        {
            return;
        }

        const BootCmd acked_cmd = active_boot_cmd_;
        active_boot_cmd_ = BootCmd::None;

        if (boot_in.last_error != BootError::None)
        {
            DUST_LOG_ERR("ecat: boot cmd=%u seq=%u failed error=%u state=%s",
                         static_cast<unsigned>(acked_cmd),
                         static_cast<unsigned>(active_boot_cmd_seq_),
                         static_cast<unsigned>(boot_in.last_error),
                         BootStateName(boot_in.boot_state));

            if (ota_state_ == OtaState::SendingChunks && boot_in.last_error == BootError::OffsetMismatch &&
                boot_in.rx_bytes <= fw_bytes_.size())
            {
                ota_offset_ = boot_in.rx_bytes;
                IssueNextChunk();
                return;
            }
            if (ota_state_ != OtaState::Idle && ota_state_ != OtaState::Done)
            {
                ota_state_ = OtaState::Failed;
            }
            return;
        }

        if (ota_state_ == OtaState::Starting && acked_cmd == BootCmd::StartUpdate)
        {
            ota_state_    = OtaState::SendingChunks;
            ota_offset_   = 0;
            ota_last_pct_ = 0;
            IssueNextChunk();
            return;
        }
        if (ota_state_ == OtaState::SendingChunks && acked_cmd == BootCmd::WriteChunk)
        {
            ota_offset_ += ota_chunk_len_;
            const uint8_t pct = static_cast<uint8_t>((static_cast<uint64_t>(ota_offset_) * 100u) / fw_bytes_.size());
            if (pct >= ota_last_pct_ + 10u || ota_offset_ == fw_bytes_.size())
            {
                ota_last_pct_ = pct;
                DUST_LOG_INF("ecat: ota upload %u / %zu B (%u%%)",
                             static_cast<unsigned>(ota_offset_), fw_bytes_.size(), static_cast<unsigned>(pct));
            }
            if (ota_offset_ < fw_bytes_.size())
            {
                IssueNextChunk();
            }
            else
            {
                ota_state_ = OtaState::Verifying;
                IssueCmd(BootCmd::VerifyRx);
            }
            return;
        }
        if (ota_state_ == OtaState::Verifying && acked_cmd == BootCmd::VerifyRx)
        {
            if (boot_in.boot_state == BootState::RxVerified)
            {
                ota_state_ = OtaState::Flashing;
                DUST_LOG_INF("ecat: ota verified, flashing app...");
                IssueCmd(BootCmd::FlashApp);
            }
            else
            {
                ota_state_ = OtaState::Failed;
            }
            return;
        }
        if (ota_state_ == OtaState::Flashing && acked_cmd == BootCmd::FlashApp)
        {
            ota_state_     = OtaState::Done;
            trial_pending_ = true;
            jump_pending_  = true;
            DUST_LOG_OK("ecat: ota flashed, jumping to trial APP");
            IssueCmd(BootCmd::JumpApp);
            return;
        }

        DUST_LOG_OK("ecat: boot cmd=%u seq=%u acked state=%s",
                    static_cast<unsigned>(acked_cmd),
                    static_cast<unsigned>(active_boot_cmd_seq_),
                    BootStateName(boot_in.boot_state));
        return;
    }

    // 上次 scratch 交换被打断时禁止直接跳转，先重发 FlashApp 完成恢复
    if (boot_in.boot_state == BootState::FlashingApp)
    {
        DUST_LOG_WRN("ecat: bootloader in FlashingApp state, resuming FlashApp");
        IssueCmd(BootCmd::FlashApp);
        return;
    }

    // 需要 OTA 更新（或正常区无有效 APP 且本地有可用未失败固件）
    if (ota_state_ == OtaState::Idle && IsFirmwareEligible() && (NeedOtaUpdate() || boot_in.app_valid == 0))
    {
        if (boot_in.boot_state == BootState::RxVerified &&
            boot_in.target_size == fw_bytes_.size() && boot_in.target_crc32 == fw_crc32_)
        {
            ota_state_ = OtaState::Flashing;
            DUST_LOG_INF("ecat: resuming FlashApp from RxVerified");
            IssueCmd(BootCmd::FlashApp);
        }
        else if (boot_in.boot_state == BootState::Receiving &&
                 boot_in.target_size == fw_bytes_.size() && boot_in.target_crc32 == fw_crc32_ &&
                 boot_in.rx_bytes <= fw_bytes_.size())
        {
            ota_state_  = OtaState::SendingChunks;
            ota_offset_ = boot_in.rx_bytes;
            DUST_LOG_INF("ecat: resuming OTA upload from %u / %zu B",
                         static_cast<unsigned>(ota_offset_), fw_bytes_.size());
            IssueNextChunk();
        }
        else
        {
            ota_state_ = OtaState::Starting;
            DUST_LOG_INF("ecat: starting OTA update (%zu B, crc32=0x%08x)",
                         fw_bytes_.size(), static_cast<unsigned>(fw_crc32_));
            IssueCmd(BootCmd::StartUpdate);
        }
        return;
    }

    if (boot_in.app_valid == 1 && !jump_pending_)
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
