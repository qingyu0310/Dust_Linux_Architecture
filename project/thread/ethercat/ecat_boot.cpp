/**
 * @file ecat_boot.cpp
 * @author qingyu
 * @brief EtherCAT Bootloader 模式收发处理：状态识别、断点恢复、自动 OTA 烧录与跳转 APP
 * @version 3.0
 * @date 2026-12-20
 *
 * @copyright Copyright (c) 2026
 */

#include "pdo_layout.hpp"
#include "log.hpp"
#include <algorithm>
#include <chrono>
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
using topic::boot_state::FlashSource;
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
    Failed        = 6,   // 升级失败（停止自动重试）
};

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
 * @brief 获取当前 Unix 秒级时间戳
 */
static uint64_t NowUnixSec()
{
    const auto now = std::chrono::system_clock::now().time_since_epoch();
    return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::seconds>(now).count());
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
 * @brief 本地固件与版本指纹仓库（跨链路断连持久保留）
 */
struct FirmwareStore
{
    bool                 checked         = false;   // 是否已尝试加载
    bool                 valid           = false;   // zephyr.bin 是否有效
    std::vector<uint8_t> bytes           {};        // 固件字节内容
    uint32_t             crc32           = 0;       // 固件 IEEE CRC32

    bool                 has_release_ver = false;   // 是否解析出 Release tag 版本号
    uint32_t             release_ver     = 0;       // (major<<16)|(minor<<8)|patch
    uint64_t             release_ts      = 0;       // Release 发布时间戳（Unix 秒）

    bool                 has_flashed     = false;   // 是否存在已确认烧录记录
    uint32_t             flashed_crc32   = 0;       // 已确认固件 CRC32
    bool                 has_flashed_id  = false;   // 是否含下位机上报指纹
    uint32_t             flashed_ver     = 0;       // 已确认固件在下位机上报的 fw_version
    uint32_t             flashed_git     = 0;       // 已确认固件在下位机上报的 git_hash
    uint64_t             flashed_ts      = 0;       // 已确认 OTA 时间戳（Unix 秒）

    bool                 has_failed      = false;   // 是否存在失败/黑名单 CRC32 记录
    uint32_t             failed_crc32    = 0;       // 失败/回退过的固件 CRC32

    /**
     * @brief 懒加载 zephyr.bin、release.meta、flashed.crc32 与 failed.crc32
     */
    void EnsureLoaded()
    {
        if (checked)
        {
            return;
        }
        checked = true;

        const std::string dir = FirmwareDir();
        LoadFlashedRecord(dir + "/flashed.crc32");
        LoadFailedRecord(dir + "/failed.crc32");
        LoadReleaseMeta(dir + "/release.meta");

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
        bytes.resize(static_cast<size_t>(size));
        if (!bin.read(reinterpret_cast<char*>(bytes.data()), size))
        {
            bytes.clear();
            return;
        }

        crc32 = Crc32Ieee(bytes.data(), bytes.size());
        valid = true;
        DUST_LOG_INF("ecat: loaded firmware %s/zephyr.bin (%zu B, crc32=0x%08x rel_ts=%llu)",
                     dir.c_str(), bytes.size(), static_cast<unsigned>(crc32),
                     static_cast<unsigned long long>(release_ts));
    }

    /**
     * @brief 检查本地固件是否有效且未命中失败/黑名单记录
     */
    bool IsEligible(bool& skip_warned)
    {
        EnsureLoaded();
        if (!valid)
        {
            return false;
        }
        if (has_failed && crc32 == failed_crc32)
        {
            if (!skip_warned)
            {
                skip_warned = true;
                DUST_LOG_WRN("ecat: skipping firmware crc32=0x%08x (blacklisted/failed; remove firmware/failed.crc32 to retry)",
                             static_cast<unsigned>(crc32));
            }
            return false;
        }
        return true;
    }

    /**
     * @brief 记录坏版本/黑名单 CRC32，防止死循环重刷
     */
    void MarkFailed(uint32_t bad_crc)
    {
        if (has_failed && failed_crc32 == bad_crc)
        {
            return;
        }
        failed_crc32 = bad_crc;
        has_failed   = true;
        std::ofstream out(FirmwareDir() + "/failed.crc32", std::ios::trunc);
        if (out.is_open())
        {
            char buf[16];
            std::snprintf(buf, sizeof(buf), "0x%08x\n", static_cast<unsigned>(bad_crc));
            out << buf;
        }
    }

    /**
     * @brief 持久化已确认 OTA 固件的 CRC32、下位机版本指纹与时间戳
     */
    void SaveFlashed(uint32_t ver, uint32_t git, uint64_t ota_ts)
    {
        flashed_crc32  = crc32;
        has_flashed    = true;
        flashed_ver    = ver;
        flashed_git    = git;
        flashed_ts     = ota_ts;
        has_flashed_id = true;

        std::ofstream out(FirmwareDir() + "/flashed.crc32", std::ios::trunc);
        if (out.is_open())
        {
            char buf[96];
            std::snprintf(buf, sizeof(buf), "0x%08x|0x%08x|0x%08x|%llu\n",
                          static_cast<unsigned>(crc32),
                          static_cast<unsigned>(ver),
                          static_cast<unsigned>(git),
                          static_cast<unsigned long long>(ota_ts));
            out << buf;
        }
    }

private:
    void LoadFlashedRecord(const std::string& path)
    {
        std::ifstream in(path);
        if (!in.is_open())
        {
            return;
        }
        std::string line;
        std::getline(in, line);
        unsigned crc = 0, ver = 0, git = 0;
        unsigned long long ts = 0;
        const int n = std::sscanf(line.c_str(), "%x|%x|%x|%llu", &crc, &ver, &git, &ts);
        if (n < 1)
        {
            return;
        }
        flashed_crc32  = static_cast<uint32_t>(crc);
        has_flashed    = true;
        has_flashed_id = (n >= 3);
        flashed_ver    = static_cast<uint32_t>(ver);
        flashed_git    = static_cast<uint32_t>(git);
        flashed_ts     = (n >= 4) ? static_cast<uint64_t>(ts) : 0;
    }

    void LoadFailedRecord(const std::string& path)
    {
        std::ifstream in(path);
        if (!in.is_open())
        {
            return;
        }
        std::string line;
        std::getline(in, line);
        unsigned crc = 0;
        if (std::sscanf(line.c_str(), "%x", &crc) == 1)
        {
            failed_crc32 = static_cast<uint32_t>(crc);
            has_failed   = true;
        }
    }

    void LoadReleaseMeta(const std::string& path)
    {
        std::ifstream in(path);
        if (!in.is_open())
        {
            return;
        }
        std::string line;
        std::getline(in, line);
        const size_t p1 = line.find('|');
        const size_t p2 = (p1 != std::string::npos) ? line.find('|', p1 + 1) : std::string::npos;
        const size_t p3 = (p2 != std::string::npos) ? line.find('|', p2 + 1) : std::string::npos;
        if (p1 == std::string::npos || p2 == std::string::npos)
        {
            return;
        }
        std::string tag = line.substr(p1 + 1, p2 - p1 - 1);
        if (!tag.empty() && (tag[0] == 'v' || tag[0] == 'V'))
        {
            tag.erase(0, 1);
        }
        unsigned major = 0, minor = 0, patch = 0;
        if (std::sscanf(tag.c_str(), "%u.%u.%u", &major, &minor, &patch) == 3)
        {
            release_ver     = ((major & 0xffu) << 16) | ((minor & 0xffu) << 8) | (patch & 0xffu);
            has_release_ver = true;
        }
        if (p3 != std::string::npos)
        {
            unsigned long long ts = 0;
            if (std::sscanf(line.substr(p3 + 1).c_str(), "%llu", &ts) == 1)
            {
                release_ts = static_cast<uint64_t>(ts);
            }
        }
    }
};

/**
 * @brief Bootloader 会话与 OTA 传输状态
 */
struct BootSession
{
    // 跨链路断连保留的控制状态
    uint32_t cmd_seq          = 0;              // 递增命令号（!= 0）
    bool     ota_requested    = false;          // APP 已请求切回 Bootloader 烧录
    bool     trial_pending    = false;          // 本次刚烧录并跳转，等待 APP Confirmed
    bool     force_attempted  = false;          // 本次进程是否已执行过 DUST_OTA=force 强刷（防重连/确认后死循环重刷）
    uint64_t active_ota_ts    = 0;              // 本次 StartUpdate 下发的时间戳（Unix 秒）

    // 单次 Bootloader 会话状态（Reset() 时清空）
    bool     entered          = false;          // 是否已打印进入 Bootloader 提示
    BootCmd  active_cmd       = BootCmd::None;  // 当前等待应答的命令
    uint32_t active_cmd_seq   = 0;              // 当前等待应答的 cmd_seq
    bool     jump_pending     = false;          // 已发 JumpApp 等待断链重连
    bool     no_app_warned    = false;          // 无有效 APP 告警抑制
    bool     interrupted_warn = false;          // 上次打断/回退告警抑制
    bool     debug_wdg_warned = false;          // 调试固件看门狗卡死告警抑制
    bool     failed_skip_warn = false;          // 跳过坏固件告警抑制

    OtaState ota_state        = OtaState::Idle; // OTA 阶段
    uint32_t ota_offset       = 0;              // 当前分片偏移（字节）
    uint16_t ota_chunk_len    = 0;              // 当前分片长度（字节）
    uint8_t  ota_last_pct     = 0;              // 上次打印进度百分比

    void ResetSession()
    {
        entered          = false;
        active_cmd       = BootCmd::None;
        active_cmd_seq   = 0;
        jump_pending     = false;
        no_app_warned    = false;
        interrupted_warn = false;
        debug_wdg_warned = false;
        failed_skip_warn = false;
        ota_state        = OtaState::Idle;
        ota_offset       = 0;
        ota_chunk_len    = 0;
        ota_last_pct     = 0;
    }

    void IssueCmd(BootCmd cmd)
    {
        if (++cmd_seq == 0)
        {
            cmd_seq = 1;  // 协议要求 cmd_seq != 0
        }
        active_cmd     = cmd;
        active_cmd_seq = cmd_seq;
    }

    void IssueNextChunk(size_t total_size)
    {
        const uint32_t remain = static_cast<uint32_t>(total_size) - ota_offset;
        ota_chunk_len = static_cast<uint16_t>(std::min<uint32_t>(remain, kBootChunkMaxBytes));
        IssueCmd(BootCmd::WriteChunk);
    }
};

static FirmwareStore fw_      {};   // 本地固件与版本指纹存储
static BootSession   session_ {};   // Bootloader 会话与 OTA 状态机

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
 * @brief 命令行 OTA 模式（由 DUST_OTA 环境变量唯一控制，默认 0=关闭）
 */
enum class OtaCliMode : uint8_t
{
    Off   = 0,   // dust run / dust host：绝不触发 OTA
    Auto  = 1,   // dust auto：按「已确认 crc32 + (fw_version, git_hash)」指纹决定是否升级
    Force = 2,   // dust fw：命令行显式强刷（仍受 failed.crc32 黑名单与单次尝试保护）
};

/**
 * @brief 读取命令行指定的 OTA 模式（DUST_OTA=0/1/force）
 */
static OtaCliMode GetOtaCliMode()
{
    const char* env = std::getenv("DUST_OTA");
    if (env == nullptr || env[0] == '\0' || std::strcmp(env, "0") == 0)
    {
        return OtaCliMode::Off;
    }
    if (std::strcmp(env, "force") == 0 || std::strcmp(env, "2") == 0)
    {
        return OtaCliMode::Force;
    }
    if (std::strcmp(env, "1") == 0)
    {
        return OtaCliMode::Auto;
    }
    return OtaCliMode::Off;
}

/**
 * @brief Bootloader 阶段判断是否需要执行 OTA 烧录（完全服从命令行 DUST_OTA）
 */
bool NeedOtaUpdate()
{
    const OtaCliMode mode = GetOtaCliMode();
    if (mode == OtaCliMode::Off)
    {
        return false;
    }
    if (!fw_.IsEligible(session_.failed_skip_warn))
    {
        return false;
    }
    if (mode == OtaCliMode::Force)
    {
        return !session_.force_attempted;
    }
    return session_.ota_requested || !fw_.has_flashed || fw_.crc32 != fw_.flashed_crc32;
}

/**
 * @brief APP 阶段判断是否需要切回 Bootloader 烧录
 *
 * 由命令行 DUST_OTA 唯一控制，不再用 src / dirty / release_ts 猜是否覆盖：
 * - DUST_OTA=0（dust run / dust host）：永不刷写
 * - DUST_OTA=force（dust fw）：直接强刷（仍受 failed.crc32 黑名单保护，且本次进程只试一次）
 * - DUST_OTA=1（dust auto）：仅比对「实际烧录确认后的 crc32 + (fw_version, git_hash)」指纹
 */
bool NeedOtaUpdateForApp(uint32_t mcu_fw_version, uint32_t mcu_git_hash, FlashSource flash_source, uint64_t mcu_ota_timestamp)
{
    (void)flash_source;
    (void)mcu_ota_timestamp;

    const OtaCliMode mode = GetOtaCliMode();
    if (mode == OtaCliMode::Off)
    {
        return false;
    }
    if (session_.ota_state != OtaState::Idle)
    {
        return false;
    }
    if (!fw_.IsEligible(session_.failed_skip_warn))
    {
        return false;
    }
    if (mode == OtaCliMode::Force)
    {
        return !session_.force_attempted;
    }

    // Auto 模式：已确认的 crc32 与下位机上报的 (fw_version, git_hash) 指纹一致则跳过
    if (fw_.has_flashed && fw_.crc32 == fw_.flashed_crc32 && fw_.has_flashed_id &&
        mcu_fw_version == fw_.flashed_ver && mcu_git_hash == fw_.flashed_git)
    {
        return false;
    }

    return true;
}

/**
 * @brief APP 阶段标记已请求切回 Bootloader 进行 OTA 烧录
 */
void RequestOta()
{
    session_.ota_requested = true;
}

/**
 * @brief 查询是否处于新固件试运行待确认期
 */
bool IsTrialPending()
{
    return session_.trial_pending;
}

/**
 * @brief APP 确认试运行成功，持久化已烧录 CRC32、下位机版本指纹与 OTA 时间戳
 */
void ConfirmTrial(uint32_t mcu_fw_version, uint32_t mcu_git_hash)
{
    session_.trial_pending   = false;
    session_.ota_requested   = false;
    session_.force_attempted = true;
    if (fw_.valid)
    {
        const uint64_t ts = (session_.active_ota_ts > 0) ? session_.active_ota_ts : NowUnixSec();
        fw_.SaveFlashed(mcu_fw_version, mcu_git_hash, ts);
        DUST_LOG_OK("ecat: firmware update confirmed (crc32=0x%08x fw=0x%08x git=0x%07x ts=%llu)",
                    static_cast<unsigned>(fw_.crc32),
                    static_cast<unsigned>(mcu_fw_version),
                    static_cast<unsigned>(mcu_git_hash),
                    static_cast<unsigned long long>(ts));
    }
}

/**
 * @brief 重置 Bootloader 会话状态（切入 APP 或断链重建时调用）
 */
void Reset()
{
    session_.ResetSession();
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
    boot_out.cmd_seq = session_.active_cmd_seq;
    boot_out.cmd     = session_.active_cmd;

    if (session_.active_cmd == BootCmd::StartUpdate && fw_.valid)
    {
        boot_out.target_size   = static_cast<uint32_t>(fw_.bytes.size());
        boot_out.target_crc32  = fw_.crc32;
        boot_out.ota_timestamp = session_.active_ota_ts;
    }
    else if (session_.active_cmd == BootCmd::WriteChunk && fw_.valid && session_.ota_chunk_len > 0)
    {
        boot_out.offset = session_.ota_offset;
        boot_out.len    = session_.ota_chunk_len;
        std::memcpy(boot_out.payload, fw_.bytes.data() + session_.ota_offset, session_.ota_chunk_len);
    }

    std::memcpy(&out, &boot_out, sizeof(boot_out));
}

/**
 * @brief 处理在途 Bootloader 命令的应答并推进 OTA 状态机
 */
static void HandleCommandAck(const BootPdoInputs& boot_in)
{
    const BootCmd  acked_cmd = session_.active_cmd;
    const uint32_t acked_seq = session_.active_cmd_seq;
    session_.active_cmd = BootCmd::None;

    if (boot_in.last_error != BootError::None)
    {
        DUST_LOG_ERR("ecat: boot cmd=%u seq=%u failed error=%u state=%s",
                     static_cast<unsigned>(acked_cmd),
                     static_cast<unsigned>(acked_seq),
                     static_cast<unsigned>(boot_in.last_error),
                     BootStateName(boot_in.boot_state));

        if (boot_in.last_error == BootError::Blacklisted)
        {
            if (fw_.valid)
            {
                fw_.MarkFailed(fw_.crc32);
            }
            session_.ota_state     = OtaState::Failed;
            session_.ota_requested = false;
            session_.force_attempted = true;
            return;
        }
        if (boot_in.last_error == BootError::NoBackupSlot)
        {
            session_.ota_state     = OtaState::Failed;
            session_.ota_requested = false;
            session_.force_attempted = true;
            return;
        }
        if (session_.ota_state == OtaState::SendingChunks &&
            boot_in.last_error == BootError::OffsetMismatch &&
            boot_in.rx_bytes <= fw_.bytes.size())
        {
            session_.ota_offset = boot_in.rx_bytes;
            session_.IssueNextChunk(fw_.bytes.size());
            return;
        }
        if (session_.ota_state != OtaState::Idle && session_.ota_state != OtaState::Done)
        {
            session_.ota_state     = OtaState::Failed;
            session_.ota_requested = false;
            session_.force_attempted = true;
        }
        return;
    }

    if (session_.ota_state == OtaState::Starting && acked_cmd == BootCmd::StartUpdate)
    {
        session_.ota_state    = OtaState::SendingChunks;
        session_.ota_offset   = 0;
        session_.ota_last_pct = 0;
        session_.IssueNextChunk(fw_.bytes.size());
        return;
    }
    if (session_.ota_state == OtaState::SendingChunks && acked_cmd == BootCmd::WriteChunk)
    {
        session_.ota_offset += session_.ota_chunk_len;
        const uint8_t pct = static_cast<uint8_t>((static_cast<uint64_t>(session_.ota_offset) * 100u) / fw_.bytes.size());
        if (pct >= session_.ota_last_pct + 10u || session_.ota_offset == fw_.bytes.size())
        {
            session_.ota_last_pct = pct;
            DUST_LOG_INF("ecat: ota upload %u / %zu B (%u%%)",
                         static_cast<unsigned>(session_.ota_offset), fw_.bytes.size(), static_cast<unsigned>(pct));
        }
        if (session_.ota_offset < fw_.bytes.size())
        {
            session_.IssueNextChunk(fw_.bytes.size());
        }
        else
        {
            session_.ota_state = OtaState::Verifying;
            session_.IssueCmd(BootCmd::VerifyRx);
        }
        return;
    }
    if (session_.ota_state == OtaState::Verifying && acked_cmd == BootCmd::VerifyRx)
    {
        if (boot_in.boot_state == BootState::RxVerified)
        {
            session_.ota_state = OtaState::Flashing;
            DUST_LOG_INF("ecat: ota verified, flashing app...");
            session_.IssueCmd(BootCmd::FlashApp);
        }
        else
        {
            session_.ota_state     = OtaState::Failed;
            session_.ota_requested = false;
            session_.force_attempted = true;
        }
        return;
    }
    if (session_.ota_state == OtaState::Flashing && acked_cmd == BootCmd::FlashApp)
    {
        session_.ota_state       = OtaState::Done;
        session_.trial_pending   = true;
        session_.jump_pending    = true;
        session_.force_attempted = true;
        DUST_LOG_OK("ecat: ota flashed, jumping to trial APP");
        session_.IssueCmd(BootCmd::JumpApp);
        return;
    }

    DUST_LOG_OK("ecat: boot cmd=%u seq=%u acked state=%s",
                static_cast<unsigned>(acked_cmd),
                static_cast<unsigned>(acked_seq),
                BootStateName(boot_in.boot_state));
}

/**
 * @brief 处理一帧 Bootloader TxPDO：检查异常/回退、推进 OTA 或自动跳转 APP
 *
 * @param in 收到的 256 B 原始输入缓冲
 */
void HandleRx(const RawPdo& in)
{
    BootPdoInputs boot_in {};
    std::memcpy(&boot_in, &in, sizeof(boot_in));
    fw_.EnsureLoaded();

    if (!session_.entered)
    {
        session_.entered      = true;
        session_.jump_pending = false;
        DUST_LOG_INF("ecat: entered Bootloader mode state=%s(%u) app_valid=%u interrupted=0x%02x src=%u",
                     BootStateName(boot_in.boot_state),
                     static_cast<unsigned>(boot_in.boot_state),
                     static_cast<unsigned>(boot_in.app_valid),
                     static_cast<unsigned>(boot_in.interrupted),
                     static_cast<unsigned>(boot_in.flash_source));
    }

    if (boot_in.interrupted != 0 && !session_.interrupted_warn)
    {
        session_.interrupted_warn = true;
        DUST_LOG_WRN("ecat: bootloader interrupted=0x%02x (state=%s)",
                     static_cast<unsigned>(boot_in.interrupted),
                     BootStateName(boot_in.boot_state));
    }

    // 调试固件触发看门狗卡死（interrupted & 0x08）：只告警，禁止自动 JumpApp
    if ((boot_in.interrupted & 0x08u) != 0)
    {
        if (!session_.debug_wdg_warned)
        {
            session_.debug_wdg_warned = true;
            DUST_LOG_ERR("ecat: debug firmware triggered watchdog (interrupted=0x%02x), auto JumpApp blocked",
                         static_cast<unsigned>(boot_in.interrupted));
        }
        return;
    }

    // 试运行看门狗回退或跳转直接掉回 Bootloader：锁定坏版本 CRC32，防止死循环重刷
    const bool bounced_from_trial = session_.trial_pending && (boot_in.boot_state != BootState::Trial);
    if (bounced_from_trial ||
        ((boot_in.boot_state == BootState::RolledBack || (boot_in.interrupted & 0x04u) != 0) &&
         (session_.trial_pending || (fw_.valid && boot_in.target_crc32 == fw_.crc32))))
    {
        session_.trial_pending   = false;
        session_.ota_requested   = false;
        session_.force_attempted = true;
        if (fw_.valid)
        {
            fw_.MarkFailed(fw_.crc32);
            DUST_LOG_ERR("ecat: OTA firmware crc32=0x%08x trial failed/rolled back (state=%s app_valid=%u), marked failed",
                         static_cast<unsigned>(fw_.crc32),
                         BootStateName(boot_in.boot_state),
                         static_cast<unsigned>(boot_in.app_valid));
        }
    }

    if (session_.active_cmd != BootCmd::None)
    {
        if (boot_in.ack_cmd_seq == session_.active_cmd_seq)
        {
            HandleCommandAck(boot_in);
        }
        return;
    }

    // 上次 scratch 交换被打断时禁止直接跳转，先重发 FlashApp 完成恢复
    if (boot_in.boot_state == BootState::FlashingApp)
    {
        DUST_LOG_WRN("ecat: bootloader in FlashingApp state, resuming FlashApp");
        session_.IssueCmd(BootCmd::FlashApp);
        return;
    }

    // 仅在有有效新 Release 候选固件时才启动 OTA（不在 app_valid==0 时强行重刷坏/旧固件）
    if (session_.ota_state == OtaState::Idle && NeedOtaUpdate())
    {
        if (boot_in.boot_state == BootState::RxVerified &&
            boot_in.target_size == fw_.bytes.size() && boot_in.target_crc32 == fw_.crc32)
        {
            session_.ota_state = OtaState::Flashing;
            DUST_LOG_INF("ecat: resuming FlashApp from RxVerified");
            session_.IssueCmd(BootCmd::FlashApp);
        }
        else if (boot_in.boot_state == BootState::Receiving &&
                 boot_in.target_size == fw_.bytes.size() && boot_in.target_crc32 == fw_.crc32 &&
                 boot_in.rx_bytes <= fw_.bytes.size())
        {
            session_.ota_state  = OtaState::SendingChunks;
            session_.ota_offset = boot_in.rx_bytes;
            DUST_LOG_INF("ecat: resuming OTA upload from %u / %zu B",
                         static_cast<unsigned>(session_.ota_offset), fw_.bytes.size());
            session_.IssueNextChunk(fw_.bytes.size());
        }
        else
        {
            session_.ota_state     = OtaState::Starting;
            session_.active_ota_ts = NowUnixSec();
            DUST_LOG_INF("ecat: starting OTA update (%zu B, crc32=0x%08x, ts=%llu)",
                         fw_.bytes.size(), static_cast<unsigned>(fw_.crc32),
                         static_cast<unsigned long long>(session_.active_ota_ts));
            session_.IssueCmd(BootCmd::StartUpdate);
        }
        return;
    }

    if (boot_in.app_valid == 1 && !session_.jump_pending)
    {
        DUST_LOG_INF("ecat: bootloader app_valid=1, sending JumpApp");
        session_.jump_pending = true;
        session_.IssueCmd(BootCmd::JumpApp);
    }
    else if (boot_in.app_valid == 0 && !session_.no_app_warned)
    {
        session_.no_app_warned = true;
        DUST_LOG_WRN("ecat: bootloader app_valid=0 (no valid firmware in slot0/slot1), staying in Bootloader");
    }
}

} // namespace thread::ethercat::boot
