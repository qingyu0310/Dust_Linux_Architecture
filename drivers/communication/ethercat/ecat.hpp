/**
 * @file ecat.hpp
 * @author qingyu
 * @brief EtherCAT 主站驱动 —— 建链、过程数据收发
 * @version 3.3
 * @date 2026-11-25
 *
 * @copyright Copyright (c) 2026
 *
 */

#pragma once

#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <string>
#include <thread>
#include <vector>

#include <ifaddrs.h>
#include <net/if.h>
#include <unistd.h>

#include "shell/log/log.hpp"
#include "soem/soem.h"

namespace drivers::ethercat
{

/**
 * @brief 从站信息
 */
struct SlaveInfo
{
    uint16_t    index;              // 从站序号（1 起）
    uint16_t    configadr;          // 配置站地址
    std::string name;               // 从站名（SII 读出）
    uint16_t    al_state;           // AL 状态
    uint16_t    al_status;          // AL 状态码
    uint32_t    output_bytes;       // RxPDO 字节数（主→从）
    uint32_t    input_bytes;        // TxPDO 字节数（从→主）
    uint32_t    output_offset;      // RxPDO 在 IOmap 的偏移
    uint32_t    input_offset;       // TxPDO 在 IOmap 的偏移
};

/**
 * @brief 同步模式
 */
enum class SyncMode : uint32_t
{
    FreeRun,    // 主站发多快从站处理多快
    SmSync,     // SM2 写事件触发从站输出处理
    Dc,         // 分布式时钟，按 DC 周期对齐
};

/**
 * @brief 主站配置
 */
struct Config
{
    std::string interface_name    = "";                // 网口名；留空=自动选第一个有载波的网口
    SyncMode    sync_mode         = SyncMode::SmSync;  // 同步模式
    uint32_t    rx_timeout_us     = 2000;              // 单次接收超时（µs）
    uint32_t    dc_sync0_cycle_ns = 1000000;           // DC SYNC0 周期（ns，默认 1 ms）
    int32_t     dc_sync0_shift_ns = 250000;            // DC SYNC0 相位偏移（ns，默认 250 µs）
};

/**
 * @brief EtherCAT 主站驱动
 *
 * 单实例、单网口。Init 建链后由上层线程每拍 Send / Read。
 * Out / In 是主从约定的过程数据结构，由使用方定义。
 * 所有调用必须来自同一线程，SOEM 的 ecx_context 不可重入。
 *
 * @tparam Out 输出过程数据类型（RxPDO，主→从）
 * @tparam In  输入过程数据类型（TxPDO，从→主）
 */
template <typename Out, typename In>
class Ecat final
{
public:
    Ecat() = default;
    ~Ecat() { Close(); }

    Ecat(const Ecat&)            = delete;
    Ecat& operator=(const Ecat&) = delete;

    /**
     * @brief 建链：打开网口、枚举从站、映射 PDO、全部进入 OP
     *
     * @param cfg   主站配置
     * @param quiet true=静默重试（仅在从站断链重连期间抑制刷屏日志）
     * @return true=全部从站进入 OP
     */
    bool Init(const Config& cfg, bool quiet = false)
    {
        Close();

        config_ = cfg;

        return Open(quiet) && Discover(quiet) && (Enumerate() > 0) && ConfigureSlaves() && ConfigurePdo() && ConfigureDc() && RequestOperational();
    }

    Out&       OutputsRef() { return outputs_; }          // 待发送的输出镜像
    const In&  InputsRef() const { return inputs_; }      // 已收到的输入镜像

    /**
     * @brief 把输出镜像写进 IOmap，并用逻辑地址发一帧过程数据
     *
     * @return true=帧已提交
     */
    bool Send()
    {
        if (!pdo_.configured || link_.context == nullptr || slaves_.empty())
        {
            DUST_LOG_ERR("ecat: Send before Init");
            return false;
        }

        const SlaveInfo& info = slaves_[0];

        if (info.output_bytes < sizeof(Out))
        {
            DUST_LOG_ERR("ecat: slave 1 output %u B < struct %u B", static_cast<unsigned>(info.output_bytes), static_cast<unsigned>(sizeof(Out)));
            return false;
        }
        if ((static_cast<size_t>(info.output_offset) + sizeof(Out)) > link_.io_map.size())
        {
            DUST_LOG_ERR("ecat: slave 1 output offset %u + %u B out of io_map %u", static_cast<unsigned>(info.output_offset), static_cast<unsigned>(sizeof(Out)), static_cast<unsigned>(link_.io_map.size()));
            return false;
        }

        std::memcpy(link_.io_map.data() + info.output_offset, &outputs_, sizeof(Out));

        auto* ctx = static_cast<ecx_contextt*>(link_.context);

        // 发送间隔先算再更新：抓到的是「这一拍距上一拍」的停顿，超阈值立刻报
        const auto     now = std::chrono::steady_clock::now();
        const uint64_t gap_us = static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::microseconds>(now - stats_.last_send).count());
		
        if (stats_.last_send != std::chrono::steady_clock::time_point {} && gap_us > kSendGapWarnUs)
        {
            DUST_LOG_ERR("master gap: time=%s gap_us=%llu last_wkc=%u", NowText().c_str(), static_cast<unsigned long long>(gap_us), static_cast<unsigned>(stats_.last_wkc));
        }

        stats_.last_send_gap_us = stats_.last_send == std::chrono::steady_clock::time_point {} ? 0 : gap_us;
        if (stats_.last_send_gap_us > stats_.max_send_gap_us)
        {
            stats_.max_send_gap_us = stats_.last_send_gap_us;
        }

        const int sent = ecx_send_processdata(ctx);
        if (sent <= 0)
        {
            DUST_LOG_ERR("ecat: time=%s send_result=%d last_wkc=%u", NowText().c_str(), sent, static_cast<unsigned>(stats_.last_wkc));
            return false;
        }

        stats_.last_send = now;

        return true;
    }

    /**
     * @brief 收一帧过程数据，校验 WKC 后把 IOmap 回填到输入镜像
     *
     * @return 收到的字节数；失败返回 -1
     */
    int Read()
    {
        if (!pdo_.configured || link_.context == nullptr || slaves_.empty())
        {
            DUST_LOG_ERR("ecat: Read before Init");
            return -1;
        }

        const SlaveInfo& info = slaves_[0];

        if (info.input_bytes < sizeof(In))
        {
            DUST_LOG_ERR("ecat: slave 1 input %u B < struct %u B", static_cast<unsigned>(info.input_bytes), static_cast<unsigned>(sizeof(In)));
            return -1;
        }
        if ((static_cast<size_t>(info.input_offset) + sizeof(In)) > link_.io_map.size())
        {
            DUST_LOG_ERR("ecat: slave 1 input offset %u + %u B out of io_map %u", static_cast<unsigned>(info.input_offset), static_cast<unsigned>(sizeof(In)), static_cast<unsigned>(link_.io_map.size()));
            return -1;
        }

        auto* ctx = static_cast<ecx_contextt*>(link_.context);

        const int wkc = ecx_receive_processdata(ctx, static_cast<int>(config_.rx_timeout_us));

        stats_.last_wkc = (wkc > 0) ? static_cast<uint32_t>(wkc) : 0U;

        const bool wkc_ok = (wkc > 0) && (static_cast<uint32_t>(wkc) >= pdo_.expected_wkc);

        // 周期监测 AL 状态：WKC 掉时立刻读，平时每 kStatusPollMs 读一次。
        // 只看 WKC 不够——从站退 SAFE-OP 后输出已停，但输入方向仍在计数。
        bool state_ok = !stats_.faulted;
        const bool poll_due = ElapsedMs(stats_.last_poll) >= kStatusPollMs;
        if (!wkc_ok || poll_due)
        {
            stats_.last_poll = std::chrono::steady_clock::now();

            uint16_t status = 0;
            uint16_t code   = 0;
            if (ReadAlStatus(1, status, code))
            {
                const bool     in_op         = (status & 0x000F) == EC_STATE_OPERATIONAL;
                const bool     error         = (status & kAlStatusErrorBit) != 0;
                const bool     bad           = !wkc_ok || !in_op || error;
                state_ok = in_op && !error;

                // 只在「进入故障」那一刻打一次完整判定，不每拍刷屏；恢复时再打一次
                if (bad && !stats_.faulted)
				{
                    stats_.faulted = true;

                    DUST_LOG_ERR("ecat: FAULT time=%s recv_wkc=%d expected=%u al_status=0x%04x al_code=0x%04x send_gap_us=%llu max_send_gap_us=%llu",
                                 NowText().c_str(),
                                 wkc,
                                 static_cast<unsigned>(pdo_.expected_wkc),
                                 static_cast<unsigned>(status),
                                 static_cast<unsigned>(code),
                                 static_cast<unsigned long long>(stats_.last_send_gap_us),
                                 static_cast<unsigned long long>(stats_.max_send_gap_us));
                }
                else if (!bad && stats_.faulted)
                {
                    stats_.faulted = false;
                    DUST_LOG_OK("ecat: RECOVERED time=%s recv_wkc=%d al_status=0x%04x al_code=0x%04x",
                                NowText().c_str(),
                                wkc,
                                static_cast<unsigned>(status),
                                static_cast<unsigned>(code));
                }
            }
            else
            {
                state_ok = false;
                stats_.faulted = true;
                // 读不到就不能显示上次缓存的 OP 值，直接报读取失败
                DUST_LOG_ERR("ecat: time=%s read AL status failed", NowText().c_str());
            }
        }

        if (!wkc_ok || !state_ok)
        {
            return -1;
        }

        std::memcpy(&inputs_, link_.io_map.data() + info.input_offset, sizeof(In));

        DUST_LOG_DBG("ecat", "wkc=%d expected=%u", wkc, static_cast<unsigned>(pdo_.expected_wkc));

        return static_cast<int>(sizeof(In));
    }

    /**
     * @brief 从 SAFE-OP 错误态恢复：确认错误 → 请求 OP → 核对实际状态
     *
     * 只写 AL Control 不代表已进 OP，必须读回真实 AL Status。
     *
     * @return true=从站实际回到 OP
     */
    bool Recover()
    {
        if (!pdo_.configured || link_.context == nullptr || slaves_.empty())
        {
            DUST_LOG_ERR("ecat: Recover before Init");
            return false;
        }

        uint16_t status = 0;
        uint16_t code   = 0;
        if (!ReadAlStatus(1, status, code))
        {
            DUST_LOG_ERR("ecat: time=%s recover read AL status failed", NowText().c_str());
            return false;
        }

        DUST_LOG_WRN("ecat: time=%s recover begin al_status=0x%04x al_code=0x%04x",
                     NowText().c_str(),
                     static_cast<unsigned>(status),
                     static_cast<unsigned>(code));

        // 错误位在就先确认：AL Control 写 SAFE-OP + 错误确认位（0x10）
        if ((status & kAlStatusErrorBit) != 0)
        {
            auto* ctx = static_cast<ecx_contextt*>(link_.context);
            const uint16_t configadr  = ctx->slavelist[1].configadr;
            const uint16_t ack        = static_cast<uint16_t>(EC_STATE_SAFE_OP | kAlStatusErrorBit);

            const int wkc = ecx_FPWRw(&ctx->port, configadr, ECT_REG_ALCTL, htoes(ack), EC_TIMEOUTRET3);
            DUST_LOG_INF("ecat: time=%s recover ack=0x%04x wkc=%d", NowText().c_str(), static_cast<unsigned>(ack), wkc);
        }

        DUST_LOG_INF("ecat: time=%s recover request OP", NowText().c_str());

        // 保持周期过程数据交换，再请求 OP
        if (!RequestState(1, EC_STATE_OPERATIONAL))
        {
            DUST_LOG_ERR("ecat: time=%s recover failed to reach OP", NowText().c_str());
            return false;
        }

        if (!ReadAlStatus(1, status, code))
        {
            DUST_LOG_ERR("ecat: time=%s recover read back AL status failed", NowText().c_str());
            return false;
        }

        const bool in_op = (status & 0x000F) == EC_STATE_OPERATIONAL;
        const bool error = (status & kAlStatusErrorBit) != 0;

        if (!in_op || error)
        {
            DUST_LOG_ERR("ecat: time=%s recover failed: al_status=0x%04x al_code=0x%04x",
                         NowText().c_str(),
                         static_cast<unsigned>(status),
                         static_cast<unsigned>(code));
            return false;
        }

        DUST_LOG_OK("ecat: time=%s recover success al_status=0x%04x al_code=0x%04x",
                    NowText().c_str(),
                    static_cast<unsigned>(status),
                    static_cast<unsigned>(code));

        return true;
    }

    /**
     * @brief 关闭总线并释放 context；可重复调用
     */
    void Close() noexcept
    {
        if (link_.context != nullptr)
        {
            auto* ctx = static_cast<ecx_contextt*>(link_.context);
            if (link_.opened)
            {
                ecx_close(ctx);
            }
            delete ctx;
        }

        link_   = {};
        slaves_ = {};
        pdo_    = {};
        stats_  = {};
    }

    uint16_t SlaveCount() const { return static_cast<uint16_t>(slaves_.size()); }  // 从站数量

    /**
     * @brief 取从站信息
     *
     * @param index 从站序号（1 起）
     * @return 从站信息；越界返回空项
     */
    const SlaveInfo& Slave(uint16_t index) const
    {
        static const SlaveInfo kEmpty {};

        if (index == 0 || index > slaves_.size())
        {
            return kEmpty;
        }

        return slaves_[index - 1];
    }

    const Config&      GetConfig() 	   const { return config_; }                    // 主站配置
    const std::string& InterfaceName() const { return config_.interface_name; }  	// 实际使用的网口
    uint32_t           ExpectedWkc()   const { return pdo_.expected_wkc; }         	// 期望工作计数器
    uint32_t           LastWkc() 	   const { return stats_.last_wkc;    }          // 最近一次收到的 WKC

    /**
     * @brief 链路是否可用：PDO 已映射且从站实际仍在 OP
     *
     * 只看 configured 会把「已退 SAFE-OP」误判成可用。
     */
    bool IsReady() const
    {
        return pdo_.configured && !slaves_.empty() && (slaves_[0].al_state & (0x000F | kAlStatusErrorBit)) == EC_STATE_OPERATIONAL;
    }

private:
    struct Link
    {
        void*                context = nullptr;     // SOEM ecx_contextt
        std::vector<uint8_t> io_map;                // 过程数据映射缓冲
        bool                 opened = false;        // 网口已打开
        bool                 discovered = false;    // 从站已扫描
    };

    struct Pdo
    {
        uint32_t expected_wkc = 0;                  // 期望工作计数器
        bool     configured = false;                // PDO 已映射
    };

    struct Stats
    {
        uint32_t last_wkc = 0;                              // 最近一次收到的 WKC
        std::chrono::steady_clock::time_point last_send {}; // 最近一次成功发送的时刻
        std::chrono::steady_clock::time_point last_poll {}; // 最近一次读 AL 状态的时刻
        uint64_t last_send_gap_us = 0;
        uint64_t max_send_gap_us = 0;
        bool     faulted  = false;                          // 当前是否处于故障态（用于只报一次）
    };

    static constexpr uint32_t kIoMapBytes          = 4096;   	// IOmap 缓冲上限（字节）
    static constexpr uint32_t kStateCheckUs        = 1000;   	// 单次状态查询超时（µs）
    static constexpr uint32_t kWriteRetryYieldMs   = 1;      	// 写请求失败后的重试间隔（ms）
    static constexpr uint32_t kStateWriteTimeoutMs = 1000; 	 	// 状态请求写入/到达的总超时（ms）
    static constexpr uint32_t kStatusPollMs        = 100;    	// 周期读 AL 状态间隔（ms）
    static constexpr uint32_t kSendGapWarnUs       = 20000;  	// 发送间隔告警阈值（µs）
    static constexpr uint16_t kAlStatusErrorBit    = 0x0010; 	// AL Status 的错误位

	Config                 config_  {};             // 主站配置
    Link                   link_    {};             // 连接与上下文
    std::vector<SlaveInfo> slaves_  {};             // 从站信息
    Pdo                    pdo_ 	{};             // 过程数据
    Stats                  stats_   {};             // 运行统计
    Out                    outputs_ {};             // 输出过程数据镜像
    In                     inputs_  {};             // 输入过程数据镜像

    /**
     * @brief 打开网口并建立 SOEM context
     *
     * @return true=网口已打开
     */
    bool Open(bool quiet = false)
    {
        if (config_.interface_name.empty())
        {
            config_.interface_name = FindCarrierInterface();
            if (config_.interface_name.empty())
            {
                DUST_LOG_ERR("ecat: no network interface with carrier");
                return false;
            }
        }

        auto* ctx = new ecx_contextt{};
        link_.context = ctx;

        if (!ecx_init(ctx, config_.interface_name.c_str()))
        {
            DUST_LOG_ERR("ecat: ecx_init failed on %s", config_.interface_name.c_str());
            delete ctx;
            link_.context = nullptr;
            return false;
        }

        link_.opened = true;

        if (!quiet)
        {
            DUST_LOG_INF("ecat: interface %s opened, sync_mode=%s rx_timeout=%u us", config_.interface_name.c_str(), SyncModeName(config_.sync_mode), static_cast<unsigned>(config_.rx_timeout_us));
        }

        return true;
    }

    /**
     * @brief 自动递增扫描从站并分配配置站地址
     *
     * @param quiet true=静默抑制重复探测日志
     * @return true=至少一个从站
     */
    bool Discover(bool quiet = false)
    {
        auto* ctx = static_cast<ecx_contextt*>(link_.context);

        // 临时诊断：BRD 读 TYPE 与 AL 状态，WKC=0 说明从站不响应寄存器读
        uint16_t reg_type   = 0;
        uint16_t reg_alstat = 0;
        const int type_wkc   = ecx_BRD(&ctx->port, 0, ECT_REG_TYPE,   sizeof(reg_type),   &reg_type,   EC_TIMEOUTRET3);
        const int alstat_wkc = ecx_BRD(&ctx->port, 0, ECT_REG_ALSTAT, sizeof(reg_alstat), &reg_alstat, EC_TIMEOUTRET3);

        if (!quiet)
        {
            DUST_LOG_INF("ecat: probe BRD type wkc=%d value=0x%04x, alstat wkc=%d value=0x%04x",
                         type_wkc, static_cast<unsigned>(etohs(reg_type)),
                         alstat_wkc, static_cast<unsigned>(etohs(reg_alstat)));
        }

        const int found = ecx_config_init(ctx);

        if (!quiet)
        {
            DUST_LOG_INF("ecat: ecx_config_init returned %d, slavecount=%d", found, ctx->slavecount);
        }

        if (found <= 0)
        {
            if (!quiet)
            {
                DUST_LOG_ERR("ecat: ecx_config_init found %d slaves", found);
            }
            return false;
        }

        link_.discovered = true;

        DUST_LOG_INF("ecat: discovered %d slaves", found);

        return true;
    }

    /**
     * @brief 枚举从站并填 SlaveInfo
     *
     * @return 枚举到的从站数量
     */
    uint16_t Enumerate()
    {
        auto* ctx = static_cast<ecx_contextt*>(link_.context);

        (void)ecx_readstate(ctx);

        slaves_.clear();
        slaves_.reserve(ctx->slavecount);

        for (uint16_t i = 1; i <= ctx->slavecount; ++i)
        {
            auto& slave = ctx->slavelist[i];

            SlaveInfo info {};
            info.index        = i;
            info.configadr    = slave.configadr;
            info.name         = slave.name;
            info.al_state     = slave.state;
            info.al_status    = slave.ALstatuscode;
            info.output_bytes = slave.Obytes;
            info.input_bytes  = slave.Ibytes;

            slaves_.push_back(info);

            DUST_LOG_INF("ecat: slave %u name=%s configadr=0x%04x state=0x%02x alstatus=0x%04x out=%u B in=%u B",
                         static_cast<unsigned>(i),
                         info.name.c_str(),
                         static_cast<unsigned>(info.configadr),
                         static_cast<unsigned>(info.al_state),
                         static_cast<unsigned>(info.al_status),
                         static_cast<unsigned>(info.output_bytes),
                         static_cast<unsigned>(info.input_bytes));
        }

        return SlaveCount();
    }

    /**
     * @brief 读回 mailbox 与过程数据 SM 配置
     *
     * @return true=mailbox SM 已启用
     */
    bool ConfigureSlaves()
    {
        auto* ctx    = static_cast<ecx_contextt*>(link_.context);
        bool  all_ok = true;

        for (uint16_t i = 1; i <= SlaveCount(); ++i)
        {
            const uint16_t configadr = ctx->slavelist[i].configadr;

            ec_smt    sm[4] = {};
            const int wkc   = ecx_FPRD(&ctx->port, configadr, ECT_REG_SM0, sizeof(sm), sm, EC_TIMEOUTRET3);

            const uint16_t sm0 = etohs(sm[0].SMlength);
            const uint16_t sm1 = etohs(sm[1].SMlength);
            const uint16_t sm2 = etohs(sm[2].SMlength);
            const uint16_t sm3 = etohs(sm[3].SMlength);

            DUST_LOG_INF("ecat: slave %u SM read wkc=%d SM0=%u SM1=%u SM2=%u SM3=%u",
                         static_cast<unsigned>(i),
                         wkc,
                         static_cast<unsigned>(sm0),
                         static_cast<unsigned>(sm1),
                         static_cast<unsigned>(sm2),
                         static_cast<unsigned>(sm3));

            if (wkc <= 0)
            {
                DUST_LOG_ERR("ecat: slave %u SM read failed, wkc=%d", static_cast<unsigned>(i), wkc);
                all_ok = false;
                continue;
            }
            if (sm0 == 0 || sm1 == 0)
            {
                DUST_LOG_ERR("ecat: slave %u mailbox SM not enabled, SM0=%u SM1=%u",
                             static_cast<unsigned>(i),
                             static_cast<unsigned>(sm0),
                             static_cast<unsigned>(sm1));
                all_ok = false;
            }
        }

        return all_ok;
    }

    /**
     * @brief 映射 IOmap、写 SM2/SM3、计算期望 WKC
     *
     * @return true=映射成功
     */
    bool ConfigurePdo()
    {
        auto* ctx = static_cast<ecx_contextt*>(link_.context);

        link_.io_map.assign(kIoMapBytes, 0);

        const int mapped = ecx_config_map_group(ctx, link_.io_map.data(), 0);
        DUST_LOG_INF("ecat: ecx_config_map_group mapped %d bytes (io_map %u bytes)", mapped, static_cast<unsigned>(link_.io_map.size()));

        if (mapped <= 0)
        {
            DUST_LOG_ERR("ecat: ecx_config_map_group failed, mapped=%d", mapped);
            return false;
        }
        if (static_cast<uint32_t>(mapped) > link_.io_map.size())
        {
            DUST_LOG_ERR("ecat: IOmap too small, mapped %d > buffer %u",
                         mapped, static_cast<unsigned>(link_.io_map.size()));
            return false;
        }

        // 临时诊断：CoE 标记与在线 PDO 映射（config_map 之后，从站已在 PREOP）
        if (ctx->slavecount >= 1)
        {
            const auto& probe = ctx->slavelist[1];

            DUST_LOG_INF("ecat: slave 1 mbx_l=%u mbx_rl=%u mbx_wo=0x%04x mbx_ro=0x%04x mbx_proto=0x%04x CoE=%s",
                         static_cast<unsigned>(probe.mbx_l), static_cast<unsigned>(probe.mbx_rl),
                         static_cast<unsigned>(probe.mbx_wo), static_cast<unsigned>(probe.mbx_ro),
                         static_cast<unsigned>(probe.mbx_proto),
                         (probe.mbx_proto & ECT_MBXPROT_COE) != 0 ? "yes" : "no");

            uint32_t   pdo_out  = 0;
            uint32_t   pdo_in   = 0;
            const int  pdo_ret  = ecx_readPDOmap(ctx, 1, &pdo_out, &pdo_in);

            DUST_LOG_INF("ecat: readPDOmap ret=%d out=%u B in=%u B",
                         pdo_ret, static_cast<unsigned>(pdo_out / 8U), static_cast<unsigned>(pdo_in / 8U));
        }

        for (uint16_t i = 1; i <= SlaveCount(); ++i)
        {
            auto&      slave = ctx->slavelist[i];
            SlaveInfo& info  = slaves_[i - 1];

            if (slave.Obytes > 0)
            {
                slave.SM[2].SMlength = htoes(static_cast<uint16_t>(slave.Obytes));
                const int wkc = ecx_FPWR(&ctx->port, slave.configadr, ECT_REG_SM2, sizeof(ec_smt), &slave.SM[2], EC_TIMEOUTRET3);
                DUST_LOG_INF("ecat: slave %u SM2 rewrite to %u B, wkc=%d", static_cast<unsigned>(i), static_cast<unsigned>(slave.Obytes), wkc);
            }
            if (slave.Ibytes > 0)
            {
                slave.SM[3].SMlength = htoes(static_cast<uint16_t>(slave.Ibytes));
                const int wkc = ecx_FPWR(&ctx->port, slave.configadr, ECT_REG_SM3, sizeof(ec_smt), &slave.SM[3], EC_TIMEOUTRET3);
                DUST_LOG_INF("ecat: slave %u SM3 rewrite to %u B, wkc=%d", static_cast<unsigned>(i), static_cast<unsigned>(slave.Ibytes), wkc);
            }

            info.output_bytes  = slave.Obytes;
            info.input_bytes   = slave.Ibytes;
            info.output_offset = (slave.outputs != nullptr) ? static_cast<uint32_t>(slave.outputs - link_.io_map.data()) : 0U;
            info.input_offset  = (slave.inputs != nullptr) ? static_cast<uint32_t>(slave.inputs - link_.io_map.data()) : 0U;

            DUST_LOG_INF("ecat: slave %u io_map offset out=%u in=%u", static_cast<unsigned>(i), static_cast<unsigned>(info.output_offset), static_cast<unsigned>(info.input_offset));
        }

        // 期望 WKC 取自 SOEM 按组算好的值：输出读写各计 1、输入计 1
        pdo_.expected_wkc = static_cast<uint32_t>(ctx->grouplist[0].outputsWKC) * 2U + static_cast<uint32_t>(ctx->grouplist[0].inputsWKC);

        pdo_.configured = true;

        DUST_LOG_INF("ecat: expected WKC=%u (outWKC=%u inWKC=%u)", static_cast<unsigned>(pdo_.expected_wkc), static_cast<unsigned>(ctx->grouplist[0].outputsWKC), static_cast<unsigned>(ctx->grouplist[0].inputsWKC));

        return true;
    }

    /**
     * @brief 按同步模式配置分布式时钟
     *
     * @return true=配置成功（非 Dc 模式直接成功）
     */
    bool ConfigureDc()
    {
        if (config_.sync_mode != SyncMode::Dc)
        {
            DUST_LOG_INF("ecat: sync mode %s, DC disabled", SyncModeName(config_.sync_mode));
            return true;
        }

        auto* ctx = static_cast<ecx_contextt*>(link_.context);
        const int ret = ecx_configdc(ctx);

        if (ret <= 0)
        {
            DUST_LOG_ERR("ecat: ecx_configdc returned %d", ret);
            return false;
        }

        for (int index = 1; index <= ctx->slavecount; ++index)
        {
            const auto& sl = ctx->slavelist[index];
            ecx_dcsync0(ctx, static_cast<uint16>(index), TRUE, config_.dc_sync0_cycle_ns, config_.dc_sync0_shift_ns);

            uint8_t  sync_act = 0;
            uint32_t cycle0   = 0;
            const int w1 = ecx_FPRD(&ctx->port, sl.configadr, ECT_REG_DCSYNCACT, sizeof(sync_act), &sync_act, EC_TIMEOUTRET3);
            const int w2 = ecx_FPRD(&ctx->port, sl.configadr, ECT_REG_DCCYCLE0, sizeof(cycle0), &cycle0, EC_TIMEOUTRET3);
            DUST_LOG_INF("ecat: slave %d DC hasdc=%u DCactive=%u syncact=0x%02x(wkc=%d) cycle0=%u ns(wkc=%d)",
                         index,
                         static_cast<unsigned>(sl.hasdc),
                         static_cast<unsigned>(sl.DCactive),
                         static_cast<unsigned>(sync_act), w1,
                         static_cast<unsigned>(etohl(cycle0)), w2);
        }

        DUST_LOG_INF("ecat: DC SYNC0 configured (slaves=%d, cycle=%u ns, shift=%d ns)",
                     ctx->slavecount,
                     static_cast<unsigned>(config_.dc_sync0_cycle_ns),
                     static_cast<int>(config_.dc_sync0_shift_ns));

        return true;
    }

    /**
     * @brief 请求单个从站的目标状态
     *
     * 请求必须真正写进去才算发起：写返回 <=0 时立即重写，绝不用超时空等。
     *
     * @param index 从站序号（1 起）
     * @param state 目标 AL 状态
     * @return true=状态已到达
     */
    bool RequestState(uint16_t index, uint16_t state)
    {
        auto*          ctx     = static_cast<ecx_contextt*>(link_.context);
        const uint16_t configadr = ctx->slavelist[index].configadr;
        const auto     begin = std::chrono::steady_clock::now();

        while (true)
        {
            ctx->slavelist[index].state = state;
            const int write_wkc         = ecx_writestate(ctx, index);

            uint16_t  alctl    = 0;
            const int read_wkc = ecx_FPRD(&ctx->port, configadr, ECT_REG_ALCTL, sizeof(alctl), &alctl, EC_TIMEOUTRET3);

            DUST_LOG_DBG("ecat", "ALCTL write slave=%u state=0x%02x wkc=%d readback wkc=%d value=0x%04x",
                         static_cast<unsigned>(index),
                         static_cast<unsigned>(state),
                         write_wkc,
                         read_wkc,
                         static_cast<unsigned>(etohs(alctl)));

            if (write_wkc > 0)
            {
                DUST_LOG_INF("ecat: slave %u request state 0x%02x, readback=0x%04x", static_cast<unsigned>(index), static_cast<unsigned>(state), static_cast<unsigned>(etohs(alctl)));
                break;
            }

            DUST_LOG_WRN("ecat: slave %u ALCTL write wkc=%d, rewriting", static_cast<unsigned>(index), write_wkc);

            const uint32_t elapsed_ms = ElapsedMs(begin);
            if (elapsed_ms >= kStateWriteTimeoutMs)
            {
                DUST_LOG_ERR("ecat: slave %u state request never accepted, %u ms", static_cast<unsigned>(index), static_cast<unsigned>(elapsed_ms));
                return false;
            }

            std::this_thread::sleep_for(std::chrono::milliseconds(kWriteRetryYieldMs));
        }

        // 切 OP 期间必须持续交换过程数据：从站要收到首帧输出才放行 SAFE-OP → OP
        while (true)
        {
            const int sent = ecx_send_processdata(ctx);
            const int wkc  = ecx_receive_processdata(ctx, static_cast<int>(config_.rx_timeout_us));

            const uint16_t current = ecx_statecheck(ctx, index, state, static_cast<int>(kStateCheckUs));

            DUST_LOG_DBG("ecat", "wait state slave=%u sent=%d wkc=%d expected=%u state=0x%02x alstatus=0x%04x",
                         static_cast<unsigned>(index),
                         sent,
                         wkc,
                         static_cast<unsigned>(pdo_.expected_wkc),
                         static_cast<unsigned>(current),
                         static_cast<unsigned>(ctx->slavelist[index].ALstatuscode));

            if (current == state)
            {
                slaves_[index - 1].al_state  = current;
                slaves_[index - 1].al_status = ctx->slavelist[index].ALstatuscode;
                DUST_LOG_OK("ecat: slave %u reached state 0x%02x", static_cast<unsigned>(index), static_cast<unsigned>(state));
                return true;
            }

            const uint32_t elapsed_ms = ElapsedMs(begin);
            if (elapsed_ms >= kStateWriteTimeoutMs)
            {
                DUST_LOG_ERR("ecat: slave %u state 0x%02x not reached in %u ms, state=0x%02x alstatus=0x%04x sent=%d wkc=%d",
                             static_cast<unsigned>(index),
                             static_cast<unsigned>(state),
                             static_cast<unsigned>(elapsed_ms),
                             static_cast<unsigned>(current),
                             static_cast<unsigned>(ctx->slavelist[index].ALstatuscode),
                             sent,
                             wkc);
                return false;
            }
        }
    }

    /**
     * @brief 全部从站进入 OP
     *
     * @return true=全部到达 OP
     */
    bool RequestOperational()
    {
        const auto begin = std::chrono::steady_clock::now();

        for (uint16_t i = 1; i <= SlaveCount(); ++i)
        {
            if (!RequestState(i, EC_STATE_OPERATIONAL))
            {
                DUST_LOG_ERR("ecat: slave %u failed to enter OP", static_cast<unsigned>(i));
                return false;
            }
        }

        DUST_LOG_OK("ecat: all %u slaves in OP in %u ms", static_cast<unsigned>(SlaveCount()), static_cast<unsigned>(ElapsedMs(begin)));

        return true;
    }

    /**
     * @brief 同步模式转字符串
     *
     * @param mode 同步模式
     * @return 模式名
     */
    static const char* SyncModeName(SyncMode mode)
    {
        switch (mode)
        {
            case SyncMode::FreeRun:
                return "freerun";
            case SyncMode::SmSync:
                return "smsync";
            case SyncMode::Dc:
                return "dc";
        }

        return "unknown";
    }

    /**
     * @brief 从起点到现在的毫秒数
     *
     * @param begin 起点
     * @return 毫秒数
     */
    static uint32_t ElapsedMs(const std::chrono::steady_clock::time_point& begin)
    {
        return static_cast<uint32_t>(std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - begin).count());
    }

    /**
     * @brief 当前墙上时间，格式 HH:MM:SS.mmm
     *
     * 日志要能和多机/抓包时间对上，所以用系统时间而不是单调时钟。
     *
     * @return 时间字符串
     */
    static std::string NowText()
    {
        using namespace std::chrono;

        const auto      now     = system_clock::now();
        const auto      whole_s = time_point_cast<seconds>(now);
        const auto      millis  = duration_cast<milliseconds>(now - whole_s).count();
        const std::time_t raw   = system_clock::to_time_t(now);

        std::tm local {};
        localtime_r(&raw, &local);

        char buffer[16] = {};
        std::snprintf(buffer, sizeof(buffer), "%02d:%02d:%02d.%03d", local.tm_hour, local.tm_min, local.tm_sec, static_cast<int>(millis));

        return buffer;
    }

    /**
     * @brief 从 ESC 读完整 AL Status（0x0130）与 AL Status Code（0x0134）
     *
     * 0x0130 是状态 0x0F 加错误位 0x10，软件缓存里的 state 不含错误位。
     *
     * @param index 从站序号（1 起）
     * @param status 输出：完整 AL Status
     * @param code 输出：AL Status Code
     * @return true=读取成功
     */
    bool ReadAlStatus(uint16_t index, uint16_t& status, uint16_t& code)
    {
        auto*                    ctx       = static_cast<ecx_contextt*>(link_.context);
        const uint16_t           configadr = ctx->slavelist[index].configadr;
        uint16_t                 raw_status = 0;
        uint16_t                 raw_code   = 0;

        if (ecx_FPRD(&ctx->port, configadr, ECT_REG_ALSTAT, sizeof(raw_status), &raw_status, EC_TIMEOUTRET3) <= 0 ||
            ecx_FPRD(&ctx->port, configadr, ECT_REG_ALSTATCODE, sizeof(raw_code), &raw_code, EC_TIMEOUTRET3) <= 0)
        {
            return false;
        }

        status = etohs(raw_status);
        code   = etohs(raw_code);

        slaves_[index - 1].al_state  = status;
        slaves_[index - 1].al_status = code;

        return true;
    }

    /**
     * @brief 找第一个有载波、非回环、非无线的网口
     *
     * 载波由内核 SIOCGIFFLAGS 的 IFF_RUNNING 位反映，网线没插的口不会置位。
     *
     * @return 网口名；找不到返回空串
     */
    static std::string FindCarrierInterface()
    {
        struct ifaddrs* head = nullptr;
        if (getifaddrs(&head) != 0)
        {
            return {};
        }

        std::string found;
        for (auto* item = head; item != nullptr; item = item->ifa_next)
        {
            if (item->ifa_name == nullptr)
            {
                continue;
            }

            const unsigned int flags = item->ifa_flags;
            if ((flags & IFF_LOOPBACK) != 0 || (flags & IFF_RUNNING) == 0)
            {
                continue;
            }
            if (std::string(item->ifa_name).rfind("wl", 0) == 0)
            {
                continue;   // 无线口不接 EtherCAT
            }

            found = item->ifa_name;
            break;
        }

        freeifaddrs(head);

        return found;
    }
};

} // namespace drivers::ethercat
