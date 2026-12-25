/**
 * @file trd_ethercat.cpp
 * @author qingyu
 * @brief EtherCAT 周期线程 —— 建链、公共头模式识别与故障恢复（APP/Bootloader 收发分置于 ecat_app/ecat_boot）
 * @version 5.0
 * @date 2026-12-18
 *
 * @copyright Copyright (c) 2026
 */

#include <cstring>
#include "Init_entry.hpp"
#include "init/signal_handler.hpp"
#include "log.hpp"
#include "thread.hpp"
#include "pdo_layout.hpp"
#include "drivers/communication/ethercat/ecat.hpp"

namespace thread::ethercat
{

using namespace drivers::ethercat;
using topic::boot_state::CommonTxHeader;
using topic::boot_state::kBootFeedbackMagic;
using topic::boot_state::NodeMode;

static init::Thread thread_ {};

static Config config_ {};                                   // 主站配置：网口 enp3s0，在 thread_init 里填
static Ecat<RawPdo, RawPdo> ecat_ {};

static bool     feedback_invalid_ = false;                  // 上一帧反馈是否校验失败（只用于跳变日志）
static bool     retry_logged_     = false;                  // 断链重建期间只打一次错误日志，避免刷屏
static NodeMode current_mode_     = NodeMode::Unknown;      // 当前识别到的下位机模式

/**
 * @brief 清空当前节点模式并重置 Bootloader / APP 会话状态
 */
static void ResetModeSessions()
{
    current_mode_ = NodeMode::Unknown;
    boot::Reset();
    app::Reset();
}

/**
 * @brief 组一帧 RxPDO 并发送（按当前节点模式分派 Bootloader / APP）
 *
 * @return true=帧已提交
 */
static bool Tx()
{
    if (current_mode_ == NodeMode::Bootloader)
    {
        boot::BuildTx(ecat_.OutputsRef());
    }
    else
    {
        app::BuildTx(ecat_.OutputsRef());
    }

    return ecat_.Send();
}

/**
 * @brief 收一帧 TxPDO，按公共头分发到 Bootloader 或 APP 处理
 *
 * @return true=读成功（业务包无效也算成功，不重建链路）
 */
static bool Rx()
{
    if (ecat_.Read() < 0)
    {
        return false;
    }

    CommonTxHeader common {};
    std::memcpy(&common, &ecat_.InputsRef(), sizeof(common));

    if (common.magic == kBootFeedbackMagic && common.node_mode == NodeMode::Bootloader)
    {
        if (feedback_invalid_)
        {
            DUST_LOG_OK("ecat: feedback valid again magic=0x%08x", static_cast<unsigned>(common.magic));
            feedback_invalid_ = false;
        }
        if (current_mode_ != NodeMode::Bootloader)
        {
            app::Reset();
            current_mode_ = NodeMode::Bootloader;
        }

        boot::HandleRx(ecat_.InputsRef());

        return true;
    }

    if (common.magic == kFeedbackMagic && common.node_mode == NodeMode::App)
    {
        if (feedback_invalid_)
        {
            DUST_LOG_OK("ecat: feedback valid again magic=0x%08x", static_cast<unsigned>(common.magic));
            feedback_invalid_ = false;
        }
        if (current_mode_ != NodeMode::App)
        {
            boot::Reset();
            current_mode_ = NodeMode::App;
        }

        app::HandleRx(ecat_.InputsRef(), ecat_.LastWkc(), ecat_.ExpectedWkc());
        
        return true;
    }

    if (!feedback_invalid_)
    {
        DUST_LOG_WRN("ecat: feedback rejected magic=0x%08x mode=%u", static_cast<unsigned>(common.magic), static_cast<unsigned>(common.node_mode));
    }
    feedback_invalid_ = true;

    return true;  // 业务包错误只丢这一帧
}

/**
 * @brief 任务单拍：发一帧、收一帧
 *
 * @param context 未使用
 * @return Continue=本拍完成；Retry=交给 OnRetry 处置
 */
static init::Thread::TaskResult Task(void* context)
{
    (void)context;

    if (!ecat_.IsReady())
    {
        if (!retry_logged_)
        {
            DUST_LOG_WRN("ecat: task fail: bus not ready");
        }
        return init::Thread::TaskResult::Retry;
    }

    if (!Tx())
    {
        if (!retry_logged_)
        {
            DUST_LOG_WRN("ecat: task fail: send failed");
        }
        return init::Thread::TaskResult::Retry;
    }

    if (!Rx())
    {
        if (!retry_logged_)
        {
            DUST_LOG_WRN("ecat: task fail: read failed");
        }
        return init::Thread::TaskResult::Retry;
    }

    retry_logged_ = false;
    return init::Thread::TaskResult::Continue;
}

/**
 * @brief 链路故障处置：先尝试原地恢复，恢复不了再重建链路
 *
 * 从站退 SAFE-OP 只是输出停了，链路还在，`Recover()` 比拆链重建快得多；
 * 只有链路真断了（如 Bootloader 跳转 APP 引起断链）才 `Close` + `Init`。
 *
 * @param error   框架构造的异常
 * @param thread  出故障的线程，本钩子不使用
 * @param context 未使用
 * @return Restart=重进任务
 */
static RecoveryAction OnRetry(const std::exception& error, init::Thread& thread, void* context)
{
    (void)thread;
    (void)context;

    if (!retry_logged_)
    {
        DUST_LOG_WRN("ecat: task retry: %s", error.what());
    }

    if (ecat_.IsReady() && ecat_.Recover())
    {
        retry_logged_ = false;
        return RecoveryAction::Restart;
    }

    if (!retry_logged_)
    {
        DUST_LOG_WRN("ecat: recover failed, rebuilding link");
    }

    ResetModeSessions();
    ecat_.Close();

    bool ok = false;
    try
    {
        ok = ecat_.Init(config_, retry_logged_);
        if (!ok && !retry_logged_)
        {
            DUST_LOG_ERR("ecat: bring-up failed on %s (suppressing repeated retries)", ecat_.InterfaceName().c_str());
        }
    }
    catch (const std::exception& bring_up_error)
    {
        if (!retry_logged_)
        {
            DUST_LOG_ERR("ecat: bring-up exception: %s", bring_up_error.what());
        }
    }

    if (ok)
    {
        if (retry_logged_)
        {
            DUST_LOG_OK("ecat: link rebuilt on %s", config_.interface_name.c_str());
        }
        retry_logged_ = false;
    }
    else
    {
        retry_logged_ = true;
        std::this_thread::sleep_for(DUST_MSEC(100));
    }

    return RecoveryAction::Restart;
}

/**
 * @brief 建链，没建链成功不放行
 *
 * @return true=全部从站进入 OP
 */
bool thread_init()
{
    config_.interface_name    = "enp3s0";
    config_.sync_mode         = SyncMode::Dc;
    config_.dc_sync0_cycle_ns = 1000000;   // 1 ms
    config_.dc_sync0_shift_ns = 250000;    // 250 µs

    while (!init::SignalStopRequested() && !ecat_.Init(config_))
    {
        DUST_LOG_ERR("ecat: init failed, retry in 1000 ms");
        for (int i = 0; i < 10 && !init::SignalStopRequested(); ++i)
        {
            std::this_thread::sleep_for(DUST_MSEC(100));
        }
    }

    return !init::SignalStopRequested();
}

/**
 * @brief 启动周期线程
 *
 * 总线掉了挂在它上面的所有设备全部失控，只停自己没意义，按 Recover 处置。
 *
 * @return true=启动成功
 */
bool thread_start()
{
    thread_.Start(Task, DUST_MSEC(1), nullptr, "ethercat", ThreadFaultConfig{OnRetry, nullptr, ThreadFaultPolicy::Recover, false});

    return true;
}

/**
 * @brief 通知周期线程停止
 */
void thread_stop()
{
    thread_.RequestStop();
}

/**
 * @brief 上位机退出（Ctrl+C / SIGTERM）前向从站连发安全下线帧：置 node_cmd=2、flags=false、全轴清零并下发云台失能
 */
static void SendShutdownFrames()
{
    PdoOutputs outputs {};
    topic::gimbal::Command gimbal_disable {};
    for (uint8_t i = 0; i < topic::gimbal::kMotorSlots; ++i)
    {
        gimbal_disable.cmd[i] = topic::gimbal::Cmd::Disable;
    }

    outputs.Fill(topic::chassis::Command{}, gimbal_disable, topic::friction::Command{});
    outputs.header.flags    = false;
    outputs.header.node_cmd = 2;

    std::memcpy(&ecat_.OutputsRef(), &outputs, sizeof(outputs));
    for (int i = 0; i < 5; ++i)
    {
        if (!ecat_.Send())
        {
            break;
        }
        (void)ecat_.Read();
        std::this_thread::sleep_for(DUST_MSEC(1));
    }
    DUST_LOG_INF("ecat: host shutdown notified (node_cmd=2, flags=0, all motors zeroed/disabled)");
}

/**
 * @brief 等待周期线程退出后发送下线通知并关闭主站
 */
void thread_join()
{
    thread_.Join();
    if (ecat_.IsReady() && current_mode_ == NodeMode::App)
    {
        SendShutdownFrames();
    }
    ecat_.Close();
}

REGISTER_INIT(thread_init, MidInit, High, "ethercat_init");
REGISTER_THREAD(thread_start, MidThread, thread_stop, thread_join, "ethercat_start");

} // namespace thread::ethercat
