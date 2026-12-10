/**
 * @file trd_gimbal.cpp
 * @author qingyu
 * @brief 云台线程 —— 达妙电机控制骨架（反馈读取与力矩下发待实现）
 * @version 0.14
 * @date 2026-12-09
 *
 * @copyright Copyright (c) 2026
 *
 * 控制律在上位机：yaw 协同、pitch 目标平滑与重力补偿都在这里算，
 * 从站只负责按槽位把力矩经 CAN 发给四颗达妙电机。
 */

#include "Init_entry.hpp"
#include "log.hpp"
#include "thread.hpp"
#include "trd_gimbal.hpp"
#include "algorithm/controller/pid/pid.hpp"
#include "topic/gimbal/gimbal.hpp"
#include "var.hpp"
#include <chrono>
#include <mutex>
#include <thread>

namespace thread::gimbal
{

using namespace alg::pid;
using namespace topic;
using namespace topic::gimbal;
using namespace topic::ecat_rx_pdo;

static init::Thread thread_ {};
static Pid pid_[kMotorCount] {};   // 各槽位置环

static Subscriber<Feedback> sub_ {feedback_channel_};  // 反馈订阅者

static bool error_latched_[kMotorCount] {};  // 该槽出现过错误：此后力矩恒 0

static std::mutex var_mutex_;       			// gimbal_disable 的 shell 访问锁
static uint8_t    retry_slot_ = 0;  			// 触发 Retry 的槽，OnRetry 只处理它

constexpr uint8_t kBadFrames = 10;              // 连续这么多拍异常才判失能/掉电
static uint8_t    bad_frames_[kMotorCount] {};  // 各槽连续异常拍数

/**
 * @brief 任务单拍：检查电机状态，正常时发送空包（零力矩、正常模式）
 *
 * 有槽失能或掉电返回 Retry，由 OnRetry 重新使能；错误槽锁存后力矩恒 0。
 *
 * @param context 未使用
 * @return Continue=正常；Retry=交给 OnRetry 处置
 */
static init::Thread::TaskResult Task(void* context)
{
    (void)context;

    float disable = 0.0f;

    {
        std::lock_guard<std::mutex> lock(var_mutex_);
        disable = gimbal_disable;
    }

    // 调试变量置 1：停止一切输出，持续下发失能命令
    if (disable >= 1.0f)
    {
        Command command {};

        for (uint8_t i = 0; i < kMotorCount; ++i)
        {
            command.cmd[i]    = Cmd::Disable;
            command.torque[i] = 0.0f;
        }
        command_channel_.Publish(command);

        return init::Thread::TaskResult::Continue;
    }

    Feedback feedback {};
    sub_.TakeLatest(feedback);

    // SA 未开：不检查状态、不重试，只发空包
    if (!feedback.remote.IsOn(Control::Robot))
    {
        Command command {};

        for (uint8_t i = 0; i < kMotorCount; ++i)
        {
            command.cmd[i] = Cmd::Normal;
        }
        command_channel_.Publish(command);

        return init::Thread::TaskResult::Continue;
    }

    bool need_enable = false;

    for (uint8_t i = 0; i < kMotorCount; ++i)
    {
        const DmState status = feedback.motor[i].status;

        if (status == DmState::Error)
        {
            bad_frames_[i] = 0;

            if (!error_latched_[i])
            {
                error_latched_[i] = true;
                DUST_LOG_ERR("gimbal slot%u error, torque locked to 0", static_cast<unsigned>(i));
            }

            continue;
        }

        if (status == DmState::Disabled || status == DmState::Unpowered)
        {
            if (bad_frames_[i] < kBadFrames)
            {
                ++bad_frames_[i];
            }

            if (bad_frames_[i] >= kBadFrames)
            {
                if (!need_enable)
                {
                    retry_slot_ = i;   // 只记第一个稳定异常的槽
                }

                need_enable = true;
            }

            continue;
        }

        bad_frames_[i] = 0;   // 使能态：清异常计数
    }

    if (need_enable)
    {
        DUST_LOG_WRN("gimbal retry: st=%u/%u/%u/%u (0=未上电 1=失能 2=使能 3=错误)",
                     static_cast<unsigned>(feedback.motor[0].status), static_cast<unsigned>(feedback.motor[1].status),
                     static_cast<unsigned>(feedback.motor[2].status), static_cast<unsigned>(feedback.motor[3].status));

        return init::Thread::TaskResult::Retry;
    }

    Command command {};

    for (uint8_t i = 0; i < kMotorCount; ++i)
    {
        command.cmd[i]    = Cmd::Normal;
        command.torque[i] = error_latched_[i] ? 0.0f : 0.0f;   // 控制律接入后替换为计算值
    }
    command_channel_.Publish(command);

    return init::Thread::TaskResult::Continue;
}

/**
 * @brief 给单个槽发一帧命令，其余槽保持"无命令"
 * @param slot   槽位
 * @param cmd    该槽命令状态
 * @param torque 该槽目标力矩 N·m
 */
static void PublishSlot(uint8_t slot, Cmd cmd, float torque = 0.0f)
{
    Command command {};
    command.cmd[slot]    = cmd;
    command.torque[slot] = torque;
    command_channel_.Publish(command);
}

/**
 * @brief 读最新反馈，取指定槽的电机状态
 * @param slot 槽位
 * @return 该槽状态；无反馈时为 Unpowered
 */
static DmState SlotState(uint8_t slot)
{
    Feedback feedback {};
    sub_.TakeLatest(feedback);

    return feedback.motor[slot].status;
}

/**
 * @brief 使能单个云台电机
 *
 * 阶段 1：发零力矩空包（cmd=Normal），每发一个查一次状态；
 * 阶段 2：确认失能后改发 cmd=Enable，每发一个查一次状态。
 *
 * @param slot 槽位
 * @return true=最终使能成功
 */
static bool EnableMotor(uint8_t slot)
{
    constexpr uint32_t kProbeFrames  = 50;
    constexpr uint32_t kEnableFrames = 50;

    bool disabled = false;

    // 阶段 1：空力矩包探状态
    for (uint32_t n = 0; n < kProbeFrames; ++n)
    {
        PublishSlot(slot, Cmd::Normal);
        std::this_thread::sleep_for(std::chrono::milliseconds(1));

        const DmState status = SlotState(slot);

        if (status == DmState::Enabled)
        {
            DUST_LOG_INF("gimbal slot%u already enabled, status=%u", static_cast<unsigned>(slot), static_cast<unsigned>(status));
            return true;
        }

        if (status == DmState::Error)
        {
            DUST_LOG_ERR("gimbal slot%u error, zero-torque only", static_cast<unsigned>(slot));
            return false;
        }

        if (status == DmState::Disabled)
        {
            DUST_LOG_INF("gimbal slot%u disabled, switch to enable", static_cast<unsigned>(slot));
            disabled = true;
            break;
        }
    }

    if (!disabled)
    {
        DUST_LOG_ERR("gimbal slot%u unpowered after %u frames", static_cast<unsigned>(slot), static_cast<unsigned>(kProbeFrames));
        return false;
    }

    // 阶段 2：使能包
    for (uint32_t n = 0; n < kEnableFrames; ++n)
    {
        PublishSlot(slot, Cmd::Enable);
        std::this_thread::sleep_for(std::chrono::milliseconds(1));

        const DmState status = SlotState(slot);

        if (status == DmState::Enabled)
        {
            DUST_LOG_OK("gimbal slot%u enabled", static_cast<unsigned>(slot));
            return true;
        }

        if (status == DmState::Disabled)
        {
            DUST_LOG_ERR("gimbal slot%u enable rejected, status=%u", static_cast<unsigned>(slot), static_cast<unsigned>(status));
            PublishSlot(slot, Cmd::Normal);
            return false;
        }

        if (status == DmState::Unpowered || status == DmState::Error)
        {
            DUST_LOG_ERR("gimbal slot%u enable aborted, status=%u", static_cast<unsigned>(slot), static_cast<unsigned>(status));
            PublishSlot(slot, Cmd::Normal);
            return false;
        }
    }

    DUST_LOG_ERR("gimbal slot%u enable timeout after %u frames", static_cast<unsigned>(slot), static_cast<unsigned>(kEnableFrames));
    PublishSlot(slot, Cmd::Normal);

    return false;
}

/**
 * @brief 初始化云台控制
 *
 * @return true=成功
 */
bool thread_init()
{
    Pid::Config cfg {};

    cfg.dt = kControlDT;

    for (uint8_t i = 0; i < kMotorCount; ++i)
    {
        cfg.kp     = kPidKp[i];
        cfg.kd     = kPidKd[i];
        cfg.outMax = kMotorSpecs[i].torque_max;

        pid_[i].Init(cfg);

        DUST_LOG_INF("gimbal slot%u: kp=%.3f kd=%.3f tmax=%.1f", static_cast<unsigned>(i), static_cast<double>(kPidKp[i]), static_cast<double>(kPidKd[i]), static_cast<double>(kMotorSpecs[i].torque_max));
    }

    // SA 未开：不做使能，直接进入 ready
    Feedback remote_feedback {};
    sub_.TakeLatest(remote_feedback);

    if (!remote_feedback.remote.IsOn(Control::Robot))
    {
        DUST_LOG_WRN("gimbal enable skipped: SA not on");
    }
    else
    {
        for (uint8_t i = 0; i < kMotorCount; ++i)
        {
            EnableMotor(i);
        }
    }

    DUST_LOG_INF("gimbal ready");

    return true;
}

/**
 * @brief 任务重试：对失能/掉电的槽重新使能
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

    DUST_LOG_WRN("gimbal retry: %s", error.what());

    const uint8_t slot = retry_slot_;

    if (!error_latched_[slot])
    {
        DUST_LOG_INF("gimbal slot%u enabling", static_cast<unsigned>(slot));
        EnableMotor(slot);
    }

    return RecoveryAction::Restart;
}

/**
 * @brief 启动云台线程
 *
 * @return true=成功
 */
bool thread_start()
{
    thread_.Start(Task, DUST_MSEC(1), nullptr, "gimbal", ThreadFaultConfig{OnRetry, nullptr, ThreadFaultPolicy::Isolate, false});

    return true;
}

/**
 * @brief 通知云台线程停止
 */
void thread_stop()
{
    thread_.RequestStop();
}

/**
 * @brief 等待云台线程退出
 */
void thread_join()
{
    thread_.Join();
}

REGISTER_SHELL_VAR("gimbal_disable", gimbal_disable, var_mutex_);

REGISTER_INIT(thread_init, LateInit, Mid, ContinueOnFail, nullptr, "gimbal_init");
REGISTER_THREAD(thread_start, LateThread, thread_stop, thread_join, "gimbal_start");

} // namespace thread::gimbal
