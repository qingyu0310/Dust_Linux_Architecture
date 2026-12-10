/**
 * @file trd_gimbal.cpp
 * @author qingyu
 * @brief 云台线程 —— 达妙电机组调度（状态检查、重试使能、命令下发）
 * @version 0.16
 * @date 2026-12-10
 *
 * @copyright Copyright (c) 2026
 *
 * 电机组能力在 modules::gimbal::DmMotorGroup；本线程只管调度：
 * 调试失能、SA 门禁、周期任务与重试钩子。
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
static Pid pid_[kMotorCount] {};   									 // 各槽位置环

static Subscriber<Feedback> sub_ {feedback_channel_};  		// 反馈订阅者

static modules::gimbal::DmMotorGroup<kMotorCount> motors_ {command_channel_, sub_, kMotorSpecs};  	// 达妙电机组

static std::mutex var_mutex_;       								// shell_cmd_ 的 shell 访问锁
static uint8_t    shell_cmd_  = 0;  								// 1 = 持续给四颗电机发失能命令
static uint8_t    retry_slot_ = 0;  								// 触发 Retry 的槽，OnRetry 只处理它

/**
 * @brief 任务单拍：调度电机组的状态检查与命令下发
 *
 * 调试失能 / SA 门禁在线程处理；失能或掉电由 Check() 判定，返回 Retry 交给 OnRetry。
 *
 * @param context 未使用
 * @return Continue=正常；Retry=交给 OnRetry 处置
 */
static init::Thread::TaskResult Task(void* context)
{
    (void)context;

    uint8_t disable = 0;

    {
        std::lock_guard<std::mutex> lock(var_mutex_);
        disable = shell_cmd_;
    }

    float torque[kMotorCount] {};
    Cmd   cmd[kMotorCount] {};

    // 调试变量置 1：持续下发失能命令
    if (disable != 0)
    {
        for (uint8_t i = 0; i < kMotorCount; ++i)
        {
            cmd[i] = Cmd::Disable;
        }

        motors_.Publish(torque, cmd);

        return init::Thread::TaskResult::Continue;
    }

    Feedback feedback {};
    sub_.TakeLatest(feedback);

    // SA 未开：不检查状态、不重试，只发空包
    if (!feedback.remote.IsOn(Control::Robot))
    {
        for (uint8_t i = 0; i < kMotorCount; ++i)
        {
            cmd[i] = Cmd::Normal;
        }

        motors_.Publish(torque, cmd);

        return init::Thread::TaskResult::Continue;
    }

    const auto status = motors_.Check();

    if (status.need_enable)
    {
        retry_slot_ = status.slot;

        DUST_LOG_WRN("gimbal retry: st=%u/%u/%u/%u (0=未上电 1=失能 2=使能 3=错误)",
                     static_cast<unsigned>(feedback.motor[0].status), static_cast<unsigned>(feedback.motor[1].status),
                     static_cast<unsigned>(feedback.motor[2].status), static_cast<unsigned>(feedback.motor[3].status));

        return init::Thread::TaskResult::Retry;
    }

    for (uint8_t i = 0; i < kMotorCount; ++i)
    {
        cmd[i] = Cmd::Normal;   // torque 留零，控制律接入后替换
    }

    motors_.Publish(torque, cmd);

    return init::Thread::TaskResult::Continue;
}

/**
 * @brief 任务重试：对触发重试的槽重新使能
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

    if (!motors_.Faulted(slot))
    {
        DUST_LOG_INF("gimbal slot%u enabling", static_cast<unsigned>(slot));
        motors_.Enable(slot);
    }

    return RecoveryAction::Restart;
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

    if (!remote_feedback.remote.IsOn(Control::Robot)) {
        DUST_LOG_WRN("gimbal enable skipped: SA not on");
    }
    else
    {
        for (uint8_t i = 0; i < kMotorCount; ++i) {
            motors_.Enable(i);
        }
    }

    DUST_LOG_INF("gimbal ready");

    return true;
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

REGISTER_INIT(thread_init, LateInit, Mid, ContinueOnFail, nullptr, "gimbal_init");
REGISTER_THREAD(thread_start, LateThread, thread_stop, thread_join, "gimbal_start");

REGISTER_SHELL_VAR("gimbal_cmd_", shell_cmd_, var_mutex_);

} // namespace thread::gimbal
