/**
 * @file trd_gimbal.cpp
 * @author qingyu
 * @brief 云台线程 —— 达妙电机控制骨架（反馈读取与力矩下发待实现）
 * @version 0.4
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
#include <chrono>
#include <thread>

namespace thread::gimbal
{

using namespace alg::pid;

static init::Thread thread_ {};
static Pid pid_[kMotorCount] {};   // 各槽位置环

static topic::Subscriber<topic::gimbal::Feedback> enable_sub_ {topic::gimbal::feedback_channel_};  // 仅 init 读使能结果

/**
 * @brief 任务单拍：持续发送空包（零力矩、正常模式）
 *
 * 控制律未接入前先用空包维持通道新鲜，避免 ecat 侧判过期把力矩清零。
 *
 * @param context 未使用
 * @return Continue=正常
 */
static init::Thread::TaskResult Task(void* context)
{
    (void)context;

    topic::gimbal::Command command {};
	
    for (uint8_t i = 0; i < kMotorCount; ++i)
    {
        command.cmd[i] = topic::gimbal::Cmd::Normal;
    }
    // topic::gimbal::command_channel_.Publish(command);

    return init::Thread::TaskResult::Continue;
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

    // 逐颗使能：先发 cmd=Normal 空包读状态，失能才发 cmd=Enable，1 s 后复查
    for (uint8_t i = 0; i < kMotorCount; ++i)
    {
        topic::gimbal::Command  command {};
        topic::gimbal::Feedback feedback {};

        command.cmd[i] = topic::gimbal::Cmd::Normal;
        topic::gimbal::command_channel_.Publish(command);

        if (!enable_sub_.Wait(feedback, std::chrono::milliseconds(100)))
        {
            DUST_LOG_WRN("gimbal slot%u: no feedback before enable", static_cast<unsigned>(i));
            continue;
        }

        // status：0=未上电、1=失能、2=使能、3=错误；只有失能才需要使能
        if (feedback.motor[i].status != 1)
        {
            DUST_LOG_INF("gimbal slot%u: status=%u, enable skipped",
                         static_cast<unsigned>(i), static_cast<unsigned>(feedback.motor[i].status));
            continue;
        }

        command = {};
        command.cmd[i] = topic::gimbal::Cmd::Enable;
        topic::gimbal::command_channel_.Publish(command);

        DUST_LOG_INF("gimbal slot%u: cmd=Enable, wait 1000 ms", static_cast<unsigned>(i));

        std::this_thread::sleep_for(std::chrono::milliseconds(1000));

        feedback = {};
        if (!enable_sub_.Wait(feedback, std::chrono::milliseconds(1000)))
        {
            DUST_LOG_WRN("gimbal slot%u: no feedback after enable", static_cast<unsigned>(i));
            continue;
        }

        if (feedback.motor[i].status == 2)
        {
            DUST_LOG_OK("gimbal slot%u enabled", static_cast<unsigned>(i));
        }
        else
        {
            DUST_LOG_WRN("gimbal slot%u not enabled: status=%u",
                         static_cast<unsigned>(i), static_cast<unsigned>(feedback.motor[i].status));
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
    thread_.Start(Task, DUST_MSEC(1), nullptr, "gimbal", ThreadFaultConfig{nullptr, nullptr, ThreadFaultPolicy::Isolate, false});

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

} // namespace thread::gimbal
