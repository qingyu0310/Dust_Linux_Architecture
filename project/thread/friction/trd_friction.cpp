/**
 * @file trd_friction.cpp
 * @author qingyu
 * @brief 摩擦轮周期线程 —— 占位框架（收反馈、下发零电流，暂不做闭环处理）
 * @version 0.1
 * @date 2026-12-21
 *
 * @copyright Copyright (c) 2026
 */

#include "Init_entry.hpp"
#include "thread.hpp"
#include "topic/friction/friction.hpp"

namespace thread::friction
{

using namespace topic;
using namespace topic::friction;

static init::Thread         thread_ {};
static Subscriber<Feedback> feedback_sub_ {pub_};   // 反馈订阅者（遥控 + 两路摩擦轮）

/**
 * @brief 周期任务：取最新反馈并下发零电流（暂不处理）
 */
static init::Thread::TaskResult Task(void* context)
{
    (void)context;

    Feedback feedback {};
    feedback_sub_.TakeLatest(feedback);

    Command cmd {};
    sub_.Publish(cmd);

    return init::Thread::TaskResult::Continue;
}

/**
 * @brief 初始化（当前无参数需加载）
 */
bool thread_init()
{
    return true;
}

/**
 * @brief 启动 1 ms 周期线程
 */
bool thread_start()
{
    thread_.Start(Task, DUST_MSEC(1), nullptr, "friction", ThreadFaultConfig{nullptr, nullptr, ThreadFaultPolicy::Isolate, false});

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
 * @brief 等待周期线程退出
 */
void thread_join()
{
    thread_.Join();
}

REGISTER_INIT(thread_init, LateInit, Low, "friction_init");
REGISTER_THREAD(thread_start, LateThread, thread_stop, thread_join, "friction_start");

} // namespace thread::friction
