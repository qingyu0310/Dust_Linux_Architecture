/**
 * @file Init_entry.cpp
 * @author qingyu
 * @brief 统一启动实现：注册表遍历、启动耗时记录与线程停止回收
 * @version 0.2
 * @date 2026-10-29
 *
 * @copyright Copyright (c) 2026
 *
 */

#include "Init_entry.hpp"
#include "System_startup.hpp"
#include "init/signal_handler.hpp"
#include "thread_registry.hpp"
#include "boot_timing.hpp"
#include "shell/log/log.hpp"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <stdexcept>
#include <thread>
#include <vector>

// 链接脚本导出指针表边界；注册结构不直接按段内字节布局遍历。
extern "C"
{
    extern const init::InitEntry*   const __user_init_start[];
    extern const init::InitEntry*   const __user_init_end[];
    extern const init::ThreadEntry* const __user_thread_start[];
    extern const init::ThreadEntry* const __user_thread_end[];
}

namespace
{
    
std::vector<const init::InitEntry*>   init_entries;    		// 按 (stage, level) 升序排好的初始化表
std::vector<const init::ThreadEntry*> thread_entries;  		// 按 start_stage 升序排好的线程启动表
std::vector<const init::ThreadEntry*> shutdown_entries;		// 按 stop_stage 降序排好的线程退出表
std::vector<const init::ThreadEntry*> started_threads; 		// 已尝试启动线程，包含部分启动失败项
std::atomic<bool> stop{false};                  			// 主线程与业务线程共享停止请求
std::atomic<int>  status{0};                    			// 退出状态，非零错误不会被正常停止覆盖

bool started = false;                             	 		// 仅主线程访问，不支持重复启动
void (*main_loop)() = nullptr;                     			// 主线程事件回调，不持有具体业务对象

/**
 * @brief 从起点到现在的纳秒数，供启动耗时槽使用
 */
uint64_t ElapsedNs(const std::chrono::steady_clock::time_point& begin)
{
    return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now() - begin).count());
}

/**
 * @brief 一次性收集并排序 .user_init 与 .user_thread 链接段
 *
 * - init_entries：按 (stage, level) 升序（Pre → App，同档 High → Mid → Low）
 * - thread_entries：按 start_stage 升序（Pre → App）
 * - shutdown_entries：按 stop_stage 降序（App → Pre）
 */
void CollectAndSortEntries()
{
    init_entries.assign(__user_init_start, __user_init_end);
    std::stable_sort(init_entries.begin(), init_entries.end(),
                     [](const init::InitEntry* lhs, const init::InitEntry* rhs)
                     {
                         if (lhs->stage != rhs->stage)
                         {
                             return lhs->stage < rhs->stage;
                         }
                         return lhs->level < rhs->level;
                     });

    thread_entries.assign(__user_thread_start, __user_thread_end);
    std::stable_sort(thread_entries.begin(), thread_entries.end(),
                     [](const init::ThreadEntry* lhs, const init::ThreadEntry* rhs)
                     {
                         return lhs->start_stage < rhs->start_stage;
                     });

    shutdown_entries = thread_entries;
    std::stable_sort(shutdown_entries.begin(), shutdown_entries.end(),
                     [](const init::ThreadEntry* lhs, const init::ThreadEntry* rhs)
                     {
                         return lhs->stop_stage > rhs->stop_stage;
                     });
}

/**
 * @brief 执行线程停止或等待回调；异常转为退出错误，继续处理其他线程
 */
void Invoke(init::ThreadFunc function)
{
    if (!function)
    {
        return;
    }

    try
    {
        function();
    }
    catch (...)
    {
        System_RequestStop(1);
    }
}

} // namespace

/**
 * @brief 线程登记入口：Thread::Start 创建线程后调用
 * @param thread 已创建的线程对象
 */
void init::RegisterThreadInstance(init::ThreadBase* thread)
{
    (void)thread_registry::Add(thread);
}

/**
 * @brief 线程注销入口：Run 收尾时调用
 * @param thread 即将退出的线程对象
 */
void init::UnregisterThreadInstance(init::ThreadBase* thread)
{
    (void)thread_registry::Remove(thread);
}

/**
 * @brief 提交停止请求并保存非零退出状态
 */
void System_RequestStop(int exit_code)
{
    if (exit_code != 0)
    {
        status.store(exit_code);
    }
    stop.store(true);
}

/**
 * @brief 阶段名（阶段横幅用）
 */
static const char* StageName(init::Stage stage)
{
    switch (stage)
    {
        case init::Stage::Pre:   return "Pre";
        case init::Stage::Early: return "Early";
        case init::Stage::Mid:   return "Mid";
        case init::Stage::Late:  return "Late";
        case init::Stage::App:   return "App";
        default:                 return "?";
    }
}

/**
 * @brief 执行一个初始化阶段（init_entries 已按 (stage, level) 升序排好）
 *
 * 任一项失败立即中止启动。
 * @param stage 当前生命周期阶段
 * @return true 阶段完成；false 启动中止
 */
static bool RunInitStage(init::Stage stage)
{
    for (const auto* entry : init_entries)
    {
        if (entry->stage != stage)
        {
            continue;
        }
        if (stop.load() || init::SignalStopRequested())
        {
            return false;
        }

        DUST_LOG_INF("[boot] %s init", entry->name);

        const auto begin = std::chrono::steady_clock::now();
        bool success = false;
        try
        {
            success = entry->function();
        }
        catch (const std::exception& error)
        {
            DUST_LOG_ERR("%s: %s", entry->name, error.what());
        }
        catch (...)
        {
            success = false;
        }
        BootTiming::Record(entry->timing, ElapsedNs(begin), success);

        if (success)
        {
            continue;
        }

        DUST_LOG_ERR("[boot] %s init failed", entry->name);
        System_RequestStop(1);
        return false;
    }

    DUST_LOG_OK("=====     [boot] %sInit ok     =====\n", StageName(stage));
    return true;
}

/**
 * @brief 执行一个线程启动阶段（thread_entries 已按 start_stage 升序排好）
 *
 * @param stage 当前生命周期阶段
 * @return true 阶段完成；false 启动中止
 */
static bool RunThreadStage(init::Stage stage)
{
    for (const auto* entry : thread_entries)
    {
        if (entry->start_stage != stage)
        {
            continue;
        }
        if (stop.load() || init::SignalStopRequested())
        {
            return false;
        }

        DUST_LOG_OK("[boot] %s start", entry->name);
        started_threads.push_back(entry); // 覆盖线程部分启动失败后的清理。

        const auto begin = std::chrono::steady_clock::now();
        bool success = false;
        try
        {
            success = entry->start();
        }
        catch (...)
        {
            success = false;
        }
        BootTiming::Record(entry->timing, ElapsedNs(begin), success);

        if (!success)
        {
            System_RequestStop(1);
            return false;
        }
    }

    DUST_LOG_OK("=====     [boot] %sThread ok     =====\n", StageName(stage));
    return true;
}

/**
 * @brief 系统启动顺序：先统一收集排序，再每对阶段先初始化资源、后启动对应线程
 */
static bool StartupEntries()
{
    if (started)
    {
        throw std::logic_error("startup already called");
    }
    started = true;
    CollectAndSortEntries();
    started_threads.reserve(thread_entries.size());

    static constexpr init::Stage kStages[] = {
        init::Stage::Pre,
        init::Stage::Early,
        init::Stage::Mid,
        init::Stage::Late,
        init::Stage::App,
    };

    for (const auto stage : kStages)
    {
        if (!RunInitStage(stage) || !RunThreadStage(stage))
        {
            return false;
        }
    }
    return true;
}

/**
 * @brief 准备平台启动上下文并执行注册表，异常统一转为启动失败
 */
bool System_Startup()
{
    try {
        init::InstallSignalHandlers();
    }
    catch (...) {
        // 信号策略尚未建立时，不向可能断管的 stderr 输出。
        System_RequestStop(1);
        return false;
    }

    try {
        return StartupEntries();
    }
    catch (const std::exception& error) {
        System_RequestStop(1);
        DUST_LOG_ERR("%s", error.what());
        return false;
    }
}

/**
 * @brief 装配主线程事件回调，仅由主线程设置或取消
 *
 * @param callback 事件处理函数；nullptr 表示取消
 */
void System_SetMainLoop(void (*callback)())
{
    main_loop = callback;
}

/**
 * @brief 主线程处理已装配的事件回调并等待统一停止
 */
void System_WaitForStop()
{
    while (!stop.load() && !init::SignalStopRequested())
    {
        if (main_loop != nullptr)
        {
            try
            {
                main_loop();
            }
            catch (const std::exception& error)
            {
                System_RequestStop(1);
                DUST_LOG_ERR("main loop: %s", error.what());
            }
            catch (...)
            {
                System_RequestStop(1);
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
}

/**
 * @brief 统一退出：按 stop_stage 降序（App → Pre）分档串行停止与等待
 */
int System_Shutdown()
{
    stop.store(true);

    auto is_started = [](const init::ThreadEntry* entry)
    {
        return std::find(started_threads.begin(), started_threads.end(), entry) != started_threads.end();
    };

    size_t idx = 0;
    while (idx < shutdown_entries.size())
    {
        const auto current_stage = shutdown_entries[idx]->stop_stage;
        size_t end = idx;
        while (end < shutdown_entries.size() && shutdown_entries[end]->stop_stage == current_stage)
        {
            ++end;
        }

        const auto stage_begin = std::chrono::steady_clock::now();
        bool any_started = false;

        // 1) 同档并发通知停止
        for (size_t i = idx; i < end; ++i)
        {
            if (is_started(shutdown_entries[i]))
            {
                any_started = true;
                Invoke(shutdown_entries[i]->request_stop);
            }
        }
        // 2) 同档全部 join 完成（执行本档亡语）后再进入下一档
        for (size_t i = idx; i < end; ++i)
        {
            if (is_started(shutdown_entries[i]))
            {
                const auto begin = std::chrono::steady_clock::now();
                Invoke(shutdown_entries[i]->join);
                DUST_LOG_INF("[stop] %s joined (%.2f ms)", shutdown_entries[i]->name, static_cast<double>(ElapsedNs(begin)) * 1e-6);
            }
        }
        if (any_started)
        {
            DUST_LOG_OK("=====     [stop] %sStop ok (%.2f ms)     =====", StageName(current_stage), static_cast<double>(ElapsedNs(stage_begin)) * 1e-6);
        }

        idx = end;
    }

    started_threads.clear();

    return status.load();
}
