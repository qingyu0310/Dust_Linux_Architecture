/**
 * @file log_process.cpp
 * @author qingyu
 * @brief [② 加工层] DUST_LOG 加工层实现 — 日志入口 / 分频过滤 / 格式化 / 上色 / 帧包装
 * @version 0.2
 * @date 2026-11-25
 *
 * @copyright Copyright (c) 2026
 *
 */

#include "log_process.hpp"
#include "log_queue.hpp"
#include "log_record.hpp"
#include "log_transport.hpp"
#include "log_editor.hpp"
#include "init/startup/System_startup.hpp"
#include <atomic>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <sys/eventfd.h>
#include <unistd.h>

namespace debug::logproc
{

namespace
{

std::mutex          reg_mutex_;             		// 仅保护 DBG 注册表（查找/创建/选中），绝不跨 I/O 持有
std::mutex          io_mutex_;              		// 仅保护终端输出与行编辑（shell 泵 / Flush / 启动期直发）
DebugSourceRegistry dbg_ {};                		// DBG 源注册表（名字、选中、遍历）
TxFrameQueue        txq_ {};                		// 三档优先级无锁 MPSC 环形帧队列
LogTransport        pump_ {};               		// 终端输出后端（只写字节）
LogEditor           editor_ {};             		// 终端行编辑（光标、重绘、原始终端模式）
int                 wake_fd_ = -1;          		// 发送泵唤醒描述符；Init 创建，-1 表示不可用
std::atomic<bool>   shell_own_      {false}; 		// shell 已接管发送；启动早期为 false，调用点直发
std::atomic<bool>   supports_color_ {false}; 		// 缓存 isatty(STDERR_FILENO)，免锁读取
std::atomic<bool>   wake_pending_   {false}; 		// 唤醒合并标记，减少 eventfd write 系统调用

void DrainLocked();
void Drain();

/**
 * @brief 包装日志记录并无锁入队
 *
 * shell 接管后完全不加锁：直接写入对应优先级无锁环，仅在 wake_pending_ 边沿触发 eventfd。
 * 满时 DBG 立刻丢弃，绝不阻塞实时线程；事件/命令在启动期或满环时走 io_mutex_ 排空。
 *
 * @param record 拥有格式化文本的日志记录
 */
void Submit(const LogRecord& record)
{
    const auto frame = FormatRecordToFrame(record);
    if (!txq_.Push(frame))
    {
        if (frame.priority == TxPriority::Dbg)
        {
            return;
        }
        // 事件/命令不能被同级满环静默丢弃：排空一次再尝试入队
        Drain();
        (void)txq_.Push(frame);
    }

    if (!shell_own_.load(std::memory_order_acquire))
    {
        Drain();
        return;
    }

    // shell 接管后由发送泵驱动：边沿合并唤醒，避免 1 kHz 下每拍写 eventfd
    if (!wake_pending_.exchange(true, std::memory_order_acq_rel) && wake_fd_ >= 0)
    {
        const uint64_t one = 1;
        const auto written = ::write(wake_fd_, &one, sizeof(one));
        (void)written; // EAGAIN 表示计数已饱和，泵本来就可读；此处不能报错退出
    }
}

/**
 * @brief 排空发送队列，跳过选择代数已过期的 DBG 帧（调用方须持有 io_mutex_）
 *
 * 终端发送失败时报告进程错误停止。
 */
/**
 * @brief 在持有 io_mutex_ 的前提下排空无锁队列，并保持终端输入行完整
 */
void DrainLocked()
{
    TxFrame frame;
    while (txq_.Pop(frame, dbg_.ActiveEpoch()))
    {
        // 日志整行输出会打断正在编辑的命令行：先清掉输入显示，发完再重绘
        if (!editor_.Clear())
        {
            System_RequestStop(1);
        }
        if (!pump_.Send(frame))
        {
            System_RequestStop(1);
        }
        if (!editor_.Draw())
        {
            System_RequestStop(1);
        }
    }
}

/**
 * @brief 加 io_mutex_ 后排空发送队列（供 shell 发送泵与启动期/满环兜底调用）
 */
void Drain()
{
    std::lock_guard<std::mutex> lock(io_mutex_);
    DrainLocked();
}

/**
 * @brief 通用：按通道策略格式化、上色和提交发送
 *
 * 启动期调用点直接发送；shell 接管后无锁进入帧队列，由发送泵驱动。
 *
 * @param channel 日志通道
 * @param fmt     格式化串
 * @param ap      可变参数，在调用点有效期内消费
 */
void PrintColoredLog(LogChannel channel, const char* fmt, va_list ap)
{
    Submit(BuildRecordFromVaList(channel, 0, supports_color_.load(std::memory_order_relaxed), fmt, ap));
}

} // namespace

/**
 * @brief 初始化加工层持有的四层实例
 *
 * 清空 DBG 注册表与帧队列，恢复启动期直发模式。
 * 同时创建发送泵唤醒描述符：创建失败按初始化失败上报，不退化成定时轮询。
 *
 * @return true 初始化成功
 */
bool Init()
{
    std::lock_guard<std::mutex> reg_lock(reg_mutex_);
    std::lock_guard<std::mutex> io_lock(io_mutex_);
    dbg_.Reset();
    txq_.Reset();
    pump_.Reset();
    supports_color_.store(pump_.SupportsColor(), std::memory_order_relaxed);
    shell_own_.store(false, std::memory_order_release);
    wake_pending_.store(false, std::memory_order_release);
    wake_fd_ = ::eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC);
    BindBackend(&pump_);
    return wake_fd_ >= 0;
}

/**
 * @brief 分频过滤：本条 DBG 是否放行
 *
 * 用递减配额而不是取余：重填只在放行的 1/N 次执行，1kHz 循环下开销更低。
 *
 * @param e DBG 条目
 * @return true=放行；false=本次丢弃
 */
bool PassDivisor(LogEntry* e)
{
    const uint16_t divisor = e->divisor.load();
    if (divisor <= 1)
    {
        return true;                                    // 不分频：短路，不碰 quota
    }

    if (e->quota.fetch_sub(1) > 0)
    {
        return false;                                   // 还有配额：丢弃
    }

    e->quota.store(static_cast<uint16_t>(divisor - 1)); // 配额用尽：放行并重填
    return true;
}

/**
 * @brief 一次性日志（按通道策略决定颜色与前缀）
 * @param channel 日志通道
 * @param fmt     格式化串
 * @param ap      可变参数
 */
void Emit(LogChannel channel, const char* fmt, va_list ap)
{
    PrintColoredLog(channel, fmt, ap);
}

/**
 * @brief 一次性日志，黑色
 */
void Info(const char* fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    Emit(LogChannel::Info, fmt, ap);
    va_end(ap);
}

/**
 * @brief 一次性日志，红色
 */
void Error(const char* fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    Emit(LogChannel::Error, fmt, ap);
    va_end(ap);
}

/**
 * @brief 一次性日志，绿色（状态正常）
 */
void Ok(const char* fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    Emit(LogChannel::Ok, fmt, ap);
    va_end(ap);
}

/**
 * @brief 一次性日志，橘色
 */
void Warning(const char* fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    Emit(LogChannel::Warning, fmt, ap);
    va_end(ap);
}

/**
 * @brief DBG 流式打印，仅当前选中条目输出
 *
 * 分频判断在格式化之前：被丢弃的调用不构造记录、不入队。
 *
 * @param e   DBG 条目，FindOrCreateDebugEntry 返回值
 * @param fmt 格式化串
 */
void Debug(LogEntry* e, const char* fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    DebugV(e, fmt, ap);
    va_end(ap);
}

/**
 * @brief DBG 流式打印的 va_list 版本
 *
 * 门面无法二次转发 va_list，所以把拆包放在这里；分频判断仍在格式化之前。
 *
 * @param e   DBG 条目
 * @param fmt 格式化串
 * @param ap  可变参数
 */
void DebugV(LogEntry* e, const char* fmt, va_list ap)
{
    if (e == nullptr || e != dbg_.ActiveAtomic())
    {
        return;
    }
    if (!PassDivisor(e))
    {
        return;
    }

    Submit(BuildRecordFromVaList(LogChannel::Debug, dbg_.ActiveEpoch(), supports_color_.load(std::memory_order_relaxed), fmt, ap));
}

/**
 * @brief 命令响应，不经过 DBG 选择，带行尾
 *
 * @param text 响应文本，nullptr 按空文本处理
 */
static CommandMirror command_mirror_ = nullptr;   // 命令回执镜像回调（仅 shell 线程内设置/清空）

void SetCommandMirror(CommandMirror mirror)
{
    command_mirror_ = mirror;
}

void CommandLine(const char* text)
{
    if (command_mirror_ != nullptr)
    {
        command_mirror_(text == nullptr ? "" : text);
    }

    LogRecord record;
    record.channel = LogChannel::Command;
    std::snprintf(record.text.data(), record.text.size(), "%s", text == nullptr ? "" : text);
    Submit(record);
}

/**
 * @brief 无锁快路径：判断指定 DBG 条目是否为当前选中条目
 */
bool IsDebugActiveFast(const LogEntry* e)
{
    return e != nullptr && e == dbg_.ActiveAtomic();
}

/**
 * @brief 取 DBG 注册表代数（仅 Init/Reset 递增）
 */
uint64_t RegistryGeneration()
{
    return dbg_.RegistryGeneration();
}

/**
 * @brief 按名字查 DBG 条目，首见创建
 * @param name DBG 名字
 * @return 条目指针；池满返回 nullptr
 */
LogEntry* FindOrCreateDebugEntry(const char* name)
{
    std::lock_guard<std::mutex> lock(reg_mutex_);
    return dbg_.FindOrCreate(name);
}

/**
 * @brief 选中 DBG 条目并设置分频周期
 * @param name    DBG 名字
 * @param divisor 分频周期
 * @return true 选中成功；false 条目不存在
 */
bool SelectDebugEntry(const char* name, uint16_t divisor)
{
    std::lock_guard<std::mutex> lock(reg_mutex_);
    return dbg_.Select(name, divisor);
}

/**
 * @brief 取消选中（代数递增作废在途）
 */
void DeselectDebugEntry()
{
    std::lock_guard<std::mutex> lock(reg_mutex_);
    dbg_.Deselect();
}

/**
 * @brief log list：遍历注册表输出名字、选中状态与分频
 */
void PrintLogList()
{
    std::lock_guard<std::mutex> lock(reg_mutex_);
    for (auto entry = dbg_.First(); entry != nullptr; entry = dbg_.Next(entry))
    {
        LogRecord record;
        record.channel = LogChannel::Command;
        std::snprintf(record.text.data(), record.text.size(), "%-15s %-5s x%u", entry->name.c_str(), 
						entry == dbg_.Active() ? "[ON]" : "[off]", static_cast<unsigned>(entry->divisor.load()));

        if (command_mirror_ != nullptr)
        {
            command_mirror_(record.text.data());
        }
        Submit(record);
    }
}

/**
 * @brief 驱动终端发送泵，由 shell 线程在等待返回后调用
 */
void SendNextFrameIfIdle()
{
    Drain();
}

/**
 * @brief 取发送泵唤醒描述符
 * @return 描述符；负数表示 Init 未成功
 */
int WakeFd()
{
    return wake_fd_;
}

/**
 * @brief 清唤醒计数，供下一次 poll 阻塞
 *
 * 调用方须在排空之前调用：先清计数再发送，发送期间新入队的帧会重新置位，
 * 下一次 poll 立即返回；反过来（先发后清）会把这个置位清掉，留下没人唤醒的待发帧。
 */
void ConsumeWake()
{
    if (wake_fd_ < 0)
    {
        return;
    }
    uint64_t value = 0;
    const auto size = ::read(wake_fd_, &value, sizeof(value));
    (void)size; // 一次性读走全部计数；EAGAIN 表示计数已清零
    wake_pending_.store(false, std::memory_order_release);
}

/**
 * @brief 关闭时排空队列并恢复直发模式
 *
 * 恢复直发后，后续资源清理日志不再依赖已停止的 shell 线程。
 */
void Flush()
{
    std::lock_guard<std::mutex> lock(io_mutex_);
    DrainLocked();
    shell_own_.store(false, std::memory_order_release);
}

/**
 * @brief shell 线程接管日志发送
 */
void MarkShellThreadReady()
{
    shell_own_.store(true, std::memory_order_release);
}

/**
 * @brief 平台终端编辑准备，输入与日志共用一把输出锁
 */
bool BeginInput()
{
    std::lock_guard<std::mutex> lock(io_mutex_);
    return editor_.Begin();
}

/**
 * @brief 更新正在输入的命令；后端故障只请求停止，不递归打印
 */
void UpdateInput(const char* line, size_t cursor)
{
    std::lock_guard<std::mutex> lock(io_mutex_);
    if (!editor_.Update(line, cursor))
    {
        System_RequestStop(1);
    }
}

/**
 * @brief 命令提交时换行，保持后续日志输出与新提示符一致
 */
void CommitInput()
{
    std::lock_guard<std::mutex> lock(io_mutex_);
    if (!editor_.Commit())
    {
        System_RequestStop(1);
    }
}

/**
 * @brief 关闭时恢复终端，输出失效也不能跳过终端恢复
 */
void EndInput()
{
    std::lock_guard<std::mutex> lock(io_mutex_);
    if (!editor_.End())
    {
        System_RequestStop(1);
    }
}

} // namespace debug::logproc
