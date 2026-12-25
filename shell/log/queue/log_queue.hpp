/**
 * @file log_queue.hpp
 * @author qingyu
 * @brief DUST_LOG 有界帧队列：事件、命令、DBG 优先级与过期帧处理
 * @version 0.2
 * @date 2026-10-29
 *
 * @copyright Copyright (c) 2026
 *
 */

#pragma once
#include <array>
#include <algorithm>
#include <atomic>
#include <cstring>
#include "log_record.hpp"

namespace debug
{

constexpr size_t kEventPoolSize = 64;     // 2 的幂：事件日志无锁环容量
constexpr size_t kCmdPoolSize   = 64;     // 2 的幂：命令响应无锁环容量
constexpr size_t kDbgPoolSize   = 512;    // 2 的幂：DBG 流式无锁环容量（1 kHz 下可扛 >500 ms I/O 抖动）
constexpr size_t kTxFrameSize   = 320;

/**
 * @brief 发送帧；拥有完整输出字节，不引用调用方数据
 */
struct TxFrame
{
    std::array<char, kTxFrameSize> data{};
    TxPriority priority = TxPriority::Event;
    uint64_t   epoch = 0;
};

/**
 * @brief 有界无锁 MPSC 环形队列（Vyukov sequence 方案）
 *
 * 多生产者并发 Push 无需互斥锁，单消费者 Pop 按 FIFO 取出。
 * 满时 Push 立即返回 false，绝不阻塞实时线程。
 */
template <size_t Capacity>
class MpscRingQueue
{
    static_assert((Capacity & (Capacity - 1)) == 0, "Capacity must be a power of two");

public:
    MpscRingQueue()
    {
        Reset();
    }

    /**
     * @brief 重置队列（仅限无并发收发阶段调用，如 Init）
     */
    void Reset()
    {
        for (size_t i = 0; i < Capacity; ++i)
        {
            slots_[i].seq.store(i, std::memory_order_relaxed);
        }
        head_.store(0, std::memory_order_relaxed);
        tail_.store(0, std::memory_order_relaxed);
    }

    /**
     * @brief 无锁入队；队列满时立刻返回 false
     * @param frame 已格式化并拥有完整字节的发送帧
     * @return true=入队成功；false=队列已满，未阻塞
     *
     * 协议：
     * - slot.seq == pos：槽位可写，CAS 抢占 head_；
     * - slot.seq <  pos：消费者尚未归还，队列已满；
     * - 写入完毕后 release 发布 seq = pos + 1，供单消费者取走。
     */
    bool Push(const TxFrame& frame)
    {
        Slot*  slot = nullptr;
        size_t pos  = head_.load(std::memory_order_relaxed);

        for (;;)
        {
            slot = &slots_[pos & kMask];
            const size_t   seq  = slot->seq.load(std::memory_order_acquire);
            const intptr_t diff = static_cast<intptr_t>(seq) - static_cast<intptr_t>(pos);

            if (diff == 0)
            {
                if (head_.compare_exchange_weak(pos, pos + 1, std::memory_order_relaxed))
                {
                    break;
                }
            }
            else if (diff < 0)
            {
                return false;  // 队列满，直接丢弃/交由上层处理，绝不等待消费者
            }
            else
            {
                pos = head_.load(std::memory_order_relaxed);  // 被其他生产者抢先，刷新游标重试
            }
        }

        slot->frame = frame;
        slot->seq.store(pos + 1, std::memory_order_release);  // 发布可读标记
        return true;
    }

    /**
     * @brief 单消费者无锁出队；队列空时返回 false
     * @param frame 输出取出的发送帧
     * @return true=出队成功；false=队列为空
     *
     * 仅限单消费者调用（由 io_mutex_ 串行化）。
     * 读出数据后 release 写入 seq = pos + Capacity，将槽位归还给下一轮生产者。
     */
    bool Pop(TxFrame& frame)
    {
        const size_t pos  = tail_.load(std::memory_order_relaxed);
        Slot*        slot = &slots_[pos & kMask];
        const size_t seq  = slot->seq.load(std::memory_order_acquire);
        const intptr_t diff = static_cast<intptr_t>(seq) - static_cast<intptr_t>(pos + 1);

        if (diff < 0)
        {
            return false;  // 队列空（或生产者已占位但尚未完成拷贝）
        }

        frame = slot->frame;
        tail_.store(pos + 1, std::memory_order_relaxed);
        slot->seq.store(pos + Capacity, std::memory_order_release);  // 归还槽位给下一圈生产者
        return true;
    }

private:
    static constexpr size_t kMask = Capacity - 1;  // 2^N 索引掩码

    struct Slot
    {
        std::atomic<size_t> seq {0};  // 槽位序号：控制生产者写入与消费者读取的握手状态
        TxFrame             frame {}; // 自有字节帧副本
    };

    alignas(64) std::atomic<size_t> head_ {0};  // 多生产者抢占游标（独占缓存行防伪共享）
    alignas(64) std::atomic<size_t> tail_ {0};  // 单消费者出队游标（独占缓存行防伪共享）
    std::array<Slot, Capacity>      slots_ {};  // 固定容量环形槽位数组
};

/**
 * @brief 三档优先级无锁发送帧队列：Event / Cmd / Dbg 独立无锁环
 *
 * 生产者 Push 完全无锁，绝不因消费者写盘/刷屏阻塞；
 * 消费者 Pop 始终优先排空 Event，再 Cmd，最后 Dbg（自动丢弃过期 epoch 的 DBG 帧）。
 */
class TxFrameQueue
{
public:
    /**
     * @brief 重置三档无锁环（仅 Init 阶段无并发时调用）
     */
    void Reset()
    {
        event_q_.Reset();
        cmd_q_.Reset();
        dbg_q_.Reset();
    }

    /**
     * @brief 按帧优先级路由到对应无锁环入队
     * @param frame 待发送帧
     * @return true=入队成功；false=对应优先级环已满
     */
    bool Push(const TxFrame& frame)
    {
        switch (frame.priority)
        {
            case TxPriority::Event:
                return event_q_.Push(frame);
            case TxPriority::Cmd:
                return cmd_q_.Push(frame);
            case TxPriority::Dbg:
            default:
                return dbg_q_.Push(frame);
        }
    }

    /**
     * @brief 按优先级出队（Event > Cmd > Dbg），并自动丢弃已过期 DBG 帧
     * @param frame 输出帧
     * @param epoch 当前有效 DBG 选择代数
     * @return true=取到可发送帧；false=三档环均空
     */
    bool Pop(TxFrame& frame, uint64_t epoch)
    {
        if (event_q_.Pop(frame))
        {
            return true;
        }
        if (cmd_q_.Pop(frame))
        {
            return true;
        }
        while (dbg_q_.Pop(frame))
        {
            if (frame.epoch == epoch)
            {
                return true;
            }
        }
        return false;
    }

private:
    MpscRingQueue<kEventPoolSize> event_q_ {};  // 最高优：一次性事件日志（INF/ERR/OK/WRN）
    MpscRingQueue<kCmdPoolSize>   cmd_q_ {};    // 中优：命令响应与 log list
    MpscRingQueue<kDbgPoolSize>   dbg_q_ {};    // 最低优：高频 DBG 流式日志
};

/**
 * @brief 包装前缀、颜色、行尾；帧内容最多 127 字节
 */
inline TxFrame FormatRecordToFrame(const LogRecord& record)
{
    const auto& policy = GetLogChannelPolicy(record.channel);
    
    TxFrame frame;
    frame.priority = policy.priority;
    frame.epoch    = record.epoch;
    char head[64]{};

    if (record.ansi)
    {
        const auto rgb = static_cast<uint32_t>(policy.color);
        std::snprintf(head, sizeof(head), "\x1b[38;2;%u;%u;%um%s", (rgb >> 16) & 255, (rgb >> 8) & 255, rgb & 255, policy.prefix);
    }
    else
    {
        std::snprintf(head, sizeof(head), "%s", policy.prefix);
    }
    const char* tail = record.ansi ? "\x1b[0m\r\n" : "\r\n";
    const auto room = frame.data.size() - 1 - std::strlen(head) - std::strlen(tail);
    std::snprintf(frame.data.data(), frame.data.size(), "%s%.*s%s", head, static_cast<int>(std::min(room, std::strlen(record.text.data()))), record.text.data(), tail);
    return frame;
}

} // namespace debug
