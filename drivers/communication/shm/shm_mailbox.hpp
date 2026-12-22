/**
 * @file shm_mailbox.hpp
 * @author qingyu
 * @brief POSIX 共享内存邮箱（seqlock 无锁双工槽，匹配 mailbox_protocol.hpp）
 * @version 0.1
 * @date 2026-12-22
 *
 * @copyright Copyright (c) 2026
 */

#pragma once

#include <atomic>
#include <cerrno>
#include <cstring>
#include <string>
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>
#include "drivers/communication/shm/mailbox_protocol.hpp"

namespace drivers::shm
{

/**
 * @brief 基于 POSIX shm + seqlock 的视觉通信邮箱（owner 端）
 */
class ShmMailbox final
{
public:
    ShmMailbox() = default;
    ~ShmMailbox() { Close(false); }

    ShmMailbox(const ShmMailbox&)            = delete;
    ShmMailbox& operator=(const ShmMailbox&) = delete;

    /**
     * @brief 以 owner 身份创建并映射共享内存区域
     *
     * @param name POSIX shm 名称（须以 '/' 开头，例如 "/dust_vision_mailbox"）
     * @return true=创建并映射成功
     */
    bool OpenOwner(const char* name)
    {
        Close(false);

        if (name == nullptr || name[0] != '/')
        {
            return false;
        }

        const int fd = ::shm_open(name, O_CREAT | O_RDWR, 0666);
        if (fd < 0)
        {
            return false;
        }

        // 显式放开 0666 权限，避免主程序以 sudo 运行时非 root 视觉进程无权打开
        (void)::fchmod(fd, 0666);

        if (::ftruncate(fd, static_cast<off_t>(sizeof(io::ethercat::protocol::Region))) != 0)
        {
            ::close(fd);
            return false;
        }

        void* addr = ::mmap(nullptr,
                            sizeof(io::ethercat::protocol::Region),
                            PROT_READ | PROT_WRITE,
                            MAP_SHARED,
                            fd,
                            0);
        if (addr == MAP_FAILED)
        {
            ::close(fd);
            return false;
        }

        fd_     = fd;
        name_   = name;
        region_ = static_cast<io::ethercat::protocol::Region*>(addr);

        *region_ = io::ethercat::protocol::Region {};
        std::atomic_thread_fence(std::memory_order_release);
        __atomic_store_n(&region_->version, io::ethercat::protocol::kVersion, __ATOMIC_RELEASE);

        return true;
    }

    /**
     * @brief 解除映射并关闭文件描述符
     *
     * @param unlink_shm true=同时 shm_unlink 删除共享内存对象
     */
    void Close(bool unlink_shm = false) noexcept
    {
        if (region_ != nullptr)
        {
            ::munmap(region_, sizeof(io::ethercat::protocol::Region));
            region_ = nullptr;
        }
        if (fd_ >= 0)
        {
            ::close(fd_);
            fd_ = -1;
        }
        if (unlink_shm && !name_.empty())
        {
            ::shm_unlink(name_.c_str());
        }
        name_.clear();
    }

    bool IsOpen() const noexcept { return region_ != nullptr; }

    /**
     * @brief 写入 robot_to_vision 槽（seqlock：写入期间 seq 为奇数，完成后为偶数）
     *
     * @param data 本周期机器人状态
     */
    void WriteRobotToVision(const io::ethercat::protocol::RobotToVision& data) noexcept
    {
        if (region_ == nullptr)
        {
            return;
        }

        auto& slot = region_->robot_to_vision;
        std::uint32_t seq = __atomic_load_n(&slot.seq, __ATOMIC_RELAXED);
        if ((seq & 1u) != 0u)
        {
            ++seq;
        }

        // 进入奇数态，通知读端数据正在更新
        __atomic_store_n(&slot.seq, seq + 1u, __ATOMIC_RELEASE);
        std::atomic_thread_fence(std::memory_order_release);

        std::memcpy(&slot.data, &data, sizeof(data));

        // 写完数据后落偶数态
        std::atomic_thread_fence(std::memory_order_release);
        __atomic_store_n(&slot.seq, seq + 2u, __ATOMIC_RELEASE);
    }

    /**
     * @brief 无锁读取 vision_to_robot 槽
     *
     * @param out     读取到的稳定命令快照
     * @param out_seq 对应稳定帧的偶数 seq
     * @return true=已写过且读到一致快照；false=尚未写入或持续并发冲突
     */
    bool ReadVisionToRobot(io::ethercat::protocol::VisionCommand& out, std::uint32_t& out_seq) const noexcept
    {
        if (region_ == nullptr)
        {
            return false;
        }

        const auto& slot = region_->vision_to_robot;
        static constexpr int kMaxRetries = 8;

        for (int attempt = 0; attempt < kMaxRetries; ++attempt)
        {
            const std::uint32_t s1 = __atomic_load_n(&slot.seq, __ATOMIC_ACQUIRE);
            if (s1 == 0u || (s1 & 1u) != 0u)
            {
                continue;
            }

            io::ethercat::protocol::VisionCommand snapshot {};
            std::memcpy(&snapshot, &slot.data, sizeof(snapshot));
            std::atomic_thread_fence(std::memory_order_acquire);

            const std::uint32_t s2 = __atomic_load_n(&slot.seq, __ATOMIC_ACQUIRE);
            if (s1 == s2)
            {
                out     = snapshot;
                out_seq = s1;
                return true;
            }
        }

        return false;
    }

    const std::string& Name() const noexcept { return name_; }

private:
    int                             fd_     = -1;
    std::string                     name_   {};
    io::ethercat::protocol::Region* region_ = nullptr;
};

} // namespace drivers::shm
