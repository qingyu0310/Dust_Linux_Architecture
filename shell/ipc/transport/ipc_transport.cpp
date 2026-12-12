/**
 * @file ipc_transport.cpp
 * @author qingyu
 * @brief [传输层] IPC 套接字传输实现 — AF_UNIX 最多 3 路并发、满员拒绝与非阻塞收发
 * @version 0.2
 * @date 2026-12-12
 *
 * @copyright Copyright (c) 2026
 */

#include "ipc_transport.hpp"
#include "log.hpp"
#include <fcntl.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <unistd.h>
#include <cerrno>
#include <cstdlib>
#include <cstring>

namespace debug::ipctransport
{

static int  listen_fd_ = -1;                           // 监听描述符（-1=未启用）
static int  client_fds_[kMaxClients] = {-1, -1, -1};   // 多客户端描述符槽位
static char path_[108] {};                             // 套接字路径（sun_path 上限）

/**
 * @brief 建监听套接字：清残留 → 绑定 → 置 0600 → 修复属主 → 监听
 * @param path 套接字路径
 * @return true=已开始监听
 */
bool Init(const char* path)
{
    if (path == nullptr || path[0] == '\0' || std::strlen(path) >= sizeof(path_))
    {
        DUST_LOG_ERR("ipc: bad socket path");
        return false;
    }

    ::unlink(path);

    const int fd = ::socket(AF_UNIX, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    if (fd < 0)
    {
        DUST_LOG_ERR("ipc: socket() failed errno=%d", errno);
        return false;
    }

    sockaddr_un address {};
    address.sun_family = AF_UNIX;
    std::strncpy(address.sun_path, path, sizeof(address.sun_path) - 1);

    if (::bind(fd, reinterpret_cast<sockaddr*>(&address), sizeof(address)) < 0)
    {
        DUST_LOG_ERR("ipc: bind(%s) failed errno=%d", path, errno);
        ::close(fd);
        return false;
    }

    if (::chmod(path, S_IRUSR | S_IWUSR) != 0)
    {
        DUST_LOG_WRN("ipc: chmod(%s) failed errno=%d", path, errno);
    }

    const char* sudo_uid = ::getenv("SUDO_UID");
    const char* sudo_gid = ::getenv("SUDO_GID");
    if (sudo_uid != nullptr && sudo_gid != nullptr)
    {
        const auto uid = static_cast<uid_t>(std::atoi(sudo_uid));
        const auto gid = static_cast<gid_t>(std::atoi(sudo_gid));
        if (::chown(path, uid, gid) != 0)
        {
            DUST_LOG_WRN("ipc: chown(%s) failed errno=%d", path, errno);
        }
    }

    if (::listen(fd, 4) < 0)
    {
        DUST_LOG_ERR("ipc: listen failed errno=%d", errno);
        ::close(fd);
        ::unlink(path);
        return false;
    }

    listen_fd_ = fd;
    std::strncpy(path_, path, sizeof(path_) - 1);
    DUST_LOG_INF("ipc: listening on %s (max=%u)", path_, static_cast<unsigned>(kMaxClients));

    return true;
}

/**
 * @brief 主动关闭指定槽位客户端连接
 * @param slot 客户端槽位
 */
void CloseClient(size_t slot)
{
    if (slot < kMaxClients && client_fds_[slot] >= 0)
    {
        ::close(client_fds_[slot]);
        client_fds_[slot] = -1;
    }
}

/**
 * @brief 关全部连接、关监听并删除套接字文件
 */
void Close()
{
    for (size_t i = 0; i < kMaxClients; ++i)
    {
        CloseClient(i);
    }

    if (listen_fd_ >= 0)
    {
        ::close(listen_fd_);
        listen_fd_ = -1;
    }

    if (path_[0] != '\0')
    {
        ::unlink(path_);
        path_[0] = '\0';
    }
}

/**
 * @brief 获取监听描述符
 * @return fd，未启用返回 -1
 */
int ListenFd()
{
    return listen_fd_;
}

/**
 * @brief 获取指定槽位客户端描述符
 * @param slot 客户端槽位
 * @return fd，空闲返回 -1
 */
int ClientFd(size_t slot)
{
    return (slot < kMaxClients) ? client_fds_[slot] : -1;
}

/**
 * @brief 监听口就绪：有空槽则接入；满员时回发拒绝提示并关闭新连接
 * @param busy_msg 满员提示文本
 */
void AcceptReady(const char* busy_msg)
{
    if (listen_fd_ < 0)
    {
        return;
    }

    for (;;)
    {
        const int fd = ::accept(listen_fd_, nullptr, nullptr);
        if (fd < 0)
        {
            return;
        }

        const int flags = ::fcntl(fd, F_GETFL, 0);
        if (flags >= 0)
        {
            ::fcntl(fd, F_SETFL, flags | O_NONBLOCK);
        }
        ::fcntl(fd, F_SETFD, FD_CLOEXEC);

        size_t free_slot = kMaxClients;
        for (size_t i = 0; i < kMaxClients; ++i)
        {
            if (client_fds_[i] < 0)
            {
                free_slot = i;
                break;
            }
        }

        // 槽位满员时拒绝新连接，绝不顶掉已接管的客户端
        if (free_slot >= kMaxClients)
        {
            if (busy_msg != nullptr && busy_msg[0] != '\0')
            {
                (void)::send(fd, busy_msg, std::strlen(busy_msg), MSG_NOSIGNAL | MSG_DONTWAIT);
                (void)::send(fd, "\n", 1, MSG_NOSIGNAL | MSG_DONTWAIT);
            }
            ::close(fd);
            continue;
        }

        client_fds_[free_slot] = fd;
    }
}

/**
 * @brief 指定槽位客户端口就绪：非阻塞读取字节，断线或出错时自动关闭该槽位
 * @param slot   客户端槽位
 * @param buffer 接收缓冲
 * @param size   缓冲大小
 * @return 实际读取字节数
 */
size_t ReadReady(size_t slot, char* buffer, size_t size)
{
    if (slot >= kMaxClients || client_fds_[slot] < 0 || buffer == nullptr || size == 0)
    {
        return 0;
    }

    const ssize_t got = ::recv(client_fds_[slot], buffer, size, 0);
    if (got > 0)
    {
        return static_cast<size_t>(got);
    }

    if (got < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR))
    {
        return 0;
    }

    CloseClient(slot);
    return 0;
}

/**
 * @brief 非阻塞向指定槽位写入字节（写满即止，不阻塞 shell 线程）
 * @param slot 客户端槽位
 * @param data 数据指针
 * @param size 字节数
 */
void Write(size_t slot, const char* data, size_t size)
{
    if (slot >= kMaxClients || client_fds_[slot] < 0 || data == nullptr || size == 0)
    {
        return;
    }

    size_t sent = 0;
    while (sent < size)
    {
        const ssize_t n = ::send(client_fds_[slot], data + sent, size - sent, MSG_NOSIGNAL | MSG_DONTWAIT);
        if (n > 0)
        {
            sent += static_cast<size_t>(n);
            continue;
        }
        if (n < 0 && errno == EINTR)
        {
            continue;
        }
        break;
    }
}

/**
 * @brief 非阻塞向指定槽位写入一行（自动追加 '\n'）
 * @param slot 客户端槽位
 * @param line 行内容（不含换行）
 */
void WriteLine(size_t slot, const char* line)
{
    if (slot >= kMaxClients || client_fds_[slot] < 0 || line == nullptr)
    {
        return;
    }

    Write(slot, line, std::strlen(line));
    Write(slot, "\n", 1);
}

} // namespace debug::ipctransport
