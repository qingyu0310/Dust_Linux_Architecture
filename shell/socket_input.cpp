/**
 * @file socket_input.cpp
 * @author qingyu
 * @brief 调试台套接字输入源实现：AF_UNIX 流式套接字，非阻塞，单客户端
 * @version 0.2
 * @date 2026-12-10
 *
 * @copyright Copyright (c) 2026
 */

#include "socket_input.hpp"
#include "log.hpp"
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <unistd.h>
#include <cerrno>
#include <cstdlib>
#include <cstring>

namespace debug
{

/**
 * @brief 建监听套接字：清残留文件 → 绑定 → 置 0600 → 监听
 *
 * 失败不拖停 shell：调用方只告警，终端输入源照常工作。
 *
 * @param path 套接字路径
 * @return true=已开始监听
 */
bool SocketInput::Init(const char* path)
{
    if (path == nullptr || path[0] == '\0' || std::strlen(path) >= sizeof(path_))
    {
        DUST_LOG_ERR("shell socket: bad path");
        return false;
    }

    ::unlink(path);   // 上次异常退出可能留下套接字文件

    const int fd = ::socket(AF_UNIX, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    if (fd < 0)
    {
        DUST_LOG_ERR("shell socket: socket() failed errno=%d", errno);
        return false;
    }

    sockaddr_un address {};
    address.sun_family = AF_UNIX;
    std::strncpy(address.sun_path, path, sizeof(address.sun_path) - 1);

    if (::bind(fd, reinterpret_cast<sockaddr*>(&address), sizeof(address)) < 0)
    {
        DUST_LOG_ERR("shell socket: bind(%s) failed errno=%d", path, errno);
        ::close(fd);
        return false;
    }

    if (::chmod(path, S_IRUSR | S_IWUSR) != 0)
    {
        DUST_LOG_WRN("shell socket: chmod(%s) failed errno=%d", path, errno);
    }

    // run.sh 会 sudo 提权，套接字默认属于 root：改回启动它的那个用户，否则只有 root 能连
    const char* sudo_uid = ::getenv("SUDO_UID");
    const char* sudo_gid = ::getenv("SUDO_GID");
    if (sudo_uid != nullptr && sudo_gid != nullptr)
    {
        const auto uid = static_cast<uid_t>(std::atoi(sudo_uid));
        const auto gid = static_cast<gid_t>(std::atoi(sudo_gid));

        if (::chown(path, uid, gid) != 0)
        {
            DUST_LOG_WRN("shell socket: chown(%s) to %s:%s failed errno=%d", path, sudo_uid, sudo_gid, errno);
        }
        else
        {
            DUST_LOG_INF("shell socket owner: %s:%s", sudo_uid, sudo_gid);
        }
    }

    if (::listen(fd, 1) < 0)
    {
        DUST_LOG_ERR("shell socket: listen failed errno=%d", errno);
        ::close(fd);
        ::unlink(path);
        return false;
    }

    listen_fd_ = fd;
    std::strncpy(path_, path, sizeof(path_) - 1);

    DUST_LOG_INF("shell socket listening: %s", path_);

    return true;
}

/**
 * @brief 关连接、关监听并删除套接字文件
 */
void SocketInput::Close()
{
    if (client_fd_ >= 0)
    {
        ::close(client_fd_);
        client_fd_ = -1;
    }

    if (listen_fd_ >= 0)
    {
        ::close(listen_fd_);
        listen_fd_ = -1;
    }

    if (path_[0] != '\0')
    {
        ::unlink(path_);
        DUST_LOG_INF("shell socket closed: %s", path_);
        path_[0] = '\0';
    }
}

/**
 * @brief 监听描述符，未启用为 -1
 */
int SocketInput::ListenFd() const
{
    return listen_fd_;
}

/**
 * @brief 客户端描述符，无连接为 -1
 */
int SocketInput::ClientFd() const
{
    return client_fd_;
}

/**
 * @brief 接受一个连接；已有连接时先断旧连接（单客户端）
 */
void SocketInput::AcceptReady()
{
    if (listen_fd_ < 0)
    {
        return;
    }

    const int fd = ::accept(listen_fd_, nullptr, nullptr);
    if (fd < 0)
    {
        return;
    }

    if (client_fd_ >= 0)
    {
        DUST_LOG_WRN("shell socket: client replaced");
        ::close(client_fd_);
    }

    client_fd_ = fd;

    DUST_LOG_INF("shell socket client connected");
}

/**
 * @brief 读客户端字节；读到 0 或出错即认为断线并关掉连接
 *
 * @param buffer 输出缓冲
 * @param size   缓冲长度
 * @return 读到的字节数；0 = 本次没有数据或已断线
 */
size_t SocketInput::ReadReady(char* buffer, size_t size)
{
    if (client_fd_ < 0)
    {
        return 0;
    }

    const auto count = ::read(client_fd_, buffer, size);

    if (count > 0)
    {
        return static_cast<size_t>(count);
    }

    if (count == 0 || (errno != EINTR && errno != EAGAIN && errno != EWOULDBLOCK))
    {
        ::close(client_fd_);
        client_fd_ = -1;
        DUST_LOG_INF("shell socket client disconnected");
    }

    return 0;
}

} // namespace debug
