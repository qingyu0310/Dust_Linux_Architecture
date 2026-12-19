/**
 * @file log_transport.cpp
 * @author qingyu
 * @brief [④ 发送层] DUST_LOG 终端输出后端实现 — 写 stderr 并记录首次故障
 * @version 0.4
 * @date 2026-11-25
 *
 * @copyright Copyright (c) 2026
 *
 */

#include "log_transport.hpp"
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

namespace debug
{

LogTransport::~LogTransport()
{
    if (log_fd_ >= 0)
    {
        ::close(log_fd_);
        log_fd_ = -1;
    }
}

/**
 * @brief 初始化发送状态并重新打开 /tmp/dust.log 镜像
 */
void LogTransport::Reset()
{
    error_ = 0;
    std::clearerr(stderr);

    if (log_fd_ >= 0)
    {
        ::close(log_fd_);
        log_fd_ = -1;
    }
    log_fd_ = ::open("/tmp/dust.log", O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0666);
    if (log_fd_ >= 0)
    {
        ::fchmod(log_fd_, 0666);   // sudo 运行时确保普通用户脚本可读
    }
}

/**
 * @brief 判断输出是否连接终端
 */
bool LogTransport::SupportsColor() const
{
    return ::isatty(STDERR_FILENO) != 0;
}

/**
 * @brief 保存首次故障；失效后不再反复写同一输出端
 */
bool LogTransport::Write(const char* text, size_t size)
{
    if (error_ != 0)
    {
        return false;
    }
    errno = 0;
    if (std::fwrite(text, 1, size, stderr) != size || std::fflush(stderr) != 0)
    {
        error_ = errno == 0 ? EIO : errno;
        return false;
    }
    return true;
}

/**
 * @brief 输出一帧日志
 *
 * 帧内容已是完整一行（含前缀、颜色、行尾），直接写。
 * 输入行重绘由编辑层在调用本函数前后自己处理。
 */
bool LogTransport::Send(const TxFrame& frame)
{
    const char*  text = frame.data.data();
    const size_t size = std::strlen(text);
    if (log_fd_ >= 0 && size > 0)
    {
        const ssize_t written = ::write(log_fd_, text, size);
        (void)written;
    }
    return Write(text, size);
}

} // namespace debug
