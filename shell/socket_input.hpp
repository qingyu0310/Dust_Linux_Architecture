/**
 * @file socket_input.hpp
 * @author qingyu
 * @brief 调试台套接字输入源：外部进程连上后写命令行，与 stdin 共用同一命令分派
 * @version 0.2
 * @date 2026-12-10
 *
 * @copyright Copyright (c) 2026
 *
 * 只负责"把外部字节搬进 shell"：建监听套接字、接受连接、读字节。
 * 行缓冲、编辑与命令分派仍由 Shell 负责，因此外部脚本拿到的是**与终端同一套命令**。
 *
 * 单客户端：新连接顶掉旧连接，断线不影响 shell（少一个输入源而已）。
 * 命令响应走 stdout 日志，不回套接字（要读回结果就把 stdout 落盘，见规划 §7-D）。
 */

#pragma once

#include <cstddef>
#include <cstdint>

namespace debug
{

/**
 * @brief Unix 域套接字输入源（服务端）
 */
class SocketInput
{
public:
    bool Init(const char* path);    // 建监听套接字并置权限 0600；失败返回 false
    void Close();                   // 关连接与监听，删除套接字文件

    int ListenFd() const;           // 监听描述符；-1 = 未启用
    int ClientFd() const;           // 客户端描述符；-1 = 无连接

    void   AcceptReady();                       	// 监听口就绪：接受连接（顶掉旧连接）
    size_t ReadReady(char* buffer, size_t size);   	// 客户端口就绪：读字节，返回条数；断线返回 0

private:
    int  listen_fd_ = -1;           // 监听描述符
    int  client_fd_ = -1;           // 客户端描述符
    char path_[108] {};             // 套接字路径（sun_path 上限）
};

} // namespace debug
