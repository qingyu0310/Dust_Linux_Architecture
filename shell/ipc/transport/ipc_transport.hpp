/**
 * @file ipc_transport.hpp
 * @author qingyu
 * @brief [传输层] IPC 套接字传输 — AF_UNIX 单客户端监听、占用拒绝与非阻塞回发
 * @version 0.1
 * @date 2026-12-12
 *
 * @copyright Copyright (c) 2026
 */

#pragma once

#include <cstddef>

namespace debug::ipctransport
{

/**
 * @brief 初始化监听套接字（unlink 残留 → bind → chmod 0600 → chown → listen）
 * @param path 套接字路径
 * @return true=监听就绪
 */
bool Init(const char* path);

/**
 * @brief 关闭客户端与监听套接字，删除套接字文件
 */
void Close();

/**
 * @brief 主动断开当前客户端连接
 */
void CloseClient();

/**
 * @brief 监听描述符（-1=未启用）
 */
int ListenFd();

/**
 * @brief 当前客户端描述符（-1=无连接）
 */
int ClientFd();

/**
 * @brief 监听口就绪：无连接则接入；已有连接则回写 ERR: busy 后关闭新连接
 * @param busy_msg 已有占用时回发给新连接的提示（可为 nullptr）
 */
void AcceptReady(const char* busy_msg);

/**
 * @brief 客户端口就绪：非阻塞读取字节；断线/错误返回 0 并关闭客户端
 * @param buffer 接收缓冲
 * @param size   缓冲容量
 * @return 实际读取字节数
 */
size_t ReadReady(char* buffer, size_t size);

/**
 * @brief 非阻塞向当前客户端写入数据（不阻塞 shell 线程，写满即丢弃）
 * @param data 数据指针
 * @param size 字节数
 */
void Write(const char* data, size_t size);

/**
 * @brief 非阻塞向当前客户端写入一行（自动补 '\n'）
 * @param line 行内容（不含换行）
 */
void WriteLine(const char* line);

} // namespace debug::ipctransport
