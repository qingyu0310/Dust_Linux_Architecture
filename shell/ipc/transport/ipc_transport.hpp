/**
 * @file ipc_transport.hpp
 * @author qingyu
 * @brief [传输层] IPC 套接字传输 — AF_UNIX 多客户端（上限 3 路）、满员拒绝与非阻塞回发
 * @version 0.2
 * @date 2026-12-12
 *
 * @copyright Copyright (c) 2026
 */

#pragma once

#include <cstddef>

namespace debug::ipctransport
{

static constexpr size_t kMaxClients = 3;   // 允许同时接管的外部进程上限

/**
 * @brief 初始化监听套接字（unlink 残留 → bind → chmod 0600 → chown → listen）
 * @param path 套接字路径
 * @return true=监听就绪
 */
bool Init(const char* path);

/**
 * @brief 关闭全部客户端与监听套接字，删除套接字文件
 */
void Close();

/**
 * @brief 主动断开指定槽位客户端连接
 * @param slot 客户端槽位 [0, kMaxClients)
 */
void CloseClient(size_t slot);

/**
 * @brief 监听描述符（-1=未启用）
 */
int ListenFd();

/**
 * @brief 获取指定槽位客户端描述符（-1=空闲）
 * @param slot 客户端槽位 [0, kMaxClients)
 */
int ClientFd(size_t slot);

/**
 * @brief 监听口就绪：有空槽则接入；满员则回写 busy_msg 后关闭新连接
 * @param busy_msg 满员时回发给新连接的提示（可为 nullptr）
 */
void AcceptReady(const char* busy_msg);

/**
 * @brief 指定槽位客户端口就绪：非阻塞读取字节；断线/错误返回 0 并关闭该槽位
 * @param slot   客户端槽位 [0, kMaxClients)
 * @param buffer 接收缓冲
 * @param size   缓冲容量
 * @return 实际读取字节数
 */
size_t ReadReady(size_t slot, char* buffer, size_t size);

/**
 * @brief 非阻塞向指定槽位写入数据（不阻塞 shell 线程，写满即丢弃）
 * @param slot 客户端槽位 [0, kMaxClients)
 * @param data 数据指针
 * @param size 字节数
 */
void Write(size_t slot, const char* data, size_t size);

/**
 * @brief 非阻塞向指定槽位写入一行（自动补 '\n'）
 * @param slot 客户端槽位 [0, kMaxClients)
 * @param line 行内容（不含换行）
 */
void WriteLine(size_t slot, const char* line);

} // namespace debug::ipctransport
