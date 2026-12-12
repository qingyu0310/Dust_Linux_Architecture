/**
 * @file ipc_shell.hpp
 * @author qingyu
 * @brief [门面] IPC 外部接管组装层 — 对标 Log 门面，单输入口独占准入与回发
 * @version 0.1
 * @date 2026-12-12
 *
 * @copyright Copyright (c) 2026
 */

#pragma once

#include "ipc_proto.hpp"
#include "ipc_transport.hpp"
#include <cstddef>
#include <cstdint>

namespace debug
{

/**
 * @brief IPC 外部输入口门面（纯转发，无状态）
 */
class IpcShell
{
public:
    static bool Init(const char* path)       { return ipctransport::Init(path); }                              		 // 建监听套接字
    static void Close()                      { ipcproto::Reset(); ipctransport::Close(); }                      	 // 关会话与监听

    static int  ListenFd()                   { return ipctransport::ListenFd(); }                               	 // 监听描述符；-1=未启用
    static int  ClientFd()                   { return ipctransport::ClientFd(); }                               	 // 客户端描述符；-1=无连接

    static void AcceptReady()                { ipctransport::AcceptReady(ipcproto::BusyMessage()); }       // 监听就绪：空闲接入，占用拒绝

    /**
     * @brief 客户端就绪：读字节；断线时同步复位授权状态
     */
    static size_t ReadReady(char* buffer, size_t size)
    {
        const size_t got = ipctransport::ReadReady(buffer, size);
        if (got == 0 && ipctransport::ClientFd() < 0)
        {
            ipcproto::Reset();
        }
        return got;
    }

    static bool  HandleLine(uint8_t* line)   { return ipcproto::HandleLine(line); }                       		// 准入协议处理；false=放行给 Shell
    static bool  IsGranted()                 { return ipcproto::IsGranted(); }                            		// 当前是否已允许注入
    static const char* Owner()               { return ipcproto::Owner(); }                                		// 当前接管方名称

    static void SendReply(const char* line)  { ipctransport::WriteLine(line); }                                 // 非阻塞回发一行给客户端
    static void Kick()                       { ipcproto::Kick(); }                                              // 本机强制踢出并收回权限
};

} // namespace debug
