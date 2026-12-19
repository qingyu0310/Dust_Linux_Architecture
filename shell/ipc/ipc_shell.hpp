/**
 * @file ipc_shell.hpp
 * @author qingyu
 * @brief [门面] IPC 外部接管组装层 — 对标 Log 门面，支持最多 3 路外部进程准入与回发
 * @version 0.2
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
    static constexpr size_t kMaxClients = ipctransport::kMaxClients;                                       // 最大并发接管数

    static bool Init(const char* path)             { return ipctransport::Init(path); }                    // 建监听套接字
    static void Close()                            { ipcproto::ResetAll(); ipctransport::Close(); }        // 关会话与监听

    static int  ListenFd()                         { return ipctransport::ListenFd(); }                    // 监听描述符；-1=未启用
    static int  ClientFd(size_t slot)              { return ipctransport::ClientFd(slot); }                // 槽位描述符；-1=空闲

    static void AcceptReady()                      { ipctransport::AcceptReady(ipcproto::BusyMessage()); } // 监听就绪：有空槽接入，满员拒绝

    /**
     * @brief 槽位就绪：读字节；断线时同步复位该槽位授权状态
     */
    static size_t ReadReady(size_t slot, char* buffer, size_t size)
    {
        const size_t got = ipctransport::ReadReady(slot, buffer, size);
        if (got == 0 && ipctransport::ClientFd(slot) < 0)
        {
            ipcproto::ResetSlot(slot);
        }
        return got;
    }

    static void        SetActiveSlot(size_t slot)  { ipcproto::SetActiveSlot(slot); }                      // 标记当前正在执行命令的槽位
    static bool        HandleLine(uint8_t* line)   { return ipcproto::HandleLine(line); }                  // 准入协议处理；false=放行给 Shell
    static bool        IsGranted(size_t slot)      { return ipcproto::IsGranted(slot); }                   // 槽位是否已允许注入
    static const char* Owner(size_t slot)          { return ipcproto::Owner(slot); }                       // 槽位接管方名称

    static void SendReply(const char* line)        { ipctransport::WriteLine(ipcproto::ActiveSlot(), line); } 		// 非阻塞回发给当前槽位
    static void Kick(const char* target = nullptr) { ipcproto::Kick(target); }                             				 // 本机强制踢出并收回权限
};

} // namespace debug
