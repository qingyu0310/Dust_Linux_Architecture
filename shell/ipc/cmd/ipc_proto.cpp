/**
 * @file ipc_proto.cpp
 * @author qingyu
 * @brief [① 准入协议层] IPC 外部命令查表匹配与多槽位准入仲裁实现
 * @version 0.2
 * @date 2026-12-12
 *
 * @copyright Copyright (c) 2026
 */

#include "ipc_proto.hpp"
#include "ipc_transport.hpp"
#include "log.hpp"
#include "shell_cmd.hpp"
#include "token.hpp"
#include <cstdio>
#include <cstring>

namespace debug::ipcproto
{

static constexpr size_t kMaxClients  = ipctransport::kMaxClients;   // 并发接管槽位数
static constexpr size_t kOwnerMaxLen = 32;                          // 接管方名称上限（含结束符）

static State  states_[kMaxClients] {};                              // 各槽位授权状态（默认 Locked）
static char   owners_[kMaxClients][kOwnerMaxLen] {};                // 各槽位接管方名称
static size_t active_slot_ = 0;                                     // 当前正在处理命令的槽位
static char   busy_msg_[64] = "ERR: busy (max 3 clients)";          // 满员拒绝提示

/**
 * @brief 清空指定槽位授权状态（必要时打印释放日志）
 * @param slot        客户端槽位
 * @param log_release true=若当前处于 Granted 则记录释放日志
 */
static void ClearSlot(size_t slot, bool log_release)
{
    if (slot >= kMaxClients)
    {
        return;
    }

    if (states_[slot] == State::Granted && log_release)
    {
        DUST_LOG_INF("ipc: released by '%s' (slot=%u)",
                     owners_[slot][0] != '\0' ? owners_[slot] : "unknown",
                     static_cast<unsigned>(slot));
    }

    states_[slot]    = State::Locked;
    owners_[slot][0] = '\0';
}

/**
 * @brief req <name>：外部请求注入权限，当前槽位空闲即自动允许
 * @param args 剩余参数（"<name>"）
 */
static void CmdReq(uint8_t* args)
{
    const size_t slot = active_slot_;
    if (slot >= kMaxClients)
    {
        return;
    }

    const char* name = nullptr;
    (void)NextToken(args, name);

    if (name == nullptr || name[0] == '\0')
    {
        ipctransport::WriteLine(slot, "ERR: usage: req <name>");
        return;
    }

    std::strncpy(owners_[slot], name, sizeof(owners_[slot]) - 1);
    owners_[slot][sizeof(owners_[slot]) - 1] = '\0';
    states_[slot] = State::Granted;

    DUST_LOG_INF("ipc: granted to '%s' (slot=%u)", owners_[slot], static_cast<unsigned>(slot));
    ipctransport::WriteLine(slot, "OK granted");
}

/**
 * @brief ping：链路探活
 * @param args 未使用
 */
static void CmdPing(uint8_t* args)
{
    (void)args;
    ipctransport::WriteLine(active_slot_, "pong");
}

/**
 * @brief bye：外部主动注销接管并断开
 * @param args 未使用
 */
static void CmdBye(uint8_t* args)
{
    (void)args;
    const size_t slot = active_slot_;
    ClearSlot(slot, true);
    ipctransport::WriteLine(slot, "OK bye");
    ipctransport::CloseClient(slot);
}

/**
 * @brief 重置全部槽位授权状态
 */
void ResetAll()
{
    for (size_t i = 0; i < kMaxClients; ++i)
    {
        ClearSlot(i, true);
    }
}

/**
 * @brief 重置指定槽位授权状态
 * @param slot 客户端槽位
 */
void ResetSlot(size_t slot)
{
    ClearSlot(slot, true);
}

/**
 * @brief 设置当前正在处理输入的槽位
 * @param slot 客户端槽位
 */
void SetActiveSlot(size_t slot)
{
    active_slot_ = slot;
}

/**
 * @brief 获取当前正在处理输入的槽位
 * @return 槽位下标
 */
size_t ActiveSlot()
{
    return active_slot_;
}

/**
 * @brief 处理外部输入口收到的一行命令（词法解析 + 查表匹配）
 * @param line 可写行缓冲
 * @return true=已由准入协议消费或拦截；false=已授权业务命令，交由 Shell 分派
 */
bool HandleLine(uint8_t* line)
{
    if (line == nullptr || active_slot_ >= kMaxClients)
    {
        return true;
    }

    // 保留原始副本：若已授权且未命中协议控制表，需把完整行交还 Shell
    char raw_copy[256];
    std::strncpy(raw_copy, reinterpret_cast<const char*>(line), sizeof(raw_copy) - 1);
    raw_copy[sizeof(raw_copy) - 1] = '\0';

    const char* token = nullptr;
    uint8_t*    rest  = NextToken(line, token);

    static constexpr SubCmdEntry kProtoCmds[] = {
        {"req",  CmdReq },
        {"ping", CmdPing},
        {"bye",  CmdBye },
    };

    for (const auto& entry : kProtoCmds)
    {
        if (std::strcmp(token, entry.name) == 0)
        {
            entry.handler(rest);
            return true;
        }
    }

    if (states_[active_slot_] != State::Granted)
    {
        ipctransport::WriteLine(active_slot_, "ERR: permission denied, send: req <name>");
        return true;
    }

    // 恢复未被 NextToken 截断的整行（只写回原长度，绝不越界 std::string 缓冲）
    const size_t raw_len = std::strlen(raw_copy);
    std::memcpy(line, raw_copy, raw_len + 1);

    return false;
}

/**
 * @brief 查询指定槽位是否已允许注入
 * @param slot 客户端槽位
 * @return true=已授权
 */
bool IsGranted(size_t slot)
{
    return (slot < kMaxClients) && (states_[slot] == State::Granted);
}

/**
 * @brief 获取指定槽位接管方名称
 * @param slot 客户端槽位
 * @return 接管方名称（未授权时为空串）
 */
const char* Owner(size_t slot)
{
    return (slot < kMaxClients) ? owners_[slot] : "";
}

/**
 * @brief 获取满员拒绝提示文本
 * @return 拒绝提示字符串
 */
const char* BusyMessage()
{
    return busy_msg_;
}

/**
 * @brief 踢出单个槽位
 * @param slot 客户端槽位
 */
static void KickOne(size_t slot)
{
    ipctransport::WriteLine(slot, "ERR: kicked by shell");
    ClearSlot(slot, true);
    ipctransport::CloseClient(slot);
}

/**
 * @brief 本机终端强制踢出外部接管者并收回权限
 * @param target 空串/"all" 踢出全部；"0".."2" 踢出指定槽
 */
void Kick(const char* target)
{
    if (target == nullptr || target[0] == '\0' || std::strcmp(target, "all") == 0)
    {
        size_t kicked = 0;
        for (size_t i = 0; i < kMaxClients; ++i)
        {
            if (ipctransport::ClientFd(i) >= 0 || states_[i] == State::Granted)
            {
                KickOne(i);
                ++kicked;
            }
        }
        Log::SendCommandLine(kicked > 0 ? "ipc: kicked all" : "ipc: no active client");
        return;
    }

    if (target[0] >= '0' && target[0] < static_cast<char>('0' + kMaxClients) && target[1] == '\0')
    {
        const size_t slot = static_cast<size_t>(target[0] - '0');
        if (ipctransport::ClientFd(slot) >= 0 || states_[slot] == State::Granted)
        {
            KickOne(slot);
            Log::SendCommandLine("ipc: kicked");
        }
        else
        {
            Log::SendCommandLine("ipc: slot idle");
        }
        return;
    }

    Log::SendCommandLine("usage: ipc kick [slot|all]");
}

/**
 * @brief 打印全部槽位接管状态
 */
void PrintStatus()
{
    char msg[96];
    std::snprintf(msg, sizeof(msg), "ipc: listen_fd=%d max=%u",
                  ipctransport::ListenFd(), static_cast<unsigned>(kMaxClients));
    Log::SendCommandLine(msg);

    for (size_t i = 0; i < kMaxClients; ++i)
    {
        const int fd = ipctransport::ClientFd(i);
        if (states_[i] == State::Granted)
        {
            std::snprintf(msg, sizeof(msg), "  slot%u: granted owner=%s fd=%d", static_cast<unsigned>(i), owners_[i], fd);
        }
        else if (fd >= 0)
        {
            std::snprintf(msg, sizeof(msg), "  slot%u: locked (waiting req) fd=%d", static_cast<unsigned>(i), fd);
        }
        else
        {
            std::snprintf(msg, sizeof(msg), "  slot%u: idle", static_cast<unsigned>(i));
        }
        Log::SendCommandLine(msg);
    }
}

} // namespace debug::ipcproto
