/**
 * @file ipc_proto.cpp
 * @author qingyu
 * @brief [① 准入协议层] IPC 外部命令查表匹配与独占仲裁实现
 * @version 0.1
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

static constexpr size_t kOwnerMaxLen = 32;   // 接管方名称上限（含结束符）

static State state_ = State::Locked;         // 当前授权状态（默认锁定）
static char  owner_[kOwnerMaxLen] {};        // 当前已授权接管方名称
static char  busy_msg_[64] = "ERR: busy";    // 占用拒绝提示缓存

/**
 * @brief 清空会话授权状态（必要时打印释放日志）
 * @param log_release true=若当前处于 Granted 则记录释放日志
 */
static void ClearSession(bool log_release)
{
    if (state_ == State::Granted && log_release)
    {
        DUST_LOG_INF("ipc: released by '%s'", owner_[0] != '\0' ? owner_ : "unknown");
    }

    state_    = State::Locked;
    owner_[0] = '\0';
    std::snprintf(busy_msg_, sizeof(busy_msg_), "ERR: busy");
}

/**
 * @brief req <name>：外部请求注入权限，空闲即自动允许
 * @param args 剩余参数（"<name>"）
 */
static void CmdReq(uint8_t* args)
{
    const char* name = nullptr;
    (void)NextToken(args, name);

    if (name == nullptr || name[0] == '\0')
    {
        ipctransport::WriteLine("ERR: usage: req <name>");
        return;
    }

    if (state_ == State::Granted)
    {
        if (std::strcmp(owner_, name) == 0)
        {
            ipctransport::WriteLine("OK granted");
            return;
        }
        ipctransport::WriteLine(busy_msg_);
        return;
    }

    std::strncpy(owner_, name, sizeof(owner_) - 1);
    owner_[sizeof(owner_) - 1] = '\0';
    state_ = State::Granted;
    std::snprintf(busy_msg_, sizeof(busy_msg_), "ERR: busy, owned by %s", owner_);

    DUST_LOG_INF("ipc: granted to '%s'", owner_);
    ipctransport::WriteLine("OK granted");
}

/**
 * @brief ping：链路探活
 * @param args 未使用
 */
static void CmdPing(uint8_t* args)
{
    (void)args;
    ipctransport::WriteLine("pong");
}

/**
 * @brief bye：外部主动注销接管并断开
 * @param args 未使用
 */
static void CmdBye(uint8_t* args)
{
    (void)args;
    ClearSession(true);
    ipctransport::WriteLine("OK bye");
    ipctransport::CloseClient();
}

/**
 * @brief 重置会话授权状态
 */
void Reset()
{
    ClearSession(true);
}

/**
 * @brief 处理外部输入口收到的一行命令（词法解析 + 查表匹配）
 * @param line 可写行缓冲
 * @return true=已由准入协议消费或拦截；false=已授权业务命令，交由 Shell 分派
 */
bool HandleLine(uint8_t* line)
{
    if (line == nullptr)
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

    if (state_ != State::Granted)
    {
        ipctransport::WriteLine("ERR: permission denied, send: req <name>");
        return true;
    }

    // 恢复未被 NextToken 截断的整行（只写回原长度，绝不越界 std::string 缓冲）
    const size_t raw_len = std::strlen(raw_copy);
    std::memcpy(line, raw_copy, raw_len + 1);

    return false;
}

/**
 * @brief 查询当前是否已允许注入
 * @return true=已授权
 */
bool IsGranted()
{
    return state_ == State::Granted;
}

/**
 * @brief 获取当前接管方名称
 * @return 接管方名称（未授权时为空串）
 */
const char* Owner()
{
    return owner_;
}

/**
 * @brief 获取占用拒绝提示文本
 * @return 拒绝提示字符串
 */
const char* BusyMessage()
{
    return busy_msg_;
}

/**
 * @brief 本机终端强制踢出外部接管者并收回权限
 */
void Kick()
{
    if (ipctransport::ClientFd() < 0 && state_ != State::Granted)
    {
        Log::SendCommandLine("ipc: no active client");
        return;
    }

    ipctransport::WriteLine("ERR: kicked by shell");
    ClearSession(true);
    ipctransport::CloseClient();
    Log::SendCommandLine("ipc: kicked");
}

/**
 * @brief 打印当前 IPC 接管状态
 */
void PrintStatus()
{
    char msg[96];
    if (state_ == State::Granted)
    {
        std::snprintf(msg, sizeof(msg), "ipc: granted owner=%s fd=%d", owner_, ipctransport::ClientFd());
    }
    else if (ipctransport::ClientFd() >= 0)
    {
        std::snprintf(msg, sizeof(msg), "ipc: locked (connected, waiting req) fd=%d", ipctransport::ClientFd());
    }
    else
    {
        std::snprintf(msg, sizeof(msg), "ipc: idle listen_fd=%d", ipctransport::ListenFd());
    }
    Log::SendCommandLine(msg);
}

} // namespace debug::ipcproto
