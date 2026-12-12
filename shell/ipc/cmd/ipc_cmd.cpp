/**
 * @file ipc_cmd.cpp
 * @author qingyu
 * @brief [① 本地命令层] ipc 管理命令族 — ipc status / kick
 * @version 0.1
 * @date 2026-12-12
 *
 * @copyright Copyright (c) 2026
 */

#include "ipc_proto.hpp"
#include "log.hpp"
#include "shell_cmd.hpp"
#include "token.hpp"

namespace debug::ipccmd
{

/**
 * @brief ipc status：打印当前外部接管状态
 * @param args 未使用
 */
static void CmdStatus(uint8_t* args)
{
    (void)args;
    ipcproto::PrintStatus();
}

/**
 * @brief ipc kick [slot|all]：强制踢出外部接管者
 * @param args 可选槽位或 all
 */
static void CmdKick(uint8_t* args)
{
    const char* target = nullptr;
    (void)NextToken(args, target);
    ipcproto::Kick(target);
}

/**
 * @brief 未命中子命令：打印用法
 * @param args 未使用
 */
static void CmdUsage(uint8_t* args)
{
    (void)args;
    Log::SendCommandLine("ipc status|kick [slot|all]");
}

/**
 * @brief ipc 命令入口（词法解析 + 查表匹配）
 * @param line 子命令参数（不含 "ipc" 前缀）
 */
void Process(uint8_t* line)
{
    static constexpr SubCmdEntry kSubCmds[] = {
        {"status", CmdStatus},
        {"kick",   CmdKick  },
    };

    DispatchSubCmd(line, kSubCmds, sizeof(kSubCmds) / sizeof(kSubCmds[0]), CmdUsage);
}

} // namespace debug::ipccmd

REGISTER_SHELL_CMD("ipc", "ipc status|kick", ::debug::ipccmd::Process);
