/**
 * @file ipc_proto.hpp
 * @author qingyu
 * @brief [① 准入协议层] IPC 外部输入口协议解析、查表匹配与独占授权状态机
 * @version 0.1
 * @date 2026-12-12
 *
 * @copyright Copyright (c) 2026
 */

#pragma once

#include <cstdint>

namespace debug::ipcproto
{

enum class State : uint8_t
{
    Locked  = 0,   // 未授权：只允许 req / ping / bye
    Granted = 1,   // 已授权：允许执行全部 shell 命令
};

/**
 * @brief 重置会话授权状态（连接断开时调用）
 */
void Reset();

/**
 * @brief 处理外部输入口收到的一行命令（词法解析 + 查表匹配）
 * @param line 可写行缓冲（NextToken 会原地切分）
 * @return true=已由准入协议消费（或被拦截）；false=已授权的业务命令，交由 Shell 分派
 */
bool HandleLine(uint8_t* line);

/**
 * @brief 当前是否已允许注入
 */
bool IsGranted();

/**
 * @brief 当前接管方名称（未授权时为空串）
 */
const char* Owner();

/**
 * @brief 供新连接被占用时构造拒绝提示
 */
const char* BusyMessage();

/**
 * @brief 本机终端强制踢出并收回权限
 */
void Kick();

/**
 * @brief 输出当前接管状态到命令行
 */
void PrintStatus();

} // namespace debug::ipcproto
