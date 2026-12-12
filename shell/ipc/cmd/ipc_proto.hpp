/**
 * @file ipc_proto.hpp
 * @author qingyu
 * @brief [① 准入协议层] IPC 外部输入口协议解析、查表匹配与多槽位授权状态机
 * @version 0.2
 * @date 2026-12-12
 *
 * @copyright Copyright (c) 2026
 */

#pragma once

#include <cstddef>
#include <cstdint>

namespace debug::ipcproto
{

enum class State : uint8_t
{
    Locked  = 0,   // 未授权：只允许 req / ping / bye
    Granted = 1,   // 已授权：允许执行全部 shell 命令
};

/**
 * @brief 重置所有槽位授权状态
 */
void ResetAll();

/**
 * @brief 重置指定槽位授权状态（断线时调用）
 * @param slot 客户端槽位
 */
void ResetSlot(size_t slot);

/**
 * @brief 设置当前正在处理输入的客户端槽位
 * @param slot 客户端槽位
 */
void SetActiveSlot(size_t slot);

/**
 * @brief 获取当前正在处理输入的客户端槽位
 */
size_t ActiveSlot();

/**
 * @brief 处理当前活动槽位收到的一行命令（词法解析 + 查表匹配）
 * @param line 可写行缓冲（NextToken 会原地切分）
 * @return true=已由准入协议消费（或被拦截）；false=已授权的业务命令，交由 Shell 分派
 */
bool HandleLine(uint8_t* line);

/**
 * @brief 当前活动槽位是否已允许注入
 */
bool IsGranted(size_t slot);

/**
 * @brief 获取指定槽位接管方名称（未授权时为空串）
 */
const char* Owner(size_t slot);

/**
 * @brief 供满员拒绝时使用的提示文本
 */
const char* BusyMessage();

/**
 * @brief 本机终端踢出指定槽位（或 all）并收回权限
 * @param target 空串或 "all" 踢出全部；"0".."2" 踢出指定槽
 */
void Kick(const char* target);

/**
 * @brief 输出全部槽位接管状态到命令行
 */
void PrintStatus();

} // namespace debug::ipcproto
