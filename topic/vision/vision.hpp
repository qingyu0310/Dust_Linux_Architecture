/**
 * @file vision.hpp
 * @author qingyu
 * @brief 视觉控制命令契约 —— 由 trd_vision（或 shell 变量）发布，云台/拨弹线程订阅接管
 * @version 0.1
 * @date 2026-12-22
 *
 * @copyright Copyright (c) 2026
 */

#pragma once

#include <chrono>
#include <cstdint>
#include "topic/channel.hpp"

namespace topic::vision
{

/**
 * @brief 视觉控制命令（与 mailbox_protocol.hpp 的 VisionCommand 对齐）
 */
struct Command
{
    uint32_t seq       = 0;     // 命令序号，变化表示新的一拍视觉/shell指令
    uint8_t  mode      = 0;     // 0=释放控制, 1=接管云台, 2=接管云台+拨弹
    float    yaw       = 0.0f;  // 相对 yaw 增量 (rad)
    float    yaw_vel   = 0.0f;  // rad/s
    float    yaw_acc   = 0.0f;  // rad/s^2
    float    pitch     = 0.0f;  // 相对 pitch 增量 (rad)
    float    pitch_vel = 0.0f;  // rad/s
    float    pitch_acc = 0.0f;  // rad/s^2
};

inline Channel<Command> sub_ {std::chrono::milliseconds(100)};  // 100 ms 停更自动过期释放接管

} // namespace topic::vision
