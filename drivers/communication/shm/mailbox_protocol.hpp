/**
 * @file mailbox_protocol.hpp
 * @author qingyu
 * @brief 视觉进程共享内存邮箱协议（layout 3，version 0x48520003，双向 seqlock 槽）
 * @version 0.3
 * @date 2026-12-22
 *
 * @copyright Copyright (c) 2026
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace io::ethercat::protocol
{

inline constexpr std::uint32_t kVersion = 0x48520003U;  // "HR"，layout 3

/**
 * @brief 上位机 → 视觉：每个控制周期发布一次的机器人状态（32 B）
 */
struct RobotToVision
{
    float         q[4]         = {1.0F, 0.0F, 0.0F, 0.0F};  // 机体系到世界系四元数（w, x, y, z）
    float         yaw_vel      = 0.0F;                      				// yaw 角速度 rad/s
    float         pitch_vel    = 0.0F;                      				// pitch 角速度 rad/s
    float         bullet_speed = 0.0F;                      				// 保留：最近实测弹速 m/s（0=未知）
    std::uint16_t bullet_count = 0U;                        				// 保留：允许发射 17 mm 弹量
    std::uint8_t  enemy_color  = 0U;                        				// 保留：0=未知 1=红 2=蓝
    std::uint8_t  reserved     = 0U;                        				// 填充对齐，写 0
};

/**
 * @brief 视觉 → 上位机：每帧下发的云台相对增量与前馈命令（28 B）
 */
struct VisionCommand
{
    std::uint8_t mode        = 0U;               							// 0=释放控制 1=接管云台 2=接管云台+拨弹
    std::uint8_t reserved[3] = {0U, 0U, 0U};     				// 对齐保留，写 0
    float        yaw         = 0.0F;             							// 相对 yaw 增量 rad
    float        yaw_vel     = 0.0F;             							// yaw 目标角速度 rad/s
    float        yaw_acc     = 0.0F;             							// yaw 目标角加速度 rad/s^2
    float        pitch       = 0.0F;             							// 相对 pitch 增量 rad
    float        pitch_vel   = 0.0F;             							// pitch 目标角速度 rad/s
    float        pitch_acc   = 0.0F;             							// pitch 目标角加速度 rad/s^2
};

/**
 * @brief Seqlock 槽位：seq == 0 表示从未写入；偶数表示稳定可读，奇数表示正在更新
 */
template <typename T>
struct alignas(8) Slot
{
    std::uint32_t seq;       // 序列号（0=未写，偶=稳态，奇=写中）
    std::uint32_t reserved;  // 对齐保留
    T             data;      // 载荷数据
};

using RobotSlot   = Slot<RobotToVision>;
using CommandSlot = Slot<VisionCommand>;

/**
 * @brief 共享内存总布局（88 B）：协议头 + 双向 seqlock 槽
 */
struct Region
{
    std::uint32_t version;          // 固定 kVersion（0x48520003）
    std::uint32_t reserved;         // 写 0，读忽略
    RobotSlot     robot_to_vision;  // 上位机 → 视觉
    CommandSlot   vision_to_robot;  // 视觉 → 上位机
};

static_assert(std::is_standard_layout_v<RobotToVision> && std::is_trivially_copyable_v<RobotToVision>);
static_assert(std::is_standard_layout_v<VisionCommand> && std::is_trivially_copyable_v<VisionCommand>);
static_assert(std::is_standard_layout_v<RobotSlot>     && std::is_trivially_copyable_v<RobotSlot>);
static_assert(std::is_standard_layout_v<CommandSlot>   && std::is_trivially_copyable_v<CommandSlot>);
static_assert(std::is_standard_layout_v<Region>        && std::is_trivially_copyable_v<Region>);

static_assert(offsetof(RobotToVision, q)            == 0  &&
              offsetof(RobotToVision, yaw_vel)      == 16 &&
              offsetof(RobotToVision, pitch_vel)    == 20 &&
              offsetof(RobotToVision, bullet_speed) == 24 &&
              offsetof(RobotToVision, bullet_count) == 28 &&
              offsetof(RobotToVision, enemy_color)  == 30 &&
              offsetof(RobotToVision, reserved)     == 31 &&
              sizeof(RobotToVision)                 == 32);

static_assert(offsetof(VisionCommand, mode)      == 0  &&
              offsetof(VisionCommand, yaw)       == 4  &&
              offsetof(VisionCommand, yaw_vel)   == 8  &&
              offsetof(VisionCommand, yaw_acc)   == 12 &&
              offsetof(VisionCommand, pitch)     == 16 &&
              offsetof(VisionCommand, pitch_vel) == 20 &&
              offsetof(VisionCommand, pitch_acc) == 24 &&
              sizeof(VisionCommand)              == 28);

static_assert(offsetof(RobotSlot, data)   == 8 && sizeof(RobotSlot)   == 40);
static_assert(offsetof(CommandSlot, data) == 8 && sizeof(CommandSlot) == 40);

static_assert(offsetof(Region, version)         == 0  &&
              offsetof(Region, reserved)        == 4  &&
              offsetof(Region, robot_to_vision) == 8  &&
              offsetof(Region, vision_to_robot) == 48 &&
              sizeof(Region)                    == 88);

} // namespace io::ethercat::protocol
