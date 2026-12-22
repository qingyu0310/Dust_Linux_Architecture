/**
 * @file solo_axis.hpp
 * @author qingyu
 * @brief 云台单轴辨识任务类（锁大 yaw 单测小 yaw / 锁小 yaw 在 0° 单测大 yaw）
 * @version 1.0
 * @date 2026-12-22
 *
 * @copyright Copyright (c) 2026
 */

#pragma once

#include "modules/gimbal/gimbal_types.hpp"

namespace modules::gimbal
{

/**
 * @brief 单轴辨识任务状态机
 */
class SoloAxisTask final
{
public:
    /**
     * @brief 单轴辨识步进返回
     */
    struct StepResult
    {
        bool  target_initialized = false;   // 首次进入模式时已把当前关节角锁存为目标角
        float init_target        = 0.0f;    // 需同步写回平台 target_ 的初始目标角 rad
    };

    /**
     * @brief 锁死大 yaw，小 yaw 脱开协同按关节角闭环
     */
    StepResult StepSmallYaw(TickContext& ctx, GimbalAxes& axes, TickOutput& out);

    /**
     * @brief 锁死小 yaw 在 0°，大 yaw 脱开协同按关节角闭环
     */
    StepResult StepBigYaw(TickContext& ctx, GimbalAxes& axes, TickOutput& out);

    /**
     * @brief 离开单轴模式时复位状态
     * @return true=原本处于激活态并已清理
     */
    bool Cleanup(bool keep_small, bool keep_big, GimbalAxes& axes);

    /**
     * @brief 全轴复位时清状态
     */
    void Reset();

private:
    bool  small_active_ = false;   // 锁大 yaw 单测小 yaw
    float big_lock_     = 0.0f;    // 单测小 yaw 期间锁定的大 yaw 关节角 rad
    bool  big_active_   = false;   // 锁小 yaw 单测大 yaw
};

} // namespace modules::gimbal
