/**
 * @file normal_coop.hpp
 * @author qingyu
 * @brief 云台正常双 yaw 协同与抬升/下降零位门禁任务类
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
 * @brief 正常双 yaw 协同 + 抬升/下降零位门禁任务
 */
class NormalCoopTask final
{
public:
    /**
     * @brief 执行一拍正常双 yaw 协同与抬升门禁
     */
    void Step(TickContext& ctx, GimbalAxes& axes, TickOutput& out);

    /**
     * @brief 设置世界 yaw 目标角（仅协同器已就绪时生效）
     */
    void SetWorldTarget(float rad)
    {
        yaw_coop_.SetWorldTarget(rad);
    }

    /**
     * @brief 清除抬升等待保持标志
     */
    void ClearLiftHold()
    {
        lift_hold_valid_ = false;
    }

    /**
     * @brief 设置抬升/下降时小 yaw 目标停靠角（rad，避机械干涉用，不改小 yaw 零偏）
     */
    void SetLiftSmallZero(float rad)
    {
        lift_small_zero_ = rad;
    }

    /**
     * @brief 读取抬升/下降时小 yaw 目标停靠角（rad）
     */
    float LiftSmallZero() const
    {
        return lift_small_zero_;
    }

    /**
     * @brief 复位协同器与抬升保持状态
     */
    void Reset()
    {
        yaw_coop_.Reset();
        lift_hold_valid_   = false;
        small_park_active_ = false;
    }

private:
    YawCoop yaw_coop_          {};      // 大小 yaw 协同分配器（小 yaw 优先）
    bool    lift_hold_valid_   = false; // 等待小 yaw 到停靠角期间是否已锁存下 pitch 当前角度
    float   lift_hold_pos_     = 0.0f;  // 等待期间下 pitch 保持角 rad
    float   lift_small_zero_   = 0.0f;  // 抬升/下降时小 yaw 目标停靠角 rad（避干涉用）
    bool    small_park_active_ = false; // 是否处于锁大 yaw、小 yaw 自行回停靠角阶段
    float   park_big_lock_     = 0.0f;  // 抬升/下降期间锁定的大 yaw 关节角 rad
};

} // namespace modules::gimbal
