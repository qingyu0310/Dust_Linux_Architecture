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
     * @brief 复位协同器与抬升保持状态
     */
    void Reset()
    {
        yaw_coop_.Reset();
        lift_hold_valid_ = false;
    }

private:
    YawCoop yaw_coop_        {};     // 大小 yaw 协同分配器（小 yaw 优先）
    bool    lift_hold_valid_ = false; // 等待小 yaw 回零期间是否已锁存下 pitch 当前角度
    float   lift_hold_pos_   = 0.0f;  // 等待期间下 pitch 保持角 rad
};

} // namespace modules::gimbal
