/**
 * @file small_yaw_calib.hpp
 * @author qingyu
 * @brief 小 yaw 自动碰硬限位标定零点任务类
 * @version 1.0
 * @date 2026-12-22
 *
 * @copyright Copyright (c) 2026
 */

#pragma once

#include <cstdint>
#include "modules/gimbal/gimbal_types.hpp"

namespace modules::gimbal
{

/**
 * @brief 小 yaw 自动碰硬限位标定任务（锁大 yaw，扫两侧硬限位并回零退出）
 */
class SmallYawCalibTask final
{
public:
    /**
     * @brief 单拍步进结果
     */
    struct StepResult
    {
        bool finished    = false;   // 标定已结束（正常完成或异常中止）
        bool calib_dirty = false;   // 本拍更新了零偏参数，需落盘 YAML
        bool reset_coop  = false;   // 正常完成后需复位协同器
    };

    /**
     * @brief 执行一拍小 yaw 标定
     */
    StepResult Step(const TickContext& ctx, GimbalAxes& axes, TickOutput& out);

    /**
     * @brief 非标定模式时清理激活状态
     * @return true=原本在标定并已中止清理
     */
    bool Cleanup(bool keep_active, SmallYaw& small_yaw);

    /**
     * @brief 复位内部状态
     */
    void Reset();

private:
    enum class Phase : uint8_t
    {
        Idle       = 0,
        SeekPos    = 1,
        SeekNeg    = 2,
        ReturnZero = 3,
    };

    Phase phase_        = Phase::Idle;
    float big_target_   = 0.0f;   // 标定期间锁定的大 yaw 关节角 rad
    float small_target_ = 0.0f;   // 标定期间慢速递增的小 yaw 目标角 rad
    float timer_        = 0.0f;   // 当前阶段总计时 s
    float stall_timer_  = 0.0f;   // 顶住限位零速保持计时 s
    float pos_raw_      = 0.0f;   // 正限位原始电机角 rad
    float neg_raw_      = 0.0f;   // 负限位原始电机角 rad
};

} // namespace modules::gimbal
