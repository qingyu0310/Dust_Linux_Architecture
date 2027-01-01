/**
 * @file down_pitch_calib.hpp
 * @author qingyu
 * @brief 下 pitch 自动碰硬限位标定任务类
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
 * @brief 下 pitch 自动碰硬限位标定任务（先锁小 yaw 回零，再探最低/最高限位并设最低点为 0°）
 */
class DownPitchCalibTask final
{
public:
    /**
     * @brief 单拍步进结果
     */
    struct StepResult
    {
        bool finished    = false;   // 标定已结束（正常完成或异常中止）
        bool calib_dirty = false;   // 本拍更新了零偏与限位，需落盘 YAML
        bool reset_coop  = false;   // 正常完成后需复位协同器
    };

    /**
     * @brief 执行一拍下 pitch 标定
     * @param small_park 标定期间小 yaw 停靠角 rad（避机械干涉用）
     */
    StepResult Step(const TickContext& ctx, GimbalAxes& axes, TickOutput& out, float small_park = 0.0f);

    /**
     * @brief 非标定模式时清理激活状态
     * @return true=原本在标定并已中止清理
     */
    bool Cleanup(bool keep_active, PitchDown& pitch_down);

    /**
     * @brief 复位内部状态
     */
    void Reset();

private:
    enum class Phase : uint8_t
    {
        Idle         = 0,   // 未在标定
        WaitSmallYaw = 1,   // 先等小 yaw 回零
        SeekNeg      = 2,   // 慢速下行碰最低硬限位（设为 0°）
        SeekPos      = 3,   // 慢速上行碰最高硬限位
        ReturnTarget = 4,   // 平滑回到当前 lift_cmd 目标角后退出
    };

    Phase phase_       = Phase::Idle;
    float big_lock_    = 0.0f;   // 标定期间锁定的大 yaw 关节角 rad
    float target_      = 0.0f;   // 平滑目标角 rad
    float timer_       = 0.0f;   // 当前阶段总计时 s
    float stall_timer_ = 0.0f;   // 顶住限位零速保持计时 s
    float neg_raw_     = 0.0f;   // 最低限位原始电机角 rad
    float pos_raw_     = 0.0f;   // 最高限位原始电机角 rad
};

} // namespace modules::gimbal
