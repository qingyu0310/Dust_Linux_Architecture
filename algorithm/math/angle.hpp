/**
 * @file angle.hpp
 * @author qingyu
 * @brief 角度工具：弧度归一化和最短角差
 * @version 0.1
 * @date 2026-10-08
 *
 * @copyright Copyright (c) 2026
 */

#pragma once

#include <cmath>

namespace alg::math {

/**
 * @brief 弧度归一化到 [-pi, pi]
 *
 * @param radian 任意弧度
 * @return double 归一化后的弧度
 *
 * @note 对齐 Dust_SentinelRobot-main::normalize_pi
 */
inline double normalize_radian_pm_pi(double radian)
{
    radian = std::fmod(radian, 2.0 * M_PI);
    if (radian > M_PI)
    {
        radian -= 2.0 * M_PI;
    }
    else if (radian < -M_PI)
    {
        radian += 2.0 * M_PI;
    }
    return radian;
}

/**
 * @brief 返回 current - target 的最短角差
 *
 * @param current_radian 当前角
 * @param target_radian 目标角
 * @return double 落在 [-pi, pi] 的角差
 *
 * @note 对齐 Dust_SentinelRobot-main::CalcYawError
 */
inline double radian_error_pm_pi(double current_radian, double target_radian)
{
    double error = current_radian - target_radian;
    while (error > M_PI)
    {
        error -= 2.0 * M_PI;
    }
    while (error < -M_PI)
    {
        error += 2.0 * M_PI;
    }
    return error;
}

/**
 * @brief 多圈角度连续解卷器：把 [-pi, pi] 周期角展开为无跳变的连续弧度
 */
class AngleUnwrapper
{
public:
    void Reset() noexcept
    {
        prev_      = 0.0f;
        unwrapped_ = 0.0f;
        ready_     = false;
    }

    /**
     * @brief 输入当前周期角（rad），返回连续解卷角（rad）
     */
    float Update(float angle_rad) noexcept
    {
        if (!ready_)
        {
            prev_      = angle_rad;
            unwrapped_ = angle_rad;
            ready_     = true;
            return unwrapped_;
        }
        unwrapped_ += static_cast<float>(normalize_radian_pm_pi(static_cast<double>(angle_rad - prev_)));
        prev_       = angle_rad;
        return unwrapped_;
    }

    float Value() const noexcept { return unwrapped_; }
    bool  Ready() const noexcept { return ready_; }

private:
    float prev_      = 0.0f;
    float unwrapped_ = 0.0f;
    bool  ready_     = false;
};

} // namespace alg::math
