/**
 * @file curve.hpp
 * @author qingyu
 * @brief 五次多项式目标曲线：把阶跃目标平滑成位置/速度/加速度连续的参考
 * @version 0.2
 * @date 2026-12-11
 *
 * @copyright Copyright (c) 2026
 */

#pragma once

#include <algorithm>

namespace algorithm::trajectory
{

/**
 * @brief 五次多项式目标曲线：按设置的平滑时长把目标角平滑成参考角，
 *        重规划时保持参考角及其一、二阶导数连续
 */
class Curve
{
public:
    /**
     * @brief 设置平滑时长并清空曲线状态
     * @param duration 平滑时长 s
     */
    void Init(float duration)
    {
        duration_ = duration;

        Reset();
    }

    /**
     * @brief 平滑一拍
     *
     * 首次运行时以当前角起步、直接输出当前角；目标角变化时按当前参考角的
     * 位置与一、二阶导数重算系数；走满时长后停在目标角上。
     *
     * @param target 目标角 rad
     * @param now    当前关节角 rad，首次运行时作为曲线起点
     * @param dt     本拍时间 s
     * @return 平滑后的参考角 rad
     */
    float Update(float target, float now, float dt)
    {
        if (!initialized_)
        {
            position_       = now;
            target_         = now;
            coefficient_[0] = now;
            initialized_    = true;
        }

        if (target != target_)
        {
            const float delta        = target - position_;
            const float velocity     = velocity_ * duration_;
            const float acceleration = acceleration_ * duration_ * duration_;

            coefficient_[0] = position_;
            coefficient_[1] = velocity;
            coefficient_[2] =  0.5f * acceleration;
            coefficient_[3] =  10.0f * delta - 6.0f * velocity - 1.5f * acceleration;
            coefficient_[4] = -15.0f * delta + 8.0f * velocity + 1.5f * acceleration;
            coefficient_[5] =   6.0f * delta - 3.0f * velocity - 0.5f * acceleration;

            target_  = target;
            elapsed_ = 0.0f;
        }

        elapsed_ = std::min(elapsed_ + dt, duration_);

        if (elapsed_ >= duration_)
        {
            position_     = target_;
            velocity_     = 0.0f;
            acceleration_ = 0.0f;

            return position_;
        }

        const float u = elapsed_ / duration_;

        position_     =  coefficient_[0] + u * (coefficient_[1] + u * (coefficient_[2] + u * (coefficient_[3] + u * (coefficient_[4] + u * coefficient_[5]))));
        velocity_     = (coefficient_[1] + u * (2.0f * coefficient_[2] + u * (3.0f * coefficient_[3] + u * (4.0f * coefficient_[4] + u * 5.0f * coefficient_[5])))) / duration_;
        acceleration_ = (2.0f * coefficient_[2] + u * (6.0f * coefficient_[3] + u * (12.0f * coefficient_[4] + u * 20.0f * coefficient_[5]))) / (duration_ * duration_);

        return position_;
    }

    void Reset()
    {
        position_     = 0.0f;
        velocity_     = 0.0f;
        acceleration_ = 0.0f;
        target_       = 0.0f;
        elapsed_      = 0.0f;
        initialized_  = false;

        for (float& coefficient : coefficient_)
        {
            coefficient = 0.0f;
        }
    }

private:
    float duration_     = 2.0f;   				// 平滑时长 s
    float position_     = 0.0f;   				// 参考角
    float velocity_     = 0.0f;   				// 参考角的一阶导
    float acceleration_ = 0.0f;   				// 参考角的二阶导
    float target_       = 0.0f;   				// 当前曲线的终点
    float elapsed_      = 0.0f;   				// 本段曲线已走时长
    float coefficient_[6] {};     				// 多项式系数
    bool  initialized_  = false;  				// 是否已用当前角起步
};

} // namespace algorithm::trajectory
