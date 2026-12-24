/**
 * @file low_pass_filter.hpp
 * @author qingyu
 * @brief 一阶与多级串联一阶低通滤波器（临界阻尼零超调）
 * @version 1.0
 * @date 2026-12-24
 *
 * @copyright Copyright (c) 2026
 *
 */

#pragma once

#include <array>
#include <cstddef>

namespace algorithm::filter
{

/**
 * @brief 多级串联一阶低通滤波器（N 级同截止频率一阶低通串联，保证阶跃响应零超调）
 *
 * @tparam Stages 串联级数（1=普通一阶低通，2=二阶临界阻尼零超调低通）
 */
template <std::size_t Stages = 1>
class CascadeLowPass
{
public:
    static_assert(Stages >= 1, "Stages must be >= 1");

    explicit constexpr CascadeLowPass(float cutoff_hz = 5.0f) noexcept : cutoff_hz_(cutoff_hz) {}

    void SetCutoffHz(float cutoff_hz) noexcept
    {
        cutoff_hz_ = cutoff_hz;
    }

    void Reset(float value = 0.0f) noexcept
    {
        state_.fill(value);
    }

    float Update(float input, float dt) noexcept
    {
        if (cutoff_hz_ <= 0.0f || dt <= 0.0f)
        {
            return input;
        }
        const float rc    = 1.0f / (6.283185307179586f * cutoff_hz_);
        const float alpha = dt / (rc + dt);
        float       x     = input;
        for (float& s : state_)
        {
            s += alpha * (x - s);
            x  = s;
        }
        return x;
    }

private:
    float                       cutoff_hz_ = 5.0f;
    std::array<float, Stages>   state_ {};
};

using FirstOrderLowPass = CascadeLowPass<1>;

} // namespace algorithm::filter
