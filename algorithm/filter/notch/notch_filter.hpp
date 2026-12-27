/**
 * @file notch_filter.hpp
 * @author qingyu
 * @brief 二阶双线性变换 Biquad 陷波滤波器（Direct Form II Transposed）
 * @version 1.0
 * @date 2026-12-27
 *
 * @copyright Copyright (c) 2026
 *
 */

#pragma once

#include <cmath>

namespace alg::filter
{

/**
 * @brief 二阶 IIR 陷波滤波器
 *
 * 用于抑制固定频率的结构共振（如云台大 yaw 机械模态）；
 * center_hz <= 0 或 q <= 0 或 dt <= 0 时直通旁路。
 */
class NotchFilter
{
public:
    explicit constexpr NotchFilter(float center_hz = 0.0f, float q = 1.0f) noexcept : center_hz_(center_hz) , q_(q)
    {}

    /**
     * @brief 配置中心频率与品质因数（参数变更时标记重算系数并清零延迟状态）
     * @param center_hz 陷波中心频率 Hz（<=0 旁路）
     * @param q         品质因数（越大带宽越窄，<=0 旁路）
     */
    void Configure(float center_hz, float q) noexcept
    {
        center_hz_ = center_hz;
        q_         = q;
        ready_     = false;
        z1_        = 0.0f;
        z2_        = 0.0f;
    }

    /**
     * @brief 清零内部延迟状态，保留已配置参数（下次 Update 时按实测 dt 重算系数）
     */
    void Reset() noexcept
    {
        z1_    = 0.0f;
        z2_    = 0.0f;
        ready_ = false;
    }

    /**
     * @brief 单拍滤波更新
     * @param input 输入信号
     * @param dt    采样周期 s
     * @return 滤波后输出
     */
    float Update(float input, float dt) noexcept
    {
        if (center_hz_ <= 0.0f || q_ <= 0.0f || dt <= 0.0f)
        {
            return input;
        }

        if (!ready_)
        {
            const float w0     = 6.283185307179586f * center_hz_ * dt;
            const float alpha  = std::sin(w0) / (2.0f * q_);
            const float cs     = std::cos(w0);
            const float inv_a0 = 1.0f / (1.0f + alpha);
            b0_    = inv_a0;
            b1_    = -2.0f * cs * inv_a0;
            b2_    = inv_a0;
            a1_    = b1_;
            a2_    = (1.0f - alpha) * inv_a0;
            z1_    = 0.0f;
            z2_    = 0.0f;
            ready_ = true;
        }

        const float out = b0_ * input + z1_;
        z1_             = b1_ * input - a1_ * out + z2_;
        z2_             = b2_ * input - a2_ * out;
        return out;
    }

private:
    float center_hz_ = 0.0f;   // 陷波中心频率 Hz
    float q_         = 1.0f;   // 品质因数
    float b0_        = 1.0f;   // 前向系数 b0
    float b1_        = 0.0f;   // 前向系数 b1
    float b2_        = 0.0f;   // 前向系数 b2
    float a1_        = 0.0f;   // 反馈系数 a1
    float a2_        = 0.0f;   // 反馈系数 a2
    float z1_        = 0.0f;   // 延迟状态 z1
    float z2_        = 0.0f;   // 延迟状态 z2
    bool  ready_     = false;  // 是否已按实测 dt 计算系数
};

} // namespace alg::filter
