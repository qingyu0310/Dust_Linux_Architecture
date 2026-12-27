/**
 * @file friction_ff.hpp
 * @author qingyu
 * @brief 摩擦前馈模型：库仑 + 黏性 + Stribeck 静摩擦衰减
 * @version 1.0
 * @date 2026-12-27
 *
 * @copyright Copyright (c) 2026
 *
 */

#pragma once

#include <cmath>

namespace alg::controller
{

/**
 * @brief 库仑 + 黏性摩擦前馈：c * tanh(x / smooth) + b * x
 *
 * @param x        速度或方向驱动量（rad/s 或误差 rad）
 * @param coulomb  库仑摩擦幅值（N·m 或 A）
 * @param smooth   tanh 平滑尺度（<=0 时忽略库仑项）
 * @param viscous  黏性摩擦系数（可选，默认 0）
 * @return 前馈补偿量
 */
inline float CoulombViscousFriction(float x, float coulomb, float smooth, float viscous = 0.0f) noexcept
{
    const float fc = (smooth > 0.0f) ? (coulomb * std::tanh(x / smooth)) : 0.0f;
    return fc + viscous * x;
}

/**
 * @brief Stribeck 静/动摩擦模型参数
 */
struct StribeckParams
{
    float coulomb      = 0.0f;   // 库仑动摩擦幅值
    float static_fric  = 0.0f;   // 最大静摩擦幅值
    float dir_smooth   = 0.0f;   // 方向 tanh 平滑尺度
    float stribeck_vel = 0.0f;   // Stribeck 特征速度尺度
    float viscous      = 0.0f;   // 黏性摩擦系数
};

/**
 * @brief Stribeck 静/动摩擦前馈：[coulomb + (static - coulomb) * exp(-(omega/v_stribeck)^2)] * tanh(target/v_dir) + viscous * target
 *
 * @param target 目标速度（用于确定方向与黏性项）
 * @param omega  实测速度（用于静摩擦指数衰减）
 * @param params Stribeck 摩擦参数
 * @return 前馈补偿量
 */
inline float StribeckFriction(float target, float omega, const StribeckParams& params) noexcept
{
    const float s     = (params.dir_smooth > 0.0f) ? std::tanh(target / params.dir_smooth) : 0.0f;
    const float r     = (params.stribeck_vel > 0.0f) ? (omega / params.stribeck_vel) : 0.0f;
    const float a_eff =  params.coulomb + (params.static_fric - params.coulomb) * std::exp(-r * r);

    return a_eff * s + params.viscous * target;
}

} // namespace alg::controller
