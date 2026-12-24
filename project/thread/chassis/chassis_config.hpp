/**
 * @file chassis_config.hpp
 * @author qingyu
 * @brief 底盘 YAML 参数加载接口
 * @version 1.0
 * @date 2026-12-22
 *
 * @copyright Copyright (c) 2026
 */

#pragma once

#include "trd_chassis.hpp"

namespace thread::chassis
{

/**
 * @brief 底盘运行时参数（默认取 trd_chassis.hpp 编译期值，启动时由 chassis.yaml 覆盖）
 */
struct ChassisParams
{
    float wheel_radius        = kWheelRadius;
    float chassis_radius      = 0.285f;
    float v_scale             = 2.0f;
    float w_spin              = 5.0f;
    float yaw_offset_deg      = 0.0f;
    float speed_loop_wn       = kSpeedLoopWn;
    float speed_loop_zeta     = kSpeedLoopZeta;
    float control_current_max = kControlCurrentMax;
    float integral_current_max = kIntegralCurrentMax;
    float accel_limit         = kAccelLimit;
    float stop_target         = kStopTarget;
    float fric_smooth         = kFricSmooth;
    float fric_static_smooth  = kFricStaticSmooth;
    float fric_a[kMotorCount]          { kFricA[0], kFricA[1], kFricA[2], kFricA[3] };
    float fric_b[kMotorCount]          { kFricB[0], kFricB[1], kFricB[2], kFricB[3] };
    float fric_a_neg[kMotorCount]      { kFricANeg[0], kFricANeg[1], kFricANeg[2], kFricANeg[3] };
    float fric_b_neg[kMotorCount]      { kFricBNeg[0], kFricBNeg[1], kFricBNeg[2], kFricBNeg[3] };
    float fric_static[kMotorCount]     { kFricStatic[0], kFricStatic[1], kFricStatic[2], kFricStatic[3] };
    float fric_static_neg[kMotorCount] { kFricStaticNeg[0], kFricStaticNeg[1], kFricStaticNeg[2], kFricStaticNeg[3] };
    float j_eq[kMotorCount]            { kJEq[0], kJEq[1], kJEq[2], kJEq[3] };
};

/**
 * @brief 从 project/thread/chassis/chassis.yaml 加载底盘参数
 */
void LoadConfigFromYaml(ChassisParams& params);

} // namespace thread::chassis
