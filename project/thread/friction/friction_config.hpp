/**
 * @file friction_config.hpp
 * @author qingyu
 * @brief 发射机构 YAML 参数加载接口
 * @version 1.0
 * @date 2026-12-22
 *
 * @copyright Copyright (c) 2026
 */

#pragma once

#include "topic/friction/friction.hpp"

namespace thread::friction
{

/**
 * @brief 发射机构运行时参数（默认取实机辨识值，启动时由 friction.yaml 覆盖）
 */
struct FrictionParams
{
    float wheel_dir[topic::friction::kMotorSlots] { 1.0f, -1.0f };
    float j_eq_kt[topic::friction::kMotorSlots]   { 0.002317f, 0.002075f };
    float fric_b_kt[topic::friction::kMotorSlots] { 0.000363f, 0.000104f };
    float fric_c_kt[topic::friction::kMotorSlots] { 0.008624f, 0.199065f };
    float loop_wn          = 40.0f;
    float loop_zeta        = 1.0f;
    float current_max_a    = 15.0f;
    float integral_max_a   = 3.0f;
    float feeder_ready_min = 50.0f;

    float feeder_j_eq_kt   = 0.002983f;
    float feeder_fric_c_kt = 0.080312f;
    float feeder_wn        = 30.0f;
    float feeder_cur_max_a = 8.0f;
    float feeder_int_max_a = 3.0f;
};

/**
 * @brief 从 project/thread/friction/friction.yaml 加载发射机构参数
 */
void LoadConfigFromYaml(FrictionParams& params);

} // namespace thread::friction
