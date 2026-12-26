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
    float wheel_radius_m       = 0.03f;
    float default_bullet_speed = 15.0f;
    float j_eq_kt[topic::friction::kMotorSlots]   { 0.002317f, 0.002075f };
    float fric_b_kt[topic::friction::kMotorSlots] { 0.000363f, 0.000104f };
    float fric_c_kt[topic::friction::kMotorSlots] { 0.008624f, 0.199065f };
    float loop_wn          = 60.0f;
    float loop_zeta        = 1.1f;
    float current_max_a    = 18.0f;
    float integral_max_a   = 1.5f;
    float sync_kp          = 0.03f;
    float boost_deadband   = 8.0f;
    float boost_kp         = 0.45f;
    float feeder_ready_min = 50.0f;

    float feeder_diameter_m       = 0.069f;
    float feeder_default_speed    = 0.3f;
    float feeder_feed_torque_nm   = 0.25f;
    float feeder_kt_nm_per_a      = 0.18f;
    float feeder_j_eq_kt          = 0.002983f;
    float feeder_fric_c_kt        = 0.080312f;
    float feeder_wn               = 30.0f;
    float feeder_cur_max_a        = 8.0f;
    float feeder_int_max_a        = 3.0f;
    float feeder_cur_kp           = 0.25f;
    float feeder_cur_ki           = 15.0f;
    float feeder_cur_int_max_a    = 2.0f;
    float feeder_jam_omega        = 0.5f;
    float feeder_jam_cur_a        = 3.5f;
    float feeder_jam_detect_ms    = 120.0f;
    float feeder_unjam_torque_nm  = 0.6f;
    float feeder_unjam_reverse_ms = 150.0f;
    float feeder_unjam_pause_ms   = 30.0f;
    float feeder_unjam_cooldown_ms = 250.0f;
    float feeder_slots              = 9.0f;
    float feeder_single_interval_ms = 500.0f;
    float feeder_pos_kp             = 18.0f;
    float feeder_pos_ki             = 2.0f;
    float feeder_pos_kd             = 0.8f;
    float feeder_pos_int_max        = 2.0f;
    float feeder_creep_omega        = 3.0f;
    float feeder_shot_drop_pct      = 3.0f;
};

/**
 * @brief 从 project/thread/friction/friction.yaml 加载发射机构参数
 */
void LoadConfigFromYaml(FrictionParams& params);

} // namespace thread::friction
