/**
 * @file chassis_config.cpp
 * @author qingyu
 * @brief 底盘 YAML 参数加载实现
 * @version 1.0
 * @date 2026-12-22
 *
 * @copyright Copyright (c) 2026
 */

#include "chassis_config.hpp"
#include "init/config/yaml_config.hpp"
#include "log.hpp"

namespace thread::chassis
{

constexpr const char* kChassisYamlPath = "project/thread/chassis/chassis.yaml";   // 与 trd_chassis 同目录

/**
 * @brief 从 YAML 加载底盘全部运动学、摩擦/惯量辨识与速度环参数（缺失字段保留默认值）
 */
void LoadConfigFromYaml(ChassisParams& params)
{
    init::YamlConfig yaml;
    if (!yaml.Load(kChassisYamlPath))
    {
        DUST_LOG_WRN("chassis: %s not found, using compiled defaults", kChassisYamlPath);
        return;
    }

    yaml.Read("chassis", "wheel_radius", params.wheel_radius);
    yaml.Read("chassis", "chassis_radius", params.chassis_radius);
    yaml.Read("chassis", "v_scale", params.v_scale);
    yaml.Read("chassis", "w_spin", params.w_spin);
    yaml.Read("chassis", "yaw_offset_deg", params.yaw_offset_deg);
    yaml.Read("chassis", "speed_loop_wn", params.speed_loop_wn);
    yaml.Read("chassis", "speed_loop_zeta", params.speed_loop_zeta);
    yaml.Read("chassis", "control_current_max", params.control_current_max);
    yaml.Read("chassis", "integral_current_max", params.integral_current_max);
    yaml.Read("chassis", "accel_limit", params.accel_limit);
    yaml.Read("chassis", "stop_target", params.stop_target);
    yaml.Read("chassis", "fric_smooth", params.fric_smooth);
    yaml.Read("chassis", "fric_static_smooth", params.fric_static_smooth);
    yaml.ReadArray("chassis", "fric_a", params.fric_a);
    yaml.ReadArray("chassis", "fric_b", params.fric_b);
    yaml.ReadArray("chassis", "fric_a_neg", params.fric_a_neg);
    yaml.ReadArray("chassis", "fric_b_neg", params.fric_b_neg);
    yaml.ReadArray("chassis", "fric_static", params.fric_static);
    yaml.ReadArray("chassis", "fric_static_neg", params.fric_static_neg);
    yaml.ReadArray("chassis", "j_eq", params.j_eq);

    DUST_LOG_INF("chassis: loaded %s (wn=%.1f, r=%.3f, v=%.1f, w=%.1f)",
                 kChassisYamlPath,
                 static_cast<double>(params.speed_loop_wn),
                 static_cast<double>(params.wheel_radius),
                 static_cast<double>(params.v_scale),
                 static_cast<double>(params.w_spin));
}

} // namespace thread::chassis
