/**
 * @file friction_config.cpp
 * @author qingyu
 * @brief 发射机构 YAML 参数加载实现
 * @version 1.0
 * @date 2026-12-22
 *
 * @copyright Copyright (c) 2026
 */

#include "friction_config.hpp"
#include "init/config/yaml_config.hpp"
#include "log.hpp"

namespace thread::friction
{

constexpr const char* kFrictionYamlPath = "project/thread/friction/friction.yaml";   // 与 trd_friction 同目录

/**
 * @brief 从 YAML 加载发射机构（摩擦轮与拨弹盘）辨识与速度环参数（缺失字段保留默认值）
 */
void LoadConfigFromYaml(FrictionParams& params)
{
    init::YamlConfig yaml;
    if (!yaml.Load(kFrictionYamlPath))
    {
        DUST_LOG_WRN("friction: %s not found, using compiled defaults", kFrictionYamlPath);
        return;
    }

    yaml.ReadArray("friction", "wheel_dir", params.wheel_dir);
    yaml.Read("friction", "wheel_radius_m", params.wheel_radius_m);
    yaml.Read("friction", "default_bullet_speed", params.default_bullet_speed);
    yaml.ReadArray("friction", "j_eq_kt", params.j_eq_kt);
    yaml.ReadArray("friction", "fric_b_kt", params.fric_b_kt);
    yaml.ReadArray("friction", "fric_c_kt", params.fric_c_kt);
    yaml.Read("friction", "loop_wn", params.loop_wn);
    yaml.Read("friction", "loop_zeta", params.loop_zeta);
    yaml.Read("friction", "current_max_a", params.current_max_a);
    yaml.Read("friction", "integral_max_a", params.integral_max_a);
    yaml.Read("friction", "sync_kp", params.sync_kp);
    yaml.Read("friction", "boost_deadband", params.boost_deadband);
    yaml.Read("friction", "boost_kp", params.boost_kp);
    yaml.Read("friction", "feeder_ready_min", params.feeder_ready_min);

    yaml.Read("feeder", "diameter_m", params.feeder_diameter_m);
    yaml.Read("feeder", "default_speed", params.feeder_default_speed);
    yaml.Read("feeder", "feed_torque_nm", params.feeder_feed_torque_nm);
    yaml.Read("feeder", "kt_nm_per_a", params.feeder_kt_nm_per_a);
    yaml.Read("feeder", "j_eq_kt", params.feeder_j_eq_kt);
    yaml.Read("feeder", "fric_c_kt", params.feeder_fric_c_kt);
    yaml.Read("feeder", "wn", params.feeder_wn);
    yaml.Read("feeder", "cur_max_a", params.feeder_cur_max_a);
    yaml.Read("feeder", "int_max_a", params.feeder_int_max_a);
    yaml.Read("feeder", "cur_kp", params.feeder_cur_kp);
    yaml.Read("feeder", "cur_ki", params.feeder_cur_ki);
    yaml.Read("feeder", "cur_int_max_a", params.feeder_cur_int_max_a);
    yaml.Read("feeder", "jam_omega", params.feeder_jam_omega);
    yaml.Read("feeder", "jam_cur_a", params.feeder_jam_cur_a);
    yaml.Read("feeder", "jam_detect_ms", params.feeder_jam_detect_ms);
    yaml.Read("feeder", "unjam_torque_nm", params.feeder_unjam_torque_nm);
    yaml.Read("feeder", "unjam_reverse_ms", params.feeder_unjam_reverse_ms);
    yaml.Read("feeder", "unjam_pause_ms", params.feeder_unjam_pause_ms);
    yaml.Read("feeder", "unjam_cooldown_ms", params.feeder_unjam_cooldown_ms);
    yaml.Read("feeder", "slots", params.feeder_slots);
    yaml.Read("feeder", "single_interval_ms", params.feeder_single_interval_ms);
    yaml.Read("feeder", "pos_kp", params.feeder_pos_kp);
    yaml.Read("feeder", "pos_ki", params.feeder_pos_ki);
    yaml.Read("feeder", "pos_kd", params.feeder_pos_kd);
    yaml.Read("feeder", "pos_int_max", params.feeder_pos_int_max);
    yaml.Read("feeder", "creep_omega", params.feeder_creep_omega);
    yaml.Read("feeder", "shot_drop_pct", params.feeder_shot_drop_pct);

    DUST_LOG_INF("friction: loaded %s (wn=%.1f, feeder_wn=%.1f)",
                 kFrictionYamlPath,
                 static_cast<double>(params.loop_wn),
                 static_cast<double>(params.feeder_wn));
}

} // namespace thread::friction
