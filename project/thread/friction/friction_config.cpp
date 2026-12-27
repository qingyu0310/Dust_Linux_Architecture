/**
 * @file friction_config.cpp
 * @author qingyu
 * @brief 发射机构 YAML 参数加载实现
 * @version 2.0
 * @date 2026-12-27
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
 * @brief 从 YAML 加载发射机构（摩擦轮与拨弹盘）运行时参数（缺失字段保留默认值）
 */
void LoadConfigFromYaml(modules::friction::FrictionConfig& cfg)
{
    init::YamlConfig yaml;
    if (!yaml.Load(kFrictionYamlPath))
    {
        DUST_LOG_WRN("friction: %s not found, using compiled defaults", kFrictionYamlPath);
        return;
    }

    auto& w = cfg.wheel;
    yaml.ReadArray("friction", "wheel_dir", w.wheel_dir);
    yaml.Read("friction", "wheel_radius_m", w.wheel_radius_m);
    yaml.Read("friction", "default_bullet_speed", w.default_bullet_speed);
    yaml.ReadArray("friction", "j_eq_kt", w.j_eq_kt);
    yaml.ReadArray("friction", "fric_b_kt", w.fric_b_kt);
    yaml.ReadArray("friction", "fric_c_kt", w.fric_c_kt);
    yaml.Read("friction", "loop_wn", w.loop_wn);
    yaml.Read("friction", "loop_zeta", w.loop_zeta);
    yaml.Read("friction", "current_max_a", w.current_max_a);
    yaml.Read("friction", "integral_max_a", w.integral_max_a);
    yaml.Read("friction", "sync_kp", w.sync_kp);
    yaml.Read("friction", "boost_deadband", w.boost_deadband);
    yaml.Read("friction", "boost_kp", w.boost_kp);
    yaml.Read("friction", "feeder_ready_min", w.feeder_ready_min);

    auto& f = cfg.feeder;
    yaml.Read("feeder", "diameter_m", f.diameter_m);
    yaml.Read("feeder", "default_speed", f.default_speed);
    yaml.Read("feeder", "feed_torque_nm", f.feed_torque_nm);
    yaml.Read("feeder", "kt_nm_per_a", f.kt_nm_per_a);
    yaml.Read("feeder", "fric_c_kt", f.fric_c_kt);
    yaml.Read("feeder", "cur_max_a", f.cur_max_a);
    yaml.Read("feeder", "jam_omega", f.jam_omega);
    yaml.Read("feeder", "jam_cur_a", f.jam_cur_a);
    yaml.Read("feeder", "jam_detect_ms", f.jam_detect_ms);
    yaml.Read("feeder", "unjam_torque_nm", f.unjam_torque_nm);
    yaml.Read("feeder", "unjam_reverse_ms", f.unjam_reverse_ms);
    yaml.Read("feeder", "unjam_pause_ms", f.unjam_pause_ms);
    yaml.Read("feeder", "unjam_cooldown_ms", f.unjam_cooldown_ms);
    yaml.Read("feeder", "slots", f.slots);
    yaml.Read("feeder", "single_interval_ms", f.single_interval_ms);
    yaml.Read("feeder", "pos_kp", f.pos_kp);
    yaml.Read("feeder", "pos_ki", f.pos_ki);
    yaml.Read("feeder", "pos_kd", f.pos_kd);
    yaml.Read("feeder", "pos_int_max", f.pos_int_max);
    yaml.Read("feeder", "creep_omega", f.creep_omega);
    yaml.Read("feeder", "shot_drop_pct", f.shot_drop_pct);

    DUST_LOG_INF("friction: loaded %s (wn=%.1f, burst_tau=%.2f Nm, slots=%.0f)",
                 kFrictionYamlPath,
                 static_cast<double>(w.loop_wn),
                 static_cast<double>(f.feed_torque_nm),
                 static_cast<double>(f.slots));
}

} // namespace thread::friction
