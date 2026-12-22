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
    yaml.ReadArray("friction", "j_eq_kt", params.j_eq_kt);
    yaml.ReadArray("friction", "fric_b_kt", params.fric_b_kt);
    yaml.ReadArray("friction", "fric_c_kt", params.fric_c_kt);
    yaml.Read("friction", "loop_wn", params.loop_wn);
    yaml.Read("friction", "loop_zeta", params.loop_zeta);
    yaml.Read("friction", "current_max_a", params.current_max_a);
    yaml.Read("friction", "integral_max_a", params.integral_max_a);
    yaml.Read("friction", "feeder_ready_min", params.feeder_ready_min);

    yaml.Read("feeder", "j_eq_kt", params.feeder_j_eq_kt);
    yaml.Read("feeder", "fric_c_kt", params.feeder_fric_c_kt);
    yaml.Read("feeder", "wn", params.feeder_wn);
    yaml.Read("feeder", "cur_max_a", params.feeder_cur_max_a);
    yaml.Read("feeder", "int_max_a", params.feeder_int_max_a);

    DUST_LOG_INF("friction: loaded %s (wn=%.1f, feeder_wn=%.1f)",
                 kFrictionYamlPath,
                 static_cast<double>(params.loop_wn),
                 static_cast<double>(params.feeder_wn));
}

} // namespace thread::friction
