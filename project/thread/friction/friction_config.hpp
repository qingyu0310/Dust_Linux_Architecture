/**
 * @file friction_config.hpp
 * @author qingyu
 * @brief 发射机构 YAML 参数加载接口
 * @version 2.0
 * @date 2026-12-27
 *
 * @copyright Copyright (c) 2026
 */

#pragma once

#include "modules/friction/friction.hpp"

namespace thread::friction
{

/**
 * @brief 从 project/thread/friction/friction.yaml 加载发射机构参数（缺失字段保留默认值）
 * @param cfg 待覆盖的配置结构体
 */
void LoadConfigFromYaml(modules::friction::FrictionConfig& cfg);

} // namespace thread::friction
