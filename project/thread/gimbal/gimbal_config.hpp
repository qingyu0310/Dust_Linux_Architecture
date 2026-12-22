/**
 * @file gimbal_config.hpp
 * @author qingyu
 * @brief 云台 YAML 参数加载与标定落盘接口
 * @version 1.0
 * @date 2026-12-22
 *
 * @copyright Copyright (c) 2026
 */

#pragma once

#include "modules/gimbal/gimbal.hpp"

namespace thread::gimbal
{

/**
 * @brief 从 YAML 加载云台四轴零位、限位、重力补偿与电机模型参数（缺失字段保留 cfg 默认值）
 * @param cfg 待覆盖的配置结构体
 */
void LoadConfigFromYaml(modules::gimbal::GimbalManager::Config& cfg);

/**
 * @brief 标定完成后局部更新并原子写回 YAML（保留其余模型/控制参数不变）
 * @param calib 标定参数快照
 */
void SaveCalibToYaml(const modules::gimbal::GimbalManager::CalibData& calib);

} // namespace thread::gimbal
