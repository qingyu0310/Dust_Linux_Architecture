/**
 * @file imu_config.hpp
 * @author qingyu
 * @brief IMU YAML 零偏参数加载接口
 * @version 1.0
 * @date 2026-12-22
 *
 * @copyright Copyright (c) 2026
 */

#pragma once

#include "modules/imu/imu.hpp"

namespace thread::imu
{

/**
 * @brief 从 project/thread/imu/imu.yaml 加载陀螺仪/加速度计零偏
 */
void LoadConfigFromYaml(modules::imu::ImuOffsetData& offset);

} // namespace thread::imu
