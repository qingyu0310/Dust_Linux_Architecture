/**
 * @file imu_config.cpp
 * @author qingyu
 * @brief IMU YAML 零偏参数加载实现
 * @version 1.0
 * @date 2026-12-22
 *
 * @copyright Copyright (c) 2026
 */

#include "imu_config.hpp"
#include "init/config/yaml_config.hpp"
#include "log.hpp"

namespace thread::imu
{

constexpr const char* kImuYamlPath = "project/thread/imu/imu.yaml";   // 与 trd_imu 同目录

/**
 * @brief 从 YAML 加载 IMU 陀螺仪/加速度计零偏参数（缺失字段保留默认值）
 */
void LoadConfigFromYaml(modules::imu::ImuOffsetData& offset)
{
    init::YamlConfig yaml;
    if (!yaml.Load(kImuYamlPath))
    {
        DUST_LOG_WRN("imu: %s not found, using compiled defaults", kImuYamlPath);
        return;
    }

    yaml.ReadArray("imu", "gyro_offset", offset.gyro_offset);
    yaml.ReadArray("imu", "accel_offset", offset.accel_offset);

    DUST_LOG_INF("imu: loaded %s (gyro=[%.6f, %.6f, %.6f])",
                 kImuYamlPath,
                 static_cast<double>(offset.gyro_offset[0]),
                 static_cast<double>(offset.gyro_offset[1]),
                 static_cast<double>(offset.gyro_offset[2]));
}

} // namespace thread::imu
