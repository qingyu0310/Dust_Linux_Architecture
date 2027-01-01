/**
 * @file gimbal_config.cpp
 * @author qingyu
 * @brief 云台 YAML 参数加载与标定落盘实现
 * @version 1.0
 * @date 2026-12-22
 *
 * @copyright Copyright (c) 2026
 */

#include <cmath>
#include "gimbal_config.hpp"
#include "init/config/yaml_config.hpp"
#include "log.hpp"

namespace thread::gimbal
{

using modules::gimbal::GimbalManager;
using modules::gimbal::kRadToDeg;

constexpr const char* kGimbalYamlPath = "project/thread/gimbal/gimbal.yaml";   // 与 trd_gimbal 同目录

static init::YamlConfig yaml_cfg_ {};   // 通用 YAML 配置读写器

/**
 * @brief 四舍五入保留两位小数（写回 YAML 用）
 */
static float Round2(float v)
{
    return std::round(v * 100.0f) * 0.01f;
}

/**
 * @brief 读取电机通用基础参数（方向、零位、力矩上限）
 */
static void ReadMotorBase(const char* section, modules::motor::MotorConfig& motor)
{
    yaml_cfg_.Read(section, "direction", motor.direction);
    yaml_cfg_.ReadDegToRad(section, "zero_offset_deg", motor.zero_offset);
    yaml_cfg_.Read(section, "torque_max", motor.torque_max);
}

/**
 * @brief 从 YAML 加载云台四轴参数（缺失字段保留 cfg 默认值）
 */
void LoadConfigFromYaml(GimbalManager::Config& cfg)
{
    if (!yaml_cfg_.Load(kGimbalYamlPath))
    {
        DUST_LOG_WRN("gimbal: %s not found, using compiled defaults", kGimbalYamlPath);
        return;
    }

    // 大 yaw
    ReadMotorBase("big_yaw", cfg.big_yaw.motor);

    yaml_cfg_.ReadPair("big_yaw", "lqr_k", 				cfg.big_yaw.lqr_k);

    yaml_cfg_.Read("big_yaw", "eso_bandwidth", 			cfg.big_yaw.eso_bandwidth);
    yaml_cfg_.Read("big_yaw", "eso_b0", 				cfg.big_yaw.eso_b0);
    yaml_cfg_.Read("big_yaw", "eso_leak", 				cfg.big_yaw.eso_leak);
    yaml_cfg_.Read("big_yaw", "speed_thresh", 			cfg.big_yaw.speed_thresh);

    yaml_cfg_.ReadDegToRad("big_yaw", "deadband_deg", 	cfg.big_yaw.deadband);

    yaml_cfg_.Read("big_yaw", "freeze_div", 			cfg.big_yaw.freeze_div);
    yaml_cfg_.Read("big_yaw", "notch_hz", 				cfg.big_yaw.notch_hz);
    yaml_cfg_.Read("big_yaw", "notch_q", 				cfg.big_yaw.notch_q);
    yaml_cfg_.Read("big_yaw", "omega_lpf_hz", 			cfg.big_yaw.omega_lpf_hz);
    yaml_cfg_.Read("big_yaw", "fric_coulomb", 			cfg.big_yaw.fric_coulomb);
    yaml_cfg_.Read("big_yaw", "fric_smooth", 			cfg.big_yaw.fric_smooth);
    yaml_cfg_.Read("big_yaw", "ff_vel", 				cfg.big_yaw.ff_vel);
    yaml_cfg_.Read("big_yaw", "ff_acc", 				cfg.big_yaw.ff_acc);
    yaml_cfg_.Read("big_yaw", "ff_react", 				cfg.big_yaw.ff_react);
    yaml_cfg_.Read("big_yaw", "target_vel_max", 		cfg.big_yaw.target_vel_max);
    yaml_cfg_.Read("big_yaw", "target_vel_lpf_hz", 		cfg.big_yaw.target_vel_lpf_hz);
    yaml_cfg_.Read("big_yaw", "target_acc_max", 		cfg.big_yaw.target_acc_max);
    yaml_cfg_.Read("big_yaw", "target_acc_lpf_hz", 		cfg.big_yaw.target_acc_lpf_hz);

    // 小 yaw
    ReadMotorBase("small_yaw", cfg.small_yaw.motor);

    yaml_cfg_.ReadPair("small_yaw", "lqr_k", cfg.small_yaw.lqr_k);

    yaml_cfg_.Read("small_yaw", "eso_bandwidth", 		cfg.small_yaw.eso_bandwidth);
    yaml_cfg_.Read("small_yaw", "eso_b0", 		 		cfg.small_yaw.eso_b0);
    yaml_cfg_.Read("small_yaw", "eso_leak", 	 		cfg.small_yaw.eso_leak);

    yaml_cfg_.ReadDegToRad("small_yaw", "position_min_deg", cfg.small_yaw.position_min);
    yaml_cfg_.ReadDegToRad("small_yaw", "position_max_deg", cfg.small_yaw.position_max);
    yaml_cfg_.ReadDegToRad("small_yaw", "lift_zero_deg",    cfg.lift_small_zero);

    yaml_cfg_.Read("small_yaw", "speed_thresh", 		cfg.small_yaw.speed_thresh);

    yaml_cfg_.ReadDegToRad("small_yaw", "deadband_deg", cfg.small_yaw.deadband);

    yaml_cfg_.Read("small_yaw", "freeze_div", 			cfg.small_yaw.freeze_div);
    yaml_cfg_.Read("small_yaw", "fric_coulomb", 		cfg.small_yaw.fric_coulomb);
    yaml_cfg_.Read("small_yaw", "fric_smooth", 			cfg.small_yaw.fric_smooth);
    yaml_cfg_.Read("small_yaw", "ff_vel", 				cfg.small_yaw.ff_vel);
    yaml_cfg_.Read("small_yaw", "ff_acc", 				cfg.small_yaw.ff_acc);
    yaml_cfg_.Read("small_yaw", "target_vel_max", 		cfg.small_yaw.target_vel_max);
    yaml_cfg_.Read("small_yaw", "target_vel_lpf_hz", 	cfg.small_yaw.target_vel_lpf_hz);
    yaml_cfg_.Read("small_yaw", "vision_vel_max", 		cfg.small_yaw.vision_vel_max);
    yaml_cfg_.Read("small_yaw", "vision_acc_max", 		cfg.small_yaw.vision_acc_max);

    // 上 pitch
    ReadMotorBase("up_pitch", cfg.pitch_up.motor);

    yaml_cfg_.ReadPair("up_pitch", "lqr_k", cfg.pitch_up.lqr_k);

    yaml_cfg_.Read("up_pitch", "eso_bandwidth", 		cfg.pitch_up.eso_bandwidth);
    yaml_cfg_.Read("up_pitch", "eso_b0", 				cfg.pitch_up.eso_b0);
    yaml_cfg_.Read("up_pitch", "eso_leak", 				cfg.pitch_up.eso_leak);

    yaml_cfg_.ReadDegToRad("up_pitch", "position_min_deg", cfg.pitch_up.position_min);
    yaml_cfg_.ReadDegToRad("up_pitch", "position_max_deg", cfg.pitch_up.position_max);
    yaml_cfg_.ReadDegToRad("up_pitch", "lift_down_deg",    cfg.lift_up_target);

    yaml_cfg_.Read("up_pitch", "speed_thresh", 			cfg.pitch_up.speed_thresh);

    yaml_cfg_.ReadDegToRad("up_pitch", "deadband_deg", cfg.pitch_up.deadband);

    yaml_cfg_.Read("up_pitch", "freeze_div", 			cfg.pitch_up.freeze_div);
    yaml_cfg_.Read("up_pitch", "gravity_cos", 			cfg.pitch_up.gravity_cos);
    yaml_cfg_.Read("up_pitch", "gravity_sin", 			cfg.pitch_up.gravity_sin);
    yaml_cfg_.Read("up_pitch", "fric_coulomb", 			cfg.pitch_up.fric_coulomb);
    yaml_cfg_.Read("up_pitch", "fric_viscous", 			cfg.pitch_up.fric_viscous);
    yaml_cfg_.Read("up_pitch", "fric_smooth", 			cfg.pitch_up.fric_smooth);
    yaml_cfg_.Read("up_pitch", "ff_vel", 				cfg.pitch_up.ff_vel);
    yaml_cfg_.Read("up_pitch", "ff_acc", 				cfg.pitch_up.ff_acc);
    float up_lead_ms = 0.0f;
    if (yaml_cfg_.Read("up_pitch", "ff_lead_ms", up_lead_ms))
    {
        cfg.pitch_up.ff_lead_s = up_lead_ms * 0.001f;
    }

    // 下 pitch
    ReadMotorBase("down_pitch", cfg.pitch_down.motor);

    yaml_cfg_.Read("down_pitch", "kp", 					cfg.pitch_down.kp);
    yaml_cfg_.Read("down_pitch", "ki", 					cfg.pitch_down.ki);
    yaml_cfg_.Read("down_pitch", "kd", 					cfg.pitch_down.kd);
    yaml_cfg_.Read("down_pitch", "i_max", 				cfg.pitch_down.i_max);

    yaml_cfg_.ReadDegToRad("down_pitch", "i_separate_deg", 		cfg.pitch_down.i_separate);
    yaml_cfg_.ReadDegToRad("down_pitch", "position_min_deg", 	cfg.pitch_down.position_min);
    yaml_cfg_.ReadDegToRad("down_pitch", "position_max_deg", 	cfg.pitch_down.position_max);

    yaml_cfg_.Read("down_pitch", "curve_duration", 		cfg.pitch_down.curve_duration);

    yaml_cfg_.ReadDegToRad("down_pitch", "reach_band_deg", 		cfg.pitch_down.reach_band);

    yaml_cfg_.Read("down_pitch", "gravity_cos", 		cfg.pitch_down.gravity_cos);
    yaml_cfg_.Read("down_pitch", "gravity_sin", 		cfg.pitch_down.gravity_sin);

    DUST_LOG_INF("gimbal: loaded %s (zero: big=%.2f, small=%.2f, lift_small=%.2f, down=%.2f [%.2f, %.2f] deg)",
                 kGimbalYamlPath,
                 static_cast<double>(cfg.big_yaw.motor.zero_offset * kRadToDeg),
                 static_cast<double>(cfg.small_yaw.motor.zero_offset * kRadToDeg),
                 static_cast<double>(cfg.lift_small_zero * kRadToDeg),
                 static_cast<double>(cfg.pitch_down.motor.zero_offset * kRadToDeg),
                 static_cast<double>(cfg.pitch_down.position_min * kRadToDeg),
                 static_cast<double>(cfg.pitch_down.position_max * kRadToDeg));
}

/**
 * @brief 标定完成后局部更新并原子写回 YAML（保留其余模型/控制参数不变）
 */
void SaveCalibToYaml(const GimbalManager::CalibData& calib)
{
    yaml_cfg_.Set("big_yaw",    "zero_offset_deg",  Round2(calib.big_yaw_zero_deg));
    yaml_cfg_.Set("small_yaw",  "zero_offset_deg",  Round2(calib.small_yaw_zero_deg));
    yaml_cfg_.Set("up_pitch",   "zero_offset_deg",  Round2(calib.up_pitch_zero_deg));
    yaml_cfg_.Set("down_pitch", "zero_offset_deg",  Round2(calib.down_pitch_zero_deg));
    yaml_cfg_.Set("down_pitch", "position_min_deg", Round2(calib.down_pitch_min_deg));
    yaml_cfg_.Set("down_pitch", "position_max_deg", Round2(calib.down_pitch_max_deg));
    yaml_cfg_.Set("small_yaw",  "lift_zero_deg",    Round2(calib.lift_small_zero_deg));
    yaml_cfg_.Set("up_pitch",   "lift_down_deg",    Round2(calib.lift_up_deg));

    if (yaml_cfg_.Save(kGimbalYamlPath))
    {
        DUST_LOG_INF("gimbal: saved calibration to %s", kGimbalYamlPath);
    }
}

} // namespace thread::gimbal
