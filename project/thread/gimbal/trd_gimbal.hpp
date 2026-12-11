/**
 * @file trd_gimbal.hpp
 * @author qingyu
 * @brief 云台四颗达妙电机的上位机侧参数 —— 槽位与各轴控制器参数
 * @version 0.19
 * @date 2026-12-11
 *
 * @copyright Copyright (c) 2026
 *
 * 槽位与 RxPDO / TxPDO 的云台块下标一一对应：
 * 0 大 yaw、1 小 yaw、2 上 pitch、3 下 pitch。
 */

#pragma once

#include <cstdint>
#include "modules/gimbal/dm_motor_group.hpp"
#include "modules/gimbal/pitch_down.hpp"
#include "modules/gimbal/pitch_up.hpp"

namespace thread::gimbal
{

constexpr uint8_t kMotorCount = 4;                		 	// 云台电机数

constexpr float   kDegToRad   = 0.017453292519943295f;  	// 度 → 弧度
constexpr float   kRadToDeg   = 57.29577951308232f;     	// 弧度 → 度
constexpr float   kControlDT  = 0.001f;            			// 控制周期 s

/**
 * @brief 云台槽位（= PDO 云台块数组下标）
 */
enum class Slot : uint8_t
{
    BigYaw    = 0,   		// 大 yaw
    SmallYaw  = 1,   		// 小 yaw
    UpPitch   = 2,   		// 上 pitch
    DownPitch = 3,   		// 下 pitch
};

// 下 pitch 目标角默认值（度），可经 shell 变量 gimbal_target_down 修改
constexpr float kPitchDownTargetDeg = 45.0f;

// 下 pitch 控制器参数：增益照下位机，限位与零位照本机实测
constexpr modules::gimbal::PitchDown::Config kPitchDownConfig 
{
     20.0f,              						// kp
     5.0f,               						// kd
     7.0f,                						// torque_max N·m
     0.0f    * kDegToRad,    					// position_min：0°（零位系）
     80.0f   * kDegToRad,   					// position_max：80°（零位系）
    -65.40f  * kDegToRad, 						// zero_offset：基准姿态下量测角为 -65.40°，该姿态即 0°
};

// 上 pitch 目标角默认值（度），可经 shell 变量 gimbal_target_up 修改
constexpr float kPitchUpTargetDeg = 0.0f;


// 上 pitch 控制器参数：LQR + ESO（增益由 scripts/gimbal_lqr_tune.py 离线整定）
constexpr modules::gimbal::PitchUp::Config kPitchUpConfig  
{
    { 14.395659f, 0.814277f },                 // LQR K=[角度项, 角速度项]（Q=diag(800,2)、R=3）
     20.0f,                                    // ESO 带宽 ωo rad/s（β 由 Eso<3> 内部按二项式生成）
     287.109f,                                 // eso_b0 = 1/J（J=0.003483 实测辨识）
     7.0f,                                     // torque_max N·m
    -20.0f * kDegToRad,                        // position_min：-20°
     20.0f * kDegToRad,                        // position_max：20°
     0.05f,                                    // speed_thresh：|ω|<0.05 rad/s 视为停住，冻结 ESO
     0.05f * kDegToRad,                        // deadband：0.05° 误差死区
     1.0f,                                     // freeze_div：停住时 ESO 降频倍数（1=每拍更新，不降频）
};

} // namespace thread::gimbal
