/**
 * @file trd_gimbal.hpp
 * @author qingyu
 * @brief 云台上位机侧参数 —— pitch 两轴配置表（yaw 暂未接入）
 * @version 0.24
 * @date 2026-12-11
 *
 * @copyright Copyright (c) 2026
 *
 * 槽位与 RxPDO / TxPDO 的云台块下标一一对应：
 * 0 大 yaw、1 小 yaw、2 上 pitch、3 下 pitch。
 * 当前只接 2/3 两个 pitch 轴；0/1 yaw 槽保留，按零力矩透传。
 */

#pragma once

#include <cstdint>
#include "modules/gimbal/gimbal.hpp"

namespace thread::gimbal
{

constexpr uint8_t kMotorCount = modules::gimbal::kSlotCount;   // 云台电机数

constexpr float   kDegToRad   = modules::gimbal::kDegToRad;    // 度 → 弧度
constexpr float   kRadToDeg   = modules::gimbal::kRadToDeg;    // 弧度 → 度
constexpr float   kControlDT  = 0.001f;                        // 控制周期 s

using Slot = modules::gimbal::Slot;

// 大 yaw 控制器参数：±40° 软限内不主动动，超限或被拨动时用 LQR + ESO(1 kHz 电机角) 回位（J≈0.114878）
constexpr modules::gimbal::BigYaw::Config kBigYawConfig
{
    { "big_yaw", -1.0f, 0.0f, 7.0f },
    { 24.00f,   2.50f    },                                     // LQR K=[角度项, 角速度项]（提高刚度，ωn≈14.5 rad/s, ζ≈0.75 防超调）
     10.0f,                                                     // eso_bandwidth rad/s（加快消静差，压稳态回位残差 <0.3°）
     8.705f,                                                    // eso_b0 = 1 / 0.114878
     0.05f,                                                     // speed_thresh
     0.05f * kDegToRad,                                         // deadband：0.05° 误差死区（紧回位）
     1.0f,                                                      // freeze_div
     58.0f,                                                     // notch_hz（对准 58 Hz 高频自激峰）
     1.2f,                                                      // notch_q（拓宽陷波覆盖 55~62 Hz 张紧模态）
     30.0f,                                                     // omega_lpf_hz（30 Hz 低通压 12-bit 量化，支撑 kd=1.90 不震荡）
     0.35f,                                                     // fric_coulomb（实测 0.35~0.38 N·m；c/ws=0.70 < kd=1.45）
     0.5f,                                                      // fric_smooth
     0.30f,                                                     // ff_vel（下调速度前馈，抑制到位前过冲）
     0.85f,                                                     // ff_react（小 yaw 反作用力矩前馈抵消）
};

// 小 yaw 控制器参数：±40° 内主导快响跟踪世界角（LQR + 温和 ESO 压残差 <0.5°，J≈0.018475）
constexpr modules::gimbal::SmallYaw::Config kSmallYawConfig
{
    { "small_yaw", 1.0f,  1.77f * kDegToRad, 7.0f },
    { 13.00f, 0.70f },                                           // LQR K=[角度项, 角速度项]（ζ≈0.71 压低阶跃超调，仍避开 13 Hz 共振）
     8.0f,                                                      // eso_bandwidth（8 rad/s：b0=54.13 已准，温和消静差不激 13 Hz）
     54.127f,                                                   // eso_b0 = 1 / 0.018475
    -45.0f * kDegToRad,
     45.0f * kDegToRad,
     0.05f,                                                     // speed_thresh
     0.05f * kDegToRad,                                         // deadband：0.05° 误差死区
     1.0f,                                                      // freeze_div：停住不降频，避免低速极限环
     0.20f,                                                     // fric_coulomb（温和补偿避免 13 Hz 同相耦合；剩余静摩擦由 ESO 补齐）
     0.8f,                                                      // fric_smooth
     0.55f,                                                     // ff_vel（目标角速度前馈，抵消 kd·ω 跟随滞后并避免阶跃过冲）
};

// 下 pitch 控制器参数：基于辨识模型 (J≈0.143, c≈1.30) 按过阻尼 ζ=1.51, ωn=15 整定
constexpr modules::gimbal::PitchDown::Config kPitchDownConfig
{
    { "down_pitch", -1.0f, -67.30f * kDegToRad, 27.0f },  		// motor：方向/零位（最低硬限位=0°）/力矩上限
     32.0f,                    									// kp（J·ωn² ≈ 32.2）
     25.0f,                    									// ki（消除静摩擦残差，防过冲）
     6.5f,                     									// kd（过阻尼，抑制下行越限）
     1.6f,                     									// i_max：积分上限 N·m（覆盖 c≈1.30 静摩擦+残余重力）
     4.0f    * kDegToRad,      									// i_separate：±4° 内才积分，大误差不累积防超调
     0.0f    * kDegToRad,      									// position_min：0°（最低硬限位）
     64.0f   * kDegToRad,      									// position_max：64°（实测最高硬限位 65.05°）
     2.0f,                     									// curve_duration：目标平滑时长 s
     1.0f    * kDegToRad,      									// reach_band：到位判据 ±1°（残差 1° 内视为完成工作）
     0.932507f,                									// gravity_cos：重力前馈 cos(q) 系数 N·m（阶段 1 辨识）
    -0.430628f,                									// gravity_sin：重力前馈 sin(q) 系数 N·m（阶段 1 辨识）
};

// 上 pitch 控制器参数：LQR + ESO（增益由 scripts/gimbal_lqr_tune.py 离线整定）
constexpr modules::gimbal::PitchUp::Config kPitchUpConfig
{
    { "up_pitch", 1.0f, 0.0f, 7.0f },   						// motor：方向/零位/力矩上限
    { 11.0f,      0.52f     },          						// LQR K=[角度项, 角速度项]（拉足阻尼 ζ≈1.03 消超调与谐振峰）
     12.0f,                             						// ESO 带宽 ωo rad/s（保持低噪声增益 ωo³/b0≈10.1 防抖）
     171.79f,                           						// eso_b0 = 1/J（J=0.005821）
    -20.0f * kDegToRad,                 						// position_min
     20.0f * kDegToRad,                 						// position_max
     0.05f,                             						// speed_thresh：|ω|<0.05 rad/s 视为停住
     0.08f * kDegToRad,                 						// deadband：0.08° 误差死区
     1.0f,                              						// freeze_div：停住时 ESO 降频倍数（1=不降频）
     0.72f,                             						// gravity_cos：重力前馈 cos(θ) N·m（按 5 角度稳态力矩实测均值 0.72 N·m）
     0.00f,                             						// gravity_sin：重力前馈 sin(θ) N·m（±10° 实测力矩基本平坦）
     0.08f,                             						// fric_coulomb：库仑摩擦前馈 N·m（c/ws=0.10 温和补偿）
     0.05f,                             						// fric_viscous：粘性摩擦前馈 N·m/(rad/s)（不抢 kd 阻尼）
     0.80f,                             						// fric_smooth：库仑平滑速度尺度 rad/s
};

// 各轴总参数 + 默认目标
constexpr modules::gimbal::GimbalManager::Config kGimbalConfig
{
    kBigYawConfig,
    kSmallYawConfig,
    kPitchUpConfig,
    kPitchDownConfig,
};

} // namespace thread::gimbal
