/**
 * @file pitch_up.hpp
 * @author qingyu
 * @brief 上 pitch 力矩律：俯仰角误差 → LQR + 三阶 LESO + 限位单向（关节系）
 * @version 2.0
 * @date 2026-12-11
 *
 * @copyright Copyright (c) 2026
 *
 * 结构（见 doc/pitch_up改LQR_ESO实现规划.md）：
 *
 *   量测取上位机解算出的 attitude.pitch（度→rad），不解四元数
 *   误差 e = wrap(θ − target)
 *   ESO（alg::observer::Eso<3>）用上一拍**实际发出**的力矩估计总扰动（重力/摩擦/偏置）
 *   LQR（alg::lqr::Lqr<2,1>）按 K=[角度项, 角速度项] 出力，再减去 ẑ₃/b0
 *
 * 三条写死的约定：
 *   1. 显式叠加重力与摩擦（库仑+粘性）前馈，ESO 的 ẑ₃ 只负责补偿残余扰动；
 *   2. ESO 的输入是上一拍限幅后扣除显式前馈的力矩（torque - (gravity + fric)），从而只估计残余扰动；
 *   3. Reset() 连 ESO 状态一起清。
 *
 * 安装方向/零位由父类处理；本轴方向与关节系一致、零位为 0。
 */

#pragma once

#include <algorithm>
#include <cmath>
#include <Eigen/Dense>
#include "algorithm/controller/feedforward/friction_ff.hpp"
#include "algorithm/controller/lqr/lqr.hpp"
#include "algorithm/filter/low_pass/low_pass_filter.hpp"
#include "algorithm/math/angle.hpp"
#include "algorithm/observer/eso/eso.hpp"
#include "modules/motor/dm_motor.hpp"

namespace modules::gimbal
{

/**
 * @brief 上 pitch 每拍额外输入
 */
struct PitchUpInput
{
    float imu_pitch   = 0.0f;   // 当前俯仰角 rad
    float pitch_omega = 0.0f;   // 俯仰角速度 rad/s（IMU gyro_y，无电机 4 帧 ZOH 延时）
    float target      = 0.0f;   // 目标俯仰角 rad
    float vision_vel  = 0.0f;   // 视觉目标角速度前馈 rad/s
    float vision_acc  = 0.0f;   // 视觉目标角加速度前馈 rad/s²
};

/**
 * @brief 上 pitch 控制器：姿态角误差 + LQR + LESO + 限位单向出力
 */
class PitchUp : public motor::DmMotor<PitchUp, PitchUpInput>
{
public:
    /**
     * @brief 配置
     */
    struct Config
    {
        motor::MotorConfig motor;         // name / direction / zero_offset / torque_max
        float lqr_k[2];                   // LQR 增益 K=[角度项, 角速度项]（离线由 scripts/gimbal_lqr_tune.py 导出）
        float eso_bandwidth;              // LESO 带宽 ωo rad/s（β 由 Eso<3> 内部按二项式 C(3,i)·ωo^i 生成）
        float eso_b0;                     // 控制增益 1/J
        float eso_leak     = 0.0f;        // LESO 扰动泄漏系数 1/s（>0 为 Leaky ESO）
        float position_min;               // 俯仰角下限 rad
        float position_max;               // 俯仰角上限 rad
        float speed_thresh;               // 零速判据 rad/s：|ω| 低于它视为停住（冻结 ESO）
        float deadband;                   // 角度误差死区 rad：进死区不出力，吞掉残余静摩擦
        float freeze_div;                 // 停住时 ESO 降频倍数：每 N 拍更新一次
        float gravity_cos  = 0.0f;        // 重力前馈 cos(θ) 系数 N·m
        float gravity_sin  = 0.0f;        // 重力前馈 sin(θ) 系数 N·m
        float fric_coulomb = 0.0f;        // 库仑摩擦前馈 N·m
        float fric_viscous = 0.0f;        // 粘性摩擦前馈 N·m/(rad/s)
        float fric_smooth  = 0.5f;        // 库仑摩擦平滑速度尺度 rad/s
        float ff_vel       = 0.65f;       // 目标角速度前馈 N·m/(rad/s)（抵消 kd·ω 跟随滞后）
        float ff_acc       = 1.0f;        // 角加速度前馈比例（乘以 vision_acc / eso_b0 = J·α）
        float ff_lead_s    = 0.0f;        // 视觉速度超前补偿时间 s（直接抵消辨识出的闭环滞后，如 0.025~0.045）
    };

    void Init(const Config& config)
    {
        config_ = config;
        Configure(config.motor);

        // LQR 只灌离线算好的增益，1 kHz 线程里不解 Riccati
        Eigen::Matrix<float, 1, 2> gain;
        gain << config.lqr_k[0], config.lqr_k[1];
        lqr_.SetGain(gain);

        Reset();
    }

    void OnReset()
    {
        eso_.Reset();          		// 清 z1..z3：重新使能时不让旧扰动直接打进力矩
        last_eso_u_       = 0.0f;
        last_error_       = 0.0f;
        last_disturbance_ = 0.0f;
        standstill_div_   = 0.0f;
        vis_vel_lpf_.Reset(0.0f);
        vis_acc_lpf_.Reset(0.0f);
    }

    /**
     * @brief 关节系控制律
     * @param joint 关节系量测（本轴只用角速度）
     * @param in    IMU 俯仰角 + 目标角
     * @param dt    控制周期 s
     * @return 关节系目标力矩 N·m
     */
    float OnCompute(const motor::Joint& joint, const PitchUpInput& in, float dt)
    {
        (void)joint;
        const float now = in.imu_pitch;

        // ESO：dt 在首次调用时按实测值固定（Eso 的 dt 是 Init 参数，之后不再变）
        if (!eso_ready_)
        {
            eso_.Init(config_.eso_bandwidth, dt, config_.eso_b0, config_.eso_leak);
            eso_ready_ = true;
        }

        // 停住时 ESO 降频：使用无延时的 IMU 俯仰角速度判据
        const float omega      = in.pitch_omega;
        const bool  standstill = std::fabs(omega) < config_.speed_thresh;

        float disturbance = 0.0f;
        if (!standstill || ++standstill_div_ >= config_.freeze_div)
        {
            standstill_div_ = 0.0f;
            disturbance = eso_.Update(now, last_eso_u_);
        }
        else
        {
            disturbance = eso_.GetDisturbance();
        }

        const float v_vis = vis_vel_lpf_.Update(std::clamp(in.vision_vel, -10.0f, 10.0f), dt);
        const float a_vis = vis_acc_lpf_.Update(std::clamp(in.vision_acc, -50.0f, 50.0f), dt);
        const float target_lead = in.target + std::clamp(config_.ff_lead_s, 0.0f, 0.08f) * v_vis;

        float error = static_cast<float>(alg::math::normalize_radian_pm_pi(static_cast<double>(now - target_lead)));

        if (std::fabs(error) <= config_.deadband)
        {
            error = 0.0f;   // 死区：吞掉残余静摩擦，避免在目标附近来回推
        }

        alg::lqr::Lqr<2, 1>::State state;
        state << error, omega;

        const float gravity = config_.gravity_cos * std::cos(now) + config_.gravity_sin * std::sin(now);
        const float fric    = alg::controller::CoulombViscousFriction(omega, config_.fric_coulomb, config_.fric_smooth, config_.fric_viscous);
        const float ff      = gravity + fric;

        const float vel_ff = config_.ff_vel * v_vis;
        const float acc_ff = (config_.eso_b0 > 0.0f) ? (config_.ff_acc * a_vis / config_.eso_b0) : 0.0f;

        float torque = lqr_.Calc(state)(0, 0) - disturbance / config_.eso_b0 + ff + vel_ff + acc_ff;
        torque = Clamp(torque);

        // 压在限位上还往外推：本拍不出力并清环（含 ESO）
        if (PushingOutOfLimit(now, torque, config_.position_min, config_.position_max))
        {
            Reset();

            return 0.0f;
        }

        last_eso_u_       = torque - ff;
        last_error_       = error;
        last_disturbance_ = disturbance;

        return torque;   // 本轴方向与关节系一致，不取反
    }

    float LastError()       const { return last_error_; }        // 本拍角度误差 rad（诊断用）
    float LastDisturbance() const { return last_disturbance_; }  // 本拍 ESO 扰动估计 rad/s²（诊断用）
    void SetFeedforward(float ff_vel, float ff_acc)
    {
        if (std::isfinite(ff_vel))
        {
            config_.ff_vel = std::clamp(ff_vel, 0.0f, 1.5f);
        }
        if (std::isfinite(ff_acc))
        {
            config_.ff_acc = std::clamp(ff_acc, 0.0f, 5.0f);
        }
    }
    void SetLeadTime(float lead_s)
    {
        if (std::isfinite(lead_s))
        {
            config_.ff_lead_s = std::clamp(lead_s, 0.0f, 0.08f);
        }
    }

private:
    Config                config_ {};           	 	// 静态配置，Init 后不变
    alg::lqr::Lqr<2, 1>   lqr_ {};              	 	// 反馈增益（离线整定）
    alg::observer::Eso<3> eso_ {};              	 	// 三阶 LESO：θ / θ̇ / 总扰动

    float                 last_eso_u_       = 0.0f;  	// ESO 用的上一拍扣除显式前馈后的实际力矩
    float                 last_error_       = 0.0f;  	// 本拍角度误差（诊断）
    float                 last_disturbance_ = 0.0f;  	// 本拍 ESO 扰动估计（诊断）
    bool                  eso_ready_        = false; 	// ESO 是否已按实测 dt 初始化
    float                 standstill_div_   = 0.0f;  	// 停住时的降频计数
    alg::filter::FirstOrderLowPass vis_vel_lpf_ {12.0f}; // 视觉速度前馈低通（滤除高频耦合噪声）
    alg::filter::FirstOrderLowPass vis_acc_lpf_ {10.0f}; // 视觉加速度前馈低通（切断 6.8/28 Hz 正反馈）
};

} // namespace modules::gimbal
