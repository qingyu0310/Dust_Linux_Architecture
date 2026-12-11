/**
 * @file pitch_up.hpp
 * @author qingyu
 * @brief 上 pitch 力矩律：俯仰角误差 → LQR + 三阶 LESO + 限位单向
 * @version 1.1
 * @date 2026-12-11
 *
 * @copyright Copyright (c) 2026
 *
 * 结构（见 doc/pitch_up改LQR_ESO实现规划.md）：
 *
 *   本轴只做单轴运动，量测直接取上位机解算出的 attitude.pitch（度→rad），不解四元数
 *   （四元数误差的价值在多轴：无奇异、跨 ±180° 连续；单轴下 q→pitch 与用 pitch 等价）
 *   误差 e = wrap(θ − target)
 *   ESO（alg::observer::Eso<3>）用上一拍**实际发出**的力矩估计总扰动（重力/摩擦/偏置）
 *   LQR（alg::lqr::Lqr<2,1>）按 K=[角度项, 角速度项] 出力，再减去 ẑ₃/b0
 *
 * 三条写死的约定：
 *   1. **不再叠加外层重力前馈** —— ESO 的 ẑ₃ 已含重力，叠了会双补偿（仿真实测 1.88° 稳态误差）；
 *   2. ESO 的输入是上一拍限幅后的力矩，不是 LQR 原始输出；
 *   3. Reset() 连 ESO 状态一起清。
 *
 * 本轴电机反馈与输出方向都与"逆时针为正"的关节系一致，不做取反；
 * 控制量是 IMU 俯仰角（不是电机编码器角），所以不扣零位。
 */

#pragma once

#include <algorithm>
#include <cmath>
#include <Eigen/Dense>
#include "algorithm/controller/lqr/lqr.hpp"
#include "algorithm/math/angle.hpp"
#include "algorithm/observer/eso/eso.hpp"
#include "topic/ecat_rx_pdo/ecat_rx_pdo.hpp"
#include "topic/imu/imu.hpp"

namespace modules::gimbal
{

constexpr float kDegToRad = 0.017453292519943295f;   // 度 → 弧度（PDO 的 IMU 角度字段单位为度）

/**
 * @brief 上 pitch 控制器：姿态角误差 + LQR + LESO + 限位单向出力
 */
class PitchUp
{
public:
    /**
     * @brief 配置
     */
    struct Config
    {
        float lqr_k[2];        // LQR 增益 K=[角度项, 角速度项]（离线由 scripts/gimbal_lqr_tune.py 导出）
        float eso_bandwidth;   // LESO 带宽 ωo rad/s（β 由 Eso<3> 内部按二项式 C(3,i)·ωo^i 生成）
        float eso_b0;          // 控制增益 1/J
        float torque_max;      // 力矩上限 N·m
        float position_min;    // 俯仰角下限 rad
        float position_max;    // 俯仰角上限 rad
        float speed_thresh;    // 零速判据 rad/s：|ω| 低于它视为停住（冻结 ESO）
        float deadband;        // 角度误差死区 rad：进死区不出力，吞掉残余静摩擦
        float freeze_div;      // 停住时 ESO 降频倍数：每 N 拍更新一次，N 越大收敛越慢、越不爬
    };

    void Init(const Config& config)
    {
        config_ = config;

        // LQR 只灌离线算好的增益，1 kHz 线程里不解 Riccati
        Eigen::Matrix<float, 1, 2> gain;
        gain << config.lqr_k[0], config.lqr_k[1];
        lqr_.SetGain(gain);

        Reset();
    }

    /**
     * @brief 单拍：IMU 反馈 + 本槽电机反馈 + 目标俯仰角 → 本槽目标力矩
     *
     * 姿态由四元数解算，LQR 出力后减去 ESO 估计的扰动；
     * 任一输入非有限值时清环，压在限位上还往外推时本拍不出力。
     *
     * @param attitude 本帧姿态解算结果（只读 pitch，单位为度）
     * @param motor    本槽电机反馈（PDO 原始值；只读 omega）
     * @param target   目标俯仰角 rad
     * @param dt       本拍时间 s（仅用于 ESO 初始化）
     * @return 本槽目标力矩 N·m（PDO 原始方向）；不可用时为 0
     */
    float Compute(const topic::imu::Attitude& attitude, const topic::ecat_rx_pdo::GimbalFeedback& motor, float target, float dt)
    {
        const float now = attitude.pitch * kDegToRad;   // 本轴只做单轴运动，直接用上位机解算出的俯仰角（度→rad）

        if (!std::isfinite(now) || !std::isfinite(motor.omega) || !std::isfinite(target))
        {
            Reset();

            return 0.0f;
        }

        // ESO：dt 在首次调用时按实测值固定（Eso 的 dt 是 Init 参数，之后不再变）
        if (!eso_ready_)
        {
            eso_.Init(config_.eso_bandwidth, dt, config_.eso_b0);
            eso_dt_    = dt;
            eso_ready_ = true;
        }

        // 停住时 ESO 降频：ω 在量化台阶附近时每拍更新会把摩擦翻转当扰动来回估
        //（实测 1.2 s 周期、±0.22 N·m 的慢爬）；降频后时间常数放大 N 倍，
        // 仍能慢慢收敛到"顶住静摩擦"的那份力矩，残差随之消掉
        const bool standstill = std::fabs(motor.omega) < config_.speed_thresh;

        float disturbance = 0.0f;
        if (!standstill || ++standstill_div_ >= config_.freeze_div)
        {
            standstill_div_ = 0.0f;
            disturbance = eso_.Update(now, last_torque_);
        }
        else
        {
            disturbance = eso_.GetDisturbance();
        }

        float error = static_cast<float>(algorithm::math::normalize_radian_pm_pi(static_cast<double>(now - target)));

        if (std::fabs(error) <= config_.deadband)
        {
            error = 0.0f;   // 死区：吞掉残余静摩擦，避免在目标附近来回推
        }

        alg::lqr::Lqr<2, 1>::State state;
        state << error, motor.omega;

        float torque = lqr_.Calc(state)(0, 0) - disturbance / config_.eso_b0;

        torque = std::clamp(torque, -config_.torque_max, config_.torque_max);

        // 压在限位上还往外推：本拍不出力并清环，目标回到范围内再出力
        const bool push_below_min = now <= config_.position_min && torque < 0.0f;
        const bool push_above_max = now >= config_.position_max && torque > 0.0f;

        if (push_below_min || push_above_max)
        {
            Reset();

            return 0.0f;
        }

        last_torque_      = torque;
        last_error_       = error;
        last_disturbance_ = disturbance;

        return torque;   // 本轴方向与关节系一致，不取反
    }

    void Reset()
    {
        eso_.Reset();          // 清 z1..z3：重新使能时不让旧扰动直接打进力矩
        last_torque_      = 0.0f;
        last_error_       = 0.0f;
        last_disturbance_ = 0.0f;
        standstill_div_   = 0.0f;
    }

    float LastError()       const { return last_error_; }        // 本拍角度误差 rad（诊断用）
    float LastDisturbance() const { return last_disturbance_; }  // 本拍 ESO 扰动估计 rad/s²（诊断用）

private:
    Config                config_ {};           // 静态配置，Init 后不变
    alg::lqr::Lqr<2, 1>   lqr_ {};              // 反馈增益（离线整定）
    alg::observer::Eso<3> eso_ {};              // 三阶 LESO：θ / θ̇ / 总扰动
    float                 last_torque_      = 0.0f;  // ESO 用的上一拍实际力矩
    float                 last_error_       = 0.0f;  // 本拍角度误差（诊断）
    float                 last_disturbance_ = 0.0f;  // 本拍 ESO 扰动估计（诊断）
    bool                  eso_ready_        = false; // ESO 是否已按实测 dt 初始化
    float                 eso_dt_           = 0.001f; // ESO 初始化时的实测周期（改带宽重建用）
    float                 standstill_div_   = 0.0f;   // 停住时的降频计数
};

} // namespace modules::gimbal
