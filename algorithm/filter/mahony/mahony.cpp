/**
 * @file mahony.cpp
 * @author qingyu
 * @brief Mahony 四元数互补滤波器实现
 * @version 1.0
 * @date 2026-12-26
 *
 * @copyright Copyright (c) 2026
 */

#include "algorithm/filter/mahony/mahony.hpp"
#include <algorithm>
#include <cmath>

namespace
{

constexpr float    kRadToDeg               = 57.295779513f;
constexpr float    kYawBiasStaticThreshold = 0.02f;
constexpr uint16_t kYawBiasStaticSamples   = 100;

} // namespace

namespace alg::attitude
{

/**
 * @brief 初始化滤波器参数与运行状态（四元数复位为单位四元数）
 * @param config 互补滤波配置参数
 */
void MahonyFilter::Init(const Config& config)
{
    config_     = config;
    state_      = {};
    state_.init = true;
    state_.q[0] = 1.0f;
}

/**
 * @brief 利用首帧加速度向量对齐初始 roll/pitch（yaw 置 0）
 * @param sample 首帧 IMU 样本
 */
void MahonyFilter::InitFromAccel(const ImuSample& sample)
{
    const float a_norm = std::sqrt(sample.accel[0] * sample.accel[0] + sample.accel[1] * sample.accel[1] + sample.accel[2] * sample.accel[2]);

    if (a_norm > 0.0f)
    {
        const float nx = sample.accel[0] / a_norm;
        const float ny = sample.accel[1] / a_norm;
        const float nz = sample.accel[2] / a_norm;

        const float roll  = std::atan2(ny, nz);
        const float pitch = -std::asin(std::clamp(nx, -1.0f, 1.0f));

        const float cr = std::cos(roll * 0.5f),  sr = std::sin(roll * 0.5f);
        const float cp = std::cos(pitch * 0.5f), sp = std::sin(pitch * 0.5f);

        state_.q[0] =  cp * cr;
        state_.q[1] =  cp * sr;
        state_.q[2] =  sp * cr;
        state_.q[3] = -sp * sr;
        NormalizeQuat(state_.q);
    }

    state_.a[0] = sample.accel[0];
    state_.a[1] = sample.accel[1];
    state_.a[2] = sample.accel[2];
}

/**
 * @brief 更新一帧 IMU 样本：去偏 → 静止零偏跟踪 → 重力叉积纠偏 → RK1 积分 → 欧拉角
 * @param sample 角速度 (rad/s)、加速度 (m/s²) 与时间步长 (s)
 */
void MahonyFilter::Update(const ImuSample& sample)
{
    if (!state_.init)
    {
        Init(Config{});
    }

    const float dt = sample.dt;
    if (!std::isfinite(dt) || dt <= 0.0f)
    {
        return;
    }
    state_.dt = dt;

    // 1. 去在线零偏（仅 Z 轴跟踪）
    state_.w[0] = sample.gyro[0] - state_.bg[0];
    state_.w[1] = sample.gyro[1] - state_.bg[1];
    state_.w[2] = sample.gyro[2] - state_.bg[2];

    if (state_.upd_cnt == 0)
    {
        InitFromAccel(sample);
    }

    // 2. 加速度可选一阶低通与幅值计算
    const float den = dt + config_.alpha;
    if (den > 0.0f && config_.alpha > 0.0f)
    {
        const float lpf_a = config_.alpha / den;
        const float lpf_b = dt / den;
        state_.a[0] = state_.a[0] * lpf_a + sample.accel[0] * lpf_b;
        state_.a[1] = state_.a[1] * lpf_a + sample.accel[1] * lpf_b;
        state_.a[2] = state_.a[2] * lpf_a + sample.accel[2] * lpf_b;
    }
    else
    {
        state_.a[0] = sample.accel[0];
        state_.a[1] = sample.accel[1];
        state_.a[2] = sample.accel[2];
    }

    const float a_inv = InverseSqrt(state_.a[0] * state_.a[0] +
                                    state_.a[1] * state_.a[1] +
                                    state_.a[2] * state_.a[2]);
    state_.a_norm = (a_inv > 0.0f) ? (1.0f / a_inv) : 0.0f;

    // 3. 静止检测 + Z 轴零偏滑动跟踪
    const float w_inv = InverseSqrt(state_.w[0] * state_.w[0] +
                                    state_.w[1] * state_.w[1] +
                                    state_.w[2] * state_.w[2]);
    state_.w_norm = (w_inv > 0.0f) ? (1.0f / w_inv) : 0.0f;

    const bool accel_valid = (state_.a_norm > 1.0f) &&
                             (std::fabs(state_.a_norm - config_.a_ref) < config_.a_tol);
    state_.stable = accel_valid && (state_.w_norm < config_.w_stable_th);

    const bool yaw_bias_static = state_.stable && (std::fabs(state_.w[2]) < kYawBiasStaticThreshold);
    if (yaw_bias_static)
    {
        state_.yaw_bias_static_cnt = std::min<uint16_t>(
            static_cast<uint16_t>(state_.yaw_bias_static_cnt + 1U),
            kYawBiasStaticSamples);
    }
    else
    {
        state_.yaw_bias_static_cnt = 0;
    }

    if (state_.yaw_bias_static_cnt >= kYawBiasStaticSamples)
    {
        state_.bgz_sum += sample.gyro[2];
        ++state_.bgz_cnt;
        if (state_.bgz_cnt >= 500)
        {
            state_.bg[2]   = state_.bgz_sum / static_cast<float>(state_.bgz_cnt);
            state_.bgz_sum = 0.0f;
            state_.bgz_cnt = 0;
        }
    }
    else
    {
        state_.bgz_sum = 0.0f;
        state_.bgz_cnt = 0;
    }
    state_.w[2] = sample.gyro[2] - state_.bg[2];

    // 4. Mahony 重力叉积比例纠偏 + 四元数 RK1 积分
    float wx = state_.w[0];
    float wy = state_.w[1];
    float wz = state_.w[2];

    const float q0 = state_.q[0];
    const float q1 = state_.q[1];
    const float q2 = state_.q[2];
    const float q3 = state_.q[3];

    if (state_.upd_cnt > 0 && accel_valid && a_inv > 0.0f)
    {
        const float ax = state_.a[0] * a_inv;
        const float ay = state_.a[1] * a_inv;
        const float az = state_.a[2] * a_inv;

        // 预测重力方向（体坐标系）
        const float vx = 2.0f * (q1 * q3 - q0 * q2);
        const float vy = 2.0f * (q0 * q1 + q2 * q3);
        const float vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;

        // 误差向量 e = a × v：把预测重力方向 v 拉向实测重力方向 a
        const float ex = ay * vz - az * vy;
        const float ey = az * vx - ax * vz;
        const float ez = ax * vy - ay * vx;

        // 静止恢复期用高增益快速收敛；正常运动期温和纠偏；幅值偏差较大（急加减速/离心）时进一步降权
        const bool  quiet   = (state_.w_norm < config_.w_quiet_th);
        const float err_mag = std::fabs(state_.a_norm - config_.a_ref);
        float       kp      = quiet ? config_.kp_quiet : config_.kp_motion;
		
        if (!quiet && err_mag > config_.impact_err)
        {
            kp *= config_.impact_scale;
        }

        wx += kp * ex;
        wy += kp * ey;
        wz += kp * ez;
        state_.kp_used = kp;
    }
    else
    {
        state_.kp_used = 0.0f;
    }

    const float hx = 0.5f * wx * dt;
    const float hy = 0.5f * wy * dt;
    const float hz = 0.5f * wz * dt;

    state_.q[0] = q0 + (-q1 * hx - q2 * hy - q3 * hz);
    state_.q[1] = q1 + ( q0 * hx + q2 * hz - q3 * hy);
    state_.q[2] = q2 + ( q0 * hy - q1 * hz + q3 * hx);
    state_.q[3] = q3 + ( q0 * hz + q1 * hy - q2 * hx);
    NormalizeQuat(state_.q);

    // 5. 欧拉角提取
    {
        const float nq0 = state_.q[0], nq1 = state_.q[1];
        const float nq2 = state_.q[2], nq3 = state_.q[3];

        state_.yaw   = std::atan2(2.0f * (nq0 * nq3 + nq1 * nq2), 2.0f * (nq0 * nq0 + nq1 * nq1) - 1.0f) * kRadToDeg;
        state_.roll  = std::atan2(2.0f * (nq0 * nq1 + nq2 * nq3), 2.0f * (nq0 * nq0 + nq3 * nq3) - 1.0f) * kRadToDeg;

        const float pitch_input = std::clamp(2.0f * (nq0 * nq2 - nq1 * nq3), -1.0f, 1.0f);
        state_.pitch = std::asin(pitch_input) * kRadToDeg;

        const float yaw_diff = state_.yaw - state_.yaw_prev;
        if (yaw_diff > 180.0f)
        {
            --state_.yaw_rnd;
        }
        else if (yaw_diff < -180.0f)
        {
            ++state_.yaw_rnd;
        }

        state_.yaw_sum  = 360.0f * static_cast<float>(state_.yaw_rnd) + state_.yaw;
        state_.yaw_prev = state_.yaw;
    }

    ++state_.upd_cnt;
}

/**
 * @brief 单位化四元数；异常或零模长时安全复位为单位四元数 [1, 0, 0, 0]
 * @param q 四元数数组 [w, x, y, z]
 */
void MahonyFilter::NormalizeQuat(float q[4])
{
    const float q_inv = InverseSqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    if (!std::isfinite(q_inv) || q_inv <= 0.0f)
    {
        q[0] = 1.0f;
        q[1] = 0.0f;
        q[2] = 0.0f;
        q[3] = 0.0f;
        return;
    }

    q[0] *= q_inv;
    q[1] *= q_inv;
    q[2] *= q_inv;
    q[3] *= q_inv;
}

/**
 * @brief 精确倒数平方根；非正数或 NaN/Inf 时返回 0
 * @param x 待开方非负值
 * @return 1/sqrt(x)，异常输入返回 0
 */
float MahonyFilter::InverseSqrt(float x)
{
    if (!std::isfinite(x) || x <= 0.0f)
    {
        return 0.0f;
    }
    return 1.0f / std::sqrt(x);
}

} // namespace alg::attitude
