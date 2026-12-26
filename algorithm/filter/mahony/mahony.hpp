/**
 * @file mahony.hpp
 * @author qingyu
 * @brief Mahony 四元数互补滤波器（纯陀螺仪积分 + 归一化重力方向纠偏）
 * @version 1.0
 * @date 2026-12-26
 *
 * @copyright Copyright (c) 2026
 *
 * 独立于 EKF：无协方差/卡方死锁、无 Eigen 矩阵开销。
 * 仅在 |a| 落在 [a_ref - a_tol, a_ref + a_tol] 内时融合归一化重力方向，
 * 避免急加减速或离心冲击拉偏姿态，同时杜绝转动期间断开重力校正导致开环漂移。
 */

#pragma once

#include <cstdint>

namespace alg::attitude
{

/**
 * @brief 一帧 IMU 样本（gyro 已扣静态零偏 rad/s，accel 为 m/s²，dt 为 s）
 */
struct ImuSample
{
    float gyro[3]  = {0.0f, 0.0f, 0.0f};   // 角速度 rad/s（已扣静态零偏）
    float accel[3] = {0.0f, 0.0f, 0.0f};   // 加速度 m/s²
    float dt       = 0.001f;               // 积分步长 s
};

/**
 * @brief Mahony 四元数互补滤波器
 */
class MahonyFilter final
{
public:
    /**
     * @brief 滤波器参数
     */
    struct Config
    {
        float kp_quiet      = 2.5f;     // 静止恢复期比例增益（快速收敛到重力方向）
        float kp_motion     = 0.6f;     // 正常运动期比例增益（温和纠偏，抑制积分漂移）
        float impact_scale  = 0.25f;    // 加速度幅值偏离超过 impact_err 时的增益缩放
        float impact_err    = 0.8f;     // 触发降权的 |a| - a_ref 阈值 (m/s²)

        float alpha         = 0.0f;     // 加速度一阶低通时间常数 s（0=直通）
        float w_quiet_th    = 0.05f;    // 静止角速度阈值 (rad/s)
        float w_stable_th   = 0.3f;     // Z 轴零偏跟踪的角速度稳定阈值 (rad/s)
        float a_ref         = 9.8f;     // 重力参考幅值 (m/s²)
        float a_tol         = 1.8f;     // 加速度有效容差 (m/s²)，兼容 HXY 芯片灵敏度离散
    };

    /**
     * @brief 运行时状态
     */
    struct State
    {
        bool     init    = false;                           // 已初始化
        bool     stable  = false;                           // 稳定标记
        uint64_t upd_cnt = 0;                               // 更新帧数
        uint16_t yaw_bias_static_cnt = 0;                   // 连续静止帧数
        float    bgz_sum = 0.0f;                            // 静止期 gz 累积和
        uint32_t bgz_cnt = 0;                               // 静止期 gz 采样数

        float q[4]  {1.0f, 0.0f, 0.0f, 0.0f};               // 单位姿态四元数 [w, x, y, z]
        float bg[3] {0.0f, 0.0f, 0.0f};                     // 在线跟踪零偏（仅 bg[2]）
        float w[3]  {0.0f, 0.0f, 0.0f};                     // 去偏角速度 rad/s
        float a[3]  {0.0f, 0.0f, 0.0f};                     // 低通后加速度 m/s²

        float w_norm   = 0.0f;                              // |w| rad/s
        float a_norm   = 0.0f;                              // |a| m/s²
        float kp_used  = 0.0f;                              // 本帧实际使用的比例增益
        float dt       = 0.001f;                            // 本帧步长 s

        float roll     = 0.0f;                              // 横滚角 deg
        float pitch    = 0.0f;                              // 俯仰角 deg
        float yaw      = 0.0f;                              // 航向角 deg [-180, 180]
        float yaw_prev = 0.0f;                              // 上一帧航向角 deg
        int32_t yaw_rnd = 0;                                // 航向整圈计数
        float yaw_sum  = 0.0f;                              // 连续航向角 deg
    };

    /**
     * @brief 初始化滤波器
     * @param config 参数配置
     */
    void Init(const Config& config);

    /**
     * @brief 更新一帧 IMU 样本
     * @param sample 角速度、加速度与时间步长
     */
    void Update(const ImuSample& sample);

    /**
     * @brief 获取只读运行时状态
     */
    const State& GetState() const { return state_; }

private:
    void InitFromAccel(const ImuSample& sample);
    static void NormalizeQuat(float q[4]);
    static float InverseSqrt(float x);

    Config config_ {};
    State  state_ {};
};

} // namespace alg::attitude
