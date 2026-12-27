/**
 * @file imu.cpp
 * @author qingyu
 * @brief IMU 模块实现 —— 静态零偏标定、四元数 EKF 解算、周期任务
 * @version 0.1
 * @date 2026-12-11
 *
 * @copyright Copyright (c) 2026
 */

#include "modules/imu/imu.hpp"
#include "log.hpp"
#include <chrono>
#include <cmath>
#include <thread>

namespace modules::imu
{

/**
 * @brief 初始化：按启动模式决定是否标定，然后初始化 EKF
 *
 * 照下位机 ImuManager::Init：
 * - `Normal`：不跑 Calibrate，直接用传入的静态零偏；
 * - `AutoCalib`：提示保持静止、等 3 s，再采 200 帧算零偏。
 *
 * @param mode   启动模式
 * @param offset 静态零偏
 * @param config EKF 配置
 * @return true=初始化完成
 */
bool ImuManager::Init(ImuStartMode mode, const ImuOffsetData& offset, const alg::attitude::MahonyFilter::Config& config)
{
    config_ = config;

    // 照下位机 source_->SetOffset(offset)：外部静态零偏先落地
    for (uint8_t i = 0; i < 3; ++i)
    {
        calib_.gyro_bias[i]    = offset.gyro_offset[i];
        calib_.accel_offset[i] = offset.accel_offset[i];
    }

    if (mode == ImuStartMode::AutoCalib)
    {
        DUST_LOG_WRN("auto calib in 3s, keep the board still");
        std::this_thread::sleep_for(std::chrono::seconds(3));

        Calibrate();
    }

    // 照下位机 ImuManager::Init：零偏确定后才初始化姿态解算器
    filter_.Init(config_);

    ready_ = true;

    return true;
}

/**
 * @brief 静态零偏标定：静置 50 ms 后采 200 帧求均值
 *
 * 照下位机 CalibSource::Calibrate()：`gyro_offset = 均值`，
 * `accel_offset = 均值 - 均值·(9.807/|均值|)`；没有静止判据。
 * 数据源是 TxPDO 原始帧，同一 source_seq 会在多个 PDO 帧里重复，必须去重。
 */
void ImuManager::Calibrate()
{
    // 标定自身一个游标：本函数跑在启动阶段，与 Task 线程不是同一条
    topic::Subscriber<topic::imu::Raw> calib_sub {topic::imu::pub_};

    Calibration calib {};
    uint32_t last_seq      = 0;
    uint32_t first_tick_us = 0;
    bool     have_seq      = false;
    bool     have_tick     = false;
    bool     settled       = false;

    DUST_LOG_WRN("imu calib sampling %u frames", static_cast<unsigned>(kCalibrationSamples));

    while (calib.count < kCalibrationSamples)   // HaltOnFail：标定没完成不放行
    {
        topic::imu::Raw raw {};

        if (!calib_sub.Wait(raw, std::chrono::milliseconds(100)))
        {
            DUST_LOG_ERR("imu calib: no imu feedback frame in 100 ms, waiting for ethercat link");
            continue;
        }

        if (have_seq && raw.source_seq == last_seq)
        {
            continue;   // PDO 对同一采样重复组帧，按 source_seq 去重
        }

        last_seq  = raw.source_seq;
        have_seq  = true;

        if (!have_tick)
        {
            first_tick_us = raw.sample_tick_us;
            have_tick     = true;
        }

        if (!settled)
        {
            if (static_cast<uint32_t>(raw.sample_tick_us - first_tick_us) < kSettleUs)
            {
                continue;
            }

            settled = true;
        }

        for (uint8_t i = 0; i < 3; ++i)
        {
            calib.sum_gyro[i]  += raw.gyro[i];
            calib.sum_accel[i] += raw.accel[i];
        }

        ++calib.count;
    }

    const float inv_samples = 1.0f / static_cast<float>(calib.count);
    float accel_mean[3] = {0.0f, 0.0f, 0.0f};
    float accel_norm_sq = 0.0f;

    for (uint8_t i = 0; i < 3; ++i)
    {
        calib.gyro_bias[i] = calib.sum_gyro[i] * inv_samples;
        accel_mean[i]      = calib.sum_accel[i] * inv_samples;
        accel_norm_sq     += accel_mean[i] * accel_mean[i];
    }

    if (accel_norm_sq > 0.0f)
    {
        const float gravity_scale = kGravity / std::sqrt(accel_norm_sq);

        for (uint8_t i = 0; i < 3; ++i)
        {
            calib.accel_offset[i] = accel_mean[i] - accel_mean[i] * gravity_scale;
        }
    }

    DUST_LOG_INF("calib gyro_off: %.6f %.6f %.6f",
                 static_cast<double>(calib.gyro_bias[0]), static_cast<double>(calib.gyro_bias[1]),
                 static_cast<double>(calib.gyro_bias[2]));
    DUST_LOG_INF("calib accel_off: %.6f %.6f %.6f",
                 static_cast<double>(calib.accel_offset[0]), static_cast<double>(calib.accel_offset[1]),
                 static_cast<double>(calib.accel_offset[2]));

    calib_ = calib;
}

/**
 * @brief 启动周期解算线程
 * @return true=已提交启动
 */
bool ImuManager::Start()
{
    if (!ready_)
    {
        DUST_LOG_ERR("imu start: not ready, calibration/init has not finished");

        return false;
    }

    thread_.Start(Task, DUST_MSEC(0), this, "imu", ThreadFaultConfig{nullptr, nullptr, ThreadFaultPolicy::Recover, false});

    return true;
}

/**
 * @brief 周期任务：取最新原始帧 → 解算 → 发布
 * @param context ImuManager 实例
 * @return 恒为 Continue
 */
init::Thread::TaskResult ImuManager::Task(void* context)
{
    auto* self = static_cast<ImuManager*>(context);

    topic::imu::Raw raw {};

    if (!self->sub_.Wait(raw, std::chrono::milliseconds(10)))
    {
        return init::Thread::TaskResult::Continue;   // 超时无新帧，返回外层检查停止标志
    }

    self->Solve(raw);

    return init::Thread::TaskResult::Continue;
}

/**
 * @brief 解算一帧原始样本并发布姿态
 * @param raw 原始样本
 */
void ImuManager::Solve(const topic::imu::Raw& raw)
{
    if (stream_.have_last && raw.source_seq == stream_.last_seq)
    {
        return;   // 同一采样重复到达
    }

    float dt = 0.0f;

    if (stream_.have_last)
    {
        dt = static_cast<float>(raw.sample_tick_us - stream_.last_tick_us) * 1e-6f;   // 无符号差，处理 uint32 回绕
    }

    stream_.last_seq     = raw.source_seq;
    stream_.last_tick_us = raw.sample_tick_us;
    stream_.have_last    = true;

    if (!(dt > 0.0f && dt <= kMaxDtS))
    {
        return;   // 首帧没有 dt；异常间隔丢帧
    }

    alg::attitude::ImuSample sample {};

    for (uint8_t i = 0; i < 3; ++i)
    {
        sample.gyro[i]  = raw.gyro[i]  - calib_.gyro_bias[i];
        sample.accel[i] = raw.accel[i] - calib_.accel_offset[i];
    }

    sample.dt = dt;

    filter_.Update(sample);

    const auto& state = filter_.GetState();

    topic::imu::Attitude attitude {};

    for (uint8_t i = 0; i < 4; ++i)
    {
        attitude.quaternion[i] = state.q[i];
    }

    for (uint8_t i = 0; i < 3; ++i)
    {
        attitude.gyro[i]  = state.w[i];   // 去偏角速度
        attitude.accel[i] = state.a[i];   // 低通后的加速度
    }

    attitude.roll      = state.roll;
    attitude.pitch     = state.pitch;
    attitude.yaw       = state.yaw;
    attitude.yaw_total = state.yaw_sum;

    attitude.version   = ++stream_.version;
    attitude.sample_us = raw.sample_tick_us;

    topic::imu::sub_.Publish(attitude);

    DUST_LOG_DBG("imu_attitude",
                 "ver=%u seq=%u dt=%.4f pitch=%.2f roll=%.2f yaw=%.2f gyro=%.3f/%.3f/%.3f accel=%.2f/%.2f/%.2f",
                 static_cast<unsigned>(attitude.version), static_cast<unsigned>(raw.source_seq),
                 static_cast<double>(dt),
                 static_cast<double>(attitude.pitch), static_cast<double>(attitude.roll), static_cast<double>(attitude.yaw),
                 static_cast<double>(attitude.gyro[0]), static_cast<double>(attitude.gyro[1]), static_cast<double>(attitude.gyro[2]),
                 static_cast<double>(attitude.accel[0]), static_cast<double>(attitude.accel[1]), static_cast<double>(attitude.accel[2]));
}

} // namespace modules::imu
