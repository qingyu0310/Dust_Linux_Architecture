/**
 * @file imu.hpp
 * @author qingyu
 * @brief IMU 模块 —— 原始样本标定、四元数 EKF 解算、周期任务
 * @version 0.1
 * @date 2026-12-11
 *
 * @copyright Copyright (c) 2026
 *
 * 结构照下位机 `modules/imu/drivers/imu.{hpp,cpp}`：
 * 类自身持有 Thread 与 Task；Init 按启动模式决定是否标定，然后初始化 EKF；
 * Start 启动周期任务，任务里只取最新原始帧、解算并发布。
 */

#pragma once

#include <cstdint>
#include "algorithm/filter/quaternion/quaternion.hpp"
#include "thread.hpp"
#include "topic/imu/imu.hpp"

namespace modules::imu
{

/**
 * @brief 启动模式（照下位机 ImuStartMode）
 */
enum class ImuStartMode : uint8_t
{
    Normal = 0,     // 正常模式：不标定，用传入的静态零偏
    AutoCalib,      // 自动校准：静置 3 s 后采 200 帧算零偏
};

/**
 * @brief 静态零偏（照下位机 ImuOffsetData）
 */
struct ImuOffsetData
{
    float gyro_offset[3]  = {0.0f, 0.0f, 0.0f};
    float accel_offset[3] = {0.0f, 0.0f, 0.0f};
};

/**
 * @brief IMU 管理器：标定 + 姿态解算 + 发布
 */
class ImuManager final
{
public:
    /**
     * @brief 初始化：按启动模式决定是否标定，然后初始化 EKF
     *
     * 照下位机 `ImuManager::Init`：
     * - `Normal`：不跑 Calibrate，直接用传入的静态零偏；
     * - `AutoCalib`：先提示保持静止并等 3 s，再采 200 帧算零偏。
     * 数据源是 EtherCAT 的原始帧，同一 source_seq 会重复，按它去重。
     *
     * @param mode   启动模式
     * @param offset 静态零偏（Normal 模式使用）
     * @param config EKF 配置（默认值即下位机整定值）
     * @return true=初始化完成
     */
    bool Init(ImuStartMode mode, const ImuOffsetData& offset, const alg::attitude::QuaternionEkf::Config& config);

    /**
     * @brief 启动周期解算线程
     * @return true=已提交启动
     */
    bool Start();

    static constexpr uint32_t kPeriodMs = 1;   // 解算线程周期 ms（照下位机 kPeriod）

private:
    /**
     * @brief 周期任务：取最新原始帧 → 解算 → 发布
     * @param context ImuManager 实例
     * @return 恒为 Continue
     */
    static init::Thread::TaskResult Task(void* context);

    /**
     * @brief 静态零偏标定：静置 50 ms 后采 200 帧求均值（照下位机 device layer）
     */
    void Calibrate();

    /**
     * @brief 解算一帧原始样本并发布姿态
     * @param raw 原始样本
     */
    void Solve(const topic::imu::Raw& raw);

    /**
     * @brief 静态零偏标定状态（照下位机 device layer）
     */
    struct Calibration
    {
        float sum_gyro[3] {};      // 样本角速度累积
        float sum_accel[3] {};     // 样本加速度累积
        float gyro_bias[3] {};     // 陀螺静态零偏
        float accel_offset[3] {};  // 加速度零偏（把合加速度归一到重力）
        uint32_t count = 0;        // 已采集样本数
    };

    /**
     * @brief 输入流状态（source_seq 去重与 dt 差分）
     */
    struct Stream
    {
        uint32_t last_seq = 0;        // 上一帧采样计数
        uint32_t last_tick_us = 0;    // 上一帧采样时刻
        uint32_t version = 0;         // 已发布的解算帧序号
        bool     have_last = false;   // 是否已有上一帧
    };

    static constexpr uint32_t kCalibrationSamples = 200;    // 标定样本数（下位机 kCalibCnt）
    static constexpr uint32_t kSettleUs           = 50000;  // 开始采样前静置 50 ms（下位机 kSettleMs）
    static constexpr float    kGravity            = 9.807f; // 重力加速度常量（下位机）
    static constexpr float    kMaxDtS             = 0.1f;   // 单帧 dt 上限，异常间隔丢帧

    init::Thread                            thread_ {};                                 // 解算线程
    alg::attitude::QuaternionEkf            ekf_ {};                                    // 四元数 EKF
    alg::attitude::QuaternionEkf::Config    config_ {};                                 // EKF 配置，标定后用于 Init
    topic::Subscriber<topic::imu::Raw>      sub_ {topic::imu::pub_};                    // 原始帧订阅者
    Calibration                             calib_ {};                                  // 静态零偏
    Stream                                  stream_ {};                                 // 输入流状态
    bool                                    ready_ = false;                             // 初始化完成
};

} // namespace modules::imu
