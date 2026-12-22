/**
 * @file imu.hpp
 * @author qingyu
 * @brief IMU 数据契约 —— EtherCAT 线程发原始量，IMU 线程发解算结果
 * @version 0.2
 * @date 2026-12-11
 *
 * @copyright Copyright (c) 2026
 *
 * 两段数据流：
 *   TxPDO 原始 gyro/accel → trd_ethercat 发布 pub_
 *   解算后的四元数/欧拉角 → modules/imu 发布 sub_
 */

#pragma once

#include <chrono>
#include <cstdint>
#include "algorithm/math/angle.hpp"
#include "topic/channel.hpp"

namespace topic::imu
{

/**
 * @brief 一帧原始 IMU 反馈（与 TxPDO 的 ImuFeedback 同形）
 */
struct Raw
{
    uint32_t source_seq = 0;      				// 采样计数，每读一帧递增；同一采样会在多个 PDO 帧里重复
    uint32_t sample_tick_us = 0;  				// 该帧采样时刻，MCU 本地 µs
    float    gyro[3]  = {0.0f, 0.0f, 0.0f};    	// 角速度 rad/s（原始值，未扣零偏）
    float    accel[3] = {0.0f, 0.0f, 0.0f};   	// 加速度 m/s²
};

/**
 * @brief 一帧姿态解算结果
 *
 * 字段与下位机 topic/imu_to 对齐（去掉温度：TxPDO 没有温度通道）；
 * 角度单位为度，取值与下位机解算输出一致。
 */
struct Attitude
{
    uint32_t version    = 0;                  			// 解算帧序号，每解算一帧自增
    uint32_t sample_us  = 0;               	 			// 该帧采样时刻，下位机本地 µs（取自 Raw）

    float quaternion[4] = {1.0f, 0.0f, 0.0f, 0.0f};   	// 姿态四元数 w, x, y, z
    float gyro[3]       = {0.0f, 0.0f, 0.0f};         	// 去偏角速度 rad/s
    float accel[3]      = {0.0f, 0.0f, 0.0f};         	// 低通后的加速度 m/s²

    float roll          = 0.0f;                			// 滚转角 deg
    float pitch         = 0.0f;                			// 俯仰角 deg
    float yaw           = 0.0f;                			// 偏航角 deg（无绝对参考，会漂）
    float yaw_total     = 0.0f;                			// 偏航累积角 deg

    /**
     * @brief 偏航角转 [-pi, pi] 弧度
     * @return 归一化后的偏航角 rad
     */
    float YawRad() const
    {
        static constexpr float kDegToRad = 0.017453292519943295f;
        return static_cast<float>(algorithm::math::normalize_radian_pm_pi(static_cast<double>(yaw * kDegToRad)));
    }
};

inline Channel<Raw>      pub_ {std::chrono::milliseconds(100)};   // 原始量：停更 100 ms 过期；发布者：EtherCAT 线程
inline Channel<Attitude> sub_ {std::chrono::milliseconds(100)};   // 解算结果：停更 100 ms 过期；发布者：IMU 线程

} // namespace topic::imu
