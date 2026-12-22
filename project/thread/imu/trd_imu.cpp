/**
 * @file trd_imu.cpp
 * @author qingyu
 * @brief IMU 线程 —— 启动 IMU 模块（静态标定、姿态解算、发布）
 * @version 0.1
 * @date 2026-12-11
 *
 * @copyright Copyright (c) 2026
 *
 * 照下位机 project/thread/imu/trd_imu.cpp：本文件只做薄启动，
 * 标定/解算/任务循环全在 modules::imu::ImuManager 里。
 */

#include "Init_entry.hpp"
#include "imu_config.hpp"
#include "modules/imu/imu.hpp"

namespace thread::imu
{

static modules::imu::ImuManager imu_ {};

static modules::imu::ImuOffsetData offset 
{
    { 0.010312f, -0.011803f,  0.008996f},   // gyro_offset rad/s
    { 0.030930f, -0.020208f, -1.090624f},   // accel_offset m/s²
};

/**
 * @brief 初始化 IMU：按启动模式初始化解算器（Normal 不标定）
 * @return true=成功
 */
bool thread_init()
{
    LoadConfigFromYaml(offset);
    return imu_.Init(modules::imu::ImuStartMode::Normal, offset, {});
}

/**
 * @brief 启动 IMU 解算线程
 * @return true=成功
 */
bool thread_start()
{
    return imu_.Start();
}

REGISTER_INIT(thread_init, LateInit, High, "imu_init");
REGISTER_THREAD(thread_start, LateThread, nullptr, nullptr, "imu_start");

} // namespace thread::imu
