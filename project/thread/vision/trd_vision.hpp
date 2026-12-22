/**
 * @file trd_vision.hpp
 * @author qingyu
 * @brief 视觉共享内存直发接口（由 EtherCAT 接收后直接发布到共享内存）
 * @version 0.1
 * @date 2026-12-22
 *
 * @copyright Copyright (c) 2026
 */

#pragma once

#include "topic/ecat_rx_pdo/ecat_rx_pdo.hpp"

namespace thread::vision
{

/**
 * @brief 由 EtherCAT 收包后直接写共享内存 robot_to_vision 槽
 *
 * @param imu    本帧 TxPDO 原始 IMU 反馈
 * @param gimbal 本帧 TxPDO 四槽达妙电机反馈
 */
void PublishFromEcat(const topic::ecat_rx_pdo::ImuFeedback& imu,
                     const topic::ecat_rx_pdo::GimbalFeedback (&gimbal)[4]);

} // namespace thread::vision
