/**
 * @file gimbal.hpp
 * @author qingyu
 * @brief 云台总合管理类：只负责四轴平台拼装、线程安全接口与按拍调度，具体业务下沉到 tasks/
 * @version 4.0
 * @date 2026-12-22
 *
 * @copyright Copyright (c) 2026
 */

#pragma once

#include <cstdint>
#include <mutex>
#include "modules/gimbal/gimbal_types.hpp"
#include "modules/gimbal/tasks/down_pitch_calib.hpp"
#include "modules/gimbal/tasks/gimbal_guard.hpp"
#include "modules/gimbal/tasks/normal_coop.hpp"
#include "modules/gimbal/tasks/small_yaw_calib.hpp"
#include "modules/gimbal/tasks/solo_axis.hpp"

namespace modules::gimbal
{

/**
 * @brief 云台总合管理类（平台拼装 / 缝合层）
 */
class GimbalManager final
{
public:
    using Output = TickOutput;

    /**
     * @brief 轴参数
     */
    struct Config
    {
        BigYaw::Config    big_yaw    {};
        SmallYaw::Config  small_yaw  {};
        PitchUp::Config   pitch_up   {};
        PitchDown::Config pitch_down {};

        float target_big_yaw   = 0.0f;   // 默认目标 rad
        float target_small_yaw = 0.0f;   // 默认目标 rad
        float target_up        = 0.0f;   // 默认目标 rad
        float target_down      = 0.0f;   // 默认目标 rad
        float lift_small_zero  = 0.0f;   // 抬升/下降时小 yaw 目标停靠角 rad（避干涉用，不改小 yaw 零偏）
        float lift_up_target   = 0.0f;   // 下降（过隧道）时上 pitch 目标 IMU 角 rad
    };

    /**
     * @brief 调试命令编号（用户命令 0 起正序；脚本/标定命令 255 起倒序）
     */
    struct Cmd
    {
        static constexpr uint8_t Normal         = 0;     // 正常/空闲
        static constexpr uint8_t Disable        = 1;     // 失能（全轴零力矩）
        static constexpr uint8_t LiftUp         = 2;     // 抬升（下 pitch → 45°，需小 yaw 在零位）
        static constexpr uint8_t LiftDown       = 3;     // 下降（下 pitch → 0°，需小 yaw 在零位）
        static constexpr uint8_t BigYawZero     = 4;     // 将当前大 yaw 电机角设为零点并回空闲
        static constexpr uint8_t UpPitchZero    = 5;     // 将当前上 pitch 电机角设为零点并回空闲
        static constexpr uint8_t LiftSmallZero  = 6;     // 将当前小 yaw 关节角设为抬升/下降停靠零点并回空闲

        static constexpr uint8_t DownPitchCalib = 252;   // 下 pitch 碰限位标定（最低=0°）
        static constexpr uint8_t SoloBigYaw     = 253;   // 锁小 yaw 单测大 yaw（辨识用）
        static constexpr uint8_t SoloSmallYaw   = 254;   // 锁大 yaw 单测小 yaw（辨识用）
        static constexpr uint8_t SmallYawCalib  = 255;   // 小 yaw 自动碰限位标定零点
    };

    /**
     * @brief 标定参数快照（用于 YAML 持久化）
     */
    struct CalibData
    {
        float big_yaw_zero_deg    = 0.0f;    // 大 yaw 零位 deg
        float small_yaw_zero_deg  = 0.0f;    // 小 yaw 零位 deg
        float up_pitch_zero_deg   = 0.0f;    // 上 pitch 零位 deg
        float down_pitch_zero_deg = 0.0f;    // 下 pitch 零位 deg
        float down_pitch_min_deg  = 0.0f;    // 下 pitch 下限 deg
        float down_pitch_max_deg  = 64.0f;   // 下 pitch 上限 deg
        float lift_small_zero_deg = 0.0f;    // 抬升/下降时小 yaw 停靠角 deg
        float lift_up_deg         = 0.0f;    // 下降（过隧道）时上 pitch 目标 IMU 角 deg
    };

    /**
     * @brief 初始化各轴参数（不使能）
     * @param config 轴参数
     * @return true=成功
     */
    bool Init(const Config& config);

    /**
     * @brief 设置调试命令（见 Cmd）
     * @param cmd 命令编号
     */
    void SetShellCmd(uint8_t cmd);

    /**
     * @brief 读取当前调试命令（线程安全）
     * @return 命令编号（见 Cmd）
     */
    uint8_t ShellCmd() const;

    /**
     * @brief 设置目标角（线程安全）
     * @param slot 槽位
     * @param rad  目标角 rad
     */
    void SetTarget(Slot slot, float rad);

    /**
     * @brief 设置大 yaw 环内力矩叠加激励（线程安全，辨识用）
     * @param torque_nm 关节系叠加力矩 N·m
     */
    void SetDitherBigYaw(float torque_nm);

    /**
     * @brief 设置小 yaw 环内力矩叠加激励（线程安全，辨识用）
     * @param torque_nm 关节系叠加力矩 N·m
     */
    void SetDitherSmallYaw(float torque_nm);

    /**
     * @brief 设置下 pitch 环内力矩叠加激励（线程安全，辨识用）
     * @param torque_nm 关节系叠加力矩 N·m
     */
    void SetDitherDown(float torque_nm);

    /**
     * @brief 设置视觉角速度与角加速度前馈（线程安全）
     * @param ff 视觉前馈结构体
     */
    void SetVisionFeedforward(const VisionFeedforward& ff);

    /**
     * @brief 设置底盘自转角速度前馈（rad/s，线程安全）
     */
    void SetChassisOmega(float omega_rad_s);

    /**
     * @brief 在线调整上 pitch / 小 yaw 前馈系数（线程安全，shell var 用）
     */
    void SetUpFeedforward(float ff_vel, float ff_acc);
    void SetUpLeadMs(float lead_ms);
    void SetSmallYawFeedforward(float ff_vel, float ff_acc);

    /**
     * @brief 设置抬升/下降时小 yaw 目标停靠角（rad，线程安全，触发落盘）
     */
    void SetLiftSmallZero(float rad);

    /**
     * @brief 设置下降（过隧道）时上 pitch 目标 IMU 角（rad，线程安全，触发落盘）
     */
    void SetLiftUpTarget(float rad);

    /**
     * @brief 单拍：门禁 → 一次性请求 → 任务分发 → 保护 → 日志（不发布、不阻塞）
     * @param feedback 本拍云台反馈
     * @param attitude 本拍姿态解算结果（新鲜度由调用方判断）
     * @param dt       实测周期 s
     * @param out      本拍输出
     */
    void Tick(const topic::gimbal::Feedback& feedback, const topic::imu::Attitude& attitude, float dt, Output& out);

    /**
     * @brief 使能单个电机（I/O 由调用方注入，父类执行 50 帧序列）
     * @param slot         槽位
     * @param send_enable  发送 Enable 帧
     * @param send_normal  发送 Normal 帧
     * @param read_state   读取本槽当前状态
     * @return true=使能成功
     */
    template <typename SendEnable, typename SendNormal, typename ReadState>
    bool EnableSlot(uint8_t slot, SendEnable&& send_enable, SendNormal&& send_normal, ReadState&& read_state)
    {
        return axes_.Visit(slot, [&](auto& axis)
        {
            return axis.Enable(send_enable, send_normal, read_state);
        });
    }

    /**
     * @brief 读取当前标定参数快照
     */
    CalibData GetCalib() const;

    /**
     * @brief 消费一次标定落盘请求（仅在标定完成时返回 true）
     */
    bool ConsumeCalibDirty();

    /**
     * @brief 协议反馈 → 电机反馈（唯一协议转换点）
     */
    static motor::Feedback ToMotor(const topic::ecat_rx_pdo::GimbalFeedback& raw)
    {
        return modules::gimbal::ToMotor(raw);
    }

    /**
     * @brief 是否有任意轴已错误锁存（整台云台锁零力矩、不再重试）
     */
    bool AnyFaulted() const
    {
        return axes_.AnyFaulted();
    }

private:
    void ResetAll();
    void ConsumeBigYawZeroRequest(const topic::gimbal::Feedback& feedback);
    void ConsumeUpPitchZeroRequest(const topic::gimbal::Feedback& feedback);
    void ConsumeLiftSmallZeroRequest(const topic::gimbal::Feedback& feedback);
    bool CleanupInactiveModes(uint8_t shell_cmd);
    void FinishCalibCommand(uint8_t expected_cmd, bool reset_coop, bool calib_dirty, bool reset_down_target);
    void LogTickDebug(const TickContext& ctx, const Output& out) const;

    BigYaw    big_yaw_    {};   // 大 yaw
    SmallYaw  small_yaw_  {};   // 小 yaw
    PitchUp   pitch_up_   {};   // 上 pitch
    PitchDown pitch_down_ {};   // 下 pitch

    GimbalAxes axes_ { big_yaw_, small_yaw_, pitch_up_, pitch_down_ };

    GimbalGuard        guard_       {};   			// 安全与力矩保护
    SmallYawCalibTask  small_calib_ {};   			// 小 yaw 硬限位标定任务
    DownPitchCalibTask down_calib_  {};   			// 下 pitch 硬限位标定任务
    SoloAxisTask       solo_task_   {};   			// 单轴辨识任务
    NormalCoopTask     coop_task_   {};   			// 正常协同与抬升门禁任务

    mutable std::mutex control_mutex_;   		 	// 保护 shell 可写状态

    uint8_t     shell_cmd_            = 0;       	// 当前命令（见 Cmd）
    uint8_t     lift_cmd_             = 1;       	// 1=抬升（45°） 0=下降（0°）
    bool        calib_dirty_          = false;   	// 标定参数已更新，等待线程落盘 YAML
    bool        pending_big_yaw_zero_     = false;   	// 大 yaw 设零单次请求标志（可在 SA 未开时执行）
    bool        pending_up_pitch_zero_    = false;   	// 上 pitch 设零单次请求标志（可在 SA 未开/失能时执行）
    bool        pending_lift_small_zero_  = false;   	// 抬升/下降小 yaw 停靠角设零单次请求标志
    AxisTargets       target_               {};
    float             lift_up_target_       = 0.0f;   // 下降（过隧道）时上 pitch 目标 IMU 角 rad
    AxisDithers       dither_               {};
    VisionFeedforward vision_ff_            {};
    float             chassis_omega_        = 0.0f;
};

} // namespace modules::gimbal
