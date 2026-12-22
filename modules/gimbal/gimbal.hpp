/**
 * @file gimbal.hpp
 * @author qingyu
 * @brief 云台总合管理类：持有两个 pitch 轴，统一门禁/健康/协调；线程与收发在 trd_gimbal
 * @version 3.0
 * @date 2026-12-11
 *
 * @copyright Copyright (c) 2026
 *
 * 分层：trd_gimbal 管线程、订阅者与发布者；本类只做纯计算与状态管理，
 * 每拍由 trd_gimbal 喂入 feedback/attitude/dt，输出力矩与命令状态。
 * 当前只接两个 pitch 轴；大/小 yaw 槽位保留（PDO 四槽），零力矩透传。
 */

#pragma once

#include <cstdint>
#include <mutex>
#include "modules/gimbal/pitch_down.hpp"
#include "modules/gimbal/pitch_up.hpp"
#include "modules/gimbal/yaw_axis.hpp"
#include "modules/motor/dm_motor.hpp"
#include "topic/gimbal/gimbal.hpp"
#include "topic/imu/imu.hpp"

namespace modules::gimbal
{

inline constexpr uint8_t kSlotCount = topic::gimbal::kMotorSlots;   // 云台电机槽数（4）
inline constexpr float   kDegToRad  = 0.017453292519943295f;        // 度 → 弧度
inline constexpr float   kRadToDeg  = 57.29577951308232f;           // 弧度 → 度

/**
 * @brief 云台槽位（= PDO 云台块数组下标）
 */
enum class Slot : uint8_t
{
    BigYaw    = 0,   // 大 yaw
    SmallYaw  = 1,   // 小 yaw
    UpPitch   = 2,   // 上 pitch
    DownPitch = 3,   // 下 pitch
};

/**
 * @brief 云台总合管理类
 */
class GimbalManager final
{
public:
    /**
     * @brief 轴参数（yaw 暂未接入）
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
    };

    /**
     * @brief 单拍输出：四槽力矩 + 命令状态 + 重试请求
     */
    struct Output
    {
        float                  torque[kSlotCount] {};               // 四槽力矩 N·m
        topic::gimbal::Cmd     cmd = topic::gimbal::Cmd::Normal;    // 统一命令状态
        bool                   need_retry      = false;             // 需要 Retry 使能
        uint8_t                retry_slot      = 0;                 // 触发重试的槽
        bool                   down_pitch_done = false;             // 下 pitch 残差是否在 ±1° 内（完成工作）
    };

    /**
     * @brief 初始化各轴参数（不使能）
     * @param config 轴参数
     * @return true=成功
     */
    bool Init(const Config& config);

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

        static constexpr uint8_t DownPitchCalib = 252;   // 下 pitch 碰限位标定（最低=0°）
        static constexpr uint8_t SoloBigYaw     = 253;   // 锁小 yaw 单测大 yaw（辨识用）
        static constexpr uint8_t SoloSmallYaw   = 254;   // 锁大 yaw 单测小 yaw（辨识用）
        static constexpr uint8_t SmallYawCalib  = 255;   // 小 yaw 自动碰限位标定零点
    };

    /**
     * @brief 设置调试命令（见 Cmd）
     * @param cmd 命令编号
     */
    void SetShellCmd(uint8_t cmd);

    /**
     * @brief 读取当前调试命令（线程安全）
     * @return 0=正常 1=失能 2=小 yaw 自动碰限位标定零点
     */
    uint8_t ShellCmd() const;

    /**
     * @brief 设置目标角（线程安全；仅 UpPitch / DownPitch 生效）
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
     * @brief 单拍：门禁 → 健康 → 协调 → 填输出（不发布、不阻塞）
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
        return VisitAxis(slot, [&](auto& axis)
        {
            return axis.Enable(send_enable, send_normal, read_state);
        });
    }

    /**
     * @brief 标定参数快照（用于 YAML 持久化）
     */
    struct CalibData
    {
        float big_yaw_zero_deg    = 0.0f;    // 大 yaw 零位 deg
        float small_yaw_zero_deg  = 0.0f;    // 小 yaw 零位 deg
        float down_pitch_zero_deg = 0.0f;    // 下 pitch 零位 deg
        float down_pitch_min_deg  = 0.0f;    // 下 pitch 下限 deg
        float down_pitch_max_deg  = 64.0f;   // 下 pitch 上限 deg
    };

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
     * @param raw PDO 云台反馈
     * @return 电机原始反馈
     */
    static motor::Feedback ToMotor(const topic::ecat_rx_pdo::GimbalFeedback& raw);

    /**
     * @brief 是否有任意轴已错误锁存（整台云台锁零力矩、不再重试）
     * @return true=至少一轴已锁存
     */
    bool AnyFaulted() const
    {
        return big_yaw_.Faulted() || small_yaw_.Faulted() || pitch_up_.Faulted() || pitch_down_.Faulted();
    }

private:
    void ResetAll();

    void StepSmallYawCalib(const motor::Feedback& big_raw,
                           const motor::Feedback& small_raw,
                           const motor::Joint& big_joint,
                           const motor::Joint& small_joint,
                           float dt,
                           Output& out);
						   
    void StepDownPitchCalib(const motor::Feedback& big_raw,
                            const motor::Feedback& small_raw,
                            const motor::Feedback& down_raw,
                            const motor::Joint& big_joint,
                            const motor::Joint& small_joint,
                            const motor::Joint& down_joint,
                            float dt,
                            Output& out);

    /**
     * @brief 两轴按槽位顺序遍历（void 操作用）
     */
    template <typename Fn>
    void ForEach(Fn&& fn)
    {
        fn(big_yaw_);
        fn(small_yaw_);
        fn(pitch_up_);
        fn(pitch_down_);
    }

    /**
     * @brief 按槽位分发到具体轴（统一返回 bool）
     */
    template <typename Fn>
    bool VisitAxis(uint8_t slot, Fn&& fn)
    {
        switch (slot)
        {
            case static_cast<uint8_t>(Slot::BigYaw):    return fn(big_yaw_);
            case static_cast<uint8_t>(Slot::SmallYaw):  return fn(small_yaw_);
            case static_cast<uint8_t>(Slot::UpPitch):   return fn(pitch_up_);
            case static_cast<uint8_t>(Slot::DownPitch): return fn(pitch_down_);
            default:                                    return false;
        }
    }

    enum class CalibPhase : uint8_t
    {
        Idle       = 0,   						// 未在标定
        SeekPos    = 1,   						// 轻推向正限位
        SeekNeg    = 2,   						// 轻推向负限位
        ReturnZero = 3,   						// 标定完成，回正到新零点后自动退出
    };

    enum class DownCalibPhase : uint8_t
    {
        Idle         = 0,   					// 未在标定
        WaitSmallYaw = 1,   					// 先等小 yaw 回零
        SeekNeg      = 2,   					// 慢速下行碰最低硬限位（设为 0°）
        SeekPos      = 3,   					// 慢速上行碰最高硬限位
        ReturnTarget = 4,   					// 平滑回到当前 lift_cmd 目标角后退出
    };

    struct SmallCalibState
    {
        CalibPhase phase       = CalibPhase::Idle;
        float      big_target  = 0.0f;   		// 标定期间锁定的大 yaw 关节角 rad
        float      small_target = 0.0f;  		// 标定期间慢速递增的小 yaw 目标角 rad
        float      timer       = 0.0f;   		// 当前阶段总计时 s
        float      stall_timer = 0.0f;   		// 顶住限位零速保持计时 s
        float      pos_raw     = 0.0f;   		// 正限位原始电机角 rad
        float      neg_raw     = 0.0f;   		// 负限位原始电机角 rad
    };

    struct DownCalibState
    {
        DownCalibPhase phase       = DownCalibPhase::Idle;
        float          big_lock    = 0.0f;   	// 标定期间锁定的大 yaw 关节角 rad
        float          target      = 0.0f;   	// 平滑目标角 rad
        float          timer       = 0.0f;   	// 当前阶段总计时 s
        float          stall_timer = 0.0f;   	// 顶住限位零速保持计时 s
        float          neg_raw     = 0.0f;  	// 最低限位原始电机角 rad
        float          pos_raw     = 0.0f;   	// 最高限位原始电机角 rad
    };

    struct SoloState
    {
        bool  small_active = false;   			// 锁大 yaw 单测小 yaw
        float big_lock     = 0.0f;    			// 单测小 yaw 期间锁定的大 yaw 关节角 rad
        bool  big_active   = false;   			// 锁小 yaw 单测大 yaw
    };

    struct LiftState
    {
        uint8_t cmd        = 1;       			// 1=抬升（45°） 0=下降（0°）
        bool    hold_valid = false;   			// 等待小 yaw 回零期间是否已锁存下 pitch 当前角度
        float   hold_pos   = 0.0f;    			// 等待期间下 pitch 保持角 rad
    };

    struct AxisTargets
    {
        float big_yaw   = 0.0f;
        float small_yaw = 0.0f;
        float up        = 0.0f;
        float down      = 0.0f;
    };

    struct AxisDithers
    {
        float big_yaw   = 0.0f;
        float small_yaw = 0.0f;
        float down      = 0.0f;
    };

    YawCoop   yaw_coop_   {};   			    // 大小 yaw 协同分配器（小 yaw 优先）
    BigYaw    big_yaw_    {};   			    // 大 yaw
    SmallYaw  small_yaw_  {};   				// 小 yaw
    PitchUp   pitch_up_   {};   				// 上 pitch
    PitchDown pitch_down_ {};   				// 下 pitch

    mutable std::mutex control_mutex_;          // 保护 shell 可写状态

    uint8_t    shell_cmd_ = 0;         		    // 当前命令（见 Cmd）
 
    bool       over_torque_latch_ = false;      // 超力矩锁存：全轴力矩锁 0，需切失能/SA 复位
    bool       calib_dirty_       = false;      // 标定参数已更新，等待线程落盘 YAML
	
    uint16_t   sat_frames_[kSlotCount] {};      // 各轴连续满幅饱和拍数

    SmallCalibState small_calib_ {};
    DownCalibState  down_calib_  {};
    SoloState       solo_        {};
    LiftState       lift_        {};
    AxisTargets     target_      {};
    AxisDithers     dither_      {};
};

} // namespace modules::gimbal
