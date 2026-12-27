/**
 * @file trd_gimbal.cpp
 * @author qingyu
 * @brief 云台线程 —— 线程/订阅/发布 + 参数表、shell 变量与注册
 * @version 3.0
 * @date 2026-12-11
 *
 * @copyright Copyright (c) 2026
 *
 * 线程、订阅者、发布者都在本文件；GimbalManager 只做门禁/健康/协调计算，
 * 每拍把 feedback/attitude/dt 喂进去，拿回四槽力矩与命令状态再发布给 EtherCAT。
 */

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstring>
#include <mutex>
#include "Init_entry.hpp"
#include "gimbal_config.hpp"
#include "log.hpp"
#include "thread.hpp"
#include "topic/channel.hpp"
#include "topic/vision/vision.hpp"
#include "trd_gimbal.hpp"
#include "var.hpp"

extern std::atomic<float> g_chassis_omega_rad_s;

namespace thread::gimbal
{

using modules::gimbal::GimbalManager;

static GimbalManager gimbal_ {};   // 云台总合管理类（纯计算）
static init::Thread  thread_ {};   // 周期线程

static topic::Subscriber<topic::gimbal::Feedback> feedback_sub_ {topic::gimbal::pub_};   // 云台反馈
static topic::Subscriber<topic::imu::Attitude>    attitude_sub_ {topic::imu::sub_};      // 姿态解算
static topic::Subscriber<topic::vision::Command>  vision_sub_   {topic::vision::sub_};   // 视觉/shell 接管命令
static uint32_t                                   last_vision_seq_ = 0;

constexpr float kBigYawTargetDeg      = 0.0f;    				// 大 yaw 初始目标（度）
constexpr float kSmallYawTargetDeg    = 0.0f;    				// 小 yaw 初始目标（度）
constexpr float kPitchUpTargetDeg     = 0.0f;    				// 上 pitch 初始目标（度）
constexpr float kPitchDownTargetDeg   = 45.0f;   				// 下 pitch 初始目标（度）

static float    target_big_yaw_deg_   = kBigYawTargetDeg;      	// 大 yaw 目标角（度）
static float    target_small_yaw_deg_ = kSmallYawTargetDeg;    	// 小 yaw 目标角（度）
static float    target_down_deg_      = kPitchDownTargetDeg;   	// 下 pitch 目标角（度）
static float    target_up_deg_   	  = kPitchUpTargetDeg;     	// 上 pitch 目标角（度）
static float    dither_big_yaw_       = 0.0f;                  	// 大 yaw 环内力矩叠加 N·m
static float    dither_small_yaw_     = 0.0f;                  	// 小 yaw 环内力矩叠加 N·m
static float    dither_down_     	  = 0.0f;                  	// 下 pitch 环内力矩叠加 N·m
static float    up_ff_vel_            = 0.68f;                  // 上 pitch 视觉速度前馈系数（shell 可调）
static float    up_ff_acc_            = 0.85f;                  // 上 pitch 视觉加速度前馈系数（shell 可调）
static float    up_ff_lead_ms_        = 0.0f;                   // 上 pitch 视觉速度超前滞后抵消 ms（shell 可调）
static float    sm_ff_vel_            = 0.70f;                  // 小 yaw 视觉速度前馈系数（shell 可调）
static float    sm_ff_acc_            = 1.00f;                  // 小 yaw 视觉加速度前馈系数（shell 可调）

static uint8_t  retry_slot_ = 0;                          		// 触发 Retry 的槽

static uint8_t  shell_cmd_  = 0;                                // 0=正常 1=失能 2=抬升 3=下降 4=大yaw设零 5=上pitch设零 252~255=标定/辨识
static std::atomic<bool> shell_cmd_active_ {false};             // 避免 1 kHz 周期无锁读 shell_cmd_ 或频繁加锁

static std::mutex var_mutex_;
static bool       have_last_tick_ = false;                  	// 是否已有上一拍
static std::chrono::steady_clock::time_point last_tick_ {}; 	// 上一拍时刻

static topic::gimbal::Feedback feedback_cache_ {};          	// 最新一帧云台反馈
static topic::imu::Attitude    attitude_cache_ {};          	// 最新一帧姿态（新鲜度由本线程判断）

/**
 * @brief 发布四槽力矩 + 统一命令状态
 * @param out 管理类本拍输出
 */
static void Publish(const GimbalManager::Output& out)
{
    topic::gimbal::Command msg {};

    for (uint8_t i = 0; i < modules::gimbal::kSlotCount; ++i)
    {
        msg.torque[i] = out.torque[i];
        msg.cmd[i]    = out.cmd;
    }

    topic::gimbal::sub_.Publish(msg);
}

/**
 * @brief 只发一个槽的命令（使能序列用）
 * @param slot 槽位
 * @param cmd  命令状态
 */
static void PublishSlot(uint8_t slot, topic::gimbal::Cmd cmd)
{
    topic::gimbal::Command msg {};

    msg.torque[slot] = 0.0f;
    msg.cmd[slot]    = cmd;

    topic::gimbal::sub_.Publish(msg);
}

/**
 * @brief 周期任务：取反馈/姿态 → 管理类计算 → 发布力矩
 * @param context 未使用
 * @return Continue=正常；Retry=需要重试使能
 */
static init::Thread::TaskResult Task(void* context)
{
	using namespace topic;
	using namespace topic::imu;
	using namespace topic::gimbal;

    (void)context;

    const auto now = std::chrono::steady_clock::now();
    float dt = 0.001f;

    if (have_last_tick_)
    {
        dt = std::chrono::duration<float>(now - last_tick_).count();
        dt = std::clamp(dt, 0.0001f, 0.05f);
    }

    last_tick_      = now;
    have_last_tick_ = true;

    topic::gimbal::Feedback feedback {};
    if (feedback_sub_.TakeLatest(feedback) == topic::Take::Ok)
    {
        feedback_cache_ = feedback;
    }

    topic::imu::Attitude attitude {};
    if (attitude_sub_.TakeLatest(attitude) == topic::Take::Ok)
    {
        attitude_cache_ = attitude;   // 新鲜度在这里判断，管理类只拿最新一帧
    }

    topic::vision::Command vcmd {};
    if (vision_sub_.TakeLatest(vcmd) == topic::Take::Ok && vcmd.mode != 0)
    {
        gimbal_.SetVisionFeedforward(modules::gimbal::VisionFeedforward{
            vcmd.yaw_vel,
            vcmd.yaw_acc,
            vcmd.pitch_vel,
            vcmd.pitch_acc,
        });

        if (vcmd.seq != last_vision_seq_)
        {
            last_vision_seq_ = vcmd.seq;

            const float new_yaw = attitude_cache_.YawRad() + vcmd.yaw;
            const float new_up  = attitude_cache_.pitch * kDegToRad + vcmd.pitch;

            gimbal_.SetTarget(Slot::BigYaw, new_yaw);
            gimbal_.SetTarget(Slot::UpPitch, new_up);

            std::lock_guard<std::mutex> lock(var_mutex_);
            target_big_yaw_deg_ = new_yaw / kDegToRad;
            target_up_deg_      = new_up / kDegToRad;
        }
    }
    else
    {
        gimbal_.SetVisionFeedforward(modules::gimbal::VisionFeedforward{});
    }

    gimbal_.SetChassisOmega(g_chassis_omega_rad_s.load(std::memory_order_relaxed));

    GimbalManager::Output out {};
    gimbal_.Tick(feedback_cache_, attitude_cache_, dt, out);

    if (shell_cmd_active_.load(std::memory_order_acquire) && gimbal_.ShellCmd() == 0)
    {
        std::lock_guard<std::mutex> lock(var_mutex_);
        if (gimbal_.ShellCmd() == 0)
        {
            shell_cmd_ = 0;
            shell_cmd_active_.store(false, std::memory_order_release);
        }
    }

    if (gimbal_.ConsumeCalibDirty())
    {
        SaveCalibToYaml(gimbal_.GetCalib());
    }

    Publish(out);

    if (out.need_retry)
    {
        retry_slot_ = out.retry_slot;

        return init::Thread::TaskResult::Retry;
    }

    return init::Thread::TaskResult::Continue;
}

/**
 * @brief 任务重试：对触发重试的槽重新使能
 * @param error   框架构造的异常
 * @param thread  出故障的线程，本钩子不使用
 * @param context 未使用
 * @return Restart=重进任务
 */
static RecoveryAction OnRetry(const std::exception& error, init::Thread& thread, void* context)
{
    (void)thread;
    (void)context;

    DUST_LOG_WRN("gimbal retry: %s", error.what());

    const uint8_t slot = retry_slot_;

    if (!gimbal_.AnyFaulted())
    {
        DUST_LOG_INF("gimbal slot%u enabling", static_cast<unsigned>(slot));

        gimbal_.EnableSlot(slot,
            [&] { PublishSlot(slot, topic::gimbal::Cmd::Enable); },
            [&] { PublishSlot(slot, topic::gimbal::Cmd::Normal); },
            [&]
            {
                topic::gimbal::Feedback feedback {};
                feedback_sub_.TakeLatest(feedback);

                return GimbalManager::ToMotor(feedback.motor[slot]).state;
            });
    }

    return RecoveryAction::Restart;
}

/**
 * @brief shell 设置调试命令（0=正常 1=失能 2=抬升 3=下降 4=大 yaw 设零 252~255=标定/辨识）
 */
static void SetShellCmd(const debug::VarEntry&, double value, void*)
{
    const uint8_t cmd = static_cast<uint8_t>(value);
    gimbal_.SetShellCmd(cmd);
    shell_cmd_active_.store(cmd != 0, std::memory_order_release);
}

/**
 * @brief shell 设置大 yaw 目标角（度 → rad）
 */
static void SetTargetBigYaw(const debug::VarEntry&, double value, void*)
{
    gimbal_.SetTarget(Slot::BigYaw, static_cast<float>(value) * kDegToRad);
}

/**
 * @brief shell 设置小 yaw 目标角（度 → rad）
 */
static void SetTargetSmallYaw(const debug::VarEntry&, double value, void*)
{
    gimbal_.SetTarget(Slot::SmallYaw, static_cast<float>(value) * kDegToRad);
}

/**
 * @brief shell 设置下 pitch 目标角（度 → 关节角）
 */
static void SetTargetDown(const debug::VarEntry&, double value, void*)
{
    gimbal_.SetTarget(Slot::DownPitch, static_cast<float>(value) * kDegToRad);
}

/**
 * @brief shell 设置上 pitch 目标角（度 → 关节角）
 */
static void SetTargetUp(const debug::VarEntry&, double value, void*)
{
    gimbal_.SetTarget(Slot::UpPitch, static_cast<float>(value) * kDegToRad);
}

/**
 * @brief shell 设置大 yaw 环内力矩叠加激励（N·m）
 */
static void SetDitherBigYaw(const debug::VarEntry&, double value, void*)
{
    gimbal_.SetDitherBigYaw(static_cast<float>(value));
}

/**
 * @brief shell 设置小 yaw 环内力矩叠加激励（N·m）
 */
static void SetDitherSmallYaw(const debug::VarEntry&, double value, void*)
{
    gimbal_.SetDitherSmallYaw(static_cast<float>(value));
}

/**
 * @brief shell 设置下 pitch 环内力矩叠加激励（N·m）
 */
static void SetDitherDown(const debug::VarEntry&, double value, void*)
{
    gimbal_.SetDitherDown(static_cast<float>(value));
}

static void SetUpFf(const debug::VarEntry& entry, double value, void*)
{
    float vel = 0.0f;
    float acc = 0.0f;
    {
        std::lock_guard<std::mutex> lock(var_mutex_);
        vel = up_ff_vel_;
        acc = up_ff_acc_;
    }

    // var.cpp 先调回调再写变量，按变量名用形参 value 覆盖本次修改项
    if (std::strcmp(entry.name, "gimbal_up_ff_vel") == 0)
    {
        vel = static_cast<float>(value);
    }
    else
    {
        acc = static_cast<float>(value);
    }
    gimbal_.SetUpFeedforward(vel, acc);
}

static void SetUpLeadMs(const debug::VarEntry&, double value, void*)
{
    gimbal_.SetUpLeadMs(static_cast<float>(value));
}

static void SetSmFf(const debug::VarEntry& entry, double value, void*)
{
    float vel = 0.0f;
    float acc = 0.0f;
    {
        std::lock_guard<std::mutex> lock(var_mutex_);
        vel = sm_ff_vel_;
        acc = sm_ff_acc_;
    }

    if (std::strcmp(entry.name, "gimbal_sm_ff_vel") == 0)
    {
        vel = static_cast<float>(value);
    }
    else
    {
        acc = static_cast<float>(value);
    }
    gimbal_.SetSmallYawFeedforward(vel, acc);
}

/**
 * @brief 初始化：各轴参数 + 初始目标（不使能）
 */
bool thread_init()
{
    GimbalManager::Config cfg = kGimbalConfig;
    LoadConfigFromYaml(cfg);

    {
        std::lock_guard<std::mutex> lock(var_mutex_);
        up_ff_vel_ = cfg.pitch_up.ff_vel;
        up_ff_acc_ = cfg.pitch_up.ff_acc;
        up_ff_lead_ms_ = cfg.pitch_up.ff_lead_s * 1000.0f;
        sm_ff_vel_ = cfg.small_yaw.ff_vel;
        sm_ff_acc_ = cfg.small_yaw.ff_acc;
    }

    if (!gimbal_.Init(cfg))
    {
        return false;
    }

    gimbal_.SetTarget(Slot::BigYaw,    kBigYawTargetDeg    * kDegToRad);
    gimbal_.SetTarget(Slot::SmallYaw,  kSmallYawTargetDeg  * kDegToRad);
    gimbal_.SetTarget(Slot::UpPitch,   kPitchUpTargetDeg   * kDegToRad);
    gimbal_.SetTarget(Slot::DownPitch, kPitchDownTargetDeg * kDegToRad);

    return true;
}

/**
 * @brief 启动 1 ms 周期线程
 */
bool thread_start()
{
    thread_.Start(Task, DUST_MSEC(1), nullptr, "gimbal", ThreadFaultConfig{OnRetry, nullptr, ThreadFaultPolicy::Isolate, false});

    return true;
}

/**
 * @brief 通知周期线程停止
 */
void thread_stop()
{
    thread_.RequestStop();
}

/**
 * @brief 等待周期线程退出
 */
void thread_join()
{
    thread_.Join();
}

REGISTER_INIT(thread_init, LateInit, Mid, "gimbal_init");
REGISTER_THREAD(thread_start, LateThread, thread_stop, thread_join, "gimbal_start");

REGISTER_SHELL_VAR_NOTIFY("gimbal_cmd_",             shell_cmd_,            var_mutex_, SetShellCmd,       nullptr);
REGISTER_SHELL_VAR_NOTIFY("gimbal_target_big_yaw",   target_big_yaw_deg_,   var_mutex_, SetTargetBigYaw,   nullptr);
REGISTER_SHELL_VAR_NOTIFY("gimbal_target_small_yaw", target_small_yaw_deg_, var_mutex_, SetTargetSmallYaw, nullptr);
REGISTER_SHELL_VAR_NOTIFY("gimbal_target_down",      target_down_deg_,      var_mutex_, SetTargetDown,     nullptr);
REGISTER_SHELL_VAR_NOTIFY("gimbal_target_up",        target_up_deg_,        var_mutex_, SetTargetUp,       nullptr);
REGISTER_SHELL_VAR_NOTIFY("gimbal_dither_big_yaw",   dither_big_yaw_,       var_mutex_, SetDitherBigYaw,   nullptr);
REGISTER_SHELL_VAR_NOTIFY("gimbal_dither_small_yaw", dither_small_yaw_,     var_mutex_, SetDitherSmallYaw, nullptr);
REGISTER_SHELL_VAR_NOTIFY("gimbal_dither_down",      dither_down_,          var_mutex_, SetDitherDown,     nullptr);
REGISTER_SHELL_VAR_NOTIFY("gimbal_up_ff_vel",        up_ff_vel_,            var_mutex_, SetUpFf,           nullptr);
REGISTER_SHELL_VAR_NOTIFY("gimbal_up_ff_acc",        up_ff_acc_,            var_mutex_, SetUpFf,           nullptr);
REGISTER_SHELL_VAR_NOTIFY("gimbal_up_ff_lead_ms",    up_ff_lead_ms_,        var_mutex_, SetUpLeadMs,       nullptr);
REGISTER_SHELL_VAR_NOTIFY("gimbal_sm_ff_vel",        sm_ff_vel_,            var_mutex_, SetSmFf,           nullptr);
REGISTER_SHELL_VAR_NOTIFY("gimbal_sm_ff_acc",        sm_ff_acc_,            var_mutex_, SetSmFf,           nullptr);

} // namespace thread::gimbal
