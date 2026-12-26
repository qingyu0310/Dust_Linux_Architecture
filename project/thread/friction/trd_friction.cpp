/**
 * @file trd_friction.cpp
 * @author qingyu
 * @brief 发射机构周期线程 —— 摩擦轮（PI + 辨识前馈）与拨弹盘（摩擦轮就绪互锁）
 * @version 2.0
 * @date 2026-12-22
 *
 * @copyright Copyright (c) 2026
 */

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <mutex>
#include "Init_entry.hpp"
#include "friction_config.hpp"
#include "algorithm/controller/pid/pid.hpp"
#include "log.hpp"
#include "thread.hpp"
#include "topic/friction/friction.hpp"
#include "topic/vision/vision.hpp"
#include "var.hpp"

namespace thread::friction
{

using namespace topic;
using namespace topic::friction;

constexpr float kAmpToRaw       = 16384.0f / 20.0f;   // C620 电流换算：20 A ↔ 16384 raw
constexpr float kFeederAmpToRaw = 10000.0f / 10.0f;   // C610 电流换算：10 A ↔ 10000 raw

static FrictionParams      params_ {};                                   // 发射机构运行时参数（friction.yaml）

static init::Thread         thread_ {};              					 // 发射机构 1 kHz 周期线程

static Subscriber<Feedback> feedback_sub_ {pub_};    			// 反馈订阅者（遥控 + 摩擦轮 + 拨弹盘）
static Subscriber<topic::vision::Command> vision_sub_ {topic::vision::sub_};

static float                vision_feeder_omega_ = 15.0f;               // 视觉接管拨弹目标转速 (rad/s)
static bool                 vision_feeding_      = false;
static alg::pid::Pid        pid_[kMotorSlots] {};    					// 两路摩擦轮速度环 PI
static alg::pid::Pid        feeder_cur_pid_ {};      					// 拨弹盘内环力矩/电流闭环 PI（A）

enum class UnjamState : uint8_t
{
    Idle = 0,
    Reversing,
    Pausing,
};

static UnjamState           unjam_state_       = UnjamState::Idle;      // 退弹状态机
static bool                 unjam_manual_      = false;                 // 本次退弹是否由手动命令触发
static float                unjam_timer_s_     = 0.0f;                  // 当前退弹/停顿剩余时间 (s)
static float                jam_detect_s_      = 0.0f;                  // 卡弹持续计时 (s)
static float                unjam_cooldown_s_  = 0.0f;                  // 退弹恢复后的卡弹检测冷却 (s)

static std::mutex           var_mutex_;              					// 保护以下 shell 调试变量
static int32_t              shell_friction_on_   = 0;      				// 摩擦轮总开关（0=关，1=按 YAML default_bullet_speed 开）
static int32_t              shell_feeder_on_     = 0;      				// 拨弹盘手动开关（0=关，1=按 YAML default_speed 开）
static int32_t              shell_feeder_mode_   = 0;      				// 拨弹模式（0=连发默认，1=单发 0.5s 间隔）
static float                shell_target_        = 0.0f;   				// 摩擦轮目标轮速（shell 镜像，rad/s）
static float                shell_bullet_speed_  = 0.0f;   				// 期望弹速（shell 镜像，m/s，按 wheel_radius_m 换算）
static float                shell_feeder_target_ = 0.0f;   				// 拨弹盘目标转速（shell 镜像，rad/s）
static float                shell_feeder_speed_  = 0.0f;   				// 拨弹盘线速度（shell 镜像，m/s，按 feeder_diameter_m 换算）
static float                shell_feeder_torque_ = 0.0f;   				// 拨弹盘力矩环目标（shell 镜像，N·m）
static int32_t              shell_feeder_unjam_  = 0;      				// 手动退弹触发标志（写非 0 触发一次）
static int16_t              shell_cur0_          = 0;      				// 摩擦轮槽 0 开环电流（shell 镜像，raw）
static int16_t              shell_cur1_          = 0;      				// 摩擦轮槽 1 开环电流（shell 镜像，raw）
static int16_t              shell_feeder_cur_    = 0;      				// 拨弹盘开环电流（shell 镜像，raw）

enum class SingleState : uint8_t
{
    Feed = 0,
    Wait,
};

static std::atomic<int32_t> feeder_mode_         {0};      				// 拨弹模式（0=连发，1=单发）
static SingleState          single_state_        = SingleState::Feed;   // 单发状态机（步进1槽 -> 检测到出弹锁角等0.5s）
static bool                 single_active_       = false;  				// 是否已进入单发激活态
static float                single_wait_s_       = 0.0f;   				// 单发等待剩余时间 (s)
static float                single_empty_s_      = 0.0f;   				// 空槽到位超时计时 (s)
static float                feeder_angle_rad_    = 0.0f;   				// 拨弹盘累计角度 rad（1kHz 积分）
static float                single_target_angle_ = 0.0f;   				// 单发角度环目标 rad
static float                single_pos_i_        = 0.0f;   				// 单发位置环直接力矩积分 (A)
static bool                 shot_drop_latched_   = false;  				// 摩擦轮掉速单发边沿锁存
static std::atomic<float>   target_omega_        {0.0f};   				// 摩擦轮目标轮速 rad/s（0=停转零电流）
static std::atomic<float>   feeder_target_       {0.0f};   				// 拨弹盘目标转速 rad/s（减速后输出轴）
static std::atomic<float>   feeder_torque_       {0.0f};   				// 拨弹盘直接力矩目标 N·m（非 0 时跳过速度外环）
static std::atomic<bool>    feeder_unjam_req_    {false};  				// 手动退弹请求
static std::atomic<int16_t> cur_ov_[kMotorSlots] {}; 					// 摩擦轮开环电流覆盖 raw
static std::atomic<int16_t> feeder_cur_ov_       {0};     		 		// 拨弹盘开环电流覆盖 raw

static void ResetFeederState()
{
    feeder_cur_pid_.Reset();
    unjam_state_        = UnjamState::Idle;
    unjam_manual_       = false;
    unjam_timer_s_      = 0.0f;
    jam_detect_s_       = 0.0f;
    unjam_cooldown_s_   = 0.0f;
    single_state_       = SingleState::Feed;
    single_active_      = false;
    single_wait_s_      = 0.0f;
    single_empty_s_     = 0.0f;
    single_target_angle_ = feeder_angle_rad_;
    single_pos_i_        = 0.0f;
    shot_drop_latched_   = false;
}

static int16_t CalcFeederTorqueCmd(float cur_ref_a, float actual_cur_a, float dt)
{
    const float clamped_ref = std::clamp(cur_ref_a, -params_.feeder_cur_max_a, params_.feeder_cur_max_a);
    const float cur_out = std::clamp(clamped_ref + feeder_cur_pid_.Calc(clamped_ref, actual_cur_a, dt),
                                     -params_.feeder_cur_max_a, params_.feeder_cur_max_a);
    return static_cast<int16_t>(std::lround(cur_out * kFeederAmpToRaw));
}

static bool have_last_tick_ = false;   									// 是否已有上一拍时间戳
static std::chrono::steady_clock::time_point last_tick_ {};             // 上一拍执行时刻

/**
 * @brief 周期任务：1 kHz 发射机构控制（摩擦轮速度环 + 拨弹盘互锁速度环）
 */
static init::Thread::TaskResult Task(void* context)
{
    (void)context;

    const auto now = std::chrono::steady_clock::now();
    float dt = 0.001f;
    if (have_last_tick_)
    {
        dt = std::clamp(std::chrono::duration<float>(now - last_tick_).count(), 0.0001f, 0.05f);
    }
    last_tick_      = now;
    have_last_tick_ = true;

    Feedback feedback {};
    feedback_sub_.TakeLatest(feedback);
    feeder_angle_rad_ += feedback.feeder.omega * dt;

    const float tgt_base = target_omega_.load(std::memory_order_relaxed);
    const bool  friction_ready = (tgt_base >= params_.feeder_ready_min)
                              && (std::fabs(feedback.motor[0].omega) >= 0.5f * tgt_base)
                              && (std::fabs(feedback.motor[1].omega) >= 0.5f * tgt_base);

    {
        topic::vision::Command vcmd {};
        if (friction_ready && vision_sub_.TakeLatest(vcmd) == Take::Ok && vcmd.mode == 2)
        {
            float f_omega = 0.0f;
            {
                std::lock_guard<std::mutex> lock(var_mutex_);
                f_omega = vision_feeder_omega_;
            }
            vision_feeding_ = true;
            feeder_target_.store(f_omega, std::memory_order_relaxed);
        }
        else if (vision_feeding_)
        {
            vision_feeding_ = false;
            feeder_target_.store(0.0f, std::memory_order_relaxed);
        }
    }

    Command cmd {};
    if (!feedback.remote.IsOn(Control::Robot))
    {
        for (uint8_t i = 0; i < kMotorSlots; ++i)
        {
            pid_[i].Reset();
        }
        ResetFeederState();
        sub_.Publish(cmd);
        return init::Thread::TaskResult::Continue;
    }

    const bool  both_closed = (std::fabs(tgt_base) >= 1.0f)
                           && (cur_ov_[0].load(std::memory_order_relaxed) == 0)
                           && (cur_ov_[1].load(std::memory_order_relaxed) == 0);
    const float sync_diff = both_closed
                          ? (std::fabs(feedback.motor[1].omega) - std::fabs(feedback.motor[0].omega))
                          : 0.0f;

    for (uint8_t i = 0; i < kMotorSlots; ++i)
    {
        const int16_t ov = cur_ov_[i].load(std::memory_order_relaxed);
        if (ov != 0)
        {
            pid_[i].Reset();
            cmd.current[i] = ov;
            continue;
        }

        if (std::fabs(tgt_base) < 1.0f)
        {
            pid_[i].Reset();
            cmd.current[i] = 0;
            continue;
        }

        const float tgt    = params_.wheel_dir[i] * tgt_base;
        const float w_abs  = std::fabs(feedback.motor[i].omega);
        const float drop   = std::max(0.0f, (tgt_base - w_abs) - params_.boost_deadband);
        const float ff     = params_.fric_b_kt[i] * tgt + params_.fric_c_kt[i] * std::tanh(tgt / 10.0f);
        const float boost  = params_.wheel_dir[i] * params_.boost_kp * drop;
        const float sync   = (i == 0 ? 1.0f : -1.0f) * params_.wheel_dir[i] * params_.sync_kp * sync_diff;
        const float cur    = std::clamp(pid_[i].Calc(tgt, feedback.motor[i].omega, dt) + ff + boost + sync,
                                        -params_.current_max_a, params_.current_max_a);

        cmd.current[i] = static_cast<int16_t>(std::lround(cur * kAmpToRaw));
    }

    // 拨弹盘控制：力矩环内环 + 卡弹自动退弹/手动退弹状态机（支持开环覆盖）
    const int16_t feeder_ov = feeder_cur_ov_.load(std::memory_order_relaxed);
    if (feeder_ov != 0)
    {
        ResetFeederState();
        cmd.feeder_current = feeder_ov;
    }
    else
    {
        const float kt = std::max(params_.feeder_kt_nm_per_a, 1e-3f);
        float       f_tgt = feeder_target_.load(std::memory_order_relaxed);
        const float tau_tgt = feeder_torque_.load(std::memory_order_relaxed);
        const bool  torque_direct = (std::fabs(tau_tgt) >= 0.005f);
        const bool  single_mode   = (!torque_direct && feeder_mode_.load(std::memory_order_relaxed) == 1 && std::fabs(f_tgt) >= 0.05f);
        bool        single_holding = false;
        float       single_cur_ref = 0.0f;

        if (single_mode)
        {
            constexpr float kTwoPi  = 6.283185307179586f;
            const float step_rad    = kTwoPi / std::max(params_.feeder_slots, 1.0f);
            const float drop_thresh = std::max(10.0f, tgt_base * (params_.feeder_shot_drop_pct * 0.01f));
            const bool  in_drop     = friction_ready
                                   && (std::min(std::fabs(feedback.motor[0].omega), std::fabs(feedback.motor[1].omega)) < tgt_base - drop_thresh);
            const bool  shot_edge   = in_drop && !shot_drop_latched_;
            shot_drop_latched_      = in_drop;

            if (!single_active_)
            {
                single_active_       = true;
                single_state_        = SingleState::Feed;
                single_target_angle_ = feeder_angle_rad_ + step_rad;
                single_empty_s_      = 0.0f;
                single_pos_i_        = 0.0f;
            }

            if (single_state_ == SingleState::Feed)
            {
                if (shot_edge && unjam_state_ == UnjamState::Idle)
                {
                    single_state_        = SingleState::Wait;
                    single_wait_s_       = std::max(params_.feeder_single_interval_ms * 1e-3f, 0.05f);
                    single_target_angle_ = feeder_angle_rad_;
                    single_empty_s_      = 0.0f;
                    single_pos_i_        = 0.0f;
                }
                else if (unjam_state_ == UnjamState::Idle && (single_target_angle_ - feeder_angle_rad_) <= 0.04f)
                {
                    single_empty_s_ += dt;
                    if (single_empty_s_ >= 0.04f)
                    {
                        single_target_angle_ += std::max(params_.feeder_creep_omega, 0.5f) * dt;
                    }
                }
                else
                {
                    single_empty_s_ = 0.0f;
                }
            }
            else
            {
                single_holding = true;
                single_wait_s_ -= dt;
                if (single_wait_s_ <= 0.0f)
                {
                    single_state_        = SingleState::Feed;
                    single_wait_s_       = 0.0f;
                    single_target_angle_ = feeder_angle_rad_ + step_rad;
                    single_empty_s_      = 0.0f;
                    single_pos_i_        = 0.0f;
                }
            }

            // 角度环直接输出力矩/电流（不经过速度环）：P - Kd*omega + I + 摩擦前馈
            const float pos_err = single_target_angle_ - feeder_angle_rad_;
            single_pos_i_ = std::clamp(single_pos_i_ + params_.feeder_pos_ki * pos_err * dt,
                                       -params_.feeder_pos_int_max, params_.feeder_pos_int_max);
            const float fric_ff = params_.feeder_fric_c_kt * std::tanh(pos_err / 0.03f);
            single_cur_ref = std::clamp(params_.feeder_pos_kp * pos_err - params_.feeder_pos_kd * feedback.feeder.omega + single_pos_i_ + fric_ff,
                                        -params_.feeder_cur_max_a, params_.feeder_cur_max_a);
        }
        else
        {
            single_active_      = false;
            single_state_       = SingleState::Feed;
            single_wait_s_      = 0.0f;
            single_empty_s_     = 0.0f;
            single_pos_i_       = 0.0f;
            shot_drop_latched_  = false;
        }

        const bool  forward_active = !single_holding && (torque_direct ? (tau_tgt > 0.005f) : (f_tgt > 0.05f));

        if (feeder_unjam_req_.exchange(false, std::memory_order_relaxed))
        {
            unjam_state_   = UnjamState::Reversing;
            unjam_manual_  = true;
            unjam_timer_s_ = params_.feeder_unjam_reverse_ms * 1e-3f;
            jam_detect_s_  = 0.0f;
            DUST_LOG_INF("feeder: manual unjam triggered (%.0f ms)", static_cast<double>(params_.feeder_unjam_reverse_ms));
        }

        if (unjam_cooldown_s_ > 0.0f)
        {
            unjam_cooldown_s_ = std::max(0.0f, unjam_cooldown_s_ - dt);
        }

        if (unjam_state_ == UnjamState::Reversing)
        {
            const float rev_cur = -params_.feeder_unjam_torque_nm / kt;
            cmd.feeder_current = CalcFeederTorqueCmd(rev_cur, feedback.feeder.current, dt);
            unjam_timer_s_ -= dt;
            if (unjam_timer_s_ <= 0.0f)
            {
                if (unjam_manual_)
                {
                    unjam_state_      = UnjamState::Idle;
                    unjam_manual_     = false;
                    unjam_cooldown_s_ = params_.feeder_unjam_cooldown_ms * 1e-3f;
                    feeder_cur_pid_.Reset();
                }
                else
                {
                    unjam_state_   = UnjamState::Pausing;
                    unjam_timer_s_ = params_.feeder_unjam_pause_ms * 1e-3f;
                    feeder_cur_pid_.Reset();
                }
            }
        }
        else if (unjam_state_ == UnjamState::Pausing)
        {
            feeder_cur_pid_.Reset();
            cmd.feeder_current = 0;
            unjam_timer_s_ -= dt;
            if (unjam_timer_s_ <= 0.0f)
            {
                unjam_state_         = UnjamState::Idle;
                unjam_cooldown_s_    = params_.feeder_unjam_cooldown_ms * 1e-3f;
                single_target_angle_ = feeder_angle_rad_ + (6.283185307179586f / std::max(params_.feeder_slots, 1.0f));
                single_empty_s_      = 0.0f;
                single_pos_i_        = 0.0f;
            }
        }
        else
        {
            // 卡弹检测：正向供弹且冷却结束时，持续低速高电流即判定卡弹
            if (forward_active && unjam_cooldown_s_ <= 0.0f)
            {
                const bool jammed = (std::fabs(feedback.feeder.omega) < params_.feeder_jam_omega)
                                 && (std::fabs(feedback.feeder.current) >= params_.feeder_jam_cur_a);
                jam_detect_s_ = jammed ? (jam_detect_s_ + dt) : 0.0f;

                if (jam_detect_s_ >= params_.feeder_jam_detect_ms * 1e-3f)
                {
                    unjam_state_   = UnjamState::Reversing;
                    unjam_manual_  = false;
                    unjam_timer_s_ = params_.feeder_unjam_reverse_ms * 1e-3f;
                    jam_detect_s_  = 0.0f;
                    feeder_cur_pid_.Reset();
                    DUST_LOG_WRN("feeder: jam detected (omega=%.2f cur=%.2f), reversing %.0f ms",
                                 static_cast<double>(feedback.feeder.omega),
                                 static_cast<double>(feedback.feeder.current),
                                 static_cast<double>(params_.feeder_unjam_reverse_ms));
                    const float rev_cur = -params_.feeder_unjam_torque_nm / kt;
                    cmd.feeder_current = CalcFeederTorqueCmd(rev_cur, feedback.feeder.current, dt);
                    sub_.Publish(cmd);
                    return init::Thread::TaskResult::Continue;
                }
            }
            else
            {
                jam_detect_s_ = 0.0f;
            }

            if (torque_direct)
            {
                cmd.feeder_current = CalcFeederTorqueCmd(tau_tgt / kt, feedback.feeder.current, dt);
            }
            else if (single_mode)
            {
                cmd.feeder_current = CalcFeederTorqueCmd(single_cur_ref, feedback.feeder.current, dt);
            }
            else if (std::fabs(f_tgt) < 0.05f)
            {
                feeder_cur_pid_.Reset();
                cmd.feeder_current = 0;
            }
            else
            {
                // 连发模式：纯力矩环直接供弹（不再经过速度环）
                const float feed_cur = std::copysign(params_.feeder_feed_torque_nm / kt, f_tgt);
                cmd.feeder_current   = CalcFeederTorqueCmd(feed_cur, feedback.feeder.current, dt);
            }
        }
    }

    sub_.Publish(cmd);

    return init::Thread::TaskResult::Continue;
}

/**
 * @brief shell 设置摩擦轮目标轮速（rad/s）
 */
static void SetTarget(const debug::VarEntry&, double value, void*)
{
    target_omega_.store(static_cast<float>(std::clamp(value, 0.0, 900.0)), std::memory_order_relaxed);
}

/**
 * @brief shell 按期望弹速（m/s）设置摩擦轮转速，自动按 wheel_radius_m 换算为 rad/s
 */
static void SetBulletSpeed(const debug::VarEntry&, double value, void*)
{
    const float r = params_.wheel_radius_m;
    const float omega = (r > 1e-4f) ? static_cast<float>(std::clamp(value, 0.0, 30.0)) / r : 0.0f;
    target_omega_.store(std::clamp(omega, 0.0f, 900.0f), std::memory_order_relaxed);
}

/**
 * @brief shell 设置拨弹盘目标转速（输出轴 rad/s）
 */
static void SetFeederTarget(const debug::VarEntry&, double value, void*)
{
    feeder_target_.store(static_cast<float>(std::clamp(value, -30.0, 30.0)), std::memory_order_relaxed);
}

/**
 * @brief shell 按线速度（m/s）设置拨弹盘转速，自动按 feeder_diameter_m 换算为 rad/s
 */
static void SetFeederSpeed(const debug::VarEntry&, double value, void*)
{
    const float r = 0.5f * params_.feeder_diameter_m;
    const float omega = (r > 1e-4f) ? static_cast<float>(std::clamp(value, -1.5, 1.5)) / r : 0.0f;
    feeder_target_.store(std::clamp(omega, -30.0f, 30.0f), std::memory_order_relaxed);
}

/**
 * @brief shell 设置摩擦轮槽 0 开环电流（raw，非 0 时覆盖闭环）
 */
static void SetCur0(const debug::VarEntry&, double value, void*)
{
    cur_ov_[0].store(static_cast<int16_t>(std::clamp(value, -6000.0, 6000.0)), std::memory_order_relaxed);
}

/**
 * @brief shell 设置摩擦轮槽 1 开环电流（raw，非 0 时覆盖闭环）
 */
static void SetCur1(const debug::VarEntry&, double value, void*)
{
    cur_ov_[1].store(static_cast<int16_t>(std::clamp(value, -6000.0, 6000.0)), std::memory_order_relaxed);
}

/**
 * @brief shell 设置拨弹盘开环电流（raw，非 0 时覆盖闭环）
 */
static void SetFeederCur(const debug::VarEntry&, double value, void*)
{
    feeder_cur_ov_.store(static_cast<int16_t>(std::clamp(value, -6000.0, 6000.0)), std::memory_order_relaxed);
}

/**
 * @brief shell 设置拨弹盘力矩环目标（N·m，非 0 时跳过速度外环直接控力矩，负数可直接退弹）
 */
static void SetFeederTorque(const debug::VarEntry&, double value, void*)
{
    feeder_torque_.store(static_cast<float>(std::clamp(value, -1.5, 1.5)), std::memory_order_relaxed);
}

/**
 * @brief shell 触发一次退弹动作（写非 0 触发）
 */
static void SetFeederUnjam(const debug::VarEntry&, double value, void*)
{
    if (std::fabs(value) >= 0.5)
    {
        feeder_unjam_req_.store(true, std::memory_order_relaxed);
        shell_feeder_unjam_ = 0;
    }
}

/**
 * @brief shell 开关摩擦轮（0=关，1=按 YAML default_bullet_speed 开）
 */
static void SetFrictionOn(const debug::VarEntry&, double value, void*)
{
    const bool on = (std::fabs(value) >= 0.5);
    shell_friction_on_ = on ? 1 : 0;
    const float r = params_.wheel_radius_m;
    const float omega = (on && r > 1e-4f) ? std::clamp(params_.default_bullet_speed / r, 0.0f, 900.0f) : 0.0f;
    target_omega_.store(omega, std::memory_order_relaxed);
}

/**
 * @brief shell 开关拨弹盘（0=关，1=按 YAML default_speed 开）
 */
static void SetFeederOn(const debug::VarEntry&, double value, void*)
{
    const bool on = (std::fabs(value) >= 0.5);
    shell_feeder_on_ = on ? 1 : 0;
    const float r = 0.5f * params_.feeder_diameter_m;
    const float omega = (on && r > 1e-4f) ? std::clamp(params_.feeder_default_speed / r, -30.0f, 30.0f) : 0.0f;
    feeder_target_.store(omega, std::memory_order_relaxed);
}

/**
 * @brief 初始化发射机构（两路摩擦轮 + 拨弹盘速度环 PI）
 */
bool thread_init()
{
    LoadConfigFromYaml(params_);

    alg::pid::Pid::Config cfg {};
    cfg.outMax  = params_.current_max_a;
    cfg.iOutMax = params_.integral_max_a;
    cfg.dt      = 0.001f;
    cfg.kd      = 0.0f;

    for (uint8_t i = 0; i < kMotorSlots; ++i)
    {
        cfg.kp = 2.0f * params_.loop_zeta * params_.loop_wn * params_.j_eq_kt[i] - params_.fric_b_kt[i];
        cfg.ki = params_.j_eq_kt[i] * params_.loop_wn * params_.loop_wn;
        pid_[i].Init(cfg);

        DUST_LOG_INF("friction%u PI: kp=%.4f ki=%.4f", static_cast<unsigned>(i), static_cast<double>(cfg.kp), static_cast<double>(cfg.ki));
    }

    alg::pid::Pid::Config fc_cfg {};
    fc_cfg.kp      = params_.feeder_cur_kp;
    fc_cfg.ki      = params_.feeder_cur_ki;
    fc_cfg.kd      = 0.0f;
    fc_cfg.iOutMax = params_.feeder_cur_int_max_a;
    fc_cfg.outMax  = params_.feeder_cur_max_a;
    fc_cfg.dt      = 0.001f;
    feeder_cur_pid_.Init(fc_cfg);

    const float feeder_r = 0.5f * params_.feeder_diameter_m;
    if (feeder_r > 1e-4f)
    {
        std::lock_guard<std::mutex> lock(var_mutex_);
        vision_feeder_omega_ = std::clamp(params_.feeder_default_speed / feeder_r, -30.0f, 30.0f);
    }

    DUST_LOG_INF("feeder: burst torque=%.2f Nm | single angle kp=%.2f ki=%.2f kd=%.2f",
                 static_cast<double>(params_.feeder_feed_torque_nm),
                 static_cast<double>(params_.feeder_pos_kp),
                 static_cast<double>(params_.feeder_pos_ki),
                 static_cast<double>(params_.feeder_pos_kd));

    return true;
}

/**
 * @brief 启动 1 ms 发射机构周期线程
 * @return true=启动成功
 */
bool thread_start()
{
    thread_.Start(Task, DUST_MSEC(1), nullptr, "friction", ThreadFaultConfig{nullptr, nullptr, ThreadFaultPolicy::Isolate, false});

    return true;
}

/**
 * @brief 通知发射机构周期线程停止
 */
void thread_stop()
{
    thread_.RequestStop();
}

/**
 * @brief 等待发射机构周期线程退出
 */
void thread_join()
{
    thread_.Join();
}

REGISTER_INIT(thread_init, LateInit, Low, "friction_init");
REGISTER_THREAD(thread_start, LateThread, thread_stop, thread_join, "friction_start");

REGISTER_SHELL_VAR_NOTIFY("friction_on",     shell_friction_on_,   var_mutex_, SetFrictionOn,   nullptr);
REGISTER_SHELL_VAR_NOTIFY("feeder_on",       shell_feeder_on_,     var_mutex_, SetFeederOn,     nullptr);
REGISTER_SHELL_VAR_NOTIFY("feeder_mode",     shell_feeder_mode_,   var_mutex_,
                          +[](const debug::VarEntry&, double v, void*)
                          {
                              const int32_t m = (std::fabs(v) >= 0.5) ? 1 : 0;
                              shell_feeder_mode_ = m;
                              feeder_mode_.store(m, std::memory_order_relaxed);
                          },
                          nullptr);
REGISTER_SHELL_VAR_NOTIFY("friction_target", shell_target_,        var_mutex_, SetTarget,       nullptr);
REGISTER_SHELL_VAR_NOTIFY("bullet_speed",    shell_bullet_speed_,  var_mutex_, SetBulletSpeed,  nullptr);
REGISTER_SHELL_VAR_NOTIFY("feeder_target",   shell_feeder_target_, var_mutex_, SetFeederTarget, nullptr);
REGISTER_SHELL_VAR_NOTIFY("feeder_speed",    shell_feeder_speed_,  var_mutex_, SetFeederSpeed,  nullptr);
REGISTER_SHELL_VAR_NOTIFY("feeder_torque",   shell_feeder_torque_, var_mutex_, SetFeederTorque, nullptr);
REGISTER_SHELL_VAR_NOTIFY("feeder_unjam",    shell_feeder_unjam_,  var_mutex_, SetFeederUnjam,  nullptr);
REGISTER_SHELL_VAR_NOTIFY("friction_cur0",   shell_cur0_,          var_mutex_, SetCur0,         nullptr);
REGISTER_SHELL_VAR_NOTIFY("friction_cur1",   shell_cur1_,          var_mutex_, SetCur1,         nullptr);
REGISTER_SHELL_VAR_NOTIFY("feeder_cur",      shell_feeder_cur_,    var_mutex_, SetFeederCur,    nullptr);
REGISTER_SHELL_VAR("vision_feeder_omega",    vision_feeder_omega_, var_mutex_);

} // namespace thread::friction
