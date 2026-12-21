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
#include "algorithm/controller/pid/pid.hpp"
#include "log.hpp"
#include "thread.hpp"
#include "topic/friction/friction.hpp"
#include "var.hpp"

namespace thread::friction
{

using namespace topic;
using namespace topic::friction;

constexpr float kAmpToRaw         = 16384.0f / 20.0f;   // C620 电流换算：20 A ↔ 16384 raw
constexpr float kFeederAmpToRaw   = 10000.0f / 10.0f;   // C610 电流换算：10 A ↔ 10000 raw
constexpr float kCurrentMaxA      = 15.0f;              // 摩擦轮单轮总电流限幅 A
constexpr float kIntegralMaxA     = 3.0f;               // 摩擦轮积分项限幅 A
constexpr float kFeederCurMaxA    = 8.0f;               // 拨弹盘总电流限幅 A
constexpr float kFeederIntMaxA    = 3.0f;               // 拨弹盘积分项限幅 A
constexpr float kLoopWn           = 40.0f;              // 摩擦轮闭环自然频率 rad/s
constexpr float kLoopZeta         = 1.0f;               // 临界阻尼，避免转速过冲
constexpr float kFeederJEqKt      = 0.002983f;          // 拨弹盘 J/Kt (A·s²/rad)
constexpr float kFeederFricCKt    = 0.080312f;          // 拨弹盘 c/Kt (A)
constexpr float kFeederWn         = 30.0f;              // 拨弹盘闭环自然频率 rad/s

// 2026-12-22 实机辨识参数（槽 0 / 槽 1）
constexpr float kWheelDir[kMotorSlots]  = { 1.0f, -1.0f };            	// 对向安装方向（正转出弹）
constexpr float kJEqKt[kMotorSlots]     = { 0.002317f, 0.002075f };   	// J/Kt (A·s²/rad)
constexpr float kFeederReadyMin   		= 50.0f;              			// 摩擦轮允许拨弹的最低目标转速 rad/s
constexpr float kFricBKt[kMotorSlots]   = { 0.000363f, 0.000104f };   	// b/Kt (A·s/rad)
constexpr float kFricCKt[kMotorSlots]   = { 0.008624f, 0.199065f };   	// c/Kt (A)

static init::Thread         thread_ {};              					// 发射机构 1 kHz 周期线程
static Subscriber<Feedback> feedback_sub_ {pub_};    			// 反馈订阅者（遥控 + 摩擦轮 + 拨弹盘）
static alg::pid::Pid        pid_[kMotorSlots] {};    					// 两路摩擦轮速度环 PI
static alg::pid::Pid        feeder_pid_ {};          					// 拨弹盘速度环 PI

static std::mutex           var_mutex_;              					// 保护以下 shell 调试变量
static float                shell_target_        = 0.0f;   				// 摩擦轮目标轮速（shell 镜像，rad/s）
static float                shell_feeder_target_ = 0.0f;   				// 拨弹盘目标转速（shell 镜像，rad/s）
static int16_t              shell_cur0_          = 0;      				// 摩擦轮槽 0 开环电流（shell 镜像，raw）
static int16_t              shell_cur1_          = 0;      				// 摩擦轮槽 1 开环电流（shell 镜像，raw）
static int16_t              shell_feeder_cur_    = 0;      				// 拨弹盘开环电流（shell 镜像，raw）

static std::atomic<float>   target_omega_  {0.0f};   					// 摩擦轮目标轮速 rad/s（0=停转零电流）
static std::atomic<float>   feeder_target_ {0.0f};   					// 拨弹盘目标转速 rad/s（减速后输出轴）
static std::atomic<int16_t> cur_ov_[kMotorSlots] {}; 					 // 摩擦轮开环电流覆盖 raw
static std::atomic<int16_t> feeder_cur_ov_ {0};     		 			// 拨弹盘开环电流覆盖 raw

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

    const float tgt_base = target_omega_.load(std::memory_order_relaxed);
    Command cmd {};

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

        const float tgt = kWheelDir[i] * tgt_base;
        const float ff  = kFricBKt[i] * tgt + kFricCKt[i] * std::tanh(tgt / 10.0f);
        const float cur = std::clamp(pid_[i].Calc(tgt, feedback.motor[i].omega, dt) + ff, -kCurrentMaxA, kCurrentMaxA);

        cmd.current[i] = static_cast<int16_t>(std::lround(cur * kAmpToRaw));
    }

    // 拨弹盘控制：支持开环覆盖（辨识用）；闭环时必须等两路摩擦轮达到目标 50% 以上才允许拨弹
    const int16_t feeder_ov = feeder_cur_ov_.load(std::memory_order_relaxed);
    if (feeder_ov != 0)
    {
        feeder_pid_.Reset();
        cmd.feeder_current = feeder_ov;
    }
    else
    {
        const float f_tgt = feeder_target_.load(std::memory_order_relaxed);
        const bool  friction_ready = (tgt_base >= kFeederReadyMin) && (std::fabs(feedback.motor[0].omega) >= 0.5f * tgt_base) && (std::fabs(feedback.motor[1].omega) >= 0.5f * tgt_base);

        if (!friction_ready || std::fabs(f_tgt) < 0.05f)
        {
            feeder_pid_.Reset();
            cmd.feeder_current = 0;
        }
        else
        {
            const float ff  = kFeederFricCKt * std::tanh(f_tgt / 1.0f);
            const float cur = std::clamp(feeder_pid_.Calc(f_tgt, feedback.feeder.omega, dt) + ff, -kFeederCurMaxA, kFeederCurMaxA);
            cmd.feeder_current = static_cast<int16_t>(std::lround(cur * kFeederAmpToRaw));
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
 * @brief shell 设置拨弹盘目标转速（输出轴 rad/s）
 */
static void SetFeederTarget(const debug::VarEntry&, double value, void*)
{
    feeder_target_.store(static_cast<float>(std::clamp(value, -30.0, 30.0)), std::memory_order_relaxed);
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
 * @brief 初始化发射机构（两路摩擦轮 + 拨弹盘速度环 PI）
 */
bool thread_init()
{
    alg::pid::Pid::Config cfg {};
    cfg.outMax  = kCurrentMaxA;
    cfg.iOutMax = kIntegralMaxA;
    cfg.dt      = 0.001f;
    cfg.kd      = 0.0f;

    for (uint8_t i = 0; i < kMotorSlots; ++i)
    {
        cfg.kp = 2.0f * kLoopZeta * kLoopWn * kJEqKt[i] - kFricBKt[i];
        cfg.ki = kJEqKt[i] * kLoopWn * kLoopWn;
        pid_[i].Init(cfg);

        DUST_LOG_INF("friction%u PI: kp=%.4f ki=%.4f", static_cast<unsigned>(i), static_cast<double>(cfg.kp), static_cast<double>(cfg.ki));
    }

    alg::pid::Pid::Config f_cfg {};
    f_cfg.kp      = 2.0f * kLoopZeta * kFeederWn * kFeederJEqKt;
    f_cfg.ki      = kFeederJEqKt * kFeederWn * kFeederWn;
    f_cfg.kd      = 0.0f;
    f_cfg.iOutMax = kFeederIntMaxA;
    f_cfg.outMax  = kFeederCurMaxA;
    f_cfg.dt      = 0.001f;
    feeder_pid_.Init(f_cfg);

    DUST_LOG_INF("feeder PI: kp=%.4f ki=%.4f", static_cast<double>(f_cfg.kp), static_cast<double>(f_cfg.ki));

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

REGISTER_SHELL_VAR_NOTIFY("friction_target", shell_target_,        var_mutex_, SetTarget,       nullptr);
REGISTER_SHELL_VAR_NOTIFY("feeder_target",   shell_feeder_target_, var_mutex_, SetFeederTarget, nullptr);
REGISTER_SHELL_VAR_NOTIFY("friction_cur0",   shell_cur0_,          var_mutex_, SetCur0,         nullptr);
REGISTER_SHELL_VAR_NOTIFY("friction_cur1",   shell_cur1_,          var_mutex_, SetCur1,         nullptr);
REGISTER_SHELL_VAR_NOTIFY("feeder_cur",      shell_feeder_cur_,    var_mutex_, SetFeederCur,    nullptr);

} // namespace thread::friction
