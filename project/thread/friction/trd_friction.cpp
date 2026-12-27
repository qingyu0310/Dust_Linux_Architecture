/**
 * @file trd_friction.cpp
 * @author qingyu
 * @brief 发射机构周期线程 —— 摩擦轮速度环与拨弹盘（连发力矩环 / 单发角度环 / 推弹保护）薄壳封装
 * @version 3.0
 * @date 2026-12-27
 *
 * @copyright Copyright (c) 2026
 */

#include <algorithm>
#include <chrono>
#include <cmath>
#include <mutex>
#include "Init_entry.hpp"
#include "friction_config.hpp"
#include "modules/friction/friction.hpp"
#include "thread.hpp"
#include "topic/friction/friction.hpp"
#include "topic/vision/vision.hpp"
#include "var.hpp"

namespace thread::friction
{

using modules::friction::FeederMode;
using modules::friction::FrictionConfig;
using modules::friction::FrictionManager;
using namespace topic;
using namespace topic::friction;

constexpr float kControlDt = 0.001f;   // 标称控制周期 s
constexpr float kMinDt     = 0.0001f;  // dt 下限 s
constexpr float kMaxDt     = 0.05f;    // dt 上限 s

static FrictionConfig  config_   {};   // 启动时由 friction.yaml 填充
static FrictionManager friction_ {};   // 发射机构纯控制管理类
static init::Thread    thread_   {};   // 1 kHz 周期线程

static Subscriber<Feedback>               feedback_sub_ {pub_};                 // 反馈订阅者（遥控 + 摩擦轮 + 拨弹盘）
static Subscriber<topic::vision::Command> vision_sub_   {topic::vision::sub_};  // 视觉控制命令订阅者

static bool                                  have_last_tick_ = false;           // 是否已有上一拍时间戳
static std::chrono::steady_clock::time_point last_tick_ {};                     // 上一拍执行时刻

/**
 * @brief shell 变量镜像（仅满足 REGISTER_SHELL_VAR_NOTIFY 签名，回调内只读 value 形参）
 */
struct ShellMirror
{
    int32_t friction_on         = 0;      // 摩擦轮总开关（0=关，1=开）
    int32_t feeder_on           = 0;      // 拨弹盘手动开关（0=关，1=开）
    int32_t feeder_mode         = 0;      // 拨弹模式（0=连发，1=单发）
    float   friction_target     = 0.0f;   // 摩擦轮目标轮速 rad/s
    float   bullet_speed        = 0.0f;   // 期望弹速 m/s
    float   feeder_target       = 0.0f;   // 拨弹盘目标转速 rad/s
    float   feeder_speed        = 0.0f;   // 拨弹盘线速度 m/s
    float   feeder_torque       = 0.0f;   // 拨弹盘直接力矩目标 N·m
    int32_t feeder_unjam        = 0;      // 手动退弹触发标志（写非 0 触发一次）
    int16_t cur0                = 0;      // 摩擦轮槽 0 开环电流 raw
    int16_t cur1                = 0;      // 摩擦轮槽 1 开环电流 raw
    int16_t feeder_cur          = 0;      // 拨弹盘开环电流 raw
    float   vision_feeder_omega = 15.0f;  // 视觉接管拨弹目标转速 rad/s
};

static std::mutex  var_mutex_;            // 保护 shell 变量访问
static ShellMirror shell_ {};             // shell 注册镜像

/**
 * @brief 周期任务：取反馈与视觉命令 → 调用管理类计算 → 发布下行电流命令
 * @param context 未使用
 * @return Continue=正常
 */
static init::Thread::TaskResult Task(void* context)
{
    (void)context;

    const auto now = std::chrono::steady_clock::now();
    float dt = kControlDt;
    if (have_last_tick_)
    {
        dt = std::clamp(std::chrono::duration<float>(now - last_tick_).count(), kMinDt, kMaxDt);
    }
    last_tick_      = now;
    have_last_tick_ = true;

    Feedback feedback {};
    feedback_sub_.TakeLatest(feedback);

    topic::vision::Command vcmd {};
    const bool vision_fresh = (vision_sub_.TakeLatest(vcmd) == Take::Ok);

    Command cmd {};
    friction_.Tick(feedback, vcmd, vision_fresh, dt, cmd);
    sub_.Publish(cmd);

    return init::Thread::TaskResult::Continue;
}

/**
 * @brief shell 开关摩擦轮（0=关，非 0=按 YAML default_bullet_speed 开）
 */
static void SetFrictionOn(const debug::VarEntry&, double value, void*)
{
    friction_.SetFrictionEnabled(std::fabs(value) >= 0.5);
}

/**
 * @brief shell 设置摩擦轮目标轮速（rad/s）
 */
static void SetTarget(const debug::VarEntry&, double value, void*)
{
    friction_.SetWheelOmega(static_cast<float>(value));
}

/**
 * @brief shell 按期望弹速（m/s）设置摩擦轮转速
 */
static void SetBulletSpeed(const debug::VarEntry&, double value, void*)
{
    friction_.SetBulletSpeed(static_cast<float>(value));
}

/**
 * @brief shell 开关拨弹盘（0=关，非 0=按 YAML default_speed 开）
 */
static void SetFeederOn(const debug::VarEntry&, double value, void*)
{
    friction_.SetFeederEnabled(std::fabs(value) >= 0.5);
}

/**
 * @brief shell 切换拨弹模式（0=连发力矩环，非 0=单发角度环）
 */
static void SetFeederMode(const debug::VarEntry&, double value, void*)
{
    friction_.SetFeederMode((std::fabs(value) >= 0.5) ? FeederMode::Single : FeederMode::Burst);
}

/**
 * @brief shell 设置拨弹盘目标转速（输出轴 rad/s）
 */
static void SetFeederTarget(const debug::VarEntry&, double value, void*)
{
    friction_.SetFeederOmega(static_cast<float>(value));
}

/**
 * @brief shell 按线速度（m/s）设置拨弹盘目标转速
 */
static void SetFeederSpeed(const debug::VarEntry&, double value, void*)
{
    friction_.SetFeederLinearSpeed(static_cast<float>(value));
}

/**
 * @brief shell 设置拨弹盘直接力矩目标（N·m，非 0 时跳过模式控制）
 */
static void SetFeederTorque(const debug::VarEntry&, double value, void*)
{
    friction_.SetFeederTorque(static_cast<float>(value));
}

/**
 * @brief shell 触发一次手动退弹动作（写非 0 触发）
 */
static void SetFeederUnjam(const debug::VarEntry&, double value, void*)
{
    if (std::fabs(value) >= 0.5)
    {
        friction_.RequestUnjam();
    }
}

/**
 * @brief shell 设置摩擦轮槽 0 开环电流（raw，非 0 覆盖闭环）
 */
static void SetCur0(const debug::VarEntry&, double value, void*)
{
    friction_.SetWheelOverride(0, static_cast<int16_t>(std::clamp(value, -6000.0, 6000.0)));
}

/**
 * @brief shell 设置摩擦轮槽 1 开环电流（raw，非 0 覆盖闭环）
 */
static void SetCur1(const debug::VarEntry&, double value, void*)
{
    friction_.SetWheelOverride(1, static_cast<int16_t>(std::clamp(value, -6000.0, 6000.0)));
}

/**
 * @brief shell 设置拨弹盘开环电流（raw，非 0 最高优先级）
 */
static void SetFeederCur(const debug::VarEntry&, double value, void*)
{
    friction_.SetFeederOverride(static_cast<int16_t>(std::clamp(value, -6000.0, 6000.0)));
}

/**
 * @brief shell 设置视觉接管拨弹目标转速（rad/s）
 */
static void SetVisionFeederOmega(const debug::VarEntry&, double value, void*)
{
    friction_.SetVisionFeederOmega(static_cast<float>(value));
}

/**
 * @brief 初始化发射机构参数与控制器
 * @return true=成功
 */
bool thread_init()
{
    LoadConfigFromYaml(config_);
    friction_.Init(config_);
    {
        std::lock_guard<std::mutex> lock(var_mutex_);
        shell_.vision_feeder_omega = friction_.VisionFeederOmega();
    }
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

REGISTER_SHELL_VAR_NOTIFY("friction_on",         shell_.friction_on,         var_mutex_, SetFrictionOn,        nullptr);
REGISTER_SHELL_VAR_NOTIFY("feeder_on",           shell_.feeder_on,           var_mutex_, SetFeederOn,          nullptr);
REGISTER_SHELL_VAR_NOTIFY("feeder_mode",         shell_.feeder_mode,         var_mutex_, SetFeederMode,        nullptr);
REGISTER_SHELL_VAR_NOTIFY("friction_target",     shell_.friction_target,     var_mutex_, SetTarget,            nullptr);
REGISTER_SHELL_VAR_NOTIFY("bullet_speed",        shell_.bullet_speed,        var_mutex_, SetBulletSpeed,       nullptr);
REGISTER_SHELL_VAR_NOTIFY("feeder_target",       shell_.feeder_target,       var_mutex_, SetFeederTarget,      nullptr);
REGISTER_SHELL_VAR_NOTIFY("feeder_speed",        shell_.feeder_speed,        var_mutex_, SetFeederSpeed,       nullptr);
REGISTER_SHELL_VAR_NOTIFY("feeder_torque",       shell_.feeder_torque,       var_mutex_, SetFeederTorque,      nullptr);
REGISTER_SHELL_VAR_NOTIFY("feeder_unjam",        shell_.feeder_unjam,        var_mutex_, SetFeederUnjam,       nullptr);
REGISTER_SHELL_VAR_NOTIFY("friction_cur0",       shell_.cur0,                var_mutex_, SetCur0,              nullptr);
REGISTER_SHELL_VAR_NOTIFY("friction_cur1",       shell_.cur1,                var_mutex_, SetCur1,              nullptr);
REGISTER_SHELL_VAR_NOTIFY("feeder_cur",          shell_.feeder_cur,          var_mutex_, SetFeederCur,         nullptr);
REGISTER_SHELL_VAR_NOTIFY("vision_feeder_omega", shell_.vision_feeder_omega, var_mutex_, SetVisionFeederOmega, nullptr);

} // namespace thread::friction
