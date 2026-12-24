/**
 * @file trd_chassis.cpp
 * @author qingyu
 * @brief 全向轮底盘线程 —— 遥控速度 → 逆运动学 → 四轮角速度环 → 电机命令话题
 * @version 0.6
 * @date 2026-12-10
 *
 * @copyright Copyright (c) 2026
 *
 * 控制闭环全部在上位机：遥控与电机反馈来自 EtherCAT 线程发布的 topic，
 * 算出的四轮电流经 topic::chassis::sub_ 交给 EtherCAT 线程
 * 写进 RxPDO 电机命令区，再由主站周期下发到从站。
 */

#include "Init_entry.hpp"
#include "chassis_config.hpp"
#include "log.hpp"
#include "thread.hpp"
#include "var.hpp"
#include "trd_chassis.hpp"
#include "../gimbal/trd_gimbal.hpp"
#include "algorithm/controller/pid/pid.hpp"
#include "topic/chassis/chassis.hpp"
#include "topic/gimbal/gimbal.hpp"
#include <algorithm>
#include <atomic>

std::atomic<float> g_chassis_omega_rad_s { 0.0f };   // 四轮编码器反算底盘角速度 rad/s（供云台前馈读取）
#include <chrono>
#include <cmath>
#include <cstdint>
#include <mutex>

namespace thread::chassis
{

using namespace topic::chassis;
using namespace topic;
using namespace alg::pid;
using topic::ecat_rx_pdo::Control;
using topic::ecat_rx_pdo::Switch;
using topic::ecat_rx_pdo::SwitchPos;

static init::Thread thread_ {};
static std::mutex   var_mutex_;           			// chassis_v / chassis_w 的 shell 访问锁
static ChassisParams params_ {};                    // 底盘运行时参数（chassis.yaml）

static Pid   pid_[kMotorCount] {};        			// 四轮速度环
static float last_target_[kMotorCount] {};        	// 惯性前馈上一拍目标
static bool  target_valid_[kMotorCount] {};       	// 闭环切入首拍不做目标差分

static Subscriber<Feedback>                feedback_sub_ {pub_};                   // 反馈订阅者（遥控 + 电机）
static Subscriber<topic::gimbal::Feedback> gimbal_sub_   {topic::gimbal::pub_};    // 云台反馈（取大小 yaw 关节角）
static topic::gimbal::Feedback             gimbal_cache_ {};                        		// 最新一帧云台反馈

static std::chrono::steady_clock::time_point last_tick_ {};  	 // 上一拍时刻
static bool have_last_tick_ = false;              				 // 是否已有上一拍时刻

/**
 * @brief 摩擦前馈电流：按该轮辨识的库仑+黏性+静摩擦模型算出维持该转速所需电流
 *
 * 方向由目标转速决定（几乎阶跃，保证低速也能给满静摩擦），
 * 静摩擦按实际转速衰减（轮子真正停住时才是满值）。
 *
 * @param wheel  轮号
 * @param target 目标转速 rad/s
 * @param omega  实际转速 rad/s
 * @return 前馈电流 A
 */
static float FrictionFeedforward(uint8_t wheel, float target, float omega)
{
    const bool  forward  = (target >= 0.0f);
    const float a        = forward ? params_.fric_a[wheel] : params_.fric_a_neg[wheel];
    const float b        = forward ? params_.fric_b[wheel] : params_.fric_b_neg[wheel];
    const float a_static = forward ? params_.fric_static[wheel] : params_.fric_static_neg[wheel];

    // 方向：用目标转速，平滑宽度小，低速目标也能拿到满静摩擦
    const float s = std::tanh(target / params_.fric_static_smooth);

    // 静摩擦随实际转速平方指数衰减回库仑值
    const float r     = omega / params_.fric_smooth;
    const float a_eff = a + (a_static - a) * std::exp(-r * r);

    return a_eff * s + b * target;
}

/**
 * @brief 加速度前馈：按目标转速变化率给出 J·α 对应的电流
 *
 * @param wheel 轮号
 * @param omega 目标转速 rad/s
 * @param dt    控制周期 s
 * @return 惯性前馈电流 A
 */
static float InertiaFeedforward(uint8_t wheel, float omega, float dt)
{
    float accel = 0.0f;

    if (target_valid_[wheel] && dt > 1.0e-4f)
    {
        accel = std::clamp((omega - last_target_[wheel]) / dt, -params_.accel_limit, params_.accel_limit);
    }

    last_target_[wheel]  = omega;
    target_valid_[wheel] = true;

    return params_.j_eq[wheel] * accel;
}

/**
 * @brief 每轮速度 PI + 摩擦/惯性前馈，总电流限幅并按总输出做条件积分
 */
static float SpeedCurrent(uint8_t wheel, float target, float omega, float dt)
{
    auto& ctrl   = pid_[wheel];
    const float feedforward     = FrictionFeedforward(wheel, target, omega) + InertiaFeedforward(wheel, target, dt);
    const float integral_before = ctrl.GetIntegralError();

    float feedback = ctrl.Calc(target, omega, dt);

    const float integral_delta = ctrl.GetKi() * (ctrl.GetIntegralError() - integral_before);
    const float requested      = feedback + feedforward;

    // PI 内部只能看到反馈电流；前馈使总输出饱和时，也不能继续向饱和方向积分。
    if ((requested > params_.control_current_max && integral_delta > 0.0f) || (requested < -params_.control_current_max && integral_delta < 0.0f))
    {
        ctrl.SetIntegralError(integral_before);
        feedback -= integral_delta;
    }

    return std::clamp(feedback + feedforward, -params_.control_current_max, params_.control_current_max);
}

/**
 * @brief 重置速度环
 */
static void ResetSpeedControl(uint8_t wheel)
{
    pid_[wheel].Reset();
    target_valid_[wheel] = false;
}

/**
 * @brief 任务单拍：读遥控与电机反馈 → 逆运动学 → 四轮速度环 → 发布 CAN 电流帧
 *
 * @param context 未使用
 * @return Continue=正常
 */
static init::Thread::TaskResult Task(void* context)
{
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

    // 每拍读通道里的最新反馈；通道没有有效消息时保持全零（未使能）
    Feedback feedback {};
    feedback_sub_.TakeLatest(feedback);

    if (topic::gimbal::Feedback gf {}; gimbal_sub_.TakeLatest(gf) == Take::Ok)
    {
        gimbal_cache_ = gf;
    }

    float v_limit = 0.0f, w_limit = 0.0f, yaw_offset_deg = 0.0f;
    float nav_vx = 0.0f, nav_vy = 0.0f;
    {
        std::lock_guard<std::mutex> lock(var_mutex_);
        v_limit        = chassis_v;
        w_limit        = chassis_w;
        yaw_offset_deg = chassis_yaw_offset;
        nav_vx         = chassis_nav_vx;
        nav_vy         = chassis_nav_vy;
    }

    const bool      enabled = feedback.remote.IsOn(Control::Robot);
    const SwitchPos sb      = feedback.remote.GetSwitch(Switch::Nav);
    const bool      spin    = (sb == SwitchPos::Up);
    const bool      nav     = (sb == SwitchPos::Down);

    float vx = 0.0f;
    float vy = 0.0f;

    if (enabled)
    {
        float vx_cmd = 0.0f;
        float vy_cmd = 0.0f;
        if (nav)
        {
            const float v_max = std::fabs(v_limit);
            vx_cmd = std::clamp(nav_vx, -v_max, v_max);
            vy_cmd = std::clamp(nav_vy, -v_max, v_max);
        }
        else
        {
            vx_cmd = feedback.remote.axis[0] * v_limit;
            vy_cmd = feedback.remote.axis[1] * v_limit;
        }

        const auto&   big_cfg   = thread::gimbal::kBigYawConfig.motor;
        const auto&   small_cfg = thread::gimbal::kSmallYawConfig.motor;
        const uint8_t big_slot   = static_cast<uint8_t>(thread::gimbal::Slot::BigYaw);
        const uint8_t small_slot = static_cast<uint8_t>(thread::gimbal::Slot::SmallYaw);

        const float big_joint   = big_cfg.direction * gimbal_cache_.motor[big_slot].position - big_cfg.zero_offset;
        const float small_joint = small_cfg.direction * gimbal_cache_.motor[small_slot].position - small_cfg.zero_offset;
        const float theta       = big_joint + small_joint - yaw_offset_deg * thread::gimbal::kDegToRad;

        const float cs = std::cos(theta);
        const float sn = std::sin(theta);
        vx = vx_cmd * cs - vy_cmd * sn;
        vy = vx_cmd * sn + vy_cmd * cs;
    }

    float target[kMotorCount] {};
    float current[kMotorCount] {};

    if (!enabled)
    {
        for (uint8_t i = 0; i < kMotorCount; ++i)
        {
            ResetSpeedControl(i);
        }
    }
    else
    {
        static constexpr float kInvSqrt2 = 0.70710678f;   // 45° 全向轮投影 cos(45°) = 1/sqrt(2)

        // 轮角速度 = 底盘线速度 / 轮半径
        const float mx         = vx / params_.wheel_radius;
        const float my         = vy / params_.wheel_radius;
        const float wz_chassis = spin ? w_limit : 0.0f;
        const float wz         = (params_.wheel_radius > 1e-4f) ? (wz_chassis * (params_.chassis_radius / params_.wheel_radius)) : 0.0f;

        target[0] = (-mx + my) * kInvSqrt2 + wz;
        target[1] = (-mx - my) * kInvSqrt2 + wz;
        target[2] = ( mx - my) * kInvSqrt2 + wz;
        target[3] = ( mx + my) * kInvSqrt2 + wz;

        for (uint8_t i = 0; i < kMotorCount; ++i)
        {
            const float omega = feedback.motor[i].omega;

            // 目标为 0 且已停稳才清积分断流；还在滑行时继续用速度环主动刹停
            if (std::fabs(target[i]) < params_.stop_target && std::fabs(omega) < 0.3f)
            {
                ResetSpeedControl(i);
                continue;
            }

            // 摩擦前馈补偿维持该转速所需的电流，惯性前馈补偿加减速，PI 只修残差
            current[i] = SpeedCurrent(i, target[i], omega, dt);
        }
    }

    Command command {};
    command.Fill(current);
    sub_.Publish(command);

    const float wheel_spin_avg = 0.25f * (feedback.motor[0].omega + feedback.motor[1].omega
                                        + feedback.motor[2].omega + feedback.motor[3].omega);
    const float chassis_omega_meas = (params_.chassis_radius > 1e-4f)
                                         ? (wheel_spin_avg * (params_.wheel_radius / params_.chassis_radius))
                                         : 0.0f;
    g_chassis_omega_rad_s.store(chassis_omega_meas, std::memory_order_relaxed);

    DUST_LOG_DBG("chassis",
                 "enabled=%u spin=%u rx=%.3f ry=%.3f vx=%.3f vy=%.3f w=%.1f current=%.2f/%.2f/%.2f/%.2f "
                 "omega=%.2f/%.2f/%.2f/%.2f dt_ms=%.2f",
                 enabled ? 1U : 0U, spin ? 1U : 0U,
                 static_cast<double>(feedback.remote.axis[0]), static_cast<double>(feedback.remote.axis[1]),
                 static_cast<double>(vx), static_cast<double>(vy), static_cast<double>(spin ? w_limit : 0.0f),
                 static_cast<double>(current[0]), static_cast<double>(current[1]),
                 static_cast<double>(current[2]), static_cast<double>(current[3]),
                 static_cast<double>(feedback.motor[0].omega), static_cast<double>(feedback.motor[1].omega),
                 static_cast<double>(feedback.motor[2].omega), static_cast<double>(feedback.motor[3].omega),
                 static_cast<double>(dt * 1000.0f));

    return init::Thread::TaskResult::Continue;
}

/**
 * @brief 初始化四轮速度环参数
 *
 * 电流域模型 J*dω/dt+b*ω=I-I_friction，按每轮 J/b 配置相同的名义闭环极点。
 *
 * @return true=成功
 */
bool thread_init()
{
    LoadConfigFromYaml(params_);
    {
        std::lock_guard<std::mutex> lock(var_mutex_);
        chassis_v          = params_.v_scale;
        chassis_w          = params_.w_spin;
        chassis_yaw_offset = params_.yaw_offset_deg;
    }

    Pid::Config pid_cfg {};

    pid_cfg.outMax  = params_.control_current_max;
    pid_cfg.iOutMax = params_.integral_current_max;
    pid_cfg.dt      = 0.001f;
    pid_cfg.kd      = 0.0f;

    for (uint8_t i = 0; i < kMotorCount; ++i)
    {
        const float b  = 0.5f * (params_.fric_b[i] + params_.fric_b_neg[i]);
        const float kp = 2.0f * params_.speed_loop_zeta * params_.speed_loop_wn * params_.j_eq[i] - b;
        const float ki = params_.j_eq[i] * params_.speed_loop_wn * params_.speed_loop_wn;

        pid_cfg.kp = kp;
        pid_cfg.ki = ki;
        pid_[i].Init(pid_cfg);

        DUST_LOG_INF("wheel%u PI: kp=%.6f ki=%.6f", static_cast<unsigned>(i), static_cast<double>(kp), static_cast<double>(ki));
    }

    DUST_LOG_INF("chassis ready");

    return true;
}

/**
 * @brief 启动底盘线程
 * @return true=成功
 */
bool thread_start()
{
    thread_.Start(Task, DUST_MSEC(1), nullptr, "chassis", ThreadFaultConfig{nullptr, nullptr, ThreadFaultPolicy::Isolate, false});

    return true;
}

/**
 * @brief 通知底盘线程停止
 */
void thread_stop()
{
    thread_.RequestStop();
}

/**
 * @brief 等待底盘线程退出
 */
void thread_join()
{
    thread_.Join();
}

REGISTER_SHELL_VAR("chassis_v",          chassis_v,          var_mutex_);
REGISTER_SHELL_VAR("chassis_w",          chassis_w,          var_mutex_);
REGISTER_SHELL_VAR("chassis_yaw_offset", chassis_yaw_offset, var_mutex_);
REGISTER_SHELL_VAR("chassis_nav_vx",     chassis_nav_vx,     var_mutex_);
REGISTER_SHELL_VAR("chassis_nav_vy",     chassis_nav_vy,     var_mutex_);

REGISTER_INIT(thread_init, LateInit, Mid, "chassis_init");
REGISTER_THREAD(thread_start, LateThread, thread_stop, thread_join, "chassis_start");

} // namespace thread::chassis
