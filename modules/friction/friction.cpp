/**
 * @file friction.cpp
 * @author qingyu
 * @brief 发射机构总合管理类实现 —— 摩擦轮速度环 + 拨弹盘仲裁 + 调试日志
 * @version 1.0
 * @date 2026-12-27
 *
 * @copyright Copyright (c) 2026
 */

#include "modules/friction/friction.hpp"

#include <algorithm>
#include <cmath>
#include "log.hpp"

namespace modules::friction
{

static constexpr float kAmpToRaw        = 16384.0f / 20.0f;    // C620 电流换算：20 A ↔ 16384 raw
static constexpr float kMaxWheelOmega   = 900.0f;              // 摩擦轮目标角速度上限 rad/s
static constexpr float kMaxBulletSpeed  = 30.0f;               // 期望弹速上限 m/s
static constexpr float kMaxFeederOmega  = 30.0f;               // 拨弹盘目标角速度上限 rad/s
static constexpr float kMaxFeederSpeed  = 1.5f;                // 拨弹盘线速度上限 m/s
static constexpr float kMaxDirectTorque = 1.5f;                // 直接力矩目标上限 N·m
static constexpr float kWheelTanhRad    = 10.0f;               // 摩擦轮库仑前馈平滑宽度 rad/s
static constexpr float kWheelStopOmega  = 1.0f;                // 摩擦轮停转死区 rad/s
static constexpr float kMinShotDropRadS = 10.0f;               // 出弹掉速最小绝对阈值 rad/s
static constexpr float kReadyRatio      = 0.5f;                // 摩擦轮就绪速度比例
static constexpr float kRadToDeg        = 57.29577951308232f;  // 弧度 → 度

/**
 * @brief 线速度（m/s）按有效半径换算并限幅为角速度（rad/s）
 */
static float LinearToOmega(float linear, float max_linear, float radius, float min_omega, float max_omega)
{
    if (radius <= 1e-4f)
    {
        return 0.0f;
    }
    const float clamped = std::clamp(linear, -max_linear, max_linear);
    return std::clamp(clamped / radius, min_omega, max_omega);
}

/**
 * @brief 初始化两路摩擦轮速度环 PI 与拨弹盘控制器
 */
void FrictionManager::Init(const FrictionConfig& cfg)
{
    cfg_ = cfg;

    alg::pid::Pid::Config pid_cfg {};
    pid_cfg.outMax  = cfg_.wheel.current_max_a;
    pid_cfg.iOutMax = cfg_.wheel.integral_max_a;
    pid_cfg.dt      = 0.001f;
    pid_cfg.kd      = 0.0f;

    for (uint8_t i = 0; i < kWheelSlots; ++i)
    {
        pid_cfg.kp = 2.0f * cfg_.wheel.loop_zeta * cfg_.wheel.loop_wn * cfg_.wheel.j_eq_kt[i]
                   - cfg_.wheel.fric_b_kt[i];
        pid_cfg.ki = cfg_.wheel.j_eq_kt[i] * cfg_.wheel.loop_wn * cfg_.wheel.loop_wn;
        pid_[i].Init(pid_cfg);

        DUST_LOG_INF("friction%u PI: kp=%.4f ki=%.4f",
                     static_cast<unsigned>(i),
                     static_cast<double>(pid_cfg.kp),
                     static_cast<double>(pid_cfg.ki));
    }

    feeder_.Init(cfg_.feeder);

    const float default_omega = LinearToOmega(cfg_.feeder.default_speed, kMaxFeederSpeed,
                                              0.5f * cfg_.feeder.diameter_m,
                                              -kMaxFeederOmega, kMaxFeederOmega);
    if (default_omega != 0.0f)
    {
        vision_feeder_omega_.store(default_omega, std::memory_order_relaxed);
    }

    DUST_LOG_INF("feeder: burst torque=%.2f Nm | single angle kp=%.2f ki=%.2f kd=%.2f",
                 static_cast<double>(cfg_.feeder.feed_torque_nm),
                 static_cast<double>(cfg_.feeder.pos_kp),
                 static_cast<double>(cfg_.feeder.pos_ki),
                 static_cast<double>(cfg_.feeder.pos_kd));
}

/**
 * @brief 复位两路摩擦轮 PI 与拨弹盘状态机
 */
void FrictionManager::Reset()
{
    for (uint8_t i = 0; i < kWheelSlots; ++i)
    {
        pid_[i].Reset();
    }
    feeder_.Reset();
}

/**
 * @brief 判断双摩擦轮是否均已起转到就绪转速
 */
bool FrictionManager::IsFrictionReady(const topic::friction::Feedback& feedback, float tgt_base) const
{
    return (tgt_base >= cfg_.wheel.feeder_ready_min)
        && (std::fabs(feedback.motor[0].omega) >= kReadyRatio * tgt_base)
        && (std::fabs(feedback.motor[1].omega) >= kReadyRatio * tgt_base);
}

/**
 * @brief 判断本拍摩擦轮是否出现满足出弹阈值的掉速
 */
bool FrictionManager::IsShotDrop(const topic::friction::Feedback& feedback, float tgt_base, bool ready) const
{
    if (!ready)
    {
        return false;
    }
    const float drop_thresh = std::max(kMinShotDropRadS, tgt_base * (cfg_.feeder.shot_drop_pct * 0.01f));
    const float min_wheel   = std::min(std::fabs(feedback.motor[0].omega), std::fabs(feedback.motor[1].omega));
    return min_wheel < (tgt_base - drop_thresh);
}

/**
 * @brief 计算两路摩擦轮输出（PI + 摩擦前馈 + 掉速补推 + 双轮同步）
 */
void FrictionManager::StepWheels(const topic::friction::Feedback& feedback,
                                 float tgt_base,
                                 float dt,
                                 int16_t (&out_cur)[kWheelSlots])
{
    const bool  both_closed = (std::fabs(tgt_base) >= kWheelStopOmega)
                           && (wheel_override_[0].load(std::memory_order_relaxed) == 0)
                           && (wheel_override_[1].load(std::memory_order_relaxed) == 0);
    const float sync_diff   = both_closed
                            ? (std::fabs(feedback.motor[1].omega) - std::fabs(feedback.motor[0].omega))
                            : 0.0f;

    for (uint8_t i = 0; i < kWheelSlots; ++i)
    {
        const int16_t ov = wheel_override_[i].load(std::memory_order_relaxed);
        if (ov != 0)
        {
            pid_[i].Reset();
            out_cur[i] = ov;
            continue;
        }

        if (std::fabs(tgt_base) < kWheelStopOmega)
        {
            pid_[i].Reset();
            out_cur[i] = 0;
            continue;
        }

        const float tgt   = cfg_.wheel.wheel_dir[i] * tgt_base;
        const float w_abs = std::fabs(feedback.motor[i].omega);
        const float drop  = std::max(0.0f, (tgt_base - w_abs) - cfg_.wheel.boost_deadband);
        const float ff    = cfg_.wheel.fric_b_kt[i] * tgt
                          + cfg_.wheel.fric_c_kt[i] * std::tanh(tgt / kWheelTanhRad);
        const float boost = cfg_.wheel.wheel_dir[i] * cfg_.wheel.boost_kp * drop;
        const float sync  = (i == 0 ? 1.0f : -1.0f) * cfg_.wheel.wheel_dir[i] * cfg_.wheel.sync_kp * sync_diff;
        const float cur   = std::clamp(pid_[i].Calc(tgt, feedback.motor[i].omega, dt) + ff + boost + sync,
                                       -cfg_.wheel.current_max_a, cfg_.wheel.current_max_a);
        out_cur[i] = static_cast<int16_t>(std::lround(cur * kAmpToRaw));
    }
}

/**
 * @brief 单拍主流程：失能门禁 → 摩擦轮控制 → 视觉/手动拨弹仲裁 → 调试日志
 */
void FrictionManager::Tick(const topic::friction::Feedback& feedback,
                           const topic::vision::Command& vcmd,
                           bool vision_fresh,
                           float dt,
                           topic::friction::Command& out)
{
    out = topic::friction::Command {};

    // SA 未开：复位内部状态并输出全零电流
    if (!feedback.remote.IsOn(topic::ecat_rx_pdo::Control::Robot))
    {
        Reset();
        return;
    }

    const float tgt_base       = wheel_target_.load(std::memory_order_relaxed);
    const bool  friction_ready = IsFrictionReady(feedback, tgt_base);

    StepWheels(feedback, tgt_base, dt, out.current);

    // 视觉接管与手动目标独立仲裁：视觉退出时自然回落到手动目标，互不覆写
    const bool  vision_fire  = friction_ready && vision_fresh && (vcmd.mode == 2);
    const float feeder_omega = vision_fire
                             ? vision_feeder_omega_.load(std::memory_order_relaxed)
                             : manual_feeder_omega_.load(std::memory_order_relaxed);

    const FeederInput feeder_in {
        feedback.feeder,
        static_cast<FeederMode>(feeder_mode_.load(std::memory_order_relaxed)),
        feeder_omega,
        feeder_torque_.load(std::memory_order_relaxed),
        feeder_override_.load(std::memory_order_relaxed),
        unjam_req_.exchange(false, std::memory_order_relaxed),
        IsShotDrop(feedback, tgt_base, friction_ready),
        dt,
    };
    out.feeder_current = feeder_.Step(feeder_in);

    const auto& fd = feeder_.Debug();
    DUST_LOG_DBG("friction",
                 "tgt=%.1f rdy=%u vis=%u mode=%u unjam=%u s_st=%u crp=%u rem=%.1fdeg f_ref=%.2fA",
                 static_cast<double>(tgt_base),
                 friction_ready ? 1U : 0U,
                 vision_fire ? 1U : 0U,
                 static_cast<unsigned>(feeder_in.mode),
                 static_cast<unsigned>(fd.unjam_state),
                 static_cast<unsigned>(fd.single_state),
                 fd.creeping ? 1U : 0U,
                 static_cast<double>(fd.single_rem_rad * kRadToDeg),
                 static_cast<double>(fd.cur_ref_a));
}

void FrictionManager::SetFrictionEnabled(bool on)
{
    const float omega = on
                      ? LinearToOmega(cfg_.wheel.default_bullet_speed, kMaxBulletSpeed,
                                      cfg_.wheel.wheel_radius_m, 0.0f, kMaxWheelOmega)
                      : 0.0f;
    wheel_target_.store(omega, std::memory_order_relaxed);
}

void FrictionManager::SetWheelOmega(float omega_rad_s)
{
    wheel_target_.store(std::clamp(omega_rad_s, 0.0f, kMaxWheelOmega), std::memory_order_relaxed);
}

void FrictionManager::SetBulletSpeed(float speed_m_s)
{
    const float omega = LinearToOmega(speed_m_s, kMaxBulletSpeed,
                                      cfg_.wheel.wheel_radius_m, 0.0f, kMaxWheelOmega);
    wheel_target_.store(omega, std::memory_order_relaxed);
}

void FrictionManager::SetWheelOverride(uint8_t slot, int16_t raw)
{
    if (slot < kWheelSlots)
    {
        wheel_override_[slot].store(raw, std::memory_order_relaxed);
    }
}

void FrictionManager::SetFeederEnabled(bool on)
{
    const float omega = on
                      ? LinearToOmega(cfg_.feeder.default_speed, kMaxFeederSpeed,
                                      0.5f * cfg_.feeder.diameter_m,
                                      -kMaxFeederOmega, kMaxFeederOmega)
                      : 0.0f;
    manual_feeder_omega_.store(omega, std::memory_order_relaxed);
}

void FrictionManager::SetFeederMode(FeederMode mode)
{
    feeder_mode_.store(static_cast<uint8_t>(mode), std::memory_order_relaxed);
}

void FrictionManager::SetFeederOmega(float omega_rad_s)
{
    manual_feeder_omega_.store(std::clamp(omega_rad_s, -kMaxFeederOmega, kMaxFeederOmega),
                               std::memory_order_relaxed);
}

void FrictionManager::SetFeederLinearSpeed(float speed_m_s)
{
    const float omega = LinearToOmega(speed_m_s, kMaxFeederSpeed,
                                      0.5f * cfg_.feeder.diameter_m,
                                      -kMaxFeederOmega, kMaxFeederOmega);
    manual_feeder_omega_.store(omega, std::memory_order_relaxed);
}

void FrictionManager::SetFeederTorque(float torque_nm)
{
    feeder_torque_.store(std::clamp(torque_nm, -kMaxDirectTorque, kMaxDirectTorque),
                         std::memory_order_relaxed);
}

void FrictionManager::SetFeederOverride(int16_t raw)
{
    feeder_override_.store(raw, std::memory_order_relaxed);
}

void FrictionManager::SetVisionFeederOmega(float omega_rad_s)
{
    vision_feeder_omega_.store(std::clamp(omega_rad_s, -kMaxFeederOmega, kMaxFeederOmega),
                               std::memory_order_relaxed);
}

void FrictionManager::RequestUnjam()
{
    unjam_req_.store(true, std::memory_order_relaxed);
}

float FrictionManager::VisionFeederOmega() const
{
    return vision_feeder_omega_.load(std::memory_order_relaxed);
}

} // namespace modules::friction
