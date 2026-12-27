/**
 * @file feeder.cpp
 * @author qingyu
 * @brief 拨弹盘控制模块实现 —— 连发力矩环、单发相对角度步进与推弹保护
 * @version 1.0
 * @date 2026-12-27
 *
 * @copyright Copyright (c) 2026
 */

#include "modules/friction/feeder.hpp"
#include "algorithm/controller/feedforward/friction_ff.hpp"

#include <algorithm>
#include <cmath>
#include "log.hpp"

namespace modules::friction
{

static constexpr float kTwoPi          = 6.283185307179586f;   // 2π
static constexpr float kFeederAmpToRaw = 10000.0f / 10.0f;     // C610 电流换算：10 A ↔ 10000 raw
static constexpr float kMinOmegaRadS   = 0.05f;                // 供弹使能最小目标角速度 rad/s
static constexpr float kMinTorqueNm    = 0.005f;               // 直接力矩模式最小阈值 N·m
static constexpr float kArriveBandRad  = 0.04f;                // 单发槽位到位判据 rad（≈2.3°）
static constexpr float kEmptyDelayS    = 0.04f;                // 到位未出弹后等待多久启动慢爬 s
static constexpr float kFricSmoothRad  = 0.03f;                // 单发库仑前馈 tanh 平滑宽度 rad
static constexpr float kMinWaitS       = 0.05f;                // 单发出弹后最小等待时间 s
static constexpr float kMinCreepOmega  = 0.5f;                 // 慢爬最小角速度 rad/s

/**
 * @brief 初始化拨弹盘参数并复位全部状态
 */
void FeederController::Init(const FeederConfig& cfg)
{
    cfg_ = cfg;
    Reset();
}

/**
 * @brief 复位退弹状态机、单发状态机与调试快照
 */
void FeederController::Reset()
{
    unjam_state_      = UnjamState::Idle;
    unjam_manual_     = false;
    unjam_timer_s_    = 0.0f;
    jam_detect_s_     = 0.0f;
    jam_clear_s_      = 0.0f;
    jam_streak_       = 0;
    jam_cap_logged_   = false;
    unjam_cooldown_s_ = 0.0f;
    burst_torque_i_   = 0.0f;
    ResetSingle();
    debug_ = FeederDebug {};
}

/**
 * @brief 清空单发角度环状态
 */
void FeederController::ResetSingle()
{
    single_state_      = SingleState::Feed;
    single_active_     = false;
    creeping_          = false;
    single_wait_s_     = 0.0f;
    single_empty_s_    = 0.0f;
    single_rem_rad_    = 0.0f;
    single_pos_i_      = 0.0f;
    shot_drop_latched_ = false;
}

/**
 * @brief 以当前角度为基准启动一次槽位步进
 */
void FeederController::StartSingleStep(float step_rad)
{
    single_state_   = SingleState::Feed;
    creeping_       = false;
    single_wait_s_  = 0.0f;
    single_empty_s_ = 0.0f;
    single_rem_rad_ = step_rad;
    single_pos_i_   = 0.0f;
}

/**
 * @brief 计算本次退弹反转时长：手动固定用基础时长，自动卡弹按连续次数递增并封顶
 */
float FeederController::CalcReverseMs(bool manual) const
{
    const float base_ms = std::max(cfg_.unjam.reverse_ms, 0.0f);
    if (manual)
    {
        return base_ms;
    }
    const float step_ms = std::max(cfg_.unjam.reverse_step_ms, 0.0f);
    const float max_ms  = std::max(cfg_.unjam.reverse_max_ms, base_ms);
    const float extra   = step_ms * static_cast<float>(jam_streak_ > 0 ? jam_streak_ - 1U : 0U);
    return std::clamp(base_ms + extra, base_ms, max_ms);
}

/**
 * @brief 进入反转退弹阶段并清空卡弹/慢爬累积状态
 */
void FeederController::StartUnjam(bool manual)
{
    unjam_state_    = UnjamState::Reversing;
    unjam_manual_   = manual;
    unjam_timer_s_  = CalcReverseMs(manual) * 1e-3f;
    jam_detect_s_   = 0.0f;
    jam_clear_s_    = 0.0f;
    burst_torque_i_ = 0.0f;
    creeping_       = false;
    single_empty_s_ = 0.0f;
    single_pos_i_   = 0.0f;
}

/**
 * @brief 连发力矩闭环单拍更新：空转超速软削减目标力矩 + 前馈/PI 跟踪反馈力矩 (current * kt)
 */
float FeederController::StepBurstTorque(const FeederInput& in, float kt)
{
    const float dir         = (in.target_omega >= 0.0f) ? 1.0f : -1.0f;
    const float omega_limit = std::fabs(in.target_omega);
    const float omega_dir   = in.motor.omega * dir;

    float torque_cmd = std::max(cfg_.burst.feed_torque_nm, 0.0f);
    if (omega_dir > omega_limit)
    {
        const float overspeed = omega_dir - omega_limit;
        torque_cmd = std::max(0.0f, torque_cmd - cfg_.burst.speed_kd * overspeed);
    }

    const float torque_target = dir * torque_cmd;
    const float torque_fb     = in.motor.current * kt;
    const float torque_err    = torque_target - torque_fb;

    burst_torque_i_ = std::clamp(burst_torque_i_ + cfg_.burst.torque_ki * torque_err * in.dt,
                                 -cfg_.burst.torque_int_max_a, cfg_.burst.torque_int_max_a);

    debug_.torque_ref_nm = torque_target;
    debug_.torque_fb_nm  = torque_fb;
    return std::clamp((torque_target / kt) + cfg_.burst.torque_kp * torque_err + burst_torque_i_,
                      -cfg_.mech.cur_max_a, cfg_.mech.cur_max_a);
}

/**
 * @brief 单发角度环单拍更新：槽位步进 → 未出弹持续慢爬 → 出弹锁角等待
 */
float FeederController::StepSingleShot(const FeederInput& in, float step_rad, bool shot_edge)
{
    // 只维护相对剩余角：每拍扣除实际转角 ω·dt，避免 float 全局无限累加掉精度
    single_rem_rad_ -= in.motor.omega * in.dt;

    if (single_state_ == SingleState::Feed)
    {
        if (shot_edge)
        {
            // 检测到出弹：锁存当前角度进入等待，Wait 结束再以该角度步进一个槽位
            single_state_   = SingleState::Wait;
            single_wait_s_  = std::max(cfg_.single.interval_ms * 1e-3f, kMinWaitS);
            single_rem_rad_ = 0.0f;
            single_empty_s_ = 0.0f;
            creeping_       = false;
            single_pos_i_   = 0.0f;
        }
        else if (creeping_)
        {
            // 空槽慢爬锁存后持续推进，避免在到位边界反复停顿；超前量限幅防卡弹风偏
            const float creep_omega = std::max(cfg_.single.creep_omega, kMinCreepOmega);
            single_rem_rad_ = std::min(single_rem_rad_ + creep_omega * in.dt, step_rad);
        }
        else if (single_rem_rad_ <= kArriveBandRad)
        {
            single_empty_s_ += in.dt;
            if (single_empty_s_ >= kEmptyDelayS)
            {
                creeping_ = true;
            }
        }
        else
        {
            single_empty_s_ = 0.0f;
        }
    }
    else
    {
        single_wait_s_ -= in.dt;
        if (single_wait_s_ <= 0.0f)
        {
            StartSingleStep(step_rad);
        }
    }

    single_pos_i_ = std::clamp(single_pos_i_ + cfg_.single.pos_ki * single_rem_rad_ * in.dt,
                               -cfg_.single.pos_int_max, cfg_.single.pos_int_max);
    const float fric_ff = alg::controller::CoulombViscousFriction(single_rem_rad_, cfg_.mech.fric_c_kt, kFricSmoothRad);
    return std::clamp(cfg_.single.pos_kp * single_rem_rad_ - cfg_.single.pos_kd * in.motor.omega + single_pos_i_ + fric_ff,
                      -cfg_.mech.cur_max_a, cfg_.mech.cur_max_a);
}

/**
 * @brief 将目标电流（A）限幅并换算为 C610 原始指令（raw）
 */
int16_t FeederController::ClampToRaw(float cur_a) const
{
    const float clamped = std::clamp(cur_a, -cfg_.mech.cur_max_a, cfg_.mech.cur_max_a);
    return static_cast<int16_t>(std::lround(clamped * kFeederAmpToRaw));
}

/**
 * @brief 单拍控制入口：覆盖检查 → 退弹/卡弹检测 → 退弹或模式输出
 */
int16_t FeederController::Step(const FeederInput& in)
{
    if (in.raw_override != 0)
    {
        Reset();
        debug_.cur_ref_a = 0.0f;
        return in.raw_override;
    }

    if (in.unjam_request)
    {
        StartUnjam(true);
        DUST_LOG_INF("feeder: manual unjam triggered (%.0f ms)",
                     static_cast<double>(cfg_.unjam.reverse_ms));
    }

    if (unjam_cooldown_s_ > 0.0f)
    {
        unjam_cooldown_s_ = std::max(0.0f, unjam_cooldown_s_ - in.dt);
    }

    const float kt            = std::max(cfg_.mech.kt_nm_per_a, 1e-3f);
    const float step_rad      = kTwoPi / std::max(cfg_.mech.slots, 1.0f);
    const bool  torque_direct = (std::fabs(in.direct_torque) >= kMinTorqueNm);
    const bool  single_mode   = (!torque_direct && in.mode == FeederMode::Single
                                 && std::fabs(in.target_omega) >= kMinOmegaRadS);
    const bool  burst_mode    = (!torque_direct && !single_mode
                                 && std::fabs(in.target_omega) >= kMinOmegaRadS);

    // 单发模式维护掉速上升沿（切入当拍用当前状态初始化，防误触发）
    bool shot_edge = false;
    if (single_mode)
    {
        if (!single_active_)
        {
            single_active_ = true;
            StartSingleStep(step_rad);
            shot_drop_latched_ = in.shot_drop;
        }
        else
        {
            shot_edge          = in.shot_drop && !shot_drop_latched_;
            shot_drop_latched_ = in.shot_drop;
        }
    }
    else
    {
        ResetSingle();
    }

    // 推弹保护：同时判定低速 + 有效电流（连发/直接力矩按目标力矩自适应降低门槛，避免低于硬阈值 2.6A 时失效）
    const bool single_pushing = (single_state_ == SingleState::Feed)
                             && (single_rem_rad_ > kArriveBandRad || creeping_);
    const bool forward_active = (unjam_state_ == UnjamState::Idle)
                             && (torque_direct ? (in.direct_torque > kMinTorqueNm)
                                               : (single_mode ? single_pushing
                                                              : (burst_mode && in.target_omega > kMinOmegaRadS)));
    if (forward_active && unjam_cooldown_s_ <= 0.0f)
    {
        float cur_thresh = cfg_.unjam.jam_cur_a;
        if (torque_direct)
        {
            cur_thresh = std::min(cur_thresh, 0.5f * in.direct_torque / kt);
        }
        else if (burst_mode)
        {
            cur_thresh = std::min(cur_thresh, 0.5f * std::max(cfg_.burst.feed_torque_nm, 0.0f) / kt);
        }

        const bool jammed = (std::fabs(in.motor.omega) < cfg_.unjam.jam_omega)
                         && (std::fabs(in.motor.current) >= cur_thresh);
        if (jammed)
        {
            jam_detect_s_ += in.dt;
            jam_clear_s_   = 0.0f;
        }
        else
        {
            jam_detect_s_ = 0.0f;
            if (jam_streak_ > 0 && std::fabs(in.motor.omega) >= cfg_.unjam.jam_omega)
            {
                jam_clear_s_ += in.dt;
                if (jam_clear_s_ >= std::max(cfg_.unjam.clear_ms, 0.0f) * 1e-3f)
                {
                    jam_clear_s_ = 0.0f;
                    --jam_streak_;
                    // 退回上限以下时解除告警抑制，最低保留 reverse_ms 下限（streak=0/1 均为 base_ms）
                    const float max_ms = std::max(cfg_.unjam.reverse_max_ms, std::max(cfg_.unjam.reverse_ms, 0.0f));
                    if (CalcReverseMs(false) < max_ms - 1e-3f)
                    {
                        jam_cap_logged_ = false;
                    }
                }
            }
            else
            {
                jam_clear_s_ = 0.0f;
            }
        }

        if (jam_detect_s_ >= cfg_.unjam.detect_ms * 1e-3f)
        {
            const float max_ms = std::max(cfg_.unjam.reverse_max_ms, std::max(cfg_.unjam.reverse_ms, 0.0f));
            // 仅在尚未触顶时递增档位，确保恢复正常后首个 clear_ms 就能立即开始衰减
            if (jam_streak_ < 255U && (jam_streak_ == 0U || CalcReverseMs(false) < max_ms - 1e-3f))
            {
                ++jam_streak_;
            }
            const float rev_ms = CalcReverseMs(false);
            const bool  capped = (rev_ms >= max_ms - 1e-3f);
            StartUnjam(false);
            if (!capped || !jam_cap_logged_)
            {
                DUST_LOG_WRN("feeder: jam detected (omega=%.2f cur=%.2f streak=%u), reversing %.0f ms%s",
                             static_cast<double>(in.motor.omega),
                             static_cast<double>(in.motor.current),
                             static_cast<unsigned>(jam_streak_),
                             static_cast<double>(rev_ms),
                             capped ? " [MAX, suppressing repeats]" : "");
                if (capped)
                {
                    jam_cap_logged_ = true;
                }
            }
        }
    }
    else
    {
        jam_detect_s_ = 0.0f;
    }

    float cur_ref_a = 0.0f;
    debug_.torque_ref_nm = 0.0f;
    debug_.torque_fb_nm  = in.motor.current * kt;

    switch (unjam_state_)
    {
        case UnjamState::Reversing:
        {
            // 脱卡前保留全额退弹力矩，脱卡后按 reverse_omega 软削减力矩避免猛甩跳过落弹口
            float rev_torque = std::max(cfg_.unjam.torque_nm, 0.0f);
            const float rev_omega = -in.motor.omega;
            const float rev_limit = std::max(cfg_.unjam.reverse_omega, 0.0f);
            if (rev_limit > 0.0f && rev_omega > rev_limit)
            {
                rev_torque = std::max(0.0f, rev_torque - cfg_.burst.speed_kd * (rev_omega - rev_limit));
            }
            debug_.torque_ref_nm = -rev_torque;
            cur_ref_a            = -rev_torque / kt;
            unjam_timer_s_ -= in.dt;
            if (unjam_timer_s_ <= 0.0f)
            {
                if (unjam_manual_)
                {
                    unjam_state_      = UnjamState::Idle;
                    unjam_manual_     = false;
                    unjam_cooldown_s_ = std::max(cfg_.unjam.cooldown_ms * 1e-3f, 0.0f);
                    if (single_mode)
                    {
                        StartSingleStep(step_rad);
                    }
                }
                else
                {
                    unjam_state_   = UnjamState::Pausing;
                    unjam_timer_s_ = std::max(cfg_.unjam.pause_ms * 1e-3f, 0.0f);
                }
            }
            break;
        }

        case UnjamState::Pausing:
            cur_ref_a = 0.0f;
            unjam_timer_s_ -= in.dt;
            if (unjam_timer_s_ <= 0.0f)
            {
                unjam_state_      = UnjamState::Idle;
                unjam_cooldown_s_ = std::max(cfg_.unjam.cooldown_ms * 1e-3f, 0.0f);
                if (single_mode)
                {
                    StartSingleStep(step_rad);
                }
            }
            break;

        case UnjamState::Idle:
        default:
            if (torque_direct)
            {
                burst_torque_i_      = 0.0f;
                debug_.torque_ref_nm = in.direct_torque;
                cur_ref_a            = in.direct_torque / kt;
            }
            else if (single_mode)
            {
                burst_torque_i_ = 0.0f;
                cur_ref_a       = StepSingleShot(in, step_rad, shot_edge);
            }
            else if (burst_mode)
            {
                cur_ref_a = StepBurstTorque(in, kt);
            }
            else
            {
                burst_torque_i_ = 0.0f;
            }
            break;
    }

    debug_.unjam_state    = unjam_state_;
    debug_.jam_streak     = jam_streak_;
    debug_.single_state   = single_state_;
    debug_.creeping       = creeping_;
    debug_.single_rem_rad = single_rem_rad_;
    debug_.cur_ref_a      = cur_ref_a;
    return ClampToRaw(cur_ref_a);
}

} // namespace modules::friction
