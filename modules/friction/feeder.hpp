/**
 * @file feeder.hpp
 * @author qingyu
 * @brief 拨弹盘控制模块 —— 连发力矩环、单发相对角度步进与推弹保护状态机
 * @version 1.0
 * @date 2026-12-27
 *
 * @copyright Copyright (c) 2026
 */

#pragma once

#include <cstdint>
#include "topic/ecat_rx_pdo/ecat_rx_pdo.hpp"

namespace modules::friction
{

/**
 * @brief 拨弹工作模式
 */
enum class FeederMode : uint8_t
{
    Burst  = 0,   // 连发：力矩环直接输出
    Single = 1,   // 单发：相对角度环按槽位步进 + 出弹检测
};

/**
 * @brief 推弹保护（退弹）状态机阶段
 */
enum class UnjamState : uint8_t
{
    Idle      = 0,   // 正常供弹
    Reversing = 1,   // 反转退弹
    Pausing   = 2,   // 自动退弹后短暂停顿
};

/**
 * @brief 单发角度环阶段
 */
enum class SingleState : uint8_t
{
    Feed = 0,   // 步进 1 槽或空槽慢爬等待出弹
    Wait = 1,   // 检测到出弹后锁存角度等待间隔
};

/**
 * @brief 拨弹盘配置参数（按职责分组，默认取实机 friction.yaml 值）
 */
struct FeederConfig
{
    struct Mech
    {
        float diameter_m    = 0.069f;     // 拨弹盘节圆直径 m
        float slots         = 9.0f;       // 弹槽数量
        float default_speed = 0.3f;       // 默认供弹线速度 m/s
        float kt_nm_per_a   = 0.18f;      // 输出轴力矩常数 N·m/A
        float fric_c_kt     = 0.080312f;  // 单发库仑摩擦前馈 A
        float cur_max_a     = 8.0f;       // 输出电流限幅 A
    } mech {};

    struct Burst
    {
        float feed_torque_nm   = 0.50f;   // 连发供弹力矩 N·m
        float torque_kp        = 0.5f;    // 连发力矩环 P (A/(N·m))
        float torque_ki        = 8.0f;    // 连发力矩环 I (A/(N·m·s))
        float torque_int_max_a = 1.0f;    // 连发力矩环积分限幅 A
        float speed_kd         = 0.25f;   // 连发空转超速力矩削减系数 N·m/(rad/s)
    } burst {};

    struct Single
    {
        float interval_ms   = 500.0f;     // 出弹后等待间隔 ms
        float pos_kp        = 10.0f;      // 单发角度环 P (A/rad)
        float pos_ki        = 4.0f;       // 单发角度环 I (A/(rad·s))
        float pos_kd        = 0.45f;      // 单发角速度阻尼 D (A/(rad/s))
        float pos_int_max   = 1.5f;       // 单发积分限幅 A
        float creep_omega   = 1.5f;       // 未出弹时缓慢增加角度的速度 rad/s
        float shot_drop_pct = 3.0f;       // 摩擦轮掉速出弹判定百分比 %
    } single {};

    struct Unjam
    {
        float jam_omega       = 1.2f;     // 卡弹角速度阈值 rad/s
        float jam_cur_a       = 2.6f;     // 卡弹电流阈值 A（连发/直接力矩按目标力矩自适应取较小值）
        float detect_ms       = 150.0f;   // 卡弹持续判定时间 ms
        float torque_nm       = 0.55f;    // 退弹反转力矩 N·m
        float reverse_omega   = 2.0f;     // 退弹反转限速 rad/s（脱卡后慢退，留出落弹时间）
        float reverse_ms      = 80.0f;    // 首次退弹反转时长 ms
        float reverse_step_ms = 60.0f;    // 连续卡弹每次递增的反转时长 ms
        float reverse_max_ms  = 320.0f;   // 退弹反转时长上限 ms
        float clear_ms        = 500.0f;   // 正常运转每满该时长退弹档位衰减 1 级（最低保留 reverse_ms）ms
        float pause_ms        = 100.0f;   // 自动退弹停顿时长 ms
        float cooldown_ms     = 250.0f;   // 退弹后卡弹检测冷却 ms
    } unjam {};
};

/**
 * @brief 拨弹盘单拍输入
 */
struct FeederInput
{
    const topic::ecat_rx_pdo::DjiMotorFeedback& motor;   // 拨弹盘 C610 电机反馈
    FeederMode mode          = FeederMode::Burst;        // 拨弹模式（连发 / 单发）
    float      target_omega  = 0.0f;                     // 目标角速度 rad/s（连发仅取符号）
    float      direct_torque = 0.0f;                     // 直接力矩覆盖 N·m（非 0 时跳过模式）
    int16_t    raw_override  = 0;                        // 开环 raw 覆盖（非 0 最高优先级）
    bool       unjam_request = false;                    // 手动退弹单次请求
    bool       shot_drop     = false;                    // 本拍摩擦轮是否满足掉速条件
    float      dt            = 0.001f;                   // 实测控制周期 s
};

/**
 * @brief 拨弹盘单拍调试快照
 */
struct FeederDebug
{
    UnjamState  unjam_state    = UnjamState::Idle;    // 当前退弹状态
    uint8_t     jam_streak     = 0;                   // 连续卡弹次数
    SingleState single_state   = SingleState::Feed;   // 当前单发阶段
    bool        creeping       = false;               // 是否处于空槽慢爬阶段
    float       single_rem_rad = 0.0f;                // 当前单发剩余角 rad
    float       torque_ref_nm  = 0.0f;                // 目标力矩 N·m（连发含空转限速削减）
    float       torque_fb_nm   = 0.0f;                // 反馈力矩 N·m（current * kt）
    float       cur_ref_a      = 0.0f;                // 限幅前目标电流 A
};

/**
 * @brief 拨弹盘控制器（无锁、无 I/O，可离线单测）
 *
 * 仲裁优先级：raw_override > unjam > direct_torque > Single > Burst > Idle
 */
class FeederController final
{
public:
    /**
     * @brief 初始化参数并复位状态机
     * @param cfg 拨弹盘配置参数
     */
    void Init(const FeederConfig& cfg);

    /**
     * @brief 执行一拍拨弹控制（C610 硬件内置电流环即力矩环）
     * @param in 本拍输入（反馈、模式、目标与掉速标志）
     * @return C610 原始电流命令 raw
     */
    int16_t Step(const FeederInput& in);

    /**
     * @brief 复位退弹与单发状态机
     */
    void Reset();

    /**
     * @brief 读取最近一拍内部调试快照
     * @return 调试快照常量引用
     */
    const FeederDebug& Debug() const { return debug_; }

private:
    void    ResetSingle();
    void    StartSingleStep(float step_rad);
    void    StartUnjam(bool manual);
    float   CalcReverseMs(bool manual) const;
    float   StepBurstTorque(const FeederInput& in, float kt);
    float   StepSingleShot(const FeederInput& in, float step_rad, bool shot_edge);
    int16_t ClampToRaw(float cur_a) const;

    FeederConfig cfg_               {};                    // 拨弹盘运行时参数
    FeederDebug  debug_             {};                    // 最近一拍调试快照

    UnjamState   unjam_state_       = UnjamState::Idle;    // 退弹状态机当前阶段
    bool         unjam_manual_      = false;               // 本次退弹是否手动触发
    float        unjam_timer_s_     = 0.0f;                // 退弹/停顿剩余时间 s
    float        jam_detect_s_      = 0.0f;                // 卡弹持续计时 s
    float        jam_clear_s_       = 0.0f;                // 恢复正常运转计时 s
    uint8_t      jam_streak_        = 0;                   // 连续卡弹计数
    bool         jam_cap_logged_    = false;               // 达到退弹时长上限后的单次告警抑制
    float        unjam_cooldown_s_  = 0.0f;                // 退弹后卡弹检测冷却 s

    SingleState  single_state_      = SingleState::Feed;   // 单发状态机当前阶段
    bool         single_active_     = false;               // 是否已进入单发激活态
    bool         creeping_          = false;               // 空槽慢爬锁存标志
    float        single_wait_s_     = 0.0f;                // 出弹后等待剩余时间 s
    float        single_empty_s_    = 0.0f;                // 到位未出弹停留计时 s
    float        single_rem_rad_    = 0.0f;                // 局部剩余角 rad（消除 float 无限积分漂移）
    float        single_pos_i_      = 0.0f;                // 单发位置环积分项 A
    float        burst_torque_i_    = 0.0f;                // 连发力矩环积分项 A
    bool         shot_drop_latched_ = false;               // 摩擦轮掉速上升沿锁存
};

} // namespace modules::friction
