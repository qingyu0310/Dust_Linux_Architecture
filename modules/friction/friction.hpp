/**
 * @file friction.hpp
 * @author qingyu
 * @brief 发射机构总合管理类 —— 两路摩擦轮速度环与拨弹盘协同（无线程、无 YAML、无 shell）
 * @version 1.0
 * @date 2026-12-27
 *
 * @copyright Copyright (c) 2026
 */

#pragma once

#include <atomic>
#include <cstdint>
#include "algorithm/controller/pid/pid.hpp"
#include "modules/friction/feeder.hpp"
#include "topic/friction/friction.hpp"
#include "topic/vision/vision.hpp"

namespace modules::friction
{

inline constexpr uint8_t kWheelSlots = topic::friction::kMotorSlots;   // 摩擦轮槽数（2）

/**
 * @brief 摩擦轮参数（默认取实机 friction.yaml 值）
 */
struct WheelConfig
{
    float wheel_dir[kWheelSlots] { 1.0f, -1.0f };          // 各槽正向旋转方向符号
    float wheel_radius_m       = 0.03f;                    // 摩擦轮半径 m
    float default_bullet_speed = 15.0f;                    // 默认弹速 m/s
    float j_eq_kt[kWheelSlots]   { 0.002317f, 0.002075f }; // 等效惯量 J/Kt
    float fric_b_kt[kWheelSlots] { 0.000363f, 0.000104f }; // 黏性摩擦 b/Kt
    float fric_c_kt[kWheelSlots] { 0.008624f, 0.199065f }; // 库仑摩擦 c/Kt
    float loop_wn          = 60.0f;                        // 速度环自然角频率 rad/s
    float loop_zeta        = 1.1f;                         // 速度环阻尼比
    float current_max_a    = 18.0f;                        // 输出电流限幅 A
    float integral_max_a   = 1.5f;                         // 积分补偿限幅 A
    float sync_kp          = 0.03f;                        // 双轮同步差速增益 A/(rad/s)
    float boost_deadband   = 10.0f;                        // 掉速补推死区 rad/s
    float boost_kp         = 0.22f;                        // 掉速补推比例增益 A/(rad/s)
    float feeder_ready_min = 50.0f;                        // 摩擦轮就绪最低目标轮速 rad/s
};

/**
 * @brief 发射机构总配置
 */
struct FrictionConfig
{
    WheelConfig  wheel  {};   // 两路摩擦轮参数
    FeederConfig feeder {};   // 拨弹盘参数
};

/**
 * @brief 发射机构管理类：跨线程指令全部无锁原子化，Tick() 仅由周期线程调用
 */
class FrictionManager final
{
public:
    /**
     * @brief 初始化摩擦轮速度环 PI 与拨弹盘控制器
     * @param cfg 发射机构总配置
     */
    void Init(const FrictionConfig& cfg);

    /**
     * @brief 单拍计算两路摩擦轮与拨弹盘输出（不阻塞、不发布 topic）
     * @param feedback     本拍遥控、摩擦轮与拨弹盘反馈
     * @param vcmd         最新视觉控制命令
     * @param vision_fresh 视觉命令是否在通道 TTL 内有效
     * @param dt           实测控制周期 s
     * @param out          本拍下行原始电流命令
     */
    void Tick(const topic::friction::Feedback& feedback,
              const topic::vision::Command& vcmd,
              bool vision_fresh,
              float dt,
              topic::friction::Command& out);

    /**
     * @brief 开关摩擦轮（true 时按 default_bullet_speed 换算目标轮速）
     */
    void SetFrictionEnabled(bool on);

    /**
     * @brief 设置摩擦轮目标角速度（rad/s）
     */
    void SetWheelOmega(float omega_rad_s);

    /**
     * @brief 按期望弹速（m/s）设置摩擦轮目标轮速
     */
    void SetBulletSpeed(float speed_m_s);

    /**
     * @brief 设置单槽摩擦轮开环电流覆盖（raw，非 0 覆盖闭环）
     */
    void SetWheelOverride(uint8_t slot, int16_t raw);

    /**
     * @brief 开关手动拨弹（true 时按 default_speed 换算目标转速）
     */
    void SetFeederEnabled(bool on);

    /**
     * @brief 设置拨弹工作模式（连发力矩环 / 单发角度环）
     */
    void SetFeederMode(FeederMode mode);

    /**
     * @brief 设置手动拨弹目标角速度（输出轴 rad/s）
     */
    void SetFeederOmega(float omega_rad_s);

    /**
     * @brief 按线速度（m/s）设置手动拨弹目标转速
     */
    void SetFeederLinearSpeed(float speed_m_s);

    /**
     * @brief 设置拨弹直接力矩目标（N·m，非 0 时覆盖模式）
     */
    void SetFeederTorque(float torque_nm);

    /**
     * @brief 设置拨弹盘开环电流覆盖（raw，非 0 最高优先级）
     */
    void SetFeederOverride(int16_t raw);

    /**
     * @brief 设置视觉接管拨弹时的目标角速度（rad/s）
     */
    void SetVisionFeederOmega(float omega_rad_s);

    /**
     * @brief 触发一次手动退弹动作
     */
    void RequestUnjam();

    /**
     * @brief 读取当前视觉接管拨弹目标角速度（rad/s）
     */
    float VisionFeederOmega() const;

private:
    void Reset();
    void StepWheels(const topic::friction::Feedback& feedback,
                    float tgt_base,
                    float dt,
                    int16_t (&out_cur)[kWheelSlots]);
    bool IsFrictionReady(const topic::friction::Feedback& feedback, float tgt_base) const;
    bool IsShotDrop(const topic::friction::Feedback& feedback, float tgt_base, bool ready) const;

    FrictionConfig   cfg_    {};                          // 运行时参数快照
    alg::pid::Pid    pid_[kWheelSlots] {};                // 两路摩擦轮速度环 PI
    FeederController feeder_ {};                          // 拨弹盘控制器

    std::atomic<float>   wheel_target_        {0.0f};                                 // 摩擦轮目标轮速 rad/s
    std::atomic<int16_t> wheel_override_[kWheelSlots] {};                             // 摩擦轮开环电流覆盖 raw

    std::atomic<uint8_t> feeder_mode_         {static_cast<uint8_t>(FeederMode::Burst)}; // 拨弹模式
    std::atomic<float>   manual_feeder_omega_ {0.0f};                                 // 手动拨弹目标 rad/s
    std::atomic<float>   vision_feeder_omega_ {15.0f};                                // 视觉接管拨弹目标 rad/s
    std::atomic<float>   feeder_torque_       {0.0f};                                 // 直接力矩覆盖 N·m
    std::atomic<int16_t> feeder_override_     {0};                                    // 拨弹盘开环覆盖 raw
    std::atomic<bool>    unjam_req_           {false};                                // 手动退弹请求标志
};

} // namespace modules::friction
