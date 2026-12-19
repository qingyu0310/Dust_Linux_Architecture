/**
 * @file dm_motor.hpp
 * @author qingyu
 * @brief 达妙单电机模板父类：安装方向/零位/限幅/使能序列/健康度
 * @version 2.0
 * @date 2026-12-11
 *
 * @copyright Copyright (c) 2026
 *
 * 一个模板父类 + 三个轴子类（CRTP，无虚函数）。父类负责：
 *   - 驱动方向与零位 → 关节系映射（ToJoint / ToDrive）
 *   - 力矩上限 Clamp、限位外推判据
 *   - 状态去抖、错误锁存、50 帧使能序列
 * 子类只写关节系里的控制律（OnCompute）与清环（OnReset）。
 */

#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <thread>
#include "log.hpp"

namespace modules::motor
{

/**
 * @brief 达妙电机反馈状态
 */
enum class State : uint8_t
{
    Unpowered = 0,   // 未上电：无反馈（超时）
    Disabled  = 1,   // 已反馈，但处于失能态
    Enabled   = 2,   // 已使能
    Error     = 3,   // 错误
};

/**
 * @brief 电机原始反馈（输出轴，驱动方向），与协议无关
 */
struct Feedback
{
    State state    = State::Unpowered;
    float position = 0.0f;   				// rad
    float omega    = 0.0f;   				// rad/s
    float torque   = 0.0f;   				// N·m
};

/**
 * @brief 关节系量测：方向已对齐、零位已扣
 */
struct Joint
{
    float position = 0.0f;   				// rad
    float omega    = 0.0f;   				// rad/s
};

/**
 * @brief 每颗电机都有的安装/安全参数
 */
struct MotorConfig
{
    const char* name  		= "";      		// 诊断名
    float       direction   = 1.0f;  		// +1 / -1：驱动方向与关节系是否一致
    float       zero_offset = 0.0f;			// 关节系零位（基准姿态下的读数，rad）
    float       torque_max  = 0.0f; 		// 力矩上限 N·m
};

/**
 * @brief 达妙单电机模板父类
 *
 * @tparam Derived 轴子类（CRTP），须提供：
 *                 float OnCompute(const Joint&, const Input&, float dt);
 *                 void  OnReset();
 * @tparam Input   该轴除电机反馈外额外需要的量（目标、IMU 等）
 */
template <typename Derived, typename Input>
class DmMotor
{
public:
    using InputType = Input;

    /**
     * @brief 配置安装参数并清空健康度状态
     * @param config 电机配置
     */
    void Configure(const MotorConfig& config)
    {
        config_ = config;

        error_latched_ = false;
        bad_frames_    = 0;
    }

    /**
     * @brief 在线更新关节零位偏置（标定用）
     * @param zero_offset 新的关节系零位 rad
     */
    void SetZeroOffset(float zero_offset) { config_.zero_offset = zero_offset; }

    /**
     * @brief 读取当前关节零位偏置 rad
     */
    float ZeroOffset() const { return config_.zero_offset; }

    /**
     * @brief 驱动系反馈 → 关节系量测
     * @param raw 原始反馈
     * @return 关节系位置/角速度（方向已对齐、零位已扣）
     */
    Joint ToJoint(const Feedback& raw) const
    {
        return Joint {
            config_.direction * raw.position - config_.zero_offset,
            config_.direction * raw.omega,
        };
    }

    /**
     * @brief 关节系力矩 → 驱动系力矩
     * @param joint_torque 关节系目标力矩 N·m
     * @return 驱动系力矩 N·m
     */
    float ToDrive(float joint_torque) const
    {
        return config_.direction * joint_torque;
    }

    /**
     * @brief 每拍更新健康状态（去抖 + 错误锁存）
     * @param state 本拍电机反馈状态
     * @return true=连续异常达到阈值，需要发起使能重试
     */
    bool UpdateHealth(State state)
    {
        if (state == State::Error)
        {
            bad_frames_ = 0;

            if (!error_latched_)
            {
                error_latched_ = true;
                DUST_LOG_ERR("motor %s error, torque locked to 0", Name());
            }

            return false;
        }

        if (state == State::Disabled || state == State::Unpowered)
        {
            if (bad_frames_ < kBadFrames)
            {
                ++bad_frames_;
            }

            return bad_frames_ >= kBadFrames;
        }

        bad_frames_ = 0;   // 使能态：清异常计数
        return false;
    }

    /**
     * @brief 是否已错误锁存（此后力矩恒 0）
     */
    bool Faulted() const
    {
        return error_latched_;
    }

    /**
     * @brief 50 帧使能序列：发 Enable → 等 1 ms → 读状态
     *
     * @param send_enable 发送 Enable 帧
     * @param send_normal 发送 Normal 帧（失败/超时收尾）
     * @param read_state  读取本槽当前状态
     * @return true=使能成功
     */
    template <typename SendEnable, typename SendNormal, typename ReadState>
    bool Enable(SendEnable&& send_enable, SendNormal&& send_normal, ReadState&& read_state)
    {
        for (uint32_t n = 0; n < kEnableFrames; ++n)
        {
            send_enable();
            std::this_thread::sleep_for(std::chrono::milliseconds(1));

            const State state = read_state();

            if (state == State::Enabled)
            {
                DUST_LOG_OK("gimbal %s enabled", Name());

                return true;
            }

            if (state == State::Disabled)
            {
                DUST_LOG_ERR("gimbal %s enable rejected, status=%u", Name(), static_cast<unsigned>(state));

                send_normal();

                return false;
            }

            if (state == State::Unpowered || state == State::Error)
            {
                DUST_LOG_ERR("gimbal %s enable aborted, status=%u", Name(), static_cast<unsigned>(state));

                send_normal();

                return false;
            }
        }

        DUST_LOG_ERR("gimbal %s enable timeout after %u frames", Name(), static_cast<unsigned>(kEnableFrames));

        send_normal();

        return false;
    }

    /**
     * @brief 单拍计算：锁存 → 清环出 0；关节映射 → 子类 → 非有限值保护 → 限幅 → 方向还原
     * @param raw 本槽原始反馈
     * @param in  该轴额外输入
     * @param dt  控制周期 s
     * @return 驱动系目标力矩 N·m
     */
    float Step(const Feedback& raw, const Input& in, float dt)
    {
        if (Faulted())
        {
            Reset();

            return 0.0f;
        }

        const Joint joint  = ToJoint(raw);
        const float torque = Self().OnCompute(joint, in, dt);

        if (!std::isfinite(joint.position) || !std::isfinite(joint.omega) || !std::isfinite(torque))
        {
            Reset();

            return 0.0f;
        }

        return ToDrive(Clamp(torque));
    }

    /**
     * @brief 清空子类控制器状态
     */
    void Reset()
    {
        Self().OnReset();
    }

    /**
     * @brief 电机诊断名
     */
    const char* Name() const
    {
        return config_.name;
    }

    /**
     * @brief 允许的最大力矩 N·m
     */
    float MaxTorque() const
    {
        return config_.torque_max;
    }

protected:
    /**
     * @brief 本电机安装参数（子类取 torque_max / 限位用）
     */
    const MotorConfig& Motor() const
    {
        return config_;
    }

    /**
     * @brief 按力矩上限限幅
     */
    float Clamp(float torque) const
    {
        return std::clamp(torque, -config_.torque_max, config_.torque_max);
    }

    /**
     * @brief 压在限位上还往外推的判据
     */
    static bool PushingOutOfLimit(float angle, float torque, float min, float max)
    {
        const bool below = angle <= min && torque < 0.0f;
        const bool above = angle >= max && torque > 0.0f;

        return below || above;
    }

private:
    static constexpr uint32_t kEnableFrames = 50;   // 使能序列帧数上限
    static constexpr uint8_t  kBadFrames    = 10;   // 连续异常拍数阈值

    MotorConfig config_ {};              // 安装参数
    bool        error_latched_ = false;  // 错误锁存：力矩恒 0
    uint8_t     bad_frames_    = 0;      // 连续异常拍数

    Derived& Self()
    {
        return static_cast<Derived&>(*this);
    }
};

} // namespace modules::motor
