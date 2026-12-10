/**
 * @file dm_motor_group.hpp
 * @author qingyu
 * @brief 达妙电机组：N 个槽的状态检查、两阶段使能与命令下发
 * @version 0.2
 * @date 2026-12-10
 *
 * @copyright Copyright (c) 2026
 *
 * 组内只负责电机能力：状态判定、使能序列、力矩限幅与错误锁存；
 * 调度（任务周期、重试钩子、SA 门禁）留在使用方线程。
 */

#pragma once

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <thread>
#include "log.hpp"
#include "topic/channel.hpp"
#include "topic/gimbal/gimbal.hpp"

namespace modules::gimbal
{

/**
 * @brief 达妙电机组
 *
 * @tparam N 槽数，必须与 topic::gimbal 的槽数一致
 */
template <uint8_t N>
class DmMotorGroup
{
public:
    static_assert(N == topic::gimbal::kMotorSlots, "DmMotorGroup size must match gimbal topic");

    /**
     * @brief 单槽配置
     */
    struct Config
    {
        float torque_max;    				// 本地力矩上限 N·m（主站不能超过）
        float gear_ratio;    				// 减速比
        float position_min;  				// 关节角下限 rad
        float position_max;  				// 关节角上限 rad
    };

    /**
     * @brief 单拍检查结果
     */
    struct Status
    {
        bool    need_enable = false;  		// 有槽稳定失能/掉电，需要重试使能
        uint8_t slot        = 0;      		// 需要处理的槽
    };

    /**
     * @brief 构造电机组
     * @param command  命令通道
     * @param feedback 反馈订阅者（线程独占，由使用方构造）
     * @param configs  每槽配置
     */
    DmMotorGroup(topic::Channel<topic::gimbal::Command>& command, topic::Subscriber<topic::gimbal::Feedback>& feedback, const Config (&configs)[N]) : command_(command) , feedback_(feedback)
    {
        for (uint8_t i = 0; i < N; ++i)
        {
            configs_[i] = configs[i];
        }
    }

    /**
     * @brief 每拍检查状态：去抖后判定是否需要使能，并维护错误锁存
     * @return 检查结果
     */
    Status Check()
    {
        topic::gimbal::Feedback feedback {};
        feedback_.TakeLatest(feedback);

        Status result {};

        for (uint8_t i = 0; i < N; ++i)
        {
            const topic::ecat_rx_pdo::DmState status = feedback.motor[i].status;

            if (status == topic::ecat_rx_pdo::DmState::Error)
            {
                bad_frames_[i] = 0;

                if (!error_latched_[i])
                {
                    error_latched_[i] = true;
                    DUST_LOG_ERR("gimbal slot%u error, torque locked to 0", static_cast<unsigned>(i));
                }

                continue;
            }

            if (status == topic::ecat_rx_pdo::DmState::Disabled || status == topic::ecat_rx_pdo::DmState::Unpowered)
            {
                if (bad_frames_[i] < kBadFrames)
                {
                    ++bad_frames_[i];
                }

                if (bad_frames_[i] >= kBadFrames)
                {
                    if (!result.need_enable)
                    {
                        result.slot = i;   // 只记第一个稳定异常的槽
                    }

                    result.need_enable = true;
                }

                continue;
            }

            bad_frames_[i] = 0;   // 使能态：清异常计数
        }

        return result;
    }

    /**
     * @brief 使能单个电机
     *
     * 直接发 cmd=Enable 包，每发一个查一次状态：使能成功即返回，
     * 失能/掉电/错误立即报错并补一帧空包，发满上限仍未使能按超时处理。
     *
     * @param slot 槽位
     * @return true=最终使能成功
     */
    bool Enable(uint8_t slot)
    {
        for (uint32_t n = 0; n < kEnableFrames; ++n)
        {
            PublishSlot(slot, topic::gimbal::Cmd::Enable);
            std::this_thread::sleep_for(std::chrono::milliseconds(1));

            const topic::ecat_rx_pdo::DmState status = SlotState(slot);

            if (status == topic::ecat_rx_pdo::DmState::Enabled)
            {
                DUST_LOG_OK("gimbal slot%u enabled", static_cast<unsigned>(slot));
                return true;
            }

            if (status == topic::ecat_rx_pdo::DmState::Disabled)
            {
                DUST_LOG_ERR("gimbal slot%u enable rejected, status=%u",
                             static_cast<unsigned>(slot), static_cast<unsigned>(status));
                PublishSlot(slot, topic::gimbal::Cmd::Normal);
                return false;
            }

            if (status == topic::ecat_rx_pdo::DmState::Unpowered || status == topic::ecat_rx_pdo::DmState::Error)
            {
                DUST_LOG_ERR("gimbal slot%u enable aborted, status=%u", static_cast<unsigned>(slot), static_cast<unsigned>(status));
                PublishSlot(slot, topic::gimbal::Cmd::Normal);
                return false;
            }
        }

        DUST_LOG_ERR("gimbal slot%u enable timeout after %u frames", static_cast<unsigned>(slot), static_cast<unsigned>(kEnableFrames));
        PublishSlot(slot, topic::gimbal::Cmd::Normal);

        return false;
    }

    /**
     * @brief 发布一帧命令：力矩按本地上限夹紧，错误锁存的槽强制 0
     * @param torque 各槽目标力矩 N·m
     * @param cmd    各槽命令状态
     */
    void Publish(const float (&torque)[N], const topic::gimbal::Cmd (&cmd)[N])
    {
        topic::gimbal::Command command {};

        for (uint8_t i = 0; i < N; ++i)
        {
            const float limited = std::clamp(torque[i], -configs_[i].torque_max, configs_[i].torque_max);

            command.cmd[i]    = cmd[i];
            command.torque[i] = error_latched_[i] ? 0.0f : limited;
        }

        command_.Publish(command);
    }

    /**
     * @brief 该槽是否错误锁存（此后力矩恒 0）
     * @param slot 槽位
     * @return true=已锁存
     */
    bool Faulted(uint8_t slot) const
    {
        return error_latched_[slot];
    }

private:
    /**
     * @brief 给单个槽发一帧命令，其余槽保持"无命令"
     * @param slot   槽位
     * @param cmd    该槽命令状态
     * @param torque 该槽目标力矩 N·m
     */
    void PublishSlot(uint8_t slot, topic::gimbal::Cmd cmd, float torque = 0.0f)
    {
        topic::gimbal::Command command {};
        command.cmd[slot]    = cmd;
        command.torque[slot] = torque;
        command_.Publish(command);
    }

    /**
     * @brief 读最新反馈，取指定槽的电机状态
     * @param slot 槽位
     * @return 该槽状态；无反馈时为 Unpowered
     */
    topic::ecat_rx_pdo::DmState SlotState(uint8_t slot)
    {
        topic::gimbal::Feedback feedback {};
        feedback_.TakeLatest(feedback);

        return feedback.motor[slot].status;
    }

    static constexpr uint32_t kEnableFrames = 50;   // 使能包拍数
    static constexpr uint8_t  kBadFrames    = 10;   // 连续异常拍数阈值

    topic::Channel<topic::gimbal::Command>&    command_;    	// 命令通道
    topic::Subscriber<topic::gimbal::Feedback>& feedback_;  	// 反馈订阅者
    Config  configs_[N] {};                                  	// 每槽配置
    bool    error_latched_[N] {};                            	// 错误锁存：力矩恒 0
    uint8_t bad_frames_[N] {};                               	// 各槽连续异常拍数
};

} // namespace modules::gimbal
