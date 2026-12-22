/**
 * @file gimbal_guard.hpp
 * @author qingyu
 * @brief 云台安全与力矩保护任务类（拍前门禁/健康检查/重试仲裁 + 拍末过载与饱和锁存）
 * @version 1.0
 * @date 2026-12-22
 *
 * @copyright Copyright (c) 2026
 */

#pragma once

#include <cstdint>
#include "modules/gimbal/gimbal_types.hpp"

namespace modules::gimbal
{

/**
 * @brief 云台安全与力矩保护器
 */
class GimbalGuard final
{
public:
    /**
     * @brief 拍前门禁与健康检查：Disable / SA 未开 / 过载锁存 / 电机故障 / 使能重试
     * @param is_disable 是否处于 Disable 命令
     * @param feedback   本拍云台反馈
     * @param axes       四轴引用集合
     * @param out        输出（未通过时填入保护输出）
     * @return true=允许继续执行本拍控制，false=已触发保护/重置，应直接返回
     */
    bool CheckInput(bool is_disable, const topic::gimbal::Feedback& feedback, GimbalAxes& axes, TickOutput& out);

    /**
     * @brief 拍末发送力矩保护：非有限值 / 超 1.5 倍限幅 / 连续 2000 拍满幅饱和锁 0
     * @param axes 四轴引用集合
     * @param out  本拍输出（触发保护时清零）
     * @return true=触发了过载保护并锁存，调用方应复位控制器状态
     */
    bool ProtectOutput(GimbalAxes& axes, TickOutput& out);

    /**
     * @brief 清空连续饱和计数（模式复位时调用）
     */
    void ResetSatFrames();

private:
    bool     over_torque_latch_ = false;   // 超力矩锁存：全轴力矩锁 0，需切失能/SA 复位
    uint16_t sat_frames_[kSlotCount] {};   // 各轴连续满幅饱和拍数
};

} // namespace modules::gimbal
