/**
 * @file ecat_app.cpp
 * @author qingyu
 * @brief EtherCAT APP 模式收发处理：业务订阅取命令组 RxPDO、解析 TxPDO 并发布反馈
 * @version 1.0
 * @date 2026-12-18
 *
 * @copyright Copyright (c) 2026
 */

#include "pdo_layout.hpp"
#include "log.hpp"
#include "var.hpp"
#include "topic/chassis/chassis.hpp"
#include "topic/friction/friction.hpp"
#include "topic/gimbal/gimbal.hpp"
#include "topic/imu/imu.hpp"
#ifdef CONFIG_TRD_VISION
#include "project/thread/vision/trd_vision.hpp"
#endif
#include <atomic>
#include <cstring>
#include <mutex>

namespace thread::ethercat::app
{

using namespace topic;

static Subscriber<chassis::Command>  chassis_sub_   {chassis::sub_};   // 底盘命令订阅者（过期判定在 Channel 内）
static Subscriber<gimbal::Command>   gimbal_sub_    {gimbal::sub_};    // 云台命令订阅者
static Subscriber<friction::Command> friction_sub_  {friction::sub_};  // 摩擦轮命令订阅者

static bool entered_       = false;          									// 是否已打印进入 APP 提示
static bool reset_to_boot_ = false;          									// 检测到新固件，正请求下位机软复位回 Bootloader

static uint32_t          vision_div_        = 0;        						// 1 kHz -> 500 Hz 分频计数
static std::mutex        debug_mode_mutex_;             						// 保护 debug_mode_ shell 变量
static uint8_t           debug_mode_        = 0;        						// 调试模式：0=正常，1=禁止所有电机发力
static std::atomic<bool> debug_mode_active_ {false};    					   // 供 1 kHz BuildTx 无锁读取

/**
 * @brief shell 修改 debug_mode 时的回调：同步原子标志并打印单次状态切换日志
 *
 * var.cpp 先调回调再写变量，必须使用形参 value，不能读尚未更新的 debug_mode_。
 */
static void OnDebugModeChanged(const debug::VarEntry&, double value, void*)
{
    const bool enable = (value != 0.0);
    debug_mode_active_.store(enable, std::memory_order_release);
    if (enable)
    {
        DUST_LOG_WRN("ecat: debug_mode=1 (all motors disabled, outputs forced to 0)");
    }
    else
    {
        DUST_LOG_OK("ecat: debug_mode=0 (normal motor output restored)");
    }
}

/**
 * @brief 重置 APP 会话状态（断链重建或切回 Bootloader 时调用）
 */
void Reset()
{
    entered_       = false;
    reset_to_boot_ = false;
}

/**
 * @brief 组一帧 APP RxPDO：取最新底盘/云台命令，未刷新或过期时力矩/电流归零
 *
 * @param out 待发送的 256 B 原始输出缓冲
 */
void BuildTx(RawPdo& out)
{
    chassis::Command  chassis_pub  {};
    gimbal::Command   gimbal_pub   {};
    friction::Command friction_pub {};

    const bool chassis_fresh = chassis_sub_.TakeLatest(chassis_pub) == Take::Ok;
    if (!chassis_fresh)
    {
        chassis_pub = {};  // 从未收到或已过期：四路归零
        DUST_LOG_DBG("ecat_tx_chassis", "no fresh chassis command, current zeroed");
    }

    const bool gimbal_fresh = gimbal_sub_.TakeLatest(gimbal_pub) == Take::Ok;
    if (!gimbal_fresh)
    {
        // 力矩按通道时效归零；命令状态不随超时清零，保持到下一次下达
        for (uint8_t i = 0; i < kGimbalCount; ++i)
        {
            gimbal_pub.torque[i] = 0.0f;
        }
        DUST_LOG_DBG("ecat_tx_gimbal", "no fresh gimbal command, torque zeroed");
    }

    if (friction_sub_.TakeLatest(friction_pub) != Take::Ok)
    {
        friction_pub = {};
    }

    PdoOutputs outputs {};
    if (reset_to_boot_)
    {
        outputs.Fill(chassis::Command{}, gimbal::Command{}, friction::Command{});
        outputs.header.node_cmd = 1;  // 安全停机并软复位进入 Bootloader
    }
    else if (debug_mode_active_.load(std::memory_order_acquire))
    {
        // 调试模式硬门禁：全轴力矩/电流强制清零，云台下发 Disable，且 flags=0 禁止下位机转发
        gimbal::Command gimbal_disable {};
        for (uint8_t i = 0; i < kGimbalCount; ++i)
        {
            gimbal_disable.cmd[i] = gimbal::Cmd::Disable;
        }
        outputs.Fill(chassis::Command{}, gimbal_disable, friction::Command{});
        outputs.header.flags = 0;
    }
    else
    {
        outputs.Fill(chassis_pub, gimbal_pub, friction_pub);
    }
    std::memcpy(&out, &outputs, sizeof(outputs));

    DUST_LOG_DBG("ecat_tx_header",
                 "magic=0x%08x len=%u flags=%u compute_us=%u",
                 static_cast<unsigned>(outputs.header.magic), static_cast<unsigned>(outputs.header.byte_length),
                 outputs.header.flags ? 1U : 0U, static_cast<unsigned>(outputs.header.compute_time_us));

    DUST_LOG_DBG("ecat_tx_command",
                 "fresh=%u current=%d/%d/%d/%d",
                 chassis_fresh ? 1U : 0U,
                 static_cast<int>(outputs.chassis_command.current[0]), static_cast<int>(outputs.chassis_command.current[1]),
                 static_cast<int>(outputs.chassis_command.current[2]), static_cast<int>(outputs.chassis_command.current[3]));

    DUST_LOG_DBG("ecat_tx_gimbal",
                 "fresh=%u torque=%.2f/%.2f/%.2f/%.2f cmd=%u/%u/%u/%u",
                 gimbal_fresh ? 1U : 0U,
                 static_cast<double>(outputs.gimbal_command.torque[0]), static_cast<double>(outputs.gimbal_command.torque[1]),
                 static_cast<double>(outputs.gimbal_command.torque[2]), static_cast<double>(outputs.gimbal_command.torque[3]),
                 static_cast<unsigned>(outputs.gimbal_command.cmd[0]), static_cast<unsigned>(outputs.gimbal_command.cmd[1]),
                 static_cast<unsigned>(outputs.gimbal_command.cmd[2]), static_cast<unsigned>(outputs.gimbal_command.cmd[3]));
}

/**
 * @brief 处理一帧 APP TxPDO：解析并发布底盘、云台与 IMU 原始反馈
 *
 * @param in           收到的 256 B 原始输入缓冲
 * @param last_wkc     本帧实际工作计数（日志诊断用）
 * @param expected_wkc 期望工作计数（日志诊断用）
 */
void HandleRx(const RawPdo& in, uint16_t last_wkc, uint16_t expected_wkc)
{
    PdoInputs inputs {};
    std::memcpy(&inputs, &in, sizeof(inputs));

    if (!entered_)
    {
        entered_ = true;
        const uint32_t ver   = inputs.fw_version;
        const unsigned dirty = (ver >> 24) & 0xffu;
        const unsigned major = (ver >> 16) & 0xffu;
        const unsigned minor = (ver >> 8) & 0xffu;
        const unsigned patch =  ver & 0xffu;
        DUST_LOG_OK("ecat: entered APP mode boot_state=%u fw=v%u.%u.%u%s git=0x%07x src=%u ota_ts=%llu",
                    static_cast<unsigned>(inputs.header.boot_state),
                    major, minor, patch, dirty ? "-dirty" : "",
                    static_cast<unsigned>(inputs.git_hash),
                    static_cast<unsigned>(inputs.flash_source),
                    static_cast<unsigned long long>(inputs.ota_timestamp));

        if (boot::IsTrialPending())
        {
            if (inputs.header.boot_state == BootState::Confirmed)
            {
                boot::ConfirmTrial(inputs.fw_version, inputs.git_hash);
            }
        }
        else if (boot::NeedOtaUpdateForApp(inputs.fw_version, inputs.git_hash, inputs.flash_source, inputs.ota_timestamp))
        {
            boot::RequestOta();
            reset_to_boot_ = true;
            DUST_LOG_INF("ecat: firmware update needed (mcu=v%u.%u.%u%s git=0x%07x src=%u), requesting APP reset to Bootloader (node_cmd=1)",
                         major, minor, patch, dirty ? "-dirty" : "",
                         static_cast<unsigned>(inputs.git_hash),
                         static_cast<unsigned>(inputs.flash_source));
        }
    }
    else if (boot::IsTrialPending() && inputs.header.boot_state == BootState::Confirmed)
    {
        boot::ConfirmTrial(inputs.fw_version, inputs.git_hash);
    }

    // 正在请求下位机切回 Bootloader 烧录，不下发业务反馈，避免云台/底盘报电机未上电/失能
    if (reset_to_boot_)
    {
        return;
    }

    {
        chassis::Feedback feedback {};
        feedback.Fill(inputs.remote, inputs.motor_feedback);
        chassis::pub_.Publish(feedback);
    }

    {
        gimbal::Feedback gimbal_feedback {};
        gimbal_feedback.Fill(inputs.remote, inputs.imu, inputs.gimbal_feedback);
        gimbal::pub_.Publish(gimbal_feedback);
    }

    {
        friction::Feedback friction_feedback {};
        friction_feedback.Fill(inputs.remote, inputs.friction_feedback, inputs.feeder_feedback);
        friction::pub_.Publish(friction_feedback);
    }

    {
        topic::imu::Raw raw {};
        raw.source_seq     = inputs.imu.source_seq;
        raw.sample_tick_us = inputs.imu.sample_tick_us;

        // 倒装 IMU 绕 X 轴旋转 180° 翻正（y -> -y, z -> -z）
        raw.gyro[0]  =  inputs.imu.gyro[0];
        raw.gyro[1]  = -inputs.imu.gyro[1];
        raw.gyro[2]  = -inputs.imu.gyro[2];
        raw.accel[0] =  inputs.imu.accel[0];
        raw.accel[1] = -inputs.imu.accel[1];
        raw.accel[2] = -inputs.imu.accel[2];

        topic::imu::pub_.Publish(raw);  // 原始量交给 IMU 线程，ecat 不做解算
    }

#ifdef CONFIG_TRD_VISION
    if ((++vision_div_ & 1u) == 0u)
    {
        thread::vision::PublishFromEcat(inputs.imu, inputs.gimbal_feedback);
    }
#endif

    const auto& header       	= inputs.header;
    const auto& remote       	= inputs.remote;
    const auto& imu          		= inputs.imu;
    const auto& motor      = inputs.motor_feedback;
    const auto& gimbal_motor	= inputs.gimbal_feedback;

    DUST_LOG_DBG("ecat_header",
                 "seq=%u tick_us=%u wkc=%u/%u",
                 static_cast<unsigned>(header.feedback_seq), static_cast<unsigned>(header.mcu_tick_us),
                 static_cast<unsigned>(last_wkc), static_cast<unsigned>(expected_wkc));

    DUST_LOG_DBG("ecat_remote",
                 "seq=%u tick_us=%u axis=%.3f/%.3f/%.3f/%.3f ctrl=0x%08x status=0x%02x",
                 static_cast<unsigned>(remote.source_seq), static_cast<unsigned>(remote.sample_tick_us),
                 static_cast<double>(remote.axis[0]), static_cast<double>(remote.axis[1]),
                 static_cast<double>(remote.axis[2]), static_cast<double>(remote.axis[3]),
                 static_cast<unsigned>(remote.controls),
                 static_cast<unsigned>(remote.status));

    DUST_LOG_DBG("ecat_imu",
                 "seq=%u tick_us=%u gyro=%.2f/%.2f/%.2f accel=%.2f/%.2f/%.2f",
                 static_cast<unsigned>(imu.source_seq), static_cast<unsigned>(imu.sample_tick_us),
                 static_cast<double>(imu.gyro[0]), static_cast<double>(imu.gyro[1]), static_cast<double>(imu.gyro[2]),
                 static_cast<double>(imu.accel[0]), static_cast<double>(imu.accel[1]), static_cast<double>(imu.accel[2]));

    DUST_LOG_DBG("ecat_chassis",
                 "omega=%.2f/%.2f/%.2f/%.2f current=%.2f/%.2f/%.2f/%.2f status=0x%04x/0x%04x/0x%04x/0x%04x",
                 static_cast<double>(motor[0].omega), static_cast<double>(motor[1].omega),
                 static_cast<double>(motor[2].omega), static_cast<double>(motor[3].omega),
                 static_cast<double>(motor[0].current), static_cast<double>(motor[1].current),
                 static_cast<double>(motor[2].current), static_cast<double>(motor[3].current),
                 static_cast<unsigned>(motor[0].status), static_cast<unsigned>(motor[1].status),
                 static_cast<unsigned>(motor[2].status), static_cast<unsigned>(motor[3].status));

    const auto& friction_motor = inputs.friction_feedback;
    const auto& feeder_motor      = inputs.feeder_feedback;

    DUST_LOG_DBG("ecat_gimbal",
                 "st=%u/%u/%u/%u pos=%.3f/%.3f/%.3f/%.3f omega=%.2f/%.2f/%.2f/%.2f torque=%.2f/%.2f/%.2f/%.2f",
                 static_cast<unsigned>(gimbal_motor[0].status), static_cast<unsigned>(gimbal_motor[1].status),
                 static_cast<unsigned>(gimbal_motor[2].status), static_cast<unsigned>(gimbal_motor[3].status),
                 static_cast<double>(gimbal_motor[0].position), static_cast<double>(gimbal_motor[1].position),
                 static_cast<double>(gimbal_motor[2].position), static_cast<double>(gimbal_motor[3].position),
                 static_cast<double>(gimbal_motor[0].omega), static_cast<double>(gimbal_motor[1].omega),
                 static_cast<double>(gimbal_motor[2].omega), static_cast<double>(gimbal_motor[3].omega),
                 static_cast<double>(gimbal_motor[0].torque), static_cast<double>(gimbal_motor[1].torque),
                 static_cast<double>(gimbal_motor[2].torque), static_cast<double>(gimbal_motor[3].torque));

    DUST_LOG_DBG("ecat_friction",
                 "st=%u/%u/%u omega=%.2f/%.2f/%.2f current=%.2f/%.2f/%.2f",
                 static_cast<unsigned>(friction_motor[0].status), static_cast<unsigned>(friction_motor[1].status),
                 static_cast<unsigned>(feeder_motor.status),
                 static_cast<double>(friction_motor[0].omega), static_cast<double>(friction_motor[1].omega),
                 static_cast<double>(feeder_motor.omega),
                 static_cast<double>(friction_motor[0].current), static_cast<double>(friction_motor[1].current),
                 static_cast<double>(feeder_motor.current));
}

REGISTER_SHELL_VAR_NOTIFY("debug_mode", debug_mode_, debug_mode_mutex_, OnDebugModeChanged, nullptr);

} // namespace thread::ethercat::app
