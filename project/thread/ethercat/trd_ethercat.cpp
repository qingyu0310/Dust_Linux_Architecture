/**
 * @file trd_ethercat.cpp
 * @author qingyu
 * @brief EtherCAT 周期线程 —— 建链、上位机 PDO 协议 v1 双向收发与电机命令下发
 * @version 4.17
 * @date 2026-12-09
 *
 * @copyright Copyright (c) 2026
 *
 */

#include "Init_entry.hpp"
#include "log.hpp"
#include "thread.hpp"
#include "pdo_layout.hpp"
#include <chrono>
#include <cstdint>
#include <cstring>
#include "topic/chassis/chassis.hpp"
#include "topic/gimbal/gimbal.hpp"
#include "drivers/communication/ethercat/ecat.hpp"

namespace thread::ethercat
{

using namespace drivers::ethercat;
using namespace topic;

static Ecat<PdoOutputs, PdoInputs> ecat_ {};
static init::Thread thread_ {};

/**
 * @brief 主站配置：临时指定 enp3s0 试口
 * @return 主站配置
 */
static Config MainConfig()
{
    Config config;
    config.interface_name = "enp3s0";

    return config;
}

static SessionState session_ {}; 	// 跨帧会话状态
static Subscriber<chassis::Command> command_sub_ {chassis::command_channel_}; 	// 命令订阅者（过期判定在 Channel 内）
static Subscriber<gimbal::Command>  gimbal_sub_  {gimbal::command_channel_};   	// 云台命令订阅者

static bool     chassis_command_active_ = false;  // 底盘命令当前是否生效（只用于跳变日志）
static bool     feedback_invalid_       = false;  // 上一帧反馈是否校验失败（只用于跳变日志）

/**
 * @brief 组一帧 RxPDO 并发送
 *
 * 命令时效由通道判定：Empty / Expired 时四路电流归零。
 *
 * @return true=帧已提交
 */
static bool Tx()
{
    chassis::Command command {};
    const bool fresh = command_sub_.TakeLatest(command) == Take::Ok;

    if (!fresh)
    {
        command = {};  // 从未收到或已过期：四路归零
    }

    if (fresh != chassis_command_active_)
    {
        chassis_command_active_ = fresh;
        if (fresh)
        {
            DUST_LOG_INF("ecat: chassis command active");
        }
        else
        {
            DUST_LOG_WRN("ecat: chassis command expired, current zeroed");
        }
    }

    auto& outputs = ecat_.OutputsRef();
    outputs = {};
    outputs.Fill(command, session_.host_session);

    gimbal::Command gimbal_command {};
    const bool gimbal_fresh = gimbal_sub_.TakeLatest(gimbal_command) == Take::Ok;

    for (uint8_t i = 0; i < kGimbalCount; ++i)
    {
        // 力矩按通道时效归零；命令状态不随超时清零，保持到下一次下达
        outputs.gimbal_command.torque[i] = gimbal_fresh ? gimbal_command.torque[i] : 0.0f;
        outputs.gimbal_command.cmd[i]    = static_cast<uint8_t>(gimbal_command.cmd[i]);
    }

    DUST_LOG_DBG("ecat_tx_header",
                 "magic=0x%08x proto=%u.%u len=%u slot=%u session=%u lease=%u flags=0x%02x compute_us=%u",
                 static_cast<unsigned>(outputs.header.magic),
                 static_cast<unsigned>(outputs.header.proto_major), static_cast<unsigned>(outputs.header.proto_minor),
                 static_cast<unsigned>(outputs.header.byte_length), static_cast<unsigned>(outputs.header.slot_map_version),
                 static_cast<unsigned>(outputs.header.host_session), static_cast<unsigned>(outputs.header.lease_us),
                 static_cast<unsigned>(outputs.header.flags), static_cast<unsigned>(outputs.header.compute_time_us));

    DUST_LOG_DBG("ecat_tx_command",
                 "fresh=%u current=%d/%d/%d/%d",
                 fresh ? 1U : 0U,
                 static_cast<int>(outputs.chassis_command.current[0]), static_cast<int>(outputs.chassis_command.current[1]),
                 static_cast<int>(outputs.chassis_command.current[2]), static_cast<int>(outputs.chassis_command.current[3]));

    DUST_LOG_DBG("ecat_tx_gimbal",
                 "fresh=%u torque=%.2f/%.2f/%.2f/%.2f cmd=%u/%u/%u/%u",
                 gimbal_fresh ? 1U : 0U,
                 static_cast<double>(outputs.gimbal_command.torque[0]), static_cast<double>(outputs.gimbal_command.torque[1]),
                 static_cast<double>(outputs.gimbal_command.torque[2]), static_cast<double>(outputs.gimbal_command.torque[3]),
                 static_cast<unsigned>(outputs.gimbal_command.cmd[0]), static_cast<unsigned>(outputs.gimbal_command.cmd[1]),
                 static_cast<unsigned>(outputs.gimbal_command.cmd[2]), static_cast<unsigned>(outputs.gimbal_command.cmd[3]));

    return ecat_.Send();
}

/**
 * @brief 把本拍电机反馈与遥控状态发布给底盘控制线程
 *
 * @param inputs 从站反馈镜像
 */
static void PublishFeedback(const PdoInputs& inputs)
{
    chassis::Feedback feedback {};
    feedback.Fill(inputs.remote, inputs.motor_feedback);
    chassis::feedback_channel_.Publish(feedback);
}

/**
 * @brief 收一帧 TxPDO，推进会话并发布反馈
 *
 * @return true=读成功（业务包无效也算成功，不重建链路）
 */
static bool Rx()
{
    if (ecat_.Read() < 0)
    {
        return false;
    }

    const PdoInputs& inputs = ecat_.InputsRef();
    const RxResult   result = inputs.Accept(session_);

    if (!result.valid)
    {
        if (!feedback_invalid_)
        {
            DUST_LOG_WRN("ecat: feedback rejected magic=0x%08x expected=0x%08x proto=%u.%u",
                         static_cast<unsigned>(inputs.header.magic), static_cast<unsigned>(kFeedbackMagic),
                         static_cast<unsigned>(inputs.header.proto_major), static_cast<unsigned>(inputs.header.proto_minor));
        }
        feedback_invalid_ = true;
        return true;  // 业务包错误只丢这一帧
    }
    if (feedback_invalid_)
    {
        DUST_LOG_OK("ecat: feedback valid again magic=0x%08x proto=%u.%u",
                    static_cast<unsigned>(inputs.header.magic),
                    static_cast<unsigned>(inputs.header.proto_major), static_cast<unsigned>(inputs.header.proto_minor));
        feedback_invalid_ = false;
    }

    if (result.boot_changed)
    {
        DUST_LOG_WRN("ecat: slave restarted boot=0x%08x", static_cast<unsigned>(session_.boot_id));
        DUST_LOG_INF("ecat: new host session=%u command_seq=%u",
                     static_cast<unsigned>(session_.host_session), static_cast<unsigned>(session_.command_seq));
    }

    if (result.accepted_changed)
    {
        if (result.accepted)
        {
            DUST_LOG_OK("ecat: session %u accepted", static_cast<unsigned>(session_.host_session));
        }
        else
        {
            DUST_LOG_WRN("ecat: session %u not accepted accepted_session=%u status_flags=0x%04x",
                         static_cast<unsigned>(session_.host_session),
                         static_cast<unsigned>(inputs.header.accepted_host_session),
                         static_cast<unsigned>(inputs.header.status_flags));
        }
    }

    PublishFeedback(inputs);

    gimbal::Feedback gimbal_feedback {};
    gimbal_feedback.Fill(inputs.remote, inputs.imu, inputs.gimbal_feedback);
    gimbal::feedback_channel_.Publish(gimbal_feedback);

    const auto& header 			= inputs.header;
    const auto& remote 			= inputs.remote;
    const auto& imu       			= inputs.imu;
    const auto& motor  	= inputs.motor_feedback;
	const auto& gimbal_motor = inputs.gimbal_feedback;

    DUST_LOG_DBG("ecat_header",
                 "seq=%u tick_us=%u boot=0x%08x session=%u accepted=%u status=0x%04x wkc=%u/%u",
                 static_cast<unsigned>(header.feedback_seq), static_cast<unsigned>(header.mcu_tick_us),
                 static_cast<unsigned>(header.mcu_boot_id), static_cast<unsigned>(session_.host_session),
                 static_cast<unsigned>(header.accepted_host_session), static_cast<unsigned>(header.status_flags),
                 static_cast<unsigned>(ecat_.LastWkc()), static_cast<unsigned>(ecat_.ExpectedWkc()));

    DUST_LOG_DBG("ecat_remote",
                 "seq=%u tick_us=%u axis=%.3f/%.3f/%.3f/%.3f ctrl=0x%04x protocol=%u status=0x%02x",
                 static_cast<unsigned>(remote.source_seq), static_cast<unsigned>(remote.sample_tick_us),
                 static_cast<double>(remote.axis[0]), static_cast<double>(remote.axis[1]),
                 static_cast<double>(remote.axis[2]), static_cast<double>(remote.axis[3]),
                 static_cast<unsigned>(remote.controls), static_cast<unsigned>(remote.protocol),
                 static_cast<unsigned>(remote.status));

    DUST_LOG_DBG("ecat_imu",
                 "seq=%u tick_us=%u quat=%.3f/%.3f/%.3f/%.3f gyro=%.2f/%.2f/%.2f accel=%.2f/%.2f/%.2f flags=0x%02x",
                 static_cast<unsigned>(imu.source_seq), static_cast<unsigned>(imu.sample_tick_us),
                 static_cast<double>(imu.quaternion[0]), static_cast<double>(imu.quaternion[1]),
                 static_cast<double>(imu.quaternion[2]), static_cast<double>(imu.quaternion[3]),
                 static_cast<double>(imu.gyro[0]), static_cast<double>(imu.gyro[1]), static_cast<double>(imu.gyro[2]),
                 static_cast<double>(imu.accel[0]), static_cast<double>(imu.accel[1]), static_cast<double>(imu.accel[2]),
                 static_cast<unsigned>(imu.flags));

    DUST_LOG_DBG("ecat_motor",
                 "omega=%.2f/%.2f/%.2f/%.2f current=%.2f/%.2f/%.2f/%.2f status=0x%04x/0x%04x/0x%04x/0x%04x",
                 static_cast<double>(motor[0].omega), static_cast<double>(motor[1].omega),
                 static_cast<double>(motor[2].omega), static_cast<double>(motor[3].omega),
                 static_cast<double>(motor[0].current), static_cast<double>(motor[1].current),
                 static_cast<double>(motor[2].current), static_cast<double>(motor[3].current),
                 static_cast<unsigned>(motor[0].status), static_cast<unsigned>(motor[1].status),
                 static_cast<unsigned>(motor[2].status), static_cast<unsigned>(motor[3].status));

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

    return true;
}

/**
 * @brief 任务单拍：发一帧、收一帧
 *
 * 只走正常路径，失败一律返回 Retry，处置交给 OnRetry。
 *
 * @param context 未使用
 * @return Continue=本拍完成；Retry=交给 OnRetry 处置
 */
static init::Thread::TaskResult Task(void* context)
{
    (void)context;

    if (!ecat_.IsReady())
    {
        DUST_LOG_WRN("ecat: task fail: bus not ready");
        return init::Thread::TaskResult::Retry;
    }

    if (!Tx())
    {
        DUST_LOG_WRN("ecat: task fail: send failed");
        return init::Thread::TaskResult::Retry;
    }

    if (!Rx())
    {
        DUST_LOG_WRN("ecat: task fail: read failed");
        return init::Thread::TaskResult::Retry;
    }

    return init::Thread::TaskResult::Continue;
}

/**
 * @brief 链路故障处置：先尝试原地恢复，恢复不了再重建链路
 *
 * 从站退 SAFE-OP 只是输出了停，链路还在，`Recover()` 确认错误位后重新请求 OP，
 * 比拆链重建快得多；只有链路真断了（读不到 AL 状态）才 `Close` + `Init`。
 *
 * @param error   框架构造的异常
 * @param thread  出故障的线程，本钩子不使用
 * @param context 未使用
 * @return Restart=重进任务
 */
static RecoveryAction OnRetry(const std::exception& error, init::Thread& thread, void* context)
{
    (void)thread;
    (void)context;

    DUST_LOG_WRN("ecat: task retry: %s", error.what());

    if (ecat_.Recover())
    {
        return RecoveryAction::Restart;
    }

    DUST_LOG_WRN("ecat: recover failed, rebuilding link");

    ecat_.Close();

    try
    {
        if (!ecat_.Init(MainConfig()))
        {
            DUST_LOG_ERR("ecat: bring-up failed on %s", ecat_.InterfaceName().c_str());
        }
    }
    catch (const std::exception& bring_up_error)
    {
        DUST_LOG_ERR("ecat: bring-up exception: %s", bring_up_error.what());
    }

    return RecoveryAction::Restart;
}

/**
 * @brief 建链，没建链成功不放行
 *
 * @return true=全部从站进入 OP
 */
bool thread_init()
{
    while (!ecat_.Init(MainConfig()))
    {
        DUST_LOG_ERR("ecat: init failed, retry in 1000 ms");
        std::this_thread::sleep_for(DUST_MSEC(1000));
    }

    return true;
}

/**
 * @brief 启动周期线程
 *
 * 总线掉了挂在它上面的所有设备全部失控，只停自己没意义，按 Recover 处置。
 *
 * @return true=启动成功
 */
bool thread_start()
{
    thread_.Start(Task, DUST_MSEC(1), nullptr, "ethercat", ThreadFaultConfig{OnRetry, nullptr, ThreadFaultPolicy::Recover, false});

    return true;
}

/**
 * @brief 通知周期线程停止
 */
void thread_stop()
{
    thread_.RequestStop();
}

/**
 * @brief 等待周期线程退出后关闭主站
 */
void thread_join()
{
    thread_.Join();
}

/**
 * @brief 关闭主站，支持未初始化与重复调用
 */
void Release()
{
    ecat_.Close();
}

REGISTER_INIT(thread_init, MidInit, High, HaltOnFail, Release, "ethercat_init");
REGISTER_THREAD(thread_start, MidThread, thread_stop, thread_join, "ethercat_start");

} // namespace thread::ethercat
