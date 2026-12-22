/**
 * @file trd_vision.cpp
 * @author qingyu
 * @brief 视觉共享内存通讯线程（500 Hz）：ecat 收包直发 robot_to_vision，本线程读取 vision_to_robot 并与 shell 共用 var 发布控制
 * @version 0.3
 * @date 2026-12-22
 *
 * @copyright Copyright (c) 2026
 */

#include <cstdlib>
#include <mutex>
#include "Init_entry.hpp"
#include "drivers/communication/shm/shm_mailbox.hpp"
#include "log.hpp"
#include "thread.hpp"
#include "topic/channel.hpp"
#include "topic/imu/imu.hpp"
#include "topic/vision/vision.hpp"
#include "trd_vision.hpp"
#include "var.hpp"

namespace thread::vision
{

using io::ethercat::protocol::RobotToVision;
using io::ethercat::protocol::VisionCommand;

static constexpr const char* kDefaultShmName = "/dust_vision_mailbox";  // 默认 POSIX 共享内存名

static init::Thread             thread_  {};                                // 500 Hz 视觉读取线程
static drivers::shm::ShmMailbox mailbox_ {};                                // POSIX 共享内存邮箱（owner）

static topic::Subscriber<topic::imu::Attitude> attitude_sub_ {topic::imu::sub_};  // 姿态解算订阅者

static std::mutex var_mutex_;                                               // 保护以下 shell 调试变量
static uint8_t    vision_enable_ = 1;                                       // 1=允许视觉/var接管，0=禁止接管
static uint32_t   rx_seq_        = 0;                                       // 最新视觉/shell 命令序号
static uint8_t    rx_mode_       = 0;                                       // 0=释放 1=云台 2=云台+拨弹
static float      rx_yaw_        = 0.0f;                                    // 相对 yaw 增量 rad
static float      rx_yaw_vel_    = 0.0f;                                    // yaw 目标角速度 rad/s
static float      rx_pitch_      = 0.0f;                                    // 相对 pitch 增量 rad
static float      rx_pitch_vel_  = 0.0f;                                    // pitch 目标角速度 rad/s

static float      tx_bullet_speed_ = 0.0f;                                  // 下发弹速 m/s（shell 可调）
static uint16_t   tx_bullet_count_ = 0;                                     // 下发允许发弹量（shell 可调）
static uint8_t    tx_enemy_color_  = 0;                                     // 下发敌方颜色：0=未知 1=红 2=蓝

static uint32_t   last_rx_seq_  = 0;                                        // 上次已处理的共享内存序号
static uint8_t    last_rx_mode_ = 0;                                        // 上次模式（仅变化时打 INF 日志）
static bool       has_rx_       = false;                                    // 是否已收到过至少一帧视觉命令

static topic::imu::Attitude attitude_cache_ {};                             // 最新姿态缓存

/**
 * @brief 将当前 var 状态发布到 topic::vision::sub_（供视觉共享内存与 shell 共用）
 *
 * @param from_shell true=由 shell 改参触发，自动递增序号
 */
static void PublishCurrentVar(bool from_shell)
{
    topic::vision::Command cmd {};
    uint8_t en = 0;

    {
        std::lock_guard<std::mutex> lock(var_mutex_);
        en = vision_enable_;
        if (from_shell)
        {
            ++rx_seq_;
            if (rx_seq_ == 0)
            {
                rx_seq_ = 1;
            }
        }
        cmd.seq       = rx_seq_;
        cmd.mode      = rx_mode_;
        cmd.yaw       = rx_yaw_;
        cmd.yaw_vel   = rx_yaw_vel_;
        cmd.pitch     = rx_pitch_;
        cmd.pitch_vel = rx_pitch_vel_;
    }

    if (en != 0)
    {
        topic::vision::sub_.Publish(cmd);
    }
}

/**
 * @brief shell 修改视觉控制 var 时的通知回调
 */
static void OnShellVisionVar(const debug::VarEntry&, double, void*)
{
    PublishCurrentVar(true);
}

/**
 * @brief 由 EtherCAT 收包后直接写共享内存 robot_to_vision 槽
 *
 * @param imu    本帧 TxPDO 原始 IMU 反馈
 * @param gimbal 本帧 TxPDO 四槽达妙电机反馈
 */
void PublishFromEcat(const topic::ecat_rx_pdo::ImuFeedback& imu, const topic::ecat_rx_pdo::GimbalFeedback (&gimbal)[4])
{
    if (!mailbox_.IsOpen())
    {
        return;
    }

    (void)attitude_sub_.TakeLatest(attitude_cache_);

    RobotToVision tx {};
    for (int i = 0; i < 4; ++i)
    {
        tx.q[i] = attitude_cache_.quaternion[i];
    }

    // 直接使用本帧 EtherCAT 云台编码器角速度（槽位 1=小 yaw, 2=上 pitch），未接入时回退到 IMU 陀螺仪
    static constexpr uint8_t kSmallYawSlot = 1;
    static constexpr uint8_t kUpPitchSlot  = 2;
    if (gimbal[kSmallYawSlot].status != topic::ecat_rx_pdo::DmState::Unpowered)
    {
        tx.yaw_vel   = gimbal[kSmallYawSlot].omega;
        tx.pitch_vel = gimbal[kUpPitchSlot].omega;
    }
    else
    {
        // 倒装 IMU 绕 X 轴旋转 180° 翻正（y -> -y, z -> -z）
        tx.pitch_vel = -imu.gyro[1];
        tx.yaw_vel   = -imu.gyro[2];
    }

    {
        std::lock_guard<std::mutex> lock(var_mutex_);
        tx.bullet_speed = tx_bullet_speed_;
        tx.bullet_count = tx_bullet_count_;
        tx.enemy_color  = tx_enemy_color_;
    }

    mailbox_.WriteRobotToVision(tx);
}

/**
 * @brief 500 Hz（2 ms）周期任务：无锁读取 vision_to_robot 并同步到 var 与 topic::vision
 *
 * @param context 未使用
 * @return Continue=本拍完成
 */
static init::Thread::TaskResult Task(void* context)
{
    (void)context;

    VisionCommand rx {};
    uint32_t      seq = 0;
    if (mailbox_.ReadVisionToRobot(rx, seq) && seq != last_rx_seq_)
    {
        last_rx_seq_ = seq;

        uint8_t en = 0;
        {
            std::lock_guard<std::mutex> lock(var_mutex_);
            en            = vision_enable_;
            rx_seq_       = seq;
            rx_mode_      = rx.mode;
            rx_yaw_       = rx.yaw;
            rx_yaw_vel_   = rx.yaw_vel;
            rx_pitch_     = rx.pitch;
            rx_pitch_vel_ = rx.pitch_vel;
        }

        if (en != 0)
        {
            topic::vision::Command cmd {};
            cmd.seq       = seq;
            cmd.mode      = rx.mode;
            cmd.yaw       = rx.yaw;
            cmd.yaw_vel   = rx.yaw_vel;
            cmd.yaw_acc   = rx.yaw_acc;
            cmd.pitch     = rx.pitch;
            cmd.pitch_vel = rx.pitch_vel;
            cmd.pitch_acc = rx.pitch_acc;
            topic::vision::sub_.Publish(cmd);
        }

        if (!has_rx_ || rx.mode != last_rx_mode_)
        {
            has_rx_      = true;
            last_rx_mode_ = rx.mode;
            DUST_LOG_INF("vision: rx seq=%u mode=%u yaw=%.4f pitch=%.4f",
                         static_cast<unsigned>(seq),
                         static_cast<unsigned>(rx.mode),
                         static_cast<double>(rx.yaw),
                         static_cast<double>(rx.pitch));
        }

        DUST_LOG_DBG("vision_rx",
                     "seq=%u mode=%u yaw=%.4f(v=%.3f,a=%.3f) pitch=%.4f(v=%.3f,a=%.3f)",
                     static_cast<unsigned>(seq),
                     static_cast<unsigned>(rx.mode),
                     static_cast<double>(rx.yaw),
                     static_cast<double>(rx.yaw_vel),
                     static_cast<double>(rx.yaw_acc),
                     static_cast<double>(rx.pitch),
                     static_cast<double>(rx.pitch_vel),
                     static_cast<double>(rx.pitch_acc));
    }

    return init::Thread::TaskResult::Continue;
}

/**
 * @brief 初始化共享内存邮箱（早于 EtherCAT 线程启动前打开）
 *
 * @return true=共享内存创建并映射成功
 */
bool thread_init()
{
    const char* env_name = std::getenv("DUST_VISION_SHM");
    const char* shm_name = (env_name != nullptr && env_name[0] != '\0') ? env_name : kDefaultShmName;

    if (!mailbox_.OpenOwner(shm_name))
    {
        DUST_LOG_ERR("vision: failed to open shm '%s'", shm_name);
        return false;
    }

    DUST_LOG_OK("vision: shm ready '%s' (version=0x%08x, 500 Hz)", mailbox_.Name().c_str(), static_cast<unsigned>(io::ethercat::protocol::kVersion));
    return true;
}

/**
 * @brief 启动 500 Hz（2 ms）视觉共享内存读取线程
 *
 * @return true=启动成功
 */
bool thread_start()
{
    thread_.Start(Task, DUST_MSEC(2), nullptr, "vision", ThreadFaultConfig{nullptr, nullptr, ThreadFaultPolicy::Isolate, false});
    return true;
}

/**
 * @brief 通知视觉线程停止
 */
void thread_stop()
{
    thread_.RequestStop();
}

/**
 * @brief 等待视觉线程退出并清理共享内存
 */
void thread_join()
{
    thread_.Join();
    mailbox_.Close(true);
}

REGISTER_INIT(thread_init, EarlyInit, High, "vision_init");
REGISTER_THREAD(thread_start, LateThread, thread_stop, thread_join, "vision_start");

REGISTER_SHELL_VAR("vision_enable",              vision_enable_,   var_mutex_);
REGISTER_SHELL_VAR("vision_rx_seq",              rx_seq_,          var_mutex_);
REGISTER_SHELL_VAR_NOTIFY("vision_mode",         rx_mode_,         var_mutex_, OnShellVisionVar, nullptr);
REGISTER_SHELL_VAR_NOTIFY("vision_yaw",          rx_yaw_,          var_mutex_, OnShellVisionVar, nullptr);
REGISTER_SHELL_VAR_NOTIFY("vision_yaw_vel",      rx_yaw_vel_,      var_mutex_, OnShellVisionVar, nullptr);
REGISTER_SHELL_VAR_NOTIFY("vision_pitch",        rx_pitch_,        var_mutex_, OnShellVisionVar, nullptr);
REGISTER_SHELL_VAR_NOTIFY("vision_pitch_vel",    rx_pitch_vel_,    var_mutex_, OnShellVisionVar, nullptr);
REGISTER_SHELL_VAR("vision_bullet_speed",        tx_bullet_speed_, var_mutex_);
REGISTER_SHELL_VAR("vision_bullet_count",        tx_bullet_count_, var_mutex_);
REGISTER_SHELL_VAR("vision_enemy_color",         tx_enemy_color_,  var_mutex_);

} // namespace thread::vision
