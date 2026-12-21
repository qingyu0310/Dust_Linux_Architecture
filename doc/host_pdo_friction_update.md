# 上位机 EtherCAT PDO 布局更新说明（含摩擦轮与拨弹盘）

> 对应 `sentinel` 最新整理后的 [pdo_layout.hpp](file:///E:/Zephyr/projects/sentinel/project/thread/ecat/pdo_layout.hpp)，相关字段已按“帧头/传感器 → 电机（DJI 连续 + 达妙）→ 固件/OTA 信息”分组排列，双向总长固定 **256 字节**（`#pragma pack(push, 1)`，小端序）。

---

## 一、TxPDO（`PdoInputs`，下位机 → 上位机，256 B）

| 偏移 | 长度 | 类型 | 字段名 | 说明 |
| :--- | :--- | :--- | :--- | :--- |
| `+0` | 16 B | `FeedbackHeader` | `header` | 魔数 `0x31424450` / `feedback_seq` / `node_mode` / `boot_state` / `mcu_tick_us` |
| `+16` | 29 B | `RemoteFeedback` | `remote` | 遥控器反馈 |
| `+45` | 32 B | `ImuFeedback` | `imu` | IMU 反馈 |
| `+77` | 36 B | `DjiMotorFeedback[4]` | `dji_feedback[4]` | 底盘四轮（`CAN1 0x201–0x204`） |
| **`+113`** | **18 B** | **`DjiMotorFeedback[2]`** | **`friction_feedback[2]`** | **摩擦轮双电机**（`CAN3 0x201–0x202`） |
| **`+131`** | **9 B** | **`DjiMotorFeedback`** | **`feeder_feedback`** | **拨弹盘单电机**（`CAN0 C610 0x204`） |
| **`+140`** | **52 B** | **`GimbalFeedback[4]`** | **`gimbal_feedback[4]`** | 云台四颗达妙（注意偏移由原 `+113` 调整为 `+140`） |
| **`+192`** | **4 B** | **`uint32_t`** | **`fw_version`** | `(dirty<<24)\|(major<<16)\|(minor<<8)\|patch` |
| **`+196`** | **4 B** | **`uint32_t`** | **`git_hash`** | Git 8 位短 hash |
| **`+200`** | **1 B** | **`uint8_t`** | **`flash_source`** | `0=Unknown, 1=Ota, 2=Manual` |
| **`+201`** | **8 B** | **`uint64_t`** | **`ota_timestamp`** | 最近一次 OTA 上位机时间戳 |
| `+209` | 47 B | `uint8_t[47]` | `padding` | 补齐到 256 B |

单槽 `DjiMotorFeedback`（9 B）：
```cpp
#pragma pack(push, 1)
struct DjiMotorFeedback {
    bool  status;   // +0 (1 B): true=在线（100 ms 内有反馈）
    float omega;    // +1 (4 B): 角速度 rad/s（friction kGearRatio=1.0, feeder kGearRatio=36.0）
    float current;  // +5 (4 B): 实际电流 A
};
#pragma pack(pop)
```

---

## 二、RxPDO（`PdoOutputs`，上位机 → 下位机，256 B）

| 偏移 | 长度 | 类型 | 字段名 | 说明 |
| :--- | :--- | :--- | :--- | :--- |
| `+0` | 12 B | `CommandHeader` | `header` | 魔数 `0x31434D43` / `byte_length=256` / `compute_time_us` / `flags` / `node_cmd` |
| `+12` | 8 B | `ChassisCommand` | `chassis_command` | 底盘四轮电流（`int16_t current[4]`，`CAN1 0x200`） |
| **`+20`** | **4 B** | **`FrictionCommand`** | **`friction_command`** | **摩擦轮电流**（`int16_t current[2]`，`CAN3 0x200`） |
| **`+24`** | **2 B** | **`FeederCommand`** | **`feeder_command`** | **拨弹盘电流**（`int16_t current`，`CAN0 0x200` 第 4 槽 `0x204`） |
| **`+26`** | **20 B** | **`GimbalCommand`** | **`gimbal_command`** | 云台四槽力矩 + 命令（注意偏移由原 `+20` 调整为 `+26`） |
| `+46` | 210 B | `uint8_t[210]` | `reserved` | 补齐到 256 B |

新增命令结构：
```cpp
#pragma pack(push, 1)
struct FrictionCommand {
    int16_t current[2]; // 槽 0–1 ↔ CAN3 0x201–0x202
};

struct FeederCommand {
    int16_t current;    // CAN0 0x200 第 4 槽 ↔ 0x204
};
#pragma pack(pop)
```

---

## 三、上位机同步要点

1. 因全部 DJI 电机已集中排列，上位机需同步更新 `gimbal_feedback`（`+140`）、`fw_version`（`+192`）、`git_hash`（`+196`）、`flash_source`（`+200`）、`ota_timestamp`（`+201`）以及 `gimbal_command`（`+26`）的偏移。
2. 保留 `static_assert(sizeof(PdoInputs) == 256)` 与 `static_assert(sizeof(PdoOutputs) == 256)`。
3. 仅当 `header.flags == true` 且 EtherCAT 处于 `OP` 态时，下位机才将各电机指令发往 CAN；失能、超时（`50 ms`）或重启进 Bootloader 时自动清零。
