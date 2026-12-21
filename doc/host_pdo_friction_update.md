# 上位机 EtherCAT PDO 摩擦轮增量修改说明

> 对应 `sentinel` 最新代码（commit `c261b9d`），在**不改变任何既有字段偏移**的前提下，于 TxPDO 与 RxPDO 尾部保留区新增摩擦轮（`CAN3`，DJI `0x201` / `0x202`）反馈与控制字段，双向总长仍固定为 **256 字节**（`#pragma pack(push, 1)`，小端序）。

---

## 一、TxPDO（`PdoInputs`，下位机 → 上位机，256 B）

在 `ota_timestamp` 之后新增 `friction_feedback[2]`：

| 偏移 | 长度 | 类型 | 字段名 | 说明 |
| :--- | :--- | :--- | :--- | :--- |
| `+0`..`+164` | 165 B | — | `header` / `remote` / `imu` / `dji_feedback[4]` / `gimbal_feedback[4]` | **保持不变** |
| `+165` | 4 B | `uint32_t` | `fw_version` | **保持不变** |
| `+169` | 4 B | `uint32_t` | `git_hash` | **保持不变** |
| `+173` | 1 B | `uint8_t` | `flash_source` | **保持不变**（`0=Unknown, 1=Ota, 2=Manual`） |
| `+174` | 8 B | `uint64_t` | `ota_timestamp` | **保持不变** |
| **`+182`** | **18 B** | **`DjiMotorFeedback[2]`** | **`friction_feedback[2]`** | **新增**：槽 0 ↔ `CAN3 0x201`，槽 1 ↔ `CAN3 0x202` |
| `+200` | 56 B | `uint8_t[56]` | `padding` | 原 `74 B` 缩减为 `56 B` |

单槽 `DjiMotorFeedback` 结构（9 B，与 `dji_feedback` 完全一致）：
```cpp
#pragma pack(push, 1)
struct DjiMotorFeedback {
    bool  status;   // +0 (1 B): true=在线（100 ms 内有反馈）
    float omega;    // +1 (4 B): 角速度 rad/s（kGearRatio = 1.0f）
    float current;  // +5 (4 B): 实际电流 A
};
#pragma pack(pop)
```

---

## 二、RxPDO（`PdoOutputs`，上位机 → 下位机，256 B）

在 `gimbal_command` 之后新增 `friction_command`：

| 偏移 | 长度 | 类型 | 字段名 | 说明 |
| :--- | :--- | :--- | :--- | :--- |
| `+0`..`+11` | 12 B | `CommandHeader` | `header` | **保持不变** |
| `+12`..`+19` | 8 B | `ChassisCommand` | `chassis_command` | **保持不变**（`int16_t current[4]`） |
| `+20`..`+39` | 20 B | `GimbalCommand` | `gimbal_command` | **保持不变** |
| **`+40`** | **4 B** | **`FrictionCommand`** | **`friction_command`** | **新增**：`int16_t current[2]`（槽 0 ↔ `0x201`，槽 1 ↔ `0x202`，下位机转发至 `CAN3 0x200`） |
| `+44` | 212 B | `uint8_t[212]` | `reserved` | 原 `216 B` 缩减为 `212 B` |

`FrictionCommand` 结构（4 B，与 `ChassisCommand` 同风格）：
```cpp
#pragma pack(push, 1)
struct FrictionCommand {
    int16_t current[2]; // 槽 0–1 目标电流原始值，发送至 CAN3 0x200
};
#pragma pack(pop)
```

---

## 三、上位机代码修改要点

1. **结构体与静态断言**：
   - 在上位机 `PdoInputs` 末尾 `ota_timestamp` 后加入 `DjiMotorFeedback friction_feedback[2]`，把 `padding` 长度减 `18`。
   - 在上位机 `PdoOutputs` 的 `gimbal_command` 后加入 `FrictionCommand friction_command`，把 `reserved` 长度减 `4`。
   - 保留 `static_assert(sizeof(PdoInputs) == 256)` 与 `static_assert(sizeof(PdoOutputs) == 256)`。
2. **控制使能**：
   - 仅当 `header.flags == true` 且 EtherCAT 处于 `OP` 态时，下位机才会将 `friction_command.current` 发到 `CAN3`；否则或超时（`50 ms`）时下位机自动下发全 `0` 电流。
