# 上位机 EtherCAT PDO 对齐与 Bootloader 通讯适配规划

> 参考协议：[上位机EtherCAT-PDO与Bootloader通讯协议.md](../temp/Dust_Sentinel_Robot_2027-master/doc/上位机EtherCAT-PDO与Bootloader通讯协议.md)  
> 参考下位机实现：`temp/Dust_Sentinel_Robot_2027-master/topic/boot_state/boot_state.hpp`、`topic/ecat_tx_pdo/ecat_tx_pdo.hpp`、`project/thread/ecat/pdo_layout.hpp`、`project/thread/ecat/trd_ecat.cpp`

---

## 1. 现状与差异审计

对比下位机（`temp/`）协议与当前上位机仓库（`sentinel`），存在两类需要解决的差异：

### 1.1 APP 模式 PDO 布局已偏移（必须先对齐）

| 结构体 | 当前上位机 | 下位机协议（目标） | 差异点 |
|---|---|---|---|
| `FeedbackHeader` (`TxPDO +0`) | `12 B`（`magic`, `feedback_seq`, `mcu_tick_us`） | **`16 B`** | `+8` 新增 `node_mode`（`1B`）、`+9` 新增 `boot_state`（`1B`）、`+10` `reserved[2]`（`2B`） |
| `RemoteFeedback` (`TxPDO +16`) | `28 B`（`uint16_t controls`, `uint8_t protocol`, `uint8_t status`） | **`29 B`** | `controls` 改为 `uint32_t`（`bit0~6` `start1~7`，`bit7~14` `switch1~4`），移除 `protocol` 字段 |
| `CommandHeader` (`RxPDO +0`) | `11 B`（`magic`, `byte_length`, `compute_time_us`, `flags`） | **`12 B`** | `+11` 新增 `uint8_t node_cmd`（`0=正常`，`1=软复位进 Bootloader`） |

> 注：双向整帧长度依然保持 **256 B**，`DjiMotorFeedback`（9 B × 4）、`GimbalFeedback`（13 B × 4）、`ChassisCommand`（8 B）、`GimbalCommand`（20 B）单块大小与字段不变，仅在帧内的起始偏移随头部与 `RemoteFeedback` 变化而顺移。

### 1.2 Bootloader 模式通讯尚为空白

当前上位机 [trd_ethercat.cpp](file:///home/qingyudd01/projects/vscode/sentinel/project/thread/ethercat/trd_ethercat.cpp) 只识别 `kFeedbackMagic ("PDB1")`，下位机上电默认停留在 Bootloader（`magic == "BOOT"`、`node_mode == 1`）时，上位机只会持续打印 `feedback rejected` 并无法跳转 APP，也没有固件分片下发、CRC 校验与状态机握手逻辑。

---

## 2. 总体架构设计

### 2.1 256 B 统一帧与双模式分发

由于 Bootloader 与 APP 的 RxPDO / TxPDO 均为固定 **256 B** 小端 packed 结构，且 TxPDO 前 10 字节公共头完全对齐：
- `Ecat<RawPdo, RawPdo>`（或保持 256 B 原始字节缓冲区 `uint8_t[256]` + `union`/安全拷贝）无需在 Bootloader ↔ APP 切换时改动底层 PDO 长度校验。
- `trd_ethercat` 每拍 `Rx()` 先解析公共头（`+0 magic`、`+8 node_mode`、`+9 boot_state`）：
  - `magic == "BOOT" && node_mode == 1` → 走 **Bootloader 分支**（解析 `BootPdoInputs`，由 Bootloader 状态机决定 `Tx()` 填充 `BootPdoOutputs`）。
  - `magic == "PDB1" && node_mode == 2` → 走 **APP 分支**（解析 `AppPdoInputs` 并发布 `chassis::Feedback`、`gimbal::Feedback`、`imu::Raw`；`Tx()` 填充 `AppPdoOutputs`，若收到进入 Bootloader 请求则置 `node_cmd = 1`）。

### 2.2 模块划分与文件规划

| 层级 | 文件 | 职责 |
|---|---|---|
| Topic 协议层 | `topic/boot_state/boot_state.hpp`（新增） | 定义 `NodeMode`、`BootState`、`BootError`、`BootCmd`、`BootPdoInputs`（256 B）、`BootPdoOutputs`（256 B）及全部 `static_assert` |
| Topic 协议层 | [topic/ecat_rx_pdo/ecat_rx_pdo.hpp](file:///home/qingyudd01/projects/vscode/sentinel/topic/ecat_rx_pdo/ecat_rx_pdo.hpp) | `RemoteFeedback` 对齐为 29 B（`uint32_t controls`），更新 `IsOn()` / 新增三态开关读取辅助方法 |
| Topic 协议层 | [topic/ecat_tx_pdo/ecat_tx_pdo.hpp](file:///home/qingyudd01/projects/vscode/sentinel/topic/ecat_tx_pdo/ecat_tx_pdo.hpp) | `CommandHeader` 对齐为 12 B（新增 `node_cmd`） |
| 线程布局层 | [project/thread/ethercat/pdo_layout.hpp](file:///home/qingyudd01/projects/vscode/sentinel/project/thread/ethercat/pdo_layout.hpp) | `FeedbackHeader` 对齐为 16 B；更新偏移常量与 `static_assert` |
| 周期线程层 | [project/thread/ethercat/trd_ethercat.cpp](file:///home/qingyudd01/projects/vscode/sentinel/project/thread/ethercat/trd_ethercat.cpp) | 实现公共头识别、Bootloader 自动跳转/断点恢复、OTA 升级状态机、`cmd_seq`/`ack_cmd_seq` 握手 |
| OTA 工具/命令 | `project/thread/ethercat/boot_ota.hpp/.cpp`（新增） | 固件读取（`<= 320 KiB`）、标准 IEEE CRC32 计算、非阻塞状态机推进与进度查询 |
| Shell 命令 | `shell/boot/boot_cmd.cpp` 或 `trd_ethercat` 内注册 | 提供 `boot status` / `boot enter` / `boot jump` / `boot flash <path>` / `boot abort` |

---

## 3. 核心状态机与流程设计

### 3.1 开机自动进入 APP（默认链路）

```
上电建链 OP
   │
   ▼
读取 TxPDO 公共头
   ├─ node_mode == 2 ("PDB1") ──▶ 直接进入 APP 业务控制
   └─ node_mode == 1 ("BOOT")
         ├─ interrupted != 0 ──▶ 打印告警日志（bit0接收打断 / bit1交换打断 / bit2试运行回退）
         ├─ boot_state == FlashingApp (3) ──▶ 禁止跳转，重发 BootCmd::FlashApp 恢复交换
         ├─ app_valid == 1 ──▶ 递增 cmd_seq 下发 BootCmd::JumpApp，等 ack_cmd_seq 确认
         │                      └─ 链路短暂断开 → OnRetry 自动重建 OP → 识别 node_mode == 2
         └─ app_valid == 0 ──▶ 保持 Bootloader 待命并告警（等待用户 boot flash）
```

> 关键约束：处于 `Bootloader` 模式时，**不向底盘/云台发布控制反馈，也不发送 `PDB1`/`CMC1` 控制帧**，避免误解析垃圾数据。

### 3.2 在线升级（OTA）状态机

由 Shell 命令 `boot flash <zephyr.bin>` 异步触发（文件读取与 CRC32 在命令侧完成，二进制缓冲交给 `trd_ethercat` 周期线程按 1 ms 节拍与下位机握手，不阻塞 shell）：

1. **前置校验**：检查文件存在、大小 `1 <= size <= 320 * 1024`，计算 IEEE `crc32_ieee`。
2. **切回 Bootloader**（若当前在 APP）：在 `AppPdoOutputs` 置 `header.node_cmd = 1`，等待下位机软复位断链并重连至 `node_mode == 1`。
3. **握手执行**：
   - `StartUpdate`（填 `target_size`、`target_crc32`）→ 等待 `ack_cmd_seq == cmd_seq` 且 `last_error == None`。
   - `WriteChunk`（循环切片，每片 `<= 224 B`，`offset` 严格等于已确认的 `rx_bytes`）→ 每片等待 `ack_cmd_seq == cmd_seq`。
   - `VerifyRx` → 等待 `ack_cmd_seq == cmd_seq` 且 `boot_state == RxVerified (2)`。
   - `FlashApp` → 等待 `ack_cmd_seq == cmd_seq` 且 `boot_state == Trial (4)`。
   - `JumpApp` → 下位机开启 5 s 看门狗跳转新版 APP；断链重连后：
     - 若看到 `node_mode == 2` 且 `boot_state == Confirmed (7)` → **升级成功**。
     - 若约 5 s 后重连看到 `node_mode == 1` 且 `boot_state == RolledBack (6)`（`interrupted & 0x04`）→ **明确报错：新版试运行失败，已自动回退旧版**。

### 3.3 断链重连与异常保护

- 下位机跳转 APP 或软复位回 Bootloader 时，EtherCAT 链路会断开：复用 `trd_ethercat.cpp` 现有的 `OnRetry`（先 `Recover`，失败后 `Close` + `Init` 重扫从站进 OP）。
- `cmd_seq` 每次发新命令严格递增（跳过 `0`），在等待 `ack_cmd_seq` 期间 `BootPdoOutputs` 保持同一 `cmd_seq` 重发（下位机仅在 `cmd_seq` 变化时执行一次），避免丢帧导致卡死；单条命令设置超时保护（如 `StartUpdate`/`VerifyRx`/`FlashApp` 擦写 Flash 耗时较长，超时设 10~15 s；`WriteChunk` 设 2 s）。

---

## 4. 分阶段实施计划

1. **阶段一：协议结构体对齐**
   - 新增 `topic/boot_state/boot_state.hpp`，同步更新 `ecat_rx_pdo.hpp`、`ecat_tx_pdo.hpp`、`pdo_layout.hpp`。
   - 检查 `chassis` / `gimbal` / `trd_ethercat` 中对 `RemoteFeedback`（如 `protocol` 日志打印）的引用并同步编译通过。
2. **阶段二：Bootloader 识别与自动跳转 APP**
   - `trd_ethercat.cpp` 接入 `BootPdoInputs`/`BootPdoOutputs` 双模式解析与 `JumpApp` / `FlashingApp` 恢复逻辑。
   - 实机上电验证：Bootloader 自动跳转 APP，重连后正常进入控制。
3. **阶段三：OTA 升级状态机与 Shell 命令**
   - 实现 `boot_ota` 状态机、IEEE CRC32 与 `boot` 系列 Shell 命令。
   - 实机验证正常升级（`Confirmed`）、`boot enter` 切回 Bootloader、以及错误固件自动回退（`RolledBack`）。
