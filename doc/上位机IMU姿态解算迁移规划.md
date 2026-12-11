# 上位机 IMU 姿态解算迁移规划（重写）

> 状态：已执行（2026-12-11 按 v2.0 落地；上板验收未做）
> 日期：2026-12-11
> 版本：v2.0（重写：按 `temp/` 下位机参照的实现与线程结构落地）
> 参照：`temp/zephyr_user/framework/`（用户特意复制的 framework）

## 1. 背景与目标

下位机 TxPDO 的 IMU 反馈已从"解算结果"（58 B：yaw/pitch/quaternion/flags）改成**原始量**（32 B：`source_seq` + `sample_tick_us` + `gyro[3]` + `accel[3]`）。姿态解算要搬到上位机。

**目标结构照下位机搬**，不改造成别的东西：

- 下位机有独立 IMU 线程：`project/thread/imu/trd_imu.cpp`（薄线程）+ `modules/imu/drivers/imu.{hpp,cpp}`（`ImuManager` 类自带 `Thread<>` 和 `Task()`）；
- 下位机 `ImuManager::Init(mode, offset, ...)`：**只有 `ImuStartMode::AutoCalib` 才标定**（先 3 s 等待），`Normal` 直接用传入的静态零偏；之后才 `attitude_.Init(ekf)`。校准值正常由 flash 加载（上位机没有 flash）；
- 标定逻辑在 `modules/imu/devices/imu_device_layer.hpp::Calibrate()`（50 ms 静置 + 200 帧均值，**无静止判据**）；
- 解算算法是 `algorithm/filter/quaternion/quaternion.{hpp,cpp}` + `algorithm/filter/kalman/kalman_ekf.hpp`；
- 解算结果契约是 `topic/imu_to/imu_to.hpp`。

上位机对应：**EtherCAT 线程只发布原始 IMU 数据**（用户要求给 ecat 减负），**IMU 自己一条线程**，解算与标定全在 imu 模块里，云台线程消费解算结果。

## 2. 下位机参照（逐文件，执行前必须读全）

| 参照文件 | 关键内容 |
|---|---|
| `temp/zephyr_user/framework/project/thread/imu/trd_imu.cpp` | 薄线程：`static ::imu::ImuManager imu_`；`thread_init()` → `imu_.Init()`；`thread_start()` → `imu_.Start(...)`；`REGISTER_INIT` + `REGISTER_THREAD` |
| `temp/zephyr_user/framework/modules/imu/drivers/imu.hpp` | `ImuManager` 持 `Thread<>` 与 `Task()`；`Init(mode, offset, ekf, heater)`；`Start(prio)` |
| `temp/zephyr_user/framework/modules/imu/drivers/imu.cpp:40-83` | `Init`：`InitSource` → `SetOffset` → `heater.Init` → `AutoCalib` 时 `k_msleep(3000)` 提示保持静止 → `source_->Calibrate()` → `LateInit` → **`attitude_.Init(ekf)`** → `ready_ = true` |
| `temp/zephyr_user/framework/modules/imu/devices/imu_device_layer.hpp:95-155` | `Calibrate()`：`k_busy_wait(50ms)` → 采 `kCalibCnt = 200` 帧（间隔 1 ms）→ `gyro_offset = 均值`，`accel_offset = 均值 - 均值×(9.807/|均值|)` → 日志 `calib gyro_off` / `calib accel_off` → 写 flash（上位机无 flash，跳过）；**没有静止判据** |
| `temp/zephyr_user/framework/modules/imu/drivers/processor.cpp:33-48` | `Process(sample, pub)`：`ekf_.Update(sample)` 后把 `state.q / state.w / state.a / roll / pitch / yaw / yaw_sum` 填进发布消息 |
| `temp/zephyr_user/framework/algorithm/filter/quaternion/quaternion.{hpp,cpp}` | `QuaternionEkf`：4 状态四元数 EKF（`Init` / `InitFromAccel` / `Update`），参数见 quaternion.hpp:59-78 |
| `temp/zephyr_user/framework/algorithm/filter/kalman/kalman_ekf.hpp` | `ExtendedKalman<nx,nz,nu>` 引擎（含 `UpdateWithGate` / `SetGainScale` / `SetPosteriorState` / `GetChi2`） |
| `temp/zephyr_user/framework/topic/imu_to/imu_to.hpp` | 发布消息字段：`version / sample_us / quaternion / gyro / accel / roll / pitch / yaw / yaw_total`（无温度则不搬） |

## 3. 上位机目标数据流

```text
下位机 ──TxPDO(32 B 原始量)──→ trd_ethercat::Rx()
                                     │  只发布原始量（ecat 不做解算）
                                     ▼
                         topic::imu::raw_channel_
                                     │
                                     ▼
                    project/thread/imu/trd_imu.cpp（薄线程）
                                     │  Init(mode, offset)：AutoCalib 才标定 → ekf_.Init()
                                     │  Start()：thread_.Start(Task, 1ms, ...)
                                     ▼
                    modules::imu::ImuManager（类自带 Task）
                                     │  去偏 → QuaternionEkf::Update
                                     ▼
                         topic::imu::attitude_channel_
                                     │
                         云台线程 TakeLatest → PitchUp
```

职责边界：

- `trd_ethercat.cpp`：链路 + PDO 收发 + 发布原始 IMU，**不引入解算器、不标定**；
- `modules/imu`：标定、EKF、解算结果打包；
- `project/thread/imu`：只做薄启动 + 注册。

## 4. 与旧版规划的差异（为什么重写）

| 旧版（错误） | 新版（照参照） |
|---|---|
| 解算放在 `trd_ethercat.cpp` 的 `Rx()`/`PublishAttitude()` | IMU 独立线程 + `ImuManager` 类自带 Task；ecat 只发布原始量 |
| 自己发明"1000 个静止样本 + `|a|≈9.8` + `|ω|<0.3`" | 照抄 `Calibrate()`：50 ms 静置 + **200 帧**均值，**无静止判据** |
| 每次启动都标定 | 照参照：**只有 `AutoCalib` 模式才标定**（3 s 等待 + 200 帧）；`Normal` 用传入零偏，不标定 |
| 标定失败/无数据时静默或死锁 | Init 内循环等待并打日志（HaltOnFail 语义），与参照"Calibrate 失败即 Init 失败"一致 |

> 说明：当前工作区里 `pitch_up.hpp` 已改收 `topic::imu::Attitude`、`trd_gimbal.cpp` 已订阅 `attitude_channel_`，这两处与新版目标一致，**保持**。旧版塞进 `trd_ethercat.cpp` 的解算/标定代码要按第 P5 步撤掉。

## 5. 分阶段步骤

> **每个阶段开头一张五列步表。用户说"开始第 N 步"= 只改表格里那一个文件（或该步合并的同概念文件），改完停下报告，等"继续"。**
> **不许一次做多步，不许跨步连带改（见「连带」栏）。**
>
> **编译状态**：P1~P3 新增文件不影响现有编译；**P4 步骤 11~13 完成后 IMU 线程可编入**；**P5 撤掉 ecat 里的解算代码后全工程恢复全绿**（当前工作区里 ecat 的解算代码是临时版本，撤掉前不要并行保留两套）。

### P0 参照核对与冻结

| 步 | 文件 | 动作 | 依赖前置 | 连带 |
|---|---|---|---|---|
| 1 | `doc/上位机IMU姿态解算迁移规划.md` | 回填 §2 逐文件核对结果：确认 `Calibrate()` 的 200 帧/50 ms/公式、`Init` 的调用顺序、`task` 周期与发布字段；把与参照不一致的项列出来 | 读 §2 全部参照文件 | 无（纯文档） |

### P1 算法层移植（照下位机原样）

| 步 | 文件 | 动作 | 依赖前置 | 连带 |
|---|---|---|---|---|
| 2 | `algorithm/filter/kalman/kalman_ekf.hpp` | 照 `temp/.../kalman/kalman_ekf.hpp` 原样移植（433 行），删 `#pragma message`；保留 `alg::filter::ExtendedKalman<nx,nz,nu>` 全部接口 | 步 1 | 新文件，无人引用，编译不受影响 |
| 3 | `algorithm/filter/quaternion/quaternion.hpp` | 照参照移植 `QuaternionEkf`（Config/State/Init/InitFromAccel/Update）；`Sample` 在本文件内定义（gyro[3]/accel[3]/dt），不依赖设备层 | 步 2 | 新文件，编译不受影响 |
| 4 | `algorithm/filter/quaternion/quaternion.cpp` | 照参照移植实现（347 行），删 `#include "imu_device_layer.hpp"` 与 `#pragma message` | 步 3 | 同上 |
| 5 | 根 `CMakeLists.txt` | `framework_algorithm` 的源加 `algorithm/filter/quaternion/quaternion.cpp` | 步 4 | 编译恢复 |

### P2 topic：原始量 + 解算结果

| 步 | 文件 | 动作 | 依赖前置 | 连带 |
|---|---|---|---|---|
| 6 | `topic/imu/imu.hpp` | 新建：`struct Raw { uint32_t source_seq; uint32_t sample_tick_us; float gyro[3]; float accel[3]; }` + `inline Channel<Raw> raw_channel_{100ms}`；`struct Attitude { version / sample_us / quaternion[4] / gyro[3] / accel[3] / roll / pitch / yaw / yaw_total }` + `inline Channel<Attitude> attitude_channel_{100ms}` | 步 1 字段表 | 新文件，无人引用，编译不受影响 |

### P3 模块层：IMU 类（自带 Task，照 `ImuManager`）

| 步 | 文件 | 动作 | 依赖前置 | 连带 |
|---|---|---|---|---|
| 7 | `modules/imu/imu.hpp` | 新建 `ImuStartMode{Normal,AutoCalib}`、`ImuOffsetData` 与 `modules::imu::ImuManager`：持 `QuaternionEkf`、标定状态、`init::Thread<>`、`Subscriber<Raw>`；接口 `bool Init(ImuStartMode, const ImuOffsetData&, const QuaternionEkf::Config&)` / `bool Start()`；静态 `Task(void*)` | 步 2~6 | 新文件，无人引用，编译不受影响 |
| 8 | `modules/imu/imu.cpp` | 实现：①`Init` 先落外部零偏；`Normal` 不标定；`AutoCalib` 打 3 s 提示、睡眠 3 s、循环等原始帧（`Subscriber::Wait` 带超时 + ERR 重试）、按 `source_seq` 去重、跳过前 50 ms、采满 200 帧算 `gyro_offset`/`accel_offset`（公式照参照）并打 `calib gyro_off` / `calib accel_off`；②随后 `ekf_.Init(config)`；③`Start` 调 `thread_.Start(Task, DUST_MSEC(1), this, "imu", ThreadFaultConfig{...})`；④`Task` 取最新原始帧 → 去重 → dt 差分 → 去偏 → `ekf_.Update` → 发布；无新帧返回 `Continue` | 步 7 | 编译需要在步 9 加装配 |
| 9 | `modules/CMakeLists.txt` | 建 `framework_modules` STATIC（源 `modules/imu/imu.cpp`），include 根目录，链接 `framework_core framework_algorithm framework_topic` | 步 8 | 编译恢复 |
| 10 | `project/CMakeLists.txt` | `dust_app` 链接 `framework_modules` | 步 9 | 编译恢复 |

### P4 线程层：薄启动（照 `trd_imu.cpp`）

| 步 | 文件 | 动作 | 依赖前置 | 连带 |
|---|---|---|---|---|
| 11 | `project/thread/imu/trd_imu.cpp` | 新建：`static modules::imu::ImuManager imu_ {}`；`thread_init()` → `imu_.Init({})`；`thread_start()` → `imu_.Start()`；`REGISTER_INIT(thread_init, LateInit, High, HaltOnFail, nullptr, "imu_init")`；`REGISTER_THREAD(thread_start, LateThread, nullptr, nullptr, "imu_start")` | 步 7~10 | 需要步 12/13 才参与编译 |
| 12 | `project/thread/CMakeLists.txt` | `if(CONFIG_TRD_IMU)` 加源与 include | 步 11 | 编译恢复 |
| 13 | `project/Kconfig` | 加 `config TRD_IMU`（`default y`、`depends on TRD_ETHERCAT`；云台依赖姿态，默认开） | 步 12 | 门禁生效 |

### P5 EtherCAT 减负

| 步 | 文件 | 动作 | 依赖前置 | 连带 |
|---|---|---|---|---|
| 14 | `project/thread/ethercat/trd_ethercat.cpp` | 删 `imu_processor_`、`PublishAttitude()`、标定/解算相关静态量；`Rx()` 里只把 `inputs.imu` 打包成 `topic::imu::Raw` 发布（`source_seq` 原样带上，重复帧不去重，去重交给 imu 线程） | 步 6 | **本步后全工程恢复全绿** |

### P6 消费方核对

| 步 | 文件 | 动作 | 依赖前置 | 连带 |
|---|---|---|---|---|
| 15 | `modules/gimbal/pitch_up.hpp` | 核对输入是否已是 `topic::imu::Attitude`；不是则改（只换数据源，控制律不动） | 步 14 | 编译 |
| 16 | `project/thread/gimbal/trd_gimbal.cpp` | 核对是否订阅 `attitude_channel_` 且 `Take::Ok` 才出力；保持现有“非新鲜零力矩 + `Reset`”逻辑 | 步 15 | 编译 |

### P7 验证与回填

| 步 | 文件 | 动作 | 依赖前置 | 连带 |
|---|---|---|---|---|
| 17 | `doc/上位机IMU姿态解算迁移规划.md` | 回填 §8 验收结果 | 步 16 | 无 |

## 6. 关键坑（照参照 + 本机数据源）

1. **标定是模式的产物，不是每次启动都做**：`Normal` 直接用传入零偏、不标定；`AutoCalib` 先打 `auto calib in 3s` 并等 3 s，再采 200 帧。顺序照参照：零偏确定后才 `ekf_.Init(config_)`。不要写死"每次启动都标定"。
2. **标定参数照参照**：`kCalibCnt = 200`、采样前静置 50 ms、`gyro_offset = 均值`、`accel_offset = 均值 - 均值×(9.807/|均值|)`；**没有静止判据**（静止是使用者的操作要求）。不要自创阈值/样本数。
3. **标定数据源是 PDO，必须按 `source_seq` 去重**：同一 IMU 样本会重复出现在 3~4 个 PDO 帧里（实测），不去重会把 200 帧标定缩成 ~50 个样本。
4. **Init 是阻塞的**：它跑在启动阶段（不是线程 Task），可以等待；等待要有超时 + ERR 日志 + 循环重试（`HaltOnFail` 语义：没标定完不放行）。Task 里**不许**阻塞。
5. **线程阶段必须是 Late**：IMU 标定依赖 EtherCAT 线程已经在发 PDO（ecat 是 MidThread），Early 阶段没有数据。
6. **不要搬 Zephyr 专有概念**：本机 `Thread::Start` 是 `(entry, period, context, name, ThreadFaultConfig)`，没有 `ThreadPrio`；周期用 `DUST_MSEC(1)`（参照是 `K_MSEC(1)`）。
7. **dt 用 `sample_tick_us` 差分**，异常（≤0、>0.1 s）丢帧；`source_seq` 不变不重复更新 EKF。
8. **ecat 只发原始量**：ecat 线程里不出现 `QuaternionEkf`、标定、欧拉角；用户明确在给它减负。
9. **`#pragma message` 不搬**；`#include "imu_device_layer.hpp"` 不搬（上位机没有设备层）。
10. **flash 保存不搬**：上位机没有 flash 校准分区；标定值只在当次运行生效。

## 7. 待拍板

| 项 | 选项 | 推荐 |
|---|---|---|
| A. 类名 | `modules::imu::ImuManager`（照参照）/ `Processor` | `ImuManager`：与下位机同名，便于对照 |
| B. 线程启动阶段 | `LateInit`/`LateThread` / `MidInit` | `Late`：必须等 ecat 的 PDO 起来 |
| C. 模块构建形式 | `framework_modules` STATIC（含 `imu.cpp`）/ 纯头文件 | STATIC：照参照有 `.cpp` 的实现形态 |
| D. raw topic 位置 | `topic/imu/imu.hpp` 内 `Raw` + `Attitude` 两个通道 / 拆两个文件 | 同一文件：同属 IMU 契约 |
| E. 故障策略 | `ThreadFaultConfig{nullptr, nullptr, Recover, false}` / `Isolate` | `Recover`：IMU 掉线时线程继续等数据，云台侧零力矩 |
| F. 标定失败 | Init 内循环重试到成功（HaltOnFail）/ 返回 false 停机 | 循环重试 + ERR 日志（符合 HaltOnFail 的 init 规矩） |
| G. 调用点启动模式 | `Normal` / `AutoCalib` | `Normal`（当前 `trd_imu.cpp` 已写死；要在线标定就改这一处并传零偏） |

## 8. 验收清单

1. **编译**：P5 完成后全工程通过；`grep -rn "QuaternionEkf\|calib" project/thread/ethercat` 为空。
2. **启动日志**：出现 `calib gyro_off: ...` / `calib accel_off: ...`，随后 IMU 线程启动；ecat 日志里只有原始 `gyro/accel`（`ecat_imu`）。
3. **姿态输出**：`log on imu_attitude`（或等价流）连续输出，`version` 递增，静止时 `pitch` 稳定与实际一致（误差 < 1°）。
4. **数据新鲜度**：同一 `source_seq` 不重复解算；`dt` 与 `sample_tick_us` 差值一致。
5. **ecat 减负核对**：`trd_ethercat.cpp` 只多一行 raw 发布，没有解算/标定代码。
6. **云台**：`gimbal_pitch_up` 的 `now` 与 `topic::imu::Attitude.pitch` 一致；接管后方向/量级正常。

## 9. 执行记录（2026-12-11）

- `algorithm/filter/kalman/kalman_ekf.hpp`、`algorithm/filter/quaternion/quaternion.{hpp,cpp}`：从下位机原样移植（删 `#pragma message`、设备层 include）。
- `topic/imu/imu.hpp`：`Raw` + `Attitude` + `raw_channel_` / `attitude_channel_`（TTL 100 ms）。
- `modules/imu/imu.{hpp,cpp}`：`ImuStartMode{Normal,AutoCalib}` + `ImuOffsetData` + `ImuManager`；类自带 `init::Thread` 与 `Task`。`Init(mode, offset, config)`：先落外部零偏，**只有 AutoCalib 才 3 s 等待 + 200 帧标定**；随后 `ekf_.Init`。`Start` 以 1 ms 周期启动任务；任务取最新原始帧解算并发布。
- `project/thread/imu/trd_imu.cpp`：薄线程，`LateInit`（`HaltOnFail`）/`LateThread`，调用点传 `ImuStartMode::Normal` + 零偏移（要标定时改这一处）；`project/thread/CMakeLists.txt` 与 `project/Kconfig`（`TRD_IMU`，`depends on TRD_ETHERCAT`）已接。
- `project/thread/ethercat/trd_ethercat.cpp`：删除解算/标定代码，`Rx()` 只把 `inputs.imu` 打包成 `topic::imu::Raw` 发布。
- `modules/CMakeLists.txt`：`framework_modules` STATIC（`imu/imu.cpp`）；`project/CMakeLists.txt` 已链接。
- 旧的临时文件 `modules/imu/attitude.hpp`（Processor 版）已删除，不留第二套实现。
- **未做**：上板验收（§8）。
