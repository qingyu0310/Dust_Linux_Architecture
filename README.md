# Dust Linux Architecture

面向 Linux 实车控制场景的 C++17 机器人上位机控制框架，当前完整落地哨兵机器人 **1 kHz EtherCAT DC 同步控制栈**：覆盖大小 Yaw 协同云台、双 Pitch（LQR + 3 阶 LESO）、四轮 X 全向底盘、摩擦轮/拨弹、事件驱动四元数 EKF、500 Hz 双向无锁视觉共享内存邮箱、下位机固件 OTA，以及一套专为实时线程设计的异步调试 Shell 与 IPC 自动化接管系统。

`temp/` 仅存放参考工程与资料，不参与根 CMake 构建。

---

## 整体架构与依赖方向

```text
Kconfig ──scripts/kconfig.py──> .config ──> kconfig.cmake + autoconf.h ──> CMake 目标与宏

┌────────────────────────── init（生命周期治理） ──────────────────────────┐
│ 链接段收集 → Pre/Early/Mid/Late/App 五阶段有序启动 → 逆序停止/join/释放  │
└─────────────────────────────────────────────────────────────────────────┘

project/thread/（6 条业务线程 + YAML 配置）
   ├── 调用 ──> modules/（DmMotor / BigYaw / SmallYaw / YawCoop / UpPitch / DownPitch / ImuManager）
   ├── 调用 ──> drivers/（Ecat<Out, In> SOEM 主站 / ShmMailbox seqlock 邮箱）
   ├── 调用 ──> algorithm/（Lqr / Eso / Pid / QuaternionEkf / Kalman / CascadeLowPass / Curve）
   ├── 通信 ──> topic/（强类型消息通道 + 独立消费者游标）
   └── 观测 ──> shell/（四层异步日志 / 链接段命令与热调变量 / IPC 准入接管）
```

**分层铁律**：应用层（`project/`）组合基础能力，基础能力层绝不认识 `project/`；`algorithm/` 不碰线程与硬件；`drivers/` 不包含业务语义；跨线程数据只走 `topic/`，不用裸全局变量随意共享。

---

## 各层核心设计精髓

### 1. `init/` —— 链接段生命周期治理与故障隔离
`init/startup/main.cpp` 只调用统一启动、等待和关闭入口，业务代码无需修改 `main.cpp`：
- **链接段零耦合注册**：组件在各自 `.cpp` 中用 `REGISTER_INIT` / `REGISTER_THREAD` 声明初始化与线程回调，通过链接脚本 `cmd/linker/dust_init.ld` 自动保留并收集注册段。
- **五阶段成对推进**：`PreInit → EarlyInit → MidInit → LateInit → AppInit`，阶段内按 `High → Mid → Low` 排序；每阶段完成资源初始化后再启动对应阶段线程。
- **逆序安全退出**：请求停止 → 解除阻塞等待线程 `join` → 逆序释放资源，杜绝“线程还在访问已释放对象”。
- **`init::Thread` 周期外壳**：将“一拍做什么”与“周期调度/统计/暂停/恢复”解耦。任务体只返回 `TaskResult::{Continue, Retry, Exit}`，建链、重连、退避、节流日志全部收口到 `RetryHook`。
- **分级故障策略**：`Isolate`（单线程收尾退出，如自检）与 `Recover`（关键链路失稳时停掉全部业务线程，**保留 Shell 供现场诊断**）。
- **启动耗时量化**：`boot_timing` 自动记录每个 Init/Thread 耗时，运行时可用 `boot timing` 查看。

### 2. `Kconfig` —— 构建期单源真理裁剪
纯 Python 标准库前端 `scripts/kconfig.py`（无第三方依赖）在配置阶段求值根及各层 `Kconfig`：
- **架构层符号统一 `DUST_*` 且默认 `n`**：不显式启用不进镜像、也不寻找其外部依赖；
- **业务层通过 `select` 拉起架构能力**：`project/Kconfig` 只声明 `USE_*` 与 `TRD_*`；
- **单源输出**：同时生成 `project/build/kconfig/.config`、`kconfig.cmake` 和强制 `-include` 给全部编译单元的 `autoconf.h`，确保 CMake 裁剪与 C++ 条件编译永远一致。

### 3. `drivers/` —— 零业务语义的硬件与总线适配
- **EtherCAT 主站模板 `Ecat<Out, In>`**（`drivers/communication/ethercat/ecat.hpp`）：封装 SOEM，支持 **1 kHz DC SYNC0 同步**、SM/PDO 长度校验、WKC 监控与链路恢复；驱动本身**不定义具体从站 PDO 结构**，由业务方通过模板参数传入，换从站只改 `project/thread/ethercat/pdo_layout.hpp`。
- **POSIX 共享内存双向 `seqlock` 邮箱**（`drivers/communication/shm/`）：`ShmMailbox` 实现零拷贝、无锁、偶奇序号防撕裂的双向槽（`/dust_vision_mailbox`，协议 `0x48520003`，总长 `88 B`），用于 `500 Hz` 视觉进程通信；`O_CREAT` 时显式放开 `0666`，避免 `sudo` 启动后非 root 视觉进程无权访问。

### 4. `topic/` —— 显式数据边界与独立游标
每个跨线程通道定义明确的消息结构（`imu` / `gimbal` / `chassis` / `friction` / `vision` / `ecat_rx_pdo` / `ecat_tx_pdo` / `boot_state`）：
- 每个消费者持有自己的 `Subscriber` 游标，新增消费者不改动生产者；
- 提供阻塞 `Wait` 与非阻塞 `TakeLatest`，关闭时主动唤醒所有等待者，保证退出不卡死。

### 5. `algorithm/` —— 纯计算与控制理论积木
完全脱离线程、设备句柄与 I/O，可离线单测与仿真：
- **`controller/lqr/lqr.hpp`**：模板化 `Lqr<StateDim, InputDim>`，1 kHz 热路径只做固定矩阵乘法，增益离线整定；
- **`observer/eso/eso.hpp`**：三阶线性扩张状态观测器 `Eso<3>`，按带宽参数化 `β = (3ωo, 3ωo², ωo³)` 估计总扰动；
- **`controller/pid/pid.*`**：PID 控制器（含积分分离与限幅，用于下 Pitch 与轮速/摩擦轮）；
- **`filter/attitude/quaternion_attitude.hpp` + `kalman/`**：四元数 EKF 姿态解算器、`KalmanFilter` 与 `EKF`；
- **`filter/low_pass/low_pass_filter.hpp`**：通用 `CascadeLowPass<Stages>`（一阶与多级串联零超调低通）；
- **`math/angle.hpp` + `trajectory/curve.hpp`**：角度归一化 `[-π, π]` 与平滑曲线生成。

### 6. `modules/` —— 可复用设备抽象与任务状态机
- **`motor/dm_motor.hpp`**：基于 **CRTP** 的零虚表开销电机基类 `DmMotor<Derived, Input>`，统一封装安装方向、零位偏移、力矩限幅与单向软限位判断；
- **`gimbal/`**：
  - `PitchUp`（LQR + 3 阶 LESO）：显式 `cos/sin` 重力与库仑摩擦前馈，ESO 只估计扣除显式前馈后的残余扰动；视觉 `vel/acc` 前馈内置 **`12 Hz / 10 Hz` 一阶低通**（切断 `6.8 Hz / 28.2 Hz` 耦合正反馈）并支持在线 `ff_lead_ms` 超前补偿；
  - `BigYaw` / `SmallYaw` / `YawCoop`：小轴优先协同分配（软限随下 Pitch 线性展开，超限平滑溢出到大 Yaw）；大 Yaw 内置 **`31.1 Hz` 机械共振陷波器**与低通；
  - `tasks/`：**任务状态机彻底拆分**为 `normal_coop`（正常协同）、`solo_axis`（单轴测试）、`small_yaw_calib`（小 Yaw 标定）、`down_pitch_calib`（下 Pitch 标定）、`gimbal_guard`（输入门禁与输出保护），`ResetAll()` 在 SA 失能→使能时自动将上 Pitch 目标归零。
- **`imu/imu.*`**：`ImuManager` 封装静态零偏标定（按 `source_seq` 去重）、`Normal / AutoCalib` 启动模式与四元数 EKF 解算。

### 7. `project/thread/` —— 6 条业务线程与每线程 YAML 配置
每条线程职责单一、启动时读取自己的 YAML 并做字段/范围校验，绝不在热路径读文件：
- `ethercat`：1 kHz DC 同步主站收发 + 固件 OTA 状态机（`ecat_boot.cpp`）；
- `imu`：事件驱动 `~1000 Hz` 姿态解算；
- `chassis`：四轮 X 全向运动学逆解与轮速 PI，输出 `g_chassis_omega_rad_s` 供云台前馈；
- `gimbal`：四槽云台协同与力矩闭环，暴露完整热调 `var` 接口；
- `vision`：500 Hz SHM 读写与 `mode/seq` 接管桥接；
- `friction`：摩擦轮与拨弹 PI 闭环。

### 8. `shell/` —— 四层异步无锁日志、热调参 & IPC 接管
专为 **1 kHz 实时线程** 打造的零阻塞运维入口：
- **四层单向流水线 `DUST_LOG`**：`cmd/ → process/ → queue/ → transport/`，加工层唯一持有实例，禁止跳层与反向调用；
- **调用点零开销 `DUST_LOG_DBG`**：调用点静态缓存 `LogEntry*` 与注册表代数，默认静默，未开启时**仅做一次原子比较（零加锁、零格式化、零 I/O 阻塞）**；
- **Vyukov sequence 三档无锁 MPSC 环**：`Event(64) > Cmd(64) > Dbg(512)`（`alignas(64)` 防伪共享），满时立即返回绝不阻塞实时线程，自动丢弃过期 `epoch` 的 DBG 帧；
- **终端编辑层与日志串行重绘**：1 kHz 刷屏时仍可流畅编辑命令，管道/重定向自动降级，退出/Ctrl+C 恢复终端属性；
- **链接段零耦合注册**：`REGISTER_SHELL_CMD`、`REGISTER_SHELL_VAR / _RANGE / _NOTIFY / _RANGE_NOTIFY` 配合编译期 `TypeMap<decltype>` 类型推导、动态范围钳制与不持锁同步回调；
- **IPC 外部准入接管 (`IpcShell`)**：`/tmp/dust.sock` 支持最多 3 路并发接管（`req <name>` / `bye` / `ipc kick`），断线自动回收授权，响应原路镜像回传，为 Python 辨识/寻优/监控脚本提供原生无侵入控制口。

---

## 目录结构

```text
Kconfig / CMakeLists.txt      根构建期开关与装配入口
scripts/                      kconfig.py + 辨识/频域分析/熔断寻优/评估脚本工具链
init/                         五阶段启动、REGISTER_INIT/THREAD、Thread 外壳、故障策略
shell/                        四层无锁日志、链接段命令/变量、终端编辑、IPC 接管
topic/                        强类型跨线程消息通道
drivers/communication/        EtherCAT 主站 (SOEM) 与 POSIX shm seqlock 邮箱
algorithm/                    LQR / 3 阶 LESO / PID / 四元数 EKF / 低通 / 角度与曲线
modules/                      DmMotor / 云台（含 tasks/ 状态机）/ ImuManager
project/thread/               ethercat / imu / chassis / gimbal / vision / friction 线程与 YAML
cmd/build/                    构建与运行脚本（dust / build.sh / run.sh / auto_run.sh）
doc/                          物理极限、辨识基准、协议与 OTA 文档
```

---

## 常用 Shell 命令

```text
# 流式日志（默认静默，1 kHz 可放心常驻）
log list
log on <name> [N]           # 开启日志流，可选每 N 拍打印 1 次
log off <name>
log mode <name> on|off      # 着色 / 纯文本（VOFA+、脚本解析）切换

# 运行时热调变量（编译期类型推导 + 范围校验 + 同步回调）
var list
var get <name>
var set <name> <value>

# 线程与启动耗时治理
thread list
thread show <name>
thread pause <name>
thread resume <name>
boot timing

# 外部 IPC 接管管理
ipc kick [target]
```

---

## 构建、运行与测试脚本

### 依赖
C++17、CMake 3.16+、Python 3（分析脚本另需 `numpy`）、pthread、Eigen3、yaml-cpp、SOEM（`/usr/local/lib/libsoem.a`）。

### 构建与运行

```bash
./cmd/build/build.sh        # Kconfig 求值 + 增量构建到 project/build/project/dust_app
./cmd/build/run.sh          # 运行（EtherCAT 原始套接字需 sudo 提权）
```

### 常用辨识与评估脚本（`scripts/`）

| 脚本 | 用途 |
| --- | --- |
| `gimbal_identify_excite.sh` / `gimbal_identify_fit.py` | 上 Pitch 扫掠激励与积分辨识 |
| `gimbal_small_yaw_excite.sh` / `gimbal_small_yaw_fit.py` | 小 Yaw 环内 `dither` 激励与模型拟合 |
| `gimbal_big_yaw_excite.sh` / `gimbal_big_yaw_fit.py` | 大 Yaw `dither` 激励与模型拟合（含 `31.1 Hz` 共振） |
| `gimbal_pitch_perf.py` | 上 Pitch 多角度静态保持抖动、翻转率与 `z3` 检测 |
| `gimbal_up_autoaim_sim.py` | 上 Pitch `500 Hz` 模拟自瞄动态响应测试 |
| `pitch_vision_track_eval.py` | 只读联合评估视觉 SHM 与 `gimbal_pitch_up` 跟踪效果 |
| `pitch_ff_safe_sweep.py` / `pitch_lead_auto_sweep.py` | 带 `50 ms` 实时硬熔断与丢目标保护的自适应变步长寻优 |
| `pitch_damping_audit.py` / `pitch_phys_id.py` | 阻尼抵消 FFT 审计与物理惯量/滞后辨识 |
| `imu_delay_check.py` | 分层检测 EtherCAT、IMU 采样与 EKF 帧率及跳帧 |
| `dust_ctl.py` | 通过 `/tmp/dust.sock` 注入单条或批量 shell 命令 |

---

## 文档索引

| 文档 | 内容 |
| --- | --- |
| [快速开始](快速开始.md) | 目录职责、开发三步法、代码风格与常见坑 |
| [云台与底盘实测物理极限与控制边界](doc/gimbal_physical_limits.md) | 三轴辨识参数、链路滞后账本、各参数安全区间与振荡边界 |
| [上 Pitch 物理模型辨识与调参基准](doc/pitch_up_baseline.md) | `20 s` 扫掠辨识、频域裕度、静/动态与 `1 kHz` 同相前馈实测 |
| [上 Pitch 评估与调参记录 (2026-12-25)](doc/pitch_up_tune_20261225.md) | 现场调参演进、FRF 辨识与滞后拆解全记录 |
| [小 Yaw 辨识评估与前馈基准](doc/small_yaw_baseline.md) | 低速摩擦直测、`500 Hz` 同相前馈对比与 `12 Hz` 余振处理 |
| [大 Yaw 物理模型辨识与控制基准](doc/big_yaw_baseline.md) | `20218` 帧 `dither` 辨识、`31.1 Hz` 共振峰与裕度表 |
| [上行与控制频率对比](doc/ethercat_imu_freq_comparison.md) | EtherCAT / IMU / EKF / 云台各链路频率对照 |
| [云台问题与待办清单](doc/gimbal_issues_todo.md) | 已知问题状态与待办记录 |
| [上位机 Bootloader 与 PDO 协议适配规划](doc/上位机Bootloader与PDO协议适配规划.md) | 协议与 OTA 状态机设计 |
| [主机 OTA 集成指南](doc/host_ota_integration_guide.md) | 固件 OTA 集成流程 |
| [驱动层说明](drivers/README.md) | drivers 层边界、通讯形态与新增驱动四步 |
| [构建脚本说明](cmd/build/README.md) | `dust` / `build.sh` / `run.sh` / `auto_run.sh` 参数 |

---

## 版权与开源协议

本项目采用 [MIT License](LICENSE) 开源协议，版权归 `Copyright (c) 2026 qingyu` 所有。
