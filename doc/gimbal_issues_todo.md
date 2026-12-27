# 云台与系统已知问题与待办清单

> 更新时间：**2026-12-25**（基于 `feat/async-log` 最新实测；物理极限与各轴安全边界见 [gimbal_physical_limits.md](gimbal_physical_limits.md)）。

---

## 一、已解决问题（2026-12-25 实测确认）

1. **EtherCAT 与 IMU 采样率已恢复满分 `1 kHz`**：
   - `ecat_header`：`737.0 Hz` → **`999.8 Hz`**（`1.000 ms`, `seq` 跳 `0`）
   - `ecat_imu`：`~321 Hz`（跳号）→ **`1000.7 Hz`**（`0.999 ms`, `seq` 跳 `0`, 重复率 `1.00`）
2. **UpPitch 模型失配与高频自激已解决**：
   - 完成 `20 s ±12°` 对数扫掠辨识：`eso_b0: 195.27 → 56.73`、`gravity_cos: 0.76 → 0.81`、`gravity_sin: 0.00 → 0.79`、`fric_coulomb: 0.12 → 0.24`、`fric_viscous: 0.13 → 0.00`（残差下降 `49.8%`）。
   - `pitch_up.hpp` 视觉前馈增加 **`12.0 / 10.0 Hz` 一阶低通**（切断 `6.8 Hz` / `28.2 Hz` 耦合正反馈）并增加 `ResetAll()` SA 失能→使能归零逻辑。
   - 稳态最优参数 `lqr_k: [18.00, 0.85]`, `eso_bandwidth: 5.0`, `ff_vel: 0.64`, `ff_acc: 1.20`：实机自瞄 **`RMS = 0.300°`, `max = 0.980°`, `0.0/s` 过零**。
3. **SmallYaw 停下 `11.9 ~ 13.4 Hz` 余振已解决**：
   - 由 `[16.00, 0.85] / eso=8.0` 调为 **`[15.00, 0.75] / eso=5.5`**, `ff_vel: 1.10`, `ff_acc: 0.50`：停下余振彻底消失，实机自瞄 **`RMS = 0.271°`, `lag = +7.9 ms`, `mode=2` 占 `74.7%`**。
4. **BigYaw 物理参数已对齐**：
   - `20218` 帧 `dither` 辨识（`R²=0.822`）：`eso_b0: 8.705 → 9.23`、`fric_coulomb: 0.50 → 0.47`；确认 `30.0 ~ 31.1 Hz` 机械共振峰，保留 `notch_hz: 31.1`。

---

## 二、仍待解决的底层 / 跨端问题

1. **DM 电机 `6 ~ 14 ms` 执行与回传滞后（当前最核心硬瓶颈）**
   - UpPitch `torque → tau_out` 往返 **`12 ~ 14 ms`**、`torque → gyro_y` 前向 **`11 ms`**、`gyro_y → omega_motor` 快 **`3 ms`**。
   - 需在下位机用 `mcu_tick_us` / GPIO 打点拆解：`RxPDO 到达 → CAN 发出`、`CAN 实际下发频率`、`DM 回传 → TxPDO 打包`。
2. **视觉侧时间索引对齐**
   - `/home/rmconstruction/Dust_infantry_vision/tasks/auto_aim/planner/planner.cpp` 中 `PITCH_COMMAND_STEP = 7`（`70 ms`），但 `pitch_vel` 取的是 `index = 1`（`10 ms`）、`pitch_acc` 取的是 `index = 0`（`0 ms`），建议对齐到同一时间索引。
3. **上位机 EKF 线程偶发 `3.8%` 跳帧**
   - `imu_attitude` 实测 `962.5 Hz`（`p95=1.200 ms`, `max=2.200 ms`, `seq` 跳 `130/3423`），后续可收紧线程优先级/绑核。
4. **大 Yaw 独立 IMU & 底盘自转前馈**
   - 当前依赖四轮 C620 编码器均值估算底盘角速度，加装大 Yaw 独立 IMU 可彻底解耦底盘旋转与跨轴相位差。
5. **脚本小瑕疵**
   - `scripts/imu_delay_check.py` 缺少 IPC 准入握手（`req <name>\n`），直接运行会拿到 0 帧。
