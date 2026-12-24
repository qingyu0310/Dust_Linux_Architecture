# 当前版本（2026-12-25）代码与系统问题清单（调自瞄前必看）

> 基于实车现场日志与 `/tmp/dust.log` 实测数据整理；物理极限与稳定边界参考 [gimbal_physical_limits.md](file:///home/rmconstruction/Desktop/qingyu/doc/gimbal_physical_limits.md)。

---

## 一、底层通讯与实时性问题（本次新抓实锤）

1. **EtherCAT 主站帧率掉到 `737 Hz`（正常应 `~910–1000 Hz`）**
   - 实测 2 秒 `ecat_header` 仅收到 `1474` 帧（**`737.0 Hz`**，`dt mean = 1.38 ms`, `p95 = 1.46 ms`, `max = 2.23 ms`, `wkc = 3/3`）。
2. **`ecat_imu` 连续跳序号丢帧（下位机 `1000 Hz` 发，上位机只收到 `~321 Hz`）**
   - 下位机 `tick_us` 按 `1000 us` 递增，但 `ecat_imu` `seq` 连续跳号（例如 `6252286 → 6252288`、`6252290 → 6252292`、`6252294 → 6252296`、`6252297 → 6252299`），每 2~3 帧漏 1 帧 IMU 数据，直接放大云台控制滞后与抖动。
3. **EtherCAT 偶发严重断档与断链**
   - 日志记录到两次严重超时：
     - `[err] master gap: time=00:11:50.889 gap_us=26740 last_wkc=3`（`26.7 ms`）
     - `[err] master gap: time=01:26:07.397 gap_us=1396723 last_wkc=3` → `FAULT al_status=0x0014 al_code=0x001b` → `recover failed, rebuilding link`（`1.397 s` 断档重连）
4. **`/tmp/dust.sock` IPC 偶发阻塞超时**
   - 连续脚本查询时出现 `shell` 线程占用 `0.0%` CPU、`/tmp/dust.sock` 积压 `Recv-Q = 3` 未 accept，`dust_ctl.py` 连接超时；需重启 `dust_app` 恢复。

---

## 二、云台控制与协同逻辑现状（待实车确认项）

1. **`3.00 Hz` 静止耦合自激（已改待复测）**
   - **现象**：`world_tgt` 静止时，`imu_yaw` 与 `big_j`、`base` 曾在 `3.00 Hz` 来回甩动 `±8.0°`（`big_tau = [-5.50, +5.24] N·m`）。
   - **原因与改动**：`YawCoop` 中 `base_lpf_`（原两级 `5.0 Hz`）在 `3.00 Hz` 滞后 `-62°`，与 `BigYaw` 闭环凑满 `~172°` 形成极限环；已将 `base_lpf_` 改为 **`1.0 Hz`**（`3.00 Hz` 衰减 `-20 dB`）并编译，待明天实车重启 `./cmd/build/run.sh` 复测。
2. **底盘自转抵消与大 Yaw 刚度限制**
   - 已改为四轮编码器均值 `g_chassis_omega_rad_s`（`extern std::atomic<float>`）直接给 `YawCoop` 做 0 滞后位置/速度前馈，并加上 `big_vel_lpf_ = 12.0 Hz` 压制 `excess/dt` 微分毛刺（`big_tau` 过零从 `347/s` 降至 `16.9/s`）。
   - `BigYaw` 的 `ff_acc` 目前设为 `0.0`（直接对 C620 编码器求导会产生 `161/s` 毛刺）；如需补回急启惯量前馈，后续可用 `algorithm::filter::KalmanFilter<2, 1>` 平滑估计 $(\hat{\omega}, \hat{\alpha})$。
   - **结构性根治方向**：大 Yaw 缺少独立 IMU（仅靠相对底盘 `big_joint.omega` 与跨轴 `base`），若后续在大 Yaw 加装 **18-bit IMU** 直接世界系闭环，可彻底去掉底盘编码器与跨轴相位耦合。
3. **`SmallYaw` 刚度受限于物理滞后**
   - 当前 `v0.1.8` 下位机（`v0.1.9` 因 `ecat_remote` 卡死在 `0.38 Hz` 已回退并把 `0x53a8686e` 写入 `firmware/failed.crc32`）物理滞后约 `10~15 ms`，`SmallYaw` 一旦拉硬到 `[20.00, 1.00] / eso=8.5` 静止即在 `11.32 Hz` 自激；目前稳定基准停在 `lqr_k: [16.00, 0.85]`、`eso_bandwidth: 8.0`、`ff_vel: 0.72`、`ff_acc: 0.10`、`deadband_deg: 0.0`、`speed_thresh: 0.0`。

---

## 三、明天调自瞄参数前的检查顺序

1. **先重启 `./cmd/build/run.sh` 并检查底层健康度**：
   - 检查 `ecat_header` 是否恢复到 `900~1000 Hz`、`ecat_imu` 是否还跳 `seq`；
   - 跑 `./scripts/gimbal_big_yaw_res_check.py` 确认 `1.0 Hz` `base_lpf_` 下静止与小陀螺均无 `3.00 Hz` 或 `11 Hz` 自激。
2. **注意下位机固件**：
   - 不要直接用 `auto_run.sh`（会重新下载 `v0.1.9` 覆盖本地 `v0.1.8`；虽有 `failed.crc32` 拦截刷写，但本地文件会被覆盖），请用 `./cmd/build/run.sh`。
3. **调自瞄时同步关注视觉推理耗时**：
   - 此前视觉评估存在 `7.9 ms ↔ 24.8 ms` 双峰及随时间升温降频（`10.2 → 17.0 ms`），调自瞄参数前先确认 `yaw_loop_delay_check.py` 中的 `G(f)` 与双端延时。
