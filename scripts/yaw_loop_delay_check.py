#!/usr/bin/env python3
"""Yaw 自瞄闭环延时与自激频谱只读排查脚本（不发送任何控制指令）。

同时采集三路只读数据并对齐到统一 1 ms 时间轴：
  1) /dev/shm/dust_vision_mailbox 上行槽 RobotToVision（seq, q->yaw, yaw_vel）
  2) /dev/shm/dust_vision_mailbox 下行槽 VisionToRobot（seq, mode, yaw, yaw_vel, yaw_acc）
  3) /tmp/dust.log 中的 1 kHz gimbal_yaw DBG 流（world_tgt, imu_yaw, sm_w, sm_tau, big_tau）

输出全部基于本次采集实测（互相关 + FFT 主峰相位差），不做估算拼接：
  - 上行/下行/下位机实际发布率与帧间隔分布
  - 1~80 Hz 主峰频谱（定位振荡频率与主导变量）
  - 实测各段延时与相位差：
      * r2v.yaw_vel -> v2r.yaw_vel 互相关滞后及主峰相移
      * r2v.yaw     -> v2r.yaw / v2r.yaw_acc 主峰相位关系
      * world_tgt   -> imu_yaw 互相关滞后及主峰相移
      * sm_tau      -> imu_yaw 相对纯惯量(-180°)的超额相移 + d²(imu)/dt² 互相关滞后
      * corr(world_tgt - imu_yaw, sm_tau)（判断 acc_ff 是否反推）

用法：
  ./scripts/yaw_loop_delay_check.py              # 默认只读采集 8.0 s
  ./scripts/yaw_loop_delay_check.py --dur 12.0
  ./scripts/yaw_loop_delay_check.py --dry-run
"""

from __future__ import annotations

import argparse
import math
import mmap
import os
import re
import socket
import struct
import sys
import time
from dataclasses import dataclass
from pathlib import Path

import numpy as np

ANSI_RE = re.compile(r"\x1b\[[0-9;?]*[A-Za-z]")
GIMBAL_YAW_RE = re.compile(
    r"\bworld_tgt=([-+0-9.]+)\s+imu_yaw=([-+0-9.]+)\s+"
    r"big_j=([-+0-9.]+)\s+big_w=([-+0-9.]+)\s+big_tau=([-+0-9.]+)\s+"
    r"sm_j=([-+0-9.]+)\s+sm_w=([-+0-9.]+)\s+sm_tau=([-+0-9.]+)"
)

SHM_VERSION = 0x48520003
SHM_REGION_SIZE = 88
ROBOT_SLOT_OFFSET = 8
ROBOT_SLOT_FMT = "<II4ffffHBB"  # seq, res, q0, q1, q2, q3, yaw_vel, pitch_vel, bullet_speed, mode_flags
CMD_SLOT_OFFSET = 48
CMD_SLOT_FMT = "<IIB3Bffffff4x"  # seq, res, mode, res[3], yaw, yaw_vel, yaw_acc, pitch, pitch_vel, pitch_acc

RAD_TO_DEG = 57.29577951308232


def wrap_deg(deg: float) -> float:
    return (deg + 180.0) % 360.0 - 180.0


def unwrap_deg(vals: list[float]) -> np.ndarray:
    if not vals:
        return np.array([], dtype=float)
    out = [vals[0]]
    for v in vals[1:]:
        out.append(out[-1] + wrap_deg(v - out[-1]))
    return np.array(out, dtype=float)


def quat_yaw_deg(q0: float, q1: float, q2: float, q3: float) -> float:
    norm = math.sqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3)
    if norm <= 0.0:
        return 0.0
    q0, q1, q2, q3 = q0 / norm, q1 / norm, q2 / norm, q3 / norm
    return math.atan2(2.0 * (q0 * q3 + q1 * q2), 2.0 * (q0 * q0 + q1 * q1) - 1.0) * RAD_TO_DEG


class IpcSession:
    def __init__(self, sock_path: str, name: str = "yaw_loop_delay") -> None:
        self.sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self.sock.settimeout(2.0)
        self.sock.connect(sock_path)
        self.sock.sendall(f"req {name}\n".encode())
        ack = self.sock.recv(1024).decode(errors="replace").strip()
        if not ack.startswith("OK"):
            self.sock.close()
            raise RuntimeError(f"IPC 准入被拒绝: {ack}")

    def send(self, cmd: str) -> None:
        self.sock.sendall((cmd + "\n").encode())

    def close(self) -> None:
        try:
            self.sock.sendall(b"bye\n")
        except OSError:
            pass
        try:
            self.sock.close()
        except OSError:
            pass


@dataclass
class R2VSample:
    t: float
    seq: int
    yaw_deg: float
    yaw_vel_dps: float


@dataclass
class V2RSample:
    t: float
    seq: int
    mode: int
    yaw_deg: float
    yaw_vel_dps: float
    yaw_acc: float


@dataclass
class YawLogSample:
    world_tgt: float
    imu_yaw: float
    big_tau: float
    sm_w_dps: float
    sm_tau: float


def line_count(path: str) -> int:
    p = Path(path)
    if not p.exists():
        return 0
    with p.open("rb") as f:
        return sum(1 for _ in f)


def parse_gimbal_yaw(path: str, start_line: int) -> list[YawLogSample]:
    rows: list[YawLogSample] = []
    with open(path, "r", encoding="utf-8", errors="replace") as f:
        for idx, raw in enumerate(f):
            if idx < start_line:
                continue
            line = ANSI_RE.sub("", raw)
            m = GIMBAL_YAW_RE.search(line)
            if m:
                rows.append(
                    YawLogSample(
                        world_tgt=float(m.group(1)),
                        imu_yaw=float(m.group(2)),
                        big_tau=float(m.group(5)),
                        sm_w_dps=float(m.group(7)) * RAD_TO_DEG,
                        sm_tau=float(m.group(8)),
                    )
                )
    return rows


def dt_stats_ms(ts: list[float]) -> str:
    if len(ts) < 2:
        return "帧数不足"
    dts = np.diff(ts) * 1000.0
    hz = (len(ts) - 1) / (ts[-1] - ts[0]) if ts[-1] > ts[0] else 0.0
    return (
        f"{len(ts)} 帧, {hz:.1f} Hz | Δt mean={dts.mean():.2f}ms, "
        f"p95={np.percentile(dts, 95):.2f}ms, max={dts.max():.2f}ms"
    )


def fft_peak(x: np.ndarray, fs: float, fmin: float = 1.0, fmax: float = 80.0) -> tuple[float, float, np.ndarray, np.ndarray]:
    dx = x - np.mean(x)
    spec_c = np.fft.rfft(dx)
    freqs = np.fft.rfftfreq(len(dx), d=1.0 / fs)
    amp = np.abs(spec_c) * 2.0 / len(dx)
    mask = (freqs >= fmin) & (freqs <= fmax)
    if not np.any(mask):
        return 0.0, 0.0, freqs, spec_c
    sub_idx = np.argmax(amp[mask])
    k = np.flatnonzero(mask)[sub_idx]
    return float(freqs[k]), float(amp[k]), freqs, spec_c


def phase_diff_deg(spec_b: np.ndarray, spec_a: np.ndarray, k: int) -> float:
    """b 相对 a 的相位差（度，[-180, 180]），负值表示 b 滞后于 a。"""
    diff = np.angle(spec_b[k], deg=True) - np.angle(spec_a[k], deg=True)
    return (diff + 180.0) % 360.0 - 180.0


def xcorr_lag_ms(a: np.ndarray, b: np.ndarray, max_lag_ms: int = 60) -> tuple[int, float]:
    """返回 b 相对 a 的最佳滞后 (ms) 与最大相关系数；正值表示 b 滞后于 a。"""
    if len(a) < 100 or len(b) < 100:
        return 0, 0.0
    sa = np.std(a)
    sb = np.std(b)
    if sa < 1e-9 or sb < 1e-9:
        return 0, 0.0
    na = (a - np.mean(a)) / sa
    nb = (b - np.mean(b)) / sb
    best_lag = 0
    best_r = -2.0
    for lag in range(-max_lag_ms, max_lag_ms + 1):
        if lag >= 0:
            n = len(na) - lag
            r = float(np.mean(na[:n] * nb[lag:]))
        else:
            n = len(na) + lag
            r = float(np.mean(na[-lag:] * nb[:n]))
        if r > best_r:
            best_r = r
            best_lag = lag
    return best_lag, best_r


def main() -> int:
    ap = argparse.ArgumentParser(description="Yaw 自瞄闭环延时与自激频谱只读排查")
    ap.add_argument("--dur", type=float, default=8.0, help="采集时长（秒，默认 8.0）")
    ap.add_argument("--poll-us", type=float, default=400.0, help="SHM 轮询间隔（微秒，默认 400）")
    ap.add_argument("--sock", default="/tmp/dust.sock", help="IPC 套接字路径")
    ap.add_argument("--log", default="/tmp/dust.log", help="日志文件路径")
    ap.add_argument("--shm", default="/dev/shm/dust_vision_mailbox", help="视觉共享内存路径")
    ap.add_argument("--dry-run", action="store_true", help="只预览采集计划")
    args = ap.parse_args()

    if args.dry_run:
        print(
            f"[dry-run] 只读采集 {args.dur:.1f}s: "
            f"SHM({args.shm} RobotToVision+VisionToRobot, poll={args.poll_us:.0f}us) + "
            f"log on gimbal_yaw ({args.sock} -> {args.log})"
        )
        return 0

    if not os.path.exists(args.shm):
        print(f"!! 找不到共享内存 {args.shm}", file=sys.stderr)
        return 1
    if not os.path.isfile(args.log):
        print(f"!! 找不到日志文件 {args.log}", file=sys.stderr)
        return 1

    fd = os.open(args.shm, os.O_RDONLY)
    mm = mmap.mmap(fd, SHM_REGION_SIZE, access=mmap.ACCESS_READ)
    ver = struct.unpack_from("<I", mm, 0)[0]
    if ver != SHM_VERSION:
        mm.close()
        os.close(fd)
        print(f"!! SHM 版本不匹配: 0x{ver:08x} != 0x{SHM_VERSION:08x}", file=sys.stderr)
        return 1

    r2v_list: list[R2VSample] = []
    v2r_list: list[V2RSample] = []
    start_line = line_count(args.log)
    ipc: IpcSession | None = None

    try:
        ipc = IpcSession(args.sock, "yaw_loop_delay")
        ipc.send("log on gimbal_yaw")
        print(f"正在只读采集 {args.dur:.1f}s（SHM 双向 + gimbal_yaw 1 kHz，不发任何控制指令）…")

        poll_s = max(0.0, args.poll_us * 1e-6)
        t0 = time.perf_counter()
        deadline = t0 + args.dur
        last_r_seq = -1
        last_v_seq = -1

        while True:
            now = time.perf_counter()
            if now >= deadline:
                break
            rel_t = now - t0

            r_seq, _r_res, q0, q1, q2, q3, r_yv, _r_pv, _bs, _mf, _rb0, _rb1 = struct.unpack_from(
                ROBOT_SLOT_FMT, mm, ROBOT_SLOT_OFFSET
            )
            if r_seq != last_r_seq and r_seq != 0:
                last_r_seq = r_seq
                r2v_list.append(R2VSample(rel_t, r_seq, quat_yaw_deg(q0, q1, q2, q3), r_yv * RAD_TO_DEG))

            v_seq, _v_res, mode, _b0, _b1, _b2, vy, vyv, vya, _vp, _vpv, _vpa = struct.unpack_from(
                CMD_SLOT_FMT, mm, CMD_SLOT_OFFSET
            )
            if v_seq != last_v_seq and v_seq != 0:
                last_v_seq = v_seq
                v2r_list.append(V2RSample(rel_t, v_seq, mode, vy * RAD_TO_DEG, vyv * RAD_TO_DEG, vya))

            rem = deadline - time.perf_counter()
            if rem > 0:
                time.sleep(min(poll_s, rem) if poll_s > 0 else 0.0)
    except KeyboardInterrupt:
        print("\n收到中止信号，分析已采集数据…", file=sys.stderr)
    finally:
        if ipc is not None:
            try:
                ipc.send("log off")
            except OSError:
                pass
            ipc.close()
        mm.close()
        os.close(fd)

    time.sleep(0.12)
    yaw_logs = parse_gimbal_yaw(args.log, start_line)

    print("\n" + "=" * 88)
    print("【一、链路采样率与帧间隔 (实测)】")
    print(f"  RobotToVision : {dt_stats_ms([x.t for x in r2v_list])}")
    print(f"  VisionToRobot : {dt_stats_ms([x.t for x in v2r_list])}")
    print(f"  gimbal_yaw    : {len(yaw_logs)} 帧 (≈ {len(yaw_logs) / args.dur:.1f} Hz)")
    if v2r_list:
        active = sum(1 for x in v2r_list if x.mode != 0)
        print(f"  视觉接管占比  : {active}/{len(v2r_list)} 帧 ({100.0 * active / len(v2r_list):.1f}%)")

    # 1) SHM 双向在 1 ms 网格上的延时与频谱
    print("\n【二、视觉闭环段 (RobotToVision <-> VisionToRobot, 1 ms 网格实测)】")
    if len(r2v_list) >= 50 and len(v2r_list) >= 50:
        t_start = max(r2v_list[0].t, v2r_list[0].t)
        t_end = min(r2v_list[-1].t, v2r_list[-1].t)
        grid = np.arange(t_start, t_end, 0.001)
        if len(grid) >= 200:
            r_yaw = np.interp(grid, [x.t for x in r2v_list], unwrap_deg([x.yaw_deg for x in r2v_list]))
            r_yv = np.interp(grid, [x.t for x in r2v_list], [x.yaw_vel_dps for x in r2v_list])
            v_yaw = np.interp(grid, [x.t for x in v2r_list], [x.yaw_deg for x in v2r_list])
            v_yv = np.interp(grid, [x.t for x in v2r_list], [x.yaw_vel_dps for x in v2r_list])
            v_ya = np.interp(grid, [x.t for x in v2r_list], [x.yaw_acc for x in v2r_list])

            f_ryv, a_ryv, freqs_s, sp_ryv = fft_peak(r_yv, 1000.0)
            f_vyv, a_vyv, _, sp_vyv = fft_peak(v_yv, 1000.0)
            f_vya, a_vya, _, sp_vya = fft_peak(v_ya, 1000.0)
            f_vy, a_vy, _, sp_vy = fft_peak(v_yaw, 1000.0)
            print(f"  SHM 主峰频率  : r2v.yaw_vel={f_ryv:.2f}Hz({a_ryv:.1f}°/s) | v2r.yaw={f_vy:.2f}Hz({a_vy:.2f}°) | v2r.yaw_vel={f_vyv:.2f}Hz({a_vyv:.1f}°/s) | v2r.yaw_acc={f_vya:.2f}Hz({a_vya:.1f}rad/s²)")

            lag_yv, r_yv_xc = xcorr_lag_ms(r_yv, v_yv)
            std_vyv = float(np.std(v_yv))
            std_ryv = float(np.std(r_yv))
            gain_rms = (std_ryv / std_vyv) if std_vyv > 1e-6 else 0.0
            gain_db = 20.0 * math.log10(max(gain_rms, 1e-6))
            print(
                f"  r2v.yv -> v2r.yv 互相关 : lag={lag_yv:+d} ms (r={r_yv_xc:+.3f}) | "
                f"总速度增益={gain_rms:.3f} ({gain_db:+.1f} dB, std: r2v={std_ryv:.2f} vs v2r={std_vyv:.2f} °/s)"
            )

            # 分频段闭环速度增益 G(f) = |r2v.yaw_vel(f)| / |v2r.yaw_vel(f)|
            amp_ryv = np.abs(sp_ryv) * 2.0 / len(grid)
            amp_vyv = np.abs(sp_vyv) * 2.0 / len(grid)
            bands = [(1.0, 2.5), (2.5, 5.0), (5.0, 9.0), (9.0, 15.0)]
            band_strs: list[str] = []
            for f_lo, f_hi in bands:
                bmask = (freqs_s >= f_lo) & (freqs_s < f_hi)
                if not np.any(bmask):
                    continue
                sub = np.flatnonzero(bmask)
                kb = int(sub[np.argmax(amp_vyv[sub])])
                pv = float(amp_vyv[kb])
                rv = float(amp_ryv[kb])
                if pv > 0.5:
                    g = rv / pv
                    gdb = 20.0 * math.log10(max(g, 1e-6))
                    band_strs.append(f"{freqs_s[kb]:.2f}Hz: {g:.3f}({gdb:+.1f}dB, {rv:.1f}/{pv:.1f}°/s)")
            if band_strs:
                print("  分频段速度增益 G(f)   : " + " | ".join(band_strs))

            # 在主峰频率（以 v2r.yaw_acc 或 v2r.yaw_vel 能量最强者为准）算相位差
            f_ref = f_vya if a_vya > 5.0 else f_ryv
            k0 = int(np.argmin(np.abs(freqs_s - f_ref)))
            if freqs_s[k0] > 0.5:
                ph_vyv_ryv = phase_diff_deg(sp_vyv, sp_ryv, k0)
                ph_vya_ryv = phase_diff_deg(sp_vya, sp_ryv, k0)
                print(
                    f"  @ {freqs_s[k0]:.2f} Hz 相位差 : "
                    f"v2r.yv - r2v.yv = {ph_vyv_ryv:+.1f}° ({-ph_vyv_ryv / (360.0 * freqs_s[k0]) * 1000.0:+.2f} ms) | "
                    f"v2r.ya - r2v.yv = {ph_vya_ryv:+.1f}° (纯微分超前=+90°)"
                )
        else:
            print("  有效重叠时间不足，无法对齐网格。")
    else:
        print("  SHM 采样不足（请确认视觉节点与 dust_app 正在运行）。")

    # 2) 下位机 gimbal_yaw 1 kHz 段
    print("\n【三、下位机控制段 (gimbal_yaw 1 kHz 实测)】")
    if len(yaw_logs) >= 200:
        fs_log = len(yaw_logs) / args.dur
        tgt = unwrap_deg([x.world_tgt for x in yaw_logs])
        imu = unwrap_deg([x.imu_yaw for x in yaw_logs])
        sm_w = np.array([x.sm_w_dps for x in yaw_logs], dtype=float)
        sm_tau = np.array([x.sm_tau for x in yaw_logs], dtype=float)
        big_tau = np.array([x.big_tau for x in yaw_logs], dtype=float)

        f_tgt, a_tgt, freqs_l, sp_tgt = fft_peak(tgt, fs_log)
        f_imu, a_imu, _, sp_imu = fft_peak(imu, fs_log)
        f_tau, a_tau, _, sp_tau = fft_peak(sm_tau, fs_log)
        f_btau, a_btau, _, _ = fft_peak(big_tau, fs_log)
        print(
            f"  1kHz 主峰频率 : world_tgt={f_tgt:.2f}Hz({a_tgt:.2f}°) | imu_yaw={f_imu:.2f}Hz({a_imu:.2f}°) | "
            f"sm_tau={f_tau:.2f}Hz({a_tau:.2f}N·m) | big_tau={f_btau:.2f}Hz({a_btau:.2f}N·m)"
        )

        lag_pos, r_pos = xcorr_lag_ms(tgt, imu)
        alpha_imu = np.gradient(np.gradient(imu / RAD_TO_DEG, 1.0 / fs_log), 1.0 / fs_log)
        lag_acc, r_acc = xcorr_lag_ms(sm_tau, alpha_imu)
        print(f"  world_tgt -> imu_yaw 互相关    : lag={lag_pos:+d} ms (r={r_pos:+.3f})")
        print(f"  sm_tau    -> d²(imu)/dt² 互相关: lag={lag_acc:+d} ms (r={r_acc:+.3f})")

        k1 = int(np.argmin(np.abs(freqs_l - f_tau)))
        if freqs_l[k1] > 0.5:
            ph_imu_tgt = phase_diff_deg(sp_imu, sp_tgt, k1)
            ph_imu_tau = phase_diff_deg(sp_imu, sp_tau, k1)
            # 纯惯量下 imu 相对 tau 为 -180°（等价于 +180°）；计算滞后超额相移
            excess_lag_deg = (180.0 - ph_imu_tau) % 360.0
            if excess_lag_deg > 180.0:
                excess_lag_deg -= 360.0
            excess_lag_ms = excess_lag_deg / (360.0 * freqs_l[k1]) * 1000.0
            print(
                f"  @ {freqs_l[k1]:.2f} Hz 相位差 : "
                f"imu - tgt = {ph_imu_tgt:+.1f}° ({-ph_imu_tgt / (360.0 * freqs_l[k1]) * 1000.0:+.2f} ms) | "
                f"imu - sm_tau = {ph_imu_tau:+.1f}° (超额物理滞后 {excess_lag_deg:+.1f}° ≈ {excess_lag_ms:+.2f} ms)"
            )

        err_pos = tgt - imu
        if np.std(err_pos) > 1e-6 and np.std(sm_tau) > 1e-6:
            corr_err_tau = float(np.corrcoef(err_pos, sm_tau)[0, 1])
            print(f"  corr(world_tgt - imu_yaw, sm_tau) = {corr_err_tau:+.3f} (负值表示 acc_ff 反推主导力矩)")
    else:
        print("  gimbal_yaw 帧数不足。")

    print("=" * 88)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
