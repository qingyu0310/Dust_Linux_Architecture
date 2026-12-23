#!/usr/bin/env python3
"""Yaw 跟踪效果与视觉下发数据只读分析脚本（不发任何控制指令）。

同时执行两路只读观测：
  1) 通过 /tmp/dust.sock 开启 `gimbal_yaw` 1 kHz DBG 日志流，采集世界目标角、
     IMU 偏航角、大小 yaw 关节角/角速度/力矩；
  2) 只读映射 /dev/shm/dust_vision_mailbox（O_RDONLY），高频轮询视觉下发的
     `vision_to_robot`（mode, seq, yaw, yaw_vel, yaw_acc）及上行 `robot_to_vision`。

统计并输出：
  - 视觉下发频率、帧间隔分布、mode 占比与 yaw/yaw_vel/yaw_acc 统计
  - world_tgt vs imu_yaw 跟踪误差（RMS / MAE / p95 / Max）、互相关延时估计
  - 小 yaw / 大 yaw 力矩出力、翻转频率（抖振指标）与协同范围
  - 按时间分桶的对齐时间线（含对应时刻的视觉下发增量）

用法：
  ./scripts/yaw_vision_track_eval.py                 # 默认只读采集 15.0 s 并自动分析
  ./scripts/yaw_vision_track_eval.py --dur 30.0
  ./scripts/yaw_vision_track_eval.py --analyze-only 100
  ./scripts/yaw_vision_track_eval.py --dry-run
"""

from __future__ import annotations

import argparse
import math
import mmap
import os
import re
import socket
import statistics
import struct
import sys
import time
from collections import Counter
from dataclasses import dataclass
from pathlib import Path

ANSI_RE = re.compile(r"\x1b\[[0-9;?]*[A-Za-z]")
GIMBAL_YAW_RE = re.compile(
    r"\bworld_tgt=([-+0-9.]+)\s+imu_yaw=([-+0-9.]+)\s+"
    r"big_j=([-+0-9.]+)\s+big_w=([-+0-9.]+)\s+big_tau=([-+0-9.]+)\s+"
    r"sm_j=([-+0-9.]+)\s+sm_w=([-+0-9.]+)\s+sm_tau=([-+0-9.]+)"
    r"(?:\s+dt=([-+0-9.]+))?"
)
VISION_RX_RE = re.compile(
    r"vision:\s+rx\s+seq=(\d+)\s+mode=(\d+)\s+yaw=([-+0-9.]+)\s+pitch=([-+0-9.]+)"
)

SHM_VERSION = 0x48520003
SHM_REGION_SIZE = 88
CMD_SLOT_OFFSET = 48
CMD_SLOT_SIZE = 40
CMD_SLOT_FMT = "<IIB3Bffffff4x"  # seq, reserved, mode, res[3], yaw, yaw_vel, yaw_acc, pitch, pitch_vel, pitch_acc, pad(4)

RAD_TO_DEG = 57.29577951308232


def wrap_deg(deg: float) -> float:
    return (deg + 180.0) % 360.0 - 180.0


def unwrap_deg(vals: list[float]) -> list[float]:
    if not vals:
        return []
    out = [vals[0]]
    for v in vals[1:]:
        out.append(out[-1] + wrap_deg(v - out[-1]))
    return out


def percentile(sorted_vals: list[float], p: float) -> float:
    if not sorted_vals:
        return 0.0
    idx = (len(sorted_vals) - 1) * p
    lo = int(math.floor(idx))
    hi = min(lo + 1, len(sorted_vals) - 1)
    frac = idx - lo
    return sorted_vals[lo] * (1.0 - frac) + sorted_vals[hi] * frac


def line_count(path: str) -> int:
    p = Path(path)
    if not p.exists():
        return 0
    with p.open("rb") as f:
        return sum(1 for _ in f)


@dataclass
class YawRow:
    world_tgt: float
    imu_yaw: float
    big_j: float
    big_w: float
    big_tau: float
    sm_j: float
    sm_w: float
    sm_tau: float
    dt: float


@dataclass
class VisionCmdRow:
    t: float
    seq: int
    mode: int
    yaw: float
    yaw_vel: float
    yaw_acc: float
    pitch: float
    pitch_vel: float
    pitch_acc: float


class IpcSession:
    def __init__(self, sock_path: str, name: str = "yaw_vision_eval") -> None:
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


class ReadOnlyShmWatcher:
    def __init__(self, path: str) -> None:
        self.path = path
        self._fd: int | None = None
        self._mm: mmap.mmap | None = None
        self.enabled = False
        self.reason = ""

    def open(self) -> bool:
        if not os.path.exists(self.path):
            self.reason = f"未找到 {self.path}"
            return False
        try:
            fd = os.open(self.path, os.O_RDONLY)
        except OSError as exc:
            self.reason = f"无法只读打开 {self.path}: {exc}"
            return False
        try:
            st = os.fstat(fd)
            if st.st_size < SHM_REGION_SIZE:
                os.close(fd)
                self.reason = f"shm 长度不足 ({st.st_size} < {SHM_REGION_SIZE})"
                return False
            mm = mmap.mmap(fd, SHM_REGION_SIZE, access=mmap.ACCESS_READ)
            ver = struct.unpack_from("<I", mm, 0)[0]
            if ver != SHM_VERSION:
                mm.close()
                os.close(fd)
                self.reason = f"shm 版本不匹配 (0x{ver:08x} != 0x{SHM_VERSION:08x})"
                return False
            self._fd = fd
            self._mm = mm
            self.enabled = True
            return True
        except OSError as exc:
            try:
                os.close(fd)
            except OSError:
                pass
            self.reason = f"mmap 失败: {exc}"
            return False

    def read_vision_cmd(self, t_now: float) -> VisionCmdRow | None:
        if not self.enabled or self._mm is None:
            return None
        for _ in range(8):
            s1 = struct.unpack_from("<I", self._mm, CMD_SLOT_OFFSET)[0]
            if s1 == 0 or (s1 & 1) != 0:
                continue
            buf = self._mm[CMD_SLOT_OFFSET : CMD_SLOT_OFFSET + CMD_SLOT_SIZE]
            s2 = struct.unpack_from("<I", self._mm, CMD_SLOT_OFFSET)[0]
            if s1 == s2:
                vals = struct.unpack(CMD_SLOT_FMT, buf)
                return VisionCmdRow(
                    t=t_now,
                    seq=vals[0],
                    mode=vals[2],
                    yaw=vals[6],
                    yaw_vel=vals[7],
                    yaw_acc=vals[8],
                    pitch=vals[9],
                    pitch_vel=vals[10],
                    pitch_acc=vals[11],
                )
        return None

    def close(self) -> None:
        if self._mm is not None:
            try:
                self._mm.close()
            except OSError:
                pass
            self._mm = None
        if self._fd is not None:
            try:
                os.close(self._fd)
            except OSError:
                pass
            self._fd = None
        self.enabled = False


def parse_logs(log_path: str, start_line: int) -> tuple[list[YawRow], list[tuple[int, int, float, float]]]:
    rows: list[YawRow] = []
    rx_events: list[tuple[int, int, float, float]] = []
    with Path(log_path).open("r", encoding="utf-8", errors="replace") as f:
        for idx, raw in enumerate(f, 1):
            if idx <= start_line:
                continue
            line = ANSI_RE.sub("", raw)
            m = GIMBAL_YAW_RE.search(line)
            if m:
                rows.append(
                    YawRow(
                        world_tgt=float(m.group(1)),
                        imu_yaw=float(m.group(2)),
                        big_j=float(m.group(3)),
                        big_w=float(m.group(4)),
                        big_tau=float(m.group(5)),
                        sm_j=float(m.group(6)),
                        sm_w=float(m.group(7)),
                        sm_tau=float(m.group(8)),
                        dt=float(m.group(9)) if m.group(9) is not None else 0.001,
                    )
                )
                continue
            mv = VISION_RX_RE.search(line)
            if mv:
                rx_events.append((int(mv.group(1)), int(mv.group(2)), float(mv.group(3)), float(mv.group(4))))
    return rows, rx_events


def estimate_lag_frames(wt_u: list[float], iy_u: list[float], max_lag: int = 120) -> tuple[int, float] | None:
    """估计 imu_yaw 相对 world_tgt 的滞后帧数（约 ms）及滞后补偿后 RMS。"""
    n = len(wt_u)
    if n < 200 or statistics.stdev(wt_u) < 0.5:
        return None
    best_lag = 0
    best_rms = float("inf")
    for lag in range(-30, max_lag + 1):
        i0 = max(0, -lag)
        i1 = min(n, n - lag)
        if i1 - i0 < 100:
            continue
        sq = 0.0
        cnt = i1 - i0
        for i in range(i0, i1):
            e = iy_u[i + lag] - wt_u[i]
            sq += e * e
        rms = math.sqrt(sq / cnt)
        if rms < best_rms:
            best_rms = rms
            best_lag = lag
    return (best_lag, best_rms)


def analyze_vision_cmds(cmds: list[VisionCmdRow], dur_s: float) -> list[str]:
    warnings: list[str] = []
    print("\n" + "=" * 86)
    print("【一、视觉下发数据 (vision_to_robot SHM 槽)】")
    if not cmds:
        print("  未读取到有效视觉下发帧（vision_to_robot.seq == 0，视觉端可能未启动或未写过命令）。")
        return warnings

    modes = Counter(c.mode for c in cmds)
    mode_str = ", ".join(f"mode={k}:{v}帧" for k, v in sorted(modes.items()))

    if len(cmds) == 1:
        c = cmds[0]
        print(
            f"  仅捕获 1 帧 (seq={c.seq}, {mode_str})：采样期间视觉命令未刷新。"
        )
        print(
            f"  当前快照: yaw={c.yaw * RAD_TO_DEG:+.2f}° ({c.yaw:+.4f} rad), "
            f"yaw_vel={c.yaw_vel * RAD_TO_DEG:+.1f}°/s ({c.yaw_vel:+.3f} rad/s), yaw_acc={c.yaw_acc:+.2f} rad/s²"
        )
        return warnings

    elapsed = cmds[-1].t - cmds[0].t
    pub_cnt = ((cmds[-1].seq - cmds[0].seq) & 0xFFFFFFFF) // 2
    pub_hz = pub_cnt / elapsed if elapsed > 0 else 0.0
    dts_ms: list[float] = []
    skipped = 0
    for a, b in zip(cmds, cmds[1:]):
        dseq = ((b.seq - a.seq) & 0xFFFFFFFF) // 2
        if dseq == 1:
            dts_ms.append((b.t - a.t) * 1000.0)
        elif dseq > 1:
            skipped += dseq - 1

    print(
        f"  捕获 {len(cmds)} 帧（{elapsed:.2f} s）| 发布率 ≈ {pub_hz:.1f} Hz（漏帧 {skipped}）| 模式分布: {mode_str}"
    )
    if dts_ms:
        s_dt = sorted(dts_ms)
        print(
            f"  下发间隔 Δt: mean={statistics.fmean(s_dt):.2f} ms, "
            f"min={s_dt[0]:.2f}, p50={percentile(s_dt, 0.5):.2f}, p95={percentile(s_dt, 0.95):.2f}, max={s_dt[-1]:.2f} ms"
        )
        if s_dt[-1] > 50.0:
            warnings.append(f"视觉下发最大间隔达 {s_dt[-1]:.1f} ms，存在掉帧或卡顿。")

    active = [c for c in cmds if c.mode != 0]
    if active:
        yaws_deg = [c.yaw * RAD_TO_DEG for c in active]
        yvs_deg = [c.yaw_vel * RAD_TO_DEG for c in active]
        yas = [c.yaw_acc for c in active]
        pitches_deg = [c.pitch * RAD_TO_DEG for c in active]
        yaw_rms = math.sqrt(statistics.fmean(y * y for y in yaws_deg))
        print(
            f"  接管帧 ({len(active)}/{len(cmds)}) yaw增量: [{min(yaws_deg):+.2f}°, {max(yaws_deg):+.2f}°] "
            f"(RMS={yaw_rms:.2f}°, std={statistics.stdev(yaws_deg) if len(yaws_deg) >= 2 else 0.0:.2f}°)"
        )
        print(
            f"  前馈 yaw_vel: [{min(yvs_deg):+.1f}, {max(yvs_deg):+.1f}] °/s | "
            f"yaw_acc: [{min(yas):+.2f}, {max(yas):+.2f}] rad/s² | "
            f"pitch增量: [{min(pitches_deg):+.2f}°, {max(pitches_deg):+.2f}°]"
        )
    else:
        print(f"  全程处于 mode=0（视觉未接管，云台由遥控器/shell 控制；窗口 {dur_s:.1f}s）。")
    return warnings


def find_nearest_cmd(cmds: list[VisionCmdRow], t_target: float) -> VisionCmdRow | None:
    if not cmds:
        return None
    lo, hi = 0, len(cmds) - 1
    while lo < hi:
        mid = (lo + hi + 1) // 2
        if cmds[mid].t <= t_target:
            lo = mid
        else:
            hi = mid - 1
    return cmds[lo]


def analyze_yaw_tracking(rows: list[YawRow], cmds: list[VisionCmdRow], rx_events: list[tuple[int, int, float, float]], dur_s: float) -> None:
    print("\n" + "=" * 86)
    print("【二、Yaw 跟踪效果 (gimbal_yaw)】")
    if len(rows) < 20:
        print(f"  !! gimbal_yaw 样本不足（{len(rows)} 帧），请确认 dust_app 运行且 SA 已使能。")
        return

    n = len(rows)
    total_dt = sum(r.dt for r in rows if 0.0 < r.dt < 0.05)
    span_s = total_dt if total_dt > 0.1 else dur_s
    hz = n / span_s if span_s > 0 else 1000.0

    wt_u = unwrap_deg([r.world_tgt for r in rows])
    iy_u = unwrap_deg([r.imu_yaw for r in rows])
    bj_u = unwrap_deg([r.big_j for r in rows])
    errs = [wrap_deg(rows[i].imu_yaw - rows[i].world_tgt) for i in range(n)]
    abs_errs = sorted(abs(e) for e in errs)

    rms = math.sqrt(statistics.fmean(e * e for e in errs))
    mae = statistics.fmean(abs_errs)
    p95_err = percentile(abs_errs, 0.95)
    max_err = abs_errs[-1]
    err_std = statistics.stdev(errs)

    sm_js = [r.sm_j for r in rows]
    sm_ws = [r.sm_w * RAD_TO_DEG for r in rows]
    sm_taus = [r.sm_tau for r in rows]
    big_taus = [r.big_tau for r in rows]

    sm_flips = sum(1 for a, b in zip(sm_taus, sm_taus[1:]) if a * b < 0.0) / span_s
    big_flips = sum(1 for a, b in zip(big_taus, big_taus[1:]) if a * b < 0.0) / span_s
    sm_sat_pct = sum(1 for t in sm_taus if abs(t) >= 6.8) * 100.0 / n

    print(
        f"  采集 {n} 帧 ({span_s:.2f} s, ≈ {hz:.0f} Hz) | "
        f"world_tgt 跨度 {max(wt_u) - min(wt_u):.2f}° | imu_yaw 跨度 {max(iy_u) - min(iy_u):.2f}°"
    )
    print(
        f"  世界角跟踪误差: RMS={rms:.2f}° | MAE={mae:.2f}° | p95={p95_err:.2f}° | "
        f"最大|误差|={max_err:.2f}° | std={err_std:.3f}°"
    )

    lag_res = estimate_lag_frames(wt_u, iy_u)
    if lag_res is not None:
        lag_frames, lag_rms = lag_res
        lag_ms = lag_frames * (span_s * 1000.0 / n)
        print(
            f"  动态响应滞后  : 最佳互相关滞后 ≈ {lag_ms:+.1f} ms ({lag_frames:+d} 帧) | "
            f"消除纯滞后后残余 RMS={lag_rms:.2f}°"
        )
    else:
        print("  动态响应滞后  : 目标基本静止（world_tgt 波动 < 0.5°），跳过互相关滞后估计")

    print(
        f"  小 yaw (sm)   : 关节角=[{min(sm_js):+.1f}°, {max(sm_js):+.1f}°] | "
        f"ω=[{min(sm_ws):+.1f}, {max(sm_ws):+.1f}] °/s | "
        f"τ=[{min(sm_taus):+.2f}, {max(sm_taus):+.2f}] N·m | 过零={sm_flips:.1f}/s | 饱和={sm_sat_pct:.1f}%"
    )
    print(
        f"  大 yaw (big)  : 关节角跨度={max(bj_u) - min(bj_u):.1f}° | "
        f"τ=[{min(big_taus):+.2f}, {max(big_taus):+.2f}] N·m | 过零={big_flips:.1f}/s"
    )

    if rx_events:
        print(f"  日志 vision: rx 事件: 共 {len(rx_events)} 条（最近 seq={rx_events[-1][0]}, mode={rx_events[-1][1]}）")

    # 时间线抽样（约 16 个桶）
    buckets = min(16, max(4, n // 200))
    step = max(1, n // buckets)
    has_shm = len(cmds) > 0
    print("\n【三、对齐时间线】")
    if has_shm:
        print(
            f"{'时间':>5}  {'world_tgt':>9}  {'imu_yaw':>8}  {'err':>6}  "
            f"{'sm_j':>7}  {'sm_w(°/s)':>9}  {'sm_tau':>7}  {'big_tau':>7}  {'vis_mode':>8}  {'vis_yaw(°)':>10}"
        )
    else:
        print(
            f"{'时间':>5}  {'world_tgt':>9}  {'imu_yaw':>8}  {'err':>6}  "
            f"{'sm_j':>7}  {'sm_w(°/s)':>9}  {'sm_tau':>7}  {'big_tau':>7}"
        )

    for idx in range(0, n, step):
        r = rows[idx]
        t_cur = (idx / n) * span_s
        e = wrap_deg(r.imu_yaw - r.world_tgt)
        base_col = (
            f"{t_cur:4.1f}s  {r.world_tgt:+9.2f}  {r.imu_yaw:+8.2f}  {e:+6.2f}  "
            f"{r.sm_j:+7.2f}  {r.sm_w * RAD_TO_DEG:+9.1f}  {r.sm_tau:+7.2f}  {r.big_tau:+7.2f}"
        )
        if has_shm:
            c = find_nearest_cmd(cmds, t_cur)
            if c is not None:
                print(f"{base_col}  {c.mode:8d}  {c.yaw * RAD_TO_DEG:+10.2f}")
            else:
                print(f"{base_col}       N/A         N/A")
        else:
            print(base_col)

    # 自动评估结论
    print("\n【四、跟踪诊断结论】")
    diags: list[str] = []
    if rms > 2.0:
        diags.append(f"世界角跟踪误差偏大 (RMS={rms:.2f}° > 2.0°)。")
    if lag_res is not None and lag_res[0] * (span_s * 1000.0 / n) > 30.0:
        diags.append(f"存在明显跟随滞后 (≈{lag_res[0] * (span_s * 1000.0 / n):.1f} ms)。")
    if sm_flips > 35.0:
        diags.append(f"小 yaw 力矩过零频率较高 ({sm_flips:.1f}/s)，存在轻微高频抖振。")
    if sm_sat_pct > 5.0:
        diags.append(f"小 yaw 力矩饱和占比 {sm_sat_pct:.1f}% (>5%)。")

    if diags:
        for d in diags:
            print(f"  ! {d}")
    else:
        print("  ✓ Yaw 跟踪误差、响应滞后与力矩平滑性均处于正常范围。")
    print("=" * 86)


def main() -> int:
    ap = argparse.ArgumentParser(description="Yaw 跟踪效果与视觉下发数据只读分析")
    ap.add_argument("--dur", type=float, default=15.0, help="采集时长（秒，默认 15.0）")
    ap.add_argument("--poll-us", type=float, default=500.0, help="视觉 SHM 轮询间隔（微秒，默认 500）")
    ap.add_argument("--sock", default="/tmp/dust.sock", help="IPC 套接字路径")
    ap.add_argument("--log", default="/tmp/dust.log", help="日志文件路径")
    ap.add_argument("--shm", default="/dev/shm/dust_vision_mailbox", help="视觉共享内存路径")
    ap.add_argument("--no-shm", action="store_true", help="禁用 SHM 视觉下发轮询")
    ap.add_argument("--analyze-only", type=int, default=None, metavar="LINE", help="仅离线分析已有日志（从指定行起）")
    ap.add_argument("--dry-run", action="store_true", help="只预览采集计划，不连接不动作")
    args = ap.parse_args()

    if args.dry_run:
        print(
            f"[dry-run] 只读观测模式（不发控制指令）: sock={args.sock}, log={args.log}, "
            f"shm={'disabled' if args.no_shm else args.shm}, dur={args.dur:.1f}s"
        )
        print("[dry-run] 1. log on gimbal_yaw")
        print(f"[dry-run] 2. 同时只读轮询 vision_to_robot ({args.poll_us:.0f} µs) 持续 {args.dur:.1f}s")
        print("[dry-run] 3. log off")
        return 0

    if not os.path.isfile(args.log):
        print(f"!! 找不到日志文件 {args.log}", file=sys.stderr)
        return 1

    cmds: list[VisionCmdRow] = []
    if args.analyze_only is not None:
        start_line = args.analyze_only
        print(f"离线分析 {args.log}（第 {start_line} 行起）…")
    else:
        shm = ReadOnlyShmWatcher(args.shm)
        if not args.no_shm:
            if shm.open():
                print(f"已只读连接视觉共享内存: {args.shm}")
            else:
                print(f"提示: 跳过视觉 SHM 采集（{shm.reason}），仅分析 gimbal_yaw 日志。")

        start_line = line_count(args.log)
        ipc: IpcSession | None = None
        try:
            ipc = IpcSession(args.sock, "yaw_vision_eval")
            ipc.send("log on gimbal_yaw")
            print(f"正在只读采集 {args.dur:.1f}s（gimbal_yaw + vision_to_robot，不发送任何控制指令）…")

            poll_s = max(0.0, args.poll_us * 1e-6)
            t0 = time.perf_counter()
            deadline = t0 + args.dur
            last_seq = -1
            while True:
                now = time.perf_counter()
                if now >= deadline:
                    break
                if shm.enabled:
                    c = shm.read_vision_cmd(now - t0)
                    if c is not None and c.seq != last_seq:
                        cmds.append(c)
                        last_seq = c.seq
                rem = deadline - time.perf_counter()
                if rem > 0:
                    time.sleep(min(poll_s, rem) if poll_s > 0 else 0.0)
        except KeyboardInterrupt:
            print("\n收到中止信号，正在关闭日志流并分析已采集数据…", file=sys.stderr)
        finally:
            if ipc is not None:
                try:
                    ipc.send("log off")
                except OSError:
                    pass
                ipc.close()
            shm.close()
        time.sleep(0.12)

    rows, rx_events = parse_logs(args.log, start_line)
    analyze_vision_cmds(cmds, args.dur)
    analyze_yaw_tracking(rows, cmds, rx_events, args.dur)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
