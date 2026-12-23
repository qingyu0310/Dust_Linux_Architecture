#!/usr/bin/env python3
"""上 Pitch 视觉自瞄跟踪效果与前馈数据只读分析脚本（不发任何控制指令）。

同时执行两路只读观测：
  1) 通过 /tmp/dust.sock 开启 `gimbal_pitch_up` 1 kHz DBG 日志流，采集目标角、
     IMU 俯仰角、电机位置、陀螺角速度、ESO 扰动 z3 与力矩；
  2) 只读映射 /dev/shm/dust_vision_mailbox（O_RDONLY），高频轮询视觉下发的
     `vision_to_robot`（mode, seq, pitch, pitch_vel, pitch_acc）。

用法：
  ./scripts/pitch_vision_track_eval.py                 # 默认只读采集 15.0 s 并自动分析
  ./scripts/pitch_vision_track_eval.py --dur 30.0
  ./scripts/pitch_vision_track_eval.py --analyze-only 100
  ./scripts/pitch_vision_track_eval.py --dry-run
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
PITCH_UP_RE = re.compile(
    r"\btarget=([-+0-9.]+)\s+now=([-+0-9.]+)\s+mpos=([-+0-9.]+)\s+"
    r"e_deg=([-+0-9.]+)\s+omega=([-+0-9.]+)\s+"
    r"gyro=([-+0-9.]+)/([-+0-9.]+)/([-+0-9.]+)\s+"
    r"z3=([-+0-9.]+)\s+torque=([-+0-9.]+)\s+tau_out=([-+0-9.]+)"
    r"(?:\s+st=\d+\s+dt=([-+0-9.]+))?"
)

SHM_VERSION = 0x48520003
SHM_REGION_SIZE = 88
CMD_SLOT_OFFSET = 48
CMD_SLOT_SIZE = 40
CMD_SLOT_FMT = "<IIB3Bffffff4x"  # seq, reserved, mode, res[3], yaw, yaw_vel, yaw_acc, pitch, pitch_vel, pitch_acc, pad(4)

RAD_TO_DEG = 57.29577951308232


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
class PitchRow:
    target: float
    now: float
    mpos: float
    gyro_y: float
    z3: float
    torque: float
    tau_out: float
    dt: float


@dataclass
class VisionCmdRow:
    t: float
    seq: int
    mode: int
    pitch: float
    pitch_vel: float
    pitch_acc: float


class IpcSession:
    def __init__(self, sock_path: str, name: str = "pitch_vision_eval") -> None:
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


def parse_logs(log_path: str, start_line: int) -> list[PitchRow]:
    rows: list[PitchRow] = []
    with Path(log_path).open("r", encoding="utf-8", errors="replace") as f:
        for idx, raw in enumerate(f, 1):
            if idx <= start_line:
                continue
            m = PITCH_UP_RE.search(ANSI_RE.sub("", raw))
            if m:
                rows.append(
                    PitchRow(
                        target=float(m.group(1)),
                        now=float(m.group(2)),
                        mpos=float(m.group(3)),
                        gyro_y=float(m.group(7)),
                        z3=float(m.group(9)),
                        torque=float(m.group(10)),
                        tau_out=float(m.group(11)),
                        dt=float(m.group(12)) if m.group(12) is not None else 0.001,
                    )
                )
    return rows


def estimate_lag_frames(tgts: list[float], nows: list[float], max_lag: int = 120) -> tuple[int, float] | None:
    n = len(tgts)
    if n < 200 or statistics.stdev(tgts) < 0.3:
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
            e = nows[i + lag] - tgts[i]
            sq += e * e
        rms = math.sqrt(sq / cnt)
        if rms < best_rms:
            best_rms = rms
            best_lag = lag
    return (best_lag, best_rms)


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


def analyze_vision_cmds(cmds: list[VisionCmdRow], dur_s: float) -> None:
    print("\n" + "=" * 92)
    print("【一、视觉下发 Pitch 数据 (vision_to_robot SHM 槽)】")
    if not cmds:
        print("  未读取到有效视觉下发帧（vision_to_robot.seq == 0）。")
        return

    modes = Counter(c.mode for c in cmds)
    mode_str = ", ".join(f"mode={k}:{v}帧" for k, v in sorted(modes.items()))

    if len(cmds) == 1:
        c = cmds[0]
        print(f"  仅捕获 1 帧 (seq={c.seq}, {mode_str})：pitch={c.pitch * RAD_TO_DEG:+.2f}°, pv={c.pitch_vel * RAD_TO_DEG:+.1f}°/s, pa={c.pitch_acc:+.2f} rad/s²")
        return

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

    print(f"  捕获 {len(cmds)} 帧（{elapsed:.2f} s）| 发布率 ≈ {pub_hz:.1f} Hz（漏帧 {skipped}）| 模式分布: {mode_str}")
    if dts_ms:
        s_dt = sorted(dts_ms)
        print(
            f"  下发间隔 Δt: mean={statistics.fmean(s_dt):.2f} ms, "
            f"min={s_dt[0]:.2f}, p50={percentile(s_dt, 0.5):.2f}, p95={percentile(s_dt, 0.95):.2f}, max={s_dt[-1]:.2f} ms"
        )

    active = [c for c in cmds if c.mode != 0]
    if active:
        ps_deg = [c.pitch * RAD_TO_DEG for c in active]
        pvs_deg = [c.pitch_vel * RAD_TO_DEG for c in active]
        pas = [c.pitch_acc for c in active]
        p_rms = math.sqrt(statistics.fmean(x * x for x in ps_deg))
        print(
            f"  接管帧 ({len(active)}/{len(cmds)}) pitch增量: [{min(ps_deg):+.2f}°, {max(ps_deg):+.2f}°] "
            f"(RMS={p_rms:.2f}°, std={statistics.stdev(ps_deg) if len(ps_deg) >= 2 else 0.0:.2f}°)"
        )
        print(
            f"  前馈 pitch_vel: [{min(pvs_deg):+.1f}, {max(pvs_deg):+.1f}] °/s | "
            f"pitch_acc: [{min(pas):+.2f}, {max(pas):+.2f}] rad/s²"
        )
    else:
        print(f"  全程处于 mode=0（视觉未接管；窗口 {dur_s:.1f}s）。")


def analyze_pitch_tracking(rows: list[PitchRow], cmds: list[VisionCmdRow], dur_s: float) -> None:
    print("\n" + "=" * 92)
    print("【二、上 Pitch 跟踪效果 (gimbal_pitch_up)】")
    if len(rows) < 20:
        print(f"  !! gimbal_pitch_up 样本不足（{len(rows)} 帧），请确认 dust_app 运行且 SA 已使能。")
        return

    n = len(rows)
    total_dt = sum(r.dt for r in rows if 0.0 < r.dt < 0.05)
    span_s = total_dt if total_dt > 0.1 else dur_s
    hz = n / span_s if span_s > 0 else 1000.0

    tgts = [r.target for r in rows]
    nows = [r.now for r in rows]
    mposs = [r.mpos for r in rows]
    errs = [nows[i] - tgts[i] for i in range(n)]
    abs_errs = sorted(abs(e) for e in errs)

    rms = math.sqrt(statistics.fmean(e * e for e in errs))
    mae = statistics.fmean(abs_errs)
    p95_err = percentile(abs_errs, 0.95)
    max_err = abs_errs[-1]
    err_std = statistics.stdev(errs)

    gys = [r.gyro_y * RAD_TO_DEG for r in rows]
    taus = [r.torque for r in rows]
    z3s = [r.z3 for r in rows]
    tau_flips = sum(1 for a, b in zip(taus, taus[1:]) if a * b < 0.0) / span_s
    sat_pct = sum(1 for t in taus if abs(t) >= 6.8) * 100.0 / n

    print(
        f"  采集 {n} 帧 ({span_s:.2f} s, ≈ {hz:.0f} Hz) | "
        f"target=[{min(tgts):+.2f}°, {max(tgts):+.2f}°] (跨度 {max(tgts)-min(tgts):.2f}°) | "
        f"imu_p=[{min(nows):+.2f}°, {max(nows):+.2f}°]"
    )
    print(
        f"  俯仰跟踪误差: RMS={rms:.2f}° | MAE={mae:.2f}° | p95={p95_err:.2f}° | "
        f"最大|误差|={max_err:.2f}° | std={err_std:.3f}°"
    )

    lag_res = estimate_lag_frames(tgts, nows)
    if lag_res is not None:
        lag_frames, lag_rms = lag_res
        lag_ms = lag_frames * (span_s * 1000.0 / n)
        print(
            f"  动态响应滞后: 最佳互相关滞后 ≈ {lag_ms:+.1f} ms ({lag_frames:+d} 帧) | "
            f"消除纯滞后后残余 RMS={lag_rms:.2f}°"
        )
    else:
        print("  动态响应滞后: 目标基本静止（target 波动 < 0.3°），跳过互相关滞后估计")

    print(
        f"  陀螺与力矩  : gyro_y=[{min(gys):+.1f}, {max(gys):+.1f}] °/s | "
        f"tau=[{min(taus):+.2f}, {max(taus):+.2f}] N·m | 过零={tau_flips:.1f}/s | 饱和={sat_pct:.1f}% | "
        f"z3=[{min(z3s):+.1f}, {max(z3s):+.1f}]"
    )

    buckets = min(16, max(4, n // 200))
    step = max(1, n // buckets)
    has_shm = len(cmds) > 0
    print("\n【三、对齐时间线】")
    if has_shm:
        print(
            f"{'时间':>5}  {'target':>7}  {'imu_p':>7}  {'err':>6}  {'mpos':>7}  "
            f"{'gy(°/s)':>8}  {'torque':>7}  {'z3':>6}  {'vis_m':>5}  {'vis_p(°)':>8}  {'vis_pv(°/s)':>11}"
        )
    else:
        print(
            f"{'时间':>5}  {'target':>7}  {'imu_p':>7}  {'err':>6}  {'mpos':>7}  "
            f"{'gy(°/s)':>8}  {'torque':>7}  {'z3':>6}"
        )

    for idx in range(0, n, step):
        r = rows[idx]
        t_cur = (idx / n) * span_s
        e = r.now - r.target
        base_col = (
            f"{t_cur:4.1f}s  {r.target:+7.2f}  {r.now:+7.2f}  {e:+6.2f}  {r.mpos:+7.2f}  "
            f"{r.gyro_y * RAD_TO_DEG:+8.1f}  {r.torque:+7.2f}  {r.z3:+6.1f}"
        )
        if has_shm:
            c = find_nearest_cmd(cmds, t_cur)
            if c is not None:
                print(f"{base_col}  {c.mode:5d}  {c.pitch * RAD_TO_DEG:+8.2f}  {c.pitch_vel * RAD_TO_DEG:+11.1f}")
            else:
                print(f"{base_col}    N/A       N/A          N/A")
        else:
            print(base_col)

    print("\n【四、跟踪诊断结论】")
    diags: list[str] = []
    if rms > 1.5:
        diags.append(f"Pitch 跟踪误差偏大 (RMS={rms:.2f}° > 1.5°)。")
    if lag_res is not None and lag_res[0] * (span_s * 1000.0 / n) > 25.0:
        diags.append(f"存在明显跟随滞后 (≈{lag_res[0] * (span_s * 1000.0 / n):.1f} ms)。")
    if tau_flips > 30.0:
        diags.append(f"力矩过零频率较高 ({tau_flips:.1f}/s)，注意高频抖振。")
    if sat_pct > 5.0:
        diags.append(f"力矩饱和占比 {sat_pct:.1f}% (>5%)。")
    if max(abs(x) for x in nows) > 18.5:
        diags.append(f"imu_p 接近 ±20° 软限位 ([{min(nows):+.1f}°, {max(nows):+.1f}°])。")

    if diags:
        for d in diags:
            print(f"  ! {d}")
    else:
        print("  ✓ Pitch 跟踪误差、响应滞后与力矩平滑性均处于正常范围。")
    print("=" * 92)


def main() -> int:
    ap = argparse.ArgumentParser(description="上 Pitch 视觉自瞄跟踪效果与前馈只读分析")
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
        print("[dry-run] 1. log on gimbal_pitch_up")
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
                print(f"提示: 跳过视觉 SHM 采集（{shm.reason}），仅分析 gimbal_pitch_up 日志。")

        start_line = line_count(args.log)
        ipc: IpcSession | None = None
        try:
            ipc = IpcSession(args.sock, "pitch_vision_eval")
            ipc.send("log on gimbal_pitch_up")
            print(f"正在只读采集 {args.dur:.1f}s（gimbal_pitch_up + vision_to_robot，不发送任何控制指令）…")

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

    rows = parse_logs(args.log, start_line)
    analyze_vision_cmds(cmds, args.dur)
    analyze_pitch_tracking(rows, cmds, args.dur)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
