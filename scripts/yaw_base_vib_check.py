#!/usr/bin/env python3
"""双 Yaw 底盘抵消震动与动态跟随只读诊断脚本（不发任何控制指令）。

采集 1 kHz `gimbal_yaw` 日志流，重建底盘世界角 `base = imu_yaw - big_j - sm_j`
与底盘角速度 `base_w = d(base)/dt`，分析：
  1) `base_w`、`big_w`、`big_tau`、`sm_w`、`sm_tau`、`imu_yaw` 的 1~100 Hz 频谱主峰
  2) `base_w` 噪声/高频毛刺 vs `big_tau` 的相关性（判断是否是 `delta_base` 微分噪声诱发震动）
  3) `-base_w` 到 `big_w` 的跟随滞后、幅值增益与超调量

用法：
  ./scripts/yaw_base_vib_check.py            # 默认采集 8.0 s
  ./scripts/yaw_base_vib_check.py --dur 12.0
  ./scripts/yaw_base_vib_check.py --dry-run
"""

from __future__ import annotations

import argparse
import os
import re
import socket
import sys
import time
from pathlib import Path

import numpy as np

ANSI_RE = re.compile(r"\x1b\[[0-9;?]*[A-Za-z]")
GIMBAL_YAW_RE = re.compile(
    r"\bworld_tgt=([-+0-9.]+)\s+imu_yaw=([-+0-9.]+)\s+"
    r"big_j=([-+0-9.]+)\s+big_w=([-+0-9.]+)\s+big_tau=([-+0-9.]+)\s+"
    r"sm_j=([-+0-9.]+)\s+sm_w=([-+0-9.]+)\s+sm_tau=([-+0-9.]+)"
)
DEG_TO_RAD = 0.017453292519943295


def wrap_deg(deg: float) -> float:
    return (deg + 180.0) % 360.0 - 180.0


def unwrap_deg(vals: list[float]) -> np.ndarray:
    if not vals:
        return np.array([], dtype=float)
    out = [vals[0]]
    for v in vals[1:]:
        out.append(out[-1] + wrap_deg(v - out[-1]))
    return np.array(out, dtype=float)


def line_count(path: str) -> int:
    p = Path(path)
    if not p.exists():
        return 0
    with p.open("rb") as f:
        return sum(1 for _ in f)


class IpcSession:
    def __init__(self, sock_path: str, name: str = "yaw_base_vib") -> None:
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


def top_peaks(x: np.ndarray, fs: float, fmin: float = 1.0, n: int = 4) -> str:
    dx = x - np.mean(x)
    spec = np.abs(np.fft.rfft(dx)) * 2.0 / len(dx)
    freqs = np.fft.rfftfreq(len(dx), d=1.0 / fs)
    mask = freqs >= fmin
    if not np.any(mask):
        return ""
    idx = np.argsort(spec[mask])[::-1][:n]
    return ", ".join(f"{freqs[mask][k]:.2f}Hz({spec[mask][k]:.3f})" for k in idx)


def xcorr_lag_ms(a: np.ndarray, b: np.ndarray, max_lag: int = 40) -> tuple[int, float]:
    sa, sb = np.std(a), np.std(b)
    if sa < 1e-9 or sb < 1e-9:
        return 0, 0.0
    na = (a - np.mean(a)) / sa
    nb = (b - np.mean(b)) / sb
    best_l, best_r = 0, -2.0
    for l in range(-max_lag, max_lag + 1):
        if l >= 0:
            r = float(np.mean(na[: len(na) - l] * nb[l:]))
        else:
            r = float(np.mean(na[-l:] * nb[: len(nb) + l]))
        if r > best_r:
            best_r, best_l = r, l
    return best_l, best_r


def main() -> int:
    ap = argparse.ArgumentParser(description="双 Yaw 底盘抵消震动只读诊断")
    ap.add_argument("--dur", type=float, default=8.0, help="采集时长 s（默认 8.0）")
    ap.add_argument("--sock", default="/tmp/dust.sock")
    ap.add_argument("--log", default="/tmp/dust.log")
    ap.add_argument("--dry-run", action="store_true")
    args = ap.parse_args()

    if args.dry_run:
        print(f"[dry-run] 只读采集 {args.dur:.1f}s gimbal_yaw，重建 base=imu_yaw-big_j-sm_j 并分析震动谱与抵消跟随")
        return 0

    if not os.path.isfile(args.log):
        print(f"!! 找不到 {args.log}", file=sys.stderr)
        return 1

    start_line = line_count(args.log)
    ipc = IpcSession(args.sock)
    try:
        ipc.send("log on gimbal_yaw")
        print(f"正在只读采集 {args.dur:.1f}s（gimbal_yaw 1 kHz，请在此期间转底盘或拨杆）…")
        time.sleep(args.dur)
    except KeyboardInterrupt:
        print("\n提前结束采集，分析已有数据…", file=sys.stderr)
    finally:
        try:
            ipc.send("log off")
        except OSError:
            pass
        ipc.close()
    time.sleep(0.12)

    cols: list[list[float]] = []
    with open(args.log, "r", encoding="utf-8", errors="replace") as f:
        for i, raw in enumerate(f):
            if i < start_line:
                continue
            m = GIMBAL_YAW_RE.search(ANSI_RE.sub("", raw))
            if m:
                cols.append([float(g) for g in m.groups()])

    if len(cols) < 200:
        print(f"!! 有效帧不足 ({len(cols)})", file=sys.stderr)
        return 1

    arr = np.array(cols, dtype=float)
    fs = len(arr) / args.dur
    dt = 1.0 / fs
    tgt = unwrap_deg(arr[:, 0].tolist())
    imu = unwrap_deg(arr[:, 1].tolist())
    big_j = arr[:, 2]
    big_w = arr[:, 3]
    big_tau = arr[:, 4]
    sm_j = arr[:, 5]
    sm_w = arr[:, 6]
    sm_tau = arr[:, 7]

    base_deg = unwrap_deg([wrap_deg(i - b - s) for i, b, s in zip(arr[:, 1], big_j, sm_j)])
    base_w = np.gradient(base_deg * DEG_TO_RAD, dt)

    print("\n" + "=" * 88)
    print(f"【一、时域统计】({len(arr)} 帧, ≈ {fs:.1f} Hz)")
    print(f"  base_w   : [{base_w.min():+6.2f}, {base_w.max():+6.2f}] rad/s (std={base_w.std():.3f})")
    print(f"  big_w    : [{big_w.min():+6.2f}, {big_w.max():+6.2f}] rad/s (std={big_w.std():.3f})")
    print(f"  big_tau  : [{big_tau.min():+6.2f}, {big_tau.max():+6.2f}] N·m   (std={big_tau.std():.3f})")
    print(f"  sm_j     : [{sm_j.min():+6.2f}, {sm_j.max():+6.2f}] deg   (std={sm_j.std():.3f})")
    print(f"  sm_tau   : [{sm_tau.min():+6.2f}, {sm_tau.max():+6.2f}] N·m   (std={sm_tau.std():.3f})")
    err = tgt - imu
    print(f"  world_err: RMS={np.sqrt(np.mean(err**2)):.3f}°, max={np.abs(err).max():.3f}°")

    print("\n【二、1~100 Hz 频谱主峰 (定位震动源)】")
    for name, sig in [
        ("base_w", base_w),
        ("big_w", big_w),
        ("big_tau", big_tau),
        ("sm_w", sm_w),
        ("sm_tau", sm_tau),
        ("imu_yaw", imu),
    ]:
        print(f"  {name:8s}: {top_peaks(sig, fs)}")

    print("\n【三、底盘抵消跟随与噪声耦合】")
    lag_bw, r_bw = xcorr_lag_ms(-base_w, big_w)
    lag_bt, r_bt = xcorr_lag_ms(-base_w, big_tau)
    print(f"  -base_w -> big_w   : lag={lag_bw:+d} ms (r={r_bw:+.3f})")
    print(f"  -base_w -> big_tau : lag={lag_bt:+d} ms (r={r_bt:+.3f})")
    print("=" * 88)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
