#!/usr/bin/env python3
"""大小 Yaw 对底盘突然启动/急停（0 -> w_spin -> 0）的抗扰性能测试脚本。

测试流程：
  1) 静止基线 (chassis_w = 0.00, 默认 0.8s)
  2) 突然启动 (chassis_w = +w_spin, 默认 2.0s)
  3) 突然急停 (chassis_w = 0.00, 默认 1.5s)
  若加 --both-dirs，再测一次反向 -w_spin。

统计输出：
  - 启动/急停两段的世界角最大误差 Max|err|、RMS 误差、恢复到 <=0.5° 的稳定时间
  - 小 Yaw 最大瞬态偏摆 Δsm_j 与峰值力矩 sm_tau
  - 大 Yaw 速度上升时间、超调量与峰值力矩 big_tau
  - 对齐时间线（每 0.2s 一行）

注意：运行前需遥控 SA 开启且 Switch::Nav 在 Up 档；结束/中断自动 `chassis_w=0.00` 停车。

用法：
  ./scripts/yaw_spin_step_eval.py --dry-run
  ./scripts/yaw_spin_step_eval.py --w-spin 5.0
  ./scripts/yaw_spin_step_eval.py --w-spin 6.0 --both-dirs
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


def wrap_deg(deg: float) -> float:
    return (deg + 180.0) % 360.0 - 180.0


def line_count(path: str) -> int:
    p = Path(path)
    if not p.exists():
        return 0
    with p.open("rb") as f:
        return sum(1 for _ in f)


class IpcSession:
    def __init__(self, sock_path: str, name: str = "yaw_spin_step") -> None:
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


def read_yaw_rows(log_path: str, start_line: int) -> np.ndarray:
    rows: list[list[float]] = []
    with open(log_path, "r", encoding="utf-8", errors="replace") as f:
        for i, raw in enumerate(f):
            if i < start_line:
                continue
            m = GIMBAL_YAW_RE.search(ANSI_RE.sub("", raw))
            if m:
                rows.append([float(g) for g in m.groups()])
    return np.array(rows, dtype=float) if rows else np.empty((0, 8), dtype=float)


def analyze_phase(arr: np.ndarray, fs: float, label: str, is_spin: bool) -> None:
    if len(arr) < 30:
        print(f"  [{label}] 帧数不足 ({len(arr)})")
        return
    err = np.array([wrap_deg(t - i) for t, i in zip(arr[:, 0], arr[:, 1])], dtype=float)
    rms = float(np.sqrt(np.mean(err ** 2)))
    max_e = float(np.max(np.abs(err)))
    # 恢复到 <=0.5° 且之后不再超过 0.5° 的稳定时间
    bad = np.flatnonzero(np.abs(err) > 0.5)
    settle_ms = float(bad[-1] + 1) / fs * 1000.0 if len(bad) > 0 else 0.0

    sm_j = arr[:, 5]
    sm_swing = float(np.max(sm_j) - np.min(sm_j))
    sm_tau_pk = float(np.max(np.abs(arr[:, 7])))
    big_tau_pk = float(np.max(np.abs(arr[:, 4])))
    big_w = arr[:, 3]

    extra = ""
    if is_spin:
        steady_bw = float(np.mean(big_w[-max(50, len(big_w) // 4) :]))
        if abs(steady_bw) > 0.1:
            sign = 1.0 if steady_bw > 0 else -1.0
            bw_s = big_w * sign
            st_s = abs(steady_bw)
            reached = np.flatnonzero(bw_s >= 0.9 * st_s)
            rise_ms = float(reached[0]) / fs * 1000.0 if len(reached) > 0 else float(len(bw_s)) / fs * 1000.0
            ov = max(0.0, float(np.max(bw_s)) - st_s)
            extra = f" | big_w稳态={steady_bw:+.2f}, 上升={rise_ms:.0f}ms, 超调={ov:.2f} rad/s"

    print(
        f"  [{label}] err RMS={rms:.3f}°, Max={max_e:.3f}°, 稳态(<0.5°)={settle_ms:.0f}ms | "
        f"Δsm_j={sm_swing:.2f}° ([{sm_j.min():+.1f},{sm_j.max():+.1f}]°) | "
        f"峰值τ: sm={sm_tau_pk:.2f}, big={big_tau_pk:.2f} N·m{extra}"
    )


def run_once(ipc: IpcSession, log_path: str, w_spin: float, rest: float, spin_dur: float, stop_dur: float) -> None:
    print(f"\n>>> 测试底盘突然启动/急停: 0 -> {w_spin:+.2f} -> 0 rad/s …")
    ipc.send("var set chassis_w 0.00")
    time.sleep(0.3)

    s_line = line_count(log_path)
    ipc.send("log on gimbal_yaw")
    time.sleep(rest)
    ipc.send(f"var set chassis_w {w_spin:.3f}")
    time.sleep(spin_dur)
    ipc.send("var set chassis_w 0.00")
    time.sleep(stop_dur)
    ipc.send("log off")
    time.sleep(0.12)

    arr = read_yaw_rows(log_path, s_line)
    total_s = rest + spin_dur + stop_dur
    if len(arr) < 100:
        print(f"!! 采集帧数不足 ({len(arr)})", file=sys.stderr)
        return

    fs = len(arr) / total_s
    i1 = int(rest * fs)
    i2 = int((rest + spin_dur) * fs)

    print("=" * 98)
    print(f"【底盘突然启动响应 (0 -> {w_spin:+.2f} -> 0 rad/s)】({len(arr)} 帧, ≈ {fs:.1f} Hz)")
    analyze_phase(arr[:i1], fs, "静止基线", False)
    analyze_phase(arr[i1:i2], fs, f"启动({w_spin:+.1f})", True)
    analyze_phase(arr[i2:], fs, "急停(->0)", False)

    print("\n【对齐时间线 (每 0.2s)】")
    print("   时间    阶段      err(°)   big_w(rad/s)   big_tau(Nm)   sm_j(°)   sm_w(rad/s)   sm_tau(Nm)")
    step = max(1, int(0.2 * fs))
    for k in range(0, len(arr), step):
        r = arr[k]
        t = k / fs
        tag = "静止" if k < i1 else ("自转" if k < i2 else "急停")
        e = wrap_deg(r[0] - r[1])
        print(
            f"  {t:4.1f}s    {tag}    {e:+7.2f}     {r[3]:+8.2f}     {r[4]:+9.2f}   {r[5]:+7.2f}      {r[6]:+8.2f}    {r[7]:+8.2f}"
        )
    print("=" * 98)


def main() -> int:
    ap = argparse.ArgumentParser(description="大小 Yaw 对底盘突然启动/急停的性能测试")
    ap.add_argument("--w-spin", type=float, default=5.0, help="目标底盘角速度 rad/s（默认 5.0）")
    ap.add_argument("--both-dirs", action="store_true", help="正/反两向都测")
    ap.add_argument("--rest", type=float, default=0.8, help="启动前静止基线时长 s")
    ap.add_argument("--spin-dur", type=float, default=2.0, help="自转保持时长 s")
    ap.add_argument("--stop-dur", type=float, default=1.5, help="急停保持时长 s")
    ap.add_argument("--sock", default="/tmp/dust.sock")
    ap.add_argument("--log", default="/tmp/dust.log")
    ap.add_argument("--dry-run", action="store_true")
    args = ap.parse_args()

    dirs = [args.w_spin, -args.w_spin] if args.both_dirs else [args.w_spin]
    if args.dry_run:
        print(
            f"[dry-run] 方向={dirs} rad/s, rest={args.rest}s, spin={args.spin_dur}s, "
            f"stop={args.stop_dur}s, 结束停止 chassis_w=0.00"
        )
        return 0

    if not os.path.isfile(args.log):
        print(f"!! 找不到 {args.log}", file=sys.stderr)
        return 1

    ipc = IpcSession(args.sock)
    try:
        for w in dirs:
            run_once(ipc, args.log, w, args.rest, args.spin_dur, args.stop_dur)
    except KeyboardInterrupt:
        print("\n收到中断信号，正在停车…", file=sys.stderr)
    finally:
        try:
            ipc.send("var set chassis_w 0.00")
            ipc.send("log off")
        except OSError:
            pass
        ipc.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
