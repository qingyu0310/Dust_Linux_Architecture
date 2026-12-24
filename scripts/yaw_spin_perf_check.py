#!/usr/bin/env python3
"""不同底盘转速下大/小 Yaw 性能与顺逆转对称性测试脚本。

在每个底盘自转速度（默认 0, 2, 4, 6, 8 rad/s）下依次执行：
  1) 稳态锁世界角（hold）：统计 world_err RMS/Max、sm_j 拖偏均值、big_tau 均值与 >5 Hz 震动主峰
  2) 正/反 ±15° 世界角阶跃（顺转 vs 逆转）：对比到位时间、超调量、sm_tau 峰值与 big_tau 峰值

结束或异常中断时强制 `var set chassis_w 0.00` 停车。
注意：运行前需遥控 `SA` 总开关开启，且 `Switch::Nav` 在 `Up` 档（底盘才响应 `chassis_w`）。

用法：
  ./scripts/yaw_spin_perf_check.py --dry-run
  ./scripts/yaw_spin_perf_check.py
  ./scripts/yaw_spin_perf_check.py --speeds 0,3,6,8 --both-dirs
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
    def __init__(self, sock_path: str, name: str = "yaw_spin_perf") -> None:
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


def read_yaw_segment(log_path: str, start_line: int) -> np.ndarray:
    rows: list[list[float]] = []
    with open(log_path, "r", encoding="utf-8", errors="replace") as f:
        for i, raw in enumerate(f):
            if i < start_line:
                continue
            m = GIMBAL_YAW_RE.search(ANSI_RE.sub("", raw))
            if m:
                rows.append([float(g) for g in m.groups()])
    return np.array(rows, dtype=float) if rows else np.empty((0, 8), dtype=float)


def hf_peak(sig: np.ndarray, fs: float, fmin: float = 5.0) -> tuple[float, float]:
    if len(sig) < 64:
        return 0.0, 0.0
    dx = sig - np.mean(sig)
    spec = np.abs(np.fft.rfft(dx)) * 2.0 / len(dx)
    freqs = np.fft.rfftfreq(len(dx), d=1.0 / fs)
    mask = freqs >= fmin
    if not np.any(mask):
        return 0.0, 0.0
    k = int(np.flatnonzero(mask)[np.argmax(spec[mask])])
    return float(freqs[k]), float(spec[k])


def analyze_step(arr: np.ndarray, target_deg: float, step_sign: float, fs: float) -> tuple[float, float, float, float]:
    """返回 (settle_ms, overshoot_deg, sm_tau_peak, big_tau_peak)."""
    if len(arr) < 20:
        return 0.0, 0.0, 0.0, 0.0
    imu = arr[:, 1]
    err = np.array([wrap_deg(target_deg - x) for x in imu], dtype=float)
    abs_err = np.abs(err)
    reached = np.flatnonzero(abs_err <= 2.0)
    settle_ms = float(reached[0]) / fs * 1000.0 if len(reached) > 0 else float(len(arr)) / fs * 1000.0
    signed_overshoot = np.array([-wrap_deg(x - target_deg) * (-step_sign) for x in imu], dtype=float)
    overshoot = float(max(0.0, np.max(signed_overshoot)))
    sm_pk = float(np.max(np.abs(arr[:, 7])))
    big_pk = float(np.max(np.abs(arr[:, 4])))
    return settle_ms, overshoot, sm_pk, big_pk


def main() -> int:
    ap = argparse.ArgumentParser(description="不同底盘转速下大小 Yaw 性能与顺逆转对称性测试")
    ap.add_argument("--speeds", default="0,4,8,12,16", help="底盘转速幅值序列 rad/s")
    ap.add_argument("--both-dirs", action="store_true", help="正/反两向底盘转速都测")
    ap.add_argument("--settle", type=float, default=1.2, help="变速后稳态等待 s")
    ap.add_argument("--hold-dur", type=float, default=1.8, help="稳态保持采集 s")
    ap.add_argument("--step-deg", type=float, default=15.0, help="正/反测试阶跃幅值 度")
    ap.add_argument("--step-dur", type=float, default=0.9, help="单次阶跃采集 s")
    ap.add_argument("--sock", default="/tmp/dust.sock")
    ap.add_argument("--log", default="/tmp/dust.log")
    ap.add_argument("--dry-run", action="store_true")
    args = ap.parse_args()

    raw_speeds = [float(s.strip()) for s in args.speeds.split(",") if s.strip()]
    speeds: list[float] = []
    for w in raw_speeds:
        speeds.append(w)
        if args.both_dirs and abs(w) > 1e-6:
            speeds.append(-w)

    if args.dry_run:
        print(
            f"[dry-run] 测试转速={speeds} rad/s, settle={args.settle}s, hold={args.hold_dur}s, "
            f"step=±{args.step_deg}° ({args.step_dur}s/段), 结束停止 chassis_w=0.00"
        )
        return 0

    if not os.path.isfile(args.log):
        print(f"!! 找不到 {args.log}", file=sys.stderr)
        return 1

    ipc = IpcSession(args.sock)
    results: list[dict[str, float]] = []
    try:
        # 读取当前基准 world_tgt
        s0 = line_count(args.log)
        ipc.send("log on gimbal_yaw")
        time.sleep(0.25)
        ipc.send("log off")
        time.sleep(0.08)
        init_arr = read_yaw_segment(args.log, s0)
        if len(init_arr) == 0:
            print("!! 未读到 gimbal_yaw 数据，请确认 dust_app 正在运行", file=sys.stderr)
            return 1
        base_tgt = float(init_arr[-1, 0])
        print(f"基准世界角 world_tgt = {base_tgt:+.2f}°")

        for w in speeds:
            print(f"\n>>> 测试 chassis_w = {w:+.2f} rad/s …")
            ipc.send(f"var set chassis_w {w:.3f}")
            time.sleep(args.settle)

            # 1) 稳态保持
            l_hold = line_count(args.log)
            ipc.send("log on gimbal_yaw")
            time.sleep(args.hold_dur)
            ipc.send("log off")
            time.sleep(0.08)
            hold = read_yaw_segment(args.log, l_hold)
            if len(hold) < 50:
                print("  !! 稳态段采集帧数不足，跳过")
                continue
            fs = len(hold) / args.hold_dur
            err = np.array([wrap_deg(t - i) for t, i in zip(hold[:, 0], hold[:, 1])], dtype=float)
            err_rms = float(np.sqrt(np.mean(err ** 2)))
            err_max = float(np.max(np.abs(err)))
            sm_mean = float(np.mean(hold[:, 5]))
            sm_max = float(np.max(np.abs(hold[:, 5])))
            big_w_mean = float(np.mean(hold[:, 3]))
            big_tau_mean = float(np.mean(hold[:, 4]))
            f_vib, a_vib = hf_peak(hold[:, 4], fs, 5.0)

            if err_rms > 8.0 or sm_max > 43.5:
                print(f"  !! 保护触发 (RMS={err_rms:.2f}°, |sm_j|max={sm_max:.1f}°)，提前停止")
                break

            # 2) +step_deg 阶跃
            t_pos = wrap_deg(base_tgt + args.step_deg)
            l_pos = line_count(args.log)
            ipc.send("log on gimbal_yaw")
            ipc.send(f"var set gimbal_target_big_yaw {t_pos:.3f}")
            time.sleep(args.step_dur)
            ipc.send("log off")
            time.sleep(0.08)
            arr_pos = read_yaw_segment(args.log, l_pos)
            ms_p, ov_p, sm_p, big_p = analyze_step(arr_pos, t_pos, +1.0, len(arr_pos) / args.step_dur if len(arr_pos) else 950.0)

            # 3) 回到 base_tgt 后做 -step_deg 阶跃
            ipc.send(f"var set gimbal_target_big_yaw {base_tgt:.3f}")
            time.sleep(args.step_dur)
            t_neg = wrap_deg(base_tgt - args.step_deg)
            l_neg = line_count(args.log)
            ipc.send("log on gimbal_yaw")
            ipc.send(f"var set gimbal_target_big_yaw {t_neg:.3f}")
            time.sleep(args.step_dur)
            ipc.send("log off")
            time.sleep(0.08)
            arr_neg = read_yaw_segment(args.log, l_neg)
            ms_n, ov_n, sm_n, big_n = analyze_step(arr_neg, t_neg, -1.0, len(arr_neg) / args.step_dur if len(arr_neg) else 950.0)

            ipc.send(f"var set gimbal_target_big_yaw {base_tgt:.3f}")
            time.sleep(0.6)

            results.append({
                "w": w,
                "big_w": big_w_mean,
                "big_tau": big_tau_mean,
                "sm_mean": sm_mean,
                "sm_max": sm_max,
                "rms": err_rms,
                "max": err_max,
                "f_vib": f_vib,
                "a_vib": a_vib,
                "ms_p": ms_p,
                "ov_p": ov_p,
                "sm_p": sm_p,
                "ms_n": ms_n,
                "ov_n": ov_n,
                "sm_n": sm_n,
            })
    except KeyboardInterrupt:
        print("\n收到中断信号，正在停车…", file=sys.stderr)
    finally:
        try:
            ipc.send("var set chassis_w 0.00")
            ipc.send("log off")
        except OSError:
            pass
        ipc.close()

    print("\n" + "=" * 108)
    print("【不同底盘转速下大/小 Yaw 性能汇总】")
    print(
        "chassis_w   big_w  big_tau   sm_j均值  |sm_j|max  RMS(°)  Max(°)  >5Hz震动(big_tau)  "
        "+15°(ms/超调/smτ)   -15°(ms/超调/smτ)"
    )
    for r in results:
        print(
            f"{r['w']:+8.2f}  {r['big_w']:+6.2f}  {r['big_tau']:+7.2f}  {r['sm_mean']:+7.2f}°  "
            f"{r['sm_max']:7.2f}°  {r['rms']:6.3f}  {r['max']:6.3f}  "
            f"{r['f_vib']:5.1f}Hz({r['a_vib']:.2f}Nm)   "
            f"{r['ms_p']:4.0f}/{r['ov_p']:4.1f}°/{r['sm_p']:4.2f}Nm   "
            f"{r['ms_n']:4.0f}/{r['ov_n']:4.1f}°/{r['sm_n']:4.2f}Nm"
        )
    print("=" * 108)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
