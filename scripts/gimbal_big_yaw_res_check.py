#!/usr/bin/env python3
"""大 yaw 震动 / 机械共振频谱诊断脚本。

开启 `gimbal_yaw` 日志流采集一段静止（或轻扰）数据，对 big_w / big_tau / big_j /
sm_w / imu_yaw 做频谱分析，判断：
  1) 是否存在窄带机械共振峰（给出主频 f_peak 与能量占比，可直接用于整定 notch_hz）
  2) 是控制环自激（big_tau 与 big_w 同频尖峰）还是大小 yaw / 整机耦合共振
  3) 是否为高频量化噪声放大（宽带高频毛刺 / 力矩高频翻转）

用法:
  ./scripts/gimbal_big_yaw_res_check.py
  ./scripts/gimbal_big_yaw_res_check.py --dur 10
  ./scripts/gimbal_big_yaw_res_check.py --analyze-only 100
"""

from __future__ import annotations

import argparse
import cmath
import math
import re
import socket
import statistics
import sys
import time
from pathlib import Path

ANSI_RE = re.compile(r"\x1b\[[0-9;?]*[A-Za-z]")
LINE_RE = re.compile(
    r"\bworld_tgt=([-+0-9.]+)\s+imu_yaw=([-+0-9.]+)\s+"
    r"big_j=([-+0-9.]+)\s+big_w=([-+0-9.]+)\s+big_tau=([-+0-9.]+)\s+"
    r"sm_j=([-+0-9.]+)\s+sm_w=([-+0-9.]+)\s+sm_tau=([-+0-9.]+)"
)


def send_cmds(sock_path: str, cmds: list[str], name: str = "big_yaw_res") -> None:
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as s:
        s.settimeout(2.0)
        s.connect(sock_path)
        s.sendall(f"req {name}\n".encode())
        ack = s.recv(1024).decode(errors="replace").strip()
        if not ack.startswith("OK"):
            raise RuntimeError(f"IPC 准入被拒绝: {ack}")
        for cmd in cmds:
            s.sendall((cmd + "\n").encode())
            time.sleep(0.02)
        s.sendall(b"bye\n")


def line_count(log_path: str) -> int:
    p = Path(log_path)
    if not p.exists():
        return 0
    with p.open("rb") as f:
        return sum(1 for _ in f)


def unwrap_deg(vals: list[float]) -> list[float]:
    if not vals:
        return []
    out = [vals[0]]
    for v in vals[1:]:
        d = (v - out[-1] + 180.0) % 360.0 - 180.0
        out.append(out[-1] + d)
    return out


def parse_logs(log_path: str, start_line: int) -> list[dict[str, float]]:
    rows: list[dict[str, float]] = []
    with Path(log_path).open("r", errors="replace") as f:
        for lineno, raw in enumerate(f, 1):
            if lineno < start_line:
                continue
            clean = ANSI_RE.sub("", raw)
            m = LINE_RE.search(clean)
            if not m:
                continue
            rows.append(
                {
                    "world_tgt": float(m.group(1)),
                    "imu_yaw": float(m.group(2)),
                    "big_j": float(m.group(3)),
                    "big_w": float(m.group(4)),
                    "big_tau": float(m.group(5)),
                    "sm_j": float(m.group(6)),
                    "sm_w": float(m.group(7)),
                    "sm_tau": float(m.group(8)),
                }
            )
    return rows


def compute_spectrum(sig: list[float], fs: float, max_freq: float = 80.0) -> tuple[list[float], list[float], list[complex]]:
    """去均值 + Hann 窗单边幅度谱；优先用 numpy.fft，否则用纯 Python 扫描 0.5~max_freq Hz。"""
    n = len(sig)
    mean_v = sum(sig) / n
    centered = [x - mean_v for x in sig]
    # Hann window
    win = [0.5 * (1.0 - math.cos(2.0 * math.pi * i / (n - 1))) for i in range(n)]
    win_sum = sum(win) or 1.0
    windowed = [centered[i] * win[i] for i in range(n)]

    try:
        import numpy as np  # type: ignore

        spec = np.fft.rfft(np.array(windowed, dtype=float))
        freqs = np.fft.rfftfreq(n, d=1.0 / fs)
        out_f: list[float] = []
        out_a: list[float] = []
        out_c: list[complex] = []
        for f_hz, c in zip(freqs, spec):
            if 0.5 <= f_hz <= max_freq:
                out_f.append(float(f_hz))
                out_a.append(2.0 * abs(complex(c)) / win_sum)
                out_c.append(complex(c))
        return out_f, out_a, out_c
    except ImportError:
        # 纯 Python 备选：步进 0.25 Hz（如样本很长先截最近 4000 帧控制耗时）
        if n > 4000:
            windowed = windowed[-4000:]
            n = len(windowed)
            win = [0.5 * (1.0 - math.cos(2.0 * math.pi * i / (n - 1))) for i in range(n)]
            win_sum = sum(win) or 1.0
            mean_v = sum(sig[-n:]) / n
            windowed = [(sig[-n + i] - mean_v) * win[i] for i in range(n)]

        out_f = []
        out_a = []
        out_c = []
        f_hz = 0.5
        while f_hz <= max_freq + 1e-9:
            w = -2.0 * math.pi * f_hz / fs
            acc = 0j
            for k, x in enumerate(windowed):
                acc += x * cmath.exp(1j * w * k)
            out_f.append(f_hz)
            out_a.append(2.0 * abs(acc) / win_sum)
            out_c.append(acc)
            f_hz += 0.25
        return out_f, out_a, out_c


def top_peaks(freqs: list[float], amps: list[float], k: int = 5, min_sep_hz: float = 1.5) -> list[tuple[float, float, float]]:
    """返回 [(freq_hz, amp, energy_ratio), ...]，按幅值降序并做邻域非极大抑制。"""
    if not freqs:
        return []
    total_e = sum(a * a for a in amps) or 1e-12
    # 找局部极大值
    cand: list[tuple[float, float]] = []
    for i in range(1, len(amps) - 1):
        if amps[i] >= amps[i - 1] and amps[i] >= amps[i + 1]:
            cand.append((amps[i], freqs[i]))
    if not cand:
        idx = max(range(len(amps)), key=lambda i: amps[i])
        cand = [(amps[idx], freqs[idx])]

    cand.sort(reverse=True)
    picked: list[tuple[float, float, float]] = []
    for amp, f_hz in cand:
        if any(abs(f_hz - pf) < min_sep_hz for pf, _, _ in picked):
            continue
        # 统计峰周围 ±1 Hz 能量占比
        band_e = sum(a * a for f, a in zip(freqs, amps) if abs(f - f_hz) <= 1.0)
        picked.append((f_hz, amp, band_e / total_e))
        if len(picked) >= k:
            break
    return picked


def main() -> int:
    ap = argparse.ArgumentParser(description="大 yaw 震动 / 机械共振频谱诊断")
    ap.add_argument("--dur", type=float, default=15.0, help="采集时长（秒，默认 15）")
    ap.add_argument("--sock", default="/tmp/dust.sock", help="IPC socket 路径")
    ap.add_argument("--log", default="/tmp/dust.log", help="日志文件路径")
    ap.add_argument("--max-freq", type=float, default=80.0, help="频谱上限 Hz（默认 80）")
    ap.add_argument("--analyze-only", type=int, default=0, help="跳过采集，直接从指定行号开始分析")
    args = ap.parse_args()

    if args.analyze_only > 0:
        start_line = args.analyze_only
        dur_actual = args.dur
        print(f"离线分析模式：{args.log} 第 {start_line} 行起…")
    else:
        start_line = line_count(args.log) + 1
        print(f"开始采集 {args.dur:.0f}s（gimbal_yaw，日志第 {start_line} 行起），请保持静止（或保持当前震动状态）…")
        send_cmds(args.sock, ["log on gimbal_yaw"])
        t0 = time.monotonic()
        try:
            time.sleep(args.dur)
        finally:
            dur_actual = max(time.monotonic() - t0, 0.1)
            try:
                send_cmds(args.sock, ["log off gimbal_yaw"])
            except Exception as e:
                print(f"[警告] 关闭日志流失败: {e}")
        print("日志流已关")

    rows = parse_logs(args.log, start_line)
    if len(rows) < 200:
        print(f"有效日志帧过少 ({len(rows)} 帧)，请确认 dust 正在运行且云台已使能。")
        return 1

    fs = len(rows) / dur_actual if args.analyze_only == 0 else 1000.0
    big_j = unwrap_deg([r["big_j"] for r in rows])
    big_w = [r["big_w"] for r in rows]
    big_tau = [r["big_tau"] for r in rows]
    sm_w = [r["sm_w"] for r in rows]
    sm_tau = [r["sm_tau"] for r in rows]
    imu_yaw = unwrap_deg([r["imu_yaw"] for r in rows])

    big_j_pp = max(big_j) - min(big_j)
    big_j_std = statistics.stdev(big_j)
    big_w_std = statistics.stdev(big_w)
    big_tau_std = statistics.stdev(big_tau)
    tau_flips = sum(1 for i in range(1, len(big_tau)) if big_tau[i] * big_tau[i - 1] < 0.0) / (len(rows) / fs)

    print(f"\n共采集 {len(rows)} 帧（采样率约 {fs:.0f} Hz）")
    print("=" * 78)
    print("1) 时域震动统计:")
    print(f"   big_j   : 均值={statistics.fmean(big_j):+.2f}° | 峰峰值={big_j_pp:.3f}° | std={big_j_std:.4f}°")
    print(f"   big_w   : 范围=[{min(big_w):+.3f}, {max(big_w):+.3f}] rad/s | std={big_w_std:.4f} rad/s")
    print(f"   big_tau : 范围=[{min(big_tau):+.3f}, {max(big_tau):+.3f}] N·m | std={big_tau_std:.4f} N·m | 过零翻转={tau_flips:.1f}/s")
    print(f"   sm_w    : std={statistics.stdev(sm_w):.4f} rad/s | sm_tau std={statistics.stdev(sm_tau):.4f} N·m")

    f_bw, a_bw, c_bw = compute_spectrum(big_w, fs, args.max_freq)
    f_bt, a_bt, c_bt = compute_spectrum(big_tau, fs, args.max_freq)
    f_sw, a_sw, _ = compute_spectrum(sm_w, fs, args.max_freq)
    f_iy, a_iy, _ = compute_spectrum(imu_yaw, fs, args.max_freq)

    pk_bw = top_peaks(f_bw, a_bw, 5)
    pk_bt = top_peaks(f_bt, a_bt, 5)
    pk_sw = top_peaks(f_sw, a_sw, 3)
    pk_iy = top_peaks(f_iy, a_iy, 3)

    print("\n2) 频谱主峰 Top-5（0.5 ~ {:.0f} Hz）:".format(args.max_freq))
    print("   big_w   : " + " | ".join(f"{f:5.2f}Hz ({a:.4f}, {e*100:4.1f}%)" for f, a, e in pk_bw))
    print("   big_tau : " + " | ".join(f"{f:5.2f}Hz ({a:.4f}, {e*100:4.1f}%)" for f, a, e in pk_bt))
    print("   sm_w    : " + " | ".join(f"{f:5.2f}Hz ({a:.4f}, {e*100:4.1f}%)" for f, a, e in pk_sw))
    print("   imu_yaw : " + " | ".join(f"{f:5.2f}Hz ({a:.4f}, {e*100:4.1f}%)" for f, a, e in pk_iy))

    print("\n3) 共振判定:")
    if pk_bw and pk_bt:
        f1_w, a1_w, e1_w = pk_bw[0]
        f1_t, a1_t, e1_t = pk_bt[0]
        idx_w = min(range(len(f_bw)), key=lambda i: abs(f_bw[i] - f1_w))
        idx_t = min(range(len(f_bt)), key=lambda i: abs(f_bt[i] - f1_w))
        phase_diff = math.degrees(cmath.phase(c_bt[idx_t]) - cmath.phase(c_bw[idx_w]))
        phase_diff = (phase_diff + 180.0) % 360.0 - 180.0

        same_freq = abs(f1_w - f1_t) <= 1.5
        narrow_band = (e1_w >= 0.25 or e1_t >= 0.25)
        sm_coupled = any(abs(f - f1_w) <= 1.5 and e >= 0.15 for f, _, e in pk_sw)

        if big_w_std < 0.02 and big_tau_std < 0.05:
            print("   当前采集段大 yaw 整体非常平稳（big_w std < 0.02 rad/s），未见明显震动。")
        elif same_freq and narrow_band:
            print(f"   >> 检测到明显窄带共振峰: f ≈ {f1_w:.2f} Hz（big_w 能量占 {e1_w*100:.1f}%, big_tau 能量占 {e1_t*100:.1f}%）")
            print(f"   >> 在 {f1_w:.2f} Hz 处 big_tau 相对 big_w 相位差 ≈ {phase_diff:+.1f}°")
            if sm_coupled:
                print(f"   >> sm_w 在 {f1_w:.2f} Hz 附近也存在同频峰，属于【大小 yaw / 云台结构耦合共振】。")
            else:
                print(f"   >> sm_w 未见明显同频尖峰，主要为【大 yaw 本身机械共振 / 控制环路在该频点自激】。")
            if abs(f1_w - 12.5) > 2.0:
                print(f"   >> 建议：当前 notch_hz=12.5 Hz 未对准主峰，可将 big_yaw notch_hz 调至 {f1_w:.1f} Hz 附近验证。")
            else:
                print(f"   >> 建议：主峰就在 12.5 Hz 附近，可适当减小 notch_q（拓宽陷波）或降低 omega_lpf_hz / kd。")
        else:
            print(f"   >> 未见单一主导窄带共振（big_w 主峰 {f1_w:.2f} Hz 占 {e1_w*100:.1f}%，big_tau 主峰 {f1_t:.2f} Hz 占 {e1_t*100:.1f}%）。")
            if tau_flips > 80.0:
                print(f"   >> big_tau 过零翻转高达 {tau_flips:.0f}/s，更偏向【高频量化噪声 / kd 放大或摩擦补偿过冲】。")
    print("=" * 78)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
