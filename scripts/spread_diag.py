#!/usr/bin/env python3
"""测弹道散布一键诊断脚本（只开一个统一日志流 `spread_diag`，同一拍读取全部参数）。

覆盖内容：大 yaw / 小 yaw / 上 pitch / 下 pitch / IMU 姿态与 |a| / 摩擦轮与拨弹 / 视觉指令。

用法：
    ./scripts/spread_diag.py            # 默认采集 10s，出完整报告
    ./scripts/spread_diag.py --dur 0    # 持续采集，按 Ctrl+C 结束并出报告
    ./scripts/spread_diag.py --offline  # 离线分析 /tmp/dust.log
"""

import argparse
import math
import os
import re
import socket
import statistics
import sys
import time

SOCK_DEFAULT = "/tmp/dust.sock"
LOG_DEFAULT = "/tmp/dust.log"
STREAM = "spread_diag"

ANSI_RE = re.compile(r"\x1b\[[0-9;]*[A-Za-z]")
KV_RE = re.compile(r"([a-zA-Z_][a-zA-Z0-9_]*)=(-?\d+(?:\.\d+)?)")
TRIPLE_RE = re.compile(r"\b(fw|fc)=(-?\d+(?:\.\d+)?)/(-?\d+(?:\.\d+)?)/(-?\d+(?:\.\d+)?)")


def send_shell(sock_path, commands, name="spread_diag"):
    try:
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as sock:
            sock.settimeout(2.0)
            sock.connect(sock_path)
            sock.sendall(f"req {name}\n".encode())
            ack = sock.recv(1024).decode(errors="replace").strip()
            if not ack.startswith("OK"):
                print(f"!! 接管 shell 失败：{ack}", file=sys.stderr)
                return False
            for cmd in commands:
                sock.sendall((cmd + "\n").encode())
            sock.sendall(b"bye\n")
            sock.shutdown(socket.SHUT_WR)
            while sock.recv(4096):
                pass
        return True
    except OSError as error:
        print(f"!! 连接 {sock_path} 失败：{error}", file=sys.stderr)
        return False


def count_lines(path):
    try:
        with open(path, "r", encoding="utf-8", errors="replace") as handle:
            return sum(1 for _ in handle)
    except OSError:
        return 0


def parse_rows(path, start_line=1):
    rows = []
    with open(path, "r", encoding="utf-8", errors="replace") as handle:
        for idx, raw in enumerate(handle, start=1):
            if idx < start_line:
                continue
            line = ANSI_RE.sub("", raw)
            if "bj=" not in line or "utau=" not in line or "fw=" not in line:
                continue
            f = {k: float(v) for k, v in KV_RE.findall(line)}
            for m in TRIPLE_RE.finditer(line):
                key = m.group(1)
                f[f"{key}0"] = float(m.group(2))
                f[f"{key}1"] = float(m.group(3))
                f[f"{key}f"] = float(m.group(4))
            if all(k in f for k in ("dt", "bj", "bw", "bt", "sj", "sw", "st", "up", "um", "uw", "utau", "uto", "dp", "dw", "dtau", "iy", "ir", "an", "fw0", "fw1", "fwf", "fc0", "fc1", "fcf")):
                if 0.0 < f["dt"] <= 0.05:
                    rows.append(f)
    return rows


def rms(vals):
    return math.sqrt(sum(v * v for v in vals) / len(vals)) if vals else 0.0


def top_freq(values, fs, f_min=1.0, f_max=250.0):
    n = len(values)
    if n < 64 or fs <= 2.0:
        return None
    if n > 1024:
        values = values[-1024:]
        n = 1024
    mean = sum(values) / n
    win = [0.5 - 0.5 * math.cos(2.0 * math.pi * i / (n - 1)) for i in range(n)]
    wsum = sum(win)
    x = [(values[i] - mean) * win[i] for i in range(n)]
    if sum(v * v for v in x) < 1e-12:
        return None
    df = fs / n
    k_min = max(1, int(math.ceil(f_min / df)))
    k_max = min(n // 2 - 1, int(math.floor(min(f_max, fs * 0.45) / df)))
    if k_max <= k_min:
        return None
    step = max(1, (k_max - k_min) // 180)
    best = None
    for k in range(k_min, k_max + 1, step):
        w = 2.0 * math.pi * k / n
        c = 2.0 * math.cos(w)
        s1 = s2 = 0.0
        for v in x:
            s0 = v + c * s1 - s2
            s2 = s1
            s1 = s0
        amp = 2.0 * math.hypot(s1 - s2 * math.cos(w), s2 * math.sin(w)) / max(wsum, 1e-6)
        if best is None or amp > best[1]:
            best = (k * df, amp)
    return best


def fmt_peak(peak, unit):
    return f"{peak[0]:.1f}Hz({peak[1]:.3f}{unit})" if peak and peak[1] > 1e-4 else "无"


def main():
    parser = argparse.ArgumentParser(description="测弹道散布一键诊断（单日志流 spread_diag）")
    parser.add_argument("--dur", type=float, default=10.0, help="采集时长 s（默认 10s；0=持续到 Ctrl+C）")
    parser.add_argument("-p", "--sock", default=SOCK_DEFAULT)
    parser.add_argument("-l", "--log", default=LOG_DEFAULT)
    parser.add_argument("--offline", action="store_true", help="离线分析已有日志")
    args = parser.parse_args()

    if not os.path.isfile(args.log):
        print(f"!! 找不到日志：{args.log}", file=sys.stderr)
        return 1

    start_line = 1
    if not args.offline:
        start_line = count_lines(args.log) + 1
        if not send_shell(args.sock, [f"log on {STREAM}"]):
            return 1
        try:
            if args.dur <= 0.0:
                print(f"持续采集 {STREAM}（按 Ctrl+C 结束并出报告）...")
                while True:
                    time.sleep(0.5)
            else:
                print(f"采集 {STREAM} ({args.dur:.1f}s)...")
                time.sleep(args.dur)
        except KeyboardInterrupt:
            print("\n已中断采集。")
        finally:
            send_shell(args.sock, [f"log off {STREAM}"])

    rows = parse_rows(args.log, start_line=start_line)
    if len(rows) < 20:
        print(f"!! 有效帧不足（{len(rows)} 帧），确认已重启新版 dust_app 并输出 {STREAM}。", file=sys.stderr)
        return 1

    dt_list = [r["dt"] for r in rows]
    dt_mean = statistics.fmean(dt_list)
    fs = 1.0 / dt_mean
    total_t = len(rows) * dt_mean

    def col(k):
        return [r[k] for r in rows]

    print(f"\n================ 测散布统一报告 ({STREAM}) ================")
    print(f"采样：{len(rows)} 帧 | 时长 {total_t:.2f}s | fs≈{fs:.0f}Hz | dt max={max(dt_list)*1000:.2f}ms")

    for name, pk, wk, tk in (
        ("big_yaw   ", "bj", "bw", "bt"),
        ("small_yaw ", "sj", "sw", "st"),
        ("up_pitch  ", "up", "uw", "utau"),
        ("down_pitch", "dp", "dw", "dtau"),
    ):
        p, w, t = col(pk), col(wk), col(tk)
        flips = sum(1 for i in range(1, len(t)) if t[i] * t[i - 1] < 0.0) / total_t
        print(
            f"{name} | pos 均值={statistics.fmean(p):+7.2f}° pp={max(p)-min(p):.3f}° std={statistics.stdev(p):.4f}° "
            f"| ω pp={max(w)-min(w):.3f} | τ 均值={statistics.fmean(t):+.2f} pp={max(t)-min(t):.2f} 翻转={flips:.1f}/s "
            f"| 主频={fmt_peak(top_freq(p, fs, 1.0, 120.0), '°')}"
        )

    um = col("um")
    up_err = [r["ut"] - r["up"] for r in rows]
    ut_diff = [r["utau"] - r["uto"] for r in rows]
    iy, ir, an = col("iy"), col("ir"), col("an")
    print(f"up_pitch编码器 | pp={max(um)-min(um):.3f}° | 误差均值={statistics.fmean(up_err):+.3f}° | 指令-实测τ RMS={rms(ut_diff):.4f}")
    print(
        f"IMU        | yaw pp={max(iy)-min(iy):.3f}° | roll pp={max(ir)-min(ir):.3f}° "
        f"| |a| 均值={statistics.fmean(an):.3f} pp={max(an)-min(an):.3f} 主频={fmt_peak(top_freq(an, fs, 5.0, 400.0), '')}"
    )

    a0 = [abs(x) for x in col("fw0")]
    a1 = [abs(x) for x in col("fw1")]
    lr = [a0[i] - a1[i] for i in range(len(a0))]
    c0, c1, wf, cf = col("fc0"), col("fc1"), col("fwf"), col("fcf")
    print(
        f"摩擦轮0    | |ω| 均值={statistics.fmean(a0):.1f} (min={min(a0):.1f}, max={max(a0):.1f}, std={statistics.stdev(a0):.2f}) | I 峰值={max(abs(x) for x in c0):.2f}A"
    )
    print(
        f"摩擦轮1    | |ω| 均值={statistics.fmean(a1):.1f} (min={min(a1):.1f}, max={max(a1):.1f}, std={statistics.stdev(a1):.2f}) | I 峰值={max(abs(x) for x in c1):.2f}A"
    )
    print(f"左右轮差   | |ω0|-|ω1| 均值={statistics.fmean(lr):+.2f} pp={max(lr)-min(lr):.2f}")
    print(f"拨弹轮     | ω 均值={statistics.fmean(wf):+.2f} pp={max(wf)-min(wf):.2f} | I 峰值={max(abs(x) for x in cf):.2f}A")

    vm = sorted(set(int(r["vm"]) for r in rows))
    vy, vp = col("vy"), col("vp")
    print(f"视觉输入   | mode={vm} | yaw pp={max(vy)-min(vy):.3f}° | pitch pp={max(vp)-min(vp):.3f}°")
    return 0


if __name__ == "__main__":
    sys.exit(main())
