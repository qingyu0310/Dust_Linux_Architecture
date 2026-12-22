#!/usr/bin/env python3
"""上 pitch 晃动溯源诊断脚本：控制上 pitch 目标角，分段采集 gimbal_pitch_up 与 gimbal_pitch_down。

注：为避免 1 kHz 下同时开启两路日志挤满日志队列，每个目标角先采 up_pitch，
再紧接着采一小段同姿态下的 down_pitch，两路均保证零丢帧。

用法：
    ./scripts/gimbal_up_sway_diag.py
    ./scripts/gimbal_up_sway_diag.py --targets 0,10,-10,0 --dwell 2.0 --dn-dur 0.8
    ./scripts/gimbal_up_sway_diag.py --targets 0 --dwell 3.0 --dn-dur 1.5
"""

from __future__ import annotations

import argparse
import cmath
import math
import re
import statistics
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import dust_ctl  # noqa: E402

ANSI_RE = re.compile(r"\x1b\[[0-9;]*m")

UP_RE = re.compile(
    r"\btarget=([-+0-9.]+)\s+now=([-+0-9.]+)\s+mpos=([-+0-9.]+)\s+"
    r"e_deg=([-+0-9.]+)\s+omega=([-+0-9.]+)\s+"
    r"gyro=([-+0-9.]+)/([-+0-9.]+)/([-+0-9.]+)\s+"
    r"z3=([-+0-9.]+)\s+torque=([-+0-9.]+)\s+tau_out=([-+0-9.]+)\s+"
    r"st=(\d+)\s+dt=([-+0-9.]+)"
)

DOWN_RE = re.compile(
    r"\btarget=([-+0-9.]+)\s+now=([-+0-9.]+)\s+omega=([-+0-9.]+)\s+"
    r"torque=([-+0-9.]+)\s+dt=([-+0-9.]+)$"
)


def count_lines(path: Path) -> int:
    if not path.exists():
        return 0
    with path.open("r", encoding="utf-8", errors="replace") as f:
        return sum(1 for _ in f)


def read_cleaned_lines(path: Path, start_line: int) -> list[str]:
    if not path.exists():
        return []
    with path.open("r", encoding="utf-8", errors="replace") as f:
        lines = f.readlines()
    return [ANSI_RE.sub("", l).strip() for l in lines[start_line - 1 :] if l.strip()]


def parse_up(lines: list[str]) -> list[dict]:
    rows = []
    t = 0.0
    for line in lines:
        m = UP_RE.search(line)
        if not m:
            continue
        dt = float(m.group(13))
        if 0.0 < dt < 0.05:
            t += dt
        rows.append({
            "t": t,
            "target": float(m.group(1)),
            "imu_pitch": float(m.group(2)),
            "mpos": float(m.group(3)),
            "e_deg": float(m.group(4)),
            "up_omega": float(m.group(5)),
            "gyro_y": float(m.group(7)),
            "z3": float(m.group(9)),
            "up_torque": float(m.group(10)),
            "up_tau_out": float(m.group(11)),
            "st": int(m.group(12)),
        })
    return rows


def parse_down(lines: list[str]) -> list[dict]:
    rows = []
    t = 0.0
    for line in lines:
        m = DOWN_RE.search(line)
        if not m:
            continue
        dt = float(m.group(5))
        if 0.0 < dt < 0.05:
            t += dt
        rows.append({
            "t": t,
            "down_target": float(m.group(1)),
            "down_now": float(m.group(2)),
            "down_omega": float(m.group(3)),
            "down_torque": float(m.group(4)),
        })
    return rows


def corr(xs: list[float], ys: list[float]) -> float:
    if len(xs) < 10 or len(xs) != len(ys):
        return 0.0
    mx = statistics.fmean(xs)
    my = statistics.fmean(ys)
    num = sum((x - mx) * (y - my) for x, y in zip(xs, ys))
    denx = math.sqrt(sum((x - mx) ** 2 for x in xs))
    deny = math.sqrt(sum((y - my) ** 2 for y in ys))
    if denx < 1e-9 or deny < 1e-9:
        return 0.0
    return num / (denx * deny)


def dominant_freq(xs: list[float], dt: float) -> tuple[float, float]:
    n = len(xs)
    if n < 64 or dt <= 0.0:
        return 0.0, 0.0
    mean = statistics.fmean(xs)
    centered = [x - mean for x in xs]
    best_f = 0.0
    best_amp = 0.0
    f = 0.5
    while f <= 40.0:
        w = -2.0 * math.pi * f * dt
        s = sum(centered[k] * cmath.exp(1j * w * k) for k in range(n))
        amp = (2.0 / n) * abs(s)
        if amp > best_amp:
            best_amp = amp
            best_f = f
        f += 0.5
    return best_f, best_amp


def main() -> int:
    parser = argparse.ArgumentParser(description="上 pitch 晃动溯源诊断（顺序采 IMU/上pitch 与 下pitch）")
    parser.add_argument("--targets", default="0,10,-10,0", help="逗号分隔的上 pitch 目标角序列（度），默认 0,10,-10,0")
    parser.add_argument("--dwell", type=float, default=2.0, help="每个目标角采 up_pitch 时长（秒，默认 2.0）")
    parser.add_argument("--dn-dur", type=float, default=0.8, help="同姿态下采 down_pitch 时长（秒，默认 0.8）")
    parser.add_argument("--print-step", type=float, default=0.15, help="抽样打印间隔秒数（默认 0.15）")
    parser.add_argument("--restore", type=float, default=0.0, help="结束恢复上 pitch 目标角（度）")
    parser.add_argument("-p", "--sock", default="/tmp/dust.sock", help="dust_app socket 路径")
    parser.add_argument("-l", "--log", default="/tmp/dust.log", help="dust_app 日志文件路径")
    args = parser.parse_args()

    targets = [float(x) for x in args.targets.split(",") if x.strip()]
    if not targets:
        print("targets 不能为空", file=sys.stderr)
        return 1

    log_path = Path(args.log)
    segments: list[tuple[float, list[dict], list[dict]]] = []

    try:
        for tgt in targets:
            print(f"→ 目标 gimbal_target_up = {tgt:+.1f}°：采 up_pitch ({args.dwell:.1f}s) + down_pitch ({args.dn_dur:.1f}s) …")
            rc = dust_ctl.send_lines([f"var set gimbal_target_up {tgt:.2f}"], args.sock, 0.0, name="up_sway")
            if rc != 0:
                return rc

            u_start = count_lines(log_path) + 1
            try:
                dust_ctl.send_lines(["log on gimbal_pitch_up"], args.sock, 0.0, name="up_sway")
                time.sleep(args.dwell)
            finally:
                dust_ctl.send_lines(["log off gimbal_pitch_up"], args.sock, 0.0, name="up_sway")
            time.sleep(0.05)
            up_rows = parse_up(read_cleaned_lines(log_path, u_start))

            d_start = count_lines(log_path) + 1
            try:
                dust_ctl.send_lines(["log on gimbal_pitch_down"], args.sock, 0.0, name="up_sway")
                time.sleep(args.dn_dur)
            finally:
                dust_ctl.send_lines(["log off gimbal_pitch_down"], args.sock, 0.0, name="up_sway")
            time.sleep(0.05)
            down_rows = parse_down(read_cleaned_lines(log_path, d_start))

            segments.append((tgt, up_rows, down_rows))
    finally:
        dust_ctl.send_lines([
            f"var set gimbal_target_up {args.restore:.2f}",
            "log off gimbal_pitch_up",
            "log off gimbal_pitch_down",
        ], args.sock, 0.0, name="up_sway")

    print()
    for seg_i, (tgt, up_rows, down_rows) in enumerate(segments, start=1):
        print("=" * 102)
        print(f"[段 {seg_i}] target={tgt:+.1f}° | up_pitch {len(up_rows)} 帧 | down_pitch {len(down_rows)} 帧")
        if len(up_rows) < 50:
            print("  [WARN] up_pitch 样本不足，请检查 SA 是否使能或是否触发锁存")
            continue

        print(f"{'t(s)':>6}  {'imu_p':>7}  {'up_mpos':>8}  {'up_w':>7}  {'-gyro_y':>8}  {'up_tau':>7}  {'tau_out':>7}  {'z3':>7}  {'st':>2}")
        print("-" * 82)
        next_t = 0.0
        for r in up_rows:
            if r["t"] + 1e-6 >= next_t:
                print(
                    f"{r['t']:6.2f}  {r['imu_pitch']:+7.3f}  {r['mpos']:+8.3f}  {r['up_omega']:+7.3f}  "
                    f"{-r['gyro_y']:+8.3f}  {r['up_torque']:+7.2f}  {r['up_tau_out']:+7.2f}  {r['z3']:+7.1f}  {r['st']:2d}"
                )
                next_t += args.print_step

        steady_u = [r for r in up_rows if r["t"] >= 0.5]
        if len(steady_u) < 50:
            steady_u = up_rows

        imu_p = [r["imu_pitch"] for r in steady_u]
        mpos = [r["mpos"] for r in steady_u]
        up_w = [r["up_omega"] for r in steady_u]
        gy = [-r["gyro_y"] for r in steady_u]
        up_tau = [r["up_torque"] for r in steady_u]

        dt_avg = (steady_u[-1]["t"] - steady_u[0]["t"]) / max(1, len(steady_u) - 1)
        f_imu, a_imu = dominant_freq(imu_p, dt_avg)
        r_mpos = corr(imu_p, mpos)
        imu_pp = max(imu_p) - min(imu_p)
        mpos_pp = max(mpos) - min(mpos)
        imu_std = statistics.pstdev(imu_p)
        mpos_std = statistics.pstdev(mpos)

        print("-" * 82)
        print(f"  IMU pitch : 均值={statistics.fmean(imu_p):+.3f}° std={imu_std:.4f}° 峰峰={imu_pp:.3f}° 主频={f_imu:.1f}Hz(幅值{a_imu:.3f}°)")
        print(f"  上pitch角 : mpos均值={statistics.fmean(mpos):+.3f}° std={mpos_std:.4f}° 峰峰={mpos_pp:.3f}° | 与IMU相关系数 r={r_mpos:+.2f}")
        print(f"  角速度对比: up_w峰峰={max(up_w)-min(up_w):.3f} vs -gyro_y峰峰={max(gy)-min(gy):.3f} rad/s | up_tau峰峰={max(up_tau)-min(up_tau):.3f} N·m")

        cause = []
        if down_rows:
            dn_p = [r["down_now"] for r in down_rows]
            dn_w = [r["down_omega"] for r in down_rows]
            dn_tau = [r["down_torque"] for r in down_rows]
            dn_pp = max(dn_p) - min(dn_p)
            dn_std = statistics.pstdev(dn_p)
            print(f"  下pitch角 : now均值={statistics.fmean(dn_p):+.3f}° std={dn_std:.4f}° 峰峰={dn_pp:.3f}° | dn_w峰峰={max(dn_w)-min(dn_w):.3f} | dn_tau峰峰={max(dn_tau)-min(dn_tau):.3f} N·m")
            if dn_pp > 0.15:
                cause.append(f"下pitch自身在晃(峰峰 {dn_pp:.3f}°)")
        else:
            print("  下pitch角 : 无数据")

        if mpos_pp > 0.10 and abs(r_mpos) > 0.5:
            cause.append("上pitch电机自身在来回转动")
        if imu_pp > 0.10 and mpos_pp <= 0.08:
            cause.append("上pitch电机几乎没动但IMU在晃（长平台悬臂弹性/底座或下pitch耦合）")
        if not cause:
            cause.append("稳态各轴均无显著晃动")
        print(f"  归因结论  : {'；'.join(cause)}")

    print("=" * 102)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
