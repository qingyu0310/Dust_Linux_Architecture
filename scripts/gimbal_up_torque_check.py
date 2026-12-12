#!/usr/bin/env python3
"""up_pitch 力矩输出与反馈诊断脚本（只读观测，不发控制指令）。

开启 `gimbal_pitch_up` 日志流，统计禁用力矩输出时控制器的计算力矩、
IMU pitch / 电机角 / 误差 / ESO 扰动观测 z3 / gyro 三轴与电机角速度关系。

用法:
  ./scripts/gimbal_up_torque_check.py
  ./scripts/gimbal_up_torque_check.py --dur 6.0
  ./scripts/gimbal_up_torque_check.py --analyze-only 100
"""

from __future__ import annotations

import argparse
import re
import socket
import statistics
import time
from pathlib import Path

ANSI_RE = re.compile(r"\x1b\[[0-9;?]*[A-Za-z]")
LINE_RE = re.compile(
    r"\btarget=([-+0-9.]+)\s+now=([-+0-9.]+)\s+mpos=([-+0-9.]+)\s+"
    r"e_deg=([-+0-9.]+)\s+omega=([-+0-9.]+)\s+"
    r"gyro=([-+0-9.]+)/([-+0-9.]+)/([-+0-9.]+)\s+"
    r"z3=([-+0-9.]+)\s+torque=([-+0-9.]+)\s+tau_out=([-+0-9.]+)\s+"
    r"st=(\d+)\s+dt=([-+0-9.]+)"
)


def send_cmds(sock_path: str, cmds: list[str]) -> None:
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as s:
        s.settimeout(2.0)
        s.connect(sock_path)
        for cmd in cmds:
            s.sendall((cmd + "\n").encode())
            time.sleep(0.02)


def line_count(log_path: str) -> int:
    p = Path(log_path)
    if not p.exists():
        return 0
    with p.open("rb") as f:
        return sum(1 for _ in f)


def parse_logs(log_path: str, start_line: int):
    rows = []
    with Path(log_path).open("r", errors="replace") as f:
        for idx, raw in enumerate(f, 1):
            if idx <= start_line:
                continue
            line = ANSI_RE.sub("", raw)
            m = LINE_RE.search(line)
            if not m:
                continue
            rows.append({
                "target": float(m.group(1)),
                "now": float(m.group(2)),
                "mpos": float(m.group(3)),
                "e_deg": float(m.group(4)),
                "omega": float(m.group(5)),
                "gx": float(m.group(6)),
                "gy": float(m.group(7)),
                "gz": float(m.group(8)),
                "z3": float(m.group(9)),
                "torque": float(m.group(10)),
                "tau_out": float(m.group(11)),
                "st": int(m.group(12)),
                "dt": float(m.group(13)),
            })
    return rows


def corr(xs: list[float], ys: list[float]) -> float:
    if len(xs) < 3:
        return 0.0
    mx, my = statistics.mean(xs), statistics.mean(ys)
    num = sum((x - mx) * (y - my) for x, y in zip(xs, ys))
    dx = sum((x - mx) ** 2 for x in xs) ** 0.5
    dy = sum((y - my) ** 2 for y in ys) ** 0.5
    return num / (dx * dy) if dx > 1e-9 and dy > 1e-9 else 0.0


def summarize(rows: list[dict]) -> None:
    if not rows:
        print("未采集到 gimbal_pitch_up 日志帧。")
        return

    n = len(rows)
    step = max(1, n // 40)
    print(f"\n共采集 {n} 帧（每 {step} 帧抽样显示）：")
    print(
        f"{'帧号':>5}  {'target':>7}  {'imu_p':>7}  {'mpos':>7}  {'e_deg':>7}  "
        f"{'omega':>7}  {'gyro_y':>7}  {'z3':>6}  {'tau_calc':>8}  {'tau_out':>7}"
    )
    for i in range(0, n, step):
        r = rows[i]
        print(
            f"{i:5d}  {r['target']:+7.2f}  {r['now']:+7.2f}  {r['mpos']:+7.2f}  "
            f"{r['e_deg']:+7.2f}  {r['omega']:+7.3f}  {r['gy']:+7.3f}  "
            f"{r['z3']:+6.1f}  {r['torque']:+8.2f}  {r['tau_out']:+7.2f}"
        )

    dts = [r["dt"] for r in rows if r["dt"] > 0]
    mean_dt = statistics.mean(dts) if dts else 0.0
    hz = 1.0 / mean_dt if mean_dt > 0 else 0.0

    torques = [r["torque"] for r in rows]
    tau_outs = [r["tau_out"] for r in rows]
    nows = [r["now"] for r in rows]
    mpos = [r["mpos"] for r in rows]
    edegs = [r["e_deg"] for r in rows]
    z3s = [r["z3"] for r in rows]
    omegas = [r["omega"] for r in rows]

    print("\n" + "-" * 74)
    print(f"节拍均值: {mean_dt * 1000:.3f} ms ({hz:.1f} Hz)")
    print(f"target  : [{min(r['target'] for r in rows):+.2f}°, {max(r['target'] for r in rows):+.2f}°]")
    print(f"imu_p   : [{min(nows):+.2f}°, {max(nows):+.2f}°], std={statistics.stdev(nows) if n > 1 else 0:.3f}°")
    print(f"mpos    : [{min(mpos):+.2f}°, {max(mpos):+.2f}°]")
    print(f"e_deg   : [{min(edegs):+.2f}°, {max(edegs):+.2f}°], 均值={statistics.mean(edegs):+.2f}°")
    print(f"z3      : [{min(z3s):+.2f}, {max(z3s):+.2f}], 均值={statistics.mean(z3s):+.2f}")
    print(f"tau_calc: [{min(torques):+.2f}, {max(torques):+.2f}] N·m, 均值={statistics.mean(torques):+.2f}")
    print(f"tau_out : [{min(tau_outs):+.2f}, {max(tau_outs):+.2f}] N·m")

    pos_e = [r["torque"] for r in rows if r["e_deg"] > 2.0]
    neg_e = [r["torque"] for r in rows if r["e_deg"] < -2.0]
    if pos_e:
        print(f"e_deg > +2° ({len(pos_e)} 帧) -> tau_calc 均值 = {statistics.mean(pos_e):+.3f} N·m")
    if neg_e:
        print(f"e_deg < -2° ({len(neg_e)} 帧) -> tau_calc 均值 = {statistics.mean(neg_e):+.3f} N·m")

    if max(abs(w) for w in omegas) > 0.15:
        r_gx = corr(omegas, [r["gx"] for r in rows])
        r_gy = corr(omegas, [r["gy"] for r in rows])
        r_gz = corr(omegas, [r["gz"] for r in rows])
        print(f"运动相关系数 corr(motor_omega, gyro): x={r_gx:+.3f}, y={r_gy:+.3f}, z={r_gz:+.3f}")


def main() -> None:
    ap = argparse.ArgumentParser(description="检测 up_pitch 计算力矩输出与反馈状态")
    ap.add_argument("--dur", type=float, default=4.0, help="采集时长（秒，默认 4.0）")
    ap.add_argument("--sock", default="/tmp/dust.sock", help="控制 socket 路径")
    ap.add_argument("--log", default="/tmp/dust.log", help="日志文件路径")
    ap.add_argument("--analyze-only", type=int, default=None, metavar="LINE",
                    help="仅从指定行号起分析已有日志，不连接 socket")
    ap.add_argument("--dry-run", action="store_true", help="只打印将执行的命令")
    args = ap.parse_args()

    if args.dry_run:
        print(f"[dry-run] log={args.log}, sock={args.sock}, dur={args.dur}s")
        print("[dry-run] log on gimbal_pitch_up")
        print(f"[dry-run] sleep {args.dur}s")
        print("[dry-run] log off gimbal_pitch_up")
        return

    if args.analyze_only is not None:
        start_line = args.analyze_only
        print(f"离线分析 {args.log}（第 {start_line} 行起）…")
    else:
        start_line = line_count(args.log)
        print(f"正在采集 {args.dur:.1f}s（gimbal_pitch_up，可轻拨 up_pitch 观察力矩变化，日志第 {start_line} 行起）…")
        try:
            send_cmds(args.sock, ["log on gimbal_pitch_up"])
            time.sleep(args.dur)
        finally:
            try:
                send_cmds(args.sock, ["log off gimbal_pitch_up"])
            except Exception:
                pass
        time.sleep(0.15)
        print("日志流已关")

    rows = parse_logs(args.log, start_line)
    summarize(rows)


if __name__ == "__main__":
    main()
