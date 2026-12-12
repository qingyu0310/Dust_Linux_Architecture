#!/usr/bin/env python3
"""底盘四轮速度与电流响应检测脚本（只读观测，不发控制指令）。

开启 `chassis` 日志流采集（默认 15 秒），在遥控/小陀螺操控期间统计：
  1) 由 vx / vy / w 反算出的四轮理论目标角速度 vs 实际轮速 omega
  2) 各轮速度跟踪误差（均值、RMS、最大误差、到位比）与电流输出/饱和情况
  3) 静止（目标为 0）时四轮残余转速

用法:
  ./scripts/chassis_speed_check.py
  ./scripts/chassis_speed_check.py --dur 20
  ./scripts/chassis_speed_check.py --analyze-only 100
"""

from __future__ import annotations

import argparse
import math
import re
import socket
import statistics
import time
from pathlib import Path

ANSI_RE = re.compile(r"\x1b\[[0-9;?]*[A-Za-z]")
LINE_RE = re.compile(
    r"\benabled=(\d+)\s+spin=(\d+)\s+rx=([-+0-9.]+)\s+ry=([-+0-9.]+)\s+"
    r"vx=([-+0-9.]+)\s+vy=([-+0-9.]+)\s+w=([-+0-9.]+)\s+"
    r"current=([-+0-9.]+)/([-+0-9.]+)/([-+0-9.]+)/([-+0-9.]+)\s+"
    r"omega=([-+0-9.]+)/([-+0-9.]+)/([-+0-9.]+)/([-+0-9.]+)\s+"
    r"dt_ms=([-+0-9.]+)"
)

WHEEL_RADIUS = 0.285
SQRT2 = math.sqrt(2.0)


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
            vx = float(m.group(5))
            vy = float(m.group(6))
            wz = float(m.group(7))
            mx = vx / WHEEL_RADIUS
            my = vy / WHEEL_RADIUS
            targets = (
                (-mx + my) * SQRT2 + wz,
                (-mx - my) * SQRT2 + wz,
                (mx - my) * SQRT2 + wz,
                (mx + my) * SQRT2 + wz,
            )
            currents = tuple(float(m.group(8 + i)) for i in range(4))
            omegas = tuple(float(m.group(12 + i)) for i in range(4))
            rows.append({
                "enabled": int(m.group(1)),
                "spin": int(m.group(2)),
                "vx": vx,
                "vy": vy,
                "w": wz,
                "targets": targets,
                "currents": currents,
                "omegas": omegas,
                "dt_ms": float(m.group(16)),
            })
    return rows


def summarize(rows: list[dict], dur_s: float) -> None:
    if len(rows) < 5:
        print(f"采样不足（{len(rows)} 帧）。")
        return

    n = len(rows)
    mean_dt = statistics.mean(r["dt_ms"] for r in rows if r["dt_ms"] > 0)
    hz = 1000.0 / mean_dt if mean_dt > 0 else 0.0
    print(f"\n共采集 {n} 帧（dt 均值 {mean_dt:.2f} ms, {hz:.1f} Hz）")

    # 抽样时间线（约 25 行）
    step = max(1, n // 25)
    print("\n抽样时间线 (rad/s, A):")
    print(
        f"{'时间':>5}  {'en':>2} {'sp':>2}  {'vx':>5} {'vy':>5} {'w':>4}  "
        f"{'tgt0/1/2/3':>27}  {'omg0/1/2/3':>27}  {'cur0/1/2/3':>23}"
    )
    for i in range(0, n, step):
        r = rows[i]
        t_s = (i / n) * dur_s
        t_str = "/".join(f"{v:+5.1f}" for v in r["targets"])
        o_str = "/".join(f"{v:+5.1f}" for v in r["omegas"])
        c_str = "/".join(f"{v:+4.1f}" for v in r["currents"])
        print(
            f"{t_s:4.1f}s  {r['enabled']:2d} {r['spin']:2d}  "
            f"{r['vx']:+5.2f} {r['vy']:+5.2f} {r['w']:+4.1f}  "
            f"{t_str}  {o_str}  {c_str}"
        )

    en_rows = [r for r in rows if r["enabled"] == 1]
    print("\n" + "=" * 78)
    if not en_rows:
        print("全程 enabled=0（未打开遥控使能）。")
        print("=" * 78)
        return

    print(f"使能帧数: {len(en_rows)}/{n}")
    print("\n各轮运动跟踪统计（|target| > 0.5 rad/s）:")
    print(f"{'轮号':>4}  {'帧数':>5}  {'目标范围':>16}  {'实测范围':>16}  {'RMS误差':>8}  {'跟踪比':>7}  {'电流范围(A)':>15}  {'满流帧':>6}")
    for w_idx in range(4):
        act = [r for r in en_rows if abs(r["targets"][w_idx]) > 0.5]
        if not act:
            print(f"  #{w_idx}      0  (无运动)")
            continue
        tgts = [r["targets"][w_idx] for r in act]
        omgs = [r["omegas"][w_idx] for r in act]
        curs = [r["currents"][w_idx] for r in act]
        errs = [o - t for t, o in zip(tgts, omgs)]
        rms = math.sqrt(statistics.mean(e * e for e in errs))
        ratio_num = sum(abs(o) for o in omgs)
        ratio_den = sum(abs(t) for t in tgts)
        ratio = (100.0 * ratio_num / ratio_den) if ratio_den > 1e-6 else 0.0
        sat = sum(1 for c in curs if abs(c) >= 4.95)
        print(
            f"  #{w_idx}  {len(act):5d}  [{min(tgts):+6.2f},{max(tgts):+6.2f}]  "
            f"[{min(omgs):+6.2f},{max(omgs):+6.2f}]  {rms:7.2f}  {ratio:6.1f}%  "
            f"[{min(curs):+6.2f},{max(curs):+6.2f}]  {sat:6d}"
        )

    still = [r for r in en_rows if all(abs(t) < 0.05 for t in r["targets"])]
    if still:
        max_still_w = max(max(abs(o) for o in r["omegas"]) for r in still)
        print(f"\n静止零目标（{len(still)} 帧）: 四轮最大残余 |omega| = {max_still_w:.3f} rad/s")
    print("=" * 78)


def main() -> None:
    ap = argparse.ArgumentParser(description="测试底盘四轮速度跟踪与电流响应")
    ap.add_argument("--dur", type=float, default=15.0, help="采集时长（秒，默认 15.0）")
    ap.add_argument("--sock", default="/tmp/dust.sock", help="控制 socket 路径")
    ap.add_argument("--log", default="/tmp/dust.log", help="日志文件路径")
    ap.add_argument("--analyze-only", type=int, default=None, metavar="LINE",
                    help="仅从指定行号起分析已有日志，不连接 socket")
    ap.add_argument("--dry-run", action="store_true", help="只打印将执行的命令")
    args = ap.parse_args()

    if args.dry_run:
        print(f"[dry-run] log={args.log}, sock={args.sock}, dur={args.dur}s")
        print("[dry-run] log on chassis")
        print(f"[dry-run] sleep {args.dur}s")
        print("[dry-run] log off chassis")
        return

    if args.analyze_only is not None:
        start_line = args.analyze_only
        print(f"离线分析 {args.log}（第 {start_line} 行起）…")
    else:
        start_line = line_count(args.log)
        print(f"开始采集 {args.dur:.0f}s（chassis，日志第 {start_line} 行起），请推遥控器前后左右或开小陀螺…")
        try:
            send_cmds(args.sock, ["log on chassis"])
            time.sleep(args.dur)
        finally:
            try:
                send_cmds(args.sock, ["log off chassis"])
            except Exception:
                pass
        time.sleep(0.15)
        print("日志流已关")

    rows = parse_logs(args.log, start_line)
    summarize(rows, args.dur)


if __name__ == "__main__":
    main()
