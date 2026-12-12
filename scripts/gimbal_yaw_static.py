#!/usr/bin/env python3
"""大小 yaw 静态稳定性诊断脚本：采集静止状态下 gimbal_yaw（含双 ESO 扰动估计 z3_b / z3_s）。

用法：
    ./scripts/gimbal_yaw_static.py
    ./scripts/gimbal_yaw_static.py --dur 4 --step 40
"""

import argparse
import math
import os
import re
import socket
import statistics
import sys
import time

FIELD = re.compile(r"(\w+)=(-?[\d.]+)")
ANSI = re.compile(r"\x1b\[[0-9;]*[A-Za-z]")
SOCK_DEFAULT = "/tmp/dust.sock"
LOG_DEFAULT = "/tmp/dust.log"


def wrap_deg(deg):
    return (deg + 180.0) % 360.0 - 180.0


def send(sock_path, lines):
    try:
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as sock:
            sock.connect(sock_path)
            for line in lines:
                sock.sendall((line + "\n").encode())
    except OSError as error:
        print(f"!! 连不上 {sock_path}：{error}", file=sys.stderr)
        raise SystemExit(1)


def line_count(path):
    try:
        with open(path, "r", encoding="utf-8", errors="replace") as handle:
            return sum(1 for _ in handle)
    except OSError:
        return 0


def parse_log(path, start):
    rows = []
    with open(path, "r", encoding="utf-8", errors="replace") as handle:
        for idx, line in enumerate(handle, start=1):
            if idx < start:
                continue
            line = ANSI.sub("", line)
            if "world_tgt=" not in line or "big_j=" not in line or "sm_j=" not in line:
                continue
            fields = {}
            for key, value in FIELD.findall(line):
                try:
                    fields[key] = float(value)
                except ValueError:
                    continue
            req = ("world_tgt", "imu_yaw", "big_j", "big_w", "big_tau", "sm_j", "sm_w", "sm_tau")
            if all(k in fields for k in req):
                rows.append(fields)
    return rows


def main():
    parser = argparse.ArgumentParser(description="大小 yaw 静态震动与 ESO 诊断")
    parser.add_argument("--dur", type=float, default=10.0, help="采集时长 s")
    parser.add_argument("--step", type=int, default=150, help="抽样打印步长")
    parser.add_argument("-p", "--sock", default=SOCK_DEFAULT, help="套接字路径")
    parser.add_argument("-l", "--log", default=LOG_DEFAULT, help="日志路径")
    parser.add_argument("--analyze-only", action="store_true", help="只分析已有日志")
    parser.add_argument("--from", dest="start", type=int, default=1, help="起始行号")
    parser.add_argument("-n", "--dry-run", action="store_true", help="只预览")
    args = parser.parse_args()

    if args.dry_run:
        print(f"dry-run：采集 {args.dur}s 静态 gimbal_yaw")
        return 0

    start_line = args.start
    if not args.analyze_only:
        if not os.path.isfile(args.log):
            print(f"找不到日志 {args.log}", file=sys.stderr)
            return 1
        send(args.sock, ["log on gimbal_yaw"])
        time.sleep(0.2)
        start_line = line_count(args.log) + 1
        print(f"正在静态采集 {args.dur:.1f}s（第 {start_line} 行起）…")
        try:
            time.sleep(args.dur)
        finally:
            send(args.sock, ["log off gimbal_yaw"])
            print("日志流已关")

    rows = parse_log(args.log, start_line)
    if len(rows) < 20:
        print("未采集到足够的 gimbal_yaw 行")
        return 1

    print()
    print(f"采样 {len(rows)} 帧（每 {args.step} 帧抽样）：")
    print("  帧号    e_world(°)   big_j(°)   big_tau    z3_b     sm_j(°)    sm_tau     z3_s")
    for idx in range(0, len(rows), args.step):
        r = rows[idx]
        ew = wrap_deg(r["imu_yaw"] - r["world_tgt"])
        zb = r.get("z3_b", 0.0)
        zs = r.get("z3_s", 0.0)
        print(f" {idx:5d}    {ew:+8.2f}   {r['big_j']:+7.2f}   {r['big_tau']:+7.2f}   {zb:+7.1f}   {r['sm_j']:+7.2f}   {r['sm_tau']:+7.2f}   {zs:+7.1f}")

    ews = [wrap_deg(r["imu_yaw"] - r["world_tgt"]) for r in rows]
    print()
    print(f"统计：e_world pp={max(ews)-min(ews):.2f}°, std={statistics.stdev(ews):.3f}°")
    print(f"      big_j   pp={max(r['big_j'] for r in rows)-min(r['big_j'] for r in rows):.2f}°, big_tau=[{min(r['big_tau'] for r in rows):+.2f}, {max(r['big_tau'] for r in rows):+.2f}]")
    print(f"      sm_j    pp={max(r['sm_j'] for r in rows)-min(r['sm_j'] for r in rows):.2f}°, sm_tau=[{min(r['sm_tau'] for r in rows):+.2f}, {max(r['sm_tau'] for r in rows):+.2f}]")
    if "z3_b" in rows[0]:
        print(f"      z3_b std={statistics.stdev(r['z3_b'] for r in rows):.2f}, z3_s std={statistics.stdev(r['z3_s'] for r in rows):.2f}")

    return 0


if __name__ == "__main__":
    sys.exit(main())
