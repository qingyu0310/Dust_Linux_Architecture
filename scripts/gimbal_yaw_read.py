#!/usr/bin/env python3
"""单纯读取 gimbal_yaw 日志，逐项核对大小 yaw 力矩方向与物理响应是否一致。

用法：
    ./scripts/gimbal_yaw_read.py                    # 实时采集 3s（可手动轻拨云台）并打印采样+方向判定
    ./scripts/gimbal_yaw_read.py --analyze-only     # 只读 /tmp/dust.log 最近一段
"""

import argparse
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


def check_accel_dir(name, rows, tau_key, w_key, thresh):
    """检查施加正/负力矩时，10ms 后角速度是否往同方向变化"""
    pos_dw = [rows[i + 10][w_key] - rows[i][w_key] for i in range(len(rows) - 10) if rows[i][tau_key] > thresh]
    neg_dw = [rows[i + 10][w_key] - rows[i][w_key] for i in range(len(rows) - 10) if rows[i][tau_key] < -thresh]
    print(f"[{name}] 力矩 → 加速度方向核对（10ms Δω）：")
    if pos_dw:
        print(f"  {tau_key} > +{thresh:.1f} N·m ({len(pos_dw)} 帧) → Δ{w_key} 均值 = {statistics.fmean(pos_dw):+.3f} rad/s（正常应为正）")
    else:
        print(f"  {tau_key} > +{thresh:.1f} N·m：无样本")
    if neg_dw:
        print(f"  {tau_key} < -{thresh:.1f} N·m ({len(neg_dw)} 帧) → Δ{w_key} 均值 = {statistics.fmean(neg_dw):+.3f} rad/s（正常应为负）")
    else:
        print(f"  {tau_key} < -{thresh:.1f} N·m：无样本")


def main():
    parser = argparse.ArgumentParser(description="读取 gimbal_yaw 日志并核对力矩方向")
    parser.add_argument("--dur", type=float, default=3.0, help="采集时长 s")
    parser.add_argument("--step", type=int, default=50, help="每隔多少帧打印一行采样")
    parser.add_argument("-p", "--sock", default=SOCK_DEFAULT, help="套接字路径")
    parser.add_argument("-l", "--log", default=LOG_DEFAULT, help="日志路径")
    parser.add_argument("--analyze-only", action="store_true", help="只读已有日志")
    parser.add_argument("--from", dest="start", type=int, default=1, help="离线起始行号")
    parser.add_argument("-n", "--dry-run", action="store_true", help="只预览")
    args = parser.parse_args()

    if args.dry_run:
        print(f"dry-run：采集 {args.dur}s 的 gimbal_yaw 日志")
        return 0

    start_line = args.start
    if not args.analyze_only:
        if not os.path.isfile(args.log):
            print(f"找不到日志 {args.log}", file=sys.stderr)
            return 1
        send(args.sock, ["log on gimbal_yaw"])
        time.sleep(0.2)
        start_line = line_count(args.log) + 1
        print(f"正在读取 {args.dur:.1f}s 的 gimbal_yaw（第 {start_line} 行起）…")
        try:
            time.sleep(args.dur)
        finally:
            send(args.sock, ["log off gimbal_yaw"])
            print("日志流已关")

    rows = parse_log(args.log, start_line)
    if len(rows) < 20:
        print("未读取到足够的 gimbal_yaw 行")
        return 1

    print()
    print(f"共读到 {len(rows)} 帧（每 {args.step} 帧抽样显示）：")
    print("  帧号    e_world(°)   big_j(°)   big_w   big_tau   sm_j(°)    sm_w    sm_tau")
    for idx in range(0, len(rows), args.step):
        r = rows[idx]
        ew = wrap_deg(r["imu_yaw"] - r["world_tgt"])
        print(
            f" {idx:5d}    {ew:+8.2f}   {r['big_j']:+7.2f}   {r['big_w']:+5.2f}   {r['big_tau']:+7.2f}   "
            f"{r['sm_j']:+7.2f}   {r['sm_w']:+5.2f}   {r['sm_tau']:+7.2f}"
        )

    print()
    check_accel_dir("BigYaw", rows, "big_tau", "big_w", 0.5)
    print()
    check_accel_dir("SmallYaw", rows, "sm_tau", "sm_w", 0.3)

    ep = [r["sm_tau"] for r in rows if wrap_deg(r["imu_yaw"] - r["world_tgt"]) > 5.0]
    en = [r["sm_tau"] for r in rows if wrap_deg(r["imu_yaw"] - r["world_tgt"]) < -5.0]
    print()
    print("[控制方向核对] 世界误差 e_world = imu_yaw - world_tgt：")
    if ep:
        print(f"  e_world > +5° ({len(ep)} 帧) → sm_tau 均值 = {statistics.fmean(ep):+.3f} N·m（正常应为负）")
    if en:
        print(f"  e_world < -5° ({len(en)} 帧) → sm_tau 均值 = {statistics.fmean(en):+.3f} N·m（正常应为正）")

    return 0


if __name__ == "__main__":
    sys.exit(main())
