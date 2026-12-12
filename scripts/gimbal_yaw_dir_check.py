#!/usr/bin/env python3
"""大小 yaw 协同与方向诊断脚本：采集 gimbal_yaw 日志流并同时检查大/小 yaw。

用法：
    ./scripts/gimbal_yaw_dir_check.py                         # 实时采集 4s 并诊断
    ./scripts/gimbal_yaw_dir_check.py --analyze-only          # 分析 /tmp/dust.log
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
            req = ("world_tgt", "imu_yaw", "big_tgt", "big_j", "big_w", "big_tau", "sm_tgt", "sm_j", "sm_w", "sm_tau")
            if all(k in fields for k in req):
                rows.append(fields)
    return rows


def check_axis(name, rows, err_fn, w_key, tau_key, j_key, tgt_key):
    errs = [err_fn(r) for r in rows]
    ep = [r[tau_key] for r, e in zip(rows, errs) if e > 2.0]
    en = [r[tau_key] for r, e in zip(rows, errs) if e < -2.0]
    moving = [r for r in rows if abs(r[w_key]) > 0.1]
    same = sum(1 for r in moving if r[tau_key] * r[w_key] > 0) / len(moving) * 100.0 if moving else 0.0
    print(f"[{name}] {len(rows)} 帧：")
    print(f"  target=[{min(r[tgt_key] for r in rows):+.1f}°, {max(r[tgt_key] for r in rows):+.1f}°], "
          f"joint=[{min(r[j_key] for r in rows):+.1f}°, {max(r[j_key] for r in rows):+.1f}°]")
    print(f"  torque=[{min(r[tau_key] for r in rows):+.2f}, {max(r[tau_key] for r in rows):+.2f}] N·m, "
          f"omega=[{min(r[w_key] for r in rows):+.2f}, {max(r[w_key] for r in rows):+.2f}] rad/s")
    if ep:
        print(f"  err > +2° 时 torque 均值 = {statistics.fmean(ep):+.3f} N·m（正常应为负）")
    if en:
        print(f"  err < -2° 时 torque 均值 = {statistics.fmean(en):+.3f} N·m（正常应为正）")
    if moving:
        print(f"  运动帧 torque 与 omega 同号占比 = {same:.1f}%")


def main():
    parser = argparse.ArgumentParser(description="大小 yaw 协同与方向诊断")
    parser.add_argument("--dur", type=float, default=4.0, help="采集时长 s")
    parser.add_argument("-p", "--sock", default=SOCK_DEFAULT, help="套接字路径")
    parser.add_argument("-l", "--log", default=LOG_DEFAULT, help="日志路径")
    parser.add_argument("--analyze-only", action="store_true", help="只分析已有日志")
    parser.add_argument("--from", dest="start", type=int, default=1, help="起始行号")
    parser.add_argument("-n", "--dry-run", action="store_true", help="只预览")
    args = parser.parse_args()

    if args.dry_run:
        print(f"dry-run：采集 {args.dur}s 的 gimbal_yaw")
        return 0

    start_line = args.start
    if not args.analyze_only:
        if not os.path.isfile(args.log):
            print(f"找不到日志 {args.log}", file=sys.stderr)
            return 1
        send(args.sock, ["log on gimbal_yaw"])
        time.sleep(0.2)
        start_line = line_count(args.log) + 1
        print(f"正在采集 {args.dur:.1f}s（可轻拨大/小 yaw，日志第 {start_line} 行起）…")
        try:
            time.sleep(args.dur)
        finally:
            send(args.sock, ["log off gimbal_yaw"])
            print("日志流已关")

    rows = parse_log(args.log, start_line)
    if not rows:
        print("未采集到 gimbal_yaw 行")
        return 1

    print()
    print(f"world_tgt=[{min(r['world_tgt'] for r in rows):+.1f}°, {max(r['world_tgt'] for r in rows):+.1f}°], "
          f"imu_yaw=[{min(r['imu_yaw'] for r in rows):+.1f}°, {max(r['imu_yaw'] for r in rows):+.1f}°]")
    print()
    check_axis("BigYaw", rows, lambda r: (r["imu_yaw"] - r["sm_j"]) - (r["world_tgt"] - r["sm_tgt"]),
               "big_w", "big_tau", "big_j", "big_tgt")
    print()
    check_axis("SmallYaw", rows, lambda r: r["imu_yaw"] - r["world_tgt"],
               "sm_w", "sm_tau", "sm_j", "sm_tgt")
    return 0


if __name__ == "__main__":
    sys.exit(main())
