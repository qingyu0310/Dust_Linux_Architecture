#!/usr/bin/env python3
"""大 yaw 静止震动诊断脚本：采集 gimbal_big_yaw 并检验摩擦前馈是否引起自激。

用法：
    ./scripts/gimbal_big_yaw_vib.py
    ./scripts/gimbal_big_yaw_vib.py --dur 5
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
    samples = []
    with open(path, "r", encoding="utf-8", errors="replace") as handle:
        for idx, line in enumerate(handle, start=1):
            if idx < start:
                continue
            line = ANSI.sub("", line)
            if "big_joint=" not in line or "omega=" not in line:
                continue
            fields = {}
            for key, value in FIELD.findall(line):
                try:
                    fields[key] = float(value)
                except ValueError:
                    continue
            if not all(k in fields for k in ("big_joint", "omega", "torque", "dt")):
                continue
            dt = fields["dt"]
            if dt <= 0.0 or dt > 0.05:
                continue
            samples.append({
                "joint": fields["big_joint"],
                "omega": -fields["omega"],
                "torque": -fields["torque"],
                "dt": dt,
            })
    return samples


def main():
    parser = argparse.ArgumentParser(description="大 yaw 静止震动测试")
    parser.add_argument("--target", type=float, default=0.0, help="保持目标角（度）")
    parser.add_argument("--dur", type=float, default=5.0, help="采集时长 s")
    parser.add_argument("--c", type=float, default=0.28, help="fric_coulomb N·m")
    parser.add_argument("--ws", type=float, default=0.8, help="fric_smooth rad/s")
    parser.add_argument("--kd", type=float, default=0.45, help="kd")
    parser.add_argument("-p", "--sock", default=SOCK_DEFAULT, help="套接字路径")
    parser.add_argument("-l", "--log", default=LOG_DEFAULT, help="日志路径")
    parser.add_argument("-n", "--dry-run", action="store_true", help="只预览不执行")
    args = parser.parse_args()

    if args.dry_run:
        print(f"dry-run：目标 {args.target}°，采集 {args.dur}s，c={args.c}, ws={args.ws}, kd={args.kd}")
        return 0

    if not os.path.isfile(args.log):
        print(f"找不到日志 {args.log}", file=sys.stderr)
        return 1

    send(args.sock, [
        f"var set gimbal_target_big_yaw {args.target:.2f}",
        "log on gimbal_big_yaw",
    ])
    time.sleep(0.2)
    start_line = line_count(args.log) + 1
    print(f"开始采集 {args.dur:.1f}s（目标 {args.target:.1f}°，日志第 {start_line} 行起）…")
    try:
        time.sleep(args.dur)
    finally:
        send(args.sock, ["log off gimbal_big_yaw"])
        print("日志流已关")

    samples = parse_log(args.log, start_line)
    if len(samples) < 200:
        print(f"有效采样不足（{len(samples)} 帧）", file=sys.stderr)
        return 1

    dt = statistics.fmean(s["dt"] for s in samples)
    total_t = len(samples) * dt
    joints = [s["joint"] for s in samples]
    torques = [s["torque"] for s in samples]
    dtau = [torques[i] - torques[i - 1] for i in range(1, len(torques))]
    rms_dtau = math.sqrt(sum(x * x for x in dtau) / len(dtau))
    flips = sum(1 for i in range(1, len(torques)) if torques[i] * torques[i - 1] < 0.0) / total_t

    print()
    print(f"采样：{len(samples)} 帧（{total_t:.2f} s）")
    print(f"big_joint 均值={statistics.fmean(joints):+.3f}°, 峰峰值={max(joints)-min(joints):.3f}°, std={statistics.stdev(joints):.4f}°")
    print(f"torque 峰峰值={max(torques)-min(torques):.3f} N·m, 逐拍 Δtorque RMS={rms_dtau:.4f} N·m, 翻转={flips:.1f} 次/s")
    print(f"零速斜率 c/ws = {args.c / args.ws:.2f} vs kd = {args.kd:.2f}")
    if max(joints) - min(joints) <= 0.1 and flips <= 5.0:
        print("结论：静止无震荡，参数安全可用。")
    else:
        print("结论：存在轻微波动，建议增大 ws 或减小 c。")

    return 0


if __name__ == "__main__":
    sys.exit(main())
