#!/usr/bin/env python3
"""大小 yaw MIMO LQR 协同性能测试脚本：小阶跃 + 跨轴大阶跃，量化跟踪、回中与抖动。

做法（通过 /tmp/dust.sock 控场 + 解析 /tmp/dust.log）：
    1. 开启 gimbal_yaw 日志流，读取当前 imu_yaw 作为基准 yaw0；
    2. 依次测试：静止保持 → +15° 小阶跃 → -15° 阶跃 → +50° 协同大阶跃 → 回 yaw0；
    3. 关流，分段统计：world_yaw 超调/稳态误差/抖动、sm_j 归中残差、big_j 响应与力矩翻转率。

用法：
    ./scripts/gimbal_yaw_perf.py
    ./scripts/gimbal_yaw_perf.py --dwell 3.5
    ./scripts/gimbal_yaw_perf.py --analyze-only --log /tmp/dust.log --from 1
    ./scripts/gimbal_yaw_perf.py --dry-run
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
            sock.settimeout(2.0)
            sock.connect(sock_path)
            sock.sendall(b"req yaw_perf\n")
            ack = sock.recv(1024).decode(errors="replace").strip()
            if not ack.startswith("OK"):
                raise RuntimeError(f"IPC 准入被拒绝: {ack}")
            for line in lines:
                sock.sendall((line + "\n").encode())
                time.sleep(0.01)
            sock.sendall(b"bye\n")
    except (OSError, RuntimeError) as error:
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
    t = 0.0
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
                t += 0.001
                fields["t"] = t
                rows.append(fields)
    return rows


def split_segments(rows):
    if not rows:
        return []
    segs = []
    cur = [rows[0]]
    for r in rows[1:]:
        if abs(wrap_deg(r["world_tgt"] - cur[-1]["world_tgt"])) > 0.5:
            segs.append(cur)
            cur = [r]
        else:
            cur.append(r)
    segs.append(cur)
    return segs


def analyze_seg(seg, prev_yaw):
    tgt = seg[0]["world_tgt"]
    t0 = seg[0]["t"]
    t_end = seg[-1]["t"]
    dur = t_end - t0
    delta = wrap_deg(tgt - prev_yaw)

    errs = [wrap_deg(r["imu_yaw"] - tgt) for r in seg]
    if abs(delta) > 2.0:
        overshoot = max(0.0, max(e if delta > 0 else -e for e in errs))
    else:
        overshoot = 0.0

    ts_10 = None
    for idx in range(len(seg)):
        if all(abs(errs[k]) <= 2.0 for k in range(idx, len(seg))):
            ts_10 = seg[idx]["t"] - t0
            break

    steady = [r for r in seg if r["t"] >= t_end - min(1.0, 0.4 * dur)]
    s_errs = [wrap_deg(r["imu_yaw"] - tgt) for r in steady]
    mean_err = statistics.fmean(s_errs)
    std_yaw = statistics.stdev(s_errs) if len(s_errs) > 2 else 0.0
    sm_end = statistics.fmean(r["sm_j"] for r in steady)
    big_end = statistics.fmean(r["big_j"] for r in steady)

    sm_taus = [r["sm_tau"] for r in steady]
    big_taus = [r["big_tau"] for r in steady]
    sm_flips = sum(1 for i in range(1, len(sm_taus)) if sm_taus[i] * sm_taus[i - 1] < 0) / max(0.1, steady[-1]["t"] - steady[0]["t"])

    return {
        "from": prev_yaw,
        "tgt": tgt,
        "overshoot": overshoot,
        "ts_20": ts_10,
        "mean_err": mean_err,
        "std_yaw": std_yaw,
        "sm_end": sm_end,
        "big_end": big_end,
        "sm_tau_pp": max(sm_taus) - min(sm_taus),
        "big_tau_pp": max(big_taus) - min(big_taus),
        "sm_flips": sm_flips,
    }


def main():
    parser = argparse.ArgumentParser(description="大小 yaw MIMO LQR 性能测试")
    parser.add_argument("--offsets", default="0,15,-15,25,-25,0", help="相对 yaw0 的目标偏移序列（度，默认 ±25° 测小 yaw）")
    parser.add_argument("--dwell", type=float, default=3.0, help="每段驻留时间 s")
    parser.add_argument("-p", "--sock", default=SOCK_DEFAULT, help="套接字路径")
    parser.add_argument("-l", "--log", default=LOG_DEFAULT, help="日志路径")
    parser.add_argument("--analyze-only", action="store_true", help="只分析已有日志")
    parser.add_argument("--from", dest="start", type=int, default=1, help="离线分析起始行")
    parser.add_argument("-n", "--dry-run", action="store_true", help="只预览")
    args = parser.parse_args()

    offsets = [float(x) for x in args.offsets.split(",") if x.strip()]
    if args.dry_run:
        print(f"dry-run：基准 yaw0 + 偏移 {offsets}，每段驻留 {args.dwell}s")
        return 0

    start_line = args.start
    if not args.analyze_only:
        if not os.path.isfile(args.log):
            print(f"找不到日志 {args.log}", file=sys.stderr)
            return 1

        send(args.sock, ["log on gimbal_yaw"])
        time.sleep(0.3)
        start_line = max(1, line_count(args.log) - 50)
        init_rows = parse_log(args.log, start_line)
        if not init_rows:
            send(args.sock, ["log off gimbal_yaw"])
            print("未能读取当前 imu_yaw（确认 SA 已开且无超限锁存）", file=sys.stderr)
            return 1

        yaw0 = init_rows[-1]["imu_yaw"]
        start_line = line_count(args.log) + 1
        print(f"基准世界角 yaw0 = {yaw0:+.2f}°，开始采集（日志第 {start_line} 行起）")

        try:
            for off in offsets:
                tgt = wrap_deg(yaw0 + off)
                print(f"  → 目标世界角 {tgt:+.1f}°（偏移 {off:+.0f}°），观测 {args.dwell:.1f}s …")
                send(args.sock, [f"var set gimbal_target_small_yaw {tgt:.2f}"])
                time.sleep(args.dwell)
        finally:
            send(args.sock, ["log off gimbal_yaw"])
            print("日志流已关")

    rows = parse_log(args.log, start_line)
    segs = [s for s in split_segments(rows) if len(s) >= 200]
    if not segs:
        print("没有有效测试段", file=sys.stderr)
        return 1

    print()
    print("段次   世界角切换       超调(°)   ±2°到位(s)   世界残差(°)   抖动std(°)   sm_j稳态(°)   big_j稳态(°)   sm翻转(/s)")
    for idx, seg in enumerate(segs):
        prev_yaw = statistics.fmean(r["imu_yaw"] for r in segs[idx - 1][-50:]) if idx > 0 else seg[0]["imu_yaw"]
        res = analyze_seg(seg, prev_yaw)
        ts = f"{res['ts_20']:.2f}" if res["ts_20"] is not None else "未进"
        print(
            f" {idx + 1:2d}    {res['from']:+6.1f}→{res['tgt']:+6.1f}   "
            f"{res['overshoot']:6.2f}      {ts:>6}       {res['mean_err']:+8.2f}       "
            f"{res['std_yaw']:7.3f}      {res['sm_end']:+8.2f}      {res['big_end']:+8.2f}       {res['sm_flips']:6.1f}"
        )
    return 0


if __name__ == "__main__":
    sys.exit(main())
