#!/usr/bin/env python3
"""下 pitch 性能测试脚本：10° ↔ 45° 阶跃爬坡切换，量化超调、到位时间、稳态残差与静止抖动。

做法（通过 /tmp/dust.sock 控场 + 解析 /tmp/dust.log）：
    1. 锁定 gimbal_target_up = 0°，开启 gimbal_pitch_down 日志流；
    2. 先停在 --high（默认 45°），然后按 --cycles 往返切换 --low（10°）↔ --high（45°），
       每段驻留 --dwell 秒（默认 4.0 s：2.0 s 爬坡 + 2.0 s 稳态观测）；
    3. 关流并恢复 gimbal_target_down = 45°；
    4. 分段统计：超调量、进 ±0.5°/±1.0° 稳定时间、末段 1s 稳态残差与角度/力矩抖动。

用法：
    ./scripts/gimbal_down_perf.py
    ./scripts/gimbal_down_perf.py --low 10 --high 45 --dwell 4.5 --cycles 2
    ./scripts/gimbal_down_perf.py --analyze-only --log /tmp/dust.log --from 1
    ./scripts/gimbal_down_perf.py --dry-run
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
        print("   确认程序在跑（开了 DUST_CMD_SHELL_SOCKET）且只有一个实例", file=sys.stderr)
        raise SystemExit(1)


def line_count(path):
    try:
        with open(path, "r", encoding="utf-8", errors="replace") as handle:
            return sum(1 for _ in handle)
    except OSError:
        return 0


def parse_log(path, start):
    """返回 [{t, target, now, omega, torque, dt}]"""
    samples = []
    t = 0.0
    with open(path, "r", encoding="utf-8", errors="replace") as handle:
        for idx, line in enumerate(handle, start=1):
            if idx < start:
                continue
            line = ANSI.sub("", line)
            if "now=" not in line or "omega=" not in line or "mpos=" in line:
                continue
            fields = {}
            for key, value in FIELD.findall(line):
                try:
                    fields[key] = float(value)
                except ValueError:
                    continue
            if not all(k in fields for k in ("target", "now", "omega", "torque", "dt")):
                continue
            dt = fields["dt"]
            if dt <= 0.0 or dt > 0.05:
                continue
            t += dt
            samples.append({
                "t": t,
                "target": fields["target"],
                "now": fields["now"],
                "omega": -fields["omega"],
                "torque": -fields["torque"],
                "dt": dt,
            })
    return samples


def split_segments(samples):
    """按 target 跳变切分各段测试"""
    if not samples:
        return []
    segs = []
    cur = [samples[0]]
    for s in samples[1:]:
        if abs(s["target"] - cur[-1]["target"]) > 0.1:
            segs.append(cur)
            cur = [s]
        else:
            cur.append(s)
    segs.append(cur)
    return segs


def settle_time(seg, target, band_deg):
    """从段起点算起，进入并保持在 |now - target| <= band_deg 的时间（s）；未稳态返回 None"""
    t0 = seg[0]["t"]
    for idx in range(len(seg)):
        if all(abs(s["now"] - target) <= band_deg for s in seg[idx:]):
            return seg[idx]["t"] - t0
    return None


def analyze_segment(seg, prev_now):
    target = seg[0]["target"]
    t0 = seg[0]["t"]
    t_end = seg[-1]["t"]
    dur = t_end - t0
    going_up = target >= prev_now

    nows = [s["now"] for s in seg]
    if going_up:
        overshoot = max(0.0, max(nows) - target)
    else:
        overshoot = max(0.0, target - min(nows))

    ts_10 = settle_time(seg, target, 1.0)
    ts_05 = settle_time(seg, target, 0.5)

    # 末段 1.0 s 稳态统计
    steady = [s for s in seg if s["t"] >= t_end - min(1.0, 0.4 * dur)]
    errs = [s["now"] - target for s in steady]
    mean_err = statistics.fmean(errs)
    max_abs_err = max(abs(e) for e in errs)
    std_now = statistics.stdev([s["now"] for s in steady]) if len(steady) > 2 else 0.0

    torques = [s["torque"] for s in steady]
    dtau = [torques[i] - torques[i - 1] for i in range(1, len(torques))]
    rms_dtau = math.sqrt(sum(x * x for x in dtau) / len(dtau)) if dtau else 0.0
    max_torque = max(abs(s["torque"]) for s in seg)

    return {
        "from_deg": prev_now,
        "target": target,
        "dur": dur,
        "overshoot": overshoot,
        "ts_10": ts_10,
        "ts_05": ts_05,
        "mean_err": mean_err,
        "max_abs_err": max_abs_err,
        "std_now": std_now,
        "rms_dtau": rms_dtau,
        "max_torque": max_torque,
    }


def main():
    parser = argparse.ArgumentParser(description="下 pitch 10°↔45° 性能测试")
    parser.add_argument("--low", type=float, default=10.0, help="低工作点（度）")
    parser.add_argument("--high", type=float, default=45.0, help="高工作点（度）")
    parser.add_argument("--dwell", type=float, default=4.0, help="每段驻留时间 s（须 > 2s 爬坡）")
    parser.add_argument("--cycles", type=int, default=2, help="往返周期数")
    parser.add_argument("--up-target", type=float, default=0.0, help="锁定上 pitch 目标（度）")
    parser.add_argument("--restore", type=float, default=45.0, help="测试结束恢复下 pitch 目标（度）")
    parser.add_argument("-p", "--sock", default=SOCK_DEFAULT, help="套接字路径")
    parser.add_argument("-l", "--log", default=LOG_DEFAULT, help="日志路径")
    parser.add_argument("--analyze-only", action="store_true", help="只分析已有日志")
    parser.add_argument("--from", dest="start", type=int, default=1, help="离线分析起始行")
    parser.add_argument("-n", "--dry-run", action="store_true", help="只预览测试序列")
    args = parser.parse_args()

    seq = [args.high]
    for _ in range(args.cycles):
        seq.append(args.low)
        seq.append(args.high)

    if args.dry_run:
        print(f"dry-run：锁定 up={args.up_target}°，序列 {seq}，每段驻留 {args.dwell}s")
        return 0

    start_line = args.start
    if not args.analyze_only:
        if not os.path.isfile(args.log):
            print(f"找不到日志 {args.log}：跑程序时加 ./cmd/build/dust run 2>&1 | tee {args.log}", file=sys.stderr)
            return 1

        send(args.sock, [
            f"var set gimbal_target_up {args.up_target:.2f}",
            f"var set gimbal_target_down {args.high:.2f}",
        ])
        print(f"等待 3.0s 到位初始点 {args.high:.1f}° …")
        time.sleep(3.0)

        send(args.sock, ["log on gimbal_pitch_down"])
        time.sleep(0.2)
        start_line = line_count(args.log) + 1
        print(f"开始性能测试（日志从第 {start_line} 行起算，共 {len(seq) - 1} 次切换）")

        try:
            for tgt in seq[1:]:
                print(f"  → 切换目标角 {tgt:.1f}°，观测 {args.dwell:.1f}s …")
                send(args.sock, [f"var set gimbal_target_down {tgt:.2f}"])
                time.sleep(args.dwell)
        finally:
            send(args.sock, [
                f"var set gimbal_target_down {args.restore:.2f}",
                "log off gimbal_pitch_down",
            ])
            print(f"已恢复目标角 {args.restore:.1f}° 并关闭日志流")

    samples = parse_log(args.log, start_line)
    segs = [s for s in split_segments(samples) if len(s) >= 200]
    if len(segs) < 2:
        print(f"有效切换段不足（仅 {len(segs)} 段，日志起始行 {start_line}），请检查程序是否使能", file=sys.stderr)
        return 1

    print()
    print("段次   切换过程        超调(°)   ±1.0°到位(s)   ±0.5°到位(s)   稳态残差(°)   最大|误差|(°)   抖动std(°)   峰值|力矩|(N·m)")
    results = []
    for idx in range(1, len(segs)):
        prev_now = statistics.fmean(s["now"] for s in segs[idx - 1][-50:])
        res = analyze_segment(segs[idx], prev_now)
        results.append(res)
        t10 = f"{res['ts_10']:.2f}" if res["ts_10"] is not None else "未进"
        t05 = f"{res['ts_05']:.2f}" if res["ts_05"] is not None else "未进"
        print(
            f" {idx:2d}    {res['from_deg']:5.1f}→{res['target']:5.1f}    "
            f"{res['overshoot']:6.3f}      {t10:>6}         {t05:>6}        "
            f"{res['mean_err']:+8.3f}       {res['max_abs_err']:7.3f}       "
            f"{res['std_now']:7.4f}        {res['max_torque']:6.2f}"
        )

    max_ov = max(r["overshoot"] for r in results)
    max_res = max(abs(r["mean_err"]) for r in results)
    max_std = max(r["std_now"] for r in results)

    print("------------------------------------------------------------------------------------------------------------")
    print(f"汇总：最大超调 {max_ov:.3f}°，最大稳态残差 {max_res:.3f}°，最大静止抖动 std {max_std:.4f}°")
    if max_ov <= 0.3 and max_res <= 0.5 and max_std <= 0.08:
        print("结论：达标（无明显超调、稳态残差小、静止无抖动）")
    else:
        print("结论：有待微调 —— 超调大则加 kd/减 kp；残差大则增 ki 或 i_max；抖动大则减 kp/kd")

    return 0


if __name__ == "__main__":
    sys.exit(main())
