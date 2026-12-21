#!/usr/bin/env python3
"""小 yaw 静止/低速震动诊断脚本：采集 gimbal_small_yaw 并定位震动来源（摩擦前馈 vs PID vs 量化）。

做法（通过 /tmp/dust.sock 采集 --dur 秒）：
    1. 保持 gimbal_target_small_yaw = --target（默认 0°），开启 gimbal_small_yaw 日志流；
    2. 采集 --dur 秒后关流；
    3. 计算：
       - 角度峰峰值、std、DFT 主震荡频率（1~100 Hz）；
       - 指令力矩 torque 与实测力矩 tau_out 的峰峰值、逐拍 Δtorque、正负翻转率；
       - 重算摩擦前馈 tau_fric = c * tanh(omega_joint / ws) 的抖动幅值及与总力矩的相关性，
         直接判断震动是否由“零速过零斜率 c/ws > kd”引起。

用法：
    ./scripts/gimbal_small_yaw_vib.py
    ./scripts/gimbal_small_yaw_vib.py --dur 6 --c 0.335 --ws 0.1
    ./scripts/gimbal_small_yaw_vib.py --analyze-only --log /tmp/dust.log --from 1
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
            sock.settimeout(2.0)
            sock.connect(sock_path)
            sock.sendall(b"req small_yaw_vib\n")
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
    samples = []
    with open(path, "r", encoding="utf-8", errors="replace") as handle:
        for idx, line in enumerate(handle, start=1):
            if idx < start:
                continue
            line = ANSI.sub("", line)
            fields = {}
            for key, value in FIELD.findall(line):
                try:
                    fields[key] = float(value)
                except ValueError:
                    continue
            dt = fields.get("dt", 0.0)
            if dt <= 0.0 or dt > 0.05:
                continue
            if all(k in fields for k in ("sm_j", "sm_w", "sm_tau")):
                samples.append({
                    "joint": fields["sm_j"],
                    "omega": fields["sm_w"],
                    "torque": fields["sm_tau"],
                    "tau_out": None,
                    "dt": dt,
                })
                continue
            if "joint=" in line and "mpos=" in line and "omega=" in line and all(k in fields for k in ("joint", "omega", "torque")):
                samples.append({
                    "joint": fields["joint"],
                    "omega": -fields["omega"],
                    "torque": -fields["torque"],
                    "tau_out": -fields["tau_out"] if "tau_out" in fields else None,
                    "dt": dt,
                })
    return samples


def dominant_freq(values, dt, f_min=1.0, f_max=80.0):
    n = len(values)
    if n < 100:
        return 0.0, 0.0
    mean = sum(values) / n
    centered = [v - mean for v in values]
    best_f, best_amp = 0.0, 0.0
    step = 0.5
    f = f_min
    while f <= f_max:
        w = 2.0 * math.pi * f * dt
        c = sum(centered[i] * math.cos(w * i) for i in range(n)) * 2.0 / n
        s = sum(centered[i] * math.sin(w * i) for i in range(n)) * 2.0 / n
        amp = math.hypot(c, s)
        if amp > best_amp:
            best_amp = amp
            best_f = f
        f += step
    return best_f, best_amp


def pearson(a, b):
    if len(a) < 3:
        return 0.0
    ma, mb = statistics.fmean(a), statistics.fmean(b)
    sa = math.sqrt(sum((x - ma) ** 2 for x in a))
    sb = math.sqrt(sum((y - mb) ** 2 for y in b))
    if sa <= 1e-12 or sb <= 1e-12:
        return 0.0
    return sum((x - ma) * (y - mb) for x, y in zip(a, b)) / (sa * sb)


def main():
    parser = argparse.ArgumentParser(description="小 yaw 震动原因诊断")
    parser.add_argument("--target", type=float, default=None, help="可选：先设置目标角（度），默认保持当前位置不动")
    parser.add_argument("--dur", type=float, default=5.0, help="采集时长 s")
    parser.add_argument("--c", type=float, default=0.30, help="当前 fric_coulomb N·m")
    parser.add_argument("--ws", type=float, default=0.80, help="当前 fric_smooth rad/s")
    parser.add_argument("--kd", type=float, default=0.95, help="当前 kd")
    parser.add_argument("-p", "--sock", default=SOCK_DEFAULT, help="套接字路径")
    parser.add_argument("-l", "--log", default=LOG_DEFAULT, help="日志路径")
    parser.add_argument("--analyze-only", action="store_true", help="只分析已有日志")
    parser.add_argument("--from", dest="start", type=int, default=1, help="离线分析起始行")
    parser.add_argument("-n", "--dry-run", action="store_true", help="只预览不执行")
    args = parser.parse_args()

    if args.dry_run:
        print(f"dry-run：目标 {args.target}°，采集 {args.dur}s，检查 c={args.c}, ws={args.ws}, kd={args.kd}")
        return 0

    start_line = args.start
    if not args.analyze_only:
        if not os.path.isfile(args.log):
            print(f"找不到日志 {args.log}", file=sys.stderr)
            return 1
        cmds = ["log on gimbal_yaw"]
        if args.target is not None:
            cmds.insert(0, f"var set gimbal_target_small_yaw {args.target:.2f}")
        send(args.sock, cmds)
        time.sleep(0.2)
        start_line = line_count(args.log) + 1
        tgt_desc = f"{args.target:.1f}°" if args.target is not None else "保持当前位置"
        print(f"开始采集 {args.dur:.1f}s（目标 {tgt_desc}，日志第 {start_line} 行起）…")
        try:
            time.sleep(args.dur)
        finally:
            send(args.sock, ["log off gimbal_yaw"])
            print("日志流已关")

    samples = parse_log(args.log, start_line)
    if len(samples) < 200:
        print(f"有效采样不足（{len(samples)} 帧）", file=sys.stderr)
        return 1

    dt = statistics.fmean(s["dt"] for s in samples)
    total_t = len(samples) * dt
    joints = [s["joint"] for s in samples]
    omegas = [s["omega"] for s in samples]
    torques = [s["torque"] for s in samples]
    tau_fric = [args.c * math.tanh(w / args.ws) if args.ws > 0 else 0.0 for w in omegas]

    j_pp = max(joints) - min(joints)
    j_std = statistics.stdev(joints)
    w_pp = max(omegas) - min(omegas)
    w_nonzero = sum(1 for w in omegas if abs(w) > 0.005) / len(omegas) * 100.0

    t_pp = max(torques) - min(torques)
    t_std = statistics.stdev(torques)
    dtau = [torques[i] - torques[i - 1] for i in range(1, len(torques))]
    rms_dtau = math.sqrt(sum(x * x for x in dtau) / len(dtau))
    flips = sum(1 for i in range(1, len(torques)) if torques[i] * torques[i - 1] < 0.0) / total_t

    f_dom, amp_dom = dominant_freq(torques, dt)
    f_j, amp_j = dominant_freq(joints, dt)
    tf_pp = max(tau_fric) - min(tau_fric)
    tf_std = statistics.stdev(tau_fric)
    corr_tf = pearson(torques, tau_fric)
    neg_damp = args.c / args.ws if args.ws > 0 else float("inf")

    print()
    print(f"采样：{len(samples)} 帧（{total_t:.2f} s，平均 dt={dt*1000:.2f} ms）")
    print(f"1) 角度与速度：")
    print(f"   joint 均值={statistics.fmean(joints):+.3f}°, 峰峰值={j_pp:.3f}°, std={j_std:.4f}°（主频 {f_j:.1f} Hz, 幅值 {amp_j:.4f}°）")
    print(f"   omega 峰峰值={w_pp:.3f} rad/s, 非零量化帧占比={w_nonzero:.1f}%")
    print(f"2) 力矩抖动：")
    print(f"   torque 峰峰值={t_pp:.3f} N·m, std={t_std:.4f} N·m, 逐拍 Δtorque RMS={rms_dtau:.4f} N·m")
    print(f"   torque 正负翻转={flips:.1f} 次/s, 力矩主震荡频率={f_dom:.1f} Hz（幅值 {amp_dom:.4f} N·m）")
    print(f"3) 摩擦前馈贡献重算（c={args.c}, ws={args.ws}）：")
    print(f"   零速等效负阻尼 c/ws = {neg_damp:.2f} N·m·s/rad（对比 kd={args.kd:.2f}）")
    print(f"   tau_fric 峰峰值={tf_pp:.3f} N·m, std={tf_std:.4f} N·m, 与总 torque 相关系数 r={corr_tf:+.3f}")
    print("----------------------------------------------------------------------")
    if neg_damp > args.kd and tf_std > 0.02 and corr_tf > 0.5:
        print(f"诊断结论：震动主要来自摩擦前馈过零放大（c/ws={neg_damp:.2f} > kd={args.kd:.2f}，r={corr_tf:+.2f}），")
        print("         12-bit omega 的单步量化台阶被放大成了自激微震；建议增大 ws（如 0.5~1.0）或降低 c / 增大 kd。")
    elif rms_dtau > 0.05:
        print("诊断结论：逐拍力矩跳变大，多半是微分项 kd 对角度/量化噪声放大，或与摩擦前馈耦合。")
    else:
        print("诊断结论：未检测到显著自激震荡（可能仅是零星静摩擦爬行）。")

    return 0


if __name__ == "__main__":
    sys.exit(main())
