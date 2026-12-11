#!/usr/bin/env python3
"""上 pitch 控制器残差审计 —— 打印全部控制器参数，逐段拆开残差的来源。

只读日志 + 读源码里的配置，不动程序、不控电机。日志来自
`log on gimbal_pitch_up`（gimbal_pitch_perf.py / 手工采集都行）。

拆解关系（PitchUp::Compute）：

    torque = LQR - ẑ₃/b0
    LQR    = -(K1·err + K2·ω)          （err = now - target，rad）
    稳态   ：err ≈ -(τ_hold + ẑ₃/b0) / K1

所以每个保持段打印：实测残差、保持力矩（tau_out）、ESO 分担（ẑ₃/b0）、
LQR 分担（-K1·err）、重力模型力矩（gs·sinθ + gc·cosθ），并判断残差是
死区、限幅、ESO 没收敛，还是 LQR 增益顶不住。

用法：
    python3 scripts/pitch_residual_audit.py                       # 分析最近 4 个保持段
    python3 scripts/pitch_residual_audit.py --last 6
    python3 scripts/pitch_residual_audit.py --log /tmp/dust.log --from 1000 --to 3000
"""

import argparse
import math
import re
import statistics
import sys

FIELD = re.compile(r"(\w+)=(-?[\d.]+)")
ANSI = re.compile(r"\x1b\[[0-9;]*[A-Za-z]")
NUMBER = re.compile(r"-?\d+(?:\.\d+)?(?:[eE][-+]?\d+)?")
LOG_DEFAULT = "/tmp/dust.log"
CONFIG_DEFAULT = "project/thread/gimbal/trd_gimbal.hpp"

# 辨识出的对象模型（scripts/gimbal_identify_fit.py / gimbal_lqr_tune.py 的默认值）
J_DEFAULT = 0.003483
B_DEFAULT = 0.02043
C_DEFAULT = 0.1328
D_DEFAULT = 0.0180
GSIN_DEFAULT = 0.041619
GCOS_DEFAULT = 0.315195


def parse_config(path):
    """从 trd_gimbal.hpp 里抠出 kPitchUpConfig 的全部数值（按声明顺序）"""
    with open(path, "r", encoding="utf-8", errors="replace") as handle:
        text = handle.read()

    start = text.find("kPitchUpConfig")
    if start < 0:
        raise ValueError(f"{path} 里找不到 kPitchUpConfig")
    end = text.find("};", start)
    block = text[start:end]
    block = re.sub(r"//.*", "", block)
    values = [float(x) for x in NUMBER.findall(block)]

    # 声明顺序：lqr_k[2], eso_bandwidth, eso_b0, torque_max,
    #           position_min(度表达式), position_max(度表达式),
    #           speed_thresh, deadband(度表达式), freeze_div
    if len(values) < 10:
        raise ValueError(f"kPitchUpConfig 解析出 {len(values)} 个值，按声明应有 10 个")
    return {
        "lqr_k": (values[0], values[1]),
        "eso_bandwidth": values[2],
        "eso_b0": values[3],
        "torque_max": values[4],
        "position_min_deg": values[5],
        "position_max_deg": values[6],
        "speed_thresh": values[7],
        "deadband_deg": values[8],
        "freeze_div": values[9],
    }


def print_config(cfg, args):
    print("=" * 78)
    print("控制器参数（project/thread/gimbal/trd_gimbal.hpp）")
    print(f"  LQR K              = [{cfg['lqr_k'][0]:.6f}, {cfg['lqr_k'][1]:.6f}]  "
          f"(角度项 N·m/rad, 角速度项 N·m·s/rad)")
    print(f"  ESO 带宽 ωo        = {cfg['eso_bandwidth']:.3f} rad/s")
    print(f"  ESO b0 = 1/J       = {cfg['eso_b0']:.3f} rad/s²/N·m（对象 J ≈ {1.0 / cfg['eso_b0']:.6f}）")
    print(f"  力矩上限           = {cfg['torque_max']:.3f} N·m")
    print(f"  角度限位           = [{cfg['position_min_deg']:.2f}, {cfg['position_max_deg']:.2f}]°")
    print(f"  停住判据 |ω|       = {cfg['speed_thresh']:.3f} rad/s")
    print(f"  死区               = {cfg['deadband_deg']:.3f}°")
    print(f"  停住时 ESO 降频    = 每 {cfg['freeze_div']:.0f} 拍更新一次")
    print("对象模型（辨识值，可用 --J/--b/--c/--d/--gsin/--gcos 覆盖）")
    print(f"  J={args.J:.6f} N·m·s²/rad   b={args.b:.5f} N·m·s/rad   "
          f"c={args.c:.4f} N·m   d={args.d:.4f} N·m")
    print(f"  重力 τg(θ) = {args.gsin:.6f}·sinθ + {args.gcos:.6f}·cosθ  N·m")
    print("=" * 78)


def parse_log(path, first, last):
    """取 [first, last] 行里的 gimbal_pitch_up 数据行"""
    samples = []
    with open(path, "r", encoding="utf-8", errors="replace") as handle:
        for index, line in enumerate(handle, start=1):
            if index < first:
                continue
            if index > last:
                break
            line = ANSI.sub("", line)
            if "e_deg=" not in line or "tau_out=" not in line:
                continue
            fields = dict()
            for key, value in FIELD.findall(line):
                try:
                    fields[key] = float(value)
                except ValueError:
                    continue
            if not all(k in fields for k in ("target", "now", "omega", "torque", "tau_out", "z3", "dt")):
                continue
            if fields.get("st", 2.0) != 2.0:
                continue
            if fields.get("imu_fresh", 1.0) < 0.5:
                continue
            samples.append(fields)
    return samples


def split_runs(samples, min_duration_s):
    """按 target 不变的连续段切分，过短的段丢掉（过渡段不算稳态）"""
    runs, current = [], []
    for item in samples:
        if current and abs(item["target"] - current[-1]["target"]) > 1e-3:
            runs.append(current)
            current = []
        current.append(item)
    if current:
        runs.append(current)

    kept = []
    for run in runs:
        duration = sum(item["dt"] for item in run)
        if duration >= min_duration_s:
            kept.append(run)
    return kept


def audit_run(run, cfg, args):
    """单段稳态的残差拆解"""
    dt = statistics.fmean(item["dt"] for item in run)
    target = statistics.fmean(item["target"] for item in run)
    now = [item["now"] for item in run]
    err = [(item["now"] - item["target"]) for item in run]   # 段内 target 恒定
    err_rad = math.radians(statistics.fmean(err))
    omega = statistics.fmean(item["omega"] for item in run)
    torque = statistics.fmean(item["torque"] for item in run)
    tau_out = statistics.fmean(item["tau_out"] for item in run)
    z3 = statistics.fmean(item["z3"] for item in run)
    z3_std = statistics.pstdev([item["z3"] for item in run])
    now_rad = math.radians(statistics.fmean(now))

    b0 = cfg["eso_b0"]
    k1, k2 = cfg["lqr_k"]

    lqr_log = torque + z3 / b0                    # 由 torque = LQR - z3/b0 反推
    lqr_gain = -(k1 * err_rad + k2 * omega)       # 由增益和状态正算
    eso_torque = z3 / b0
    gravity = args.gsin * math.sin(now_rad) + args.gcos * math.cos(now_rad)
    friction = args.b * omega + args.c * (1.0 if omega > 0.0 else (-1.0 if omega < 0.0 else 0.0)) + args.d
    err_pred_rad = -(tau_out + eso_torque) / k1 if abs(k1) > 0.0 else 0.0
    err_pred = math.degrees(err_pred_rad)

    print(f"目标 {target:+7.2f}°   样本 {len(run):5d}（{len(run) * dt:.2f}s）")
    print(f"  量测 now          {statistics.fmean(now):+8.3f}°  残差 err {statistics.fmean(err):+7.3f}°"
          f"（std {statistics.pstdev(err):.3f}°，峰峰 {max(err) - min(err):.3f}°）")
    print(f"  电机 tau_out      {tau_out:+8.4f} N·m      控制 torque {torque:+8.4f} N·m"
          f"（差 {torque - tau_out:+.4f}）")
    print(f"  LQR 分担          {lqr_log:+8.4f} N·m（由 torque 反推）  "
          f"{lqr_gain:+8.4f} N·m（由 K·x 正算，差 {lqr_log - lqr_gain:+.4f}）")
    print(f"    └ -K1·err       {-k1 * err_rad:+8.4f} N·m   -K2·ω {-k2 * omega:+8.4f} N·m")
    print(f"  ESO 分担 ẑ₃/b0    {eso_torque:+8.4f} N·m（ẑ₃ {z3:+8.2f} rad/s²，std {z3_std:.2f}）")
    print(f"  重力模型 τg        {gravity:+8.4f} N·m      摩擦模型 {friction:+8.4f} N·m"
          f"（tau_out 只输出 {tau_out:+.4f}）")
    print(f"  按力矩反推的稳态残差 ≈ {err_pred:+7.3f}°（实测 {statistics.fmean(err):+7.3f}°，"
          f"差 {statistics.fmean(err) - err_pred:+.3f}°）")

    flags = []
    if abs(torque) >= cfg["torque_max"] - 1e-3:
        flags.append("力矩顶到限幅")
    if abs(statistics.fmean(err)) <= cfg["deadband_deg"]:
        flags.append(f"残差在死区 {cfg['deadband_deg']:.2f}° 内，LQR 被清零")
    if abs(eso_torque) < 0.2 * max(abs(tau_out), 1e-6):
        flags.append("ESO 只承担了 <20% 的保持力矩 → 残差主要由 LQR 用角度误差顶")
    if abs(z3_std) > 0.3:
        flags.append(f"ẑ₃ 抖动 std {z3_std:.2f} rad/s²（ESO 在把噪声当扰动）")
    if abs(statistics.fmean(err) - err_pred) > 0.3:
        flags.append("实测残差与力矩反推值差 >0.3°（有未建模力矩：摩擦/齿隙/预紧）")
    print("  判读：" + ("；".join(flags) if flags else "未命中已知来源，残差与参数基本自洽"))
    print()


def main():
    parser = argparse.ArgumentParser(description="上 pitch 控制器残差审计（打印全部参数 + 拆解残差）")
    parser.add_argument("--log", default=LOG_DEFAULT)
    parser.add_argument("--config", default=CONFIG_DEFAULT, help="trd_gimbal.hpp 路径")
    parser.add_argument("--from", dest="first", type=int, default=1)
    parser.add_argument("--to", dest="stop", type=int, default=10 ** 9)
    parser.add_argument("--last", type=int, default=4, help="只分析最后 N 个保持段（默认 4）")
    parser.add_argument("--min-duration", type=float, default=0.5, help="段最短时长 s（默认 0.5）")
    parser.add_argument("--skip", type=float, default=0.5, help="每段开头跳过的过渡时间 s（默认 0.5）")
    parser.add_argument("--J", type=float, default=J_DEFAULT)
    parser.add_argument("--b", type=float, default=B_DEFAULT)
    parser.add_argument("--c", type=float, default=C_DEFAULT)
    parser.add_argument("--d", type=float, default=D_DEFAULT)
    parser.add_argument("--gsin", type=float, default=GSIN_DEFAULT)
    parser.add_argument("--gcos", type=float, default=GCOS_DEFAULT)
    args = parser.parse_args()

    try:
        cfg = parse_config(args.config)
    except (OSError, ValueError) as error:
        print(f"读配置失败: {error}", file=sys.stderr)
        return 1

    print_config(cfg, args)

    try:
        samples = parse_log(args.log, args.first, args.stop)
    except OSError as error:
        print(f"打不开日志: {error}", file=sys.stderr)
        return 1

    if not samples:
        print("没解析到样本：确认日志里有 gimbal_pitch_up 的 e_deg=/tau_out= 行。", file=sys.stderr)
        return 1

    runs = split_runs(samples, args.min_duration)
    if not runs:
        print(f"没有持续 {args.min_duration:.1f}s 以上的保持段。", file=sys.stderr)
        return 1

    print(f"日志 {args.log}：{len(samples)} 拍，{len(runs)} 个保持段，分析最后 {args.last} 段"
          f"（每段跳过开头 {args.skip:.1f}s）")
    print()
    audit_args = args
    for run in runs[-args.last:]:
        skipped, elapsed = [], 0.0
        for item in run:
            if elapsed >= audit_args.skip:
                skipped.append(item)
            elapsed += item["dt"]
        if len(skipped) >= 100:
            audit_run(skipped, cfg, audit_args)

    return 0


if __name__ == "__main__":
    sys.exit(main())
