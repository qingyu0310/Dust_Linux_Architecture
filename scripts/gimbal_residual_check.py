#!/usr/bin/env python3
"""云台上 pitch 残差诊断 —— 脚本自己给目标、控电机、开日志流、做分析。

判断残差来自 IMU 俯仰角抖动，还是控制器/对象问题：
读 `gimbal_pitch_up` 打出的行（target/now/e_deg/omega/gyro/torque/tau_out/st/
imu_fresh/dt），把残差 err = wrap(now - target) 拆成高频与低频两部分：

- 高频部分和 `now` 的高频抖动做一元回归，看 IMU 抖动能解释多少（R²、斜率）；
- 低频部分看均值与标准差（稳态残差 / 跟踪误差 / 低频振荡）；
- err 与 target 速度的相关性判断是滞后还是超前（负=跟不上，正=超调）；
- 附带 err 与 torque / omega 的相关性。

用法（默认让电机走正反阶跃，不是只静止保持）：
    ./scripts/gimbal_residual_check.py                  # 目标 0°±5°，2 s 一翻，共 12 s
    ./scripts/gimbal_residual_check.py --mode sine --amp 3 --freq 0.5
    ./scripts/gimbal_residual_check.py --offline --log /tmp/dust.log   # 只分析已有日志

模式（--mode）：
    step  正反阶跃：mid±amp，每 --step-period 秒翻一次（默认）
    sine  正弦：mid + amp·sin(2π·freq·t)
    hold  只保持中间值（旧行为）

前提：
    1. dust_app 在跑，且 stdout 落盘：dust run 2>&1 | tee /tmp/dust.log
    2. 下 pitch 已到工作点（takeover 需要 down pitch 到位），SA 已开
    3. 构建开了 shell 套接字通道（启动日志会有 "shell socket listening"）
"""

import argparse
import math
import re
import socket
import subprocess
import sys
import time

FIELD = re.compile(r"(\w+)=(-?[\d.]+)")
GYRO = re.compile(r"gyro=(-?[\d.]+)/(-?[\d.]+)/(-?[\d.]+)")
ANSI = re.compile(r"\x1b\[[0-9;]*[A-Za-z]")
DEFAULT_SOCK = "/tmp/dust.sock"
DEFAULT_LOG = "/tmp/dust.log"


def connect(path):
    """连 dust_app 的 shell 套接字"""
    try:
        sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        sock.connect(path)
        return sock
    except OSError as error:
        print(f"连接套接字 {path} 失败：{error}", file=sys.stderr)
        print("先确认 dust_app 在跑、构建开了 CONFIG_DUST_CMD_SHELL_SOCKET。", file=sys.stderr)
        return None


def send_line(sock, line):
    """往套接字写一条命令"""
    sock.sendall((line + "\n").encode())


def wrap_deg(angle):
    """角度归约到 [-180, 180)"""
    return (angle + 180.0) % 360.0 - 180.0


def mean(values):
    return sum(values) / len(values) if values else 0.0


def std(values):
    if len(values) < 2:
        return 0.0
    m = mean(values)
    return math.sqrt(sum((x - m) ** 2 for x in values) / (len(values) - 1))


def percentile(values, ratio):
    if not values:
        return 0.0
    ordered = sorted(abs(x) for x in values)
    index = min(int(ratio * (len(ordered) - 1)), len(ordered) - 1)
    return ordered[index]


def pearson(a, b):
    if len(a) < 3 or len(a) != len(b):
        return 0.0
    ma, mb = mean(a), mean(b)
    sa = math.sqrt(sum((x - ma) ** 2 for x in a))
    sb = math.sqrt(sum((y - mb) ** 2 for y in b))
    if sa <= 0.0 or sb <= 0.0:
        return 0.0
    return sum((x - ma) * (y - mb) for x, y in zip(a, b)) / (sa * sb)


def moving_average(values, half):
    """中心滑动平均；窗口不完整的两端不参与（返回等长列表，两端为 None）"""
    out = [None] * len(values)
    width = 2 * half + 1
    if len(values) < width:
        return out
    window = sum(values[:width])
    for i in range(half, len(values) - half):
        if i > half:
            window += values[i + half] - values[i - half - 1]
        out[i] = window / width
    return out


def count_lines(path):
    """数当前日志行数，用来判断日志是否为空"""
    try:
        with open(path, "rb") as handle:
            return sum(1 for _ in handle)
    except OSError:
        return 0


def tail_window(samples, hold):
    """取日志末尾 hold 秒的样本，作为本次采集窗口（tee 块缓冲，行号不可靠）"""
    if not samples:
        return samples
    dt = mean([item["dt"] for item in samples])
    if dt <= 0.0:
        return samples
    count = int(hold / dt)
    return samples[-count:] if 0 < count < len(samples) else samples


def parse_log(path, start):
    """读日志，返回样本列表；字段解析失败或不是 pitch_up 的行跳过

    DBG 输出行里不带流名（流名只用于 `log on` 选中），所以按字段识别：
    pitch_up 的日志行同时有 `e_deg=` 和 `tau_out=`。
    """
    samples = []
    with open(path, "r", encoding="utf-8", errors="replace") as handle:
        for index, line in enumerate(handle, start=1):
            if index < start:
                continue
            line = ANSI.sub("", line)
            if "e_deg=" not in line or "tau_out=" not in line:
                continue

            fields = dict()
            for key, value in FIELD.findall(line):
                try:
                    fields[key] = float(value)
                except ValueError:
                    continue

            required = ("target", "now", "omega", "torque", "tau_out", "dt")
            if not all(key in fields for key in required):
                continue
            if fields["dt"] <= 0.0:
                continue
            if fields.get("st", 2.0) != 2.0:        # 只统计已使能状态
                continue
            if fields.get("imu_fresh", 1.0) < 0.5:  # 姿态不新鲜时控制器没出力
                continue

            gyro = GYRO.search(line)
            if gyro:
                gx, gy, gz = (float(gyro.group(i)) for i in (1, 2, 3))
                fields["gyro_norm"] = math.sqrt(gx * gx + gy * gy + gz * gz)

            samples.append(fields)
    return samples


def analyze(samples, window_s, stationary_omega, noise_gyro):
    """整段做高低频分解，汇总统计量（目标可以一直在变）"""
    dt = mean([item["dt"] for item in samples])
    if dt <= 0.0:
        return None
    half = max(1, int(round(window_s / 2.0 / dt)))

    now = [item["now"] for item in samples]
    target = [item["target"] for item in samples]
    err = [wrap_deg(item["now"] - item["target"]) for item in samples]
    torque = [item["torque"] for item in samples]
    omega = [item["omega"] for item in samples]

    smooth_now = moving_average(now, half)
    smooth_err = moving_average(err, half)

    # 目标阶跃沿附近不能用来判 IMU 抖动：step 的边缘在 HP 里能量很大，会把噪声相关性冲掉
    exclude = [False] * len(samples)
    for i in range(1, len(samples)):
        if abs(target[i] - target[i - 1]) > 1e-3:
            for j in range(max(0, i - half), min(len(samples), i + half + 1)):
                exclude[j] = True

    hp_now_all, hp_err_all, lp_err_all = [], [], []
    stationary_err = []

    for i, item in enumerate(samples):
        hp_now = None if smooth_now[i] is None else now[i] - smooth_now[i]
        hp_err = None if smooth_err[i] is None else err[i] - smooth_err[i]

        if hp_now is not None and hp_err is not None and not exclude[i]:
            hp_now_all.append(hp_now)
            hp_err_all.append(hp_err)
            lp_err_all.append(err[i] - hp_err)

        if abs(item["omega"]) < stationary_omega:
            stationary_err.append(err[i])

    # target 速度：判断跟踪误差是滞后还是超调
    target_velocity = []
    for i in range(1, len(target)):
        target_velocity.append((target[i] - target[i - 1]) / dt)
    target_velocity.insert(0, 0.0)

    # 运动中的"噪声底"：陀螺接近零的样本里，now 的高频就是 IMU 估计抖动
    noise_residuals = []
    for i in range(half, len(samples) - half):
        if exclude[i]:
            continue
        gyro_norm = samples[i].get("gyro_norm")
        if gyro_norm is None:
            continue
        if gyro_norm < noise_gyro and abs(omega[i]) < stationary_omega:
            noise_residuals.append(now[i] - smooth_now[i])

    # target→now 最佳滞后（采样点）：正值表示 now 滞后于 target
    best_lag, best_corr = 0, -2.0
    max_lag = min(200, len(samples) // 4)
    for lag in range(-max_lag, max_lag + 1):
        if lag >= 0:
            a, b = target[:len(target) - lag], now[lag:]
        else:
            a, b = target[-lag:], now[:len(now) + lag]
        c = pearson(a, b)
        if c > best_corr:
            best_lag, best_corr = lag, c

    zero_torque = sum(1 for value in torque if abs(value) < 1e-6)

    result = {
        "samples": len(samples),
        "duration": sum(item["dt"] for item in samples),
        "target_range": max(target) - min(target) if target else 0.0,
        "zero_torque_ratio": zero_torque / len(torque) if torque else 1.0,
        "err_mean": mean(err),
        "err_std": std(err),
        "err_rms": math.sqrt(mean([e * e for e in err])),
        "err_p95": percentile(err, 0.95),
        "err_max": max((abs(x) for x in err), default=0.0),
        "hp_err_std": std(hp_err_all),
        "hp_now_std": std(hp_now_all),
        "hp_corr": pearson(hp_err_all, hp_now_all),
        "lp_err_std": std(lp_err_all),
        "stationary_err_mean": mean(stationary_err),
        "stationary_err_std": std(stationary_err),
        "stationary_count": len(stationary_err),
        "corr_torque": pearson(err, torque),
        "corr_omega": pearson(err, omega),
        "corr_target_vel": pearson(err, target_velocity),
        "noise_floor": std(noise_residuals),
        "noise_samples": len(noise_residuals),
        "lag_ms": best_lag * dt * 1000.0,
        "lag_corr": best_corr,
    }

    # err 高频分量对 now 高频抖动做一元回归：err = a·now + b
    if len(hp_err_all) >= 3 and std(hp_now_all) > 0.0:
        ma, mb = mean(hp_now_all), mean(hp_err_all)
        sxx = sum((x - ma) ** 2 for x in hp_now_all)
        sxy = sum((x - ma) * (y - mb) for x, y in zip(hp_now_all, hp_err_all))
        slope = sxy / sxx if sxx > 0.0 else 0.0
        result["hp_slope"] = slope
        result["hp_r2"] = result["hp_corr"] ** 2
        result["hp_unexplained_std"] = math.sqrt(max(result["hp_err_std"] ** 2 - slope ** 2 * std(hp_now_all) ** 2, 0.0))
    else:
        result["hp_slope"] = 0.0
        result["hp_r2"] = 0.0
        result["hp_unexplained_std"] = result["hp_err_std"]

    return result


def print_report(result, args):
    print(f"样本: {result['samples']} 拍 / {result['duration']:.2f} s，目标行程 {result['target_range']:.2f}°")
    print(f"残差 err = now - target（deg）: 均值 {result['err_mean']:+.3f}  RMS {result['err_rms']:.3f}  "
          f"标准差 {result['err_std']:.3f}  |err| p95 {result['err_p95']:.3f}  最大 {result['err_max']:.3f}")
    print(f"IMU 俯仰角高频抖动（HP > {args.window:.2f} s）: 标准差 {result['hp_now_std']:.3f} deg")
    print(f"残差高频分量: 标准差 {result['hp_err_std']:.3f} deg，与 IMU 抖动相关 {result['hp_corr']:+.3f}")
    print(f"  └─ 回归 err_hp = {result['hp_slope']:+.3f}·now_hp：R²={result['hp_r2']:.2f}，"
          f"未被 IMU 解释的高频标准差 {result['hp_unexplained_std']:.3f} deg")
    print(f"残差低频分量: 标准差 {result['lp_err_std']:.3f} deg")
    print(f"静止段（|omega| < {args.stationary_omega:.2f} rad/s）: 均值 {result['stationary_err_mean']:+.3f} deg，"
          f"标准差 {result['stationary_err_std']:.3f} deg（{result['stationary_count']} 拍）")
    print(f"相关性: err↔torque {result['corr_torque']:+.3f}，err↔omega {result['corr_omega']:+.3f}，"
          f"err↔target速度 {result['corr_target_vel']:+.3f}（负=跟不上，正=超调）")
    print(f"IMU 噪声底（陀螺≈0 的样本，{result['noise_samples']} 拍）: 标准差 {result['noise_floor']:.3f} deg")
    print(f"target→now 最佳滞后: {result['lag_ms']:+.0f} ms（相关 {result['lag_corr']:+.3f}）")

    print()
    if result["zero_torque_ratio"] > 0.9:
        print(f"提示: {100.0 * result['zero_torque_ratio']:.0f}% 样本 torque≈0，疑似上 pitch 未接管；"
              "先确认下 pitch 到位、出现 `gimbal up pitch takeover`。")

    if result["samples"] < 200:
        print("结论: 样本太少（< 200 拍），加长 --hold 或确认日志流已开。")
        return

    noise_ok = result["noise_samples"] >= 50
    hp_at_floor = noise_ok and result["hp_err_std"] <= max(1.5 * result["noise_floor"], 0.10)
    hp_dominant = hp_at_floor and result["hp_err_std"] > 0.05
    static_bias = abs(result["stationary_err_mean"]) > 1.0
    tracking = result["err_rms"] > 0.30 or result["lag_ms"] > 10.0
    low_osc = result["lp_err_std"] > 0.50
    travel = result["target_range"]

    if hp_dominant:
        print(f"结论: 残差主要来自 IMU 俯仰角抖动 —— 高频残差 {result['hp_err_std']:.3f} deg "
              f"已落在 IMU 噪声底（{result['noise_floor']:.3f} deg）附近，"
              f"与 now 高频相关 {result['hp_corr']:+.3f}（R²={result['hp_r2']:.2f}）。")
        print("      下一步：先看 IMU 静态噪声/机械振动，不是先调 LQR。")
    elif static_bias:
        print(f"结论: 稳态残差占主导 —— 静止段平均误差 {result['stationary_err_mean']:+.3f} deg，"
              "属于控制器/对象侧（ESO 扰动估计、摩擦、重力补偿），不是 IMU 抖动。")
        print("      下一步：看 z3 是否收敛到顶住负载的值、限幅/死区是否生效。")
    elif tracking:
        if result["lag_ms"] > 10.0:
            print(f"结论: 跟踪滞后 {result['lag_ms']:+.0f} ms（target→now 相关 {result['lag_corr']:+.3f}）—— "
                  "属于控制器/对象侧（带宽、阻尼、延迟），不是 IMU 抖动。")
        elif abs(result["corr_torque"]) > 0.60:
            print(f"结论: 跟踪误差与力矩强相关（{result['corr_torque']:+.3f}），闭环在追但压不住 —— "
                  "属于控制器/对象侧（增益/扰动估计）。")
        else:
            print(f"结论: 跟踪误差 RMS {result['err_rms']:.3f}°（滞后 {result['lag_ms']:+.0f} ms），"
                  "高频抖动解释不了它 —— 属于控制器/对象侧（跟踪带宽/阻尼），不是 IMU 抖动。")
        print(f"      RMS {result['err_rms']:.3f}° / 目标行程 {travel:.2f}°"
              f"（占 {100.0 * result['err_rms'] / travel:.1f}%，仅参考），下一步调 LQR/ESO。")
    elif low_osc:
        print(f"结论: 残差低频分量 {result['lp_err_std']:.3f} deg，存在低频振荡/极限环，"
              "属于控制器侧（ESO 带宽/死区/静摩擦翻转）。")
        print(f"      下一步：看 err 与 torque 的相关（当前 {result['corr_torque']:+.3f}），确认是否自激。")
    elif noise_ok:
        print(f"结论: 残差很小（RMS {result['err_rms']:.3f} deg），与 IMU 噪声底 "
              f"{result['noise_floor']:.3f} deg 同量级，IMU 抖动和控制器都不是主因。")
    else:
        print(f"结论: 残差很小（RMS {result['err_rms']:.3f} deg），IMU 抖动、力矩、目标速度都不显著相关。")


def drive_and_collect(args):
    """设目标 → 等稳定 → 开流 → 按波形控电机 → 关流 → 写回目标

    返回 True=采集完成。不记行号：stdout 经过 tee 是块缓冲，行号会滞后，
    统一按"日志末尾 --hold 秒"取本次窗口。
    """
    if count_lines(args.log) == 0:
        print(f"找不到日志或日志为空：{args.log}", file=sys.stderr)
        print("用 `dust run 2>&1 | tee /tmp/dust.log` 起程序，再重跑本脚本。", file=sys.stderr)
        return False

    sock = connect(args.sock)
    if sock is None:
        return False

    try:
        send_line(sock, f"var set gimbal_target_up {args.target:.3f}")
        time.sleep(args.settle)

        send_line(sock, f"log on {args.stream}")

        print(f"采集: 模式 {args.mode}，中心 {args.target:.2f}°，幅值 {args.amp:.2f}°，"
              f"保持 {args.hold:.1f} s")

        start = time.monotonic()
        command_period = args.update_period

        while True:
            elapsed = time.monotonic() - start
            if elapsed >= args.hold:
                break

            if args.mode == "step":
                sign = 1.0 if int(elapsed / args.step_period) % 2 == 0 else -1.0
                value = args.target + args.amp * sign
            elif args.mode == "sine":
                value = args.target + args.amp * math.sin(2.0 * math.pi * args.freq * elapsed)
            else:
                value = args.target

            value = max(-args.limit, min(args.limit, value))
            send_line(sock, f"var set gimbal_target_up {value:.3f}")
            time.sleep(command_period)

        send_line(sock, f"log off {args.stream}")
        send_line(sock, f"var set gimbal_target_up {args.target:.3f}")
        print("采集完成，目标已写回中心值")

        time.sleep(0.5)   # 等 tee 把缓冲里的日志落盘
    finally:
        sock.close()

    instances = 0
    try:
        result = subprocess.run(["pgrep", "-c", "-f", "dust_app"], capture_output=True, text=True)
        instances = int(result.stdout.strip() or 0)
    except (OSError, ValueError):
        pass
    if instances > 1:
        print(f"!! 有 {instances} 个 dust_app 在跑：套接字与日志可能分属不同进程，先只留一个。")

    return True


def main():
    parser = argparse.ArgumentParser(description="云台上 pitch 残差诊断（脚本自己控电机、开流、分析）")
    parser.add_argument("--offline", action="store_true", help="只分析已有日志，不驱动套接字")
    parser.add_argument("--log", default=DEFAULT_LOG, help=f"日志文件（默认 {DEFAULT_LOG}）")
    parser.add_argument("--sock", default=DEFAULT_SOCK, help=f"shell 套接字（默认 {DEFAULT_SOCK}）")
    parser.add_argument("--from", dest="start", type=int, default=None, help="offline 模式的起始行号")
    parser.add_argument("--stream", default="gimbal_pitch_up", help="日志流名（默认 gimbal_pitch_up）")
    parser.add_argument("--mode", choices=("step", "sine", "hold"), default="step",
                        help="目标波形：step=正反阶跃（默认）、sine=正弦、hold=只保持")
    parser.add_argument("--target", type=float, default=0.0, help="目标中心角 deg（默认 0）")
    parser.add_argument("--amp", type=float, default=5.0, help="阶跃/正弦幅值 deg（默认 5）")
    parser.add_argument("--step-period", type=float, default=2.0, help="阶跃翻转周期 s（默认 2）")
    parser.add_argument("--freq", type=float, default=0.5, help="正弦频率 Hz（默认 0.5）")
    parser.add_argument("--limit", type=float, default=20.0, help="目标角限位 deg（默认 20，与软件限位一致）")
    parser.add_argument("--update-period", type=float, default=0.01,
                        help="目标指令更新周期 s（默认 0.01；太大会把指令量化当成控制滞后）")
    parser.add_argument("--hold", type=float, default=12.0, help="采集时长 s（默认 12）")
    parser.add_argument("--settle", type=float, default=1.5, help="设目标后等稳定的时间 s（默认 1.5）")
    parser.add_argument("--window", type=float, default=0.2, help="高低频分解窗口 s（默认 0.2）")
    parser.add_argument("--stationary-omega", type=float, default=0.05,
                        help="静止判据 |omega| 上限 rad/s（默认 0.05）")
    parser.add_argument("--noise-gyro", type=float, default=0.05,
                        help="噪声底判据 |gyro| 上限 rad/s（默认 0.05）")
    args = parser.parse_args()

    try:
        if args.offline:
            start = 1 if args.start is None else args.start
            samples = parse_log(args.log, start)
        else:
            if not drive_and_collect(args):
                return 1
            samples = tail_window(parse_log(args.log, 1), args.hold)

            # tee/stdio 缓冲会让窗口头部混进上一次采集的尾巴；按本次幅值把越界样本剔掉
            if args.mode != "hold":
                edge = args.amp + 0.5
                while samples and abs(samples[0]["target"] - args.target) > edge:
                    samples.pop(0)
    except OSError as error:
        print(f"打不开日志: {error}", file=sys.stderr)
        return 1

    if not samples:
        print("没解析到样本：确认日志里有 gimbal_pitch_up 的 e_deg= 行。", file=sys.stderr)
        return 1

    result = analyze(samples, args.window, args.stationary_omega, args.noise_gyro)
    if result is None:
        print("样本 dt 无效，无法分析。", file=sys.stderr)
        return 1

    print_report(result, args)
    return 0


if __name__ == "__main__":
    sys.exit(main())
