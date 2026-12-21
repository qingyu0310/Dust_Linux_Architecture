#!/usr/bin/env python3
"""上 pitch 性能/抖动测试：多角度静止保持，量化"抖不抖"。

做法（不动程序，走套接字 + 日志）：
    1. 打开 gimbal_pitch_up 日志流；
    2. 逐个目标角：置目标 → 等 settle → 记录日志行号 → 采 capture 秒；
    3. 关流、目标归零；
    4. 分析每段：角度抖动（去趋势 RMS / 峰峰）、力矩抖动（逐拍变化、正负翻转率）、
       ESO 扰动估计抖动、电机角速度量化占比。

判读口径（脚本会直接给出结论行）：
    角度高频 RMS > 0.10°            → 肉眼可见的抖
    力矩正负翻转 > 20 次/秒          → 力矩在来回跳（限幅/量化/ESO 放大）
    z3 标准差 > 0.3 rad/s²          → ESO 把噪声当扰动放大进力矩

用法：
    ./scripts/gimbal_pitch_perf.py                        # 0 / ±5 / ±10 度，各保持 2 s
    ./scripts/gimbal_pitch_perf.py --targets 0,10 --hold 2 --capture 3
    ./scripts/gimbal_pitch_perf.py --analyze-only --log /tmp/dust.log --from 1000 --to 3000
"""

import argparse
import math
import re
import socket
import statistics
import sys
import time

FIELD = re.compile(r"(\w+)=(-?[\d.]+)")
ANSI = re.compile(r"\x1b\[[0-9;]*[A-Za-z]")
SOCK_DEFAULT = "/tmp/dust.sock"
LIMIT_DEG = 20.0        # 软件限位，--limit 覆盖
LOG_DEFAULT = "/tmp/dust.log"


def send(sock_path, lines):
    """给调试台套接字发命令行"""
    try:
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as sock:
            sock.settimeout(2.0)
            sock.connect(sock_path)
            sock.sendall(b"req pitch_perf\n")
            ack = sock.recv(1024).decode(errors="replace").strip()
            if not ack.startswith("OK"):
                raise RuntimeError(f"IPC 准入被拒绝: {ack}")
            for line in lines:
                sock.sendall((line + "\n").encode())
                time.sleep(0.02)
            sock.sendall(b"bye\n")
    except (OSError, RuntimeError) as error:
        print(f"!! 连接/通信失败 {sock_path}：{error}", file=sys.stderr)
        print("   确认程序在跑且只有一个实例", file=sys.stderr)
        raise SystemExit(1)


def send_timed(sock_path, lines, step):
    """一次连接、按 step 秒逐条发（用于正弦目标）"""
    try:
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as sock:
            sock.settimeout(2.0)
            sock.connect(sock_path)
            sock.sendall(b"req pitch_perf\n")
            ack = sock.recv(1024).decode(errors="replace").strip()
            if not ack.startswith("OK"):
                raise RuntimeError(f"IPC 准入被拒绝: {ack}")
            for line in lines:
                sock.sendall((line + "\n").encode())
                time.sleep(step)
            sock.sendall(b"bye\n")
    except (OSError, RuntimeError) as error:
        print(f"!! 连接/通信失败 {sock_path}：{error}", file=sys.stderr)
        raise SystemExit(1)


def phasor(values, times, freq):
    """单频相量：返回 (幅值, 相位)"""
    n = len(values)
    w = 2.0 * math.pi * freq
    c = sum(v * math.cos(w * ti) for v, ti in zip(values, times)) * 2.0 / n
    s_ = sum(v * math.sin(w * ti) for v, ti in zip(values, times)) * 2.0 / n
    return math.hypot(c, s_), math.atan2(s_, c)


def mixed_metrics(samples):
    """混合频率：逐分量给幅值比与滞后（一张小型频响表）"""
    if len(samples) < 500:
        return None
    dt = statistics.fmean(s["dt"] for s in samples)
    times = [i * dt for i in range(len(samples))]
    tgt = [s["target"] for s in samples]
    now = [s["now"] for s in samples]
    rows = []
    for f, _ in MIXED:
        a_t, p_t = phasor(tgt, times, f)
        a_n, p_n = phasor(now, times, f)
        if a_t < 1e-6:
            continue
        lag = (p_t - p_n) * 180.0 / math.pi
        lag = (lag + 180.0) % 360.0 - 180.0
        rows.append((f, a_n / a_t, lag))
    errs = [abs(a - b) for a, b in zip(now, tgt)]
    return {"rows": rows, "rms_err": math.sqrt(sum(e * e for e in errs) / len(errs)),
            "max_err": max(errs), "duration": len(samples) * dt}


def sine_track(samples, freq):
    """按目标频率做相关，算幅值比与相位滞后（度）"""
    if len(samples) < 200:
        return None
    dt = statistics.fmean(s["dt"] for s in samples)
    n = len(samples)
    t = [i * dt for i in range(n)]

    def local_phasor(values):
        return phasor(values, t, freq)

    tgt = [s["target"] for s in samples]
    now = [s["now"] for s in samples]
    a_t, p_t = local_phasor(tgt)
    a_n, p_n = local_phasor(now)
    if a_t <= 1e-6:
        return None
    lag = (p_t - p_n) * 180.0 / math.pi
    lag = (lag + 180.0) % 360.0 - 180.0
    return {"amp_ratio": a_n / a_t, "lag_deg": lag, "amp_now": a_n,
            "rms_err": math.sqrt(sum((a - b) ** 2 for a, b in zip(now, tgt)) / n),
            "duration": n * dt}


MIXED = [(0.13, 1.00), (0.37, 1.00), (0.71, 1.00), (1.30, 1.00), (2.10, 1.00)]   # (Hz, 权重)，等幅
MIXED_PEAK = 4.5383      # sum(权重·sin) 的峰值（等幅时两次折算），用于把幅值归一化到 amp


def waveform(kind, amp, freq, t):
    """目标波形（度）"""
    if kind == "mixed":
        total = sum(w * math.sin(2.0 * math.pi * f * t) for f, w in MIXED)
        return amp * total / MIXED_PEAK
    if kind == "sine":
        return amp * math.sin(2 * math.pi * freq * t)
    if kind == "tri":
        return amp * (2.0 / math.pi) * math.asin(math.sin(2 * math.pi * freq * t))
    return amp if math.sin(2 * math.pi * freq * t) >= 0.0 else -amp


def wave_metrics(samples, freq):
    """基础指标 + 最大误差 + 平台误差（方波用：目标不变的拍上的平均误差）"""
    base = sine_track(samples, freq)
    if base is None:
        return None
    errs = [abs(s["now"] - s["target"]) for s in samples]
    base["max_err"] = max(errs)
    plateau = [errs[i] for i in range(1, len(samples))
               if abs(samples[i]["target"] - samples[i - 1]["target"]) < 1e-9]
    base["plateau_err"] = statistics.fmean(plateau) if plateau else 0.0
    return base


def count_lines(path):
    try:
        with open(path, "rb") as handle:
            return sum(1 for _ in handle)
    except OSError:
        return 0


def parse_range(path, first, last):
    """取日志 [first, last] 行里的 pitch_up 数据行"""
    samples = []
    with open(path, "r", encoding="utf-8", errors="replace") as handle:
        for index, line in enumerate(handle, start=1):
            if index < first:
                continue
            if index > last:
                break
            line = ANSI.sub("", line)
            if "now=" not in line or "e_deg=" not in line:
                continue
            fields = dict()
            for key, value in FIELD.findall(line):
                try:
                    fields[key] = float(value)
                except ValueError:
                    continue
            if not all(k in fields for k in ("now", "omega", "torque", "z3", "dt")):
                continue
            if "mpos" not in fields:
                fields["mpos"] = float("nan")   # 老日志没有这一列时置 NaN
            samples.append(fields)
    return samples


def split_runs(samples):
    """按 target 的变化切段：返回 [(target, samples)]，缓冲/滞后不影响分组"""
    runs = []
    current = []
    current_target = None
    for sample in samples:
        if current_target is None or abs(sample["target"] - current_target) > 1e-6:
            if current:
                runs.append((current_target, current))
            current = []
            current_target = sample["target"]
        current.append(sample)
    if current:
        runs.append((current_target, current))
    return runs


def pearson(a, b):
    """皮尔逊相关系数"""
    if len(a) < 3:
        return 0.0
    ma, mb = sum(a) / len(a), sum(b) / len(b)
    sa = math.sqrt(sum((x - ma) ** 2 for x in a))
    sb = math.sqrt(sum((x - mb) ** 2 for x in b))
    if sa <= 0.0 or sb <= 0.0:
        return 0.0
    return sum((x - ma) * (y - mb) for x, y in zip(a, b)) / (sa * sb)


def high_pass(values, window=50):
    """减掉滑动平均，留下高频成分"""
    out = []
    for i, value in enumerate(values):
        lo = max(i - window, 0)
        hi = min(i + window + 1, len(values))
        mean = sum(values[lo:hi]) / (hi - lo)
        out.append(value - mean)
    return out


def analyze(samples):
    """单段静止保持的抖动指标"""
    if len(samples) < 50:
        return None
    deg = [s["now"] for s in samples]
    torque = [s["torque"] for s in samples]
    omega = [s["omega"] for s in samples]
    z3 = [s["z3"] for s in samples]
    dt = statistics.fmean(s["dt"] for s in samples)
    duration = len(samples) * dt

    high = high_pass(deg)
    rms_high = math.sqrt(sum(v * v for v in high) / len(high))

    mpos = [s["mpos"] for s in samples]
    have_mpos = all(v == v for v in mpos)          # NaN 检查
    mpos_high = high_pass(mpos) if have_mpos else [0.0] * len(mpos)
    rms_high_m = math.sqrt(sum(v * v for v in mpos_high) / len(mpos_high)) if have_mpos else 0.0
    corr_m = pearson(high, mpos_high) if have_mpos else 0.0

    deltas = [abs(torque[i + 1] - torque[i]) for i in range(len(torque) - 1)]
    flips = sum(1 for i in range(len(torque) - 1)
                if torque[i] * torque[i + 1] < 0.0)
    quant = statistics.fmean(1.0 if omega[i + 1] == omega[i] else 0.0 for i in range(len(omega) - 1))

    return {
        "n": len(samples),
        "peak_dev_deg": max(abs(v - samples[0]["target"]) for v in deg),
        "min_deg": min(deg),
        "max_deg": max(deg),
        "duration": duration,
        "mean_deg": statistics.fmean(deg),
        "p2p_deg": max(deg) - min(deg),
        "rms_high_deg": rms_high,
        "mean_torque": statistics.fmean(torque),
        "p2p_torque": max(torque) - min(torque),
        "mean_dtau": statistics.fmean(deltas) if deltas else 0.0,
        "flip_per_s": flips / max(duration, 1e-9),
        "z3_std": statistics.pstdev(z3),
        "omega_quant_ratio": quant,
        "have_mpos": have_mpos,
        "mpos_rms": rms_high_m,
        "mpos_p2p": (max(mpos) - min(mpos)) if have_mpos else 0.0,
        "corr_mpos": corr_m,
    }


def report(target_deg, metrics):
    print(f"目标 {target_deg:+5.1f}°  采样 {metrics['n']:5d}（{metrics['duration']:.1f}s）"
          f"  角度均值 {metrics['mean_deg']:+.3f}°  误差 {metrics['mean_deg'] - target_deg:+.3f}°")
    print(f"    角度抖动：去趋势RMS {metrics['rms_high_deg']:.3f}°  峰峰 {metrics['p2p_deg']:.3f}°"
          f"  段内过渡峰 {metrics['peak_dev_deg']:.2f}°（now 范围 [{metrics['min_deg']:+.1f}, {metrics['max_deg']:+.1f}]°）")
    print(f"    力矩：均值 {metrics['mean_torque']:+.3f} N·m 峰峰 {metrics['p2p_torque']:.3f}"
          f"  逐拍变化均值 {metrics['mean_dtau']:.4f}  正负翻转 {metrics['flip_per_s']:.1f} 次/秒")
    print(f"    ESO z3 标准差 {metrics['z3_std']:.3f} rad/s²；电机ω 与前拍相同占比 {metrics['omega_quant_ratio'] * 100:.0f}%")
    if metrics["have_mpos"]:
        print(f"    电机角 mpos：去趋势 RMS {metrics['mpos_rms']:.3f}°  峰峰 {metrics['mpos_p2p']:.3f}°；"
              f"与 IMU 抖动的相关系数 {metrics['corr_mpos']:+.2f}")

    flags = []
    if metrics["rms_high_deg"] > 0.10:
        flags.append("角度高频 RMS 偏大（肉眼可见的抖）")
    if metrics["flip_per_s"] > 20.0:
        flags.append("力矩正负翻转频繁（在来回跳）")
    if metrics["z3_std"] > 0.3:
        flags.append("ESO 扰动估计抖（噪声被放大进力矩）")
    if metrics["max_deg"] > LIMIT_DEG or metrics["min_deg"] < -LIMIT_DEG:
        flags.append(f"段内越过软件限位 ±{LIMIT_DEG:.0f}°（力矩会被清零，形成来回摆）")
    if metrics["omega_quant_ratio"] > 0.8:
        flags.append("电机角速度多拍不变（12 bit 量化/零阶保持，D 项会吃这个）")
    if metrics["have_mpos"]:
        now_rms, m_rms, corr = metrics["rms_high_deg"], metrics["mpos_rms"], metrics["corr_mpos"]
        if m_rms > 0.05 and now_rms > 0.05 and corr > 0.7:
            flags.append("IMU 与电机角同步抖 → 机械真的在动（看谁在驱动：对照 torque）")
        elif now_rms > 0.05 and m_rms < 0.3 * now_rms:
            flags.append("IMU 抖、电机角不抖 → 抖在姿态解算/IMU 安装，不是机械")
        elif m_rms > 0.05 and now_rms < 0.3 * m_rms:
            flags.append("电机角抖、IMU 不抖 → 抖在电机/编码器/传动，IMU 没感受到")
        elif m_rms > 0.05 and now_rms > 0.05 and abs(corr) < 0.7:
            flags.append("两者都抖但不同步 → 齿隙/柔性，或两路各自的噪声")
    print("    结论：" + ("；".join(flags) if flags else "正常（未触发任何抖动判据）"))


def main():
    parser = argparse.ArgumentParser(description="上 pitch 性能/抖动测试")
    parser.add_argument("--targets", default="0,5,-5,10,-10", help="保持的目标角（度），逗号分隔")
    parser.add_argument("--hold", type=float, default=2.0, help="每档稳定等待 s")
    parser.add_argument("--capture", type=float, default=2.0, help="每档采集时长 s")
    parser.add_argument("--sock", default=SOCK_DEFAULT)
    parser.add_argument("--log", default=LOG_DEFAULT)
    parser.add_argument("--analyze-only", action="store_true", help="不发命令，只分析已有日志")
    parser.add_argument("--limit", type=float, default=20.0, help="软件限位（度），段内超出会在结论里标出")
    parser.add_argument("--track", type=float, nargs="?", const=0.5, default=None,
                        help="跟踪测试：正弦目标频率 Hz（默认 0.5），配 --amp / --cycles")
    parser.add_argument("--amp", type=float, default=10.0, help="正弦目标幅值（度）")
    parser.add_argument("--cycles", type=float, default=6.0, help="波形周期数")
    parser.add_argument("--wave", choices=["sine", "tri", "square", "mixed", "all"], default="sine",
                        help="目标波形：正弦 / 三角 / 方波 / 全测")
    parser.add_argument("--from", dest="first", type=int, default=1)
    parser.add_argument("--to", dest="last", type=int, default=10 ** 9)
    args = parser.parse_args()

    global LIMIT_DEG
    LIMIT_DEG = args.limit

    if args.analyze_only:
        runs = split_runs(parse_range(args.log, args.first, args.last))
        if not runs:
            print("!! 样本不足", file=sys.stderr)
            return 2
        for target, part in runs[-5:]:
            metrics = analyze(part)
            if metrics:
                report(target, metrics)
                print()
        return 0

    if args.track is not None:
        freq, amp, cycles = args.track, args.amp, args.cycles
        kinds = ["sine", "tri", "square"] if args.wave == "all" else [args.wave]
        duration = cycles if kinds == ["mixed"] else cycles / freq   # mixed 模式下 --cycles 按秒
        step = 0.02
        count = int(duration / step)
        # 标记值按时间生成：历史日志里不会重复出现，切段才不会切到旧数据上
        marker = round(10.0 + (int(time.time()) % 9) * 0.37, 2)

        print(f"   （切段标记值 {marker}°，首尾各打一次，段 = 两个标记之间）")
        send(args.sock, ["log on gimbal_pitch_up"])
        time.sleep(0.3)
        send(args.sock, [f"var set gimbal_target_up {marker:.2f}"])   # 起始标记
        time.sleep(0.3)

        for kind in kinds:
            lines = [f"var set gimbal_target_up {waveform(kind, amp, freq, i * step):.3f}" for i in range(count)]
            print(f"→ {kind}：{freq} Hz，幅值 {amp}°，{cycles} 个周期（{duration:.1f}s）")
            send_timed(args.sock, lines, step)
            send(args.sock, [f"var set gimbal_target_up {marker:.2f}"])
            time.sleep(0.5)   # 标记保持：切段靠它，不靠行数

        send(args.sock, ["log off gimbal_pitch_up"])
        time.sleep(1.0)

        samples = parse_range(args.log, 1, 10 ** 9)

        # 按"目标 == 标记值"的连续段切分：标记段之间就是各波形段（不依赖行率）
        marks = [[i, i] for i in range(len(samples)) if abs(samples[i]["target"] - marker) < 1e-6]
        merged = []
        for first, last in marks:
            if merged and first == merged[-1][1] + 1:
                merged[-1][1] = last
            else:
                merged.append([first, last])
        if len(merged) < len(kinds) + 1:
            print(f"!! 标记值 {marker} 的连续段只有 {len(merged)} 个，少于 {len(kinds) + 1}", file=sys.stderr)
            return 2
        # 第 k 段 = 第 k 个标记之前、上一标记之后（首段用时长兜底，避免把历史切进来）
        # 段 = 第 k 个标记结束 与 第 k+1 个标记开始 之间（首尾都有标记，无需行数兜底）
        parts = [samples[merged[k][1] + 1:merged[k + 1][0]] for k in range(len(merged) - 1)]

        for kind, part in zip(kinds, parts):
            if kind == "mixed":
                met = mixed_metrics(part)
                if met is None:
                    print("   mixed: 样本不足", file=sys.stderr)
                    continue
                print(f"   mixed  RMS 误差 {met['rms_err']:.3f}°  最大误差 {met['max_err']:.2f}°（{met['duration']:.1f}s）")
                for f, ratio, lag in met["rows"]:
                    print(f"      {f:4.2f} Hz  幅值比 {ratio*100:5.1f}%  滞后 {lag:+6.1f}°")
                continue
            met = wave_metrics(part, freq)
            if met is None:
                print(f"   {kind}: 样本不足", file=sys.stderr)
                continue
            print(f"   {kind:<6} 幅值比 {met['amp_ratio']*100:5.1f}%  滞后 {met['lag_deg']:+6.1f}°  "
                  f"RMS 误差 {met['rms_err']:5.3f}°  最大误差 {met['max_err']:5.2f}°  平台误差 {met['plateau_err']:5.3f}°")
        return 0

    if count_lines(args.log) == 0:
        print(f"!! {args.log} 不存在或为空：程序要用  ./cmd/build/dust run 2>&1 | tee {args.log}  起", file=sys.stderr)
        return 1

    targets = [float(x) for x in args.targets.split(",") if x.strip()]
    send(args.sock, ["log on gimbal_pitch_up"])
    time.sleep(0.3)

    for target in targets:
        send(args.sock, [f"var set gimbal_target_up {target}"])
        print(f"→ 目标 {target:+.1f}°，等待 {args.hold:.1f}s 稳定…")
        time.sleep(args.hold)
        time.sleep(args.capture)

    send(args.sock, ["var set gimbal_target_up 0", "log off gimbal_pitch_up"])
    time.sleep(1.0)          # 等 tee 把管道里的行落盘（文件比程序滞后）

    # 按 target 分段，每段丢掉开头 hold 秒的过渡，只看稳态
    samples = parse_range(args.log, 1, 10 ** 9)
    runs = split_runs(samples)
    recent = runs[-(len(targets) + 1):]        # 取最后若干段 = 本轮测试
    print()
    print("=" * 72)
    for target, part in recent:
        skip = int(args.hold / 0.001)
        part = part[skip:] if len(part) > skip + 50 else part
        metrics = analyze(part)
        if metrics is None:
            print(f"目标 {target:+.1f}°：样本不足（{len(part)} 行）")
            continue
        report(target, metrics)
        print()
    return 0


if __name__ == "__main__":
    sys.exit(main())
