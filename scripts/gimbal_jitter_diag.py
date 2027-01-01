#!/usr/bin/env python3
"""云台抖动综合诊断脚本（四轴通用，零第三方依赖）。

同时采集 gimbal_yaw / gimbal_pitch_up / gimbal_pitch_down / gimbal_cmp 四个调试流，
分析位置/速度/力矩波动、主振频率、力矩翻转率、ESO 扰动、IMU vs 编码器差异与 dt 抖动，
并自动输出可能的抖动根因线索。

用法：
    # 在线采集 5 秒并诊断（需 dust_app 正在运行且日志落盘到 /tmp/dust.log）
    # 默认采集 15 秒，自动开关调试流并输出诊断结果
    ./scripts/gimbal_jitter_diag.py
    ./scripts/gimbal_jitter_diag.py --dur 30 --log /tmp/dust.log
    # --dur 0 表示一直采集直到 Ctrl+C
    ./scripts/gimbal_jitter_diag.py --dur 0

    # 只看某个轴或跳过控制流开关（如已在终端手动打开了 log on）
    ./scripts/gimbal_jitter_diag.py --no-toggle --dur 5

    # 离线分析已有日志文件（默认分析最后 50000 行）
    ./scripts/gimbal_jitter_diag.py --offline --log /tmp/dust.log --tail 50000
"""

import argparse
import math
import os
import re
import socket
import statistics
import sys
import time

SOCK_DEFAULT = "/tmp/dust.sock"
LOG_DEFAULT = "/tmp/dust.log"

STREAMS = (
    "gimbal_yaw",
    "gimbal_pitch_up",
    "gimbal_pitch_down",
    "gimbal_cmp",
)

ANSI_RE = re.compile(r"\x1b\[[0-9;]*[A-Za-z]")
KV_RE = re.compile(r"([a-zA-Z_][a-zA-Z0-9_]*|\|a\|)=(-?\d+(?:\.\d+)?)")
TRIPLE_RE = re.compile(r"\b(gyro|g)=(-?\d+(?:\.\d+)?)/(-?\d+(?:\.\d+)?)/(-?\d+(?:\.\d+)?)")


def send_shell(sock_path, commands, name="jitter_diag"):
    """按 dust_ctl 协议通过 Unix socket 发送 shell 命令。"""
    try:
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as sock:
            sock.settimeout(2.0)
            sock.connect(sock_path)
            sock.sendall(f"req {name}\n".encode())
            ack = sock.recv(1024).decode(errors="replace").strip()
            if not ack.startswith("OK"):
                print(f"!! 接管 shell 失败：{ack}", file=sys.stderr)
                return False
            for cmd in commands:
                sock.sendall((cmd + "\n").encode())
            sock.sendall(b"bye\n")
            sock.shutdown(socket.SHUT_WR)
            while sock.recv(4096):
                pass
        return True
    except OSError as error:
        print(f"!! 连接 {sock_path} 失败：{error}", file=sys.stderr)
        return False


def count_lines(path):
    try:
        with open(path, "r", encoding="utf-8", errors="replace") as handle:
            return sum(1 for _ in handle)
    except OSError:
        return 0


def parse_kv(text):
    fields = {}
    for key, val in KV_RE.findall(text):
        try:
            fields[key] = float(val)
        except ValueError:
            pass
    for key, x, y, z in TRIPLE_RE.findall(text):
        try:
            fields[f"{key}_x"] = float(x)
            fields[f"{key}_y"] = float(y)
            fields[f"{key}_z"] = float(z)
        except ValueError:
            pass
    return fields


def parse_log(path, start_line=1, tail=0):
    """解析四个云台日志流。"""
    data = {s: [] for s in STREAMS}
    with open(path, "r", encoding="utf-8", errors="replace") as handle:
        if tail > 0:
            lines = handle.readlines()[-tail:]
        else:
            lines = (line for idx, line in enumerate(handle, start=1) if idx >= start_line)

        for raw in lines:
            line = ANSI_RE.sub("", raw)
            # 快速按特征字段分流（兼容不同日志前缀格式）
            if "big_j=" in line and "sm_j=" in line and "big_tau=" in line:
                f = parse_kv(line)
                if all(k in f for k in ("big_j", "big_w", "big_tau", "sm_j", "sm_w", "sm_tau", "dt")):
                    if 0.0 < f["dt"] <= 0.05:
                        data["gimbal_yaw"].append(f)
            elif "e_deg=" in line and "z3=" in line and "tau_out=" in line:
                f = parse_kv(line)
                if all(k in f for k in ("target", "now", "omega", "torque", "tau_out", "z3", "dt")):
                    if 0.0 < f["dt"] <= 0.05:
                        data["gimbal_pitch_up"].append(f)
            elif "target=" in line and "now=" in line and "omega=" in line and "torque=" in line and "dt=" in line:
                f = parse_kv(line)
                if "e_deg" not in f and all(k in f for k in ("target", "now", "omega", "torque", "dt")):
                    if 0.0 < f["dt"] <= 0.05:
                        data["gimbal_pitch_down"].append(f)
            elif "imu_p=" in line and "enc_p=" in line and "imu_y=" in line and "enc_y=" in line:
                f = parse_kv(line)
                if all(k in f for k in ("imu_p", "enc_p", "imu_y", "enc_y")):
                    data["gimbal_cmp"].append(f)
    return data


def rms(values):
    if not values:
        return 0.0
    return math.sqrt(sum(v * v for v in values) / len(values))


def percentile(values, p):
    if not values:
        return 0.0
    s = sorted(values)
    idx = min(len(s) - 1, max(0, int(round((p / 100.0) * (len(s) - 1)))))
    return s[idx]


def top_frequencies(values, fs, top_n=3, f_min=1.0, f_max=120.0):
    """纯 Python DFT 找主振频率（Hann 窗 + 去均值），控制计算量上限 1024 点。"""
    n = len(values)
    if n < 64 or fs <= 2.0:
        return []
    # 采样过长时取最近 1024 点，兼顾分辨率与速度
    if n > 1024:
        values = values[-1024:]
        n = 1024

    mean = sum(values) / n
    centered = [v - mean for v in values]
    # Hann 窗
    windowed = [centered[i] * (0.5 - 0.5 * math.cos(2.0 * math.pi * i / (n - 1))) for i in range(n)]
    energy = sum(w * w for w in windowed)
    if energy < 1e-12:
        return []

    df = fs / n
    f_hi = min(f_max, fs * 0.45)
    k_min = max(1, int(math.ceil(f_min / df)))
    k_max = min(n // 2 - 1, int(math.floor(f_hi / df)))
    if k_max <= k_min:
        return []

    # 粗扫：最多 180 个频点
    step = max(1, (k_max - k_min) // 180)
    spectrum = []
    two_pi_over_n = 2.0 * math.pi / n
    win_sum = sum(0.5 - 0.5 * math.cos(2.0 * math.pi * i / (n - 1)) for i in range(n))
    for k in range(k_min, k_max + 1, step):
        re_v = 0.0
        im_v = 0.0
        w = two_pi_over_n * k
        # Goertzel 计算单频点幅值，比直接 sin/cos 快得多
        coeff = 2.0 * math.cos(w)
        s0 = s1 = s2 = 0.0
        for x in windowed:
            s0 = x + coeff * s1 - s2
            s2 = s1
            s1 = s0
        re_v = s1 - s2 * math.cos(w)
        im_v = s2 * math.sin(w)
        amp = 2.0 * math.hypot(re_v, im_v) / max(win_sum, 1e-6)
        spectrum.append((k * df, amp))

    # 取局部极大值，避免同一个峰占满 Top-3
    peaks = []
    for i in range(len(spectrum)):
        amp = spectrum[i][1]
        left = spectrum[i - 1][1] if i > 0 else 0.0
        right = spectrum[i + 1][1] if i + 1 < len(spectrum) else 0.0
        if amp >= left and amp >= right and amp > 1e-5:
            peaks.append(spectrum[i])
    peaks.sort(key=lambda item: item[1], reverse=True)
    return peaks[:top_n]


def fmt_peaks(peaks, unit):
    if not peaks:
        return "无明显周期峰"
    return ", ".join(f"{f:.1f}Hz({a:.3f}{unit})" for f, a in peaks)


def detect_events(name, pos, vel, tau, dt_list, target=None, z3=None, tau_out=None, max_show=6):
    """检测静止时的偶发跳动事件（glitch / spike），并打印事件上下文。"""
    n = len(pos)
    if n < 20:
        return []

    # 累积时间戳
    t = [0.0] * n
    for i in range(1, n):
        t[i] = t[i - 1] + dt_list[i]

    events = []
    cooldown_s = 0.25  # 同一阵抖动合并为一次事件
    last_ev_t = -1e9
    pos_med = statistics.median(pos)
    tau_med = statistics.median(tau)
    tgt_med = statistics.median(target) if target is not None else None

    for i in range(1, n):
        dp = abs(pos[i] - pos[i - 1])
        dtau = abs(tau[i] - tau[i - 1])
        dtgt = abs(target[i] - target[i - 1]) if target is not None else 0.0
        reasons = []
        if dt_list[i] > 0.005:
            reasons.append(f"dt={dt_list[i]*1000:.1f}ms")
        if dtgt > 0.02:
            reasons.append(f"Δtarget={target[i]-target[i-1]:+.2f}°")
        if dp > 0.12:
            reasons.append(f"Δpos={pos[i]-pos[i-1]:+.2f}°")
        if abs(vel[i]) > 0.25 and dp > 0.04:
            reasons.append(f"ω={vel[i]:+.2f}")
        if dtau > 0.35:
            reasons.append(f"Δτ={tau[i]-tau[i-1]:+.2f}")
        if z3 is not None and i >= 1 and abs(z3[i] - z3[i - 1]) > 8.0:
            reasons.append(f"Δz3={z3[i]-z3[i-1]:+.1f}")

        if reasons and (t[i] - last_ev_t) >= cooldown_s:
            last_ev_t = t[i]
            # 找前后 5 帧内的最大位置偏离和力矩偏离，方便定位是哪一侧先动
            lo = max(0, i - 3)
            hi = min(n, i + 6)
            p_ex = max(abs(pos[j] - pos_med) for j in range(lo, hi))
            t_ex = max(abs(tau[j] - tau_med) for j in range(lo, hi))
            events.append({
                "idx": i,
                "t": t[i],
                "reasons": ", ".join(reasons),
                "pos": pos[i],
                "pos_dev": pos[i] - pos_med,
                "p_ex": p_ex,
                "vel": vel[i],
                "tau": tau[i],
                "t_ex": t_ex,
                "dt_ms": dt_list[i] * 1000.0,
                "tgt": target[i] if target is not None else None,
                "tgt_chg": (target[i] - tgt_med) if (target is not None and tgt_med is not None) else 0.0,
                "z3": z3[i] if z3 is not None else None,
                "tau_out": tau_out[i] if tau_out is not None else None,
            })

    if not events:
        print("偶发跳动事件：无")
        return []

    gaps = [events[k]["t"] - events[k - 1]["t"] for k in range(1, len(events))]
    gap_info = ""
    if gaps:
        gap_info = f" | 间隔 均值={statistics.fmean(gaps):.2f}s (min={min(gaps):.2f}s, max={max(gaps):.2f}s)"
    print(f"偶发跳动事件：共 {len(events)} 次{gap_info}")
    for ev in events[:max_show]:
        extra = ""
        if ev["tgt"] is not None:
            extra += f" tgt={ev['tgt']:+.2f}°(偏{ev['tgt_chg']:+.2f}°)"
        if ev["z3"] is not None:
            extra += f" z3={ev['z3']:+.1f}"
        if ev["tau_out"] is not None:
            extra += f" τout={ev['tau_out']:+.2f}"
        print(
            f"  @ {ev['t']:6.2f}s | {ev['reasons']} | "
            f"pos={ev['pos']:+.2f}°(峰偏{ev['p_ex']:.2f}°) ω={ev['vel']:+.2f} τ={ev['tau']:+.2f}(峰偏{ev['t_ex']:.2f}){extra}"
        )
    if len(events) > max_show:
        print(f"  ... 其余 {len(events) - max_show} 次已省略")

    hints = []
    if any("dt=" in e["reasons"] for e in events):
        hints.append(f"{name}: 跳动时刻伴随 dt 尖峰，重点查线程调度/日志阻塞/EtherCAT 周期抖动")
    if any("Δtarget=" in e["reasons"] for e in events):
        hints.append(f"{name}: 跳动时刻目标角 target 发生变化，重点查视觉或上层指令误发")
    if any("Δz3=" in e["reasons"] for e in events):
        hints.append(f"{name}: 跳动时刻 ESO z3 突变，重点查扰动观测器发散或瞬时干扰")
    if any("Δτ=" in e["reasons"] for e in events) and not any("Δtarget=" in e["reasons"] for e in events):
        hints.append(f"{name}: target 未变但力矩突变，重点查摩擦前馈过零跳变、编码器毛刺或极限环微跳")
    return hints


def analyze_axis(name, pos, vel, tau, dt_list, target=None, tau_out=None, z3=None):
    n = len(pos)
    if n < 20:
        print(f"\n[{name}] 有效帧不足（{n} 帧），跳过。")
        return []

    dt_mean = statistics.fmean(dt_list)
    dt_max = max(dt_list)
    dt_p99 = percentile(dt_list, 99)
    fs = 1.0 / dt_mean if dt_mean > 0 else 0.0
    total_t = n * dt_mean

    pos_pp = max(pos) - min(pos)
    pos_std = statistics.stdev(pos) if n > 1 else 0.0
    vel_rms = rms(vel)
    vel_pp = max(vel) - min(vel)
    tau_pp = max(tau) - min(tau)
    dtau = [tau[i] - tau[i - 1] for i in range(1, n)]
    dtau_rms = rms(dtau)
    flips = sum(1 for i in range(1, n) if tau[i] * tau[i - 1] < 0.0) / max(total_t, 1e-6)

    pos_peaks = top_frequencies(pos, fs)
    tau_peaks = top_frequencies(tau, fs)

    print(f"\n================ {name} ================")
    print(f"采样：{n} 帧 | 时长 {total_t:.2f}s | fs≈{fs:.0f}Hz | dt mean={dt_mean*1000:.2f}ms p99={dt_p99*1000:.2f}ms max={dt_max*1000:.2f}ms")
    print(f"位置(deg)：均值={statistics.fmean(pos):+.3f}° | 峰峰值={pos_pp:.3f}° | std={pos_std:.4f}°")
    if target is not None:
        err = [target[i] - pos[i] for i in range(n)]
        print(f"跟踪误差(deg)：均值={statistics.fmean(err):+.3f}° | RMS={rms(err):.3f}° | 峰峰值={max(err)-min(err):.3f}°")
    print(f"速度(rad/s)：RMS={vel_rms:.4f} | 峰峰值={vel_pp:.4f}")
    print(f"指令力矩(N·m)：均值={statistics.fmean(tau):+.3f} | 峰峰值={tau_pp:.3f} | Δτ RMS={dtau_rms:.4f} | 过零翻转={flips:.1f} 次/s")
    if tau_out is not None:
        diff = [tau[i] - tau_out[i] for i in range(n)]
        print(f"实测力矩(N·m)：均值={statistics.fmean(tau_out):+.3f} | 指令-实测 RMS={rms(diff):.4f} | 最大差={max(abs(d) for d in diff):.3f}")
    if z3 is not None:
        print(f"ESO z3：均值={statistics.fmean(z3):+.2f} | 峰峰值={max(z3)-min(z3):.2f} | std={statistics.stdev(z3) if n > 1 else 0.0:.2f}")
    print(f"位置主频：{fmt_peaks(pos_peaks, '°')}")
    print(f"力矩主频：{fmt_peaks(tau_peaks, 'N·m')}")

    hints = []
    if dt_max > 0.005:
        hints.append(f"{name}: dt 最大 {dt_max*1000:.2f}ms（调度抖动/卡顿可能诱发尖峰）")
    if flips > 25.0 and dtau_rms > 0.05:
        hints.append(f"{name}: 力矩过零翻转频繁 ({flips:.1f} 次/s, Δτ RMS={dtau_rms:.3f} N·m)，疑似摩擦前馈 c/ws 过陡、ESO 带宽偏高或噪声进微分项")
    if tau_peaks:
        f0, _ = tau_peaks[0]
        if f0 >= 25.0:
            hints.append(f"{name}: 力矩存在高频主峰 {f0:.1f}Hz，疑似机械共振/编码器噪声/陷波器未压住")
        elif 4.0 <= f0 < 25.0 and pos_pp > 0.15:
            hints.append(f"{name}: 位置与力矩出现中频 {f0:.1f}Hz 振荡 (pp={pos_pp:.2f}°)，疑似环路阻尼不足或两轴耦合")
    if z3 is not None and (max(z3) - min(z3)) > 20.0:
        hints.append(f"{name}: ESO z3 波动大 (pp={max(z3)-min(z3):.1f})，观测器可能在放大抖动/干扰")
    if tau_out is not None and rms([tau[i] - tau_out[i] for i in range(n)]) > 0.8:
        hints.append(f"{name}: 指令力矩与实测力矩差异较大，检查限幅、方向符号或电机使能状态")
    hints += detect_events(name, pos, vel, tau, dt_list, target=target, z3=z3, tau_out=tau_out)
    return hints


def analyze_cmp(rows):
    n = len(rows)
    if n < 20:
        print(f"\n[gimbal_cmp] 有效帧不足（{n} 帧），跳过。")
        return []

    dp = [r["imu_p"] - r["enc_p"] for r in rows]
    dy = [r["imu_y"] - r["enc_y"] for r in rows]
    imu_p_pp = max(r["imu_p"] for r in rows) - min(r["imu_p"] for r in rows)
    enc_p_pp = max(r["enc_p"] for r in rows) - min(r["enc_p"] for r in rows)
    imu_y_pp = max(r["imu_y"] for r in rows) - min(r["imu_y"] for r in rows)
    enc_y_pp = max(r["enc_y"] for r in rows) - min(r["enc_y"] for r in rows)

    print("\n================ IMU vs 编码器对比 (gimbal_cmp) ================")
    print(f"采样：{n} 帧")
    print(f"Pitch 峰峰值：IMU={imu_p_pp:.3f}° | ENC={enc_p_pp:.3f}° | (IMU-ENC) 峰峰值={max(dp)-min(dp):.3f}°, std={statistics.stdev(dp):.4f}°")
    print(f"Yaw   峰峰值：IMU={imu_y_pp:.3f}° | ENC={enc_y_pp:.3f}° | (IMU-ENC) 峰峰值={max(dy)-min(dy):.3f}°, std={statistics.stdev(dy):.4f}°")

    hints = []
    if "|a|" in rows[0]:
        an = [r["|a|"] for r in rows]
        an_mean = statistics.fmean(an)
        an_pp = max(an) - min(an)
        an_peaks = top_frequencies(an, 1000.0, f_min=5.0, f_max=400.0)
        print(f"加速度模长 |a|：均值={an_mean:.3f} | 峰峰值={an_pp:.3f} | 主频={fmt_peaks(an_peaks, '')}")
        if abs(an_mean - 9.81) > 0.6:
            hints.append(f"gimbal_cmp: 静止时 |a| 均值={an_mean:.2f}（正常约 9.81），怀疑加速度计零偏/量程/标定异常")
        if an_pp > 0.8:
            freq_txt = f"，主频 {an_peaks[0][0]:.1f}Hz" if an_peaks else ""
            hints.append(f"gimbal_cmp: |a| 峰峰值高达 {an_pp:.2f}{freq_txt}，说明存在明显高频振动（散热风扇/摩擦轮/电机PWM/共振），会干扰姿态解算导致 IMU 角度晃动")
    if imu_p_pp > 0.3 and enc_p_pp < 0.08:
        hints.append("gimbal_cmp: IMU Pitch 在晃但编码器基本不动，怀疑底座/云台整体共振或 IMU 安装松动/噪声")
    if imu_y_pp > 0.3 and enc_y_pp < 0.08:
        hints.append("gimbal_cmp: IMU Yaw 在晃但编码器基本不动，怀疑底盘/支架晃动或 IMU 零偏/噪声")
    if abs(imu_p_pp - enc_p_pp) < 0.1 and imu_p_pp > 0.25:
        hints.append("gimbal_cmp: IMU 与编码器 Pitch 同步波动，说明是真实的关节物理晃动（控制环或负载扰动）")
    return hints


def main():
    parser = argparse.ArgumentParser(description="云台抖动综合诊断脚本（四轴通用）")
    parser.add_argument("--dur", type=float, default=15.0, help="在线采集时长 s（单流时为该流时长，多流时为每流轮询总时长；设为 0 时单流持续采集直到 Ctrl+C）")
    parser.add_argument("-s", "--stream", choices=STREAMS, help="只采集单个调试流（如 gimbal_yaw），避免 log on 单槽覆盖")
    parser.add_argument("-p", "--sock", default=SOCK_DEFAULT, help=f"dust_app 套接字路径（默认 {SOCK_DEFAULT}）")
    parser.add_argument("-l", "--log", default=LOG_DEFAULT, help=f"日志文件路径（默认 {LOG_DEFAULT}）")
    parser.add_argument("--offline", action="store_true", help="离线分析已有日志，不连接套接字")
    parser.add_argument("--no-toggle", action="store_true", help="在线等待采集，但不自动发送 log on/off")
    parser.add_argument("--tail", type=int, default=0, help="仅在 --offline 下生效：只分析最后 N 行（0 表示全文）")
    args = parser.parse_args()

    if not os.path.isfile(args.log):
        print(f"!! 找不到日志文件：{args.log}", file=sys.stderr)
        print("   请先用 `tee /tmp/dust.log` 落盘运行程序，或用 --log 指定路径。", file=sys.stderr)
        return 1

    start_line = 1
    if not args.offline:
        target_streams = (args.stream,) if args.stream else STREAMS
        if args.no_toggle:
            start_line = count_lines(args.log) + 1
            if args.dur <= 0.0:
                print(f"开始持续采集（日志第 {start_line} 行起，按 Ctrl+C 结束并分析）...")
            else:
                print(f"开始采集 {args.dur:.1f}s（日志第 {start_line} 行起）...")
            try:
                if args.dur <= 0.0:
                    while True:
                        time.sleep(0.5)
                else:
                    time.sleep(args.dur)
            except KeyboardInterrupt:
                print("\n已手动中断采集。")
        else:
            # log on 同时只能激活一个流，因此多流采用分时轮询
            start_line = count_lines(args.log) + 1
            per_dur = args.dur if len(target_streams) == 1 else max(2.0, args.dur / len(target_streams))
            current_stream = None
            try:
                for stream in target_streams:
                    current_stream = stream
                    if not send_shell(args.sock, [f"log on {stream}"]):
                        return 1
                    if len(target_streams) == 1 and args.dur <= 0.0:
                        print(f"开始持续采集 {stream}（日志第 {start_line} 行起，按 Ctrl+C 结束并分析）...")
                        while True:
                            time.sleep(0.5)
                    else:
                        print(f"采集 {stream} ({per_dur:.1f}s)...")
                        time.sleep(per_dur)
                    send_shell(args.sock, [f"log off {stream}"])
                    current_stream = None
            except KeyboardInterrupt:
                print("\n已手动中断采集。")
            finally:
                if current_stream is not None:
                    send_shell(args.sock, [f"log off {current_stream}"])
                print("已关闭调试日志流。")

    data = parse_log(args.log, start_line=start_line, tail=args.tail if args.offline else 0)
    total_rows = sum(len(v) for v in data.values())
    if total_rows == 0:
        print("!! 未解析到任何云台调试日志行。", file=sys.stderr)
        print("   确认已开启 log on gimbal_yaw / gimbal_pitch_up / gimbal_pitch_down / gimbal_cmp。", file=sys.stderr)
        return 1

    hints = []
    yaw = data["gimbal_yaw"]
    if yaw:
        dt_y = [r["dt"] for r in yaw]
        hints += analyze_axis(
            "big_yaw",
            [r["big_j"] for r in yaw],
            [r["big_w"] for r in yaw],
            [r["big_tau"] for r in yaw],
            dt_y,
        )
        hints += analyze_axis(
            "small_yaw",
            [r["sm_j"] for r in yaw],
            [r["sm_w"] for r in yaw],
            [r["sm_tau"] for r in yaw],
            dt_y,
        )
    else:
        print("\n[gimbal_yaw] 无数据")

    up = data["gimbal_pitch_up"]
    if up:
        hints += analyze_axis(
            "up_pitch",
            [r["now"] for r in up],
            [r["omega"] for r in up],
            [r["torque"] for r in up],
            [r["dt"] for r in up],
            target=[r["target"] for r in up],
            tau_out=[r["tau_out"] for r in up],
            z3=[r["z3"] for r in up],
        )
    else:
        print("\n[gimbal_pitch_up] 无数据")

    down = data["gimbal_pitch_down"]
    if down:
        hints += analyze_axis(
            "down_pitch",
            [r["now"] for r in down],
            [r["omega"] for r in down],
            [r["torque"] for r in down],
            [r["dt"] for r in down],
            target=[r["target"] for r in down],
        )
    else:
        print("\n[gimbal_pitch_down] 无数据")

    hints += analyze_cmp(data["gimbal_cmp"])

    print("\n================ 自动诊断线索 ================")
    if not hints:
        print("未检测到明显的异常指标（当前窗口内云台较稳）。")
    else:
        for i, h in enumerate(hints, start=1):
            print(f"{i}. {h}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
