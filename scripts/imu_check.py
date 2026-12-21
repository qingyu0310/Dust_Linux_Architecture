#!/usr/bin/env python3
"""IMU 数据质量与更新频率综合检测脚本（只读观测，不发控制指令）。

开启 `ecat_header`、`ecat_imu`、`imu_attitude` 日志流，统计：
  1) 更新频率与延时：EtherCAT 节拍、下位机 IMU 原始采样率、EKF 解算输出率、帧龄
  2) 原始 IMU 数据 (`ecat_imu`)：未去偏 gyro / accel 三轴均值、噪声 std、合加速度模长
  3) 解算后姿态与数据 (`imu_attitude`)：去偏 gyro / accel 均值与噪声 std、
     pitch / roll / yaw 均值、抖动 std、以及采集窗口内 yaw 零漂速率 (°/s, °/min)

用法:
  ./scripts/imu_check.py
  ./scripts/imu_check.py --dur 6.0
  ./scripts/imu_check.py --analyze-only 100
"""

from __future__ import annotations

import argparse
import math
import re
import socket
import statistics
import time
from collections import Counter
from pathlib import Path

ANSI_RE = re.compile(r"\x1b\[[0-9;?]*[A-Za-z]")
HEADER_RE = re.compile(r"\bseq=(\d+)\s+tick_us=(\d+)\s+wkc=(\d+)/(\d+)")
ECAT_IMU_RE = re.compile(
    r"\bseq=(\d+)\s+tick_us=(\d+)\s+"
    r"gyro=([-+0-9.]+)/([-+0-9.]+)/([-+0-9.]+)\s+"
    r"accel=([-+0-9.]+)/([-+0-9.]+)/([-+0-9.]+)"
)
ATTITUDE_RE = re.compile(
    r"\bver=(\d+)\s+seq=(\d+)\s+dt=([-+0-9.]+)\s+"
    r"pitch=([-+0-9.]+)\s+roll=([-+0-9.]+)\s+yaw=([-+0-9.]+)\s+"
    r"gyro=([-+0-9.]+)/([-+0-9.]+)/([-+0-9.]+)\s+"
    r"accel=([-+0-9.]+)/([-+0-9.]+)/([-+0-9.]+)"
)

STREAMS = ("ecat_header", "ecat_imu", "imu_attitude")


def send_cmds(sock_path: str, cmds: list[str], name: str = "imu_check") -> None:
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as s:
        s.settimeout(2.0)
        s.connect(sock_path)
        s.sendall(f"req {name}\n".encode())
        ack = s.recv(1024).decode(errors="replace").strip()
        if not ack.startswith("OK"):
            raise RuntimeError(f"IPC 准入被拒绝: {ack}")
        for cmd in cmds:
            s.sendall((cmd + "\n").encode())
            time.sleep(0.02)
        s.sendall(b"bye\n")


def line_count(log_path: str) -> int:
    p = Path(log_path)
    if not p.exists():
        return 0
    with p.open("rb") as f:
        return sum(1 for _ in f)


def percentile(sorted_vals: list[float], p: float) -> float:
    if not sorted_vals:
        return 0.0
    idx = (len(sorted_vals) - 1) * p
    lo = int(math.floor(idx))
    hi = min(lo + 1, len(sorted_vals) - 1)
    frac = idx - lo
    return sorted_vals[lo] * (1.0 - frac) + sorted_vals[hi] * frac


def u32_diff(a: int, b: int) -> int:
    return (a - b) & 0xFFFFFFFF


def wrap_deg_diff(a: float, b: float) -> float:
    d = (a - b + 180.0) % 360.0 - 180.0
    return d


def stats_str(vals: list[float], unit: str = "", prec: int = 4) -> str:
    if not vals:
        return "N/A"
    mean = statistics.mean(vals)
    std = statistics.stdev(vals) if len(vals) >= 2 else 0.0
    mn, mx = min(vals), max(vals)
    u = f" {unit}" if unit else ""
    return (
        f"均值={mean:+.{prec}f}{u}, std={std:.{prec}f}{u}, "
        f"[{mn:+.{prec}f}, {mx:+.{prec}f}]"
    )


def parse_logs(log_path: str, start_line: int):
    headers: list[tuple[int, int]] = []
    ecat_imus: list[tuple[int, int, tuple[float, float, float], tuple[float, float, float]]] = []
    attitudes: list[tuple[int, int, float, float, float, float, tuple[float, float, float], tuple[float, float, float]]] = []
    paired_ages_us: list[int] = []

    last_mcu_tick: int | None = None

    with Path(log_path).open("r", errors="replace") as f:
        for idx, raw in enumerate(f, 1):
            if idx <= start_line:
                continue
            line = ANSI_RE.sub("", raw)

            m_hdr = HEADER_RE.search(line)
            if m_hdr:
                seq = int(m_hdr.group(1))
                tick_us = int(m_hdr.group(2))
                headers.append((seq, tick_us))
                last_mcu_tick = tick_us
                continue

            m_imu = ECAT_IMU_RE.search(line)
            if m_imu and "ver=" not in line:
                seq = int(m_imu.group(1))
                tick_us = int(m_imu.group(2))
                gyro = (float(m_imu.group(3)), float(m_imu.group(4)), float(m_imu.group(5)))
                accel = (float(m_imu.group(6)), float(m_imu.group(7)), float(m_imu.group(8)))
                ecat_imus.append((seq, tick_us, gyro, accel))
                if last_mcu_tick is not None:
                    age = u32_diff(last_mcu_tick, tick_us)
                    if age < 500_000:
                        paired_ages_us.append(age)
                continue

            m_att = ATTITUDE_RE.search(line)
            if m_att:
                ver = int(m_att.group(1))
                seq = int(m_att.group(2))
                dt = float(m_att.group(3))
                pitch = float(m_att.group(4))
                roll = float(m_att.group(5))
                yaw = float(m_att.group(6))
                gyro = (float(m_att.group(7)), float(m_att.group(8)), float(m_att.group(9)))
                accel = (float(m_att.group(10)), float(m_att.group(11)), float(m_att.group(12)))
                attitudes.append((ver, seq, dt, pitch, roll, yaw, gyro, accel))

    return headers, ecat_imus, attitudes, paired_ages_us


def summarize(headers, ecat_imus, attitudes, paired_ages_us) -> None:
    print("\n" + "=" * 74)
    print("【一、频率与延时】")

    if len(headers) >= 2:
        dt_hdr_ms = [
            u32_diff(headers[i][1], headers[i - 1][1]) / 1000.0
            for i in range(1, len(headers))
        ]
        dt_hdr_ms = [d for d in dt_hdr_ms if 0.0 < d < 100.0]
        seq_gaps = sum(
            1 for i in range(1, len(headers))
            if u32_diff(headers[i][0], headers[i - 1][0]) > 1
        )
        mean_ms = statistics.mean(dt_hdr_ms) if dt_hdr_ms else 0.0
        hz = 1000.0 / mean_ms if mean_ms > 0 else 0.0
        print(
            f"1) EtherCAT (ecat_header): {len(headers)} 帧 | "
            f"节拍均值 {mean_ms:.3f} ms ({hz:.1f} Hz), seq跳={seq_gaps}"
        )
    else:
        print(f"1) EtherCAT (ecat_header): 样本不足（{len(headers)} 帧）")

    if len(ecat_imus) >= 2:
        run_counts: list[int] = []
        unique_ticks: list[int] = [ecat_imus[0][1]]
        unique_seqs: list[int] = [ecat_imus[0][0]]
        cur_seq = ecat_imus[0][0]
        cur_run = 1
        for row in ecat_imus[1:]:
            if row[0] == cur_seq:
                cur_run += 1
            else:
                run_counts.append(cur_run)
                cur_seq = row[0]
                cur_run = 1
                unique_seqs.append(row[0])
                unique_ticks.append(row[1])
        run_counts.append(cur_run)

        dt_imu_ms = [
            u32_diff(unique_ticks[i], unique_ticks[i - 1]) / 1000.0
            for i in range(1, len(unique_ticks))
        ]
        dt_imu_ms = [d for d in dt_imu_ms if 0.0 < d < 100.0]
        mean_imu_ms = statistics.mean(dt_imu_ms) if dt_imu_ms else 0.0
        imu_hz = 1000.0 / mean_imu_ms if mean_imu_ms > 0 else 0.0
        s_dt = sorted(dt_imu_ms)
        dist = Counter(run_counts)
        dist_str = ", ".join(f"{k}帧:{v}次" for k, v in sorted(dist.items())[:6])
        print(
            f"2) 下位机 IMU (ecat_imu): {len(ecat_imus)} 帧 / 唯一seq {len(unique_seqs)} | "
            f"重复均值 {statistics.mean(run_counts):.2f} 帧 ({dist_str})"
        )
        if s_dt:
            print(
                f"   Δsample_tick_us 均值 {mean_imu_ms:.3f} ms ({imu_hz:.1f} Hz), "
                f"min={s_dt[0]:.3f}, p95={percentile(s_dt, 0.95):.3f}, max={s_dt[-1]:.3f} ms"
            )
        if paired_ages_us:
            ages_ms = sorted(a / 1000.0 for a in paired_ages_us)
            print(
                f"   到站帧龄 (mcu_tick_us - sample_tick_us): 均值 {statistics.mean(ages_ms):.3f} ms, "
                f"p95={percentile(ages_ms, 0.95):.3f} ms"
            )
    else:
        print(f"2) 下位机 IMU (ecat_imu): 样本不足（{len(ecat_imus)} 帧）")

    if len(attitudes) >= 2:
        dts_ms = sorted(a[2] * 1000.0 for a in attitudes if a[2] > 0)
        ver_gaps = sum(
            1 for i in range(1, len(attitudes))
            if attitudes[i][0] - attitudes[i - 1][0] > 1
        )
        seq_gaps = sum(
            1 for i in range(1, len(attitudes))
            if u32_diff(attitudes[i][1], attitudes[i - 1][1]) > 1
        )
        att_mean_ms = statistics.mean(dts_ms) if dts_ms else 0.0
        att_hz = 1000.0 / att_mean_ms if att_mean_ms > 0 else 0.0
        print(
            f"3) 上位机 EKF (imu_attitude): {len(attitudes)} 帧 | "
            f"dt 均值 {att_mean_ms:.3f} ms ({att_hz:.1f} Hz), "
            f"min={dts_ms[0]:.3f}, p95={percentile(dts_ms, 0.95):.3f}, max={dts_ms[-1]:.3f} ms | "
            f"ver跳={ver_gaps}, seq跳={seq_gaps}"
        )
    else:
        print(f"3) 上位机 EKF (imu_attitude): 样本不足（{len(attitudes)} 帧）")

    print("\n" + "=" * 74)
    print("【二、IMU 数据质量（建议静止状态下观测）】")

    if ecat_imus:
        # 按唯一 source_seq 去重后再统计，避免重复帧拉低方差
        uniq = []
        seen = set()
        for row in ecat_imus:
            if row[0] not in seen:
                seen.add(row[0])
                uniq.append(row)
        gx = [r[2][0] for r in uniq]
        gy = [r[2][1] for r in uniq]
        gz = [r[2][2] for r in uniq]
        ax = [r[3][0] for r in uniq]
        ay = [r[3][1] for r in uniq]
        az = [r[3][2] for r in uniq]
        anorm = [math.sqrt(x * x + y * y + z * z) for x, y, z in zip(ax, ay, az)]
        print(f"原始数据 (ecat_imu 去重后 {len(uniq)} 帧):")
        print(f"  gyro_x  : {stats_str(gx, 'rad/s', 4)}")
        print(f"  gyro_y  : {stats_str(gy, 'rad/s', 4)}")
        print(f"  gyro_z  : {stats_str(gz, 'rad/s', 4)}")
        print(f"  accel_x : {stats_str(ax, 'm/s^2', 3)}")
        print(f"  accel_y : {stats_str(ay, 'm/s^2', 3)}")
        print(f"  accel_z : {stats_str(az, 'm/s^2', 3)}")
        print(f"  |accel| : {stats_str(anorm, 'm/s^2', 3)}")

    if attitudes:
        pitches = [a[3] for a in attitudes]
        rolls = [a[4] for a in attitudes]
        yaws_raw = [a[5] for a in attitudes]
        # 展开 yaw 以防 ±180° 跳变
        yaws = [yaws_raw[0]]
        for y in yaws_raw[1:]:
            yaws.append(yaws[-1] + wrap_deg_diff(y, yaws[-1]))

        gx = [a[6][0] for a in attitudes]
        gy = [a[6][1] for a in attitudes]
        gz = [a[6][2] for a in attitudes]
        ax = [a[7][0] for a in attitudes]
        ay = [a[7][1] for a in attitudes]
        az = [a[7][2] for a in attitudes]
        anorm = [math.sqrt(x * x + y * y + z * z) for x, y, z in zip(ax, ay, az)]

        total_s = sum(a[2] for a in attitudes[1:] if a[2] > 0)
        yaw_drift = yaws[-1] - yaws[0]
        yaw_rate_s = yaw_drift / total_s if total_s > 0 else 0.0

        print(f"\n解算输出 (imu_attitude {len(attitudes)} 帧, 累计时间 {total_s:.2f} s):")
        print(f"  pitch   : {stats_str(pitches, '°', 3)}")
        print(f"  roll    : {stats_str(rolls, '°', 3)}")
        print(f"  yaw     : {stats_str(yaws, '°', 3)}")
        print(f"  yaw漂移 : {yaw_drift:+.4f}° / {total_s:.2f}s  ({yaw_rate_s:+.5f} °/s, {yaw_rate_s * 60.0:+.3f} °/min)")
        print(f"  gyro_x  : {stats_str(gx, 'rad/s', 4)}")
        print(f"  gyro_y  : {stats_str(gy, 'rad/s', 4)}")
        print(f"  gyro_z  : {stats_str(gz, 'rad/s', 4)}")
        print(f"  accel_x : {stats_str(ax, 'm/s^2', 3)}")
        print(f"  accel_y : {stats_str(ay, 'm/s^2', 3)}")
        print(f"  accel_z : {stats_str(az, 'm/s^2', 3)}")
        print(f"  |accel| : {stats_str(anorm, 'm/s^2', 3)}")
    print("=" * 74)


def main() -> None:
    ap = argparse.ArgumentParser(description="检测当前 IMU 数据质量与更新频率")
    ap.add_argument("--dur", type=float, default=5.0, help="采集时长（秒，默认 5.0）")
    ap.add_argument("--sock", default="/tmp/dust.sock", help="控制 socket 路径")
    ap.add_argument("--log", default="/tmp/dust.log", help="日志文件路径")
    ap.add_argument("--analyze-only", type=int, default=None, metavar="LINE",
                    help="仅从指定行号起分析已有日志，不连接 socket")
    ap.add_argument("--dry-run", action="store_true", help="只打印将执行的命令")
    args = ap.parse_args()

    if args.dry_run:
        print(f"[dry-run] log={args.log}, sock={args.sock}, dur={args.dur}s")
        for s in STREAMS:
            print(f"[dry-run] log on {s}")
        print(f"[dry-run] sleep {args.dur}s")
        for s in STREAMS:
            print(f"[dry-run] log off {s}")
        return

    if args.analyze_only is not None:
        start_line = args.analyze_only
        print(f"离线分析 {args.log}（第 {start_line} 行起）…")
    else:
        start_line = line_count(args.log)
        per_stream = max(args.dur / len(STREAMS), 1.0)
        print(f"正在分段采集（共 {len(STREAMS)} 路，每路 {per_stream:.1f}s，日志第 {start_line} 行起）…")
        try:
            for stream in STREAMS:
                send_cmds(args.sock, [f"log on {stream}"])
                time.sleep(per_stream)
        finally:
            try:
                send_cmds(args.sock, [f"log off {STREAMS[-1]}"])
            except Exception:
                pass
        time.sleep(0.15)
        print("日志流已关")

    headers, ecat_imus, attitudes, paired_ages_us = parse_logs(args.log, start_line)
    summarize(headers, ecat_imus, attitudes, paired_ages_us)


if __name__ == "__main__":
    main()
