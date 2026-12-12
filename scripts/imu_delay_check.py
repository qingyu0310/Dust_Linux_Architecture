#!/usr/bin/env python3
"""IMU 延时与更新率诊断脚本。

同时开启 `ecat_header`、`ecat_imu`、`imu_attitude` 日志流（只读观测，不发控制指令），
分层定位 IMU 延时 / 低频阶梯现象来自哪一环：
  1) EtherCAT 接收帧率 (`ecat_header`: mcu_tick_us)
  2) 下位机 IMU 原始采样更新率与帧龄 (`ecat_imu`: source_seq, sample_tick_us)
  3) 上位机 EKF 解算输出率与丢帧 (`imu_attitude`: ver, seq, dt)

用法:
  ./scripts/imu_delay_check.py
  ./scripts/imu_delay_check.py --dur 5.0
  ./scripts/imu_delay_check.py --analyze-only 100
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
    r"\bseq=(\d+)\s+tick_us=(\d+)\s+gyro=([-+0-9.]+)/([-+0-9.]+)/([-+0-9.]+)"
)
ATTITUDE_RE = re.compile(
    r"\bver=(\d+)\s+seq=(\d+)\s+dt=([-+0-9.]+)\s+pitch=([-+0-9.]+)\s+roll=([-+0-9.]+)\s+yaw=([-+0-9.]+)"
)

STREAMS = ("ecat_header", "ecat_imu", "imu_attitude")


def send_cmds(sock_path: str, cmds: list[str]) -> None:
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as s:
        s.settimeout(2.0)
        s.connect(sock_path)
        for cmd in cmds:
            s.sendall((cmd + "\n").encode())
            time.sleep(0.02)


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


def parse_logs(log_path: str, start_line: int):
    headers: list[tuple[int, int]] = []          # (feedback_seq, mcu_tick_us)
    ecat_imus: list[tuple[int, int]] = []        # (source_seq, sample_tick_us)
    attitudes: list[tuple[int, int, float]] = [] # (ver, source_seq, dt)
    paired_ages_us: list[int] = []               # mcu_tick_us - sample_tick_us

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
                ecat_imus.append((seq, tick_us))
                if last_mcu_tick is not None:
                    age = u32_diff(last_mcu_tick, tick_us)
                    if age < 500_000:  # 过滤异常回绕 (<0.5s)
                        paired_ages_us.append(age)
                continue

            m_att = ATTITUDE_RE.search(line)
            if m_att:
                ver = int(m_att.group(1))
                seq = int(m_att.group(2))
                dt = float(m_att.group(3))
                attitudes.append((ver, seq, dt))

    return headers, ecat_imus, attitudes, paired_ages_us


def summarize(
    headers: list[tuple[int, int]],
    ecat_imus: list[tuple[int, int]],
    attitudes: list[tuple[int, int, float]],
    paired_ages_us: list[int],
) -> None:
    print("\n" + "=" * 72)
    print("1) EtherCAT 接收节拍 (ecat_header)")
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
        print(f"   总帧数: {len(headers)} | MCU 节拍均值: {mean_ms:.3f} ms ({hz:.1f} Hz)")
        if dt_hdr_ms:
            print(f"   节拍 min/max: {min(dt_hdr_ms):.3f} / {max(dt_hdr_ms):.3f} ms | seq 跳变次数: {seq_gaps}")
    else:
        print(f"   样本不足（{len(headers)} 帧）")

    print("\n2) 下位机 IMU 原始采样 (ecat_imu)")
    imu_update_hz = 0.0
    repeat_mean = 0.0
    if len(ecat_imus) >= 2:
        run_counts: list[int] = []
        unique_ticks: list[int] = [ecat_imus[0][1]]
        unique_seqs: list[int] = [ecat_imus[0][0]]
        cur_seq = ecat_imus[0][0]
        cur_run = 1
        for seq, tick in ecat_imus[1:]:
            if seq == cur_seq:
                cur_run += 1
            else:
                run_counts.append(cur_run)
                cur_seq = seq
                cur_run = 1
                unique_seqs.append(seq)
                unique_ticks.append(tick)
        run_counts.append(cur_run)

        dt_imu_ms = [
            u32_diff(unique_ticks[i], unique_ticks[i - 1]) / 1000.0
            for i in range(1, len(unique_ticks))
        ]
        dt_imu_ms = [d for d in dt_imu_ms if 0.0 < d < 100.0]
        seq_jumps = [
            u32_diff(unique_seqs[i], unique_seqs[i - 1])
            for i in range(1, len(unique_seqs))
        ]
        dropped_on_wire = sum(j - 1 for j in seq_jumps if j > 1)

        repeat_mean = statistics.mean(run_counts)
        dist = Counter(run_counts)
        dist_str = ", ".join(f"{k}帧:{v}次" for k, v in sorted(dist.items())[:8])

        mean_imu_ms = statistics.mean(dt_imu_ms) if dt_imu_ms else 0.0
        imu_update_hz = 1000.0 / mean_imu_ms if mean_imu_ms > 0 else 0.0
        s_dt = sorted(dt_imu_ms)

        print(f"   EtherCAT 帧数: {len(ecat_imus)} | 唯一 source_seq 数: {len(unique_seqs)}")
        print(f"   同一 source_seq 连续重复: 平均 {repeat_mean:.2f} 帧 ({dist_str})")
        if s_dt:
            print(
                f"   下位机采样间隔 Δsample_tick_us: 均值 {mean_imu_ms:.3f} ms ({imu_update_hz:.1f} Hz), "
                f"min={s_dt[0]:.3f}, p95={percentile(s_dt, 0.95):.3f}, max={s_dt[-1]:.3f} ms"
            )
        print(f"   source_seq 跳号丢包数: {dropped_on_wire}")
        if paired_ages_us:
            ages_ms = sorted(a / 1000.0 for a in paired_ages_us)
            print(
                f"   到站帧龄 (mcu_tick_us - sample_tick_us): 均值 {statistics.mean(ages_ms):.3f} ms, "
                f"min={ages_ms[0]:.3f}, p95={percentile(ages_ms, 0.95):.3f}, max={ages_ms[-1]:.3f} ms"
            )
    else:
        print(f"   样本不足（{len(ecat_imus)} 帧）")

    print("\n3) 上位机 EKF 解算输出 (imu_attitude)")
    att_mean_ms = 0.0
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
        print(f"   解算输出帧数: {len(attitudes)} | EKF 步长 dt 均值: {att_mean_ms:.3f} ms ({att_hz:.1f} Hz)")
        if dts_ms:
            print(
                f"   EKF dt min={dts_ms[0]:.3f}, p95={percentile(dts_ms, 0.95):.3f}, max={dts_ms[-1]:.3f} ms | "
                f"ver跳={ver_gaps}, seq跳={seq_gaps}"
            )
    else:
        print(f"   样本不足（{len(attitudes)} 帧）")

    print("\n" + "-" * 72)
    print("诊断结论:")
    if repeat_mean >= 1.5 and imu_update_hz > 0:
        print(
            f"  [定位到源头] 下位机 IMU 仅以约 {imu_update_hz:.1f} Hz（~{1000.0 / imu_update_hz:.2f} ms）"
            f"更新 source_seq，\n"
            f"  每个样本在 1 kHz EtherCAT 周期中平均重复 {repeat_mean:.2f} 帧；\n"
            f"  上位机 ImuManager::Solve 按 source_seq 去重，因此 EKF 也同步降为 {imu_update_hz:.1f} Hz。\n"
            f"  （若同时存在到站帧龄 > 1ms，则下位机侧还存在额外缓冲/调度滞后。）"
        )
    elif att_mean_ms > 2.0 and repeat_mean < 1.5 and repeat_mean > 0:
        print(
            f"  下位机 IMU 更新很快，但上位机 EKF 输出间隔 {att_mean_ms:.2f} ms，"
            f"瓶颈在上位机线程/解算或日志丢帧。"
        )
    else:
        print("  样本数据完整，请结合上方各层帧率与帧龄判断。")


def main() -> None:
    ap = argparse.ArgumentParser(description="诊断 IMU 延时与更新率来源")
    ap.add_argument("--dur", type=float, default=4.0, help="采集时长（秒，默认 4.0）")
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
        print(f"正在采集 {args.dur:.1f}s（{', '.join(STREAMS)}，日志第 {start_line} 行起）…")
        try:
            send_cmds(args.sock, [f"log on {s}" for s in STREAMS])
            time.sleep(args.dur)
        finally:
            try:
                send_cmds(args.sock, [f"log off {s}" for s in STREAMS])
            except Exception:
                pass
        time.sleep(0.15)
        print("日志流已关")

    headers, ecat_imus, attitudes, paired_ages_us = parse_logs(args.log, start_line)
    summarize(headers, ecat_imus, attitudes, paired_ages_us)


if __name__ == "__main__":
    main()
