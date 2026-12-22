#!/usr/bin/env python3
"""视觉共享内存上行 (RobotToVision) 频率与抖动精确测量脚本（只读，不动电机）。

以高频率（默认 200 µs 轮询）监听 /dev/shm/dust_vision_mailbox 的 `robot_to_vision`
seqlock 槽，精确统计：
  1) 真实发布频率：基于 (last_seq - first_seq) / 2 / elapsed
  2) 捕获完整性：捕获帧数、跳帧数 (Δseq > 2)、seqlock 并发冲突次数
  3) 帧间隔分布：min / p50 / mean / p95 / p99 / max (ms) 与周期分布直方图
  4) 载荷新鲜度：q / yaw_vel / pitch_vel 实际发生变化的有效更新率

用法：
  ./scripts/vision_rate_check.py                 # 默认采样 5.0 s
  ./scripts/vision_rate_check.py --dur 10.0
  ./scripts/vision_rate_check.py --poll-us 100   # 更高精度轮询
  ./scripts/vision_rate_check.py --dry-run
"""

from __future__ import annotations

import argparse
import math
import mmap
import os
import statistics
import struct
import sys
import time

SHM_VERSION = 0x48520003
SHM_REGION_SIZE = 88
ROBOT_SLOT_OFFSET = 8
ROBOT_SLOT_SIZE = 40
ROBOT_SLOT_FMT = "<II4ffffHBB"


def percentile(sorted_vals: list[float], p: float) -> float:
    if not sorted_vals:
        return 0.0
    idx = (len(sorted_vals) - 1) * p
    lo = int(math.floor(idx))
    hi = min(lo + 1, len(sorted_vals) - 1)
    frac = idx - lo
    return sorted_vals[lo] * (1.0 - frac) + sorted_vals[hi] * frac


def main() -> int:
    ap = argparse.ArgumentParser(description="测量视觉共享内存 RobotToVision 上行频率与抖动")
    ap.add_argument("--dur", type=float, default=5.0, help="采样时长（秒，默认 5.0）")
    ap.add_argument("--poll-us", type=float, default=200.0, help="轮询间隔（微秒，默认 200，0=全速忙等）")
    ap.add_argument("--shm", default="/dev/shm/dust_vision_mailbox", help="视觉共享内存路径")
    ap.add_argument("--dry-run", action="store_true", help="只预览配置，不打开共享内存")
    args = ap.parse_args()

    if args.dry_run:
        print(f"[dry-run] shm={args.shm}, dur={args.dur:.1f}s, poll_us={args.poll_us:.0f}")
        return 0

    if not os.path.exists(args.shm):
        print(f"!! 找不到共享内存 {args.shm}，请确认 dust_app 已启动", file=sys.stderr)
        return 1

    fd = os.open(args.shm, os.O_RDONLY)
    mm: mmap.mmap | None = None
    try:
        st = os.fstat(fd)
        if st.st_size < SHM_REGION_SIZE:
            print(f"!! 共享内存长度不足 ({st.st_size} < {SHM_REGION_SIZE})", file=sys.stderr)
            return 1
        mm = mmap.mmap(fd, SHM_REGION_SIZE, access=mmap.ACCESS_READ)
        ver = struct.unpack_from("<I", mm, 0)[0]
        if ver != SHM_VERSION:
            print(f"!! 共享内存版本不匹配 (0x{ver:08x} != 0x{SHM_VERSION:08x})", file=sys.stderr)
            return 1

        poll_s = max(0.0, args.poll_us * 1e-6)
        samples: list[tuple[int, int, tuple[float, float, float, float, float, float]]] = []
        odd_hits = 0
        retry_hits = 0
        last_seq = -1

        print(f"正在测量 {args.shm} 上行发布频率（采样 {args.dur:.1f} s，轮询 {args.poll_us:.0f} µs）…")
        t_start = time.perf_counter_ns()
        t_end = t_start + int(args.dur * 1e9)

        while True:
            now_ns = time.perf_counter_ns()
            if now_ns >= t_end:
                break

            s1 = struct.unpack_from("<I", mm, ROBOT_SLOT_OFFSET)[0]
            if s1 == 0 or (s1 & 1) != 0:
                if (s1 & 1) != 0:
                    odd_hits += 1
                if poll_s > 0.0:
                    time.sleep(poll_s)
                continue

            if s1 != last_seq:
                buf = mm[ROBOT_SLOT_OFFSET : ROBOT_SLOT_OFFSET + ROBOT_SLOT_SIZE]
                s2 = struct.unpack_from("<I", mm, ROBOT_SLOT_OFFSET)[0]
                if s1 == s2:
                    t_read = time.perf_counter_ns()
                    vals = struct.unpack(ROBOT_SLOT_FMT, buf)
                    payload = (vals[2], vals[3], vals[4], vals[5], vals[6], vals[7])
                    samples.append((t_read, s1, payload))
                    last_seq = s1
                else:
                    retry_hits += 1
                    continue

            if poll_s > 0.0:
                time.sleep(poll_s)
    finally:
        if mm is not None:
            mm.close()
        os.close(fd)

    if len(samples) < 2:
        print(f"!! 有效样本不足（{len(samples)} 帧），请确认 EtherCAT 已进入 APP 模式", file=sys.stderr)
        return 1

    elapsed_s = (samples[-1][0] - samples[0][0]) * 1e-9
    pub_count = ((samples[-1][1] - samples[0][1]) & 0xFFFFFFFF) // 2
    true_hz = pub_count / elapsed_s if elapsed_s > 0 else 0.0
    cap_count = len(samples) - 1
    cap_hz = cap_count / elapsed_s if elapsed_s > 0 else 0.0

    dts_ms: list[float] = []
    skipped_events = 0
    skipped_frames = 0
    fresh_payloads = 0

    for i in range(1, len(samples)):
        t_prev, s_prev, p_prev = samples[i - 1]
        t_cur, s_cur, p_cur = samples[i]
        dseq = ((s_cur - s_prev) & 0xFFFFFFFF) // 2
        if dseq == 1:
            dts_ms.append((t_cur - t_prev) * 1e-6)
        elif dseq > 1:
            skipped_events += 1
            skipped_frames += dseq - 1
        if p_cur != p_prev:
            fresh_payloads += 1

    fresh_hz = fresh_payloads / elapsed_s if elapsed_s > 0 else 0.0

    print("\n" + "=" * 72)
    print("【RobotToVision 上行频率统计】")
    print(f"  统计时长        : {elapsed_s:.3f} s")
    print(f"  真实发布频率    : {true_hz:.2f} Hz  (总发布 {pub_count} 帧, 均周期 {1000.0 / true_hz if true_hz > 0 else 0.0:.3f} ms)")
    print(f"  脚本捕获率      : {cap_hz:.2f} Hz  (捕获 {cap_count} 帧, 轮询漏帧 {skipped_frames} 帧/{skipped_events} 次)")
    print(f"  载荷变化有效率  : {fresh_hz:.2f} Hz  ({fresh_payloads}/{cap_count} 帧数据有更新)")
    print(f"  Seqlock 冲突    : 奇数态={odd_hits} 次, 读校验重试={retry_hits} 次")

    if dts_ms:
        s_dt = sorted(dts_ms)
        mean_dt = statistics.fmean(s_dt)
        std_dt = statistics.stdev(s_dt) if len(s_dt) >= 2 else 0.0
        b1 = sum(1 for x in s_dt if x < 1.5)
        b2 = sum(1 for x in s_dt if 1.5 <= x < 2.5)
        b3 = sum(1 for x in s_dt if 2.5 <= x < 3.5)
        b4 = sum(1 for x in s_dt if x >= 3.5)
        n_dt = len(s_dt)
        print("\n【连续帧间隔 Δt (Δseq==2)】")
        print(
            f"  mean={mean_dt:.3f} ms | std={std_dt:.3f} ms | "
            f"min={s_dt[0]:.3f} | p50={percentile(s_dt, 0.50):.3f} | "
            f"p95={percentile(s_dt, 0.95):.3f} | p99={percentile(s_dt, 0.99):.3f} | max={s_dt[-1]:.3f} ms"
        )
        print(
            f"  分布: <1.5ms={b1} ({b1*100/n_dt:.1f}%), "
            f"1.5~2.5ms={b2} ({b2*100/n_dt:.1f}%), "
            f"2.5~3.5ms={b3} ({b3*100/n_dt:.1f}%), "
            f">=3.5ms={b4} ({b4*100/n_dt:.1f}%)"
        )
    print("=" * 72)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
