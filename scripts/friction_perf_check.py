#!/usr/bin/env python3
"""摩擦轮性能测试脚本（启动响应 + 打弹掉速恢复 + 稳态精度，持续运行直到 Ctrl-C）。

说明：
  - 只测性能，不修改任何控制参数；
  - 默认下发弹速 target = 15.0 m/s（通过 var set bullet_speed 下发）；
  - 持续运行直到用户按 Ctrl-C，退出时自动清零 bullet_speed 并关闭 ecat_friction 日志流。

用法：
  ./scripts/friction_perf_check.py
  ./scripts/friction_perf_check.py --speed 18.0
"""

from __future__ import annotations

import argparse
import math
import re
import signal
import socket
import sys
import time
from pathlib import Path

ANSI_RE = re.compile(r"\x1b\[[0-9;?]*[A-Za-z]")
LINE_RE = re.compile(
    r"\bst=(\d+)/(\d+)/(\d+)\s+omega=([-+0-9.]+)/([-+0-9.]+)/([-+0-9.]+)\s+"
    r"current=([-+0-9.]+)/([-+0-9.]+)/([-+0-9.]+)"
)


class IpcSession:
    def __init__(self, sock_path: str, name: str = "friction_perf") -> None:
        self.sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self.sock.settimeout(2.0)
        self.sock.connect(sock_path)
        self.sock.sendall(f"req {name}\n".encode())
        ack = self.sock.recv(1024).decode(errors="replace").strip()
        if not ack.startswith("OK"):
            self.sock.close()
            raise RuntimeError(f"IPC 准入被拒绝: {ack}")

    def send(self, cmd: str) -> None:
        self.sock.sendall((cmd + "\n").encode())
        time.sleep(0.01)

    def close(self) -> None:
        try:
            self.sock.sendall(b"bye\n")
        except OSError:
            pass
        self.sock.close()


def calc_step_metrics(samples: list[tuple[float, float, float, float, float]], tgt_w: float) -> dict[str, float] | None:
    """分析启动阶跃（取前 2.0s 数据）。samples: [(t, |w0|, |w1|, |c0|, |c1|)]"""
    if len(samples) < 20:
        return None
    win = [s for s in samples if s[0] <= 2.0]
    if not win:
        return None

    def single_axis(idx_w: int, idx_c: int) -> tuple[float, float, float, float]:
        t10 = t90 = t_settle = None
        w_max = 0.0
        c_max = 0.0
        settle_band = max(5.0, 0.02 * tgt_w)
        # 从后往前找最后一次超出稳态带的时间作为调节时间
        last_out = None
        for t, w0, w1, c0, c1 in win:
            w = w0 if idx_w == 1 else w1
            c = c0 if idx_c == 3 else c1
            if w > w_max:
                w_max = w
            if c > c_max:
                c_max = c
            if t10 is None and w >= 0.10 * tgt_w:
                t10 = t
            if t90 is None and w >= 0.90 * tgt_w:
                t90 = t
            if abs(w - tgt_w) > settle_band:
                last_out = t
        if last_out is not None and last_out < win[-1][0] - 0.02:
            t_settle = last_out * 1000.0
        elif last_out is None:
            t_settle = 0.0
        else:
            t_settle = float("nan")
        rise_ms = ((t90 - t10) * 1000.0) if (t10 is not None and t90 is not None) else float("nan")
        overshoot = max(0.0, (w_max - tgt_w) / tgt_w * 100.0) if tgt_w > 1e-3 else 0.0
        return rise_ms, t_settle, overshoot, c_max

    r0, s0, o0, c0 = single_axis(1, 3)
    r1, s1, o1, c1 = single_axis(2, 4)
    return {
        "rise0_ms": r0, "settle0_ms": s0, "ov0_pct": o0, "cmax0": c0,
        "rise1_ms": r1, "settle1_ms": s1, "ov1_pct": o1, "cmax1": c1,
    }


def main() -> int:
    ap = argparse.ArgumentParser(description="摩擦轮性能测试（持续运行至 Ctrl-C）")
    ap.add_argument("--speed", type=float, default=15.0, help="目标弹速 (m/s)，默认 15.0")
    ap.add_argument("--radius", type=float, default=0.03, help="摩擦轮半径 (m)，默认 0.03")
    ap.add_argument("--drop-pct", type=float, default=3.0, help="掉速判定阈值 (%%)，默认 3.0%%")
    ap.add_argument("-p", "--sock", default="/tmp/dust.sock", help="IPC 套接字路径")
    ap.add_argument("-l", "--log", default="/tmp/dust.log", help="日志文件路径")
    args = ap.parse_args()

    tgt_v = max(0.0, args.speed)
    tgt_w = tgt_v / args.radius
    drop_thresh = max(10.0, tgt_w * (args.drop_pct / 100.0))
    recover_band = max(8.0, tgt_w * 0.02)

    stop_flag = False

    def on_sigint(_sig, _frame) -> None:
        nonlocal stop_flag
        stop_flag = True

    signal.signal(signal.SIGINT, on_sigint)
    signal.signal(signal.SIGTERM, on_sigint)

    log_path = Path(args.log)
    ipc = IpcSession(args.sock, "friction_perf")

    samples: list[tuple[float, float, float, float, float]] = []
    shots: list[dict[str, float]] = []

    # 掉速恢复状态机
    in_drop = False
    drop_t_start = 0.0
    min_w_both = tgt_w
    peak_c0 = 0.0
    peak_c1 = 0.0
    recover_ok_cnt = 0
    step_printed = False

    try:
        ipc.send("log on ecat_friction")
        time.sleep(0.05)

        if log_path.exists():
            f = log_path.open("r", errors="replace")
            f.seek(0, 2)
        else:
            raise RuntimeError(f"日志文件不存在: {args.log}")

        print(f"开始摩擦轮性能测试：目标弹速 = {tgt_v:.2f} m/s (目标角速度 ≈ {tgt_w:.1f} rad/s, r={args.radius:.3f} m)")
        print("只测性能不改参数；持续运行中，按 Ctrl-C 停止并输出完整报告…\n")

        t0 = time.monotonic()
        last_print = t0
        win_1s: list[tuple[float, float, float, float]] = []

        ipc.send(f"var set bullet_speed {tgt_v:.3f}")

        while not stop_flag:
            chunk = f.read()
            if not chunk:
                time.sleep(0.02)
                now = time.monotonic()
                if now - last_print >= 1.0:
                    if win_1s:
                        n = len(win_1s)
                        mw0 = sum(x[0] for x in win_1s) / n
                        mw1 = sum(x[1] for x in win_1s) / n
                        mc0 = sum(x[2] for x in win_1s) / n
                        mc1 = sum(x[3] for x in win_1s) / n
                        mv = 0.5 * (mw0 + mw1) * args.radius
                        print(
                            f"[{now - t0:6.1f}s] 轮速={mw0:6.1f}/{mw1:6.1f} rad/s "
                            f"(线速 {mv:5.2f} m/s, 误差 {mv - tgt_v:+5.2f}) | "
                            f"电流={mc0:4.2f}/{mc1:4.2f} A | 累计打弹={len(shots)}"
                        )
                        win_1s.clear()
                    else:
                        print(f"[{now - t0:6.1f}s] 等待 ecat_friction 日志帧…")
                    last_print = now
                continue

            for raw in chunk.splitlines():
                m = LINE_RE.search(ANSI_RE.sub("", raw))
                if not m:
                    continue
                t_rel = len(samples) * 0.001
                w0 = abs(float(m.group(4)))
                w1 = abs(float(m.group(5)))
                c0 = abs(float(m.group(7)))
                c1 = abs(float(m.group(8)))
                samples.append((t_rel, w0, w1, c0, c1))
                win_1s.append((w0, w1, c0, c1))

                # 2.5s 后输出一次启动阶跃结果
                if not step_printed and t_rel >= 2.5:
                    step_printed = True
                    sm = calc_step_metrics(samples, tgt_w)
                    if sm:
                        print(
                            f"  [启动响应] 槽0: 上升={sm['rise0_ms']:.0f}ms 调节={sm['settle0_ms']:.0f}ms 超调={sm['ov0_pct']:.1f}% 峰值={sm['cmax0']:.2f}A | "
                            f"槽1: 上升={sm['rise1_ms']:.0f}ms 调节={sm['settle1_ms']:.0f}ms 超调={sm['ov1_pct']:.1f}% 峰值={sm['cmax1']:.2f}A"
                        )

                # 打弹掉速与恢复检测（启动 1.5s 稳定后开始）
                if t_rel >= 1.5:
                    w_min = min(w0, w1)
                    if not in_drop:
                        if w_min < tgt_w - drop_thresh:
                            in_drop = True
                            drop_t_start = t_rel
                            min_w_both = w_min
                            peak_c0 = c0
                            peak_c1 = c1
                            recover_ok_cnt = 0
                    else:
                        if w_min < min_w_both:
                            min_w_both = w_min
                        if c0 > peak_c0:
                            peak_c0 = c0
                        if c1 > peak_c1:
                            peak_c1 = c1
                        if abs(w0 - tgt_w) <= recover_band and abs(w1 - tgt_w) <= recover_band:
                            recover_ok_cnt += 1
                            if recover_ok_cnt >= 10:
                                rec_ms = (t_rel - drop_t_start - 0.010) * 1000.0
                                drop_w = tgt_w - min_w_both
                                drop_pct = drop_w / tgt_w * 100.0
                                interval_ms = (drop_t_start - shots[-1]["t"]) * 1000.0 if shots else None
                                shots.append({
                                    "t": drop_t_start,
                                    "interval_ms": interval_ms,
                                    "drop_w": drop_w,
                                    "drop_pct": drop_pct,
                                    "min_v": min_w_both * args.radius,
                                    "rec_ms": max(1.0, rec_ms),
                                    "c0": peak_c0,
                                    "c1": peak_c1,
                                })
                                interval_str = (
                                    f" | 间隔 {interval_ms:6.1f} ms ({1000.0 / interval_ms:4.1f} 发/s)"
                                    if interval_ms is not None and interval_ms > 0.0
                                    else ""
                                )
                                print(
                                    f"  >>> [第 {len(shots)} 发 @ {drop_t_start:5.2f}s{interval_str}] "
                                    f"掉速 -{drop_w:5.1f} rad/s (-{drop_pct:4.1f}%, 最低 {min_w_both * args.radius:.2f} m/s) | "
                                    f"恢复耗时 {max(1.0, rec_ms):5.1f} ms | 峰值电流 {peak_c0:.2f}/{peak_c1:.2f} A"
                                )
                                in_drop = False
                        else:
                            recover_ok_cnt = 0

    finally:
        print("\n正在安全停机并生成报告…")
        try:
            ipc.send("var set bullet_speed 0")
            ipc.send("log off ecat_friction")
        except OSError:
            pass
        ipc.close()

    n = len(samples)
    print("\n" + "=" * 84)
    print(f"【摩擦轮性能测试汇总】共采集 {n} 帧 ({n * 0.001:.2f} s) | 目标 {tgt_v:.2f} m/s ({tgt_w:.1f} rad/s)")
    if n < 50:
        print("  样本不足，请确认 dust_app 已启动且遥控器处于使能状态。")
        print("=" * 84)
        return 1

    sm = calc_step_metrics(samples, tgt_w)
    if sm:
        print("1) 启动阶跃响应:")
        print(f"   槽0: 上升时间={sm['rise0_ms']:.1f} ms | 调节时间(±2%)={sm['settle0_ms']:.1f} ms | 超调={sm['ov0_pct']:.2f}% | 峰值电流={sm['cmax0']:.2f} A")
        print(f"   槽1: 上升时间={sm['rise1_ms']:.1f} ms | 调节时间(±2%)={sm['settle1_ms']:.1f} ms | 超调={sm['ov1_pct']:.2f}% | 峰值电流={sm['cmax1']:.2f} A")

    steady = [s for s in samples if s[0] >= 1.5 and abs(s[1] - tgt_w) <= recover_band and abs(s[2] - tgt_w) <= recover_band]
    if steady:
        ns = len(steady)
        m0 = sum(s[1] for s in steady) / ns
        m1 = sum(s[2] for s in steady) / ns
        rms0 = math.sqrt(sum((s[1] - tgt_w) ** 2 for s in steady) / ns)
        rms1 = math.sqrt(sum((s[2] - tgt_w) ** 2 for s in steady) / ns)
        sync_rms = math.sqrt(sum((s[1] - s[2]) ** 2 for s in steady) / ns)
        mc0 = sum(s[3] for s in steady) / ns
        mc1 = sum(s[4] for s in steady) / ns
        print("2) 稳态精度:")
        print(f"   槽0: 均值={m0:.2f} rad/s ({m0 * args.radius:.2f} m/s) | 跟踪RMS={rms0:.2f} rad/s | 稳态电流={mc0:.2f} A")
        print(f"   槽1: 均值={m1:.2f} rad/s ({m1 * args.radius:.2f} m/s) | 跟踪RMS={rms1:.2f} rad/s | 稳态电流={mc1:.2f} A")
        print(f"   两轮转速差 RMS = {sync_rms:.2f} rad/s")

    print(f"3) 打弹掉速与恢复（共检测到 {len(shots)} 发）:")
    if shots:
        avg_rec = sum(x["rec_ms"] for x in shots) / len(shots)
        max_rec = max(x["rec_ms"] for x in shots)
        avg_drop = sum(x["drop_pct"] for x in shots) / len(shots)
        max_drop = max(x["drop_pct"] for x in shots)
        print(f"   平均掉速={avg_drop:.1f}% (最大 {max_drop:.1f}%) | 平均恢复时间={avg_rec:.1f} ms (最慢 {max_rec:.1f} ms)")
        intervals = [x["interval_ms"] for x in shots if x["interval_ms"] is not None and x["interval_ms"] > 0.0]
        if intervals:
            avg_int = sum(intervals) / len(intervals)
            min_int = min(intervals)
            max_int = max(intervals)
            burst = [dt for dt in intervals if dt < 1000.0]
            burst_str = (
                f" | 连发(<1s)均值={sum(burst) / len(burst):.1f} ms ({1000.0 / (sum(burst) / len(burst)):.1f} 发/s)"
                if burst else ""
            )
            print(
                f"   射弹间隔: 平均={avg_int:.1f} ms ({1000.0 / avg_int:.1f} 发/s) | "
                f"最短={min_int:.1f} ms (最高 {1000.0 / min_int:.1f} 发/s) | 最长={max_int:.1f} ms{burst_str}"
            )
    else:
        print("   未检测到超过阈值的打弹掉速事件。")
    print("=" * 84)
    return 0


if __name__ == "__main__":
    sys.exit(main())
