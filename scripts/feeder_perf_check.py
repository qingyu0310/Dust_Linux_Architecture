#!/usr/bin/env python3
"""拨弹盘性能测试脚本（启动响应 + 连续跟踪精度 + 负载/卡弹监测，持续运行直到 Ctrl-C）。

说明：
  - 只测性能，不修改任何控制参数；
  - 默认下发拨弹盘线速度 target = 0.3 m/s（通过 var set feeder_speed 下发）；
  - 注意：拨弹盘存在摩擦轮就绪互锁，请先用 friction_perf_check.py 或手动开启摩擦轮；
  - 持续运行直到用户按 Ctrl-C，退出时自动清零 feeder_speed 并关闭 ecat_friction 日志流。

用法：
  ./scripts/feeder_perf_check.py
  ./scripts/feeder_perf_check.py --speed 0.25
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
    def __init__(self, sock_path: str, name: str = "feeder_perf") -> None:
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


def calc_step_metrics(samples: list[tuple[float, float, float]], tgt_w: float) -> dict[str, float] | None:
    """分析前 2.0s 启动阶跃。samples: [(t, wf, cf)]"""
    win = [s for s in samples if s[0] <= 2.0]
    if len(win) < 20 or abs(tgt_w) < 1e-3:
        return None
    sgn = 1.0 if tgt_w >= 0 else -1.0
    tgt_abs = abs(tgt_w)
    t10 = t90 = None
    w_max = 0.0
    c_max = 0.0
    settle_band = max(0.3, 0.05 * tgt_abs)
    last_out = None
    for t, w, c in win:
        ws = w * sgn
        if ws > w_max:
            w_max = ws
        if abs(c) > c_max:
            c_max = abs(c)
        if t10 is None and ws >= 0.10 * tgt_abs:
            t10 = t
        if t90 is None and ws >= 0.90 * tgt_abs:
            t90 = t
        if abs(ws - tgt_abs) > settle_band:
            last_out = t
    if last_out is not None and last_out < win[-1][0] - 0.02:
        settle_ms = last_out * 1000.0
    elif last_out is None:
        settle_ms = 0.0
    else:
        settle_ms = float("nan")
    rise_ms = ((t90 - t10) * 1000.0) if (t10 is not None and t90 is not None) else float("nan")
    overshoot = max(0.0, (w_max - tgt_abs) / tgt_abs * 100.0)
    return {"rise_ms": rise_ms, "settle_ms": settle_ms, "ov_pct": overshoot, "cmax": c_max}


def main() -> int:
    ap = argparse.ArgumentParser(description="拨弹盘性能测试（持续运行至 Ctrl-C）")
    ap.add_argument("--speed", type=float, default=0.3, help="目标拨弹线速度 (m/s)，默认 0.3")
    ap.add_argument("--diameter", type=float, default=0.069, help="拨弹盘直径 (m)，默认 0.069")
    ap.add_argument("--keep-log", action="store_true", help="退出时不关闭 ecat_friction 日志流（与摩擦轮脚本联测时可用）")
    ap.add_argument("-p", "--sock", default="/tmp/dust.sock", help="IPC 套接字路径")
    ap.add_argument("-l", "--log", default="/tmp/dust.log", help="日志文件路径")
    args = ap.parse_args()

    radius = 0.5 * args.diameter
    tgt_v = args.speed
    tgt_w = tgt_v / radius

    stop_flag = False

    def on_sigint(_sig, _frame) -> None:
        nonlocal stop_flag
        stop_flag = True

    signal.signal(signal.SIGINT, on_sigint)
    signal.signal(signal.SIGTERM, on_sigint)

    log_path = Path(args.log)
    ipc = IpcSession(args.sock, "feeder_perf")

    samples: list[tuple[float, float, float]] = []
    step_printed = False
    interlock_warned = False
    jam_events = 0
    in_jam = False

    try:
        ipc.send("log on ecat_friction")
        time.sleep(0.05)

        if log_path.exists():
            f = log_path.open("r", errors="replace")
            f.seek(0, 2)
        else:
            raise RuntimeError(f"日志文件不存在: {args.log}")

        print(f"开始拨弹盘性能测试：目标线速度 = {tgt_v:.3f} m/s (目标角速度 ≈ {tgt_w:.2f} rad/s, D={args.diameter*1000:.1f} mm)")
        print("只测性能不改参数；持续运行中，按 Ctrl-C 停止并输出完整报告…\n")

        t0 = time.monotonic()
        last_print = t0
        win_1s: list[tuple[float, float, float, float]] = []

        ipc.send(f"var set feeder_speed {tgt_v:.4f}")

        while not stop_flag:
            chunk = f.read()
            if not chunk:
                time.sleep(0.02)
                now = time.monotonic()
                if now - last_print >= 1.0:
                    if win_1s:
                        n = len(win_1s)
                        mw = sum(x[0] for x in win_1s) / n
                        mc = sum(x[1] for x in win_1s) / n
                        fw0 = sum(x[2] for x in win_1s) / n
                        fw1 = sum(x[3] for x in win_1s) / n
                        mv = mw * radius
                        print(
                            f"[{now - t0:6.1f}s] 拨弹={mw:+6.2f} rad/s ({mv:+6.3f} m/s, 误差 {mv - tgt_v:+6.3f}) | "
                            f"电流={mc:+5.2f} A | 卡滞/过流={jam_events}"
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
                fw0 = abs(float(m.group(4)))
                fw1 = abs(float(m.group(5)))
                wf = float(m.group(6))
                cf = float(m.group(9))
                samples.append((t_rel, wf, cf))
                win_1s.append((wf, cf, fw0, fw1))

                if not step_printed and t_rel >= 2.0:
                    step_printed = True
                    sm = calc_step_metrics(samples, tgt_w)
                    if sm:
                        print(
                            f"  [启动响应] 上升={sm['rise_ms']:.0f} ms | 调节(±5%)={sm['settle_ms']:.0f} ms | "
                            f"超调={sm['ov_pct']:.1f}% | 峰值电流={sm['cmax']:.2f} A"
                        )

                if t_rel >= 1.5 and abs(tgt_w) > 0.5:
                    if abs(cf) >= 5.5 or (abs(wf) < 0.5 * abs(tgt_w) and abs(cf) >= 2.5):
                        if not in_jam:
                            in_jam = True
                            jam_events += 1
                            print(f"  >>> [负载冲击/卡滞 #{jam_events} @ {t_rel:5.2f}s] omega={wf:+.2f} rad/s, current={cf:+.2f} A")
                    elif abs(cf) < 3.0 and abs(wf - tgt_w) < 0.3 * abs(tgt_w):
                        in_jam = False

    finally:
        print("\n正在安全停机并生成报告…")
        try:
            ipc.send("var set feeder_speed 0")
            if not args.keep_log:
                ipc.send("log off ecat_friction")
        except OSError:
            pass
        ipc.close()

    n = len(samples)
    print("\n" + "=" * 84)
    print(f"【拨弹盘性能测试汇总】共采集 {n} 帧 ({n * 0.001:.2f} s) | 目标 {tgt_v:.3f} m/s ({tgt_w:.2f} rad/s)")
    if n < 50:
        print("  样本不足，请确认 dust_app 已启动且遥控器处于使能状态。")
        print("=" * 84)
        return 1

    sm = calc_step_metrics(samples, tgt_w)
    if sm:
        print("1) 启动阶跃响应:")
        print(f"   上升时间={sm['rise_ms']:.1f} ms | 调节时间(±5%)={sm['settle_ms']:.1f} ms | 超调={sm['ov_pct']:.2f}% | 峰值电流={sm['cmax']:.2f} A")

    steady = [s for s in samples if s[0] >= 1.5]
    if steady:
        ns = len(steady)
        mw = sum(s[1] for s in steady) / ns
        rms_w = math.sqrt(sum((s[1] - tgt_w) ** 2 for s in steady) / ns)
        max_err_w = max(abs(s[1] - tgt_w) for s in steady)
        mc = sum(abs(s[2]) for s in steady) / ns
        max_c = max(abs(s[2]) for s in steady)
        print("2) 稳态跟踪与电流:")
        print(f"   平均转速={mw:.2f} rad/s ({mw * radius:.3f} m/s) | 跟踪RMS={rms_w:.2f} rad/s ({rms_w * radius:.4f} m/s) | 最大偏差={max_err_w:.2f} rad/s")
        print(f"   平均|电流|={mc:.2f} A | 峰值|电流|={max_c:.2f} A | 卡滞/过流次数={jam_events}")
    print("=" * 84)
    return 0


if __name__ == "__main__":
    sys.exit(main())
