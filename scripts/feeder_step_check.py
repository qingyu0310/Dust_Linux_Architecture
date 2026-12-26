#!/usr/bin/env python3
"""拨弹盘单弹位（2π/9 = 40°）脉冲阶跃测试脚本（打开摩擦轮 -> 触发单发步进 -> 持续运行直到 Ctrl-C）。

用法：
  ./scripts/feeder_step_check.py
  ./scripts/feeder_step_check.py --slots 9 --interval 0.5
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
    def __init__(self, sock_path: str, name: str = "feeder_step") -> None:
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
        time.sleep(0.005)

    def close(self) -> None:
        try:
            self.sock.sendall(b"bye\n")
        except OSError:
            pass
        self.sock.close()


def print_cycle_summary(idx: int, rows: list[tuple[float, float, float, float, float]], step_deg: float, tgt_omega: float) -> None:
    if len(rows) < 30:
        return
    angles_deg = [math.degrees(r[1]) for r in rows]
    end_deg = angles_deg[-1]
    max_deg = max(angles_deg)
    max_wf = max(abs(r[2]) for r in rows)
    max_cf = max(abs(r[3]) for r in rows)
    min_fric = min(r[4] for r in rows)
    fric_drop_pct = (tgt_omega - min_fric) / tgt_omega * 100.0 if tgt_omega > 1.0 else 0.0

    t10 = t90 = None
    last_out = None
    for r, deg in zip(rows, angles_deg):
        if t10 is None and deg >= 0.10 * step_deg:
            t10 = r[0]
        if t90 is None and deg >= 0.90 * step_deg:
            t90 = r[0]
        if abs(deg - step_deg) > 2.0:
            last_out = r[0]

    rise_ms = (t90 - t10) if (t10 is not None and t90 is not None) else float("nan")
    settle_ms = last_out if (last_out is not None and last_out < rows[-1][0] - 10.0) else (0.0 if last_out is None else float("nan"))
    overshoot_deg = max(0.0, max_deg - step_deg)
    overshoot_pct = overshoot_deg / step_deg * 100.0

    print(
        f"[第 {idx} 格] 终值={end_deg:5.2f}° (偏差 {end_deg - step_deg:+5.2f}°) | "
        f"超调=+{overshoot_deg:4.2f}° ({overshoot_pct:4.1f}%) | 上升={rise_ms:3.0f}ms 调节={settle_ms:3.0f}ms | "
        f"峰值={max_wf:5.2f}rad/s / {max_cf:4.2f}A | 摩擦轮掉速={fric_drop_pct:4.1f}%"
    )


def main() -> int:
    ap = argparse.ArgumentParser(description="拨弹盘单弹位脉冲响应测试（持续运行至 Ctrl-C）")
    ap.add_argument("--slots", type=float, default=9.0, help="拨弹盘弹位数，默认 9")
    ap.add_argument("--interval", type=float, default=0.50, help="单发统计周期 (s)，默认 0.50")
    ap.add_argument("--tgt-omega", type=float, default=500.0, help="摩擦轮参考角速度 (rad/s)，默认 500.0")
    ap.add_argument("-p", "--sock", default="/tmp/dust.sock", help="IPC 套接字路径")
    ap.add_argument("-l", "--log", default="/tmp/dust.log", help="日志文件路径")
    args = ap.parse_args()

    stop_flag = False

    def on_sig(_sig, _frame) -> None:
        nonlocal stop_flag
        stop_flag = True

    signal.signal(signal.SIGINT, on_sig)
    signal.signal(signal.SIGTERM, on_sig)

    log_path = Path(args.log)
    if not log_path.exists():
        raise RuntimeError(f"日志文件不存在: {args.log}")

    step_rad = 2.0 * math.pi / args.slots
    step_deg = math.degrees(step_rad)
    cycle_frames = max(50, int(round(args.interval * 1000.0)))

    ipc = IpcSession(args.sock, "feeder_step")
    all_cycles: list[list[tuple[float, float, float, float, float]]] = []
    cur_rows: list[tuple[float, float, float, float, float]] = []

    try:
        ipc.send("log on ecat_friction")
        ipc.send("var set feeder_on 0")
        ipc.send("var set feeder_mode 1")
        ipc.send("var set friction_on 1")
        time.sleep(0.05)

        f = log_path.open("r", errors="replace")
        f.seek(0, 2)

        print("正在开启摩擦轮并等待起转稳定（1.5 s）…")
        time.sleep(1.5)
        f.read()

        print(f"开始单弹位步进测试（1 格 = {step_deg:.1f}° / {step_rad:.4f} rad，周期 {args.interval:.2f} s）；持续运行中，按 Ctrl-C 停止…\n")
        angle_rad = 0.0
        ipc.send("var set feeder_on 1")

        while not stop_flag:
            chunk = f.read()
            if not chunk:
                time.sleep(0.005)
                continue
            for raw in chunk.splitlines():
                m = LINE_RE.search(ANSI_RE.sub("", raw))
                if not m:
                    continue
                t_ms = len(cur_rows) * 1.0
                w0 = abs(float(m.group(4)))
                w1 = abs(float(m.group(5)))
                wf = float(m.group(6))
                cf = float(m.group(9))
                angle_rad += wf * 0.001
                cur_rows.append((t_ms, angle_rad, wf, cf, min(w0, w1)))

                if len(cur_rows) >= cycle_frames:
                    all_cycles.append(cur_rows)
                    print_cycle_summary(len(all_cycles), cur_rows, step_deg, args.tgt_omega)
                    cur_rows = []
                    angle_rad = 0.0

    finally:
        print("\n正在安全停机…")
        try:
            ipc.send("var set feeder_on 0")
            ipc.send("var set feeder_mode 0")
            ipc.send("var set friction_on 0")
            ipc.send("log off ecat_friction")
        except OSError:
            pass
        ipc.close()

    if cur_rows and len(cur_rows) >= 50:
        all_cycles.append(cur_rows)
        print_cycle_summary(len(all_cycles), cur_rows, step_deg, args.tgt_omega)

    print("\n" + "=" * 88)
    print(f"【拨弹盘单弹位测试汇总】共完成 {len(all_cycles)} 格 | 目标 {step_deg:.1f}°")
    if all_cycles:
        ends = [math.degrees(c[-1][1]) for c in all_cycles]
        print(f"  终值范围: [{min(ends):.2f}°, {max(ends):.2f}°] | 平均={sum(ends)/len(ends):.2f}° (偏差 {sum(ends)/len(ends)-step_deg:+.2f}°)")
    print("=" * 88)
    return 0


if __name__ == "__main__":
    sys.exit(main())
