#!/usr/bin/env python3
"""上 pitch 500 Hz 模拟自瞄动态响应测试脚本（默认 10 s）。

通过 /tmp/dust.sock 以 500 Hz 向 gimbal_target_up 下发模拟自瞄轨迹
（含低速跟踪、1.0 Hz 机动、目标切换阶跃、1.5 Hz 快速变向，也可切纯正弦/三角波），
自动采集 gimbal_pitch_up 日志并统计跟踪误差、幅值比与力矩出力。

用法：
  ./scripts/gimbal_up_autoaim_sim.py                  # 默认 10s 500Hz 综合自瞄场景（±8°）
  ./scripts/gimbal_up_autoaim_sim.py --wave sine --amp 8 --freq 1.0 --dur 10
  ./scripts/gimbal_up_autoaim_sim.py --dry-run
"""

from __future__ import annotations

import argparse
import math
import re
import socket
import statistics
import sys
import time
from pathlib import Path

ANSI_RE = re.compile(r"\x1b\[[0-9;?]*[A-Za-z]")
LINE_RE = re.compile(
    r"\btarget=([-+0-9.]+)\s+now=([-+0-9.]+)\s+mpos=([-+0-9.]+)\s+"
    r"e_deg=([-+0-9.]+)\s+omega=([-+0-9.]+)\s+"
    r"gyro=([-+0-9.]+)/([-+0-9.]+)/([-+0-9.]+)\s+"
    r"z3=([-+0-9.]+)\s+torque=([-+0-9.]+)\s+tau_out=([-+0-9.]+)"
)


class IpcSession:
    def __init__(self, sock_path: str, name: str = "up_autoaim_sim") -> None:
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

    def close(self) -> None:
        try:
            self.sock.sendall(b"bye\n")
        except OSError:
            pass
        self.sock.close()


def line_count(log_path: str) -> int:
    p = Path(log_path)
    if not p.exists():
        return 0
    with p.open("rb") as f:
        return sum(1 for _ in f)


def parse_logs(log_path: str, start_line: int) -> list[dict[str, float]]:
    rows = []
    with Path(log_path).open("r", errors="replace") as f:
        for idx, raw in enumerate(f, 1):
            if idx <= start_line:
                continue
            m = LINE_RE.search(ANSI_RE.sub("", raw))
            if not m:
                continue
            rows.append({
                "target": float(m.group(1)),
                "now": float(m.group(2)),
                "mpos": float(m.group(3)),
                "e_deg": float(m.group(4)),
                "omega": float(m.group(5)),
                "gyro_y": float(m.group(7)),
                "z3": float(m.group(9)),
                "torque": float(m.group(10)),
                "tau_out": float(m.group(11)),
            })
    return rows


def target_offset(wave: str, amp: float, freq: float, t: float, dur: float) -> float:
    if wave == "sine":
        return amp * math.sin(2.0 * math.pi * freq * t)
    if wave == "tri":
        frac = (freq * t) % 1.0
        if frac < 0.25:
            return amp * 4.0 * frac
        if frac < 0.75:
            return amp * (2.0 - 4.0 * frac)
        return amp * (4.0 * frac - 4.0)

    u = t / max(dur, 1e-6)
    if u < 0.25:
        return 0.6 * amp * math.sin(2.0 * math.pi * 0.4 * t)
    if u < 0.55:
        return amp * math.sin(2.0 * math.pi * 1.0 * (t - 0.25 * dur))
    if u < 0.72:
        scale = amp / 10.0
        return (12.0 * scale) if u < 0.635 else (-8.0 * scale)
    return 0.8 * amp * math.sin(2.0 * math.pi * 1.5 * (t - 0.72 * dur))


def main() -> int:
    ap = argparse.ArgumentParser(description="上 pitch 500 Hz 模拟自瞄动态响应测试")
    ap.add_argument("--wave", choices=("mix", "sine", "tri"), default="mix", help="轨迹类型（默认 mix 综合场景）")
    ap.add_argument("--amp", type=float, default=8.0, help="基准幅值（度，默认 8°）")
    ap.add_argument("--freq", type=float, default=1.0, help="sine/tri 模式频率 Hz（默认 1.0）")
    ap.add_argument("--dur", type=float, default=10.0, help="测试时长 s（默认 10.0）")
    ap.add_argument("--rate", type=float, default=500.0, help="下发频率 Hz（默认 500）")
    ap.add_argument("--restore", type=float, default=0.0, help="结束恢复目标角（度）")
    ap.add_argument("-p", "--sock", default="/tmp/dust.sock", help="IPC 套接字路径")
    ap.add_argument("-l", "--log", default="/tmp/dust.log", help="日志文件路径")
    ap.add_argument("--dry-run", action="store_true", help="只预览配置，不连接下发")
    args = ap.parse_args()

    if args.dry_run:
        print(f"[dry-run] wave={args.wave} amp=±{args.amp}° freq={args.freq}Hz dur={args.dur}s rate={args.rate}Hz")
        return 0

    start_line = line_count(args.log)
    ipc = IpcSession(args.sock, "up_autoaim_sim")
    dt = 1.0 / args.rate
    n_steps = max(1, int(round(args.dur * args.rate)))

    try:
        ipc.send("log on gimbal_pitch_up")
        time.sleep(0.08)
        print(f"开始上 pitch 500 Hz 模拟自瞄（wave={args.wave}, ±{args.amp}°, {args.dur:.1f}s @ {args.rate:.0f} Hz）…")

        t0 = time.perf_counter()
        next_t = t0
        for i in range(n_steps):
            t = i * dt
            tgt = max(-18.0, min(18.0, target_offset(args.wave, args.amp, args.freq, t, args.dur)))
            ipc.send(f"var set gimbal_target_up {tgt:.3f}")
            next_t += dt
            rem = next_t - time.perf_counter()
            if rem > 0:
                time.sleep(rem)

        elapsed = time.perf_counter() - t0
        ipc.send(f"var set gimbal_target_up {args.restore:.2f}")
        time.sleep(0.35)
    finally:
        try:
            ipc.send("log off gimbal_pitch_up")
        except Exception:
            pass
        ipc.close()

    time.sleep(0.08)
    rows = parse_logs(args.log, start_line)
    if len(rows) < 50:
        print(f"样本不足（{len(rows)} 帧），请检查 SA 是否使能", file=sys.stderr)
        return 1

    errs = [r["now"] - r["target"] for r in rows]
    tgts = [r["target"] for r in rows]
    nows = [r["now"] for r in rows]
    mposs = [r["mpos"] for r in rows]
    taus = [r["torque"] for r in rows]
    tau_outs = [r["tau_out"] for r in rows]
    z3s = [r["z3"] for r in rows]

    rms = math.sqrt(statistics.fmean(e * e for e in errs))
    max_err = max(abs(e) for e in errs)
    tgt_span = max(tgts) - min(tgts)
    now_span = max(nows) - min(nows)
    amp_ratio = (now_span / tgt_span * 100.0) if tgt_span > 1e-3 else 0.0
    tau_flips = sum(1 for a, b in zip(taus, taus[1:]) if a * b < 0.0)

    print(f"\n发送 {n_steps} 帧（实测 {n_steps / elapsed:.1f} Hz），采集 {len(rows)} 帧日志：")
    print("=" * 78)
    print(f"上 pitch 跟踪 : RMS={rms:.2f}°, 最大|误差|={max_err:.2f}°, 幅值比={amp_ratio:.1f}%")
    print(f"角度范围      : target=[{min(tgts):+.1f}°,{max(tgts):+.1f}°] | imu_p=[{min(nows):+.1f}°,{max(nows):+.1f}°] | mpos=[{min(mposs):+.1f}°,{max(mposs):+.1f}°]")
    print(f"力矩与观测    : tau_calc=[{min(taus):+.2f},{max(taus):+.2f}] N·m | tau_out=[{min(tau_outs):+.2f},{max(tau_outs):+.2f}] N·m | 力矩过零={tau_flips}次 | z3=[{min(z3s):+.1f},{max(z3s):+.1f}]")
    print("=" * 78)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
