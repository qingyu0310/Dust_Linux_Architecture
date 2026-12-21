#!/usr/bin/env python3
"""500 Hz 模拟自瞄动态响应测试脚本（默认 10 s）。

通过 /tmp/dust.sock 以 500 Hz 向 gimbal_target_small_yaw 下发模拟自瞄轨迹
（含低速跟踪、1.0 Hz 机动、目标切换阶跃、1.5 Hz 快速变向，也可切纯正弦/三角波），
自动采集 gimbal_yaw 日志并统计世界角跟踪误差、大/小 yaw 动态响应。

用法：
  ./scripts/gimbal_autoaim_sim.py                  # 默认 10s 500Hz 综合自瞄场景
  ./scripts/gimbal_autoaim_sim.py --wave sine --amp 10 --freq 1.0 --dur 10
  ./scripts/gimbal_autoaim_sim.py --dry-run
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
    r"\bworld_tgt=([-+0-9.]+)\s+imu_yaw=([-+0-9.]+)\s+"
    r"big_j=([-+0-9.]+)\s+big_w=([-+0-9.]+)\s+big_tau=([-+0-9.]+)\s+"
    r"sm_j=([-+0-9.]+)\s+sm_w=([-+0-9.]+)\s+sm_tau=([-+0-9.]+)"
)


class IpcSession:
    def __init__(self, sock_path: str, name: str = "autoaim_sim") -> None:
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


def wrap_deg(deg: float) -> float:
    return (deg + 180.0) % 360.0 - 180.0


def unwrap_series(vals: list[float]) -> list[float]:
    if not vals:
        return []
    out = [vals[0]]
    for v in vals[1:]:
        out.append(out[-1] + wrap_deg(v - out[-1]))
    return out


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
                "world_tgt": float(m.group(1)),
                "imu_yaw": float(m.group(2)),
                "big_j": float(m.group(3)),
                "big_w": float(m.group(4)),
                "big_tau": float(m.group(5)),
                "sm_j": float(m.group(6)),
                "sm_w": float(m.group(7)),
                "sm_tau": float(m.group(8)),
            })
    return rows


def target_offset(wave: str, amp: float, freq: float, t: float, dur: float) -> float:
    """返回相对 yaw0 的目标偏移角（度）。"""
    if wave == "sine":
        return amp * math.sin(2.0 * math.pi * freq * t)
    if wave == "tri":
        frac = (freq * t) % 1.0
        if frac < 0.25:
            return amp * 4.0 * frac
        if frac < 0.75:
            return amp * (2.0 - 4.0 * frac)
        return amp * (4.0 * frac - 4.0)

    # 综合自瞄场景（按 10s 比例分段）
    u = t / max(dur, 1e-6)
    if u < 0.25:
        return 0.6 * amp * math.sin(2.0 * math.pi * 0.4 * t)
    if u < 0.55:
        return amp * math.sin(2.0 * math.pi * 1.0 * (t - 0.25 * dur))
    if u < 0.72:
        # 切换目标阶跃：前半段 +12°，后半段 -8°（按 amp/10 缩放）
        scale = amp / 10.0
        return (12.0 * scale) if u < 0.635 else (-8.0 * scale)
    return 0.8 * amp * math.sin(2.0 * math.pi * 1.5 * (t - 0.72 * dur))


def main() -> int:
    ap = argparse.ArgumentParser(description="500 Hz 模拟自瞄动态响应测试")
    ap.add_argument("--wave", choices=("mix", "sine", "tri"), default="mix", help="轨迹类型（默认 mix 综合场景）")
    ap.add_argument("--amp", type=float, default=10.0, help="基准幅值（度，默认 10°）")
    ap.add_argument("--freq", type=float, default=1.0, help="sine/tri 模式频率 Hz（默认 1.0）")
    ap.add_argument("--dur", type=float, default=10.0, help="测试时长 s（默认 10.0）")
    ap.add_argument("--rate", type=float, default=500.0, help="下发频率 Hz（默认 500）")
    ap.add_argument("-p", "--sock", default="/tmp/dust.sock", help="IPC 套接字路径")
    ap.add_argument("-l", "--log", default="/tmp/dust.log", help="日志文件路径")
    ap.add_argument("-n", "--dry-run", action="store_true", help="只预览参数")
    args = ap.parse_args()

    if args.dry_run:
        print(f"[dry-run] wave={args.wave}, amp=±{args.amp}°, freq={args.freq} Hz, dur={args.dur}s @ {args.rate} Hz")
        return 0

    ipc = IpcSession(args.sock, "autoaim_sim")
    try:
        probe_start = line_count(args.log)
        ipc.send("log on gimbal_yaw")
        time.sleep(0.3)
        ipc.send("log off gimbal_yaw")
        time.sleep(0.1)
        probe_rows = parse_logs(args.log, probe_start)
        if not probe_rows:
            print("未读到 gimbal_yaw 日志，请确认程序用 | tee /tmp/dust.log 启动。", file=sys.stderr)
            return 1
        yaw0 = probe_rows[-1]["imu_yaw"]
        sm0 = probe_rows[-1]["sm_j"]
        yaw_center = wrap_deg(yaw0 - sm0)
        if abs(sm0) > 2.0:
            print(f"当前 sm_j={sm0:+.2f}°，先回中到 {yaw_center:+.2f}°（使小 yaw 位于软限中心）…")
            ipc.send(f"var set gimbal_target_small_yaw {yaw_center:.2f}")
            time.sleep(0.8)

        start_line = line_count(args.log)
        print(f"基准 yaw_center = {yaw_center:+.2f}° | 开始 500 Hz 模拟自瞄（wave={args.wave}, ±{args.amp:.0f}°, {args.dur:.1f}s @ {args.rate:.0f} Hz）…")
        ipc.send("log on gimbal_yaw")

        dt = 1.0 / args.rate
        t_start = time.monotonic()
        next_t = t_start
        sent = 0
        while True:
            now = time.monotonic()
            t_rel = now - t_start
            if t_rel > args.dur:
                break
            tgt = wrap_deg(yaw_center + target_offset(args.wave, args.amp, args.freq, t_rel, args.dur))
            ipc.send(f"var set gimbal_target_small_yaw {tgt:.2f}")
            sent += 1
            next_t += dt
            sleep_s = next_t - time.monotonic()
            if sleep_s > 0.0:
                time.sleep(sleep_s)

        ipc.send(f"var set gimbal_target_small_yaw {yaw_center:.2f}")
        time.sleep(0.5)
    finally:
        try:
            ipc.send("log off gimbal_yaw")
        except OSError:
            pass
        ipc.close()
    time.sleep(0.2)

    rows = parse_logs(args.log, start_line)
    if len(rows) < 100:
        print(f"采样不足（{len(rows)} 帧）。", file=sys.stderr)
        return 1

    wt = unwrap_series([r["world_tgt"] for r in rows])
    iy = unwrap_series([r["imu_yaw"] for r in rows])
    bj = unwrap_series([r["big_j"] for r in rows])
    sj = [r["sm_j"] for r in rows]
    errs = [iy[i] - wt[i] for i in range(len(rows))]

    rms = math.sqrt(statistics.mean(e * e for e in errs))
    max_err = max(abs(e) for e in errs)
    wt_pp = max(wt) - min(wt)
    iy_pp = max(iy) - min(iy)
    amp_ratio = 100.0 * iy_pp / wt_pp if wt_pp > 1e-3 else 0.0

    bt = [r["big_tau"] for r in rows]
    st = [r["sm_tau"] for r in rows]
    bw = [r["big_w"] for r in rows]
    bt_flips = sum(1 for i in range(1, len(bt)) if bt[i] * bt[i - 1] < 0)
    bw_flips = sum(1 for i in range(1, len(bw)) if bw[i] * bw[i - 1] < 0)

    print(f"\n发送 {sent} 帧（实测 {sent / args.dur:.1f} Hz），采集 {len(rows)} 帧日志：")
    print("=" * 78)
    print(f"世界角跟踪: RMS={rms:.2f}°, 最大|误差|={max_err:.2f}°, 幅值比={amp_ratio:.1f}%")
    print(f"大 yaw    : 范围={max(bj)-min(bj):.2f}°, big_tau=[{min(bt):+.2f},{max(bt):+.2f}] N·m, 力矩翻转={bt_flips}次, 速度翻转={bw_flips}次")
    print(f"小 yaw    : 范围=[{min(sj):+.1f}°,{max(sj):+.1f}°], sm_tau=[{min(st):+.2f},{max(st):+.2f}] N·m")
    print("=" * 78)
    return 0


if __name__ == "__main__":
    sys.exit(main())
