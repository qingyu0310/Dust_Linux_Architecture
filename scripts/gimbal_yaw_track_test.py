#!/usr/bin/env python3
"""大小 yaw 平滑连续波形（正弦波 / 三角波）协同跟踪测试脚本。

以 50 Hz 持续向 `gimbal_target_small_yaw` 下发平滑正弦或三角波目标（默认 ±50° 跨越软限位），
统计世界角跟踪精度，以及大/小 yaw 在协同切换期间是否存在回弹或震荡。

用法:
  ./scripts/gimbal_yaw_track_test.py
  ./scripts/gimbal_yaw_track_test.py --wave tri --amp 50 --freq 0.25 --cycles 2.5
  ./scripts/gimbal_yaw_track_test.py --dry-run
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
    def __init__(self, sock_path: str, name: str = "yaw_track") -> None:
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


def wrap_deg(d: float) -> float:
    return (d + 180.0) % 360.0 - 180.0


def unwrap_series(vals: list[float]) -> list[float]:
    if not vals:
        return []
    out = [vals[0]]
    for v in vals[1:]:
        out.append(out[-1] + wrap_deg(v - out[-1]))
    return out


def parse_logs(log_path: str, start_line: int):
    rows = []
    with Path(log_path).open("r", errors="replace") as f:
        for idx, raw in enumerate(f, 1):
            if idx <= start_line:
                continue
            line = ANSI_RE.sub("", raw)
            m = LINE_RE.search(line)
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


def wave_val(kind: str, phase_cycles: float) -> float:
    if kind == "sine":
        return math.sin(2.0 * math.pi * phase_cycles)
    # 三角波 [-1, 1]
    frac = phase_cycles % 1.0
    if frac < 0.25:
        return 4.0 * frac
    if frac < 0.75:
        return 2.0 - 4.0 * frac
    return 4.0 * frac - 4.0


def main() -> int:
    ap = argparse.ArgumentParser(description="大小 yaw 连续正弦/三角波协同跟踪测试")
    ap.add_argument("--wave", choices=("sine", "tri"), default="sine", help="目标波形（默认 sine）")
    ap.add_argument("--amp", type=float, default=50.0, help="幅值（度，默认 50° 跨越软限位）")
    ap.add_argument("--freq", type=float, default=0.25, help="频率（Hz，默认 0.25）")
    ap.add_argument("--cycles", type=float, default=2.5, help="周期数（默认 2.5）")
    ap.add_argument("--rate", type=float, default=50.0, help="下发频率 Hz（默认 50）")
    ap.add_argument("-p", "--sock", default="/tmp/dust.sock", help="IPC 套接字路径")
    ap.add_argument("-l", "--log", default="/tmp/dust.log", help="日志文件路径")
    ap.add_argument("--analyze-only", type=int, default=None, metavar="LINE", help="离线分析起始行")
    ap.add_argument("-n", "--dry-run", action="store_true", help="只预览")
    args = ap.parse_args()

    dur = args.cycles / args.freq
    if args.dry_run:
        print(f"[dry-run] wave={args.wave}, amp=±{args.amp}°, freq={args.freq} Hz, cycles={args.cycles} ({dur:.1f}s @ {args.rate} Hz)")
        return 0

    if args.analyze_only is not None:
        start_line = args.analyze_only
    else:
        ipc = IpcSession(args.sock, "yaw_track")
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

            start_line = line_count(args.log)
            print(f"基准 yaw0 = {yaw0:+.2f}° | 开始 {args.wave} 波（±{args.amp:.0f}°, {args.freq:.2f} Hz, {dur:.1f}s）…")
            ipc.send("log on gimbal_yaw")
            dt = 1.0 / args.rate
            t_start = time.monotonic()
            while True:
                t_now = time.monotonic() - t_start
                if t_now > dur:
                    break
                tgt = wrap_deg(yaw0 + args.amp * wave_val(args.wave, args.freq * t_now))
                ipc.send(f"var set gimbal_target_small_yaw {tgt:.2f}")
                time.sleep(dt)
            ipc.send(f"var set gimbal_target_small_yaw {yaw0:.2f}")
            time.sleep(0.5)
        finally:
            try:
                ipc.send("log off gimbal_yaw")
            except OSError:
                pass
            ipc.close()
        time.sleep(0.15)

    rows = parse_logs(args.log, start_line)
    if len(rows) < 50:
        print(f"采样不足（{len(rows)} 帧）。")
        return 1

    wt = unwrap_series([r["world_tgt"] for r in rows])
    iy = unwrap_series([r["imu_yaw"] for r in rows])
    bj = unwrap_series([r["big_j"] for r in rows])
    sj = [r["sm_j"] for r in rows]
    errs = [iy[i] - wt[i] for i in range(len(rows))]

    # 抽样打印约 25 行
    step = max(1, len(rows) // 25)
    print(f"\n共采集 {len(rows)} 帧（每 {step} 帧抽样）：")
    print(f"{'帧':>5}  {'world_tgt':>9}  {'imu_yaw':>8}  {'err':>6}  {'big_j':>8}  {'big_w':>6}  {'big_tau':>7}  {'sm_j':>7}  {'sm_tau':>6}")
    for i in range(0, len(rows), step):
        r = rows[i]
        print(
            f"{i:5d}  {wt[i]:+9.2f}  {iy[i]:+8.2f}  {errs[i]:+6.2f}  "
            f"{bj[i]:+8.2f}  {r['big_w']:+6.2f}  {r['big_tau']:+7.2f}  "
            f"{r['sm_j']:+7.2f}  {r['sm_tau']:+6.2f}"
        )

    rms = math.sqrt(statistics.mean(e * e for e in errs))
    wt_pp = max(wt) - min(wt)
    iy_pp = max(iy) - min(iy)
    amp_ratio = 100.0 * iy_pp / wt_pp if wt_pp > 1e-3 else 0.0

    bt = [r["big_tau"] for r in rows]
    st = [r["sm_tau"] for r in rows]
    bw = [r["big_w"] for r in rows]
    bt_flips = sum(1 for i in range(1, len(bt)) if bt[i] * bt[i - 1] < 0)
    bw_flips = sum(1 for i in range(1, len(bw)) if bw[i] * bw[i - 1] < 0)

    print("\n" + "=" * 78)
    print(f"世界角跟踪: RMS={rms:.2f}°, 最大|误差|={max(abs(e) for e in errs):.2f}°, 幅值比={amp_ratio:.1f}%")
    print(f"大 yaw    : 范围={max(bj)-min(bj):.1f}°, big_tau=[{min(bt):+.2f},{max(bt):+.2f}] N·m, 力矩翻转={bt_flips}次, 速度翻转={bw_flips}次")
    print(f"小 yaw    : 范围=[{min(sj):+.1f}°,{max(sj):+.1f}°], sm_tau=[{min(st):+.2f},{max(st):+.2f}] N·m")
    print("=" * 78)
    return 0


if __name__ == "__main__":
    sys.exit(main())
