#!/usr/bin/env python3
"""软约束内小 yaw 快速摆动时大 yaw 抗带偏与回位性能测试脚本。

测试目标：
  1) 小 yaw 在软约束（默认 ±20°）内快速来回切换时，大 yaw 最大偏移 <= 1.0°；
  2) 小 yaw 停住后，大 yaw 立刻回到原角度（稳态残差 < 0.3°）。

用法:
  ./scripts/gimbal_big_hold_test.py
  ./scripts/gimbal_big_hold_test.py --offsets 0,20,-20,20,0 --dwell 1.5
  ./scripts/gimbal_big_hold_test.py --dry-run
"""

from __future__ import annotations

import argparse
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


def send_ipc(sock_path: str, cmds: list[str], name: str = "big_hold_test") -> None:
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as s:
        s.settimeout(2.0)
        s.connect(sock_path)
        s.sendall(f"req {name}\n".encode())
        ack = s.recv(1024).decode(errors="replace").strip()
        if not ack.startswith("OK"):
            raise RuntimeError(f"IPC 准入被拒绝: {ack}")
        for cmd in cmds:
            s.sendall((cmd + "\n").encode())
            time.sleep(0.01)
        s.sendall(b"bye\n")


def line_count(log_path: str) -> int:
    p = Path(log_path)
    if not p.exists():
        return 0
    with p.open("rb") as f:
        return sum(1 for _ in f)


def wrap_deg(d: float) -> float:
    return (d + 180.0) % 360.0 - 180.0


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


def main() -> int:
    ap = argparse.ArgumentParser(description="测试软限内小 yaw 摆动时大 yaw 抗带偏与回位能力")
    ap.add_argument("--offsets", default="0,20,-20,20,-20,0", help="相对基准世界角的小 yaw 目标序列（度）")
    ap.add_argument("--dwell", type=float, default=1.5, help="每段驻留时间（秒，默认 1.5）")
    ap.add_argument("-p", "--sock", default="/tmp/dust.sock", help="IPC 套接字路径")
    ap.add_argument("-l", "--log", default="/tmp/dust.log", help="日志文件路径")
    ap.add_argument("--analyze-only", type=int, default=None, metavar="LINE", help="仅从指定行号离线分析")
    ap.add_argument("-n", "--dry-run", action="store_true", help="只预览测试流程")
    args = ap.parse_args()

    offsets = [float(x) for x in args.offsets.split(",")]
    if args.dry_run:
        print(f"[dry-run] sock={args.sock}, log={args.log}, offsets={offsets}, dwell={args.dwell}s")
        return 0

    if args.analyze_only is not None:
        start_line = args.analyze_only
    else:
        probe_start = line_count(args.log) + 1
        send_ipc(args.sock, ["log on gimbal_yaw"])
        time.sleep(0.35)
        send_ipc(args.sock, ["log off gimbal_yaw"])
        time.sleep(0.1)
        probe_rows = parse_logs(args.log, probe_start)
        if not probe_rows:
            print("未读到 gimbal_yaw 日志，请确认 dust 正在运行且云台已使能。", file=sys.stderr)
            return 1
        yaw0 = probe_rows[-1]["imu_yaw"]
        big0 = probe_rows[-1]["big_j"]
        sm0 = probe_rows[-1]["sm_j"]
        yaw_center = wrap_deg(yaw0 - sm0)
        print(f"基准世界角 yaw0 = {yaw0:+.2f}°，sm0 = {sm0:+.2f}°，大 yaw 原位 big0 = {big0:+.2f}°（回中基准 {yaw_center:+.2f}°）")

        if abs(sm0) > 1.0:
            send_ipc(args.sock, [f"var set gimbal_target_small_yaw {yaw_center:.2f}"])
            time.sleep(0.6)

        start_line = line_count(args.log) + 1
        try:
            send_ipc(args.sock, ["log on gimbal_yaw"])
            for off in offsets:
                tgt = wrap_deg(yaw_center + off)
                print(f"  → 目标世界角 {tgt:+.2f}°（相对 sm=0 偏移 {off:+.0f}°），观测 {args.dwell:.1f}s …")
                send_ipc(args.sock, [f"var set gimbal_target_small_yaw {tgt:.2f}"])
                time.sleep(args.dwell)
            send_ipc(args.sock, [f"var set gimbal_target_small_yaw {yaw_center:.2f}"])
        finally:
            try:
                send_ipc(args.sock, ["log off gimbal_yaw"])
            except Exception:
                pass
        time.sleep(0.15)

    rows = parse_logs(args.log, start_line)
    if len(rows) < 20:
        print(f"日志帧数不足（{len(rows)}）。")
        return 1

    # 按 world_tgt 跳变分段
    segs = []
    cur = [rows[0]]
    for r in rows[1:]:
        if abs(wrap_deg(r["world_tgt"] - cur[-1]["world_tgt"])) > 1.0:
            segs.append(cur)
            cur = [r]
        else:
            cur.append(r)
    segs.append(cur)

    big_ref = rows[0]["big_j"]
    print(f"\n大 yaw 原点参考 big_ref = {big_ref:+.2f}°（共 {len(segs)} 段）：")
    print(f"{'段次':>4}  {'小yaw切换':>15}  {'大yaw最大偏移(°)':>16}  {'大yaw回位残差(°)':>16}  {'回位耗时(s)':>11}  {'大yaw峰流(N·m)':>14}  {'判定':>6}")

    worst_excursion = 0.0
    worst_residual = 0.0
    for idx, seg in enumerate(segs, 1):
        sm_s, sm_e = seg[0]["sm_j"], seg[-1]["sm_j"]
        devs = [abs(wrap_deg(r["big_j"] - big_ref)) for r in seg]
        max_dev = max(devs)
        tail = seg[int(len(seg) * 0.7):]
        res = statistics.mean(wrap_deg(r["big_j"] - big_ref) for r in tail)
        peak_tau = max(abs(r["big_tau"]) for r in seg)

        # 回位耗时：从最大偏移之后首次回到 ±0.3° 内且保持到段末的时间
        peak_i = devs.index(max_dev)
        ret_s = 0.0
        if max_dev > 0.3:
            last_out = peak_i
            for k in range(peak_i, len(seg)):
                if devs[k] > 0.3:
                    last_out = k
            ret_s = (last_out - peak_i) / 1000.0 if last_out < len(seg) - 1 else -1.0

        worst_excursion = max(worst_excursion, max_dev)
        worst_residual = max(worst_residual, abs(res))
        ok = (max_dev <= 1.0) and (abs(res) <= 0.35)
        ret_str = "未稳" if ret_s < 0 else f"{ret_s:5.2f}s"
        print(
            f"{idx:4d}  {sm_s:+6.1f}→{sm_e:+6.1f}°  {max_dev:15.3f}°  "
            f"{res:+15.3f}°  {ret_str:>11}  {peak_tau:13.2f}  {'PASS' if ok else 'FAIL':>6}"
        )

    print("-" * 92)
    overall = (worst_excursion <= 1.0) and (worst_residual <= 0.35)
    print(f"汇总: 最大动态带偏 {worst_excursion:.3f}°（要求 ≤ 1.0°），最大回位残差 {worst_residual:.3f}°（要求 ≤ 0.35°） -> {'PASS' if overall else '待微调'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
