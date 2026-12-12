#!/usr/bin/env python3
"""遥控松手后小幅度移动诊断脚本（只读观测，不发控制指令）。

开启 `gimbal_yaw` 日志流采集（默认 20 秒），自动识别每次“遥控松手/停止”的时刻，
逐段追踪松手后 0s → 0.5s → 1.0s → 2.0s → 3.0s 内：
  - world_tgt 是否仍在慢漂（遥控器零偏/死区）
  - imu_yaw / e_world 是否在收尾回正（跟随滞后/超调回落）
  - sm_j 与 big_j 是否等量反向互推（大/小 yaw 静差交换）

用法:
  ./scripts/gimbal_yaw_stop_check.py
  ./scripts/gimbal_yaw_stop_check.py --dur 20
  ./scripts/gimbal_yaw_stop_check.py --analyze-only 100
"""

from __future__ import annotations

import argparse
import re
import socket
import statistics
import time
from pathlib import Path

ANSI_RE = re.compile(r"\x1b\[[0-9;?]*[A-Za-z]")
LINE_RE = re.compile(
    r"\bworld_tgt=([-+0-9.]+)\s+imu_yaw=([-+0-9.]+)\s+"
    r"big_j=([-+0-9.]+)\s+big_w=([-+0-9.]+)\s+big_tau=([-+0-9.]+)\s+"
    r"sm_j=([-+0-9.]+)\s+sm_w=([-+0-9.]+)\s+sm_tau=([-+0-9.]+)"
)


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


def analyze_stops(rows: list[dict], dur_s: float) -> None:
    n = len(rows)
    if n < 200:
        print(f"采样不足（{n} 帧）。")
        return

    hz = n / dur_s if dur_s > 0 else 1000.0
    wt = unwrap_series([r["world_tgt"] for r in rows])
    iy = unwrap_series([r["imu_yaw"] for r in rows])
    bj = unwrap_series([r["big_j"] for r in rows])
    sj = [r["sm_j"] for r in rows]

    # 计算 100ms 滑动速度（°/s）用于识别“刚从运动停下”
    w100 = max(5, int(round(0.1 * hz)))
    moving = [False] * n
    for i in range(w100, n):
        rate = abs(wt[i] - wt[i - w100]) / (w100 / hz)
        moving[i] = rate > 2.0  # > 2 °/s 认为在打遥控

    # 找“至少运动 0.2s 后、接下来至少静止 1.2s”的松手时刻
    min_move = max(10, int(round(0.2 * hz)))
    min_still = max(50, int(round(1.2 * hz)))
    stops: list[tuple[int, int]] = []  # (stop_idx, still_end_idx)
    i = w100
    while i < n - min_still:
        if moving[i - 1] and not moving[i]:
            # 检查前面确实在动
            if sum(moving[max(0, i - min_move):i]) >= min_move // 2:
                j = i
                while j < n and not moving[j]:
                    j += 1
                if j - i >= min_still:
                    stops.append((i, j - 1))
                    i = j
                    continue
        i += 1

    print(f"\n共采集 {n} 帧（约 {hz:.0f} Hz），检测到 {len(stops)} 次“遥控松手”事件：")
    if not stops:
        print("  未检测到明显的“打杆后松手停住至少 1.2s”片段；请先打一下遥控再完全松手停 2~3 秒。")
        return

    tgt_drifts = []
    imu_moves = []
    anti_moves = []

    for k, (s_idx, e_idx) in enumerate(stops, 1):
        still_s = (e_idx - s_idx) / hz
        d_wt = wt[e_idx] - wt[s_idx]
        d_iy = iy[e_idx] - iy[s_idx]
        d_sj = sj[e_idx] - sj[s_idx]
        d_bj = bj[e_idx] - bj[s_idx]
        e0 = wrap_deg(rows[s_idx]["imu_yaw"] - rows[s_idx]["world_tgt"])
        e1 = wrap_deg(rows[e_idx]["imu_yaw"] - rows[e_idx]["world_tgt"])

        tgt_drifts.append(abs(d_wt))
        imu_moves.append(abs(d_iy))
        if abs(d_sj) > 0.3 and abs(d_bj) > 0.3 and (d_sj * d_bj < 0):
            anti_moves.append((d_sj, d_bj, d_iy))

        print(f"\n[松手 #{k}] 静止时长 {still_s:.2f}s | 松手瞬间误差 e_world={e0:+.2f}° → 结束 {e1:+.2f}°")
        print(
            f"  全程总变化: Δworld_tgt={d_wt:+.3f}°, Δimu_yaw={d_iy:+.2f}°, "
            f"Δsm_j={d_sj:+.2f}°, Δbig_j={d_bj:+.2f}°"
        )
        print("  时间切片（相对松手瞬间 0.0s）:")
        for dt_s in (0.0, 0.2, 0.5, 1.0, 1.5, 2.0, 3.0):
            idx = s_idx + int(round(dt_s * hz))
            if idx > e_idx:
                break
            r = rows[idx]
            ew = wrap_deg(r["imu_yaw"] - r["world_tgt"])
            print(
                f"    +{dt_s:3.1f}s: e_world={ew:+6.2f}°  Δimu={iy[idx] - iy[s_idx]:+6.2f}°  "
                f"Δsm={sj[idx] - sj[s_idx]:+6.2f}° (sm={r['sm_j']:+6.2f}°,τ={r['sm_tau']:+5.2f})  "
                f"Δbig={bj[idx] - bj[s_idx]:+6.2f}° (τ={r['big_tau']:+5.2f})"
            )

    print("\n" + "=" * 78)
    print("诊断结论:")
    if max(tgt_drifts) > 0.2:
        print(f"  1) 松手后 world_tgt 仍在慢漂（最大 {max(tgt_drifts):.2f}°）→ 遥控器中位死区/零偏未滤净。")
    else:
        print(f"  1) 松手后 world_tgt 完全静止（最大仅 {max(tgt_drifts):.3f}°），排除遥控器零漂。")

    if max(imu_moves) > 0.5:
        print(
            f"  2) 松手后 imu_yaw 仍有 {max(imu_moves):.2f}° 移动 → 请看上方 +0.0s→+0.5s→+1.5s：\n"
            f"     - 若 +0.0s 时 e_world 较大且随后收敛到 0：是快速打杆后的正常跟随收尾/超调回正；\n"
            f"     - 若 e_world 已近 0 却在 +0.5s 后继续慢爬：是 ESO/摩擦爬行。"
        )
    if anti_moves:
        print(
            f"  3) 发现 {len(anti_moves)} 次松手后大小 yaw 反向互换角度（Δsm 与 Δbig 反号）：\n"
            f"     说明大 yaw 在松手后还在缓慢追完欠角或被小 yaw 力矩轻微带偏。"
        )
    print("=" * 78)


def main() -> None:
    ap = argparse.ArgumentParser(description="诊断遥控松手后云台小幅度移动原因")
    ap.add_argument("--dur", type=float, default=20.0, help="采集时长（秒，默认 20.0）")
    ap.add_argument("--sock", default="/tmp/dust.sock", help="控制 socket 路径")
    ap.add_argument("--log", default="/tmp/dust.log", help="日志文件路径")
    ap.add_argument("--analyze-only", type=int, default=None, metavar="LINE",
                    help="仅从指定行号起分析已有日志，不连接 socket")
    ap.add_argument("--dry-run", action="store_true", help="只打印将执行的命令")
    args = ap.parse_args()

    if args.dry_run:
        print(f"[dry-run] log={args.log}, sock={args.sock}, dur={args.dur}s")
        print("[dry-run] log on gimbal_yaw")
        print(f"[dry-run] sleep {args.dur}s")
        print("[dry-run] log off gimbal_yaw")
        return

    if args.analyze_only is not None:
        start_line = args.analyze_only
        print(f"离线分析 {args.log}（第 {start_line} 行起）…")
    else:
        start_line = line_count(args.log)
        print(
            f"开始采集 {args.dur:.0f}s（gimbal_yaw，日志第 {start_line} 行起）：\n"
            f"  请用遥控器打杆转动几次，每次打完完全松手静止 2~3 秒…"
        )
        try:
            send_cmds(args.sock, ["log on gimbal_yaw"])
            time.sleep(args.dur)
        finally:
            try:
                send_cmds(args.sock, ["log off gimbal_yaw"])
            except Exception:
                pass
        time.sleep(0.15)
        print("日志流已关")

    rows = parse_logs(args.log, start_line)
    analyze_stops(rows, args.dur)


if __name__ == "__main__":
    main()
