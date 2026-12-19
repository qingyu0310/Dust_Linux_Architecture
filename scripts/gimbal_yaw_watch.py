#!/usr/bin/env python3
"""大小 yaw 30s 遥控与静止行为监测脚本（只读观测，不发控制指令）。

开启 `gimbal_yaw` 日志流采集 30 秒，用于排查：
  1) 遥控不动（world_tgt 静止）时，imu_yaw / sm_j / big_j 是否自发漂移或抖动
  2) 小 yaw 未超 ±40° 软限位时，big_j 是否跟随移动及 big_tau 大小

用法:
  ./scripts/gimbal_yaw_watch.py
  ./scripts/gimbal_yaw_watch.py --dur 30
  ./scripts/gimbal_yaw_watch.py --analyze-only 100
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


def send_cmds(sock_path: str, cmds: list[str], name: str = "yaw_watch") -> None:
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as s:
        s.settimeout(2.0)
        s.connect(sock_path)
        s.sendall(f"req {name}\n".encode())
        ack = s.recv(1024).decode(errors="replace").strip()
        if not ack.startswith("OK"):
            raise RuntimeError(f"IPC 准入被拒绝: {ack}")
        for cmd in cmds:
            s.sendall((cmd + "\n").encode())
            time.sleep(0.02)
        s.sendall(b"bye\n")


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


def summarize(rows: list[dict], dur_s: float) -> None:
    if len(rows) < 10:
        print(f"采样不足（{len(rows)} 帧）。")
        return

    n = len(rows)
    hz = n / dur_s if dur_s > 0 else 1000.0
    wt_u = unwrap_series([r["world_tgt"] for r in rows])
    iy_u = unwrap_series([r["imu_yaw"] for r in rows])
    bj_u = unwrap_series([r["big_j"] for r in rows])
    sj = [r["sm_j"] for r in rows]

    # 按约 1 秒分桶打印时间线
    bucket = max(1, int(round(n / max(1.0, dur_s))))
    print(f"\n共采集 {n} 帧（约 {hz:.0f} Hz），每秒汇总：")
    print(
        f"{'时间':>5}  {'world_tgt':>9}  {'imu_yaw':>8}  {'e_world':>7}  "
        f"{'sm_j':>7}  {'sm_tau':>7}  {'big_j':>8}  {'Δbig_j':>7}  {'big_tau':>7}"
    )
    big_base = bj_u[0]
    prev_bj = bj_u[0]
    for b_idx, start in enumerate(range(0, n, bucket)):
        end = min(n, start + bucket)
        mid = (start + end - 1) // 2
        r = rows[mid]
        e_w = wrap_deg(r["imu_yaw"] - r["world_tgt"])
        dbj = bj_u[end - 1] - prev_bj
        prev_bj = bj_u[end - 1]
        t_s = (end / n) * dur_s
        print(
            f"{t_s:4.1f}s  {r['world_tgt']:+9.2f}  {r['imu_yaw']:+8.2f}  {e_w:+7.2f}  "
            f"{r['sm_j']:+7.2f}  {r['sm_tau']:+7.2f}  {bj_u[mid]:+8.2f}  {dbj:+7.2f}  {r['big_tau']:+7.2f}"
        )

    # 1) 静止段分析：相邻 0.2s 窗口内 |Δworld_tgt| < 0.05°
    win = max(1, n // 150)  # ~0.2s
    still_indices = []
    for i in range(win, n):
        if abs(wt_u[i] - wt_u[i - win]) < 0.05:
            still_indices.append(i)

    print("\n" + "=" * 78)
    print("1) 静止时段分析（world_tgt 不变）:")
    if len(still_indices) >= 20:
        s_ew = [wrap_deg(rows[i]["imu_yaw"] - rows[i]["world_tgt"]) for i in still_indices]
        s_sj = [sj[i] for i in still_indices]
        s_bj = [bj_u[i] for i in still_indices]
        s_st = [rows[i]["sm_tau"] for i in still_indices]
        s_bt = [rows[i]["big_tau"] for i in still_indices]
        # 找最长连续静止段看漂移量
        best_run = []
        cur_run = [still_indices[0]]
        for idx in still_indices[1:]:
            if idx == cur_run[-1] + 1:
                cur_run.append(idx)
            else:
                if len(cur_run) > len(best_run):
                    best_run = cur_run
                cur_run = [idx]
        if len(cur_run) > len(best_run):
            best_run = cur_run
        run_sec = len(best_run) / hz
        print(f"   静止采样: {len(still_indices)} 帧（最长连续静止 {run_sec:.2f} s）")
        if len(best_run) >= 2:
            print(
                f"   最长连续静止段变化: Δimu_yaw={iy_u[best_run[-1]] - iy_u[best_run[0]]:+.2f}°, "
                f"Δsm_j={sj[best_run[-1]] - sj[best_run[0]]:+.2f}°, "
                f"Δbig_j={bj_u[best_run[-1]] - bj_u[best_run[0]]:+.2f}°"
            )
        print(f"   e_world std={statistics.stdev(s_ew):.3f}°, sm_j pp={max(s_sj) - min(s_sj):.2f}°, big_j pp={max(s_bj) - min(s_bj):.2f}°")
        print(f"   sm_tau=[{min(s_st):+.2f}, {max(s_st):+.2f}] N·m | big_tau=[{min(s_bt):+.2f}, {max(s_bt):+.2f}] N·m")
    else:
        print("   几乎全程在遥控移动，静止样本不足。")

    # 2) 小 yaw 未超限（|sm_j| < 38°）时的大 yaw 行为
    in_soft = [i for i in range(n) if abs(sj[i]) < 38.0]
    print("\n2) 小 yaw 未超软限位（|sm_j| < 38°）期间的大 yaw 行为:")
    if len(in_soft) >= 10:
        b_in = [bj_u[i] for i in in_soft]
        bw_in = [rows[i]["big_w"] for i in in_soft]
        bt_in = [rows[i]["big_tau"] for i in in_soft]
        # 计算连续在 |sm_j|<38° 段内的最大 big_j 漂移
        max_seg_move = 0.0
        seg_start = in_soft[0]
        prev_i = in_soft[0]
        seg_min = seg_max = bj_u[in_soft[0]]
        for idx in in_soft[1:]:
            if idx == prev_i + 1:
                seg_min = min(seg_min, bj_u[idx])
                seg_max = max(seg_max, bj_u[idx])
                max_seg_move = max(max_seg_move, seg_max - seg_min)
            else:
                seg_min = seg_max = bj_u[idx]
            prev_i = idx
        print(f"   未超限帧数: {len(in_soft)}/{n} | 单段连续未超限内 big_j 最大位移: {max_seg_move:.2f}°")
        print(f"   big_w 范围: [{min(bw_in):+.2f}, {max(bw_in):+.2f}] rad/s | big_tau 范围: [{min(bt_in):+.2f}, {max(bt_in):+.2f}] N·m")
    else:
        print("   采样内小 yaw 大多处于 >=38° 区间。")
    print("=" * 78)


def main() -> None:
    ap = argparse.ArgumentParser(description="大小 yaw 30s 静止与遥控协同监测")
    ap.add_argument("--dur", type=float, default=30.0, help="采集时长（秒，默认 30.0）")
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
        print(f"开始采集 {args.dur:.0f}s（gimbal_yaw，日志第 {start_line} 行起），可先静止几秒再用遥控器操控…")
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
    summarize(rows, args.dur)


if __name__ == "__main__":
    main()
