#!/usr/bin/env python3
"""发弹延迟只读监测脚本（不发任何控制命令，只读 1 kHz ecat_friction 日志，持续运行至 Ctrl-C）。

自动识别每一次供弹窗口（拨弹盘从静止启动 -> 停转）：
  t0 = 拨弹盘开始动作时刻（|wf| >= 1.0 rad/s 或 |cf| >= 0.5 A）
  1) 首发出弹延迟：t0 -> 摩擦轮检测到第 1 发掉速（若整轮无掉速则标为空弹）
  2) 本轮出弹数、连发间隔、掉速幅度、摩擦轮恢复耗时
  3) 本轮堵转与自动退弹次数、拨弹盘峰值电流

用法：
  ./scripts/shoot_latency_check.py
  ./scripts/shoot_latency_check.py --tgt-omega 500 --drop-pct 3.0
"""

from __future__ import annotations

import argparse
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
    def __init__(self, sock_path: str, name: str = "shoot_lat_ro") -> None:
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


def main() -> int:
    ap = argparse.ArgumentParser(description="发弹延迟只读监测（不操控任何电机，持续至 Ctrl-C）")
    ap.add_argument("--tgt-omega", type=float, default=500.0, help="摩擦轮参考角速度 (rad/s)，默认 500.0 (15m/s)")
    ap.add_argument("--drop-pct", type=float, default=3.0, help="出弹掉速判定阈值 (%%)，默认 3.0%%")
    ap.add_argument("--jam-cur", type=float, default=2.0, help="堵转电流判定阈值 (A)，默认 2.0")
    ap.add_argument("--jam-ms", type=int, default=150, help="堵转持续判定时间 (ms)，默认 150")
    ap.add_argument("--idle-ms", type=int, default=300, help="拨弹盘连续静止多少 ms 结束一轮统计，默认 300")
    ap.add_argument("-p", "--sock", default="/tmp/dust.sock", help="IPC 套接字路径")
    ap.add_argument("-l", "--log", default="/tmp/dust.log", help="日志文件路径")
    args = ap.parse_args()

    drop_thresh = max(10.0, args.tgt_omega * (args.drop_pct / 100.0))
    recover_band = max(8.0, args.tgt_omega * 0.02)

    stop_flag = False

    def on_sig(_sig, _frame) -> None:
        nonlocal stop_flag
        stop_flag = True

    signal.signal(signal.SIGINT, on_sig)
    signal.signal(signal.SIGTERM, on_sig)

    log_path = Path(args.log)
    if not log_path.exists():
        raise RuntimeError(f"日志文件不存在: {args.log}")

    ipc = IpcSession(args.sock, "shoot_lat_ro")

    # 供弹轮次状态
    in_burst = False
    burst_idx = 0
    burst_t0_ms = 0.0
    idle_cnt = 0
    total_frames = 0

    burst_shots: list[dict[str, float]] = []
    burst_jams = 0
    burst_unjams = 0
    burst_max_cf = 0.0

    # 摩擦轮掉速恢复检测
    in_drop = False
    drop_t_ms = 0.0
    min_w_both = args.tgt_omega
    ok_cnt = 0

    # 堵转 / 退弹状态（带去抖，避免把瞬时撞弹反弹计入）
    in_jam = False
    jam_cnt = 0
    in_unjam = False
    unjam_cnt = 0

    rounds: list[dict[str, object]] = []

    def finish_burst(end_ms: float) -> None:
        nonlocal in_burst
        in_burst = False
        dur_ms = end_ms - burst_t0_ms
        if dur_ms < 40.0 and not burst_shots and burst_jams == 0:
            return
        first_lat = (burst_shots[0]["t_ms"] - burst_t0_ms) if burst_shots else None
        intervals = [
            burst_shots[i]["t_ms"] - burst_shots[i - 1]["t_ms"]
            for i in range(1, len(burst_shots))
        ]
        avg_int = (sum(intervals) / len(intervals)) if intervals else None
        avg_drop = (sum(s["drop_pct"] for s in burst_shots) / len(burst_shots)) if burst_shots else 0.0
        avg_rec = (sum(s["rec_ms"] for s in burst_shots) / len(burst_shots)) if burst_shots else 0.0
        tag = "堵转" if burst_jams > 0 or burst_unjams > 0 else ("空弹" if not burst_shots else ("单/少弹" if len(burst_shots) <= 3 else "多弹连发"))
        rec = {
            "idx": burst_idx,
            "tag": tag,
            "dur_ms": dur_ms,
            "first_lat_ms": first_lat,
            "shots": len(burst_shots),
            "intervals": intervals,
            "avg_int_ms": avg_int,
            "avg_drop_pct": avg_drop,
            "avg_rec_ms": avg_rec,
            "jams": burst_jams,
            "unjams": burst_unjams,
            "max_cf": burst_max_cf,
        }
        rounds.append(rec)
        f_str = f"{first_lat:.0f} ms" if first_lat is not None else "无出弹"
        i_str = f"{avg_int:.1f} ms" if avg_int is not None else "-"
        print(
            f"  [轮次 #{burst_idx} | {tag}] 持续 {dur_ms:.0f} ms | 首发出弹延迟={f_str} | "
            f"出弹={len(burst_shots)}发 (间隔 {i_str}) | 堵转/退弹={burst_jams}/{burst_unjams} | 峰值电流={burst_max_cf:.2f} A"
        )

    try:
        ipc.send("log on ecat_friction")
        time.sleep(0.05)
        f = log_path.open("r", errors="replace")
        f.seek(0, 2)

        print("开始只读监测发弹延迟（不发送任何控制指令，按 Ctrl-C 结束并汇总）…\n")

        while not stop_flag:
            chunk = f.read()
            if not chunk:
                time.sleep(0.01)
                continue

            for raw in chunk.splitlines():
                m = LINE_RE.search(ANSI_RE.sub("", raw))
                if not m:
                    continue
                t_ms = total_frames * 1.0
                total_frames += 1

                w0 = abs(float(m.group(4)))
                w1 = abs(float(m.group(5)))
                wf = float(m.group(6))
                cf = float(m.group(9))

                active = (abs(wf) >= 1.0) or (abs(cf) >= 0.5)
                if not in_burst:
                    if active:
                        in_burst = True
                        burst_idx += 1
                        burst_t0_ms = t_ms
                        idle_cnt = 0
                        burst_shots = []
                        burst_jams = 0
                        burst_unjams = 0
                        burst_max_cf = abs(cf)
                        in_drop = False
                        in_jam = False
                        jam_cnt = 0
                        in_unjam = False
                        unjam_cnt = 0
                        print(f">>> [轮次 #{burst_idx} 开始 @ {t_ms/1000.0:6.2f}s] 拨弹盘启动 (wf={wf:+.2f}, cf={cf:+.2f})")
                    continue

                if abs(cf) > burst_max_cf:
                    burst_max_cf = abs(cf)

                if abs(wf) < 0.5 and abs(cf) < 0.3:
                    idle_cnt += 1
                else:
                    idle_cnt = 0

                # 摩擦轮出弹掉速检测（需摩擦轮处于目标转速附近）
                w_min = min(w0, w1)
                if not in_drop:
                    if w0 > 0.7 * args.tgt_omega and w1 > 0.7 * args.tgt_omega and w_min < args.tgt_omega - drop_thresh:
                        in_drop = True
                        drop_t_ms = t_ms
                        min_w_both = w_min
                        ok_cnt = 0
                else:
                    if w_min < min_w_both:
                        min_w_both = w_min
                    if abs(w0 - args.tgt_omega) <= recover_band and abs(w1 - args.tgt_omega) <= recover_band:
                        ok_cnt += 1
                        if ok_cnt >= 10:
                            burst_shots.append({
                                "t_ms": drop_t_ms,
                                "drop_pct": (args.tgt_omega - min_w_both) / args.tgt_omega * 100.0,
                                "rec_ms": max(1.0, t_ms - drop_t_ms - 10.0),
                            })
                            in_drop = False
                    else:
                        ok_cnt = 0

                # 堵转 / 退弹检测（与上位机 feeder 150ms 去抖一致）
                jam_clear_cur = 0.7 * args.jam_cur
                if abs(wf) < 1.2 and abs(cf) >= args.jam_cur:
                    jam_cnt += 1
                    if jam_cnt >= args.jam_ms and not in_jam:
                        in_jam = True
                        burst_jams += 1
                else:
                    jam_cnt = 0
                    if abs(wf) >= 2.0 or abs(cf) < jam_clear_cur:
                        in_jam = False

                if wf <= -0.5:
                    unjam_cnt += 1
                    if unjam_cnt >= 15 and not in_unjam:
                        in_unjam = True
                        burst_unjams += 1
                else:
                    unjam_cnt = 0
                    if wf >= 0.0:
                        in_unjam = False

                if idle_cnt >= args.idle_ms:
                    finish_burst(t_ms - args.idle_ms)

        if in_burst:
            finish_burst(total_frames * 1.0)

    finally:
        try:
            ipc.send("log off ecat_friction")
        except OSError:
            pass
        ipc.close()

    print("\n" + "=" * 96)
    print(f"【发弹延迟只读监测汇总】共采集 {total_frames} 帧 ({total_frames * 0.001:.2f} s) | 捕获 {len(rounds)} 轮供弹")
    if rounds:
        print(f"{'轮次':<5} {'自动归类':<8} {'首发出弹':>10} {'出弹数':>6} {'连发间隔':>10} {'掉速':>7} {'恢复':>8} {'堵转/退弹':>9} {'峰值电流':>8}")
        for r in rounds:
            f_str = f"{r['first_lat_ms']:.0f}ms" if r["first_lat_ms"] is not None else "空弹(无)"
            i_str = f"{r['avg_int_ms']:.1f}ms" if r["avg_int_ms"] is not None else "-"
            ju = f"{r['jams']}/{r['unjams']}"
            print(
                f"#{r['idx']:<4} {r['tag']:<8} {f_str:>10} {r['shots']:>6d} {i_str:>10} "
                f"{r['avg_drop_pct']:>6.1f}% {r['avg_rec_ms']:>7.1f}ms {ju:>9} {r['max_cf']:>7.2f}A"
            )

        valid_lat = sorted(r["first_lat_ms"] for r in rounds if r["first_lat_ms"] is not None)
        empty_cnt = sum(1 for r in rounds if r["first_lat_ms"] is None)
        all_ints = [dt for r in rounds for dt in r["intervals"]]
        fast_ints = sorted(dt for dt in all_ints if dt < 200.0)
        gap_ints = sorted(dt for dt in all_ints if dt >= 200.0)
        total_shots = sum(r["shots"] for r in rounds)
        print("-" * 96)
        if valid_lat:
            mid = len(valid_lat) // 2
            med = valid_lat[mid] if len(valid_lat) % 2 == 1 else 0.5 * (valid_lat[mid - 1] + valid_lat[mid])
            avg_lat = sum(valid_lat) / len(valid_lat)
            int_str = f"{sum(all_ints) / len(all_ints):.1f} ms" if all_ints else "-"
            print(
                f"有效轮次: {len(valid_lat)} (空弹/无出弹 {empty_cnt} 轮已排除) | 总出弹: {total_shots} 发 | "
                f"首发出弹延迟: 均值={avg_lat:.1f} ms 中位={med:.1f} ms 范围=[{valid_lat[0]:.0f}, {valid_lat[-1]:.0f}] ms | "
                f"总平均间隔: {int_str}"
            )
            if fast_ints:
                f_mid = len(fast_ints) // 2
                f_med = fast_ints[f_mid] if len(fast_ints) % 2 == 1 else 0.5 * (fast_ints[f_mid - 1] + fast_ints[f_mid])
                print(
                    f"正常连发间隔 (<200ms): {len(fast_ints)} 次 | 均值={sum(fast_ints) / len(fast_ints):.1f} ms "
                    f"中位={f_med:.1f} ms 最小={fast_ints[0]:.0f} ms"
                )
            if gap_ints:
                print(
                    f"卡弹/空槽间隔 (>=200ms): {len(gap_ints)} 次 | 均值={sum(gap_ints) / len(gap_ints):.1f} ms "
                    f"最大={gap_ints[-1]:.0f} ms"
                )
        else:
            print(f"有效轮次: 0 (空弹/无出弹 {empty_cnt} 轮已排除) | 未检测到有效出弹。")
    else:
        print("  未捕获到拨弹盘动作。")
    print("=" * 96)
    return 0


if __name__ == "__main__":
    sys.exit(main())
