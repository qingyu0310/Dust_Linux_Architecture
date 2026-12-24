#!/usr/bin/env python3
"""底盘自转下大 Yaw 顺/逆向速度差异与转速-力矩曲线拟合脚本（只读，不发控制指令）。

开启 `gimbal_yaw` 1 kHz 日志流（建议在底盘小陀螺自转时，分别顺/逆自转方向各拨动云台几秒），
自动完成：
  1) 顺/逆方向对比：统计 world_omega > 0 与 < 0 时的实际角速度、跟踪误差、big_tau / sm_tau
  2) 净阻力矩剥离：tau_drag = big_tau - J_big * d(big_w)/dt - ff_react * sm_tau
  3) 转速-力矩分桶表与线性拟合：tau_drag(ω) = fc·sgn(ω) + bv·ω（分正向/负向/全段），
     给出 R² 及判断应直接补粘性前馈还是分段拟合曲线。

用法：
  ./scripts/gimbal_spin_drag_fit.py                 # 默认只读采集 15.0 s
  ./scripts/gimbal_spin_drag_fit.py --dur 20.0
  ./scripts/gimbal_spin_drag_fit.py --analyze-only  # 离线分析 /tmp/dust.log 最后一段 gimbal_yaw
  ./scripts/gimbal_spin_drag_fit.py --dry-run
"""

from __future__ import annotations

import argparse
import math
import os
import re
import socket
import statistics
import sys
import time
from collections import defaultdict
from dataclasses import dataclass
from pathlib import Path

ANSI_RE = re.compile(r"\x1b\[[0-9;?]*[A-Za-z]")
YAW_RE = re.compile(
    r"\bworld_tgt=([-+0-9.]+)\s+imu_yaw=([-+0-9.]+)\s+"
    r"big_j=([-+0-9.]+)\s+big_w=([-+0-9.]+)\s+big_tau=([-+0-9.]+)\s+"
    r"sm_j=([-+0-9.]+)\s+sm_w=([-+0-9.]+)\s+sm_tau=([-+0-9.]+)"
    r"(?:\s+dt=([-+0-9.]+))?"
)

DEG_TO_RAD = 0.017453292519943295
RAD_TO_DEG = 57.29577951308232


def wrap_deg(deg: float) -> float:
    return (deg + 180.0) % 360.0 - 180.0


def unwrap_deg(vals: list[float]) -> list[float]:
    if not vals:
        return []
    out = [vals[0]]
    for v in vals[1:]:
        out.append(out[-1] + wrap_deg(v - out[-1]))
    return out


def line_count(path: str) -> int:
    p = Path(path)
    if not p.exists():
        return 0
    with p.open("rb") as f:
        return sum(1 for _ in f)


def load_big_yaw_cfg(yaml_path: str) -> tuple[float, float]:
    eso_b0, ff_react = 8.705, 0.85
    p = Path(yaml_path)
    if not p.exists():
        return (eso_b0, ff_react)
    in_big = False
    for raw in p.read_text(encoding="utf-8", errors="replace").splitlines():
        s = raw.strip()
        if not s or s.startswith("#"):
            continue
        if not raw.startswith(" ") and s.endswith(":"):
            in_big = (s == "big_yaw:")
            continue
        if not in_big:
            continue
        m1 = re.match(r"eso_b0:\s*([-+0-9.]+)", s)
        if m1:
            eso_b0 = float(m1.group(1))
        m2 = re.match(r"ff_react:\s*([-+0-9.]+)", s)
        if m2:
            ff_react = float(m2.group(1))
    return (eso_b0, ff_react)


@dataclass
class Row:
    world_tgt: float
    imu_yaw: float
    big_w: float
    big_tau: float
    sm_w: float
    sm_tau: float
    dt: float


class IpcSession:
    def __init__(self, sock_path: str, name: str = "spin_drag_fit") -> None:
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
        try:
            self.sock.close()
        except OSError:
            pass


def parse_rows(log_path: str, start_line: int) -> list[Row]:
    rows: list[Row] = []
    with Path(log_path).open("r", encoding="utf-8", errors="replace") as f:
        for idx, raw in enumerate(f, 1):
            if idx <= start_line:
                continue
            m = YAW_RE.search(ANSI_RE.sub("", raw))
            if m:
                dt = float(m.group(10)) if m.group(10) is not None else 0.001
                if not (0.0 < dt < 0.05):
                    dt = 0.001
                rows.append(
                    Row(
                        world_tgt=float(m.group(1)),
                        imu_yaw=float(m.group(2)),
                        big_w=float(m.group(4)),
                        big_tau=float(m.group(5)),
                        sm_w=float(m.group(7)),
                        sm_tau=float(m.group(8)),
                        dt=dt,
                    )
                )
    return rows


def find_last_block_start(log_path: str) -> int:
    lines = Path(log_path).read_text(encoding="utf-8", errors="replace").splitlines()
    last = -1
    for i in range(len(lines) - 1, -1, -1):
        if YAW_RE.search(ANSI_RE.sub("", lines[i])):
            last = i
            break
    if last < 0:
        return 0
    s = last
    while s > 0 and YAW_RE.search(ANSI_RE.sub("", lines[s - 1])):
        s -= 1
    return s


def linfit(x: list[float], y: list[float]) -> tuple[float, float, float]:
    """普通最小二乘 y = b*x + a，返回 (b, a, R^2)。"""
    n = len(x)
    if n < 10:
        return (0.0, 0.0, 0.0)
    mx = statistics.fmean(x)
    my = statistics.fmean(y)
    sxx = sum((xi - mx) ** 2 for xi in x)
    syy = sum((yi - my) ** 2 for yi in y)
    sxy = sum((xi - mx) * (yi - my) for xi, yi in zip(x, y))
    if sxx <= 1e-12:
        return (0.0, my, 0.0)
    b = sxy / sxx
    a = my - b * mx
    r2 = (sxy * sxy) / (sxx * syy) if syy > 1e-12 else 0.0
    return (b, a, r2)


def analyze(rows: list[Row], eso_b0: float, ff_react: float) -> None:
    if len(rows) < 100:
        print(f"!! 样本不足（{len(rows)} 帧）", file=sys.stderr)
        return

    n = len(rows)
    j_big = 1.0 / eso_b0 if eso_b0 > 0 else 0.115

    # 平滑 imu_yaw 与 big_w 求导
    yaws_rad = [y * DEG_TO_RAD for y in unwrap_deg([r.imu_yaw for r in rows])]
    yaws_s = [sum(yaws_rad[max(0, i - 2) : min(n, i + 3)]) / (min(n, i + 3) - max(0, i - 2)) for i in range(n)]
    world_w = [0.0] * n
    big_w_s = [sum(rows[k].big_w for k in range(max(0, i - 2), min(n, i + 3))) / (min(n, i + 3) - max(0, i - 2)) for i in range(n)]
    big_alpha = [0.0] * n

    for i in range(2, n - 2):
        dt_span = sum(rows[k].dt for k in range(i - 1, i + 3))
        if dt_span > 1e-4:
            world_w[i] = (yaws_s[i + 2] - yaws_s[i - 2]) / dt_span
            big_alpha[i] = (big_w_s[i + 2] - big_w_s[i - 2]) / dt_span

    # 1) 顺/逆方向对比（按 world_w 方向）
    pos_idx = [i for i in range(3, n - 3) if world_w[i] > 0.30]
    neg_idx = [i for i in range(3, n - 3) if world_w[i] < -0.30]
    ch_wz = [world_w[i] - rows[i].big_w - rows[i].sm_w for i in range(3, n - 3)]

    print("\n" + "=" * 86)
    print(f"【一、底盘自转与云台顺/逆向对比】({n} 帧, 估算底盘 wz 均值={statistics.fmean(ch_wz):+.2f} rad/s, 范围=[{min(ch_wz):+.2f}, {max(ch_wz):+.2f}])")
    for name, idxs in (("正向转动 (world_w > +0.3)", pos_idx), ("反向转动 (world_w < -0.3)", neg_idx)):
        if len(idxs) < 10:
            print(f"  {name}: 样本不足 ({len(idxs)} 帧)")
            continue
        ww = [abs(world_w[i]) * RAD_TO_DEG for i in idxs]
        err = [abs(wrap_deg(rows[i].imu_yaw - rows[i].world_tgt)) for i in idxs]
        bw = [rows[i].big_w for i in idxs]
        bt = [rows[i].big_tau for i in idxs]
        st = [rows[i].sm_tau for i in idxs]
        print(
            f"  {name} ({len(idxs):4d}帧): |world_w|均值={statistics.fmean(ww):5.1f}°/s (峰{max(ww):5.1f}) | "
            f"|误差|均值={statistics.fmean(err):.2f}° (峰{max(err):.2f}°)"
        )
        print(
            f"      big_w均值={statistics.fmean(bw):+.2f} rad/s, big_tau均值={statistics.fmean(bt):+.2f} N·m | "
            f"sm_tau均值={statistics.fmean(st):+.2f} N·m"
        )

    # 2) 大 yaw 净阻力矩剥离与转速-力矩拟合
    bws: list[float] = []
    drags: list[float] = []
    buckets: dict[int, list[float]] = defaultdict(list)

    for i in range(4, n - 4):
        bw = rows[i].big_w
        if abs(bw) < 0.20:
            continue
        # big_tau ≈ J_big * big_alpha + tau_drag + ff_react * sm_tau (反作用前馈抵消)
        tau_drag = rows[i].big_tau - j_big * big_alpha[i] - ff_react * rows[i].sm_tau
        bws.append(bw)
        drags.append(tau_drag)
        b_idx = int(math.floor(bw + 0.5))
        buckets[b_idx].append(tau_drag)

    print("\n【二、大 Yaw 转速-阻力矩曲线 (已扣惯量与小 yaw 反作用)】")
    if len(bws) < 20:
        print("  !! 大 yaw 运动样本不足 (|big_w| >= 0.2 rad/s 少于 20 帧)，请开启底盘自转后重试。")
        print("=" * 86)
        return

    print(f"  {'big_w区间(rad/s)':>16}  {'帧数':>6}  {'tau_drag均值(N·m)':>17}  {'std(N·m)':>9}")
    for b_idx in sorted(buckets.keys()):
        vals = buckets[b_idx]
        if len(vals) < 10:
            continue
        sd = statistics.stdev(vals) if len(vals) >= 2 else 0.0
        print(f"  [{b_idx - 0.5:+5.1f}, {b_idx + 0.5:+5.1f})   {len(vals):6d}  {statistics.fmean(vals):+17.3f}  {sd:9.3f}")

    pos_w = [w for w in bws if w > 0.3]
    pos_d = [d for w, d in zip(bws, drags) if w > 0.3]
    neg_w = [w for w in bws if w < -0.3]
    neg_d = [d for w, d in zip(bws, drags) if w < -0.3]

    bv_p, fc_p, r2_p = linfit(pos_w, pos_d)
    bv_n, fc_n, r2_n = linfit(neg_w, neg_d)

    print("\n【三、曲线拟合与选型建议】")
    if len(pos_w) >= 15:
        print(f"  正转 (big_w > +0.3, {len(pos_w)}帧): tau_drag ≈ {fc_p:+.3f} + {bv_p:+.3f} · ω  (R²={r2_p:.3f})")
    if len(neg_w) >= 15:
        print(f"  反转 (big_w < -0.3, {len(neg_w)}帧): tau_drag ≈ {fc_n:+.3f} + {bv_n:+.3f} · ω  (R²={r2_n:.3f})")

    if len(pos_w) >= 15 and len(neg_w) >= 15:
        asym = abs(bv_p - bv_n) / max(0.05, 0.5 * (abs(bv_p) + abs(bv_n)))
        if max(r2_p, r2_n) > 0.65 and asym < 0.25:
            bv_avg = 0.5 * (bv_p + bv_n)
            fc_avg = 0.5 * (abs(fc_p) + abs(fc_n))
            print(f"  >> 建议：正反方向粘性阻尼对称线性 (R²>{0.65}, 差异<{asym*100:.0f}%)，")
            print(f"           直接在 BigYaw 加粘性前馈 fric_viscous ≈ {bv_avg:.3f} N·m/(rad/s)、fric_coulomb ≈ {fc_avg:.2f} 即可。")
        else:
            print("  >> 建议：正反向阻尼存在明显不对称或非线性，建议直接用上方分桶表拟合分段/非对称前馈曲线。")
    print("=" * 86)


def main() -> int:
    ap = argparse.ArgumentParser(description="底盘自转大 Yaw 顺/逆向阻力矩曲线拟合")
    ap.add_argument("--dur", type=float, default=15.0, help="采集时长（秒，默认 15.0）")
    ap.add_argument("--analyze-only", nargs="?", const=-1, type=int, metavar="LINE",
                    help="离线分析 /tmp/dust.log（不加行号则自动找最后一段 gimbal_yaw）")
    ap.add_argument("--sock", default="/tmp/dust.sock", help="IPC 套接字路径")
    ap.add_argument("--log", default="/tmp/dust.log", help="日志文件路径")
    ap.add_argument("--yaml", default="project/thread/gimbal/gimbal.yaml", help="YAML 路径")
    ap.add_argument("--dry-run", action="store_true", help="只预览配置")
    args = ap.parse_args()

    eso_b0, ff_react = load_big_yaw_cfg(args.yaml)
    if args.dry_run:
        print(f"[dry-run] yaml={args.yaml} (eso_b0={eso_b0}, ff_react={ff_react}), dur={args.dur:.1f}s")
        return 0

    if not os.path.isfile(args.log):
        print(f"!! 找不到日志 {args.log}", file=sys.stderr)
        return 1

    if args.analyze_only is not None:
        start_line = find_last_block_start(args.log) if args.analyze_only < 0 else args.analyze_only
        print(f"离线分析 {args.log}（第 {start_line + 1} 行起）…")
    else:
        start_line = line_count(args.log)
        ipc = IpcSession(args.sock, "spin_drag_fit")
        try:
            ipc.send("log on gimbal_yaw")
            print(f"正在只读采集 {args.dur:.1f}s（请开启底盘自转并顺/逆向拨动云台）…")
            time.sleep(args.dur)
        finally:
            try:
                ipc.send("log off")
            except OSError:
                pass
            ipc.close()
        time.sleep(0.12)

    rows = parse_rows(args.log, start_line)
    analyze(rows, eso_b0, ff_react)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
