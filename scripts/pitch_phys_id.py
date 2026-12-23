#!/usr/bin/env python3
"""上 Pitch 物理惯量 b0_eff、力矩执行滞后与阻尼/重力残差诊断脚本（只读，不发控制指令）。

基于 1 kHz `gimbal_pitch_up` 日志（结合 gimbal.yaml 的重力/摩擦模型），验证：
  1) 净力矩 tau_net = torque - (gravity + fric) 与角加速度 d(gyro_y)/dt 的最佳物理滞后、
     相关性及实测等效 b0_eff (J_eff = 1 / b0_eff)，对比 yaml eso_b0 给出 ff_acc 补偿倍率
  2) torque -> tau_out 电机力矩回传滞后与线性斜率
  3) corr(e_deg, gyro_y) 与 target 挂在 now 前方的比例（检验位置前瞻对阻尼的抵消）
  4) ESO 扰动估计 z3 均值/标准差与静态重力残余力矩

用法：
  ./scripts/pitch_phys_id.py                     # 实时只读采集 10 s 并辨识
  ./scripts/pitch_phys_id.py --analyze-only      # 自动分析 /tmp/dust.log 最后一段 gimbal_pitch_up
  ./scripts/pitch_phys_id.py --analyze-only 100  # 从指定行号起离线分析
  ./scripts/pitch_phys_id.py --dry-run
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
from dataclasses import dataclass
from pathlib import Path

ANSI_RE = re.compile(r"\x1b\[[0-9;?]*[A-Za-z]")
PITCH_UP_RE = re.compile(
    r"\btarget=([-+0-9.]+)\s+now=([-+0-9.]+)\s+mpos=([-+0-9.]+)\s+"
    r"e_deg=([-+0-9.]+)\s+omega=([-+0-9.]+)\s+"
    r"gyro=([-+0-9.]+)/([-+0-9.]+)/([-+0-9.]+)\s+"
    r"z3=([-+0-9.]+)\s+torque=([-+0-9.]+)\s+tau_out=([-+0-9.]+)"
    r"(?:\s+st=\d+\s+dt=([-+0-9.]+))?"
)

DEG_TO_RAD = 0.017453292519943295


def line_count(path: str) -> int:
    p = Path(path)
    if not p.exists():
        return 0
    with p.open("rb") as f:
        return sum(1 for _ in f)


def load_up_pitch_cfg(yaml_path: str) -> dict[str, float]:
    cfg = {
        "eso_b0": 195.27,
        "gravity_cos": 0.76,
        "gravity_sin": 0.0,
        "fric_coulomb": 0.12,
        "fric_viscous": 0.13,
        "fric_smooth": 0.40,
        "ff_acc": 1.0,
    }
    p = Path(yaml_path)
    if not p.exists():
        return cfg
    in_up = False
    for raw in p.read_text(encoding="utf-8", errors="replace").splitlines():
        s = raw.strip()
        if not s or s.startswith("#"):
            continue
        if not raw.startswith(" ") and s.endswith(":"):
            in_up = (s == "up_pitch:")
            continue
        if not in_up:
            continue
        for k in list(cfg.keys()):
            m = re.match(rf"{k}:\s*([-+0-9.]+)", s)
            if m:
                cfg[k] = float(m.group(1))
    return cfg


@dataclass
class Row:
    target: float
    now: float
    e_deg: float
    gyro_y: float
    z3: float
    torque: float
    tau_out: float
    dt: float


class IpcSession:
    def __init__(self, sock_path: str, name: str = "pitch_phys_id") -> None:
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
            m = PITCH_UP_RE.search(ANSI_RE.sub("", raw))
            if m:
                dt = float(m.group(12)) if m.group(12) is not None else 0.001
                if not (0.0 < dt < 0.05):
                    dt = 0.001
                rows.append(
                    Row(
                        target=float(m.group(1)),
                        now=float(m.group(2)),
                        e_deg=float(m.group(4)),
                        gyro_y=float(m.group(7)),
                        z3=float(m.group(9)),
                        torque=float(m.group(10)),
                        tau_out=float(m.group(11)),
                        dt=dt,
                    )
                )
    return rows


def find_last_block_start(log_path: str) -> int:
    last_match = -1
    lines = Path(log_path).read_text(encoding="utf-8", errors="replace").splitlines()
    for i in range(len(lines) - 1, -1, -1):
        if PITCH_UP_RE.search(ANSI_RE.sub("", lines[i])):
            last_match = i
            break
    if last_match < 0:
        return 0
    start = last_match
    while start > 0 and PITCH_UP_RE.search(ANSI_RE.sub("", lines[start - 1])):
        start -= 1
    return start


def pearson_and_slope(x: list[float], y: list[float]) -> tuple[float, float]:
    n = len(x)
    if n < 10:
        return (0.0, 0.0)
    mx = statistics.fmean(x)
    my = statistics.fmean(y)
    sxx = sum((xi - mx) ** 2 for xi in x)
    syy = sum((yi - my) ** 2 for yi in y)
    sxy = sum((xi - mx) * (yi - my) for xi, yi in zip(x, y))
    if sxx <= 1e-12 or syy <= 1e-12:
        return (0.0, 0.0)
    return (sxy / math.sqrt(sxx * syy), sxy / sxx)


def best_lag_corr(x: list[float], y: list[float], dt_ms: float, max_lag: int = 35) -> tuple[int, float, float, float]:
    """寻找使 corr(x[t], y[t + lag]) 最大的整数 lag，返回 (lag_frames, lag_ms, corr, slope)。"""
    n = len(x)
    best_lag = 0
    best_r = -2.0
    best_slope = 0.0
    for lag in range(-5, max_lag + 1):
        i0 = max(0, -lag)
        i1 = min(n, n - lag)
        if i1 - i0 < 50:
            continue
        r, slope = pearson_and_slope(x[i0:i1], y[i0 + lag : i1 + lag])
        if r > best_r:
            best_r = r
            best_lag = lag
            best_slope = slope
    return (best_lag, best_lag * dt_ms, best_r, best_slope)


def smooth_moving_avg(vals: list[float], half_win: int = 3) -> list[float]:
    n = len(vals)
    out = [0.0] * n
    for i in range(n):
        lo = max(0, i - half_win)
        hi = min(n, i + half_win + 1)
        out[i] = sum(vals[lo:hi]) / (hi - lo)
    return out


def analyze(rows: list[Row], cfg: dict[str, float]) -> None:
    if len(rows) < 100:
        print(f"!! gimbal_pitch_up 样本不足（{len(rows)} 帧）", file=sys.stderr)
        return

    n = len(rows)
    mean_dt = statistics.fmean(r.dt for r in rows)
    dt_ms = mean_dt * 1000.0
    hz = 1.0 / mean_dt if mean_dt > 0 else 1000.0

    # 计算净力矩与平滑角加速度
    taus = [r.torque for r in rows]
    tau_outs = [r.tau_out for r in rows]
    gys = smooth_moving_avg([r.gyro_y for r in rows], half_win=2)
    alphas = [0.0] * n
    for i in range(2, n - 2):
        dt_span = sum(r.dt for r in rows[i - 1 : i + 3])
        if dt_span > 1e-4:
            alphas[i] = (gys[i + 2] - gys[i - 2]) / dt_span

    tau_nets: list[float] = []
    for r in rows:
        th = r.now * DEG_TO_RAD
        grav = cfg["gravity_cos"] * math.cos(th) + cfg["gravity_sin"] * math.sin(th)
        fric = (
            (cfg["fric_coulomb"] * math.tanh(r.gyro_y / cfg["fric_smooth"]) if cfg["fric_smooth"] > 0 else 0.0)
            + cfg["fric_viscous"] * r.gyro_y
        )
        tau_nets.append(r.torque - grav - fric)

    # 1) 物理滞后与 b0_eff（去掉首尾微分边界各 5 帧）
    lag_p, lag_p_ms, r_p, b0_eff = best_lag_corr(tau_nets[5:-5], alphas[5:-5], dt_ms, max_lag=35)
    lag_t, lag_t_ms, r_t, slope_t = best_lag_corr(taus, tau_outs, dt_ms, max_lag=35)

    j_eff = (1.0 / b0_eff) if b0_eff > 1.0 else 0.0
    eso_b0 = cfg["eso_b0"]
    ratio = (eso_b0 / b0_eff) if b0_eff > 1.0 else 0.0

    # 2) 阻尼抵消检查
    e_degs = [r.e_deg for r in rows]
    r_eg, _ = pearson_and_slope(e_degs, [r.gyro_y for r in rows])
    moving = [r for r in rows if abs(r.gyro_y) > 0.15]
    lead_pct = (
        sum(1 for r in moving if (r.target - r.now) * r.gyro_y > 0.0) * 100.0 / len(moving)
        if moving else 0.0
    )

    # 3) z3 静态残差
    z3s = [r.z3 for r in rows]
    z3_mean = statistics.fmean(z3s)
    z3_std = statistics.stdev(z3s)
    grav_res_nm = -z3_mean / eso_b0 if eso_b0 > 0 else 0.0

    print("\n" + "=" * 86)
    print(f"【一、力矩与物理惯量辨识】({n} 帧, ≈ {hz:.0f} Hz)")
    print(f"  torque 下发范围     : [{min(taus):+.2f}, {max(taus):+.2f}] N·m")
    print(f"  torque -> tau_out   : 滞后={lag_t_ms:+.1f} ms ({lag_t:+d} 帧), 相关性={r_t:.3f}, 斜率={slope_t:.3f}")
    print(f"  tau_net -> d(gy)/dt : 物理滞后={lag_p_ms:+.1f} ms ({lag_p:+d} 帧), 相关性={r_p:.3f}")
    print(f"  实测等效 b0_eff     : {b0_eff:.2f} rad/(s²·N·m)  (J_eff ≈ {j_eff:.5f} kg·m²)")
    print(f"  YAML eso_b0 对比    : 配置={eso_b0:.2f} (偏大 {ratio:.2f}x) -> 等效 ff_acc 建议 ≈ {ratio:.2f}")

    print("\n【二、位置前瞻阻尼抵消与 ESO 重力残差】")
    print(f"  corr(e_deg, gyro_y) : {r_eg:+.4f}  | 运动帧 target 挂在 now 前方占比 = {lead_pct:.1f}%")
    print(f"  ESO z3 统计         : {z3_mean:+.2f} ± {z3_std:.2f} rad/s² (静态重力残差 ≈ {grav_res_nm:+.3f} N·m)")
    print("=" * 86)


def main() -> int:
    ap = argparse.ArgumentParser(description="上 Pitch 物理惯量 b0_eff、滞后与阻尼残差辨识")
    ap.add_argument("--dur", type=float, default=10.0, help="实时采集时长（秒，默认 10.0）")
    ap.add_argument("--analyze-only", nargs="?", const=-1, type=int, metavar="LINE",
                    help="离线分析 /tmp/dust.log（不加行号则自动找最后一段 gimbal_pitch_up）")
    ap.add_argument("--sock", default="/tmp/dust.sock", help="IPC 套接字路径")
    ap.add_argument("--log", default="/tmp/dust.log", help="日志文件路径")
    ap.add_argument("--yaml", default="project/thread/gimbal/gimbal.yaml", help="YAML 配置路径")
    ap.add_argument("--dry-run", action="store_true", help="只预览配置")
    args = ap.parse_args()

    cfg = load_up_pitch_cfg(args.yaml)
    if args.dry_run:
        print(f"[dry-run] yaml={args.yaml} eso_b0={cfg['eso_b0']}, grav_cos={cfg['gravity_cos']}, log={args.log}")
        return 0

    if not os.path.isfile(args.log):
        print(f"!! 找不到日志 {args.log}", file=sys.stderr)
        return 1

    if args.analyze_only is not None:
        start_line = find_last_block_start(args.log) if args.analyze_only < 0 else args.analyze_only
        print(f"离线分析 {args.log}（第 {start_line + 1} 行起）…")
    else:
        start_line = line_count(args.log)
        ipc = IpcSession(args.sock, "pitch_phys_id")
        try:
            ipc.send("log on gimbal_pitch_up")
            print(f"正在只读采集 {args.dur:.1f}s（gimbal_pitch_up，不发任何控制指令）…")
            time.sleep(args.dur)
        finally:
            try:
                ipc.send("log off")
            except OSError:
                pass
            ipc.close()
        time.sleep(0.12)

    rows = parse_rows(args.log, start_line)
    analyze(rows, cfg)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
