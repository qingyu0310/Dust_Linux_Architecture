#!/usr/bin/env python3
"""上 Pitch 视觉速度/加速度前馈在线自动寻优脚本（基于 gimbal_up_ff_vel / gimbal_up_ff_acc）。

在视觉自瞄运动追踪过程中，自动通过 /tmp/dust.sock 切换前馈参数组合，
采集 `gimbal_pitch_up` 日志并量化：
  - 跟踪误差 RMS / p95 / 最大|误差|
  - 动态响应滞后 (ms)
  - 1.8~6.0 Hz 过冲振荡幅值 (osc_amp) 与力矩翻转率
采用两阶段寻优（先扫 ff_vel，再固定最优 ff_vel 扫 ff_acc，或 --mode grid 全网格），
自动应用综合得分最优的组合，并可选写回 project/thread/gimbal/gimbal.yaml。

用法：
  ./scripts/pitch_ff_autotune.py                  # 两阶段自动寻优并应用最优值
  ./scripts/pitch_ff_autotune.py --save           # 寻优后同时写入 gimbal.yaml
  ./scripts/pitch_ff_autotune.py --dwell 5.0
  ./scripts/pitch_ff_autotune.py --dry-run
"""

from __future__ import annotations

import argparse
import cmath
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


def line_count(path: str) -> int:
    p = Path(path)
    if not p.exists():
        return 0
    with p.open("rb") as f:
        return sum(1 for _ in f)


def percentile(sorted_vals: list[float], p: float) -> float:
    if not sorted_vals:
        return 0.0
    idx = (len(sorted_vals) - 1) * p
    lo = int(math.floor(idx))
    hi = min(lo + 1, len(sorted_vals) - 1)
    frac = idx - lo
    return sorted_vals[lo] * (1.0 - frac) + sorted_vals[hi] * frac


def load_up_ff_from_yaml(yaml_path: str) -> tuple[float, float]:
    ff_vel, ff_acc = 0.68, 0.85
    p = Path(yaml_path)
    if not p.exists():
        return (ff_vel, ff_acc)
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
        mv = re.match(r"ff_vel:\s*([-+0-9.]+)", s)
        if mv:
            ff_vel = float(mv.group(1))
        ma = re.match(r"ff_acc:\s*([-+0-9.]+)", s)
        if ma:
            ff_acc = float(ma.group(1))
    return (ff_vel, ff_acc)


def save_up_ff_to_yaml(yaml_path: str, ff_vel: float, ff_acc: float) -> None:
    p = Path(yaml_path)
    lines = p.read_text(encoding="utf-8", errors="replace").splitlines(keepends=True)
    out: list[str] = []
    in_up = False
    for raw in lines:
        s = raw.strip()
        if not raw.startswith(" ") and s.endswith(":"):
            in_up = (s == "up_pitch:")
        if in_up:
            if re.match(r"^\s*ff_vel:", raw):
                raw = f"  ff_vel: {ff_vel:.2f}\n"
            elif re.match(r"^\s*ff_acc:", raw):
                raw = f"  ff_acc: {ff_acc:.2f}\n"
        out.append(raw)
    p.write_text("".join(out), encoding="utf-8")


@dataclass
class PitchRow:
    target: float
    now: float
    torque: float
    dt: float


@dataclass
class EvalResult:
    ff_vel: float
    ff_acc: float
    n: int
    tgt_std: float
    rms: float
    p95: float
    max_err: float
    lag_ms: float
    osc_amp: float
    tau_flips: float
    score: float


class IpcSession:
    def __init__(self, sock_path: str, name: str = "pitch_ff_autotune") -> None:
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


def parse_pitch_range(log_path: str, start_line: int, end_line: int) -> list[PitchRow]:
    rows: list[PitchRow] = []
    with Path(log_path).open("r", encoding="utf-8", errors="replace") as f:
        for idx, raw in enumerate(f, 1):
            if idx <= start_line:
                continue
            if idx > end_line:
                break
            m = PITCH_UP_RE.search(ANSI_RE.sub("", raw))
            if m:
                dt = float(m.group(12)) if m.group(12) is not None else 0.001
                if not (0.0 < dt < 0.05):
                    dt = 0.001
                rows.append(
                    PitchRow(
                        target=float(m.group(1)),
                        now=float(m.group(2)),
                        torque=float(m.group(10)),
                        dt=dt,
                    )
                )
    return rows


def dft_peak_amp(signal: list[float], fs: float, f_min: float = 1.8, f_max: float = 6.0) -> float:
    n = len(signal)
    if n < 128:
        return 0.0
    mean_v = statistics.fmean(signal)
    sig = [s - mean_v for s in signal]
    w = [0.5 * (1.0 - math.cos(2.0 * math.pi * i / (n - 1))) for i in range(n)]
    sig_w = [s * wi for s, wi in zip(sig, w)]
    norm_w = sum(w) / 2.0
    df = max(0.1, fs / n)
    best_amp = 0.0
    f = f_min
    while f <= f_max + 1e-9:
        ang = -2.0 * math.pi * f / fs
        acc = 0j
        for i, val in enumerate(sig_w):
            acc += val * cmath.exp(1j * ang * i)
        amp = abs(acc) / max(norm_w, 1e-9)
        if amp > best_amp:
            best_amp = amp
        f += df
    return best_amp


def estimate_lag_ms(tgts: list[float], nows: list[float], dt_ms: float) -> float:
    n = len(tgts)
    if n < 150 or statistics.stdev(tgts) < 0.25:
        return 0.0
    best_lag = 0
    best_rms = float("inf")
    for lag in range(-20, 61):
        i0 = max(0, -lag)
        i1 = min(n, n - lag)
        if i1 - i0 < 80:
            continue
        sq = 0.0
        for i in range(i0, i1):
            e = nows[i + lag] - tgts[i]
            sq += e * e
        rms = math.sqrt(sq / (i1 - i0))
        if rms < best_rms:
            best_rms = rms
            best_lag = lag
    return best_lag * dt_ms


def eval_window(rows: list[PitchRow], ff_vel: float, ff_acc: float) -> EvalResult | None:
    if len(rows) < 200:
        return None
    tgts = [r.target for r in rows]
    nows = [r.now for r in rows]
    taus = [r.torque for r in rows]
    errs = [nows[i] - tgts[i] for i in range(len(rows))]
    abs_errs = sorted(abs(e) for e in errs)

    span_s = sum(r.dt for r in rows)
    fs = len(rows) / span_s if span_s > 0 else 1000.0
    dt_ms = 1000.0 / fs

    tgt_std = statistics.stdev(tgts)
    rms = math.sqrt(statistics.fmean(e * e for e in errs))
    p95 = percentile(abs_errs, 0.95)
    max_err = abs_errs[-1]
    lag_ms = estimate_lag_ms(tgts, nows, dt_ms)
    osc_amp = dft_peak_amp(errs, fs, 1.8, 6.0)
    tau_flips = sum(1 for a, b in zip(taus, taus[1:]) if a * b < 0.0) / max(span_s, 0.1)

    score = rms + 0.35 * max_err + 0.50 * osc_amp + 0.015 * abs(lag_ms) + 0.01 * max(0.0, tau_flips - 10.0)
    return EvalResult(
        ff_vel=ff_vel,
        ff_acc=ff_acc,
        n=len(rows),
        tgt_std=tgt_std,
        rms=rms,
        p95=p95,
        max_err=max_err,
        lag_ms=lag_ms,
        osc_amp=osc_amp,
        tau_flips=tau_flips,
        score=score,
    )


def run_candidate(
    ipc: IpcSession,
    log_path: str,
    ff_vel: float,
    ff_acc: float,
    settle_s: float,
    dwell_s: float,
) -> EvalResult | None:
    ipc.send(f"var set gimbal_up_ff_vel {ff_vel:.3f}")
    ipc.send(f"var set gimbal_up_ff_acc {ff_acc:.3f}")
    time.sleep(settle_s)
    s_line = line_count(log_path)
    time.sleep(dwell_s)
    e_line = line_count(log_path)
    time.sleep(0.05)
    rows = parse_pitch_range(log_path, s_line, e_line)
    return eval_window(rows, ff_vel, ff_acc)


def main() -> int:
    ap = argparse.ArgumentParser(description="上 Pitch 前馈 (ff_vel / ff_acc) 在线自动寻优")
    ap.add_argument("--ff-vel-list", default="0.46,0.49,0.52,0.55,0.58,0.61,0.64", help="候选 ff_vel 列表")
    ap.add_argument("--ff-acc-list", default="0.90,0.95,1.00,1.05,1.10,1.15,1.25", help="候选 ff_acc 列表")
    ap.add_argument("--mode", choices=("two-stage", "grid"), default="two-stage", help="寻优模式（默认 two-stage）")
    ap.add_argument("--settle", type=float, default=0.6, help="每次切参后稳定等待时长（秒，默认 0.6）")
    ap.add_argument("--dwell", type=float, default=4.0, help="每组采样评估时长（秒，默认 4.0）")
    ap.add_argument("--min-motion-std", type=float, default=0.3, help="目标运动最小 std 阈值（度，默认 0.3）")
    ap.add_argument("--save", action="store_true", help="将最优值写回 gimbal.yaml")
    ap.add_argument("--no-apply", action="store_true", help="结束后恢复原值，不保留最优值")
    ap.add_argument("--sock", default="/tmp/dust.sock", help="IPC 套接字路径")
    ap.add_argument("--log", default="/tmp/dust.log", help="日志文件路径")
    ap.add_argument("--yaml", default="project/thread/gimbal/gimbal.yaml", help="云台 YAML 路径")
    ap.add_argument("--dry-run", action="store_true", help="只预览测试组合，不连接不改参")
    args = ap.parse_args()

    vel_list = [float(x) for x in args.ff_vel_list.split(",") if x.strip()]
    acc_list = [float(x) for x in args.ff_acc_list.split(",") if x.strip()]
    orig_vel, orig_acc = load_up_ff_from_yaml(args.yaml)

    if args.dry_run:
        if args.mode == "two-stage":
            n_runs = len(vel_list) + len(acc_list)
            print(f"[dry-run] two-stage 模式: 阶段1固定 ff_acc={orig_acc:.2f} 扫 ff_vel={vel_list}; 阶段2固定最优 ff_vel 扫 ff_acc={acc_list}")
        else:
            n_runs = len(vel_list) * len(acc_list)
            print(f"[dry-run] grid 模式: ff_vel={vel_list} x ff_acc={acc_list}")
        print(f"[dry-run] 共 {n_runs} 组，每组 settle={args.settle:.1f}s + dwell={args.dwell:.1f}s，预计 {n_runs * (args.settle + args.dwell):.0f}s")
        return 0

    if not os.path.isfile(args.log):
        print(f"!! 找不到日志文件 {args.log}", file=sys.stderr)
        return 1

    ipc: IpcSession | None = None
    results: list[EvalResult] = []
    applied_best = False

    try:
        ipc = IpcSession(args.sock, "pitch_ff_autotune")
        ipc.send("log on gimbal_pitch_up")
        time.sleep(0.15)

        if args.mode == "two-stage":
            print(f"阶段一：固定 ff_acc={orig_acc:.2f}，扫描 ff_vel={vel_list}（请保持视觉自瞄目标持续运动）…")
            stage1: list[EvalResult] = []
            for v in vel_list:
                res = run_candidate(ipc, args.log, v, orig_acc, args.settle, args.dwell)
                if res is None:
                    print(f"  ff_vel={v:.2f}, ff_acc={orig_acc:.2f} -> 样本不足")
                    continue
                results.append(res)
                stage1.append(res)
                warn = " [目标几乎静止]" if res.tgt_std < args.min_motion_std else ""
                print(
                    f"  ff_vel={v:.2f}, ff_acc={orig_acc:.2f} -> RMS={res.rms:.2f}° max={res.max_err:.2f}° "
                    f"osc={res.osc_amp:.2f}° lag={res.lag_ms:+.1f}ms score={res.score:.3f}{warn}"
                )

            moving1 = [r for r in stage1 if r.tgt_std >= args.min_motion_std] or stage1
            if not moving1:
                print("!! 阶段一没有有效结果", file=sys.stderr)
                return 1
            best_vel = min(moving1, key=lambda r: r.score).ff_vel

            print(f"\n阶段二：固定最优 ff_vel={best_vel:.2f}，扫描 ff_acc={acc_list}…")
            for a in acc_list:
                if abs(a - orig_acc) < 1e-4:
                    continue
                res = run_candidate(ipc, args.log, best_vel, a, args.settle, args.dwell)
                if res is None:
                    print(f"  ff_vel={best_vel:.2f}, ff_acc={a:.2f} -> 样本不足")
                    continue
                results.append(res)
                warn = " [目标几乎静止]" if res.tgt_std < args.min_motion_std else ""
                print(
                    f"  ff_vel={best_vel:.2f}, ff_acc={a:.2f} -> RMS={res.rms:.2f}° max={res.max_err:.2f}° "
                    f"osc={res.osc_amp:.2f}° lag={res.lag_ms:+.1f}ms score={res.score:.3f}{warn}"
                )
        else:
            print(f"全网格寻优：ff_vel={vel_list} x ff_acc={acc_list}（请保持视觉自瞄目标持续运动）…")
            for v in vel_list:
                for a in acc_list:
                    res = run_candidate(ipc, args.log, v, a, args.settle, args.dwell)
                    if res is None:
                        continue
                    results.append(res)
                    print(
                        f"  ff_vel={v:.2f}, ff_acc={a:.2f} -> RMS={res.rms:.2f}° max={res.max_err:.2f}° "
                        f"osc={res.osc_amp:.2f}° lag={res.lag_ms:+.1f}ms score={res.score:.3f}"
                    )

        if not results:
            print("!! 未采集到有效候选数据", file=sys.stderr)
            return 1

        moving_res = [r for r in results if r.tgt_std >= args.min_motion_std] or results
        ranked = sorted(moving_res, key=lambda r: r.score)
        best = ranked[0]

        print("\n" + "=" * 88)
        print("【寻优排行 Top-5】")
        print(f"{'排名':>4}  {'ff_vel':>6}  {'ff_acc':>6}  {'RMS(°)':>7}  {'p95(°)':>7}  {'Max(°)':>7}  {'osc(°)':>7}  {'lag(ms)':>7}  {'翻转/s':>6}  {'Score':>6}")
        for idx, r in enumerate(ranked[:5], 1):
            print(
                f"{idx:4d}  {r.ff_vel:6.2f}  {r.ff_acc:6.2f}  {r.rms:7.2f}  {r.p95:7.2f}  "
                f"{r.max_err:7.2f}  {r.osc_amp:7.2f}  {r.lag_ms:+7.1f}  {r.tau_flips:6.1f}  {r.score:6.3f}"
            )
        print("=" * 88)

        if args.no_apply:
            ipc.send(f"var set gimbal_up_ff_vel {orig_vel:.3f}")
            ipc.send(f"var set gimbal_up_ff_acc {orig_acc:.3f}")
            print(f"已按 --no-apply 恢复原值: ff_vel={orig_vel:.2f}, ff_acc={orig_acc:.2f}")
        else:
            ipc.send(f"var set gimbal_up_ff_vel {best.ff_vel:.3f}")
            ipc.send(f"var set gimbal_up_ff_acc {best.ff_acc:.3f}")
            applied_best = True
            print(f"✓ 已在线应用最优参数: gimbal_up_ff_vel={best.ff_vel:.2f}, gimbal_up_ff_acc={best.ff_acc:.2f}")
            if args.save:
                save_up_ff_to_yaml(args.yaml, best.ff_vel, best.ff_acc)
                print(f"✓ 已保存至 {args.yaml}")

        return 0

    except KeyboardInterrupt:
        print("\n收到中止信号，正在恢复原始前馈参数…", file=sys.stderr)
        return 130
    except (OSError, RuntimeError) as exc:
        print(f"!! 运行失败: {exc}", file=sys.stderr)
        return 1
    finally:
        if ipc is not None:
            if not applied_best and not args.no_apply:
                try:
                    ipc.send(f"var set gimbal_up_ff_vel {orig_vel:.3f}")
                    ipc.send(f"var set gimbal_up_ff_acc {orig_acc:.3f}")
                except OSError:
                    pass
            try:
                ipc.send("log off")
            except OSError:
                pass
            ipc.close()


if __name__ == "__main__":
    raise SystemExit(main())
