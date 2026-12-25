#!/usr/bin/env python3
"""上 Pitch ff_vel 自适应变步长双向寻优脚本（带 50 ms 实时硬熔断）。

搜索策略（不再单向死加）：
  1) 从 --init（默认 0.55）开始评估并记为 best；
  2) 以当前步长 step（默认 0.04）双向试探 best+step 与 best-step：
     - 哪边 score 更低就移动到哪边；
     - 任一方向变差或触发熔断 → 立即回退到 best，不再往该方向硬顶；
     - 若两侧都不如 best → 自动将步长减半（例如 0.04 -> 0.02 -> 0.01）在 best 附近细搜；
  3) 当 step < --min-step（默认 0.01）或达到 --max-evals 时停止，恢复并应用最优安全值。

实时硬熔断（稳定期 + 采集期每 50 ms 检查一次）：
  - |err|    > --max-err   (默认 3.0°)
  - |gyro_y| > --max-gyro  (默认 120 °/s)
  - |tau|    > --max-tau   (默认 4.0 N·m)
  - 力矩过零 > --max-flips (默认 10 /s)
  - 视觉 mode==0 连续 > 0.5 s（丢目标）

用法：
  ./scripts/pitch_ff_safe_sweep.py --dry-run
  ./scripts/pitch_ff_safe_sweep.py
  ./scripts/pitch_ff_safe_sweep.py --init 0.55 --step 0.04 --min-step 0.01 --dwell 4.0
"""

from __future__ import annotations

import argparse
import mmap
import os
import re
import socket
import struct
import sys
import time
from pathlib import Path

import numpy as np

ANSI_RE = re.compile(r"\x1b\[[0-9;?]*[A-Za-z]")
PITCH_RE = re.compile(
    r"\btarget=([-+0-9.]+)\s+now=([-+0-9.]+)\s+mpos=([-+0-9.]+)\s+"
    r"e_deg=([-+0-9.]+)\s+omega=([-+0-9.]+)\s+"
    r"gyro=([-+0-9.]+)/([-+0-9.]+)/([-+0-9.]+)\s+"
    r"z3=([-+0-9.]+)\s+torque=([-+0-9.]+)\s+tau_out=([-+0-9.]+)"
    r"(?:\s+st=\d+\s+dt=([-+0-9.]+))?"
)

SHM_REGION_SIZE = 88
CMD_SLOT_OFFSET = 48
CMD_SLOT_SIZE = 40
CMD_SLOT_FMT = "<IIB3Bffffff4x"
RAD2DEG = 57.29577951308232


def hf_peak(sig: np.ndarray, fs: float, fmin: float = 6.0, fmax: float = 40.0) -> tuple[float, float]:
    if len(sig) < 128 or np.std(sig) < 1e-6:
        return (0.0, 0.0)
    x = sig - np.mean(sig)
    w = np.hanning(len(x))
    amp = np.abs(np.fft.rfft(x * w)) * (2.0 / np.sum(w))
    fr = np.fft.rfftfreq(len(x), 1.0 / fs)
    mask = (fr >= fmin) & (fr <= fmax)
    if not np.any(mask):
        return (0.0, 0.0)
    idx = int(np.argmax(amp[mask]))
    return (float(fr[mask][idx]), float(amp[mask][idx]))


def best_lag_ms(tgt: np.ndarray, now: np.ndarray, dt_ms: float, max_lag: int = 60) -> float:
    r = tgt - np.mean(tgt)
    s = now - np.mean(now)
    if np.std(r) < 1e-4 or np.std(s) < 1e-4:
        return 0.0
    r /= np.std(r)
    s /= np.std(s)
    best_c, best_l = -2.0, 0
    for lag in range(-max_lag, max_lag + 1):
        c = np.mean(r[: len(r) - lag] * s[lag:]) if lag >= 0 else np.mean(r[-lag:] * s[: len(s) + lag])
        if c > best_c:
            best_c, best_l = c, lag
    return float(best_l * dt_ms)


def parse_new_rows(log_path: Path, offset_bytes: int) -> tuple[list[tuple[float, ...]], int]:
    rows: list[tuple[float, ...]] = []
    with log_path.open("rb") as f:
        f.seek(offset_bytes)
        data = f.read()
        new_off = f.tell()
    if not data:
        return (rows, new_off)
    for raw in data.decode(errors="replace").splitlines():
        m = PITCH_RE.search(ANSI_RE.sub("", raw))
        if m:
            rows.append(tuple(float(m.group(k)) if m.group(k) is not None else 0.001 for k in range(1, 13)))
    return (rows, new_off)


def read_vision_mode(mm: mmap.mmap) -> int:
    raw = mm[CMD_SLOT_OFFSET : CMD_SLOT_OFFSET + CMD_SLOT_SIZE]
    return int(struct.unpack(CMD_SLOT_FMT, raw)[2])


def set_ff(sock: socket.socket, ff_vel: float, ff_acc: float) -> None:
    sock.sendall(f"var set gimbal_up_ff_vel {ff_vel:.3f}\n".encode())
    sock.sendall(f"var set gimbal_up_ff_acc {ff_acc:.3f}\n".encode())


def save_ff_yaml(yaml_path: Path, ff_vel: float, ff_acc: float) -> None:
    lines = yaml_path.read_text(encoding="utf-8", errors="replace").splitlines(keepends=True)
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
    yaml_path.write_text("".join(out), encoding="utf-8")


def eval_point(
    sock: socket.socket,
    mm: mmap.mmap,
    log_path: Path,
    fv: float,
    args: argparse.Namespace,
    fallback_vel: float,
) -> tuple[dict[str, float] | None, str]:
    """评估单个 ff_vel；返回 (指标字典或 None, 熔断/失败原因)。"""
    set_ff(sock, fv, args.ff_acc)
    file_off = log_path.stat().st_size

    def check_safety(chunk: list[tuple[float, ...]], phase: str) -> str:
        if not chunk:
            return ""
        arr = np.array(chunk)
        max_e = float(np.max(np.abs(arr[:, 1] - arr[:, 0])))
        max_g = float(np.max(np.abs(arr[:, 6] * RAD2DEG)))
        max_t = float(np.max(np.abs(arr[:, 9])))
        if max_e > args.max_err:
            return f"{phase} |err|={max_e:.2f}° > {args.max_err:.1f}°"
        if max_g > args.max_gyro:
            return f"{phase} |gyro_y|={max_g:.0f}°/s > {args.max_gyro:.0f}°/s"
        if max_t > args.max_tau:
            return f"{phase} |tau|={max_t:.2f}N·m > {args.max_tau:.1f}N·m"
        return ""

    # 1) 稳定期监测
    t0 = time.perf_counter()
    mode0_since: float | None = None
    while time.perf_counter() - t0 < args.settle:
        time.sleep(0.05)
        if read_vision_mode(mm) == 0:
            mode0_since = mode0_since or time.perf_counter()
            if time.perf_counter() - mode0_since > 0.5:
                set_ff(sock, fallback_vel, args.ff_acc)
                return (None, "丢目标(mode==0 > 0.5s)")
        else:
            mode0_since = None
        chunk, file_off = parse_new_rows(log_path, file_off)
        reason = check_safety(chunk, "稳定期")
        if reason:
            set_ff(sock, fallback_vel, args.ff_acc)
            return (None, reason)

    # 2) 采集期监测
    collected: list[tuple[float, ...]] = []
    mode_counts = {0: 0, 1: 0, 2: 0}
    t1 = time.perf_counter()
    while time.perf_counter() - t1 < args.dwell:
        time.sleep(0.05)
        m = read_vision_mode(mm)
        mode_counts[m] = mode_counts.get(m, 0) + 1
        if m == 0:
            mode0_since = mode0_since or time.perf_counter()
            if time.perf_counter() - mode0_since > 0.5:
                set_ff(sock, fallback_vel, args.ff_acc)
                return (None, "丢目标(mode==0 > 0.5s)")
        else:
            mode0_since = None
        chunk, file_off = parse_new_rows(log_path, file_off)
        reason = check_safety(chunk, "采集期")
        if reason:
            set_ff(sock, fallback_vel, args.ff_acc)
            return (None, reason)
        collected.extend(chunk)

    if len(collected) < 500:
        return (None, f"样本不足({len(collected)})")

    P = np.array(collected)
    fs = len(P) / args.dwell
    err = P[:, 1] - P[:, 0]
    gy = P[:, 6] * RAD2DEG
    tau = P[:, 9]
    rms = float(np.sqrt(np.mean(err ** 2)))
    p95 = float(np.percentile(np.abs(err), 95))
    mx = float(np.max(np.abs(err)))
    lag = best_lag_ms(P[:, 0], P[:, 1], 1000.0 / fs)
    hf_f, hf_a = hf_peak(gy, fs, 6.0, 40.0)
    flips = float(np.sum(tau[:-1] * tau[1:] < 0) / args.dwell)
    m2_pct = 100.0 * mode_counts.get(2, 0) / max(1, sum(mode_counts.values()))
    score = rms + 0.25 * mx + 0.03 * hf_a + 0.01 * abs(lag)

    if flips > args.max_flips:
        set_ff(sock, fallback_vel, args.ff_acc)
        return (None, f"力矩翻转过快({flips:.1f}/s > {args.max_flips:.1f}/s)")

    return ({
        "ff_vel": fv, "rms": rms, "p95": p95, "max": mx,
        "lag": lag, "gy_std": float(np.std(gy)), "hf_f": hf_f, "hf_a": hf_a,
        "flips": flips, "m2": m2_pct, "score": score,
    }, "")


def print_row(tag: str, r: dict[str, float]) -> None:
    print(
        f"  [{tag:6s}] ff_vel={r['ff_vel']:.3f} | RMS={r['rms']:.3f}° p95={r['p95']:.3f}° max={r['max']:.3f}° | "
        f"lag={r['lag']:+4.0f}ms | gy={r['gy_std']:4.1f}°/s | HF={r['hf_f']:4.1f}Hz:{r['hf_a']:4.1f}°/s | "
        f"翻转={r['flips']:3.1f}/s | score={r['score']:.3f}",
        flush=True,
    )


def main() -> int:
    ap = argparse.ArgumentParser(description="上 Pitch ff_vel 自适应变步长双向寻优（带实时硬熔断）")
    ap.add_argument("--init", type=float, default=0.20, help="起始基准 ff_vel（默认 0.20）")
    ap.add_argument("--min-vel", type=float, default=0.10, help="搜索下界（默认 0.10）")
    ap.add_argument("--max-vel", type=float, default=0.72, help="搜索上界（默认 0.72，硬限制 <=0.75）")
    ap.add_argument("--step", type=float, default=0.04, help="初始步长（默认 0.04，硬限制 <=0.05）")
    ap.add_argument("--min-step", type=float, default=0.01, help="最小细分步长（默认 0.01）")
    ap.add_argument("--max-evals", type=int, default=16, help="最大评估次数（默认 16）")
    ap.add_argument("--ff-acc", type=float, default=0.00, help="固定 ff_acc（默认 0.00）")
    ap.add_argument("--settle", type=float, default=0.6, help="切参稳定等待 s（默认 0.6）")
    ap.add_argument("--dwell", type=float, default=4.0, help="每点采集评估 s（默认 4.0）")
    ap.add_argument("--max-err", type=float, default=3.0, help="实时熔断 |err| °（默认 3.0）")
    ap.add_argument("--max-gyro", type=float, default=120.0, help="实时熔断 |gyro_y| °/s（默认 120）")
    ap.add_argument("--max-tau", type=float, default=4.0, help="实时熔断 |tau| N·m（默认 4.0）")
    ap.add_argument("--max-flips", type=float, default=10.0, help="单点熔断翻转率 /s（默认 10.0）")
    ap.add_argument("--save", action="store_true", help="将最优值写回 gimbal.yaml")
    ap.add_argument("--sock", default="/tmp/dust.sock")
    ap.add_argument("--log", default="/tmp/dust.log")
    ap.add_argument("--shm", default="/dev/shm/dust_vision_mailbox")
    ap.add_argument("--yaml", default="project/thread/gimbal/gimbal.yaml")
    ap.add_argument("--dry-run", action="store_true")
    args = ap.parse_args()

    if args.step <= 0 or args.step > 0.05:
        print(f"!! 安全限制：--step 必须在 (0, 0.05] 内，当前 {args.step}", file=sys.stderr)
        return 1
    if args.max_vel > 0.75:
        print(f"!! 安全限制：--max-vel 不得超过 0.75，当前 {args.max_vel}", file=sys.stderr)
        return 1

    if args.dry_run:
        print(f"[dry-run] 自适应变步长双向寻优: init={args.init:.3f}, 边界=[{args.min_vel:.2f}, {args.max_vel:.2f}]")
        print(f"[dry-run] 步长衰减: {args.step:.3f} -> 减半 -> ... -> >= {args.min_step:.3f} | 最多 {args.max_evals} 次评估")
        print(f"[dry-run] 固定 ff_acc={args.ff_acc:.2f} | 熔断: |err|>{args.max_err}°, |gyro|>{args.max_gyro}°/s, |tau|>{args.max_tau}N·m, 翻转>{args.max_flips}/s")
        return 0

    log_path = Path(args.log)
    if not log_path.exists():
        print(f"!! 找不到日志 {log_path}", file=sys.stderr)
        return 1

    fd = os.open(args.shm, os.O_RDONLY)
    mm = mmap.mmap(fd, SHM_REGION_SIZE, access=mmap.ACCESS_READ)
    sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    sock.settimeout(2.0)

    history: list[dict[str, float]] = []
    tested: dict[float, float] = {}
    upper_unsafe: float | None = None  # 一旦某个值熔断，绝不再往 >= 它的方向试

    try:
        sock.connect(args.sock)
        sock.sendall(b"req pitch_ff_safe_sweep\n")
        ack = sock.recv(1024).decode(errors="replace").strip()
        if not ack.startswith("OK"):
            raise RuntimeError(f"IPC 准入被拒绝: {ack}")

        sock.sendall(b"log on gimbal_pitch_up\n")
        time.sleep(0.1)
        print(f"启动自适应变步长寻优 (init={args.init:.3f}, step={args.step:.3f}→{args.min_step:.3f}, ff_acc={args.ff_acc:.2f})\n")

        # 1) 基准点评估
        best, reason = eval_point(sock, mm, log_path, args.init, args, args.init)
        if best is None:
            print(f"!! 基准点 ff_vel={args.init:.3f} 评估失败: {reason}")
            return 1
        history.append(best)
        tested[round(best["ff_vel"], 3)] = best["score"]
        print_row("基准", best)

        step = args.step
        evals = 1
        while step >= args.min_step - 1e-6 and evals < args.max_evals:
            print(f"\n--- 当前最优 ff_vel={best['ff_vel']:.3f} (score={best['score']:.3f}) | 试探步长 step={step:.3f} ---")
            improved = False
            for direction in (+1, -1):
                if evals >= args.max_evals:
                    break
                cand = round(best["ff_vel"] + direction * step, 3)
                if cand < args.min_vel or cand > args.max_vel:
                    continue
                if upper_unsafe is not None and cand >= upper_unsafe:
                    continue
                if cand in tested:
                    continue

                res, reason = eval_point(sock, mm, log_path, cand, args, best["ff_vel"])
                evals += 1
                if res is None:
                    print(f"  [熔断  ] ff_vel={cand:.3f} | {reason} -> 已立即回退至 {best['ff_vel']:.3f}")
                    if direction > 0:
                        upper_unsafe = cand if upper_unsafe is None else min(upper_unsafe, cand)
                    if "丢目标" in reason:
                        evals = args.max_evals
                        break
                    continue

                history.append(res)
                tested[cand] = res["score"]
                if res["score"] < best["score"] - 0.005:
                    print_row("更优↑", res)
                    best = res
                    improved = True
                    break  # 找到更好点后立刻围绕新 best 继续走
                else:
                    print_row("变差×", res)
                    set_ff(sock, best["ff_vel"], args.ff_acc)

            if not improved:
                step = round(step * 0.5, 4)
                if step >= args.min_step - 1e-6:
                    print(f"  → 两侧均无改善，步长减半至 {step:.3f} 围绕 ff_vel={best['ff_vel']:.3f} 细搜")

        history.sort(key=lambda r: r["score"])
        print("\n" + "=" * 96)
        print("【自适应寻优排行 Top-5】")
        for idx, r in enumerate(history[:5], 1):
            print(
                f"  #{idx} ff_vel={r['ff_vel']:.3f} | RMS={r['rms']:.3f}° p95={r['p95']:.3f}° max={r['max']:.3f}° | "
                f"lag={r['lag']:+4.0f}ms | HF={r['hf_f']:4.1f}Hz:{r['hf_a']:4.1f}°/s | 翻转={r['flips']:3.1f}/s | score={r['score']:.3f}"
            )
        print("=" * 96)
        set_ff(sock, best["ff_vel"], args.ff_acc)
        print(f"✓ 已在线应用最优安全值: gimbal_up_ff_vel={best['ff_vel']:.3f}, gimbal_up_ff_acc={args.ff_acc:.2f}")
        if args.save:
            save_ff_yaml(Path(args.yaml), best["ff_vel"], args.ff_acc)
            print(f"✓ 已保存至 {args.yaml}")
    finally:
        try:
            sock.sendall(b"log off gimbal_pitch_up\n")
            sock.sendall(b"bye\n")
        except OSError:
            pass
        sock.close()
        mm.close()
        os.close(fd)

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
