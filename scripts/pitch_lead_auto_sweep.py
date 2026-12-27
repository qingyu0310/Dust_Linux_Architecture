#!/usr/bin/env python3
"""上 Pitch ff_lead_ms 自适应爬升与细化寻优脚本（粗步长 1.0 ms -> 细化 0.1 ms）。

搜索策略：
  1) 从 --init（默认 0.0 ms）开始评估记为 best；
  2) 第一阶段：以粗步长 --step（默认 1.0 ms）逐步往 +1.0 ms 方向爬升；
     - 只要 score 持续改善就继续爬；
     - 连续 --patience 步变差（默认 2）或触发熔断 → 立即回退到 best，进入细化阶段；
  3) 第二阶段：围绕 best 逐级细化步长（0.5 -> 0.2 -> 0.1 ms），每级双向试探 best±step，
     哪边更好就移过去，两侧都无改善就降到下一级，直到完成 0.1 ms 级细化；
  4) 全程 50 ms 实时硬熔断（|err| / |gyro_y| / |tau| / 翻转率 / 丢目标），触发立即回退安全值。

用法：
  ./scripts/pitch_lead_auto_sweep.py --dry-run
  ./scripts/pitch_lead_auto_sweep.py
  ./scripts/pitch_lead_auto_sweep.py --init 0.0 --step 1.0 --fine-step 0.1 --max-lead 60.0 --save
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


def best_lag_ms(tgt: np.ndarray, now: np.ndarray, dt_ms: float, max_lag: int = 80) -> float:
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


def set_lead_ms(sock: socket.socket, lead_ms: float) -> None:
    sock.sendall(f"var set gimbal_up_ff_lead_ms {lead_ms:.2f}\n".encode())


def save_lead_yaml(yaml_path: Path, lead_ms: float) -> None:
    lines = yaml_path.read_text(encoding="utf-8", errors="replace").splitlines(keepends=True)
    out: list[str] = []
    in_up = False
    found = False
    for raw in lines:
        s = raw.strip()
        if not raw.startswith(" ") and s.endswith(":"):
            in_up = (s == "up_pitch:")
        if in_up and re.match(r"^\s*ff_lead_ms:", raw):
            raw = f"  ff_lead_ms: {lead_ms:.2f}\n"
            found = True
        out.append(raw)
    if not found:
        # 若 YAML 里没有 ff_lead_ms 字段，追加到 up_pitch 段 ff_acc 后
        out2: list[str] = []
        in_up = False
        for raw in out:
            s = raw.strip()
            if not raw.startswith(" ") and s.endswith(":"):
                in_up = (s == "up_pitch:")
            out2.append(raw)
            if in_up and re.match(r"^\s*ff_acc:", raw):
                out2.append(f"  ff_lead_ms: {lead_ms:.2f}\n")
                found = True
        out = out2
    yaml_path.write_text("".join(out), encoding="utf-8")


def eval_point(
    sock: socket.socket,
    mm: mmap.mmap,
    log_path: Path,
    lead_ms: float,
    args: argparse.Namespace,
    fallback_ms: float,
) -> tuple[dict[str, float] | None, str]:
    set_lead_ms(sock, lead_ms)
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

    t0 = time.perf_counter()
    mode0_since: float | None = None
    while time.perf_counter() - t0 < args.settle:
        time.sleep(0.05)
        if read_vision_mode(mm) == 0:
            mode0_since = mode0_since or time.perf_counter()
            if time.perf_counter() - mode0_since > 0.5:
                set_lead_ms(sock, fallback_ms)
                return (None, "丢目标(mode==0 > 0.5s)")
        else:
            mode0_since = None
        chunk, file_off = parse_new_rows(log_path, file_off)
        reason = check_safety(chunk, "稳定期")
        if reason:
            set_lead_ms(sock, fallback_ms)
            return (None, reason)

    collected: list[tuple[float, ...]] = []
    t1 = time.perf_counter()
    while time.perf_counter() - t1 < args.dwell:
        time.sleep(0.05)
        if read_vision_mode(mm) == 0:
            mode0_since = mode0_since or time.perf_counter()
            if time.perf_counter() - mode0_since > 0.5:
                set_lead_ms(sock, fallback_ms)
                return (None, "丢目标(mode==0 > 0.5s)")
        else:
            mode0_since = None
        chunk, file_off = parse_new_rows(log_path, file_off)
        reason = check_safety(chunk, "采集期")
        if reason:
            set_lead_ms(sock, fallback_ms)
            return (None, reason)
        collected.extend(chunk)

    if len(collected) < 400:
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
    score = rms + 0.25 * mx + 0.03 * hf_a + 0.01 * abs(lag)

    if flips > args.max_flips:
        set_lead_ms(sock, fallback_ms)
        return (None, f"力矩翻转过快({flips:.1f}/s > {args.max_flips:.1f}/s)")

    return ({
        "lead_ms": lead_ms, "rms": rms, "p95": p95, "max": mx,
        "lag": lag, "gy_std": float(np.std(gy)), "hf_f": hf_f, "hf_a": hf_a,
        "flips": flips, "score": score,
    }, "")


def print_row(tag: str, r: dict[str, float]) -> None:
    print(
        f"  [{tag:6s}] lead={r['lead_ms']:5.1f}ms | RMS={r['rms']:.3f}° p95={r['p95']:.3f}° max={r['max']:.3f}° | "
        f"lag={r['lag']:+4.0f}ms | gy={r['gy_std']:4.1f}°/s | HF={r['hf_f']:4.1f}Hz:{r['hf_a']:4.1f}°/s | "
        f"翻转={r['flips']:3.1f}/s | score={r['score']:.3f}",
        flush=True,
    )


def main() -> int:
    ap = argparse.ArgumentParser(description="上 Pitch ff_lead_ms 爬升与 0.1 ms 细化自动寻优")
    ap.add_argument("--init", type=float, default=0.0, help="起始 ff_lead_ms（默认 0.0）")
    ap.add_argument("--step", type=float, default=1.0, help="粗爬升步长 ms（默认 1.0）")
    ap.add_argument("--fine-step", type=float, default=0.1, help="最细步长 ms（默认 0.1）")
    ap.add_argument("--max-lead", type=float, default=60.0, help="上限 ms（默认 60.0，硬限制 <=80）")
    ap.add_argument("--patience", type=int, default=2, help="粗爬升连续变差几步后停止回退（默认 2）")
    ap.add_argument("--settle", type=float, default=0.4, help="切参稳定等待 s（默认 0.4）")
    ap.add_argument("--dwell", type=float, default=2.5, help="每点采集评估 s（默认 2.5）")
    ap.add_argument("--max-err", type=float, default=3.5, help="实时熔断 |err| °（默认 3.5）")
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

    if args.max_lead > 80.0:
        print("!! 安全限制：--max-lead 不得超过 80.0 ms", file=sys.stderr)
        return 1

    fine_steps = [s for s in (0.5, 0.2, 0.1) if s >= args.fine_step - 1e-6 and s < args.step - 1e-6]
    if not fine_steps or abs(fine_steps[-1] - args.fine_step) > 1e-6:
        if args.fine_step < args.step:
            fine_steps.append(args.fine_step)

    if args.dry_run:
        print(f"[dry-run] 阶段一粗爬升: init={args.init:.1f} ms -> +{args.step:.1f} ms 递增至 <= {args.max_lead:.1f} ms (patience={args.patience})")
        print(f"[dry-run] 阶段二细化:   步长序列 {fine_steps} ms 双向试探 best±step")
        print(f"[dry-run] 每点 settle={args.settle:.1f}s + dwell={args.dwell:.1f}s | 熔断: |err|>{args.max_err}°, |gyro|>{args.max_gyro}°/s, |tau|>{args.max_tau}N·m")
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
    upper_unsafe: float | None = None

    try:
        sock.connect(args.sock)
        sock.sendall(b"req pitch_lead_auto_sweep\n")
        ack = sock.recv(1024).decode(errors="replace").strip()
        if not ack.startswith("OK"):
            raise RuntimeError(f"IPC 准入被拒绝: {ack}")

        sock.sendall(b"log on gimbal_pitch_up\n")
        time.sleep(0.1)
        print(f"启动 ff_lead_ms 爬升与细化寻优 (粗步长={args.step:.1f}ms -> 细化={fine_steps}ms)\n")

        # 基准点
        best, reason = eval_point(sock, mm, log_path, args.init, args, args.init)
        if best is None:
            print(f"!! 基准点 lead={args.init:.1f}ms 评估失败: {reason}")
            return 1
        history.append(best)
        tested[round(best["lead_ms"], 2)] = best["score"]
        print_row("基准", best)

        # 阶段一：粗步长 1.0 ms 慢慢爬升
        cur = args.init
        worse_cnt = 0
        print("\n=== 阶段一：粗步长爬升 ===")
        while True:
            cand = round(cur + args.step, 2)
            if cand > args.max_lead:
                break
            if upper_unsafe is not None and cand >= upper_unsafe:
                break
            res, reason = eval_point(sock, mm, log_path, cand, args, best["lead_ms"])
            if res is None:
                print(f"  [熔断  ] lead={cand:5.1f}ms | {reason} -> 已立即回退至 {best['lead_ms']:.1f}ms")
                upper_unsafe = cand
                if "丢目标" in reason:
                    break
                break
            history.append(res)
            tested[cand] = res["score"]
            cur = cand
            if res["score"] < best["score"] - 0.002:
                print_row("更优↑", res)
                best = res
                worse_cnt = 0
            elif res["score"] <= best["score"] + 0.05 and abs(res["lag"]) <= abs(best["lag"]) + 2.0:
                print_row("续爬→", res)
                worse_cnt = 0
            else:
                print_row("变差×", res)
                worse_cnt += 1
                if worse_cnt >= args.patience:
                    print(f"  → 连续 {worse_cnt} 步未改善，回退至 best={best['lead_ms']:.1f}ms 并进入细化阶段")
                    set_lead_ms(sock, best["lead_ms"])
                    break

        # 阶段二：围绕 best 逐级细化至 0.1 ms
        print("\n=== 阶段二：逐级细化 (0.5 → 0.2 → 0.1 ms) ===")
        for fstep in fine_steps:
            while True:
                improved = False
                for direction in (+1, -1):
                    cand = round(best["lead_ms"] + direction * fstep, 2)
                    if cand < 0.0 or cand > args.max_lead:
                        continue
                    if upper_unsafe is not None and cand >= upper_unsafe:
                        continue
                    if cand in tested:
                        continue
                    res, reason = eval_point(sock, mm, log_path, cand, args, best["lead_ms"])
                    if res is None:
                        print(f"  [熔断  ] lead={cand:5.1f}ms | {reason} -> 回退至 {best['lead_ms']:.1f}ms")
                        if direction > 0:
                            upper_unsafe = cand if upper_unsafe is None else min(upper_unsafe, cand)
                        if "丢目标" in reason:
                            improved = False
                            break
                        continue
                    history.append(res)
                    tested[cand] = res["score"]
                    if res["score"] < best["score"] - 0.001:
                        print_row(f"细优±{fstep:.1f}", res)
                        best = res
                        improved = True
                        break
                    else:
                        print_row(f"细差±{fstep:.1f}", res)
                        set_lead_ms(sock, best["lead_ms"])
                if not improved:
                    break

        history.sort(key=lambda r: r["score"])
        print("\n" + "=" * 96)
        print("【ff_lead_ms 寻优排行 Top-5】")
        for idx, r in enumerate(history[:5], 1):
            print(
                f"  #{idx} lead={r['lead_ms']:5.2f}ms | RMS={r['rms']:.3f}° p95={r['p95']:.3f}° max={r['max']:.3f}° | "
                f"lag={r['lag']:+4.0f}ms | HF={r['hf_f']:4.1f}Hz:{r['hf_a']:4.1f}°/s | 翻转={r['flips']:3.1f}/s | score={r['score']:.3f}"
            )
        print("=" * 96)
        set_lead_ms(sock, best["lead_ms"])
        print(f"✓ 已在线应用最优值: gimbal_up_ff_lead_ms={best['lead_ms']:.2f}")
        if args.save:
            save_lead_yaml(Path(args.yaml), best["lead_ms"])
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
