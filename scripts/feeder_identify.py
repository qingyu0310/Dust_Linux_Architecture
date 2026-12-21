#!/usr/bin/env python3
"""拨弹盘模型辨识脚本（阶跃加速 + 自由滑行，自动拟合输出轴 J/Kt、b/Kt、c/Kt）。

原理（一阶速度模型，输入为实测电机电流 I [A]、输出为减速后输出轴角速度 ω [rad/s]）：
    (J/Kt) * ω̇ + (b/Kt) * ω + (c/Kt) * sgn(ω) = I
积分最小二乘：
    ∫ I dt = (J/Kt) * Δω + (b/Kt) * ∫ ω dt + (c/Kt) * ∫ sgn(ω) dt

注意：
  - 拨弹盘带 36:1 减速箱，输出轴速度较低（死区取 0.2 rad/s）；
  - 默认用 --cur 800 raw（约 0.8 A）加速 1.5s + 滑行 1.0s，任何退出路径自动清零 feeder_cur 并关流。

用法：
  ./scripts/feeder_identify.py
  ./scripts/feeder_identify.py --cur 1200 --dur 2.0
  ./scripts/feeder_identify.py --dry-run
"""

from __future__ import annotations

import argparse
import math
import re
import socket
import sys
import time
from pathlib import Path

ANSI_RE = re.compile(r"\x1b\[[0-9;?]*[A-Za-z]")
LINE_RE = re.compile(
    r"\bst=(\d+)/(\d+)/(\d+)\s+omega=([-+0-9.]+)/([-+0-9.]+)/([-+0-9.]+)\s+current=([-+0-9.]+)/([-+0-9.]+)/([-+0-9.]+)"
)


class IpcSession:
    def __init__(self, sock_path: str, name: str = "feeder_id") -> None:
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


def line_count(log_path: str) -> int:
    p = Path(log_path)
    if not p.exists():
        return 0
    with p.open("rb") as f:
        return sum(1 for _ in f)


def parse_logs(log_path: str, start_line: int) -> list[tuple[float, float, float]]:
    """返回 [(t, omega_out_rad_s, current_A)]（假定 ecat_friction 1 kHz 输出，dt=0.001s）。"""
    rows = []
    t = 0.0
    with Path(log_path).open("r", errors="replace") as f:
        for idx, raw in enumerate(f, 1):
            if idx <= start_line:
                continue
            m = LINE_RE.search(ANSI_RE.sub("", raw))
            if not m:
                continue
            w = float(m.group(6))
            cur = float(m.group(9))
            t += 0.001
            rows.append((t, w, cur))
    return rows


def solve(matrix: list[list[float]], vector: list[float]) -> list[float] | None:
    n = len(vector)
    aug = [row[:] + [vector[i]] for i, row in enumerate(matrix)]
    for col in range(n):
        pivot = max(range(col, n), key=lambda r: abs(aug[r][col]))
        if abs(aug[pivot][col]) < 1e-12:
            return None
        aug[col], aug[pivot] = aug[pivot], aug[col]
        for row in range(col + 1, n):
            factor = aug[row][col] / aug[col][col]
            for k in range(col, n + 1):
                aug[row][k] -= factor * aug[col][k]
    res = [0.0] * n
    for row in range(n - 1, -1, -1):
        acc = aug[row][n] - sum(aug[row][k] * res[k] for k in range(row + 1, n))
        res[row] = acc / aug[row][row]
    return res


def fit_feeder(rows: list[tuple[float, float, float]], win_sec: float = 0.15):
    if len(rows) < 200:
        return None
    step_idx = max(10, int(win_sec * 0.5 / 0.001))
    x_rows, y_vals = [], []
    i = 0
    n = len(rows)
    while i < n:
        j = min(n - 1, i + int(win_sec / 0.001))
        if j <= i + 20:
            break
        seg = rows[i:j + 1]
        int_i = 0.0
        int_w = 0.0
        int_sgn = 0.0
        for k in range(1, len(seg)):
            t0, w0, i0 = seg[k - 1]
            t1, w1, i1 = seg[k]
            dt = t1 - t0
            int_i += 0.5 * (i0 + i1) * dt
            int_w += 0.5 * (w0 + w1) * dt
            w_mid = 0.5 * (w0 + w1)
            sgn = 1.0 if w_mid > 0.2 else (-1.0 if w_mid < -0.2 else 0.0)
            int_sgn += sgn * dt
        dw = seg[-1][1] - seg[0][1]
        x_rows.append([dw, int_w, int_sgn])
        y_vals.append(int_i)
        i += step_idx

    if len(x_rows) < 10:
        return None
    w_dim = 3
    ata = [[sum(r[a] * r[b] for r in x_rows) for b in range(w_dim)] for a in range(w_dim)]
    aty = [sum(r[a] * y for r, y in zip(x_rows, y_vals)) for a in range(w_dim)]
    coeff = solve(ata, aty)
    if coeff is None:
        return None

    preds = [sum(r[k] * coeff[k] for k in range(w_dim)) for r in x_rows]
    errs = [y - p for y, p in zip(y_vals, preds)]
    rmse_i = math.sqrt(sum(e * e for e in errs) / len(errs)) / win_sec
    mean_y = sum(y_vals) / len(y_vals)
    ss_tot = sum((y - mean_y) ** 2 for y in y_vals)
    ss_res = sum(e * e for e in errs)
    r2 = 1.0 - (ss_res / ss_tot) if ss_tot > 1e-12 else 0.0
    return coeff, rmse_i, r2, len(x_rows)


def main() -> int:
    ap = argparse.ArgumentParser(description="拨弹盘模型辨识")
    ap.add_argument("--cur", type=int, default=800, help="开环激励电流 raw（默认 800）")
    ap.add_argument("--dur", type=float, default=1.5, help="加速时长 s（默认 1.5）")
    ap.add_argument("-p", "--sock", default="/tmp/dust.sock", help="IPC 套接字路径")
    ap.add_argument("-l", "--log", default="/tmp/dust.log", help="日志文件路径")
    ap.add_argument("-n", "--dry-run", action="store_true", help="只预览")
    args = ap.parse_args()

    if args.dry_run:
        print(f"[dry-run] cur={args.cur} raw, dur={args.dur}s")
        return 0

    print(f"==> 辨识拨弹盘（激励 {args.cur} raw × {args.dur:.1f}s + 滑行 1.0s）…")
    ipc = IpcSession(args.sock, "feeder_id")
    mark = line_count(args.log)
    try:
        ipc.send("log on ecat_friction")
        time.sleep(0.1)
        ipc.send(f"var set feeder_cur {args.cur}")
        time.sleep(args.dur)
        ipc.send("var set feeder_cur 0")
        time.sleep(1.0)
    finally:
        try:
            ipc.send("var set feeder_cur 0")
            ipc.send("log off ecat_friction")
        except OSError:
            pass
        ipc.close()
    time.sleep(0.15)

    rows = parse_logs(args.log, mark)
    if not rows:
        print("!! 未采到拨弹盘 ecat_friction 数据", file=sys.stderr)
        return 1
    w_peak = max(abs(r[1]) for r in rows)
    i_peak = max(abs(r[2]) for r in rows)
    print(f"    采样 {len(rows)} 帧，峰值输出轴角速度 {w_peak:.2f} rad/s（{w_peak * 9.5493:.1f} RPM），峰值电流 {i_peak:.2f} A")

    res = fit_feeder(rows)
    if res is None:
        print("!! 有效积分窗口不足或矩阵奇异", file=sys.stderr)
        return 1
    (j_kt, b_kt, c_kt), rmse_i, r2, n_win = res
    print(f"    积分最小二乘（{n_win} 窗）：")
    print(f"      J/Kt = {j_kt:.6f} A·s^2/rad")
    print(f"      b/Kt = {b_kt:.6f} A·s/rad")
    print(f"      c/Kt = {c_kt:.6f} A")
    print(f"      等价电流 RMSE = {rmse_i:.4f} A, R^2 = {r2:.5f}")
    if j_kt > 0:
        wn = 30.0
        kp_a = 2.0 * wn * j_kt - b_kt
        ki_a = j_kt * wn * wn
        print(f"    建议 PI（ζ=1.0, ωn={wn:.0f} rad/s，电流单位 A）：kp ≈ {kp_a:.4f}, ki ≈ {ki_a:.4f}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
