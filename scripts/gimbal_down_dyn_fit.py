#!/usr/bin/env python3
"""云台下 pitch 负载模型辨识 —— 阶段 2 积分最小二乘拟合脚本（纯 Python）。

物理模型（关节系；先扣除已注入的重力前馈）：
    tau_net = tau_joint - (gcos * cos(q) + gsin * sin(q))
            = J * q_ddot + b * omega_joint + c * sgn(omega_joint) + d

积分形式（滑窗积分，避开 12-bit omega 量化对二阶差分的放大）：
    ∫ tau_net dt = J * Δω + b * ∫ ω dt + c * ∫ sgn(ω) dt + d * T

用法：
    ./scripts/gimbal_down_dyn_fit.py
    ./scripts/gimbal_down_dyn_fit.py --log /tmp/dust.log --from 1 --win 0.5
"""

import argparse
import math
import re
import sys

FIELD = re.compile(r"(\w+)=(-?[\d.]+)")
ANSI = re.compile(r"\x1b\[[0-9;]*[A-Za-z]")
STATE_PATH = "/tmp/gimbal_down_dyn_state"


def load_state():
    state = {}
    try:
        with open(STATE_PATH, "r", encoding="utf-8") as handle:
            for line in handle:
                key, _, value = line.partition("=")
                if key.strip():
                    state[key.strip()] = value.strip()
    except OSError:
        pass
    return state


def parse_log(path, start):
    """返回 [(t, q_rad, omega_joint, torque_joint, dt)]"""
    samples = []
    t = 0.0
    with open(path, "r", encoding="utf-8", errors="replace") as handle:
        for idx, line in enumerate(handle, start=1):
            if idx < start:
                continue
            line = ANSI.sub("", line)
            if "now=" not in line or "omega=" not in line or "mpos=" in line:
                continue
            fields = {}
            for key, value in FIELD.findall(line):
                try:
                    fields[key] = float(value)
                except ValueError:
                    continue
            if not all(k in fields for k in ("now", "omega", "torque", "dt")):
                continue
            dt = fields["dt"]
            if dt <= 0.0 or dt > 0.05:
                continue
            t += dt
            samples.append((t, math.radians(fields["now"]), -fields["omega"], -fields["torque"], dt))
    return samples


def solve(matrix, vector):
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


def least_squares(rows, targets):
    width = len(rows[0])
    ata = [[sum(r[i] * r[j] for r in rows) for j in range(width)] for i in range(width)]
    aty = [sum(r[i] * y for r, y in zip(rows, targets)) for i in range(width)]
    return solve(ata, aty)


def build_windows(samples, win_sec, gcos, gsin, torque_limit, omega_dead):
    """构造滑窗积分回归量 [Δω, ∫ω dt, ∫sgn(ω) dt, T] 与目标 ∫(τ - τ_g) dt"""
    rows = []
    targets = []
    n = len(samples)
    if n < 20:
        return rows, targets

    step_idx = max(10, int(win_sec * 0.5 / 0.001))
    i = 0
    while i < n:
        t_start = samples[i][0]
        j = i
        while j < n and samples[j][0] - t_start < win_sec:
            j += 1
        if j >= n:
            break

        seg = samples[i:j + 1]
        if any(abs(s[3]) >= torque_limit for s in seg):
            i += step_idx
            continue

        int_tau_net = 0.0
        int_omega = 0.0
        int_sgn = 0.0
        total_t = 0.0

        for k in range(1, len(seg)):
            _, q0, w0, tau0, _ = seg[k - 1]
            _, q1, w1, tau1, dt = seg[k]
            tg0 = gcos * math.cos(q0) + gsin * math.sin(q0)
            tg1 = gcos * math.cos(q1) + gsin * math.sin(q1)
            int_tau_net += 0.5 * ((tau0 - tg0) + (tau1 - tg1)) * dt
            int_omega += 0.5 * (w0 + w1) * dt
            w_mid = 0.5 * (w0 + w1)
            sgn = 1.0 if w_mid > omega_dead else (-1.0 if w_mid < -omega_dead else 0.0)
            int_sgn += sgn * dt
            total_t += dt

        delta_w = seg[-1][2] - seg[0][2]
        if total_t > 0.1:
            rows.append([delta_w, int_omega, int_sgn, total_t])
            targets.append(int_tau_net)

        i += step_idx

    return rows, targets


def main():
    state = load_state()
    parser = argparse.ArgumentParser(description="下 pitch 动态负载模型积分拟合")
    parser.add_argument("-l", "--log", default=state.get("log", "/tmp/dust.log"), help="日志路径")
    parser.add_argument("--from", dest="start", type=int, default=int(state.get("from", "1")), help="起始行号")
    parser.add_argument("--win", type=float, default=0.5, help="积分窗长 s")
    parser.add_argument("--gcos", type=float, default=0.839810, help="已扣重力 cos 系数 N·m")
    parser.add_argument("--gsin", type=float, default=0.051542, help="已扣重力 sin 系数 N·m")
    parser.add_argument("--torque-limit", type=float, default=6.95, help="饱和剔除阈值 N·m")
    parser.add_argument("--omega-dead", type=float, default=0.03, help="符号函数死区 rad/s")
    args = parser.parse_args()

    samples = parse_log(args.log, args.start)
    if len(samples) < 200:
        print(f"有效采样不足（{len(samples)} 帧），请检查日志与行号", file=sys.stderr)
        return 1

    rows, targets = build_windows(samples, args.win, args.gcos, args.gsin, args.torque_limit, args.omega_dead)
    if len(rows) < 10:
        print(f"有效积分窗口只有 {len(rows)} 个（需 >= 10），无法拟合", file=sys.stderr)
        return 1

    coeff = least_squares(rows, targets)
    if coeff is None:
        print("矩阵奇异，激励幅值或频带不足", file=sys.stderr)
        return 1

    preds = [sum(r[k] * coeff[k] for k in range(4)) for r in rows]
    errs = [y - p for y, p in zip(targets, preds)]
    rmse_int = math.sqrt(sum(e * e for e in errs) / len(errs))
    rmse_tau = rmse_int / args.win
    mean_y = sum(targets) / len(targets)
    ss_tot = sum((y - mean_y) ** 2 for y in targets)
    ss_res = sum(e * e for e in errs)
    r2 = 1.0 - (ss_res / ss_tot) if ss_tot > 1e-12 else 0.0

    w_max = max(abs(s[2]) for s in samples)
    q_min = math.degrees(min(s[1] for s in samples))
    q_max = math.degrees(max(s[1] for s in samples))

    print(f"日志：{args.log}（第 {args.start} 行起），总帧数 {len(samples)}，积分窗口 {len(rows)} 个（窗长 {args.win}s）")
    print(f"激励覆盖：角度 [{q_min:.2f}°, {q_max:.2f}°]，最大角速度 {w_max:.3f} rad/s")
    print(f"已扣重力前馈：{args.gcos:.6f}·cos(q) + {args.gsin:.6f}·sin(q)")
    print()
    print("辨识结果（关节系）：")
    print(f"  等效惯量 J_eq = {coeff[0]:.6f} kg·m^2")
    print(f"  黏性摩擦 b    = {coeff[1]:.6f} N·m·s/rad")
    print(f"  库仑摩擦 c    = {coeff[2]:.6f} N·m")
    print(f"  常值残差 d    = {coeff[3]:.6f} N·m")
    print(f"  等价力矩 RMSE ≈ {rmse_tau:.4f} N·m,  R^2 = {r2:.5f}")

    return 0


if __name__ == "__main__":
    sys.exit(main())
