#!/usr/bin/env python3
"""云台小 yaw 摩擦与负载模型辨识 —— 拟合脚本（纯 Python）。

日志约定（modules/gimbal/gimbal.cpp 的 gimbal_small_yaw DBG 行）：
    target=... joint=... mpos=... omega=... torque=... st=... dt=...
注意符号对齐：
    joint  : 关节系角度（deg，逆时针为正）
    omega  : PDO 原始角速度（rad/s，direction=-1 → omega_joint = -omega）
    torque : PDO 原始力矩（N·m，direction=-1 → torque_joint = -torque）

分析内容：
    1) 正/反向摩擦统计与起转静摩擦峰值估计；
    2) 滑窗积分最小二乘（水平转动无重力项）：
       ∫ tau_joint dt = J_eq * Δω + b * ∫ ω dt + c * ∫ sgn(ω) dt + d * T

用法：
    ./scripts/gimbal_small_yaw_fit.py
    ./scripts/gimbal_small_yaw_fit.py --log /tmp/dust.log --from 1
"""

import argparse
import math
import re
import statistics
import sys

FIELD = re.compile(r"(\w+)=(-?[\d.]+)")
ANSI = re.compile(r"\x1b\[[0-9;]*[A-Za-z]")
STATE_PATH = "/tmp/gimbal_small_yaw_state"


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


def parse_log(path, start, torque_key):
    """返回 [(t, joint_deg, omega_joint, torque_joint, dt, omega_inertial)]"""
    samples = []
    t = 0.0
    with open(path, "r", encoding="utf-8", errors="replace") as handle:
        for idx, line in enumerate(handle, start=1):
            if idx < start:
                continue
            line = ANSI.sub("", line)
            fields = {}
            for key, value in FIELD.findall(line):
                try:
                    fields[key] = float(value)
                except ValueError:
                    continue
            dt = fields.get("dt", 0.0)
            if dt <= 0.0 or dt > 0.05:
                continue
            if all(k in fields for k in ("sm_j", "sm_w", "sm_tau")):
                t += dt
                omega_inertial = fields["sm_w"] + fields.get("big_w", 0.0)
                samples.append((t, fields["sm_j"], fields["sm_w"], fields["sm_tau"], dt, omega_inertial))
                continue
            if "joint=" in line and "mpos=" in line and "omega=" in line:
                key = torque_key if torque_key in fields else "torque"
                if all(k in fields for k in ("joint", "omega", key)):
                    t += dt
                    samples.append((t, fields["joint"], -fields["omega"], -fields[key], dt, -fields["omega"]))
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


def build_windows(samples, win_sec, torque_limit, omega_dead):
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

        int_tau = 0.0
        int_omega = 0.0
        int_sgn = 0.0
        total_t = 0.0

        for k in range(1, len(seg)):
            _, _, w0, tau0, _, _ = seg[k - 1]
            _, _, w1, tau1, dt, _ = seg[k]
            int_tau += 0.5 * (tau0 + tau1) * dt
            int_omega += 0.5 * (w0 + w1) * dt
            w_mid = 0.5 * (w0 + w1)
            sgn = 1.0 if w_mid > omega_dead else (-1.0 if w_mid < -omega_dead else 0.0)
            int_sgn += sgn * dt
            total_t += dt

        delta_w = seg[-1][5] - seg[0][5]   # 惯性系角速度变化 Δ(sm_w + big_w)
        if total_t > 0.1:
            rows.append([delta_w, int_omega, int_sgn, total_t])
            targets.append(int_tau)

        i += step_idx

    return rows, targets


def main():
    state = load_state()
    parser = argparse.ArgumentParser(description="小 yaw 摩擦与负载模型辨识")
    parser.add_argument("-l", "--log", default=state.get("log", "/tmp/dust.log"), help="日志路径")
    parser.add_argument("--from", dest="start", type=int, default=int(state.get("from", "1")), help="起始行号")
    parser.add_argument("--win", type=float, default=0.15, help="积分窗长 s")
    parser.add_argument("--torque-key", default="tau_out", help="力矩字段（默认 tau_out，无则回退 torque）")
    parser.add_argument("--torque-limit", type=float, default=3.95, help="饱和剔除阈值 N·m")
    parser.add_argument("--omega-dead", type=float, default=0.03, help="符号函数死区 rad/s")
    args = parser.parse_args()

    samples = parse_log(args.log, args.start, args.torque_key)
    if len(samples) < 200:
        print(f"有效采样不足（{len(samples)} 帧），请检查日志与行号", file=sys.stderr)
        return 1

    j_min = min(s[1] for s in samples)
    j_max = max(s[1] for s in samples)
    w_max = max(abs(s[2]) for s in samples)

    pos_low = [s[3] for s in samples if 0.05 < s[2] < 0.35]
    neg_low = [s[3] for s in samples if -0.35 < s[2] < -0.05]
    hold_pts = [abs(s[3]) for s in samples if abs(s[2]) <= 0.03]

    print(f"日志：{args.log}（第 {args.start} 行起），总帧数 {len(samples)}")
    print(f"激励覆盖：关节角 [{j_min:.2f}°, {j_max:.2f}°]，最大角速度 {w_max:.3f} rad/s")
    print()
    print("1) 低速摩擦直测（0.05 < |ω| < 0.35 rad/s）：")
    if pos_low:
        print(f"   正向（逆时针）力矩中位数 : {statistics.median(pos_low):+.4f} N·m（{len(pos_low)} 帧）")
    if neg_low:
        print(f"   负向（顺时针）力矩中位数 : {statistics.median(neg_low):+.4f} N·m（{len(neg_low)} 帧）")
    if hold_pts:
        print(f"   静止保持 |力矩| 95分位    : {sorted(hold_pts)[int(0.95 * len(hold_pts))]:.4f} N·m")

    rows, targets = build_windows(samples, args.win, args.torque_limit, args.omega_dead)
    if len(rows) < 10:
        print(f"\n有效积分窗口只有 {len(rows)} 个，跳过动态模型拟合", file=sys.stderr)
        return 0

    coeff = least_squares(rows, targets)
    if coeff is None:
        print("\n矩阵奇异，动态激励不足", file=sys.stderr)
        return 0

    preds = [sum(r[k] * coeff[k] for k in range(4)) for r in rows]
    errs = [y - p for y, p in zip(targets, preds)]
    rmse_tau = math.sqrt(sum(e * e for e in errs) / len(errs)) / args.win
    mean_y = sum(targets) / len(targets)
    ss_tot = sum((y - mean_y) ** 2 for y in targets)
    ss_res = sum(e * e for e in errs)
    r2 = 1.0 - (ss_res / ss_tot) if ss_tot > 1e-12 else 0.0

    print()
    print(f"2) 负载模型积分最小二乘（{len(rows)} 窗，窗长 {args.win}s）：")
    print(f"   等效惯量 J_eq = {coeff[0]:.6f} kg·m^2")
    print(f"   黏性摩擦 b    = {coeff[1]:.6f} N·m·s/rad")
    print(f"   库仑摩擦 c    = {coeff[2]:.6f} N·m")
    print(f"   常值偏置 d    = {coeff[3]:.6f} N·m")
    print(f"   等价力矩 RMSE ≈ {rmse_tau:.4f} N·m,  R^2 = {r2:.5f}")

    return 0


if __name__ == "__main__":
    sys.exit(main())
