#!/usr/bin/env python3
"""云台下 pitch 重力补偿 —— 阶段 1 准静态拟合脚本（双向均值消静摩擦，纯 Python）。

日志约定（modules/gimbal/gimbal.cpp 的 gimbal_pitch_down DBG 行）：
    target=... now=... omega=... torque=... dt=...
注意符号对齐：
    now    : 关节系角度（deg）
    omega  : PDO 原始角速度（rad/s，与关节系相反 → omega_joint = -omega）
    torque : PDO 原始力矩（N·m，与关节系相反 → torque_joint = -torque）

通过 target 变化方向区分“上行接近”与“下行接近”，对同一角度箱分别求上/下行中位数再取平均，
抵消正反向静/库仑摩擦迟滞后再拟合：
    tau_g(q) = gc * cos(q) + gs * sin(q) + c0

用法：
    ./scripts/gimbal_down_fit.py
    ./scripts/gimbal_down_fit.py --log /tmp/dust.log --from 1
"""

import argparse
import math
import re
import statistics
import sys

FIELD = re.compile(r"(\w+)=(-?[\d.]+)")
ANSI = re.compile(r"\x1b\[[0-9;]*[A-Za-z]")
STATE_PATH = "/tmp/gimbal_down_state"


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
    """返回 [(now_deg, q_rad, omega_joint, torque_joint, approach_dir)]"""
    samples = []
    prev_target = None
    approach_dir = 0  # +1 上行接近，-1 下行接近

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
            if not all(k in fields for k in ("target", "now", "omega", "torque")):
                continue

            target = fields["target"]
            if prev_target is not None:
                if target > prev_target + 0.01:
                    approach_dir = 1
                elif target < prev_target - 0.01:
                    approach_dir = -1
            prev_target = target

            now_deg = fields["now"]
            q_rad = math.radians(now_deg)
            omega_joint = -fields["omega"]
            torque_joint = -fields["torque"]

            # 若 target 尚未变化，辅助用角速度方向判定
            d = approach_dir
            if d == 0:
                if omega_joint > 0.02:
                    d = 1
                elif omega_joint < -0.02:
                    d = -1

            samples.append((now_deg, q_rad, omega_joint, torque_joint, d))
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


def metrics(rows, targets, coeff):
    preds = [sum(r[i] * coeff[i] for i in range(len(coeff))) for r in rows]
    errs = [y - p for y, p in zip(targets, preds)]
    rmse = math.sqrt(sum(e * e for e in errs) / len(errs))
    max_err = max(abs(e) for e in errs)
    mean_y = sum(targets) / len(targets)
    ss_tot = sum((y - mean_y) ** 2 for y in targets)
    ss_res = sum(e * e for e in errs)
    r2 = 1.0 - (ss_res / ss_tot) if ss_tot > 1e-12 else 0.0
    return rmse, max_err, r2


def main():
    state = load_state()
    parser = argparse.ArgumentParser(description="下 pitch 准静态重力补偿拟合（双向均值）")
    parser.add_argument("-l", "--log", default=state.get("log", "/tmp/dust.log"), help="日志路径")
    parser.add_argument("--from", dest="start", type=int, default=int(state.get("from", "1")), help="起始行号")
    parser.add_argument("--omega-max", type=float, default=0.08, help="准静态角速度阈值 rad/s")
    parser.add_argument("--torque-limit", type=float, default=6.95, help="剔除饱和帧阈值 N·m")
    parser.add_argument("--bin-deg", type=float, default=2.0, help="角度分箱宽度 deg")
    parser.add_argument("--min-dir-pts", type=int, default=20, help="单方向最少样本数")
    args = parser.parse_args()

    samples = parse_log(args.log, args.start)
    if not samples:
        print(f"未在 {args.log}（第 {args.start} 行起）找到采样", file=sys.stderr)
        return 1

    quasi = [
        s for s in samples
        if abs(s[2]) <= args.omega_max and abs(s[3]) < args.torque_limit and s[4] != 0
    ]
    if len(quasi) < 40:
        print(f"准静态样本不足（总 {len(samples)}，过滤后 {len(quasi)}）", file=sys.stderr)
        return 1

    # 按角度分箱，箱内区分上行 (+1) 与下行 (-1)
    bins = {}
    for now_deg, q_rad, _, tau, d in quasi:
        b = round(now_deg / args.bin_deg) * args.bin_deg
        entry = bins.setdefault(b, {"up": [], "down": [], "q": []})
        entry["q"].append(q_rad)
        if d > 0:
            entry["up"].append(tau)
        else:
            entry["down"].append(tau)

    paired = []
    for ang_deg, entry in sorted(bins.items()):
        if len(entry["up"]) >= args.min_dir_pts and len(entry["down"]) >= args.min_dir_pts:
            t_up = statistics.median(entry["up"])
            t_dn = statistics.median(entry["down"])
            t_mid = 0.5 * (t_up + t_dn)
            f_half = 0.5 * (t_up - t_dn)
            q_mean = sum(entry["q"]) / len(entry["q"])
            paired.append((ang_deg, q_mean, t_up, t_dn, t_mid, f_half, len(entry["up"]), len(entry["down"])))

    if len(paired) < 4:
        print(f"同时含上/下行数据的角度箱仅 {len(paired)} 个（需 >= 4），无法双向拟合", file=sys.stderr)
        return 1

    rows_3 = [[math.cos(p[1]), math.sin(p[1]), 1.0] for p in paired]
    rows_2 = [[math.cos(p[1]), math.sin(p[1])] for p in paired]
    targets = [p[4] for p in paired]

    c3 = least_squares(rows_3, targets)
    c2 = least_squares(rows_2, targets)
    if c3 is None or c2 is None:
        print("矩阵奇异，拟合失败", file=sys.stderr)
        return 1

    rmse3, max3, r2_3 = metrics(rows_3, targets, c3)
    rmse2, max2, r2_2 = metrics(rows_2, targets, c2)
    fric_med = statistics.median(abs(p[5]) for p in paired)

    print(f"日志：{args.log}（第 {args.start} 行起）")
    print(f"样本统计：总计 {len(samples)} 帧 → 准静态 {len(quasi)} 帧 → 双向配对 {len(paired)} 个角度箱（{paired[0][0]:.1f}° ~ {paired[-1][0]:.1f}°）")
    print(f"估计静/库仑摩擦半带宽中位数：约 {fric_med:.4f} N·m")
    print()
    print("模型 A（含偏置项）：tau_g(q) = gc*cos(q) + gs*sin(q) + c0")
    print(f"  gc = {c3[0]: .6f} N·m,  gs = {c3[1]: .6f} N·m,  c0 = {c3[2]: .6f} N·m")
    print(f"  RMSE = {rmse3:.4f} N·m,  最大误差 = {max3:.4f} N·m,  R^2 = {r2_3:.5f}")
    print()
    print("模型 B（无偏置项，推荐外推更稳）：tau_g(q) = gc*cos(q) + gs*sin(q)")
    print(f"  gc = {c2[0]: .6f} N·m,  gs = {c2[1]: .6f} N·m")
    print(f"  RMSE = {rmse2:.4f} N·m,  最大误差 = {max2:.4f} N·m,  R^2 = {r2_2:.5f}")
    print()
    print("双向对照（关节系）：")
    print("   角度(deg)    上行(N·m)    下行(N·m)    双向均值    模型B预测    残差(B)    N_up/N_dn")
    for p, row in zip(paired, rows_2):
        ang_deg, _, t_up, t_dn, t_mid, _, n_up, n_dn = p
        pred_b = c2[0] * row[0] + c2[1] * row[1]
        print(f"   {ang_deg:8.1f}    {t_up:9.4f}    {t_dn:9.4f}    {t_mid:8.4f}    {pred_b:9.4f}    {t_mid - pred_b:7.4f}    {n_up:4d}/{n_dn:<4d}")

    return 0


if __name__ == "__main__":
    sys.exit(main())
