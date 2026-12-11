#!/usr/bin/env python3
"""云台 pitch 关节辨识 —— 拟合 + 诊断脚本（闭环、实际力矩、积分形式、对称摩擦参数化）。

物理模型（关节角系；θ=IMU 俯仰角、ω=电机反馈角速度、τ=电机反馈的实际力矩）：

    τ = J·θ̈ + b·θ̇ + c·sgn(θ̇) + d + gs·sinθ + gc·cosθ

- `c` 是对称库仑摩擦幅值（≥0），`d` 是恒定偏置力矩（重力前馈残差/装配偏差）。
- 早先用 c⁺/c⁻ 两个指示函数的写法在**单方向窗口**下 `∫s⁺ + ∫s⁻ ≡ T` 强共线（实测 corr=1.00），
  会把"摩擦不对称"和"常值偏置"混在一起；改成 c + d 才能分开。
- **不用日志里的 `torque`**：它是控制律输出，减掉重算的控制器恒等于 0。`tau_out` 才是输入。

积分形式（避开 `omega` 12 bit 量化对二阶差分的放大）：

    ∫τ dt = J·Δω + b·∫ω dt + c·∫sgn(ω) dt + d·T + gs·∫sinθ dt + gc·∫cosθ dt

诊断：τ↔ω / τ↔gyro 的滞后扫描（±30 ms）、回归量共线/VIF、窗口稳定性、
残差与状态的相关性、非负约束拟合。

用法：
    ./scripts/gimbal_identify_fit.py
    ./scripts/gimbal_identify_fit.py --windows 10,20,50 --fit-gravity
"""

import argparse
import math
import re
import sys

FIELD = re.compile(r"(\w+)=(-?[\d.]+)")
GYRO = re.compile(r"gyro=(-?[\d.]+)/(-?[\d.]+)/(-?[\d.]+)")
# 日志行前面带编辑层的光标转义（\x1b[2K 擦行、\x1b[7G 定位），不剥掉会和字段名粘成 "7Gtarget=…"
ANSI = re.compile(r"\x1b\[[0-9;]*[A-Za-z]")
STATE_PATH = "/tmp/gimbal_identify_state"


def load_state():
    """读激励脚本留下的状态文件（log=… / from=… / stream=…）"""
    state = dict()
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
    """读日志，返回 [(t, θ_rad, ω, τ_act, gyro_y)]"""
    samples = []
    t = 0.0
    with open(path, "r", encoding="utf-8", errors="replace") as handle:
        for index, line in enumerate(handle, start=1):
            if index < start:
                continue
            line = ANSI.sub("", line)
            if "now=" not in line or "omega=" not in line:
                continue
            fields = dict()
            for key, value in FIELD.findall(line):
                try:
                    fields[key] = float(value)
                except ValueError:
                    continue
            if not all(k in fields for k in ("now", "omega", "dt", torque_key)):
                continue
            gyro = GYRO.search(line)
            gyro_y = float(gyro.group(2)) if gyro else 0.0
            t += fields["dt"]
            samples.append((t, math.radians(fields["now"]), fields["omega"], fields[torque_key], gyro_y))
    return samples


def solve(matrix, vector):
    """高斯消元解线性方程组（避免引 numpy）"""
    n = len(vector)
    augmented = [row[:] + [vector[i]] for i, row in enumerate(matrix)]
    for col in range(n):
        pivot = max(range(col, n), key=lambda r: abs(augmented[r][col]))
        if abs(augmented[pivot][col]) < 1e-12:
            return None
        augmented[col], augmented[pivot] = augmented[pivot], augmented[col]
        for row in range(col + 1, n):
            factor = augmented[row][col] / augmented[col][col]
            for k in range(col, n + 1):
                augmented[row][k] -= factor * augmented[col][k]
    result = [0.0] * n
    for row in range(n - 1, -1, -1):
        acc = augmented[row][n] - sum(augmented[row][k] * result[k] for k in range(row + 1, n))
        result[row] = acc / augmented[row][row]
    return result


def least_squares(rows, targets):
    width = len(rows[0])
    ata = [[sum(r[i] * r[j] for r in rows) for j in range(width)] for i in range(width)]
    aty = [sum(r[i] * y for r, y in zip(rows, targets)) for i in range(width)]
    return solve(ata, aty)


def pearson(a, b):
    if len(a) < 3:
        return 0.0
    ma, mb = sum(a) / len(a), sum(b) / len(b)
    sa = math.sqrt(sum((x - ma) ** 2 for x in a))
    sb = math.sqrt(sum((x - mb) ** 2 for x in b))
    if sa <= 0.0 or sb <= 0.0:
        return 0.0
    return sum((x - ma) * (y - mb) for x, y in zip(a, b)) / (sa * sb)


def lag_scan(reference, target, max_lag):
    """参考序列与目标序列的滞后相关：返回 (最优 lag, 最优相关, lag=0 相关)"""
    best_lag, best_corr, corr0 = 0, -2.0, 0.0
    limit = min(max_lag, len(reference) - 10)
    for lag in range(-limit, limit + 1):
        if lag >= 0:
            a, b = reference[:len(reference) - lag], target[lag:]
        else:
            a, b = reference[-lag:], target[:len(target) + lag]
        n = min(len(a), len(b))
        c = pearson(a[:n], b[:n])
        if lag == 0:
            corr0 = c
        if c > best_corr:
            best_corr, best_lag = c, lag
    return best_lag, best_corr, corr0


def shift_torque(samples, shift):
    """把 τ 相对运动平移 shift 拍：对齐 = 用第 i 拍的运动配第 i+shift 拍的力矩"""
    n = len(samples)
    out = []
    for i in range(n):
        j = min(max(i + shift, 0), n - 1)
        out.append((samples[i][0], samples[i][1], samples[i][2], samples[j][3], samples[i][4]))
    return out


def fit_rmse_at(samples, shift, args):
    """给定对齐量，返回 (RMSE, 窗口数)；用于自动选对齐"""
    data = samples if shift == 0 else shift_torque(samples, shift)
    rows, targets, _ = build_windows(data, args.window, args.omega_min, args.tau_max,
                                     args.fit_gravity, args.gsin, args.gcos)
    if len(rows) < 50:
        return None, len(rows)
    item = fit(rows, targets)
    return (item["rmse"] if item else None), len(rows)


def build_windows(samples, width, omega_min, tau_max, fit_gravity, gsin, gcos):
    """切积分窗口：rows = [Δω, ∫ω, ∫sgn, T, (∫sinθ, ∫cosθ)]"""
    rows, targets, states = [], [], []
    for k in range(len(samples) - width):
        dt_sum = 0.0
        int_tau = int_omg = int_sgn = int_sin = int_cos = 0.0
        for j in range(k, k + width - 1):
            dt = samples[j + 1][0] - samples[j][0]
            if dt <= 0.0:
                continue
            dt_sum += dt
            tau_mid = 0.5 * (samples[j][3] + samples[j + 1][3])
            omg_mid = 0.5 * (samples[j][2] + samples[j + 1][2])
            th_mid = 0.5 * (samples[j][1] + samples[j + 1][1])
            int_tau += tau_mid * dt
            int_omg += omg_mid * dt
            int_sgn += (dt if omg_mid > 0.0 else -dt)
            int_sin += math.sin(th_mid) * dt
            int_cos += math.cos(th_mid) * dt
        if dt_sum <= 0.0:
            continue
        mean_omg = int_omg / dt_sum
        if abs(mean_omg) < omega_min:
            continue
        if max(abs(w[3]) for w in samples[k:k + width]) > tau_max:
            continue
        momentum = samples[k + width - 1][2] - samples[k][2]
        if fit_gravity:
            rows.append([momentum, int_omg, int_sgn, dt_sum, int_sin, int_cos])
        else:
            rows.append([momentum, int_omg, int_sgn, dt_sum])
            int_tau -= gsin * int_sin + gcos * int_cos
        targets.append(int_tau)
        states.append((samples[k][1], mean_omg, momentum / dt_sum))
    return rows, targets, states


def fit(rows, targets):
    """最小二乘 + 残差/标准差/VIF"""
    width = len(rows[0])
    params = least_squares(rows, targets)
    if params is None:
        return None
    residual, worst, errors = 0.0, 0.0, []
    for row, y in zip(rows, targets):
        error = sum(p * x for p, x in zip(params, row)) - y
        residual += error * error
        worst = max(worst, abs(error))
        errors.append(error)
    sigma2 = residual / max(len(rows) - width, 1)
    ata = [[sum(r[i] * r[j] for r in rows) for j in range(width)] for i in range(width)]
    std_error, vif = [], []
    for i in range(width):
        unit = [1.0 if k == i else 0.0 for k in range(width)]
        column = solve([row[:] for row in ata], unit)
        std_error.append(math.sqrt(max(sigma2 * column[i], 0.0)) if column else 0.0)
        vif.append(column[i] * ata[i][i] if column else 0.0)
    return {"params": params, "rmse": math.sqrt(residual / len(rows)), "worst": worst,
            "std": std_error, "vif": vif, "residuals": errors}


def fit_nonnegative(rows, targets):
    """非负约束（J, b, c ≥ 0；d 与重力项不限）：逐次把最负的参数压到 0 再回归"""
    active = list(range(len(rows[0])))
    clamped = []
    while True:
        sub_rows = [[r[i] for i in active] for r in rows]
        sub = least_squares(sub_rows, targets)
        if not sub:
            return None, clamped
        worst_position, worst_value = -1, 0.0
        for position, index in enumerate(active):
            if index <= 2 and sub[position] < worst_value:   # 0=J 1=b 2=c
                worst_position, worst_value = position, sub[position]
        if worst_position < 0:
            full = [0.0] * len(rows[0])
            for position, index in enumerate(active):
                full[index] = sub[position]
            return full, clamped
        clamped.append(active.pop(worst_position))


def main():
    parser = argparse.ArgumentParser(description="云台 pitch 关节辨识（实际力矩 + 积分形式 + 诊断）")
    parser.add_argument("--log", default=None, help="日志文件；省略则读激励脚本留下的状态文件")
    parser.add_argument("--from", dest="start", type=int, default=None, help="起始行号；省略则读状态文件")
    parser.add_argument("--window", type=int, default=10, help="主积分窗口（拍数，默认 10 ≈ 10 ms）")
    parser.add_argument("--windows", default="10,20,50", help="稳定性对比用的窗口列表")
    parser.add_argument("--omega-min", type=float, default=0.5, help="窗口内平均 |ω| 下限 rad/s")
    parser.add_argument("--tau-max", type=float, default=6.9, help="|τ| 超过该值视为饱和，剔除")
    parser.add_argument("--max-lag", type=int, default=30, help="相关性滞后扫描范围 ±ms")
    parser.add_argument("--align", default="auto", help="τ 对齐量（拍）：auto=按拟合残差自动选，或给整数强制")
    parser.add_argument("--align-range", type=int, default=60, help="自动对齐的搜索范围 ±拍")
    parser.add_argument("--holdout", type=float, default=0.0,
                        help="独立验证比例：后 N 比例只验证不拟合（如 0.3）")
    parser.add_argument("--fit-gravity", action="store_true", help="重力系数一起回归（默认按配置固定）")
    parser.add_argument("--gsin", type=float, default=0.041619, help="配置的重力前馈 sin 系数")
    parser.add_argument("--gcos", type=float, default=0.315195, help="配置的重力前馈 cos 系数")
    args = parser.parse_args()

    state = load_state()
    if args.log is None:
        args.log = state.get("log", "/tmp/dust.log")
    if args.start is None:
        args.start = int(state.get("from", 1) or 1)
        print(f"状态文件 {STATE_PATH}：log={args.log} from={args.start}")

    # 扫前若干条数据行判断有没有 tau_out（起始行常常是非数据行）
    torque_key = "torque"
    with open(args.log, "r", encoding="utf-8", errors="replace") as handle:
        seen = 0
        for index, line in enumerate(handle, start=1):
            if index < args.start or "now=" not in line:
                continue
            seen += 1
            if "tau_out=" in line:
                torque_key = "tau_out"
                break
            if seen >= 20:
                break
    if torque_key != "tau_out":
        print("!! 日志里没有 tau_out（实际力矩），退回 torque：残差恒为零，结果无意义")

    samples = parse_log(args.log, args.start, torque_key)
    if len(samples) < 200:
        print(f"!! 样本太少（{len(samples)} 条）：{args.log} 第 {args.start} 行之后没有数据行", file=sys.stderr)
        return 2

    # ---------- [0] 力矩对齐：按拟合残差挑 τ 的平移量 ----------
    align_shift = 0
    if args.align != "none":
        if args.align != "auto":
            align_shift = int(args.align)
            print(f"[0] 力矩对齐：按参数强制 shift={align_shift:+d} 拍")
        else:
            span = args.align_range
            coarse = list(range(-span, span + 1, 5))
            best = None
            for shift in coarse:
                rmse, count = fit_rmse_at(samples, shift, args)
                if rmse is not None and (best is None or rmse < best[1]):
                    best = (shift, rmse)
            if best is None:
                print("[0] 力矩对齐：所有 shift 都拟合失败，保持 0")
            else:
                fine = range(max(best[0] - 5, -span), min(best[0] + 5, span) + 1)
                for shift in fine:
                    rmse, count = fit_rmse_at(samples, shift, args)
                    if rmse is not None and rmse < best[1]:
                        best = (shift, rmse)
                align_shift = best[0]
                rmse0, _ = fit_rmse_at(samples, 0, args)
                print(f"[0] 力矩对齐：最佳 shift={align_shift:+d} 拍，RMSE {best[1]:.5f}"
                      f"（未对齐 {rmse0:.5f}）" if rmse0 else f"[0] 力矩对齐：最佳 shift={align_shift:+d} 拍")
                samples = shift_torque(samples, align_shift)

    # ---------- [1] 时序对齐（τ 对 ω / 对 gyro_y）----------
    tau_series = [s[3] for s in samples]
    for name, index in (("ω(电机)", 2), ("gyro_y(IMU)", 4)):
        reference = [s[index] for s in samples]
        best_lag, best_corr, corr0 = lag_scan(tau_series, reference, args.max_lag)
        print(f"[1] τ ↔ {name:<11}: 最优 lag={best_lag:+d} ms（{best_corr:+.3f}），lag=0 时 {corr0:+.3f}")

    # ---------- [2] 主窗口参数 + 共线/VIF ----------
    rows, targets, states = build_windows(samples, args.window, args.omega_min, args.tau_max,
                                          args.fit_gravity, args.gsin, args.gcos)
    if len(rows) < 50:
        print(f"!! 可用窗口太少（{len(rows)}）：轴可能一直没动", file=sys.stderr)
        return 2
    result = fit(rows, targets)
    if result is None:
        print("!! 回归矩阵奇异", file=sys.stderr)
        return 2

    labels = ["Δω", "∫ω", "∫sgn", "T"] + (["∫sinθ", "∫cosθ"] if args.fit_gravity else [])
    print(f"[2] 窗口 {len(rows)} 个（积分 {args.window} 拍）；共线检查：")
    risky = 0
    for i in range(len(labels)):
        for j in range(i + 1, len(labels)):
            ci = pearson([r[i] for r in rows], [r[j] for r in rows])
            if abs(ci) > 0.8:
                print(f"    corr({labels[i]}, {labels[j]}) = {ci:+.2f}  ← 强共线")
                risky += 1
    if risky == 0:
        print("    无 |corr| > 0.8 的回归量对")
    print("    VIF: " + ", ".join(f"{labels[i]}={result['vif'][i]:.1f}" for i in range(len(labels))))

    # ---------- [3] 窗口稳定性 ----------
    print("[3] 窗口稳定性（J / b / c / d / RMSE）：")
    for width in [int(x) for x in args.windows.split(",") if x.strip()]:
        r, y, _ = build_windows(samples, width, args.omega_min, args.tau_max,
                                args.fit_gravity, args.gsin, args.gcos)
        if len(r) < 50:
            print(f"    {width:3d} 拍：窗口太少（{len(r)}）")
            continue
        item = fit(r, y)
        if item is None:
            continue
        p = item["params"]
        print(f"    {width:3d} 拍：J={p[0]:+.6f} b={p[1]:+.4f} c={p[2]:+.4f} d={p[3]:+.4f} RMSE={item['rmse']:.5f}")

    # ---------- [4] 残差与状态的相关性 ----------
    res = result["residuals"]
    print("[4] 残差相关性："
          f" corr(res,θ)={pearson(res, [s[0] for s in states]):+.2f}"
          f" corr(res,ω)={pearson(res, [s[1] for s in states]):+.2f}"
          f" corr(res,θ̈)={pearson(res, [s[2] for s in states]):+.2f}")
    print("    （与 θ 明显相关 = 重力项没配准；与 ω 相关 = 摩擦形式不对；与 θ̈ 相关 = 惯量没抓住）")

    # ---------- [5] 非负约束 ----------
    constrained, clamped = fit_nonnegative(rows, targets)
    if constrained:
        note = f"；被压到 0：{[labels[i] for i in clamped]}" if clamped else "；无需压 0"
        print(f"[5] 非负约束：J={constrained[0]:+.6f} b={constrained[1]:+.4f} "
              f"c={constrained[2]:+.4f} d={constrained[3]:+.4f}{note}")

    # ---------- [6] 主结果 ----------
    p = result["params"]
    e = result["std"]
    print()
    print("主结果（模型 τ = J·θ̈ + b·θ̇ + c·sgn(θ̇) + d + 重力）")
    print(f"  惯量 J  = {p[0]:+.6f} ± {e[0]:.6f} N·m·s²/rad")
    print(f"  黏性 b  = {p[1]:+.6f} ± {e[1]:.6f} N·m·s/rad")
    print(f"  库仑 c  = {p[2]:+.6f} ± {e[2]:.6f} N·m（对称幅值）")
    print(f"  偏置 d  = {p[3]:+.6f} ± {e[3]:.6f} N·m（常值，重力前馈残差等）")
    if args.fit_gravity:
        print(f"  重力 gs/gc = {p[4]:+.6f} / {p[5]:+.6f}")
    print(f"  积分残差 RMSE = {result['rmse']:.5f} N·m·s，最大 {result['worst']:.5f}")

    # ---------- [6] 独立验证：前段拟合、后段只验证 ----------
    if args.holdout > 0.0:
        split = int(len(rows) * (1.0 - args.holdout))
        if split < 100 or len(rows) - split < 50:
            print("[6] 独立验证：窗口数不足，跳过")
            return 0
        train = fit(rows[:split], targets[:split])
        if train is None:
            print("[6] 独立验证：训练段拟合失败")
            return 0
        tp = train["params"]
        errors = []
        for row, y in zip(rows[split:], targets[split:]):
            errors.append(sum(pp * x for pp, x in zip(tp, row)) - y)
        rmse_val = math.sqrt(sum(e * e for e in errors) / len(errors))
        chunk = max(len(errors) // 4, 1)
        per_chunk = []
        for start in range(0, len(errors), chunk):
            part = errors[start:start + chunk]
            if part:
                per_chunk.append(math.sqrt(sum(e * e for e in part) / len(part)))
        print()
        print(f"[6] 独立验证：训练 {split} 窗 / 验证 {len(errors)} 窗（后 {args.holdout * 100:.0f}%，未参与拟合）")
        print(f"    训练参数：J={tp[0]:+.6f} b={tp[1]:+.4f} c={tp[2]:+.4f} d={tp[3]:+.4f}")
        print(f"    验证 RMSE = {rmse_val:.5f} N·m·s（训练 {train['rmse']:.5f}，比值 {rmse_val / max(train['rmse'], 1e-12):.2f}）")
        print("    验证段分段 RMSE: " + ", ".join(f"{x:.5f}" for x in per_chunk))
        print("    判读：比值 ≈1 = 模型能外推；明显 >1 = 验证段有训练段没覆盖的运动状态")
    return 0


if __name__ == "__main__":
    sys.exit(main())
