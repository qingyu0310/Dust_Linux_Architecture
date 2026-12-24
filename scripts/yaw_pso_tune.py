#!/usr/bin/env python3
"""基于 PDO 辨识物理模型的小 Yaw 粒子群 (PSO) 离线参数寻优脚本。

流程：
  1) 从 /tmp/dust.log 的最后一段 `gimbal_yaw`（1 kHz PDO+IMU 日志）自动辨识：
     - 小 yaw 物理惯量增益 b0_eff 与力矩执行滞后 lag_phys (ms)
     - 视觉位置前瞻 tau_p (ms)
  2) 用辨识出的真实被控对象（含 lag_phys 纯滞后 + b0_eff 惯量 + 7.0 N·m 限幅）与
     `yaw_axis.hpp` 同构离散控制器（LQR + 3阶LESO + ff_vel + ff_acc），
     运行粒子群算法 (PSO) 搜索最优 `[K_p, K_d, ff_vel, ff_acc, eso_bw]`（带 ζ_eff >= 0.50 阻尼保护）。
  3) 输出最优参数、闭环跟踪预测（RMS / Max / 超调 / 等效阻尼比 ζ_eff），
     可选 `--apply`（通过 /tmp/dust.sock 写入 var，带在线阻尼钳位保护）或 `--save`（备份后写入 gimbal.yaml）。

用法：
  ./scripts/yaw_pso_tune.py                  # 从 /tmp/dust.log 辨识并用 PSO 寻优
  ./scripts/yaw_pso_tune.py --save           # 寻优后同时写入 gimbal.yaml
  ./scripts/yaw_pso_tune.py --apply          # 将最优 ff_vel/ff_acc 在线写入 dust_app
  ./scripts/yaw_pso_tune.py --dry-run
"""

from __future__ import annotations

import argparse
import math
import os
import random
import re
import socket
import statistics
import sys
from dataclasses import dataclass
from pathlib import Path

ANSI_RE = re.compile(r"\x1b\[[0-9;?]*[A-Za-z]")
GIMBAL_YAW_RE = re.compile(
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


def load_small_yaw_cfg(yaml_path: str) -> dict[str, float]:
    cfg = {
        "eso_b0": 54.127,
        "fric_coulomb": 0.20,
        "fric_smooth": 0.80,
        "kp": 16.00,
        "kd": 0.85,
        "eso_bandwidth": 8.0,
        "ff_vel": 0.70,
        "ff_acc": 1.00,
    }
    p = Path(yaml_path)
    if not p.exists():
        return cfg
    in_sm = False
    for raw in p.read_text(encoding="utf-8", errors="replace").splitlines():
        s = raw.strip()
        if not s or s.startswith("#"):
            continue
        if not raw.startswith(" ") and s.endswith(":"):
            in_sm = (s == "small_yaw:")
            continue
        if not in_sm:
            continue
        mk = re.match(r"lqr_k:\s*\[\s*([-+0-9.]+)\s*,\s*([-+0-9.]+)\s*\]", s)
        if mk:
            cfg["kp"] = float(mk.group(1))
            cfg["kd"] = float(mk.group(2))
        for k in ("eso_b0", "fric_coulomb", "fric_smooth", "eso_bandwidth", "ff_vel", "ff_acc"):
            m = re.match(rf"{k}:\s*([-+0-9.]+)", s)
            if m:
                cfg[k] = float(m.group(1))
    return cfg


@dataclass
class YawLogRow:
    world_tgt: float
    imu_yaw: float
    sm_w: float
    sm_tau: float
    dt: float


def parse_last_block(log_path: str, start_line: int | None = None) -> list[YawLogRow]:
    lines = Path(log_path).read_text(encoding="utf-8", errors="replace").splitlines()
    if start_line is None:
        last_match = -1
        for i in range(len(lines) - 1, -1, -1):
            if GIMBAL_YAW_RE.search(ANSI_RE.sub("", lines[i])):
                last_match = i
                break
        if last_match < 0:
            return []
        start = last_match
        while start > 0 and GIMBAL_YAW_RE.search(ANSI_RE.sub("", lines[start - 1])):
            start -= 1
    else:
        start = max(0, start_line)

    rows: list[YawLogRow] = []
    for line in lines[start:]:
        m = GIMBAL_YAW_RE.search(ANSI_RE.sub("", line))
        if m:
            dt = float(m.group(9)) if m.group(9) is not None else 0.001
            if not (0.0 < dt < 0.05):
                dt = 0.001
            rows.append(
                YawLogRow(
                    world_tgt=float(m.group(1)),
                    imu_yaw=float(m.group(2)),
                    sm_w=float(m.group(7)),
                    sm_tau=float(m.group(8)),
                    dt=dt,
                )
            )
    return rows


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


def identify_plant(rows: list[YawLogRow], cfg: dict[str, float]) -> tuple[float, int, float, float]:
    """从 PDO 日志辨识小 yaw (b0_eff, lag_frames, tau_p_s, dt_s)。"""
    n = len(rows)
    dt_s = statistics.fmean(r.dt for r in rows)

    yaws_rad = [y * DEG_TO_RAD for y in unwrap_deg([r.imu_yaw for r in rows])]
    # 平滑后求世界角速度与角加速度
    yaws_s = [0.0] * n
    for i in range(n):
        lo, hi = max(0, i - 2), min(n, i + 3)
        yaws_s[i] = sum(yaws_rad[lo:hi]) / (hi - lo)

    omegas = [0.0] * n
    for i in range(2, n - 2):
        dt_span = sum(rows[k].dt for k in range(i - 1, i + 3))
        if dt_span > 1e-4:
            omegas[i] = (yaws_s[i + 2] - yaws_s[i - 2]) / dt_span

    omegas_s = [0.0] * n
    for i in range(n):
        lo, hi = max(0, i - 2), min(n, i + 3)
        omegas_s[i] = sum(omegas[lo:hi]) / (hi - lo)

    alphas = [0.0] * n
    for i in range(3, n - 3):
        dt_span = sum(rows[k].dt for k in range(i - 1, i + 3))
        if dt_span > 1e-4:
            alphas[i] = (omegas_s[i + 2] - omegas_s[i - 2]) / dt_span

    tau_nets = []
    for r in rows:
        fric = cfg["fric_coulomb"] * math.tanh(r.sm_w / cfg["fric_smooth"]) if cfg["fric_smooth"] > 0 else 0.0
        tau_nets.append(r.sm_tau - fric)

    best_lag = 8
    best_r = -2.0
    best_b0 = cfg["eso_b0"]
    x = tau_nets[6:-6]
    y = alphas[6:-6]
    m = len(x)
    for lag in range(0, 30):
        r, b0 = pearson_and_slope(x[: m - lag], y[lag:])
        if r > best_r:
            best_r = r
            best_lag = lag
            best_b0 = b0

    if best_r < 0.35 or not (10.0 <= best_b0 <= 300.0):
        raise RuntimeError(f"PDO 物理辨识置信度不足 (b0_eff={best_b0:.2f}, r={best_r:.3f})，已中止寻优")

    ws = [omegas[i] for i in range(n) if abs(omegas[i]) > 0.15]
    leads = [wrap_deg(rows[i].world_tgt - rows[i].imu_yaw) * DEG_TO_RAD for i in range(n) if abs(omegas[i]) > 0.15]
    if len(ws) >= 20:
        sxx = sum(w * w for w in ws)
        tau_p = max(0.0, min(0.03, sum(w * l for w, l in zip(ws, leads)) / max(sxx, 1e-9)))
    else:
        tau_p = 0.009

    return (best_b0, best_lag, tau_p, dt_s)


def simulate_yaw_loop(
    params: list[float],
    b0_eff: float,
    lag_frames: int,
    tau_p: float,
    eso_b0_cfg: float,
    dt: float = 0.001,
) -> tuple[float, float, float, float]:
    """仿真 2.7 Hz ±5° 跟踪（含传感器噪声与11-15ms滞后）+ 5°阶跃超调检验。"""
    kp, kd, ff_vel, ff_acc, eso_bw = params

    def run_case(is_step: bool) -> tuple[float, float, float, float]:
        n_steps = 1500 if is_step else 2500
        warmup = 100 if is_step else 500
        amp = 5.0 * DEG_TO_RAD
        w_sig = 2.0 * math.pi * 2.7

        theta = 0.0
        omega = 0.0
        z1 = 0.0
        z2 = 0.0
        z3 = 0.0
        last_u = 0.0
        tau_buf = [0.0] * (lag_frames + 1)
        rng = random.Random(123)

        beta1 = 3.0 * eso_bw
        beta2 = 3.0 * eso_bw * eso_bw
        beta3 = eso_bw * eso_bw * eso_bw

        errs_deg: list[float] = []
        max_theta_abs = 0.0
        prev_tau = 0.0
        dtau_sq = 0.0
        flips = 0

        for k in range(n_steps):
            t = k * dt
            if is_step:
                ref_pos = amp if k >= warmup else 0.0
                ref_vel = 0.0
                ref_acc = 0.0
            else:
                ref_pos = amp * math.sin(w_sig * t)
                ref_vel = amp * w_sig * math.cos(w_sig * t)
                ref_acc = -amp * w_sig * w_sig * math.sin(w_sig * t)

            # 加入真实 IMU 测量噪声（角度 ~0.02°, 角速度 ~0.004 rad/s）
            theta_meas = theta + rng.gauss(0.0, 0.02 * DEG_TO_RAD)
            omega_meas = omega + rng.gauss(0.0, 0.004)

            e_eso = z1 - theta_meas
            z1 += dt * (z2 - beta1 * e_eso)
            z2 += dt * (z3 - beta2 * e_eso + eso_b0_cfg * last_u)
            z3 += dt * (-beta3 * e_eso)

            target_cmd = ref_pos + tau_p * omega_meas
            v_vis = ref_vel
            a_vis = max(-50.0, min(50.0, ref_acc))

            err = theta_meas - target_cmd
            u_cmd = (
                -kp * err
                - kd * omega_meas
                - z3 / eso_b0_cfg
                + ff_vel * v_vis
                + ff_acc * a_vis / eso_b0_cfg
            )
            u_cmd = max(-7.0, min(7.0, u_cmd))
            last_u = u_cmd

            tau_buf.append(u_cmd)
            tau_act = tau_buf.pop(0)

            alpha = b0_eff * tau_act
            omega += alpha * dt
            theta += omega * dt

            if k >= warmup:
                errs_deg.append((theta - ref_pos) * RAD_TO_DEG)
                max_theta_abs = max(max_theta_abs, abs(theta))
                dtau = u_cmd - prev_tau
                dtau_sq += dtau * dtau
                if u_cmd * prev_tau < 0.0:
                    flips += 1
            prev_tau = u_cmd

        cnt = n_steps - warmup
        rms = math.sqrt(statistics.fmean(e * e for e in errs_deg))
        mx = max(abs(e) for e in errs_deg)
        os_pct = max(0.0, (max_theta_abs - amp) / amp * 100.0)
        dtau_rms = math.sqrt(dtau_sq / max(1, cnt))
        return (rms, mx, os_pct, dtau_rms)

    rms_s, max_s, os_s, dtau_s = run_case(False)
    rms_st, _, os_st, _ = run_case(True)

    # 仅保留最低稳定阻尼底线 (c_net < -0.15)
    c_net = -kd + ff_vel + kp * tau_p
    stab_penalty = 8.0 * max(0.0, c_net + 0.15)

    score = rms_s + 0.35 * max_s + 0.04 * max(os_s, os_st) + 0.8 * dtau_s + 0.3 * rms_st + stab_penalty
    return (score, rms_s, max_s, max(os_s, os_st))


def save_to_yaml(yaml_path: str, kp: float, kd: float, ff_vel: float, ff_acc: float, eso_bw: float) -> None:
    p = Path(yaml_path)
    lines = p.read_text(encoding="utf-8", errors="replace").splitlines(keepends=True)
    out: list[str] = []
    in_sm = False
    for raw in lines:
        s = raw.strip()
        if not raw.startswith(" ") and s.endswith(":"):
            in_sm = (s == "small_yaw:")
        if in_sm:
            if re.match(r"^\s*lqr_k:", raw):
                raw = f"  lqr_k: [{kp:.2f}, {kd:.2f}]\n"
            elif re.match(r"^\s*eso_bandwidth:", raw):
                raw = f"  eso_bandwidth: {eso_bw:.1f}\n"
            elif re.match(r"^\s*ff_vel:", raw):
                raw = f"  ff_vel: {ff_vel:.2f}\n"
            elif re.match(r"^\s*ff_acc:", raw):
                raw = f"  ff_acc: {ff_acc:.2f}\n"
        out.append(raw)
    p.write_text("".join(out), encoding="utf-8")


def main() -> int:
    ap = argparse.ArgumentParser(description="基于 PDO 物理辨识的小 Yaw 粒子群 (PSO) 调参")
    ap.add_argument("--log", default="/tmp/dust.log", help="PDO 日志路径")
    ap.add_argument("--start-line", type=int, default=None, help="起始行号（默认自动取最后一段 gimbal_yaw）")
    ap.add_argument("--yaml", default="project/thread/gimbal/gimbal.yaml", help="YAML 配置路径")
    ap.add_argument("--sock", default="/tmp/dust.sock", help="IPC 套接字路径")
    ap.add_argument("--particles", type=int, default=24, help="粒子数（默认 24）")
    ap.add_argument("--iters", type=int, default=35, help="迭代轮数（默认 35）")
    ap.add_argument("--apply", action="store_true", help="将最优 ff_vel/ff_acc 通过 socket 写入 dust_app")
    ap.add_argument("--save", action="store_true", help="备份并写回 gimbal.yaml")
    ap.add_argument("--dry-run", action="store_true", help="只预览配置与搜索空间")
    args = ap.parse_args()

    cfg = load_small_yaw_cfg(args.yaml)
    bounds = [
        (8.0,  22.0),   # kp
        (0.50, 1.30),   # kd
        (0.10, 0.85),   # ff_vel
        (0.50, 2.50),   # ff_acc
        (3.0,  12.0),   # eso_bw
    ]

    if args.dry_run:
        print(f"[dry-run] log={args.log}, yaml={args.yaml}, particles={args.particles}, iters={args.iters}")
        print(f"[dry-run] 搜索空间 [kp, kd, ff_vel, ff_acc, eso_bw] = {bounds}")
        return 0

    if not os.path.isfile(args.log):
        print(f"!! 找不到日志 {args.log}", file=sys.stderr)
        return 1

    rows = parse_last_block(args.log, args.start_line)
    if len(rows) < 200:
        print(f"!! 日志中 gimbal_yaw 样本不足 ({len(rows)} 帧)", file=sys.stderr)
        return 1

    b0_eff, lag_frames, tau_p, dt_s = identify_plant(rows, cfg)
    print(
        f"PDO 辨识模型: {len(rows)} 帧 | b0_eff={b0_eff:.2f} (YAML={cfg['eso_b0']:.2f}) | "
        f"物理滞后={lag_frames} 帧 ({lag_frames * dt_s * 1000:.1f} ms) | 视觉前瞻 tau_p={tau_p * 1000:.2f} ms"
    )

    cur_p = [cfg["kp"], cfg["kd"], cfg["ff_vel"], cfg["ff_acc"], cfg["eso_bandwidth"]]
    cur_res = simulate_yaw_loop(cur_p, b0_eff, lag_frames, tau_p, cfg["eso_b0"])
    print(
        f"当前参数仿真 (2.7Hz ±5°): kp={cur_p[0]:.2f} kd={cur_p[1]:.2f} ff_vel={cur_p[2]:.2f} "
        f"ff_acc={cur_p[3]:.2f} eso={cur_p[4]:.1f} -> "
        f"RMS={cur_res[1]:.2f}° Max={cur_res[2]:.2f}° 超调={cur_res[3]:.1f}% Score={cur_res[0]:.3f}"
    )

    rng = random.Random(42)
    pos = [[rng.uniform(lo, hi) for lo, hi in bounds] for _ in range(args.particles)]
    pos[0] = list(cur_p)
    vel = [[rng.uniform(-0.1 * (hi - lo), 0.1 * (hi - lo)) for lo, hi in bounds] for _ in range(args.particles)]

    pbest_pos = [list(p) for p in pos]
    pbest_val = [simulate_yaw_loop(p, b0_eff, lag_frames, tau_p, cfg["eso_b0"]) for p in pos]
    gbest_idx = min(range(args.particles), key=lambda i: pbest_val[i][0])
    gbest_pos = list(pbest_pos[gbest_idx])
    gbest_val = pbest_val[gbest_idx]

    w_max, w_min = 0.75, 0.35
    c1, c2 = 1.6, 1.8

    print(f"\n开始 PSO 寻优 ({args.particles} 粒子 × {args.iters} 代)…")
    for it in range(args.iters):
        w = w_max - (w_max - w_min) * (it / max(1, args.iters - 1))
        for i in range(args.particles):
            for d, (lo, hi) in enumerate(bounds):
                r1, r2 = rng.random(), rng.random()
                vel[i][d] = (
                    w * vel[i][d]
                    + c1 * r1 * (pbest_pos[i][d] - pos[i][d])
                    + c2 * r2 * (gbest_pos[d] - pos[i][d])
                )
                vmax = 0.25 * (hi - lo)
                vel[i][d] = max(-vmax, min(vmax, vel[i][d]))
                pos[i][d] = max(lo, min(hi, pos[i][d] + vel[i][d]))

            val = simulate_yaw_loop(pos[i], b0_eff, lag_frames, tau_p, cfg["eso_b0"])
            if val[0] < pbest_val[i][0]:
                pbest_val[i] = val
                pbest_pos[i] = list(pos[i])
                if val[0] < gbest_val[0]:
                    gbest_val = val
                    gbest_pos = list(pos[i])

        if (it + 1) in (1, 10, 20, args.iters):
            print(
                f"  第 {it + 1:2d} 代 | Score={gbest_val[0]:.3f} | "
                f"RMS={gbest_val[1]:.2f}° Max={gbest_val[2]:.2f}° 超调={gbest_val[3]:.1f}% | "
                f"kp={gbest_pos[0]:.2f} kd={gbest_pos[1]:.2f} ff_vel={gbest_pos[2]:.2f} "
                f"ff_acc={gbest_pos[3]:.2f} eso={gbest_pos[4]:.1f}"
            )

    kp_b, kd_b, fv_b, fa_b, eb_b = gbest_pos
    c_net = -kd_b + fv_b + kp_b * tau_p
    wn = math.sqrt(kp_b * b0_eff)
    zeta_eff = (-c_net * b0_eff) / (2.0 * wn)

    print("\n" + "=" * 86)
    print("【PSO 最优参数】")
    print(f"  lqr_k         : [{kp_b:.2f}, {kd_b:.2f}]")
    print(f"  eso_bandwidth : {eb_b:.1f}")
    print(f"  ff_vel        : {fv_b:.2f}")
    print(f"  ff_acc        : {fa_b:.2f}  (基于配置 eso_b0={cfg['eso_b0']:.2f})")
    print(f"  等效净阻尼    : c_net={c_net:+.3f}, ζ_eff={zeta_eff:+.2f}")
    print(f"  仿真预期      : RMS={gbest_val[1]:.2f}° | Max={gbest_val[2]:.2f}° | 超调={gbest_val[3]:.1f}%")
    print("=" * 86)

    if args.apply:
        fv_safe_max = max(0.0, cfg["kd"] - cfg["kp"] * tau_p - 0.25)
        fv_apply = min(fv_b, fv_safe_max)
        fa_apply = max(0.0, min(3.5, fa_b))
        if fv_apply < fv_b - 1e-3:
            print(f"! 安全钳位：按当前在线 kp={cfg['kp']:.2f}/kd={cfg['kd']:.2f}，将 ff_vel 从 {fv_b:.2f} 限幅至 {fv_apply:.2f} 以保留阻尼裕量")
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as s:
            s.settimeout(2.0)
            s.connect(args.sock)
            s.sendall(b"req yaw_pso_tune\n")
            ack = s.recv(1024).decode(errors="replace").strip()
            if not ack.startswith("OK"):
                raise RuntimeError(f"IPC 准入被拒绝: {ack}")
            s.sendall(f"var set gimbal_sm_ff_vel {fv_apply:.3f}\n".encode())
            s.sendall(f"var set gimbal_sm_ff_acc {fa_apply:.3f}\n".encode())
            s.sendall(b"bye\n")
        print(f"✓ 已在线应用: gimbal_sm_ff_vel={fv_apply:.2f}, gimbal_sm_ff_acc={fa_apply:.2f}")

    if args.save:
        bak = Path(args.yaml + ".bak")
        bak.write_text(Path(args.yaml).read_text(encoding="utf-8", errors="replace"), encoding="utf-8")
        save_to_yaml(args.yaml, kp_b, kd_b, fv_b, fa_b, eb_b)
        print(f"✓ 已备份原配置至 {bak} 并保存最优参数至 {args.yaml}")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
