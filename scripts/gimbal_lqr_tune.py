#!/usr/bin/env python3
"""云台 pitch 轴 LQR + ESO 调参器（离线仿真，不动电机）。

被控对象用实测辨识参数（±20° 闭环辨识、独立验证通过）：

    J·θ̈ = τ − b·θ̇ − c·sgn(θ̇) − d − (gs·sinθ + gc·cosθ)

    J=0.003483 N·m·s²/rad, b=0.02043 N·m·s/rad, c=0.1328 N·m, d=0.0180 N·m

控制结构（与 doc/云台四元数LQR_ESO控制规划.md 一致，单轴版）：

    x = [θerr, ω]；LQR: τ_lqr = −K·x
    ESO: 3 阶 LESO，带宽参数化 β=(3ωo, 3ωo², ωo³)，b0 = 1/J
    τ = clamp(τ_lqr + τ重力前馈 − ẑ₃/b0, ±τ_max)

用法：
    ./scripts/gimbal_lqr_tune.py                 # 交互式：拖滑条看响应
    ./scripts/gimbal_lqr_tune.py --plot qrw      # 交互式：Q/R 扫描曲线（看趋势）
    ./scripts/gimbal_lqr_tune.py --save /tmp/a.png --qa 200 --qw 5 --r 1 --wo 30   # 出图 + 打印指标
"""

import argparse
import math

import numpy as np

# ---------------- 实测模型 ----------------
J = 0.003483          # kg·m²（N·m·s²/rad）
B_VISC = 0.02043      # N·m·s/rad
C_COUL = 0.1328       # N·m（对称库仑）
D_OFF = 0.0180        # N·m（常值偏置）
G_SIN, G_COS = 0.041619, 0.315195
TAU_MAX = 7.0
DT = 0.001
OMEGA_Q = 0.0146484375  # 电机角速度 12 bit 量化
TAU_Q = 0.01            # 力矩打印/指令分辨率


def lqr_gain(a, b, q, r, iterations=800):
    """离散 LQR：DARE 值迭代，返回 K（1×2）与 P"""
    p = q.copy()
    for _ in range(iterations):
        btp = b.T @ p
        s = r + btp @ b
        k = np.linalg.solve(s, btp @ a)
        p_next = a.T @ p @ a - a.T @ p @ b @ k + q
        if np.max(np.abs(p_next - p)) < 1e-14:
            p = p_next
            break
        p = p_next
    btp = b.T @ p
    k = np.linalg.solve(r + btp @ b, btp @ a)
    return k, p


def discretize(a, b, dt):
    """二阶 Taylor 离散化"""
    ad = np.eye(2) + a * dt + (a @ a) * dt * dt / 2.0
    bd = (np.eye(2) * dt + (a @ a) * dt * dt / 2.0) @ b
    return ad, bd


def design(qa, qw, r, wo):
    """按 Q=diag(qa,qw)、R=r、ESO 带宽 wo 设计 LQR 增益与观测器系数"""
    a = np.array([[0.0, 1.0], [0.0, -B_VISC / J]])
    b = np.array([[0.0], [1.0 / J]])
    q = np.diag([qa, qw])
    ad, bd = discretize(a, b, DT)
    k, _ = lqr_gain(ad, bd, q, np.array([[r]]))
    beta = np.array([3.0 * wo, 3.0 * wo * wo, wo ** 3])
    closed = ad - bd @ k
    poles = np.linalg.eigvals(closed)
    return k.ravel(), beta, poles, ad, bd


def simulate(qa, qw, r, wo, target_deg, duration, disturb=None, delay_steps=1, noise=True):
    """闭环仿真；返回 dict（时间、角度、力矩、ESO 扰动估计、指标）"""
    k, beta, poles, ad, bd = design(qa, qw, r, wo)
    b0 = 1.0 / J

    theta = 0.0
    omega = 0.0
    z1, z2, z3 = 0.0, 0.0, 0.0
    target = math.radians(target_deg)

    steps = int(duration / DT)
    history = {"t": [], "theta": [], "target": [], "tau": [], "z3": [], "omega": []}
    tau_pipe = [0.0] * max(delay_steps, 1)
    steps_to_peak = None

    for i in range(steps):
        t = i * DT

        # ---- 量测（带量化）----
        y = theta
        if noise:
            y = round(y / math.radians(0.01)) * math.radians(0.01)     # 角度打印精度 0.01°
            omega_meas = round(omega / OMEGA_Q) * OMEGA_Q
        else:
            omega_meas = omega

        # ---- ESO ----
        error = y - z1
        z1 += DT * (z2 + beta[0] * error)
        z2 += DT * (z3 + beta[1] * error + b0 * tau_pipe[-1])
        z3 += DT * (beta[2] * error)

        # ---- LQR + 重力前馈 + 扰动补偿 ----
        e_theta = theta - target
        tau_lqr = -(k[0] * e_theta + k[1] * omega_meas)
        # ESO 的 ẑ₃ 已包含重力/摩擦/偏置，直接用它抵消；再叠重力前馈会双补偿
        # （实测过：双补偿会留下 gravity_ff/K0 的稳态误差，1.88° @10° 阶跃）
        tau_cmd = tau_lqr - z3 / b0
        if disturb is not None and t >= disturb[0]:
            tau_cmd += 0.0                     # 扰动是外力，不加在指令上
        tau_cmd = max(-TAU_MAX, min(TAU_MAX, tau_cmd))
        if noise:
            tau_cmd = round(tau_cmd / TAU_Q) * TAU_Q

        # ---- 力矩环延迟 ----
        tau_act = tau_pipe.pop(0)
        tau_pipe.append(tau_cmd)

        # ---- 被控对象 ----
        friction = math.copysign(C_COUL, omega) if abs(omega) > 1e-6 else 0.0
        gravity = G_SIN * math.sin(theta) + G_COS * math.cos(theta)
        dist = 0.0
        if disturb is not None and t >= disturb[0]:
            dist = disturb[1]
        acc = (tau_act - B_VISC * omega - friction - D_OFF - gravity + dist) / J
        omega += acc * DT
        theta += omega * DT

        history["t"].append(t)
        history["theta"].append(math.degrees(theta))
        history["target"].append(target_deg)
        history["tau"].append(tau_act)
        history["z3"].append(z3)
        history["omega"].append(omega)

    # ---- 指标 ----
    th = np.array(history["theta"])
    tau_hist = np.array(history["tau"])
    settle_window = th[-int(0.2 / DT):]
    metrics = {
        "peaked_deg": float(np.max(np.abs(th - target_deg))),
        "overshoot_pct": (float(max(0.0, (np.max(th) - target_deg) / abs(target_deg) * 100.0))
                          if abs(target_deg) > 0.1 else 0.0),
        "rise_ms": None,
        "settle_deg": float(np.max(np.abs(settle_window - target_deg))),
        "peak_torque": float(np.max(np.abs(tau_hist))),
        "poles": poles,
        "k": k.ravel(),
        "beta": beta,
    }
    if target_deg > 0:
        reached_10 = np.argmax(th >= 0.1 * target_deg)
        reached_90 = np.argmax(th >= 0.9 * target_deg)
        if th[reached_10] >= 0.1 * target_deg and th[reached_90] >= 0.9 * target_deg:
            metrics["rise_ms"] = float((reached_90 - reached_10) * DT * 1000.0)
    return history, metrics


def print_metrics(metrics, target_deg):
    print(f"目标 {target_deg:+.1f}°：峰值偏差 {metrics['peaked_deg']:.2f}°，超调 {metrics['overshoot_pct']:.1f}%，"
          f"上升时间 {metrics['rise_ms'] if metrics['rise_ms'] is not None else float('nan'):.0f} ms，"
          f"末段稳态误差 {metrics['settle_deg']:.3f}°，力矩峰值 {metrics['peak_torque']:.2f} N·m")
    k, beta = metrics["k"], metrics["beta"]
    print(f"  LQR K = [{k[0]:+.3f}, {k[1]:+.4f}]")
    print(f"  ESO β = [{beta[0]:.1f}, {beta[1]:.1f}, {beta[2]:.0f}]，b0 = 1/J = {1.0/J:.1f}")
    mags = np.abs(metrics["poles"])
    print(f"  闭环极点 |z| = {mags[0]:.4f}, {mags[1]:.4f}" + ("  ← 不稳定！" if max(mags) >= 1.0 else ""))
    print("  可直接粘进配置：")
    print(f"    constexpr float kLqrK[2]  = {{{k[0]:.6f}f, {k[1]:.6f}f}};")
    print(f"    constexpr float kEsoBeta[3] = {{{beta[0]:.3f}f, {beta[1]:.3f}f, {beta[2]:.3f}f}};")
    print(f"    constexpr float kEsoB0    = {1.0/J:.3f}f;   // 1/J")


def choose_backend(save):
    """选后端：出图用 Agg；交互优先 Qt（PyQt5 已装），其次 Tk，全失败则退回 Agg 并提示"""
    import matplotlib
    if save:
        matplotlib.use("Agg")
        return "Agg"
    for name in ("QtAgg", "TkAgg", "Qt5Agg", "GTK3Agg"):
        try:
            matplotlib.use(name, force=True)
            import matplotlib.pyplot as plt
            figure = plt.figure()
            plt.close(figure)
            return name
        except Exception:
            continue
    matplotlib.use("Agg")
    return "Agg"


def interactive():
    """滑条交互：Q 角度项、Q 速度项、R、ESO 带宽"""
    import matplotlib.pyplot as plt
    from matplotlib.widgets import Slider

    fig, axes = plt.subplots(2, 2, figsize=(12, 7))
    fig.subplots_adjust(left=0.09, bottom=0.28, hspace=0.35, wspace=0.25)
    ax_step, ax_dist, ax_pole, ax_torque = axes[0][0], axes[0][1], axes[1][0], axes[1][1]

    state = {"qa": 200.0, "qw": 5.0, "r": 1.0, "wo": 30.0}

    def redraw(_=None):
        hist, met = simulate(state["qa"], state["qw"], state["r"], state["wo"], 10.0, 1.5)
        ax_step.clear()
        ax_step.plot(hist["t"], hist["theta"], label="θ")
        ax_step.plot(hist["t"], hist["target"], "--", label="target")
        ax_step.set_title(f"step 10deg: overshoot {met['overshoot_pct']:.0f}% rise {met['rise_ms'] or 0:.0f} ms")
        ax_step.legend(fontsize=8)
        ax_step.grid(alpha=0.3)

        hist2, met2 = simulate(state["qa"], state["qw"], state["r"], state["wo"], 0.0, 1.5, disturb=(0.8, 0.15))
        ax_dist.clear()
        ax_dist.plot(hist2["t"], hist2["theta"], "C1", label="theta (disturb 0.15 Nm @0.8s)")
        ax_dist.plot(hist2["t"], np.array(hist2["z3"]) / (1.0 / J), "C2", alpha=0.7, label="ESO disturbance estimate")
        ax_dist.set_title(f"disturbance: settle err {met2['settle_deg']:.2f} deg")
        ax_dist.legend(fontsize=8)
        ax_dist.grid(alpha=0.3)

        ax_pole.clear()
        ax_pole.axhline(0, color="k", lw=0.5)
        ax_pole.axvline(0, color="k", lw=0.5)
        circle = plt.Circle((0, 0), 1.0, fill=False, ls="--", color="gray")
        ax_pole.add_patch(circle)
        for pole in met["poles"]:
            ax_pole.plot(pole.real, pole.imag, "x", ms=10)
        ax_pole.set_xlim(-1.3, 1.3)
        ax_pole.set_ylim(-1.3, 1.3)
        ax_pole.set_aspect("equal")
        ax_pole.set_title(f"closed-loop poles |z|max={max(abs(met['poles'])):.4f}")
        ax_pole.grid(alpha=0.3)

        ax_torque.clear()
        ax_torque.plot(hist["t"], hist["tau"], label="tau")
        ax_torque.axhline(TAU_MAX, ls="--", color="gray", lw=0.8)
        ax_torque.axhline(-TAU_MAX, ls="--", color="gray", lw=0.8)
        ax_torque.set_title(f"torque (peak {met['peak_torque']:.2f} / limit {TAU_MAX} Nm)")
        ax_torque.legend(fontsize=8)
        ax_torque.grid(alpha=0.3)

        fig.canvas.draw_idle()
        print("-" * 66)
        print_metrics(met, 10.0)

    axes_slider = [
        plt.axes([0.12, 0.19, 0.55, 0.03]),
        plt.axes([0.12, 0.14, 0.55, 0.03]),
        plt.axes([0.12, 0.09, 0.55, 0.03]),
        plt.axes([0.12, 0.04, 0.55, 0.03]),
    ]
    sliders = [
        Slider(axes_slider[0], "Q_θ (log)", 0.0, 6.0, valinit=math.log10(state["qa"])),
        Slider(axes_slider[1], "Q_ω (log)", -1.0, 3.0, valinit=math.log10(state["qw"])),
        Slider(axes_slider[2], "R (log)  ", -3.0, 3.0, valinit=math.log10(state["r"])),
        Slider(axes_slider[3], "ωo rad/s ", 5.0, 200.0, valinit=state["wo"]),
    ]

    def on_change(_):
        state["qa"] = 10 ** sliders[0].val
        state["qw"] = 10 ** sliders[1].val
        state["r"] = 10 ** sliders[2].val
        state["wo"] = sliders[3].val
        redraw()

    for slider in sliders:
        slider.on_changed(on_change)

    redraw()
    plt.show()


def sweep_plot():
    """Q/R 单参数扫描：看趋势比拖滑条更直观"""
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(1, 3, figsize=(13, 4))
    ratios = np.logspace(-2, 2, 25)

    def scan(key, values):
        rows = []
        for value in values:
            params = {"qa": 200.0, "qw": 5.0, "r": 1.0, "wo": 30.0}
            params[key] = value
            _, met = simulate(params["qa"], params["qw"], params["r"], params["wo"], 10.0, 1.2)
            rows.append((value, met))
        return rows

    for ax, key, label in zip(axes, ["qa", "qw", "r"], ["Q_θ", "Q_ω", "R"]):
        rows = scan(key, ratios * {"qa": 200.0, "qw": 5.0, "r": 1.0}[key])
        ax.plot([r[0] for r in rows], [r[1]["overshoot_pct"] for r in rows], label="overshoot %")
        ax.plot([r[0] for r in rows], [r[1]["peak_torque"] for r in rows], label="peak torque Nm")
        ax.plot([r[0] for r in rows], [r[1]["settle_deg"] for r in rows], label="steady err deg")
        ax.set_xscale("log")
        ax.set_xlabel(label)
        ax.set_title(f"{label} sweep")
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8)
    plt.tight_layout()


def main():
    parser = argparse.ArgumentParser(description="云台 pitch LQR+ESO 调参（离线仿真）")
    parser.add_argument("--plot", choices=["interactive", "qrw"], default="interactive")
    parser.add_argument("--qa", type=float, default=200.0, help="Q 角度项")
    parser.add_argument("--qw", type=float, default=5.0, help="Q 速度项")
    parser.add_argument("--r", type=float, default=1.0, help="R")
    parser.add_argument("--wo", type=float, default=30.0, help="ESO 带宽 rad/s")
    parser.add_argument("--target", type=float, default=10.0, help="阶跃目标（度）")
    parser.add_argument("--save", default=None, help="把阶跃响应存成 PNG（不弹窗）")
    args = parser.parse_args()

    if args.save:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        history, metrics = simulate(args.qa, args.qw, args.r, args.wo, args.target, 1.5)
        history2, metrics2 = simulate(args.qa, args.qw, args.r, args.wo, 0.0, 1.5, disturb=(0.8, 0.15))
        fig, axes = plt.subplots(1, 3, figsize=(14, 4))
        axes[0].plot(history["t"], history["theta"])
        axes[0].plot(history["t"], history["target"], "--")
        axes[0].set_title("step response")
        axes[0].grid(alpha=0.3)
        axes[1].plot(history["t"], history["tau"])
        axes[1].set_title("torque")
        axes[1].grid(alpha=0.3)
        axes[2].plot(history2["t"], history2["theta"])
        axes[2].set_title("disturbance 0.15 Nm @0.8s")
        axes[2].grid(alpha=0.3)
        fig.tight_layout()
        fig.savefig(args.save, dpi=120)
        print(f"已保存 {args.save}")
        print_metrics(metrics, args.target)
        print_metrics(metrics2, 0.0)
        return 0

    backend = choose_backend(False)
    interactive_ok = backend != "Agg"
    if not interactive_ok:
        print(f"!! 没有可用的图形后端（当前 DISPLAY='{__import__('os').environ.get('DISPLAY', '')}'）：")
        print("   交互滑条需要图形会话：在桌面终端里跑（DISPLAY 有值），或 pyqt5/py3-tk 已装。")
        print("   本次改为把图存到 /tmp/gimbal_lqr_tune.png 并打印指标。")
        args.save = "/tmp/gimbal_lqr_tune.png"

    if args.save:
        # （已在上面设成 Agg 的路径，复用同一段出图逻辑）
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        history, metrics = simulate(args.qa, args.qw, args.r, args.wo, args.target, 1.5)
        history2, metrics2 = simulate(args.qa, args.qw, args.r, args.wo, 0.0, 1.5, disturb=(0.8, 0.15))
        fig, axes = plt.subplots(1, 3, figsize=(14, 4))
        axes[0].plot(history["t"], history["theta"])
        axes[0].plot(history["t"], history["target"], "--")
        axes[0].set_title("step response")
        axes[0].grid(alpha=0.3)
        axes[1].plot(history["t"], history["tau"])
        axes[1].set_title("torque")
        axes[1].grid(alpha=0.3)
        axes[2].plot(history2["t"], history2["theta"])
        axes[2].set_title("disturbance 0.15 Nm @0.8s")
        axes[2].grid(alpha=0.3)
        fig.tight_layout()
        fig.savefig(args.save, dpi=120)
        print(f"已保存 {args.save}")
        print_metrics(metrics, args.target)
        print_metrics(metrics2, 0.0)
        return 0

    if args.plot == "qrw":
        sweep_plot()
        import matplotlib.pyplot as plt
        plt.show()
    else:
        interactive()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
