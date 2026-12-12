#!/usr/bin/env python3
"""大小 yaw MIMO LQR (4 状态 2 输入) 离线整定脚本。

状态向量：x = [e_world, omega_world, theta_small, omega_small]^T
控制输入：u = [tau_big, tau_small]^T

经 ESO 扰动补偿后的名义双积分耦合模型：
    theta_world_ddot = (1 / Js) * tau_small
    theta_small_ddot = (1 / Js + 1 / Jb) * tau_small - (1 / Jb) * tau_big
"""

import numpy as np

Jb = 0.063       # 大 yaw 等效惯量 kg·m^2
Js = 0.001055    # 小 yaw 等效惯量 kg·m^2
DT = 0.001       # 控制周期 s

A = np.array([
    [0.0, 1.0, 0.0, 0.0],
    [0.0, 0.0, 0.0, 0.0],
    [0.0, 0.0, 0.0, 1.0],
    [0.0, 0.0, 0.0, 0.0],
])

B = np.array([
    [0.0,       0.0],
    [0.0,       1.0 / Js],
    [0.0,       0.0],
    [-1.0 / Jb, 1.0 / Js + 1.0 / Jb],
])

# 离散化（前向欧拉 / 零阶保持二阶展开足够精确于 1 ms）
Ad = np.eye(4) + A * DT + 0.5 * (A @ A) * (DT ** 2)
Bd = (np.eye(4) * DT + 0.5 * A * (DT ** 2)) @ B

Q = np.diag([80.0, 0.4, 40.0, 0.2])
R = np.diag([6.0, 80.0])

# DARE 迭代求解
P = Q.copy()
for _ in range(50000):
    BtP = Bd.T @ P
    K = np.linalg.solve(R + BtP @ Bd, BtP @ Ad)
    P_next = Q + Ad.T @ P @ Ad - Ad.T @ P @ Bd @ K
    if np.max(np.abs(P_next - P)) < 1e-11:
        P = P_next
        break
    P = P_next

Acl = A - B @ K
eigvals = np.linalg.eigvals(Acl)

print("LQR 增益矩阵 K (2x4, u = -K * x):")
for row in K:
    print("  { " + ", ".join(f"{v: .6f}f" for v in row) + " },")

print("\n闭环连续极点：")
for ev in eigvals:
    wn = abs(ev)
    zeta = -ev.real / wn if wn > 0 else 0.0
    print(f"  {ev.real:+.2f} {ev.imag:+.2f}j   (wn={wn:.2f} rad/s = {wn/(2*np.pi):.2f} Hz, zeta={zeta:.3f})")
