# 下 Pitch 重力补偿与负载模型辨识规划

> 版本：1.0
> 日期：2026-12-11
> 状态：**待评审，评审通过前不改任何代码**
> 关联代码：`modules/gimbal/pitch_down.hpp`、`modules/gimbal/gimbal.cpp`、`project/thread/gimbal/trd_gimbal.hpp`

---

## 一、核心结论：固定 Up = 0° 能不能辨识出 DownPitch 的重力与负载模型？

**结论：可以辨识出静态重力补偿与该构型下的等效动力学模型（$J_{\text{eq}}, b, \tau_c^+, \tau_c^-$），但必须考虑连杆耦合与现有控制链路上的三个约束。**

### 1.1 物理可行性分析（为什么能？）

下 Pitch（关节角 $q$）通过连杆带动上 Pitch（世界系俯仰角 $\theta_{\text{up}}$）。当 `PitchUp` 闭环把 $\theta_{\text{up}}$ 稳定在 $0^\circ$（水平）时，系统从二自由度耦合退化为单自由度参数化问题：

1. **重力项降维**：
   - 上云台自身重心相对于上转轴的偏心重力矩只取决于 $\theta_{\text{up}}$。只要 $\theta_{\text{up}} \equiv 0^\circ$ 恒定，上云台自身姿态角变化引起的重力变化量为零。
   - 下 Pitch 承受的重力矩 $\tau_{g,\text{down}}(q)$ 仅来自下连杆自重与上云台总质量集中在连杆末端的作用力，可表示为关节角 $q$ 的一阶三角函数：
     $$\tau_{g,\text{down}}(q) = g_c \cos q + g_s \sin q + c_0$$
     其中 $c_0$ 吸收连杆/上电机在 $\theta_{\text{up}} = 0^\circ$ 处传递的常值反作用力矩偏置（若连杆传动比随 $q$ 非线性变化，可在离线拟合时检查是否需要引入 $\tau_{\text{up}}$ 作为回归特征）。

2. **动力学负载项（惯量与摩擦）**：
   - 在 $\theta_{\text{up}} \equiv 0^\circ$ 约束下，下 Pitch 运动时主要平动加速上云台质心，等效转动惯量 $J_{\text{eq}} \approx J_{\text{link}} + m_{\text{up}} L^2$。
   - 关节系力矩平衡方程为：
     $$J_{\text{eq}} \ddot{q} + b \dot{q} + \tau_c^\pm \operatorname{sgn}(\dot{q}) + \tau_{g,\text{down}}(q) + \alpha \cdot \tau_{\text{up}} = \tau_{\text{down}}$$
     日志中同时记录了 `gimbal_pitch_down` 与 `gimbal_pitch_up`（含上电机实测力矩 `tau_out`），因此可以直接在回归中检验耦合项 $\alpha \cdot \tau_{\text{up}}$ 的显著性：若显著则保留，不显著（或被 $c_0$ 吸收）则简化为纯单轴模型。

### 1.2 必须注意的耦合边界与代码陷阱

1. **接管门禁陷阱（最关键）**：
   - 当前 `modules/gimbal/gimbal.cpp` 中 `up_allowed = pitch_down_.Reached(...)` 要求下 Pitch 位置误差在 $\pm 10^\circ$ 内才允许上 Pitch 出力；一旦误差超限，上 Pitch 会立即 `Reset()` 断力。
   - **后果**：若辨识激励导致下 Pitch 跟踪误差超过 $10^\circ$，上 Pitch 会突然失稳掉头，引发剧烈力耦合突变。
   - **对策**：辨识期间将激励幅值/速度控制在跟踪误差 $< 5^\circ$ 内，或在辨识模式下临时保持 `up_allowed = true`（仅保留 `att_fresh` 门禁）。

2. **`PitchDown` 内部 `Curve` 滤波器陷阱**：
   - 当前 `trd_gimbal.hpp` 中 `kPitchDownConfig.curve_duration = 2.0f`（2 秒五次多项式平滑）。
   - **后果**：若直接通过 `gimbal_target_down` 发送正弦扫掠等动态激励，2 s 的平滑曲线会滤掉所有中高频分量，导致**无法激出惯量 $J_{\text{eq}}$**（只能辨出重力和低速摩擦）。
   - **对策**：重力辨识（慢扫/多点悬停）不受影响，可直接用现成通道；动力学辨识需将 `curve_duration` 临时调小（如 `0.02 s`）或增加环内力矩叠加点（`dither`）。

3. **符号与方向对齐（极易出错）**：
   - `gimbal_pitch_down` 日志中的 `now` 是**关节系**（已取反并扣零位），而 `omega` 和 `torque` 是 **PDO 原始方向**（与关节系相反）。
   - 离线拟合时必须先统一到关节系：
     $$q = \text{now} \cdot \frac{\pi}{180}, \quad \dot{q}_{\text{joint}} = -\text{omega}, \quad \tau_{\text{joint}} = -\text{torque}$$

---

## 二、分阶段辨识方案

建议拆成两步走，先低风险把重力补偿做出来，再做动态负载辨识：

### 阶段 1：准静态重力矩辨识（零代码改动即可先采数据）

1. **实验条件**：
   - 上 Pitch 目标保持 `gimbal_target_up = 0`；
   - 令下 Pitch 在安全行程 `[20°, 60°]`（已扣零位后的关节系范围）内做**多点阶梯悬停**（每 $5^\circ$ 停 3.5 s）以及 **0.03 Hz 缓慢三角波往返扫掠**。
2. **数据处理**：
   - 选取 $|\dot{q}_{\text{joint}}| < 0.05\text{ rad/s}$ 的准静态段或往返对称点求均值（正反往返均值可抵消静/库仑摩擦 $\tau_c$）：
     $$\bar{\tau}_{\text{static}}(q) = \frac{1}{2}\big(\tau_{\text{upward}}(q) + \tau_{\text{downward}}(q)\big)$$
   - 线性最小二乘拟合 $[ \cos q,\ \sin q,\ 1 ] \cdot [g_c,\ g_s,\ c_0]^T = \bar{\tau}_{\text{static}}(q)$，同时交叉验证是否需要加上 $\alpha \cdot \tau_{\text{up}}$。
3. **验证指标**：
   - 拟合残差 RMSE（预期 $< 0.15\text{ N}\cdot\text{m}$）；
   - 加上重力前馈后，关闭或大幅降低 `PitchDown` 的 `kp`，下 Pitch 能在全行程任意角度基本悬停不明显下坠。

### 阶段 2：动态负载模型辨识（惯量 $J_{\text{eq}}$ + 摩擦 $b, \tau_c^+, \tau_c^-$）

1. **激励条件**（需确保 `up` 全程稳在 $0^\circ$）：
   - 方式 A（推荐）：在 `PitchDown` 输出后、限幅/限位前增加一个调试用叠加扰动（多正弦 `0.5 / 1.2 / 2.5 / 4.0 Hz`，幅值 $\pm 0.4 \sim 0.8\text{ N}\cdot\text{m}$），下 Pitch 保持在行程中段（如 `35°` 或 `45°`）附近运动。
   - 方式 B：将 `curve_duration` 临时缩至 `0.02 s`，对 `gimbal_target_down` 施加小幅多正弦/扫掠（$\pm 4^\circ$，$0.2 \sim 3\text{ Hz}$），保证跟踪误差始终远小于 $10^\circ$。
2. **离线回归**：
   - 剔除限幅（`7 N·m`）和限位清零的帧；
   - 先扣除阶段 1 已辨识的重力前馈 $\hat{\tau}_g(q)$；
   - 用中心差分 $\ddot{q} = \frac{d(-\text{omega})}{dt}$ 计算角加速度（低速量化重区段降权或剔除 $|\omega| < 0.3\text{ rad/s}$）；
   - 最小二乘回归 $[ \ddot{q},\ \dot{q},\ \operatorname{sgn}(\dot{q})^+,\ \operatorname{sgn}(\dot{q})^- ]$ 得到 $[J_{\text{eq}},\ b,\ \tau_c^+,\ \tau_c^-]$。

---

## 三、重力补偿在代码中的落地位置（规划）

待辨识出系数 $[g_c, g_s, c_0]$ 后，按当前架构落地方式如下：

1. **`modules/gimbal/pitch_down.hpp`**：
   - `PitchDown::Config` 增加重力前馈字段（`gravity_cos`、`gravity_sin`、`gravity_bias`），默认 `0.0f`。
   - 在 `OnCompute(joint, in, dt)` 中（关节系下）：
     $$\tau_{\text{ff}} = g_c \cos(q) + g_s \sin(q) + c_0$$
     与 PID+阻尼输出相加后统一进 `Clamp()` 与 `PushingOutOfLimit()` 保护（**必须留在限位单向保护之前**，防止压限位时重力前馈反向推或外推）。
2. **`project/thread/gimbal/trd_gimbal.hpp`**：
   - 将辨识得到的参数填入 `kPitchDownConfig`。
3. **新增脚本（`scripts/`）**：
   - `scripts/gimbal_down_excite.sh`：通过 `/tmp/dust.sock` 下发阶段 1 阶梯/慢三角波形，以及阶段 2 动态激励波形。
   - `scripts/gimbal_down_identify.py`：解析 `gimbal_pitch_down` 与 `gimbal_pitch_up` 日志，完成符号对齐、准静态重力拟合、动态最小二乘拟合，输出拟合 RMSE 与系数。

---

## 四、待你确认后才执行

1. 是否先按**阶段 1**（零代码改动）直接写激励与拟合脚本，先把 `down_pitch` 的重力曲线实测扫出来？
2. 阶段 2 做动态辨识时，你更倾向 **方式 A（环内加力矩叠加口）** 还是 **方式 B（临时改小 `curve_duration` 用参考激励）**？
