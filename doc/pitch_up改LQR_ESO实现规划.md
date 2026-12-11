# pitch_up 改 LQR + ESO 实现规划

> 版本：1.0
> 日期：2026-12-11
> 状态：已执行（2026-12-11，步 1~4 完成，待上板）
> 目标：把 `modules/gimbal/pitch_up.hpp` 从「P + 阻尼 + 重力前馈」换成**四元数误差 → LQR → ESO**，接口、限位、限幅、输出方向一律不变，线程侧零改动。

---

## 1. 现状

| 项 | 现状 | 位置 |
|---|---|---|
| 接口 | `float Compute(const ImuFeedback& imu, const GimbalFeedback& motor, float target, float dt)` | `modules/gimbal/pitch_up.hpp` |
| 控制律 | `τ = pid.Calc(0,err) − kd·ω + gs·sinθ + gc·cosθ`（kp=1.2、kd=0.075） | 同上 |
| 符号 | `now = imu.pitch·deg2rad`（不取反）、输出不取反、d(now)/dt 与电机 `omega` **同号**（实测确认） | 同上 |
| 保护 | 力矩限幅 7 N·m、限位单向规则（`position_min/max = ±20°`）、非有限值清环返回 0 | 同上 |
| 调用点 | `trd_gimbal.cpp`：`torque[up_slot] = pitch_up_.Compute(feedback.imu, feedback.motor[up_slot], target_up_deg * kDegToRad, dt)` | 固定，不改 |
| 参数 | `kPitchUpConfig{kp, kd, torque_max, position_min, position_max, gravity_sin, gravity_cos}` | `trd_gimbal.hpp` |
| 辨识模型 | `J=0.003483`、`b=0.02043`、`c=0.1328`、`d=0.0180`（±20° 闭环辨识、独立验证通过） | `doc/云台pitch关节模型辨识规划.md` |
| 离线整定 | `Q=diag(800,2)`、`R=3`、`ω_o=100` → `K=[14.395659, 0.814277]`、`β=[300, 30000, 1e6]`、`b0=287.109` | `scripts/gimbal_lqr_tune.py` |

**换成什么、保留什么，一句话**：内部算法换成 LQR+ESO；**对外仍是"吃同一帧反馈、吐同一个槽的力矩"，限位单向规则和 7 N·m 限幅原样保留在最后输出端**（LQR 不知道限位，这两道必须留在外面）。

---

## 2. 目标形状

```text
Compute(imu, motor, target, dt)
   │
   ├─ θ = imu.pitch·deg2rad，ω = motor.omega
   ├─ 误差四元数 ──► 旋转向量 r ──► 本轴误差 e = r·axis        （单轴下 e ≈ wrap(θ − target)）
   ├─ ESO: 用 (θ, τ_last) 更新 z1,z2,z3                       （三阶 LESO，β=(3ωo,3ωo²,ωo³)）
   ├─ LQR: x = [e, ω]  →  τ_lqr = −K·x = −(K0·e + K1·ω)
   ├─ τ = τ_lqr − z3/b0                                        （ESO 一并抵掉重力/摩擦/偏置）
   ├─ τ = clamp(τ, ±torque_max)
   ├─ 限位单向：压在限位上还往外推 → τ = 0，并 Reset()
   └─ return τ
```

**三点必须在实现里写死**：

1. **不再叠加重力前馈**：ESO 的 `z3` 包含重力/摩擦/偏置，再叠会双补偿（调参器里实测过：10° 阶跃留下 `gravity_ff/K0 ≈ 1.88°` 稳态误差）。
2. **ESO 的输入 `u` 用上一拍真正发出去的 τ**（含限幅后的值），不是 LQR 的原始输出 —— 否则观测器跟实际对象对不上。
3. **`Reset()` 要连 ESO 状态一起清**（`z1=z2=z3=0`），否则重新使能时 `z3` 带着旧扰动直接打到力矩上。

---

## 3. 姿态量测：单轴直接用 pitch（四元数留到三轴）

> **决策（2026-12-11）**：本电机只做单轴运动，`q → pitch` 与直接用 `imu.pitch` 数值等价，
> 所以单轴阶段**不解四元数**，下面这段留作三轴扩展时的设计。

### 3.1 单轴（当前实现）：`now = imu.pitch·deg2rad`

### 3.2 三轴扩展时的四元数误差

```text
q_e = q_meas⁻¹ ⊗ q_target            若 q_e.w < 0 则整体取负（最短弧）
r   = 2·atan2(|q_e.vec|, q_e.w) · q_e.vec/|q_e.vec|      小角度下 r ≈ 2·q_e.vec
e   = r · axis                        axis = 本轴在本体系的方向单位向量
```

- **分量顺序写死**：下位机 PDO 里的姿态四元数是 `w, x, y, z`，对应 `quaternion[0]=w, [1]=x, [2]=y, [3]=z`（见 `topic/ecat_rx_pdo/ecat_rx_pdo.hpp`）。
  这正好是 Eigen 四元数构造的顺序，`Eigen::Quaternionf(q[0], q[1], q[2], q[3])` 直接可用，**不要换序**；
  唯一要防的是把 ROS 的 `geometry_msgs::Quaternion`（顺序是 **x,y,z,w**）混进来 —— 那种情况必须先重排再构造。
- 构造后先 `normalized()`（下位机解算出的四元数可能有浮点漂移），再算误差。
- `q_target` 由"零位姿态 ⊗ 绕 axis 转 target 角"给出；单轴阶段可退化：`e = wrap(θ − target)`，`θ` 仍用 `imu.pitch` —— **两种写法在同一帧数据上应给出同一 `e`（差 <0.01°），实现时加一条一次性 INF 日志对照**，确认四元数通路没写错（axis 方向、w 分量顺序），之后只用四元数通路。
- `axis` 的初值取 `(0, 1, 0)`，实测标定后写进配置（见 §6-A）。

---

## 4. 文件与代码骨架

### 4.1 移植 ESO 到算法层（temp 里已有现成的）

`temp/algorithm/observer/eso/eso.hpp` 里已有一份**模板化 N 阶 LESO**（`alg::observer::Eso<kN>`，带宽参数化
`β_i = C(kN, i)·ωo^i`，前向欧拉离散，`Update(y, u)` 直接返回总扰动估计、`Reset()` 清状态）——
**不自写**，按 LQR 同款做法移植到算法层：

| 项 | 内容 |
|---|---|
| 源文件 | `temp/algorithm/observer/eso/eso.hpp`（v0.2，2026-10-05） |
| 目标文件 | `algorithm/observer/eso/eso.hpp`（新建目录） |
| 移植差异 | **只删 `#pragma message "Compiling Algorithm/Observer/Eso"`**（本机整树没有第二处），其余逐字保留；`diff` 验证 |
| 本工程用法 | `alg::observer::Eso<3> eso(wo, dt, b0)` —— **kN=3**（θ、θ̇、总扰动），b0 = 1/J = 287.109 |
| 每拍调用 | `float f_hat = eso.Update(theta, tau_last);` → 补偿量 `tau -= f_hat / b0` |
| 复位 | `eso.Reset()`（清 z1..z3，保留 ωo/dt/b0） |

对应到本例的增益就是 `β = (3ωo, 3ωo², ωo³)`（`C(3,1)=3, C(3,2)=3, C(3,3)=1`），与调参器里用的完全一致。

### 4.2 改造 `modules/gimbal/pitch_up.hpp`

```cpp
class PitchUp
{
public:
    struct Config
    {
        float lqr_k[2];        // K = [角度项, 角速度项]（离线由 scripts/gimbal_lqr_tune.py 算出）
        float eso_beta[3];     // β = (3ωo, 3ωo², ωo³)
        float eso_b0;          // 1/J
        float torque_max;      // 7.0
        float position_min;    // -20°
        float position_max;    // +20°
        float axis[3];         // 本轴在本体系的方向（初值 0,1,0）
        float zero_offset;     // 零位标定（沿用现逻辑，或并入四元数零位姿态）
    };

    void  Init(const Config& config);
    float Compute(const topic::ecat_rx_pdo::ImuFeedback& imu,
                  const topic::ecat_rx_pdo::GimbalFeedback& motor,
                  float target, float dt);
    void  Reset();

private:
    Config            config_ {};
    alg::lqr::Lqr<2,1>      lqr_ {};     // SetGain 灌离线 K（1 kHz 线程里不解 Riccati）
    alg::observer::Eso<3>   eso_ {};     // 算法层现成 LESO：kN=3（θ / θ̇ / 总扰动）
    float                   last_torque_ = 0.0f;   // ESO 用的上一拍实际力矩
};
```

**依赖**：`algorithm/controller/lqr/lqr.hpp`（已加入算法层）、`algorithm/observer/eso/eso.hpp`（本步移植）、`topic/ecat_rx_pdo`、`algorithm/math/angle.hpp`。

### 4.3 `trd_gimbal.hpp` 参数表

```cpp
constexpr modules::gimbal::PitchUp::Config kPitchUpConfig = {
    { 14.395659f, 0.814277f },                 // K：Q=diag(800,2)、R=3、由调参器导出
    { 300.0f, 30000.0f, 1000000.0f },           // β：ωo=100
    287.109f,                                   // b0 = 1/J
    7.0f,                                       // torque_max
    -20.0f * kDegToRad, 20.0f * kDegToRad,      // 限位（软件）
    { 0.0f, 1.0f, 0.0f },                        // axis 初值，待标定
};
```

### 4.4 日志（`trd_gimbal.cpp` 那一行，加两个字段即可）

`gimbal_pitch_up` 追加 `e_deg`（本拍误差）与 `z3`（ESO 扰动估计）—— 调 ESO 带宽时只看这两个就够。**其余字段不动。**

---

## 5. 分步

> **开始第 N 步 = 只改表格里那一个文件，改完停下报告，等"继续"。**
> 不许一次做多步，不许跨步连带改（必要时见每步的「连带」栏）。

| 步 | 文件 | 动作 | 依赖前置 | 连带 |
|---|---|---|---|---|
| 1 | `algorithm/observer/eso/eso.hpp`（从 temp 移植） | 逐字搬 `alg::observer::Eso<kN>`，**只删 `#pragma message`**；`diff` 验证只剩这一行 | 无 | 未被引用，可编 |
| 2 | `modules/gimbal/pitch_up.hpp` | 内部换成 四元数误差 + `alg::lqr::Lqr<2,1>`（`SetGain`）+ `alg::observer::Eso<3>`；保留限位单向、限幅、输出方向、非有限值清环；`Reset()` 连 ESO 一起清；加"四元数 vs 欧拉角"一次性对照日志 | 步 1、`algorithm/controller/lqr/lqr.hpp` | **本步单独不可编**（Config 字段变了，`trd_gimbal.hpp` 还是旧字段）——与步 3 同批落地 |
| 3 | `project/thread/gimbal/trd_gimbal.hpp` | `kPitchUpConfig` 换成 §4.3 的新字段 | 步 2 | 与步 2 一次改完才可编 |
| 4 | `project/thread/gimbal/trd_gimbal.cpp` | `gimbal_pitch_up` 日志加 `e_deg`、`z3` 两个字段 | 步 2、3 | 纯日志，可编 |
| 5 | `doc/pitch_up改LQR_ESO实现规划.md`（本文件） | 回填：先在**调参器/仿真**里验证过的结论、上板对照数据 | 步 4 | 纯文档 |

**顺序理由**：步 1 独立可编（纯移植）；步 2+3 是"字段改了必须一起改"的同概念文件，合并为一批；步 4 只加日志。

---

## 6. 待拍板

| # | 问题 | 推荐 |
|---|---|---|
| A | 四元数误差里的 `axis` 怎么定？ | **已定（2026-12-11）**：本轴只做单轴运动，量测**直接用 PDO 的 `imu.pitch`**，不解四元数 —— 单轴下 `q→pitch` 与用 `pitch` 完全等价，四元数误差的价值（无奇异、跨 ±180°）只在三轴扩展时兑现，届时再引入 `axis` + 零位姿态 `q0`。已按此实现（`pitch_up` 0.5） |
| B | `K`/`β` 离线写死还是线程里解 Riccati？ | **离线写死**（`Lqr::SetGain`）；1 kHz 线程不做迭代 |
| C | ESO 带宽 `ω_o` 初值 | `100 rad/s`（调参器推荐值）；上板若力矩抖，先降到 60 |
| D | 旧的 `kp/kd/gravity_*` 字段怎么处理 | **删**（换结构后没人用）；重力由 ESO 估，不再单独前馈 |
| E | 限位单向规则与 LQR 的关系 | **保留在 LQR 之后**：LQR 不知道机械限位，越限时仍按现规则清零并 `Reset()` |
| F | `Reset()` 的语义 | 清 ESO（z1=z2=z3=0）+ `last_torque_=0`；LQR 无状态，不用清 |
| G | 要不要保留旧 P 实现做回退 | **不保留**（git 里有），避免两套并存 |
| H | ESO 用 temp 那份还是自写？ | **用 temp 那份**（`alg::observer::Eso<kN>`，带宽参数化 + 二项式系数已实现）；不自写，避免同一算法两份实现 |

---

## 7. 验收

| 阶段 | 判据 |
|---|---|
| 仿真（已完成） | 调参器：10° 阶跃超调 1.2%、上升 121 ms、稳态 0.003°、力矩峰 2.60 N·m；20° 阶跃力矩峰 5.11 N·m；延迟 3 拍 / J±30% 超调仍 <1.5% |
| 编译 | 步 1 可编；步 2+3 同批后可编；步 4 可编 |
| 一次性对照日志 | 四元数误差与欧拉角误差差 <0.01°（否则 axis 或四元数分量顺序错） |
| 上板·阶跃 | `gimbal_target_up` ±10° 阶跃：超调 <10%、2 s 内稳态误差 <0.3° |
| 上板·抗扰 | 手推轴 1 cm：0.5 s 内回到目标 ±0.3° |
| 上板·保护 | 目标给到 ±25°（超软件限位）：力矩在限位外侧为 0，不持续顶死；`st` 仍为 2 |

---

## 8. 执行记录（2026-12-11）

### 8.1 逐步落地

| 步 | 文件 | 落地内容 |
|---|---|---|
| 1 | `algorithm/observer/eso/eso.hpp`（新建，从 temp 移植） | `diff` 验证与 temp 只差 `#pragma message` 一行 |
| 2 | `modules/gimbal/pitch_up.hpp`（0.3 → 0.6） | 内部换成 LQR + LESO；`Config` = `lqr_k[2]` / `eso_bandwidth` / `eso_b0` / `torque_max` / `position_min` / `position_max`；暴露 `LastError()` / `LastDisturbance()` 供日志 |
| 3 | `project/thread/gimbal/trd_gimbal.hpp`（0.11 → 0.12） | `kPitchUpConfig` 换成 `K={14.395659, 0.814277}`、`ωo=100`、`b0=287.109`、`tmax=7`、限位 ±20° |
| 4 | `project/thread/gimbal/trd_gimbal.cpp`（0.25 → 0.26） | INF 打 K/ωo/b0/限位；DBG 追加 `e_deg`、`z3` 两个字段 |

### 8.2 与规划文本的两处偏差（都已按实际落地）

1. **姿态量测直接用 `imu.pitch`，不解四元数**（§6-A 已定）：本轴只做单轴运动，`q→pitch` 与用 `pitch` 完全等价；四元数误差留到三轴扩展。
2. **ESO 配置是 `eso_bandwidth` + `eso_b0`，不是 `eso_beta[3]`**：temp 的 `Eso<kN>` 按带宽参数化，β 由它内部按 `C(3,i)·ωo^i` 生成，配置里再放 β 就是同一件事两处声明。

### 8.3 未做 / 待上板

- **未编译**（编译是用户动作）。
- 上板待验：`gimbal_pitch_up` 日志里的 `e_deg`、`z3` 是否合理（`z3` 稳态应在 ±(重力+摩擦)/J 量级）；±10° 阶跃超调、2 s 稳态误差；手推抗扰恢复时间；`ωo=100` 若力矩发抖先降到 60。
