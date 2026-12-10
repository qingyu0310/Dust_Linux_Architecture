# EtherCAT 发送路径简化规划

> 版本：1.0
> 日期：2026-12-10
> 状态：待拍板
> 目标：`trd_ethercat.cpp` 的 `Tx()` 只表达"取两路命令 → 组帧 → 发送"，把**时效判定、过期归零、跳变日志、SA 门禁**各自收口，去掉 `goto` 和逐通道重复的分支。

---

## 1. 现状（问题在哪）

`Tx()` 现在同时做六件事，两个通道各写一遍：

```text
Tx()
 ├─ SA 门禁：if (!SA) goto send;            ← 控制流被跳过段落打断
 ├─ 底盘：TakeLatest → fresh 判断 → 过期清零 → 跳变日志
 ├─ 云台：TakeLatest → fresh 判断 → 过期清零（力矩）→ 跳变日志
 ├─ Fill(两个命令 + session)
 ├─ 3 条 DBG
 └─ Send
```

具体问题：

1. **模式重复**：底盘和云台是同一个模式（取→判过期→归零→记日志），写了两遍；以后加第三路还要再写一遍。
2. **`goto` 打断结构**：SA 上档时直接跳到 `send:`，中间的取命令/日志全被跳过，阅读时要来回跳。
3. **状态散落**：`FreshWatch` 实例、局部 `chassis_fresh` / `gimbal_fresh`、DBG 里再引用一次，同一事实存在三处。
4. **策略分散**："过期归零"在 ecat（线程），"SA 门禁归零"也在 ecat，而"时效"在 Channel——同一个"能不能发"的语义被拆在三层。
5. **调试日志跟着代码走**：`ecat_tx_command` / `ecat_tx_gimbal` 手写 16 个参数，字段一改就要同步三处。

## 2. 目标形状

```cpp
static bool Tx()
{
    const auto chassis = chassis_slot_.Take();                  // 过期/无命令 → 自动返回零值
    const auto gimbal  = gimbal_slot_.Take();                   // 过期只清力矩，cmd 保留

    const bool enable = latest_remote_.IsOn(ecat_rx_pdo::Control::Robot);

    auto& outputs = ecat_.OutputsRef();
    outputs = {};
    outputs.Fill(chassis, gimbal, session_.host_session, enable);  // SA 未开 → 电流/力矩全零

    return ecat_.Send();
}
```

- 没有 `goto`，没有逐通道 `if (fresh)`，没有局部 fresh 变量。
- 时效判定仍是 Channel 的 TTL，**归零和跳变日志归命令槽**，**SA 门禁归 Fill**。

## 3. 方案

### 3.1 新增 `topic/command_slot.hpp`：一路命令的"取用"入口

```cpp
/**
 * @brief 命令槽：订阅一路命令通道，负责时效判定、过期归零与跳变日志
 *
 * @tparam Command 命令类型（按值返回，过期时为 T{}）
 */
template <typename Command>
class CommandSlot
{
public:
    /**
     * @param channel 命令通道（构造时带 TTL）
     * @param name    日志名
     */
    CommandSlot(Channel<Command>& channel, const char* name);

    /**
     * @brief 取本拍可用命令；Empty / Expired 返回零值命令
     */
    Command Take();

    /**
     * @brief 本拍命令是否在时效内（调试用）
     */
    bool Fresh() const { return fresh_; }

private:
    Subscriber<Command> sub_;
    const char*         name_;
    bool                fresh_  = false;
    bool                active_ = false;   // 上一拍的 fresh，用于跳变日志
};
```

- `Take()` 内部：`TakeLatest` → 记录 `fresh_` → 跳变时打 `INF/WRN`（**只打一次**）→ 不新鲜返回 `Command{}`。
- 云台需要"过期只清力矩、`cmd` 保留"：在 `Command` 上加一个 `ZeroOutput()`（只清力矩），`CommandSlot` 在构造时接收一个"归零方式"（默认整体置零）。

  ```cpp
  CommandSlot(Channel<Command>& channel, const char* name,
              void (*zero)(Command&) = nullptr);   // nullptr = 整体 T{}
  ```

  `topic::gimbal::Command::ZeroOutput()`：把 `torque[]` 全清 0、`cmd[]` 不动。

### 3.2 `PdoOutputs::Fill` 接收使能标志

```cpp
void Fill(const topic::chassis::Command& command,
          const topic::gimbal::Command&  gimbal,
          uint16_t host_session,
          bool enable);   // false = 电流/力矩全零（cmd 保留）
```

- SA 门禁从线程挪进 Fill：线程不再关心"谁该清零"，只表达"这一帧允许出力吗"。
- `enable=false` 时不动 `cmd`（使能流程照走），与现在的行为一致。

### 3.3 `Tx()` 缩成 4 行（见 §2）

DBG 日志：`ecat_tx_command` / `ecat_tx_gimbal` 保留，参数不变；`fresh` 从 `slot.Fresh()` 取。

## 4. 分步

> **开始第 N 步 = 只改表格里那一个文件，改完停。**

### 阶段 A：命令槽

| 步 | 文件 | 动作 | 依赖 | 连带 |
|---|---|---|---|---|
| A1 | `topic/command_slot.hpp`（新建） | `CommandSlot<Command>`：`Take()` + `Fresh()` + 跳变日志 + 可选归零函数 | `topic/channel.hpp` | 未被引用，可编 |
| A2 | `topic/gimbal/gimbal.hpp` | `Command` 加 `ZeroOutput()`（只清 `torque[]`） | 无 | 无 |
| A3 | `topic/chassis/chassis.hpp` | `Command` 加 `ZeroOutput()`（清 `current[]`，与默认 `T{}` 等价，只为接口统一） | 无 | 无 |

### 阶段 B：Fill 接收使能

| 步 | 文件 | 动作 | 依赖 | 连带 |
|---|---|---|---|---|
| B1 | `project/thread/ethercat/pdo_layout.hpp` | `Fill(...)` 追加 `bool enable` 参数；`false` 时电流/力矩全零、`cmd` 保留 | A2、A3 | 调用方要一起改（B2） |
| B2 | `project/thread/ethercat/trd_ethercat.cpp` | `Tx()` 改成 §2 的形状：两个 `CommandSlot`、`enable` 一次算、Fill 传参；删 `FreshWatch` / `goto` / 局部 fresh 归零分支 | A1、B1 | **B1+B2 同批落地** |

### 阶段 C：收尾

| 步 | 文件 | 动作 | 依赖 | 连带 |
|---|---|---|---|---|
| C1 | `trd_ethercat.cpp` | 复查 `Tx()` 只剩"取命令 / 算 enable / Fill / Send"，DBG 用 `slot.Fresh()` | B2 | 无 |
| C2 | `doc/` | 回填本规划执行记录 | C1 | 无 |

## 5. 待拍板

| # | 问题 | 推荐 |
|---|---|---|
| A | `CommandSlot` 放 `topic/command_slot.hpp` 还是并进 `topic/channel.hpp`？ | 单独文件，通道是通用机制，命令槽是业务语义 |
| B | 归零方式用函数指针还是让 `Command` 实现 `ZeroOutput()` 后模板直接调用？ | 让 `Command` 实现 `ZeroOutput()`，模板不需要参数；只有"过期行为不同"的通道需要它 |
| C | SA 门禁放进 `Fill` 是否合适（协议层知道遥控开关）？ | 放：Fill 本来就是"这一帧怎么组"，使能是组帧输入 |
| D | DBG 日志是否也收进 `CommandSlot`（`Take()` 里打）？ | 先留在 `Tx()`，日志格式常改，跟着调用点更灵活 |
