# EtherCAT 线程瘦身规划

> 版本：1.1
> 日期：2026-12-09
> 状态：待拍板
> 目标：`project/thread/ethercat/trd_ethercat.cpp` 只做 **tx / rx** 两个动作——调用组帧、调用发送、调用接收、调用发布。所有"数据怎么填、超时怎么判、协议状态怎么走"下沉到 `pdo_layout.hpp`、`topic/channel.hpp` 与 `topic/chassis`。

---

## 1. 背景

当前 `trd_ethercat.cpp` 里，除了收发本身，还塞着这些**不属于收发**的东西：

| 现在在哪 | 干什么 | 性质 |
|---|---|---|
| `UpdateCommand()` | 命令头逐字段赋值：magic / proto / byte_length / slot_map_version / host_session / lease_us / flags / compute_time_us | 协议组帧 |
| `UpdateChassisCommand()` | 取最新命令、停更判定、状态跳变日志 | 数据契约（已部分下沉） |
| `ParseFeedback()` | magic / 版本校验，boot id 变化换会话，会话接纳判定 `accepted_host_session` + `status_flags` | 协议解析 + 协议状态机 |
| `PublishFeedback()` | Fill + 发布 | 已下沉到 `chassis::Feedback::Fill` |
| `Task()` 里的 DBG 大日志 | 逐帧打印全部字段 | 观测 |

结果是线程越来越厚，"1 ms 发一帧、收一帧"这个本来就很清楚的动作被淹没了。

## 2. 目标形状

```text
Task（每 1 ms 一拍）
 ├─ Tx()    // 取命令（过期判定在 Channel 内）+ outputs.Fill(...) + ecat_.Send()
 └─ Rx()    // ecat_.Read() + inputs.Accept(session_) + rx 发布
```

线程里只允许出现：

- `ecat_.IsReady()` / `Send()` / `Read()`；
- 对组帧对象、解析对象、topic 的**调用**；
- 失败 `return TaskResult::Retry`；
- 故障钩子 `OnRetry`（建链/恢复是驱动的能力）。

不允许出现：逐字段赋值、协议常量、超时判定、时间戳计算、memcpy、Fill 实现。

## 3. 下沉归属

| 逻辑 | 去处 | 依据 |
|---|---|---|
| 命令头逐字段（magic / proto / byte_length / slot_map_version / lease_us / flags） | `pdo_layout.hpp` 的 `CommandHeader` / `PdoOutputs` | 协议常量本来就在这层 |
| `compute_time_us` 组帧耗时 | `PdoOutputs::Fill()` 内部用 steady_clock 测 | 只有组帧知道耗时 |
| **命令过期判定** | **`topic/channel.hpp`：Channel 持有 TTL；`Publish(message)` 内部记发送时刻；`TakeLatest()` 内部比较并返回 `Empty/Ok/Expired`** | **时效是通道自己的语义，不是线程的事** |
| 底盘命令"过期时归零" | `topic/chassis`（调用方拿到 `Expired` 后给全零） | 零值语义属于契约层 |
| TxPDO 头校验（magic / proto） | `pdo_layout.hpp`（`PdoInputs::Accept`） | 线格式校验属于布局层 |
| boot id 变化 → 换会话、`command_seq` 前进 | `pdo_layout.hpp` 的 `SessionState` + `PdoInputs::Accept` | 协议状态机，不是收发 |
| 会话接纳判定（`accepted_host_session` / `status_flags`） | 同上 | 同上 |
| 发布（Fill + Publish） | `topic/chassis`（**已做**） | 契约层 |
| 逐帧 DBG 大日志 | 见 §6 待拍板 | — |

## 4. 分步

### 阶段 A：通道时效 + tx 组帧下沉

| 步 | 文件 | 动作 | 依赖 | 连带 |
|---|---|---|---|---|
| A1 | `topic/channel.hpp` | 新增 `enum class Take {Empty, Ok, Expired}`；`Channel` 构造带 TTL（默认 0 = 不过期）；`Publish(message)` 内部记发送时刻；`Subscriber::TakeLatest(msg)` 改成返回 `Take`，内部 `now - stamp >= ttl` 判过期 | 无 | **编不过**：所有 `if (sub.TakeLatest(msg))` 调用点要改成 `== Take::Ok` |
| A2 | 全部 `TakeLatest` 调用点 | 按 A1 改判断 | A1 | A1+A2 一起落地才编得过 |
| A3 | `topic/chassis/chassis.hpp` | `command_channel_` 传 `std::chrono::milliseconds(100)`；`feedback_channel_` 不传（TTL=0）；删 `CommandReceiver` | A1 | 无 |
| A4 | `project/thread/ethercat/pdo_layout.hpp` | `CommandHeader` 增加 `Fill(uint16_t host_session)`：magic / proto_major / proto_minor / byte_length / slot_map_version / lease_us / flags=0 全在里面 | 无 | 无 |
| A5 | 同上 | `PdoOutputs` 增加 `Fill(const chassis::Command& command, uint16_t host_session)`：调 `header.Fill`、拷四路电流、用 steady_clock 测组帧耗时写 `compute_time_us` | A4；pdo_layout 已 include `topic/chassis` | 无 |
| A6 | `trd_ethercat.cpp` | 删 `UpdateCommand` / `UpdateChassisCommand`；`Tx()` 改成"`TakeLatest` 取命令 + 过期给零 + `outputs.Fill` + `Send`" | A2、A3、A5 | **A6 之前编译通过**；A6 与 A1~A5 同批落地 |
| A7 | `trd_ethercat.cpp` | 版本号 +1 | A6 | 无 |

> **开始第 A1 步 = 只改 `topic/channel.hpp` 这一个文件**，改完停（此时编不过是预期的，等 A2）。

### 阶段 B：rx 解析下沉

| 步 | 文件 | 动作 | 依赖 | 连带 |
|---|---|---|---|---|
| B1 | `project/thread/ethercat/pdo_layout.hpp` | 新增 `SessionState`（boot_id / host_session / command_seq / have_boot_id / accepted）与 `RxResult`（valid / boot_changed / accepted / accepted_changed） | A 阶段完成 | 无 |
| B2 | 同上 | `PdoInputs` 增加 `Accept(SessionState&)`：magic/版本校验、boot id 变化换会话、接纳判定，就地推进 `SessionState` 并返回 `RxResult` | B1 | 无 |
| B3 | `trd_ethercat.cpp` | 删 `ParseFeedback()`；`Rx()` 改成 `Read` + `inputs.Accept(session_)` + 按 `RxResult` 打日志 + 发布 | B2 | **B3 之前编译通过**；B3 与 B1/B2 同批落地 |
| B4 | `trd_ethercat.cpp` | 版本号 +1 | B3 | 无 |

> **开始第 B1 步 = 只改 `pdo_layout.hpp` 这一个文件**，改完停。

### 阶段 C：收尾检查

| 步 | 文件 | 动作 | 依赖 | 连带 |
|---|---|---|---|---|
| C1 | `trd_ethercat.cpp` | 全文件复查：Task 内是否只剩 IsReady / Send / Read / 对象调用 / Retry / 日志；出现逐字段赋值、memcpy、超时判定即未完成 | B 阶段完成 | 无 |
| C2 | `doc/` | 回填本规划（执行记录、待拍板结果） | C1 | 无 |

## 5. 预期代码

### 5.1 `topic/channel.hpp`（阶段 A）

```cpp
/**
 * @brief 取消息的结果
 */
enum class Take : uint8_t
{
    Empty,    // 还没收到过
    Ok,       // 取到未过期的一帧
    Expired,  // 有数据但已超过 TTL
};

template <typename Message>
class Channel
{
public:
    /**
     * @param ttl 时效；0 表示不过期
     */
    explicit Channel(std::chrono::milliseconds ttl = std::chrono::milliseconds(0))
        : ttl_(ttl)
    {
    }

    /**
     * @brief 发布一帧；内部记录发送时刻供订阅端判过期
     * @param message 消息
     */
    void Publish(Message message)
    {
        // 原有互斥、版本号、最近一帧存放逻辑不变，这里只多记一个发送时刻
        stamp_ = std::chrono::steady_clock::now();
    }

    /**
     * @brief 通道时效
     */
    std::chrono::milliseconds Ttl() const { return ttl_; }

    /**
     * @brief 最近一帧的发送时刻
     */
    std::chrono::steady_clock::time_point Stamp() const { return stamp_; }

private:
    std::chrono::milliseconds             ttl_ {};   // 0=不过期
    std::chrono::steady_clock::time_point stamp_ {}; // 最近一帧发送时刻
};

template <typename Message>
class Subscriber
{
public:
    /**
     * @brief 取最新一帧，过期判定在通道内完成
     * @param message 输出消息；Expired 时仍是旧值
     * @return Empty=还没收到过；Ok=未过期；Expired=已过期
     */
    Take TakeLatest(Message& message)
    {
        // 原有"取最新且比游标新"逻辑不变，取到后追加：
        //   if (ttl == 0) return Take::Ok;
        //   return (now - stamp >= ttl) ? Take::Expired : Take::Ok;
        // 从未收到过 → Take::Empty
    }
};
```

### 5.2 `topic/chassis/chassis.hpp`（阶段 A）

```cpp
inline Channel<Command>  command_channel_ {std::chrono::milliseconds(100)};  // 命令：停更 100 ms 过期
inline Channel<Feedback> feedback_channel_;                                  // 反馈：不过期
```

`CommandReceiver` 不再需要，删掉。

### 5.3 `pdo_layout.hpp`（阶段 A）

```cpp
/**
 * @brief RxPDO 命令头（偏移 0，23 B）
 */
struct CommandHeader
{
    uint32_t magic;
    uint16_t proto_major;
    uint16_t proto_minor;
    uint16_t byte_length;
    uint16_t slot_map_version;
    uint16_t host_session;
    uint32_t lease_us;
    uint32_t compute_time_us;
    uint8_t  flags;

    /**
     * @brief 按协议 v1 填命令头
     * @param session 主机会话号
     */
    void Fill(uint16_t session)
    {
        magic            = kCommandMagic;
        proto_major      = kProtoMajor;
        proto_minor      = kProtoMinor;
        byte_length      = kPdoBytes;
        slot_map_version = kSlotMapVersion;
        host_session     = session;
        lease_us         = kLeaseUs;
        compute_time_us  = 0;
        flags            = 0;
    }
};

/**
 * @brief RxPDO：上位机 → 下位机，256 B
 */
struct PdoOutputs
{
    CommandHeader   header;
    ChassisCommand  chassis_command;
    uint8_t         reserved[225];

    /**
     * @brief 组一帧 RxPDO：命令头 + 底盘电流命令，预留区保持全零
     * @param command      底盘命令（四路 C620 原始值）
     * @param host_session 主机会话号
     */
    void Fill(const chassis::Command& command, uint16_t host_session)
    {
        const auto begin = std::chrono::steady_clock::now();

        header.Fill(host_session);
        std::memcpy(chassis_command.current, command.current, sizeof(chassis_command.current));

        const auto elapsed = std::chrono::duration_cast<std::chrono::microseconds>(
                                 std::chrono::steady_clock::now() - begin).count();
        header.compute_time_us = static_cast<uint32_t>(elapsed);
    }
};
```

### 5.4 `pdo_layout.hpp`（阶段 B）

```cpp
/**
 * @brief 会话/重启状态：跨帧保存的协议状态
 */
struct SessionState
{
    uint32_t boot_id      = 0;      // 最近一次有效反馈的 mcu_boot_id
    uint16_t host_session = 0;      // 当前主机会话号；0=未建立
    uint32_t command_seq  = 0;      // 新决策计数
    bool     have_boot_id = false;  // 是否已读到过有效反馈
    bool     accepted     = false;  // 从站是否已接纳当前会话
};

/**
 * @brief 一帧 TxPDO 的解析结论
 */
struct RxResult
{
    bool valid            = false;  // magic 与版本通过
    bool boot_changed     = false;  // boot id 变化，已生成新会话
    bool accepted         = false;  // 本帧是否已接纳当前会话
    bool accepted_changed = false;  // 接纳状态是否发生跳变
};

/**
 * @brief TxPDO：从站 → 主站，256 B
 */
struct PdoInputs
{
    FeedbackHeader    header;
    RemoteFeedback    remote;
    ImuFeedback       imu;
    DjiMotorFeedback  motor_feedback[kDjiMotorCount];
    uint8_t           padding[106];

    /**
     * @brief 校验本帧并推进会话状态
     * @param session 跨帧会话状态，就地更新
     * @return 本帧解析结论
     */
    RxResult Accept(SessionState& session)
    {
        RxResult result {};

        if (header.magic != kFeedbackMagic || header.proto_major != kProtoMajor)
        {
            return result;
        }
        result.valid = true;

        if (!session.have_boot_id || header.mcu_boot_id != session.boot_id)
        {
            result.boot_changed  = session.have_boot_id;
            session.have_boot_id = true;
            session.boot_id      = header.mcu_boot_id;

            ++session.host_session;
            if (session.host_session == 0)
            {
                session.host_session = 1;
            }
            ++session.command_seq;
            session.accepted = false;
        }

        const bool accepted = header.accepted_host_session == session.host_session && (header.status_flags & 0x0001u) != 0;
        result.accepted_changed = (accepted != session.accepted);
        result.accepted         = accepted;
        session.accepted        = accepted;

        return result;
    }
};
```

### 5.5 `trd_ethercat.cpp`（阶段 A/B 落地后）

```cpp
static SessionState session_ {};                                               // 跨帧会话状态
static Subscriber<chassis::Command> command_sub_ {chassis::command_channel_};  // 命令订阅者（过期判定在 Channel 内）
static bool chassis_command_active_ = false;                                   // 命令当前是否生效（只用于跳变日志）

/**
 * @brief 组一帧 RxPDO 并发送
 * @return true=帧已提交
 */
static bool Tx()
{
    chassis::Command command {};
    const bool fresh = command_sub_.TakeLatest(command) == Take::Ok;

    if (!fresh)
    {
        command = {};   // 从未收到或已过期：四路归零
    }

    if (fresh != chassis_command_active_)
    {
        chassis_command_active_ = fresh;
        if (fresh)
        {
            DUST_LOG_INF("ecat: chassis command active");
        }
        else
        {
            DUST_LOG_WRN("ecat: chassis command expired, current zeroed");
        }
    }

    auto& outputs = ecat_.OutputsRef();
    outputs = {};
    outputs.Fill(command, session_.host_session);

    return ecat_.Send();
}

/**
 * @brief 收一帧 TxPDO，推进会话并发布反馈
 * @return true=读成功（业务包无效也算成功，不重建链路）
 */
static bool Rx()
{
    if (ecat_.Read() < 0)
    {
        return false;
    }

    const PdoInputs& inputs = ecat_.InputsRef();
    const RxResult result = inputs.Accept(session_);

    if (result.boot_changed)
    {
        DUST_LOG_WRN("ecat: slave restarted boot=0x%08x", static_cast<unsigned>(session_.boot_id));
        DUST_LOG_INF("ecat: new host session=%u command_seq=%u",
                     static_cast<unsigned>(session_.host_session), static_cast<unsigned>(session_.command_seq));
    }

    if (result.accepted_changed)
    {
        if (result.accepted)
        {
            DUST_LOG_OK("ecat: session %u accepted", static_cast<unsigned>(session_.host_session));
        }
        else
        {
            DUST_LOG_WRN("ecat: session %u not accepted accepted_session=%u status_flags=0x%04x",
                         static_cast<unsigned>(session_.host_session),
                         static_cast<unsigned>(inputs.header.accepted_host_session),
                         static_cast<unsigned>(inputs.header.status_flags));
        }
    }

    if (!result.valid)
    {
        return true;  // 业务包错误只丢这一帧
    }

    PublishFeedback(inputs);

    return true;
}

/**
 * @brief 把本拍电机反馈与遥控状态发布给底盘控制线程
 * @param inputs 从站反馈镜像
 */
static void PublishFeedback(const PdoInputs& inputs)
{
    chassis::Feedback feedback {};
    feedback.Fill(inputs.remote, inputs.motor_feedback);
    chassis::feedback_channel_.Publish(feedback);
}

/**
 * @brief 任务单拍：发一帧、收一帧
 * @param context 未使用
 * @return Continue=本拍完成；Retry=交给 OnRetry 处置
 */
static init::Thread::TaskResult Task(void* context)
{
    (void)context;

    if (!ecat_.IsReady())
    {
        DUST_LOG_WRN("ecat: task fail: bus not ready");
        return init::Thread::TaskResult::Retry;
    }

    if (!Tx())
    {
        DUST_LOG_WRN("ecat: task fail: send failed");
        return init::Thread::TaskResult::Retry;
    }

    if (!Rx())
    {
        DUST_LOG_WRN("ecat: task fail: read failed");
        return init::Thread::TaskResult::Retry;
    }

    return init::Thread::TaskResult::Continue;
}
```

逐帧 DBG 大日志按 §6-C 的决定处理：若保留，放在 `Rx()` 末尾（`result.valid` 之后），代码不变。

### 5.6 删除清单

| 删掉的东西 | 原位置 | 去向 |
|---|---|---|
| `UpdateCommand()` | 组帧 | `PdoOutputs::Fill` |
| `UpdateChassisCommand()` | 新鲜度 + 拷贝 | 新鲜度 → `Channel` TTL + `Take`；拷贝 → `PdoOutputs::Fill` |
| `ParseFeedback()` | 校验/会话 | `PdoInputs::Accept` |
| `CommandReceiver` | topic/chassis | 改为 `Channel` 自带 TTL |
| `chassis_sub_` / `chassis_command_` / `chassis_command_at_` / `chassis_command_received_` / `kChassisCommandTimeout` | ecat 线程 | `Channel` + `Subscriber` |
| `host_session_` / `session_counter_` / `boot_id_` / `have_boot_id_` / `command_seq_` / `session_accepted_` / `feedback_invalid_` | ecat 线程 | `SessionState` + `RxResult` |

## 6. 待拍板

| # | 问题 | 推荐 |
|---|---|---|
| A | `Channel` 的 TTL 用构造参数还是模板参数？ | 构造参数（`Channel<Command> {100ms}`），模板参数会让类型爆炸 |
| B | `TakeLatest` 返回 `Take` 后，现有调用点的 `if (...)` 全都要改成 `== Take::Ok` | 改；数量少，一次 grep 全改完 |
| C | 过期后 `TakeLatest` 是否清掉通道里的旧帧（之后返回 `Empty`）？ | 不清：一直返回 `Expired`，直到新帧到达；调用方拿不到有效数据就归零 |
| D | 逐帧 DBG 大日志留在 ecat，还是下沉成 `PdoInputs::Describe(buf, size)`？ | 先留在 ecat（日志是观测，不是数据处理） |
| E | `ecat_.IsReady()` / 错误分支的 WRN 日志是否也收进驱动？ | 保留在线程：这是"这条线程要不要继续"的判定，属于收发流程 |
