# 外部进程接管 Shell 持久化与准入规划

> 目标：在 `shell` 上只保留**一个**外部输入口（`/tmp/dust.sock`），外部进程必须先通过该输入口请求权限；由 `Shell` 自己判定当前是否空闲并自动决定是否允许注入，从而防止多个外部进程同时抢占接管，并在接管/释放时打印清晰日志。

---

## 1. 核心思想：单口独占准入 + 自动仲裁

相比“人工每次敲允许”或“新连接直接顶掉旧连接（`client replaced`）”，这套机制的核心目的很明确：**只允许同一时刻最多一个已获准的外部进程接管，不让太多进程同时抢占或互相顶替**：

1. **只开一个外部输入口**：继续复用 `AF_UNIX` 套接字输入源（`/tmp/dust.sock`，`0600` + `SUDO_UID/GID` 归属），通过 `IpcShell` 门面收口，彻底清理 `shell.cpp` 里的散落 `#ifdef`。
2. **先请求权限，由 Shell 自己仲裁**：
   - 外部连上后默认处于 **未授权（`Locked`）** 状态，只放行外部准入命令表（`NextToken` 词法解析 + 查表：`req <name>` / `ping` / `bye`），未获批前所有 `var / log / thread / boot` 一律拦截。
   - **空闲即自动允许**：若当前没有外部进程占用接管权，Shell 收到 `req <name>` 后**自己自动同意注入（`Granted`）**，回发 `OK granted`，并开放全部 Shell 命令与回执。
   - **占用即拒绝抢占**：若已有进程正在接管，新连入的进程不会像以前那样默默顶掉旧连接，而是直接收到占用拒绝（`ERR: busy, owned by <name>`）并保持原接管者不被打断（本机终端仍可通过 `ipc kick` 强制收回）。
3. **接管日志提示**：一旦允许注入，立即打一条日志明确提示**谁接管了 Shell**（如 `[inf] ipc: granted to '<name>'`）；退出或断线时同样记录释放日志（`[inf] ipc: released by '<name>'`）。
4. **正常 `dust run` 即开箱即用**：不增加任何新的启动命令或参数，照常运行 `./cmd/build/dust run` 即可自动拉起外部输入口并内置持久化接管/回执通道（不再强依赖手动拼接 `2>&1 | tee /tmp/dust.log`）。

---

## 2. 对标 `log` 与 `var` 的架构分层

严格复刻 `shell/log`（`cmd → process → transport` 单向边界与门面）和 `shell/var`（`REGISTER_SHELL_CMD` 自注册 + `Kconfig` 裁剪）：

```text
shell/
├── Kconfig                        # 扩展 CONFIG_DUST_CMD_SHELL_SOCKET
├── CMakeLists.txt                 # 增加 shell/ipc include 与纯实现源文件
├── shell.hpp / shell.cpp          # 仅通过 IpcShell 门面接入 poll，按授权态放行全局命令
└── ipc/
    ├── ipc_shell.hpp              # [门面] 对标 log.hpp：对外只暴露 Init/Close/Poll/IsGranted/SendReply
    ├── cmd/
    │   ├── ipc_proto.hpp/.cpp     # [外部准入表] NextToken + 静态表（req / ping / bye）
    │   └── ipc_cmd.cpp            # [本地管理表] REGISTER_SHELL_CMD("ipc", ...)（由 project 直编）
    └── transport/
        └── socket_input.hpp/.cpp  # [传输层] 单输入口 AF_UNIX 监听、非阻塞收发缓冲
```

### 两套查表匹配（复刻 `log_cmd.cpp`）

1. **外部准入表（`ipc_proto.cpp`，走外部输入口）**  
   复用 `NextToken()` 词法解析与静态子命令表：
   - `req <name>`：向 Shell 请求注入权限；若当前空闲则由 Shell 自己置为 `Granted`、记录 `owner = <name>`、回发 `OK granted` 并打印 `[inf] ipc: granted to '<name>'`；若已被占用则返回 `ERR: busy`。
   - `ping`：链路探活（返回 `pong`）。
   - `bye`：主动释放接管权，打印释放日志并回到空闲态。
   - **拦截规则**：未处于 `Granted` 前，任何非准入表命令一律拦截并返回 `ERR: send 'req <name>' first`；处于 `Granted` 后，先匹配 `bye` / `ping`，其余指令直通 `socket_shell_.ProcessInput()` 执行全量命令（`var`、`log`、`thread`、`boot` 等）。

2. **本地管理表（`ipc_cmd.cpp`，走 `REGISTER_SHELL_CMD` 自注册为 `ipc` 族）**  
   - `ipc status`：查看当前是否有外部进程接管（`Idle` / `Granted by <name>`）及连接状态。
   - `ipc kick`：本机终端强制踢出当前外部接管进程并收回权限。

---

## 3. 状态机流转

```text
[空闲 Idle] ──(connect)──► [Locked] ──(未发 req 直接发 var/log)──► 拦截: "ERR: send 'req <name>' first"
                              │
                              │ 外部发送: req <name>
                              ▼
                     Shell 自己仲裁是否空闲？
                      ├── 已被占用 ──► 回发 "ERR: busy, owned by <owner>"（不顶掉原进程）
                      └── 当前空闲 ──► 自动置为 [Granted]，记录 owner=<name>
                                        • 回发 "OK granted"
                                        • 打印日志: [inf] ipc: granted to '<name>'
                                        • 开放全套 Shell 命令 + 原路命令回执
                              │
                              ▼ (外部发 bye / 断线 / 本机 ipc kick)
                     打印日志: [inf] ipc: released by '<owner>'，回到 [空闲 Idle]
```

---

## 4. 落地步骤

1. **门面与准入表落地**：将 `socket_input.hpp/.cpp` 迁入 `shell/ipc/`，抽象 `IpcShell` 门面；实现 `ipc_proto`（`req / ping / bye`）与 `ipc_cmd`（`ipc status / kick`），修改 `socket_input` 去掉“静默顶掉旧连接 (`client replaced`)”，改为“占用即拒绝”。
2. **回执直返与零额外启动命令**：
   - 在 `Shell::ProcessLine()` 增加输出旁路回传，让 `Granted` 后的外部脚本直接在同一个连接里拿到命令回执；
   - 若外部进程开启了日志流（如 `log on`），`log_transport` 可将选中的 DBG 日志同步镜像进该 IPC 连接，用户正常跑 `./cmd/build/dust run` 即可直接对接外部脚本，无需再额外加启动命令或 `tee /tmp/dust.log`；
   - 同步更新 `scripts/dust_ctl.py`：连上后先发 `req dust_ctl`、收齐回执、结束发 `bye`。

---

## 5. 边界与安全约束

- **不阻塞实时控制**：套接字读写与非阻塞发送缓冲全在低优先级 `shell` 线程运行，缓冲满即丢弃或断开。
- **防多进程踩踏**：同一时刻只允许一个通过 `req` 授权的外部进程占用接口，彻底杜绝多个脚本同时 `var set` / `log on` 互相覆盖。
- **原有架构零侵入**：`stdin` 终端交互与现有 `var` / `log` / `thread` / `boot` 命令表无需修改。
