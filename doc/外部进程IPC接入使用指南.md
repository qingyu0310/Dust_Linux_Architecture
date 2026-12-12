# 外部进程 IPC 接入与数据下发指南

> 本文档说明外部进程（Python 脚本、ROS2 节点、C++ 进程等）如何向 `dust_app` 的 `/tmp/dust.sock` 申请接管权限，并在获准后读写参数、下发控制指令与接收回执。

---

## 1. 接入前必知规则

- **通信端点**：本地 Unix 域流式套接字 `/tmp/dust.sock`（`AF_UNIX`, `SOCK_STREAM`）。
- **权限说明**：套接字权限为 `0600`；即使用 `sudo`（如 `./cmd/build/dust run`）启动主程序，服务端也会自动将套接字属主切回启动它的普通用户，外部进程**无需 `sudo`** 即可连接。
- **单口独占原则**：同一时刻**只允许一个外部进程**持有接管权。若有其他进程已接管，新连入的进程会直接收到 `ERR: busy, owned by <name>` 并被断开，不会顶掉正在工作的进程。
- **行协议格式**：每条请求与命令以 `\n` 结尾（单行长度 `< 256` 字节），服务端回执同样逐行以 `\n` 结尾。

---

## 2. 标准交互流程

```text
1. connect("/tmp/dust.sock")
2. 发送: req <你的进程名>\n
   ├── 收到: OK granted\n             → 接管成功（dust_app 打印 [inf] ipc: granted to '<name>'）
   └── 收到: ERR: busy, owned by ...\n → 已被其他进程占用，稍后重试或在本机终端执行 ipc kick
3. 循环收发业务命令（如 var get / var set / log on / ping）：
   ├── 发送: var set gimbal_target_up 5.0\n
   ├── 收到: gimbal_target_up = 5.000000\n（原路直返，RTT 约 7~12 us）
   └── ...
4. 退出释放：
   └── 发送: bye\n（收到 OK bye\n 后断开；直接 close() 也会自动释放并打印 released 日志）
```

> **重要**：未发送 `req <name>` 之前直接发 `var` / `log` 等命令，会被门禁拦截并返回 `ERR: permission denied, send: req <name>`。

---

## 3. 协议控制命令速查

| 外部发送 | 服务端返回 | 含义 |
| :--- | :--- | :--- |
| `req <name>` | `OK granted` / `ERR: busy, owned by <owner>` | 请求以 `<name>` 身份接管（`<name>` 最长 31 字符，不含空格） |
| `ping` | `pong` | 链路探活 / 延时测量 |
| `bye` | `OK bye` | 主动释放接管权并断开 |

本机 `dust>` 调试台也可随时查看或收回外部权限：
- `ipc status`：查看当前接管者（`owner`）与连接状态；
- `ipc kick`：强制踢出当前外部进程并收回权限（外部会收到 `ERR: kicked by shell`）。

---

## 4. 接入代码示例

### 4.1 Python 示例（适合 ROS2 Python 节点 / 视觉 / 调参脚本）

```python
#!/usr/bin/env python3
import socket

class DustIpcClient:
    def __init__(self, name: str, sock_path: str = "/tmp/dust.sock"):
        self.sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self.sock.settimeout(2.0)
        self.sock.connect(sock_path)
        self._buf = b""

        # 1. 请求接管权限
        self.send_line(f"req {name}")
        ack = self.recv_line()
        if ack != "OK granted":
            self.sock.close()
            raise RuntimeError(f"IPC 接管被拒绝: {ack}")

    def send_line(self, cmd: str) -> None:
        self.sock.sendall((cmd + "\n").encode())

    def recv_line(self) -> str | None:
        while b"\n" not in self._buf:
            chunk = self.sock.recv(4096)
            if not chunk:
                return None
            self._buf += chunk
        line, self._buf = self._buf.split(b"\n", 1)
        return line.decode(errors="replace").rstrip("\r")

    def cmd(self, text: str) -> str | None:
        self.send_line(text)
        return self.recv_line()

    def close(self) -> None:
        try:
            self.send_line("bye")
            self.recv_line()
        except OSError:
            pass
        self.sock.close()

if __name__ == "__main__":
    cli = DustIpcClient("vision_node")
    try:
        print(cli.cmd("var get gimbal_target_up"))
        print(cli.cmd("var set gimbal_target_up 5.0"))
        print(cli.cmd("var set gimbal_target_small_yaw 10.0"))
    finally:
        cli.close()
```

### 4.2 C++ 示例（适合 ROS2 C++ 节点 / 高频控制客户端）

```cpp
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>
#include <cstdio>
#include <cstring>

int main()
{
    int fd = ::socket(AF_UNIX, SOCK_STREAM, 0);
    if (fd < 0) return 1;

    sockaddr_un addr {};
    addr.sun_family = AF_UNIX;
    std::strncpy(addr.sun_path, "/tmp/dust.sock", sizeof(addr.sun_path) - 1);

    if (::connect(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0)
    {
        ::close(fd);
        return 1;
    }

    // 1. 发起接管请求
    const char* req = "req ros2_aim\n";
    ::send(fd, req, std::strlen(req), MSG_NOSIGNAL);

    char buf[256] {};
    ssize_t n = ::recv(fd, buf, sizeof(buf) - 1, 0);
    if (n <= 0 || std::strncmp(buf, "OK granted", 10) != 0)
    {
        std::printf("rejected: %s\n", buf);
        ::close(fd);
        return 1;
    }

    // 2. 写数据（长连接高频下发，单次 RTT ~11 us）
    const char* cmd = "var set gimbal_target_up 3.5\n";
    ::send(fd, cmd, std::strlen(cmd), MSG_NOSIGNAL);

    n = ::recv(fd, buf, sizeof(buf) - 1, 0);
    if (n > 0)
    {
        buf[n] = '\0';
        std::printf("reply: %s", buf);
    }

    // 3. 退出释放
    const char* bye = "bye\n";
    ::send(fd, bye, std::strlen(bye), MSG_NOSIGNAL);
    ::close(fd);
    return 0;
}
```

### 4.3 命令行单次调用

工程内已封装好 [dust_ctl.py](file:///home/rmconstruction/Desktop/qingyu/scripts/dust_ctl.py)，会自动完成 `req → 发命令 → 收回执 → bye`：

```bash
./scripts/dust_ctl.py var list
./scripts/dust_ctl.py var get chassis_v
./scripts/dust_ctl.py var set gimbal_target_up 5.0
```

---

## 5. 实用建议

1. **高频下发请保持长连接**：`req` 一次后复用同一个 `fd` 连续写命令，单次下发到执行完成仅 **~10 us**；不要每发一帧都重新 `connect / req / bye`。
2. **多行命令读回执**：`var list`、`log list`、`h` 等命令会返回多行文本，循环读取直到短超时即可；高频下发控制量时若不需要解析回执，也建议定期清空接收缓冲（`recv`）避免内核接收区积压。
3. **异常恢复**：若主程序重启导致 `recv` 返回 `0` 或 `send` 返回 `BrokenPipe`（`EPIPE`），重连 `/tmp/dust.sock` 并重新发一次 `req <name>` 即可恢复接管。
