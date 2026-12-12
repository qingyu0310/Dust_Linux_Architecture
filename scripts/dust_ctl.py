#!/usr/bin/env python3
"""调试台套接字客户端：把命令行写进 dust_app 的 shell 输入源。

命令走的是程序里同一套分派器，所以 `var` / `log` / `thread` 等命令与在终端里敲完全等效。

用法：
    ./scripts/dust_ctl.py var get gimbal_target_up
    ./scripts/dust_ctl.py var set gimbal_target_up 30
    ./scripts/dust_ctl.py -f cmds.txt                 # 文件里每行一条命令
    ./scripts/dust_ctl.py -w 0.5 -f cmds.txt          # 每条之间停 0.5 s

命令的响应不回这个连接：输出仍走 dust_app 的 stdout，
跑程序时用 `./cmd/build/dust run 2>&1 | tee /tmp/dust.log` 落盘，脚本从那里读结果。
"""

import argparse
import socket
import sys
import time

SOCKET_PATH = "/tmp/dust.sock"


def send_lines(lines, path, wait, name="dust_ctl"):
    try:
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as sock:
            sock.settimeout(2.0)
            sock.connect(path)
            sock.sendall(f"req {name}\n".encode())
            ack = sock.recv(1024).decode(errors="replace").strip()
            if not ack.startswith("OK"):
                print(f"接管请求被拒绝：{ack}", file=sys.stderr)
                return 1
            for line in lines:
                sock.sendall((line + "\n").encode())
                if wait > 0.0:
                    time.sleep(wait)
            sock.sendall(b"bye\n")
            sock.shutdown(socket.SHUT_WR)
            while True:
                chunk = sock.recv(4096)
                if not chunk:
                    break
                text = chunk.decode(errors="replace")
                for resp in text.splitlines():
                    if resp and resp != "OK bye":
                        print(resp)
    except OSError as error:
        print(f"连接 {path} 失败：{error}", file=sys.stderr)
        print("确认 dust_app 在跑、且构建时开了 CONFIG_DUST_CMD_SHELL_SOCKET", file=sys.stderr)
        return 1
    return 0


def main():
    parser = argparse.ArgumentParser(description="往 dust_app 的 shell 套接字写命令")
    parser.add_argument("command", nargs="*", help="一条命令，按空格分词")
    parser.add_argument("-f", "--file", help="命令文件，每行一条")
    parser.add_argument("-w", "--wait", type=float, default=0.0, help="每条命令之间的间隔秒数")
    parser.add_argument("-p", "--path", default=SOCKET_PATH, help=f"套接字路径（默认 {SOCKET_PATH}）")
    args = parser.parse_args()

    lines = []
    if args.file:
        with open(args.file, "r", encoding="utf-8") as handle:
            lines += [line.strip() for line in handle if line.strip()]
    if args.command:
        lines.append(" ".join(args.command))

    if not lines:
        parser.error("没给命令：位置参数或 -f 二选一")

    return send_lines(lines, args.path, args.wait)


if __name__ == "__main__":
    sys.exit(main())
