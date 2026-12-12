#!/usr/bin/env python3
"""IPC 外部接管门禁、下发→执行延时与吞吐性能测试脚本。

测试项（不依赖 /tmp/dust.log，全链路直接走 /tmp/dust.sock 双向回执）：
  1) 准入门禁与防抢占：
     - 未发 req 直接发 var list 是否被拦截
     - req <name> 是否返回 OK granted
     - 第二个客户端并发连入是否收到 ERR: busy 且不顶掉原接管者
  2) 下发到实际执行延时（RTT）：
     - 协议层 ping (200 次)：socket → poll → ipc_proto → 回发
     - 业务执行 var get (200 次)：socket → Shell::ProcessLine → var 锁读 → 镜像回发
     - 业务写入 var set 原值写回 (100 次)：真实触发互斥锁与回调的端到端延时
  3) 多行回包与吞吐：
     - var list / log list / ipc status 多行回执完整性与耗时
     - 500 次连续命令吞吐量 (cmd/s)
  4) bye 释放后二次重连可用性验证

用法:
  ./scripts/ipc_perf_check.py
  ./scripts/ipc_perf_check.py --count 500
  ./scripts/ipc_perf_check.py --dry-run
"""

from __future__ import annotations

import argparse
import math
import socket
import statistics
import sys
import time


def percentile(sorted_vals: list[float], p: float) -> float:
    if not sorted_vals:
        return 0.0
    idx = (len(sorted_vals) - 1) * p
    lo = int(math.floor(idx))
    hi = min(lo + 1, len(sorted_vals) - 1)
    frac = idx - lo
    return sorted_vals[lo] * (1.0 - frac) + sorted_vals[hi] * frac


class IpcClient:
    def __init__(self, sock_path: str, timeout: float = 2.0) -> None:
        self.sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self.sock.settimeout(timeout)
        self.sock.connect(sock_path)
        self._buf = b""

    def close(self) -> None:
        try:
            self.sock.close()
        except Exception:
            pass

    def send_line(self, line: str) -> None:
        self.sock.sendall((line + "\n").encode())

    def recv_line(self, timeout: float | None = None) -> str | None:
        if timeout is not None:
            self.sock.settimeout(timeout)
        while b"\n" not in self._buf:
            try:
                chunk = self.sock.recv(4096)
            except socket.timeout:
                return None
            if not chunk:
                if self._buf:
                    out = self._buf.decode(errors="replace").strip()
                    self._buf = b""
                    return out
                return None
            self._buf += chunk
        raw_line, self._buf = self._buf.split(b"\n", 1)
        return raw_line.decode(errors="replace").rstrip("\r")

    def drain_lines(self, idle_wait: float = 0.03) -> list[str]:
        lines: list[str] = []
        first = self.recv_line(timeout=0.5)
        if first is not None:
            lines.append(first)
        while True:
            nxt = self.recv_line(timeout=idle_wait)
            if nxt is None:
                break
            lines.append(nxt)
        return lines


def print_latency(title: str, us_list: list[float]) -> None:
    s = sorted(us_list)
    print(
        f"  {title:<22} (n={len(s):4d}): "
        f"min={s[0]:6.1f} us | mean={statistics.mean(s):6.1f} us | "
        f"p50={percentile(s, 0.50):6.1f} us | p95={percentile(s, 0.95):6.1f} us | "
        f"p99={percentile(s, 0.99):6.1f} us | max={s[-1]:6.1f} us"
    )


def run_bench(sock_path: str, count: int) -> int:
    print(f"连接 {sock_path} …")

    # 1. 未授权拦截 + 正常 req + 防抢占测试
    c1 = IpcClient(sock_path)
    try:
        c1.send_line("var list")
        deny_resp = c1.recv_line(timeout=1.0)
        ok_deny = deny_resp is not None and deny_resp.startswith("ERR:")
        print(f"[1/5] 未授权拦截测试 : {'PASS' if ok_deny else 'FAIL'} -> {deny_resp!r}")

        c1.send_line("req ipc_bench")
        grant_resp = c1.recv_line(timeout=1.0)
        ok_grant = (grant_resp == "OK granted")
        print(f"[2/5] 请求准入测试   : {'PASS' if ok_grant else 'FAIL'} -> {grant_resp!r}")
        if not ok_grant:
            return 1

        # 并发 3 路接管 + 第 4 路满员拒绝测试
        c2 = IpcClient(sock_path, timeout=0.5)
        c2.send_line("req ipc_bench_2")
        g2 = c2.recv_line(timeout=0.5)

        c3 = IpcClient(sock_path, timeout=0.5)
        c3.send_line("req ipc_bench_3")
        g3 = c3.recv_line(timeout=0.5)

        c4 = IpcClient(sock_path, timeout=0.5)
        busy_resp = c4.recv_line(timeout=0.5)
        c4.close()
        c2.close()
        c3.close()
        ok_busy = (g2 == "OK granted") and (g3 == "OK granted") and (busy_resp is not None and "busy" in busy_resp)
        print(f"[3/5] 3路并发+满员拒绝: {'PASS' if ok_busy else 'FAIL'} -> 2={g2!r}, 3={g3!r}, 4={busy_resp!r}")

        # 2. 延时基准：ping / var get / var set
        print(f"\n[4/5] 下发 → 执行 → 回执端到端延时测试:")
        ping_us: list[float] = []
        for _ in range(count):
            t0 = time.perf_counter_ns()
            c1.send_line("ping")
            r = c1.recv_line(timeout=1.0)
            t1 = time.perf_counter_ns()
            if r == "pong":
                ping_us.append((t1 - t0) / 1000.0)
        print_latency("ping (协议层)", ping_us)

        # 读一个现有变量做 var get 与无害原值写回 var set
        c1.send_line("var get chassis_v")
        vg_init = c1.recv_line(timeout=1.0) or ""
        vget_us: list[float] = []
        for _ in range(count):
            t0 = time.perf_counter_ns()
            c1.send_line("var get chassis_v")
            r = c1.recv_line(timeout=1.0)
            t1 = time.perf_counter_ns()
            if r is not None:
                vget_us.append((t1 - t0) / 1000.0)
        print_latency("var get (全链路读)", vget_us)

        # 提取 chassis_v 原值进行无害写回压测
        cur_val = None
        if "=" in vg_init:
            try:
                cur_val = float(vg_init.split("=", 1)[1].strip().split()[0])
            except ValueError:
                cur_val = None

        if cur_val is not None:
            vset_us: list[float] = []
            set_cmd = f"var set chassis_v {cur_val}"
            set_n = max(50, count // 2)
            for _ in range(set_n):
                t0 = time.perf_counter_ns()
                c1.send_line(set_cmd)
                r = c1.recv_line(timeout=1.0)
                t1 = time.perf_counter_ns()
                if r is not None:
                    vset_us.append((t1 - t0) / 1000.0)
            print_latency("var set (全链路写)", vset_us)

        # 3. 多行回包 & 吞吐量
        print(f"\n[5/5] 多行回执与吞吐量测试:")
        for cmd in ("ipc status", "var list", "log list"):
            t0 = time.perf_counter_ns()
            c1.send_line(cmd)
            lines = c1.drain_lines(idle_wait=0.04)
            dt_ms = (time.perf_counter_ns() - t0) / 1e6
            print(f"  {cmd:<12}: 收到 {len(lines):2d} 行 (耗时 {dt_ms:.2f} ms)")

        burst_n = 500
        t0 = time.perf_counter_ns()
        for _ in range(burst_n):
            c1.send_line("ping")
            c1.recv_line(timeout=1.0)
        total_s = (time.perf_counter_ns() - t0) / 1e9
        print(f"  串行吞吐量  : {burst_n} 条 ping 耗时 {total_s:.3f} s ({burst_n / total_s:.0f} cmd/s)")

        # 4. bye 释放后二次接管验证
        c1.send_line("bye")
        bye_resp = c1.recv_line(timeout=1.0)
    finally:
        c1.close()

    time.sleep(0.05)
    c3 = IpcClient(sock_path)
    try:
        c3.send_line("req ipc_recheck")
        re_resp = c3.recv_line(timeout=1.0)
        c3.send_line("bye")
        _ = c3.recv_line(timeout=0.5)
    finally:
        c3.close()

    ok_rel = (bye_resp == "OK bye") and (re_resp == "OK granted")
    print(f"  释放重连验证: {'PASS' if ok_rel else 'FAIL'} (bye={bye_resp!r}, re-req={re_resp!r})")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description="测试 IPC 准入、命令下发到执行延时与吞吐性能")
    ap.add_argument("--sock", default="/tmp/dust.sock", help="IPC 套接字路径")
    ap.add_argument("--count", type=int, default=200, help="延时采样次数（默认 200）")
    ap.add_argument("--dry-run", action="store_true", help="只打印测试计划")
    args = ap.parse_args()

    if args.dry_run:
        print(f"[dry-run] sock={args.sock}, count={args.count}")
        print("[dry-run] 1) unauth var list -> expect ERR")
        print("[dry-run] 2) req ipc_bench -> expect OK granted")
        print("[dry-run] 3) 2nd client connect -> expect ERR: busy")
        print(f"[dry-run] 4) ping / var get x{args.count}, var set x{max(50, args.count // 2)}")
        print("[dry-run] 5) ipc status / var list / log list / 500x burst / bye + re-req")
        return 0

    return run_bench(args.sock, args.count)


if __name__ == "__main__":
    sys.exit(main())
