#!/usr/bin/env python3
"""下 pitch 一键流程：小 yaw 归零 → 下 pitch 碰限位标零（最低=0°）→ 重力 + 动力学辨识。

步骤：
  1) 小 yaw 归零：读取 imu_yaw / sm_j，将世界角拉回使 |sm_j| <= 1.5°；
  2) 设置零点：下发 gimbal_cmd_ 5，等下 pitch 探完最低/最高限位并把最低点设为 0°；
  3) 辨识：按实测行程自动跑阶段 1（重力辨识 + 拟合）与阶段 2（惯量/阻尼辨识 + 拟合）。

用法：
  ./scripts/gimbal_down_full_id.py
  ./scripts/gimbal_down_full_id.py --skip-dyn     # 只做归零 + 标零 + 重力辨识
  ./scripts/gimbal_down_full_id.py --dry-run
"""

from __future__ import annotations

import argparse
import re
import socket
import subprocess
import sys
import time
from pathlib import Path

ANSI_RE = re.compile(r"\x1b\[[0-9;?]*[A-Za-z]")
YAW_RE = re.compile(
    r"\bworld_tgt=([-+0-9.]+)\s+imu_yaw=([-+0-9.]+)\s+"
    r"big_j=([-+0-9.]+)\s+big_w=([-+0-9.]+)\s+big_tau=([-+0-9.]+)\s+"
    r"sm_j=([-+0-9.]+)\s+sm_w=([-+0-9.]+)\s+sm_tau=([-+0-9.]+)"
)
CALIB_DONE_RE = re.compile(r"down_pitch limit calib done: span=\[0\.00,\s*([-+0-9.]+)\] deg.*new zero_offset=([-+0-9.]+) deg")
CALIB_ABORT_RE = re.compile(r"down_pitch limit calib aborted:.*")


class IpcSession:
    def __init__(self, sock_path: str, name: str = "down_full_id") -> None:
        self.sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self.sock.settimeout(2.0)
        self.sock.connect(sock_path)
        self.sock.sendall(f"req {name}\n".encode())
        ack = self.sock.recv(1024).decode(errors="replace").strip()
        if not ack.startswith("OK"):
            self.sock.close()
            raise RuntimeError(f"IPC 准入被拒绝: {ack}")

    def send(self, cmd: str) -> None:
        self.sock.sendall((cmd + "\n").encode())
        time.sleep(0.02)

    def close(self) -> None:
        try:
            self.sock.sendall(b"bye\n")
        except OSError:
            pass
        self.sock.close()


def wrap_deg(deg: float) -> float:
    return (deg + 180.0) % 360.0 - 180.0


def line_count(log_path: str) -> int:
    p = Path(log_path)
    if not p.exists():
        return 0
    with p.open("rb") as f:
        return sum(1 for _ in f)


def read_new_lines(log_path: str, start_line: int) -> list[str]:
    p = Path(log_path)
    if not p.exists():
        return []
    out = []
    with p.open("r", errors="replace") as f:
        for idx, raw in enumerate(f, 1):
            if idx > start_line:
                out.append(ANSI_RE.sub("", raw))
    return out


def step1_zero_small_yaw(sock_path: str, log_path: str) -> None:
    print("==> [1/3] 小 yaw 归零…")
    ipc = IpcSession(sock_path, "down_full_id")
    try:
        mark = line_count(log_path)
        ipc.send("log on gimbal_yaw")
        time.sleep(0.3)
        ipc.send("log off gimbal_yaw")
        time.sleep(0.1)

        latest = None
        for line in read_new_lines(log_path, mark):
            m = YAW_RE.search(line)
            if m:
                latest = (float(m.group(2)), float(m.group(6)))
        if latest is None:
            raise RuntimeError("未读到 gimbal_yaw 日志，请确认程序以 | tee /tmp/dust.log 启动")

        imu_yaw, sm_j = latest
        yaw_center = wrap_deg(imu_yaw - sm_j)
        print(f"    当前 imu_yaw={imu_yaw:+.2f}°, sm_j={sm_j:+.2f}° → 目标 {yaw_center:+.2f}°")
        if abs(sm_j) > 1.5:
            ipc.send(f"var set gimbal_target_small_yaw {yaw_center:.2f}")

        ipc.send("log on gimbal_yaw")
        deadline = time.monotonic() + 3.0
        settled = False
        while time.monotonic() < deadline:
            time.sleep(0.15)
            lines = read_new_lines(log_path, mark)
            for line in reversed(lines):
                m = YAW_RE.search(line)
                if m:
                    cur_sm = float(m.group(6))
                    if abs(cur_sm) <= 1.5:
                        print(f"    小 yaw 已归位：sm_j={cur_sm:+.2f}°")
                        settled = True
                        break
            if settled:
                break
        ipc.send("log off gimbal_yaw")
        if not settled:
            raise RuntimeError("小 yaw 在 3.0s 内未回到 ±1.5°，中止标定")
    finally:
        ipc.close()


def step2_calib_down_pitch(sock_path: str, log_path: str) -> tuple[float, float]:
    print("\n==> [2/3] 标定下 pitch 限位（最低点=0°）…")
    mark = line_count(log_path)
    ipc = IpcSession(sock_path, "down_full_id")
    try:
        ipc.send("var set gimbal_target_up 0")
        ipc.send("var set gimbal_cmd_ 252")
    finally:
        ipc.close()

    deadline = time.monotonic() + 18.0
    while time.monotonic() < deadline:
        time.sleep(0.25)
        for line in read_new_lines(log_path, mark):
            m = CALIB_DONE_RE.search(line)
            if m:
                span_max = float(m.group(1))
                new_zero = float(m.group(2))
                print(f"    标定成功：行程 [0.00°, {span_max:.2f}°]，new zero_offset={new_zero:.2f}°")
                time.sleep(1.5)   # 等 ReturnTarget 稳态退出
                return span_max, new_zero
            if CALIB_ABORT_RE.search(line):
                raise RuntimeError(line.strip())
    raise RuntimeError("等待下 pitch 限位标定超时（18s）")


def step3_identify(scripts_dir: Path, sock_path: str, log_path: str, span_max: float, skip_dyn: bool) -> None:
    vmin = max(5, int(round(0.10 * span_max)))
    vmax = min(int(span_max - 3.0), 60)
    mid = round(0.5 * (vmin + vmax), 1)

    print(f"\n==> [3/3] 开始下 pitch 辨识（安全范围 [{vmin}°, {vmax}°]，动力学中点 {mid:.1f}°）…")
    print("--- 阶段 1：准静态重力辨识 ---")
    subprocess.run(
        [str(scripts_dir / "gimbal_down_excite.sh"), "-p", sock_path, "-l", log_path,
         "--min", f"{vmin}", "--max", f"{vmax}"],
        check=True,
    )
    subprocess.run([sys.executable, str(scripts_dir / "gimbal_down_fit.py")], check=True)

    if not skip_dyn:
        print("\n--- 阶段 2：动力学惯量/阻尼辨识 ---")
        subprocess.run(
            [str(scripts_dir / "gimbal_down_dyn_excite.sh"), "-p", sock_path, "-l", log_path,
             "--mid", f"{mid:.1f}"],
            check=True,
        )
        subprocess.run([sys.executable, str(scripts_dir / "gimbal_down_dyn_fit.py")], check=True)


def main() -> int:
    ap = argparse.ArgumentParser(description="下 pitch 一键：小 yaw 归零 → 标零 → 辨识")
    ap.add_argument("-p", "--sock", default="/tmp/dust.sock", help="IPC 套接字路径")
    ap.add_argument("-l", "--log", default="/tmp/dust.log", help="日志文件路径")
    ap.add_argument("--skip-dyn", action="store_true", help="跳过阶段 2 动力学辨识")
    ap.add_argument("-n", "--dry-run", action="store_true", help="只预览流程")
    args = ap.parse_args()

    if args.dry_run:
        print("[dry-run] 1) 小 yaw 归零 → 2) gimbal_cmd_=5 标定下 pitch(最低=0°) → 3) 阶段1重力 + 阶段2动力学辨识")
        return 0

    scripts_dir = Path(__file__).resolve().parent
    try:
        step1_zero_small_yaw(args.sock, args.log)
        span_max, new_zero = step2_calib_down_pitch(args.sock, args.log)
        step3_identify(scripts_dir, args.sock, args.log, span_max, args.skip_dyn)
        print(f"\n全部完成！请将 zero_offset={new_zero:.2f}f * kDegToRad 与限位 [0, {span_max:.1f}°] 写入 trd_gimbal.hpp。")
        return 0
    except (OSError, RuntimeError, subprocess.CalledProcessError) as exc:
        print(f"!! 流程失败: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
