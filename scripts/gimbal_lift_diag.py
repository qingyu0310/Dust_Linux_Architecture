#!/usr/bin/env python3
"""下 Pitch 抬升故障一键只读诊断脚本（不发任何控制指令）。

依次短时采样 `ecat_remote`、`ecat_gimbal`、`gimbal_yaw`、`gimbal_pitch_down`
四路 DBG 日志流（总计约 2 秒），逐层排查为什么抬升不动：
  1) 遥控 SA 总开关 (`Control::Robot`, bit0) 是否开启
  2) 四路达妙电机状态 (`st`: 0=未上电, 1=失能, 2=使能, 3=错误)
  3) 小 yaw 抬升门禁 (`|sm_j| <= 2.0°` 才放行 `down_pitch`)
  4) `down_pitch` 当前目标角 `target`、实测关节角 `now`、角速度与输出力矩 `torque`

用法：
  ./scripts/gimbal_lift_diag.py
  ./scripts/gimbal_lift_diag.py --dur 0.5
  ./scripts/gimbal_lift_diag.py --dry-run
"""

from __future__ import annotations

import argparse
import os
import re
import socket
import statistics
import sys
import time
from pathlib import Path

ANSI_RE = re.compile(r"\x1b\[[0-9;?]*[A-Za-z]")
REMOTE_RE = re.compile(r"\bseq=(\d+)\s+tick_us=\d+\s+axis=([-+0-9./]+)\s+ctrl=0x([0-9a-fA-F]+)\s+status=0x([0-9a-fA-F]+)")
ECAT_GIMBAL_RE = re.compile(
    r"\bst=(\d+)/(\d+)/(\d+)/(\d+)\s+"
    r"pos=([-+0-9.]+)/([-+0-9.]+)/([-+0-9.]+)/([-+0-9.]+)\s+"
    r"omega=([-+0-9.]+)/([-+0-9.]+)/([-+0-9.]+)/([-+0-9.]+)\s+"
    r"torque=([-+0-9.]+)/([-+0-9.]+)/([-+0-9.]+)/([-+0-9.]+)"
)
YAW_RE = re.compile(r"\bworld_tgt=([-+0-9.]+)\s+imu_yaw=([-+0-9.]+).*?\bsm_j=([-+0-9.]+)")
DOWN_RE = re.compile(r"\btarget=([-+0-9.]+)\s+now=([-+0-9.]+)\s+omega=([-+0-9.]+)\s+torque=([-+0-9.]+)")

STATE_NAMES = {0: "未上电", 1: "失能", 2: "使能", 3: "错误"}
SLOT_NAMES = ("BigYaw(0)", "SmallYaw(1)", "UpPitch(2)", "DownPitch(3)")


def line_count(path: str) -> int:
    p = Path(path)
    if not p.exists():
        return 0
    with p.open("rb") as f:
        return sum(1 for _ in f)


class IpcSession:
    def __init__(self, sock_path: str, name: str = "lift_diag") -> None:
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

    def close(self) -> None:
        try:
            self.sock.sendall(b"bye\n")
        except OSError:
            pass
        try:
            self.sock.close()
        except OSError:
            pass


def sample_stream(ipc: IpcSession, log_path: str, stream: str, dur: float) -> list[str]:
    s_line = line_count(log_path)
    ipc.send(f"log on {stream}")
    time.sleep(dur)
    ipc.send("log off")
    time.sleep(0.08)
    lines: list[str] = []
    with Path(log_path).open("r", encoding="utf-8", errors="replace") as f:
        for idx, raw in enumerate(f, 1):
            if idx > s_line:
                lines.append(ANSI_RE.sub("", raw).strip())
    return lines


def main() -> int:
    ap = argparse.ArgumentParser(description="下 Pitch 抬升故障只读诊断")
    ap.add_argument("--dur", type=float, default=0.45, help="每路日志采样时长（秒，默认 0.45）")
    ap.add_argument("--sock", default="/tmp/dust.sock", help="IPC 套接字路径")
    ap.add_argument("--log", default="/tmp/dust.log", help="日志文件路径")
    ap.add_argument("--dry-run", action="store_true", help="只预览采样步骤")
    args = ap.parse_args()

    if args.dry_run:
        print(f"[dry-run] 依次只读采集 ecat_remote, ecat_gimbal, gimbal_yaw, gimbal_pitch_down 各 {args.dur:.2f}s")
        return 0

    if not os.path.isfile(args.log):
        print(f"!! 找不到日志 {args.log}", file=sys.stderr)
        return 1

    ipc = IpcSession(args.sock, "lift_diag")
    try:
        rem_lines = sample_stream(ipc, args.log, "ecat_remote", args.dur)
        ecat_lines = sample_stream(ipc, args.log, "ecat_gimbal", args.dur)
        yaw_lines = sample_stream(ipc, args.log, "gimbal_yaw", args.dur)
        down_lines = sample_stream(ipc, args.log, "gimbal_pitch_down", args.dur)
    finally:
        try:
            ipc.send("log off")
        except OSError:
            pass
        ipc.close()

    reasons: list[str] = []
    print("\n" + "=" * 78)
    print("【一、遥控使能 (ecat_remote)】")
    rem_matches = [REMOTE_RE.search(l) for l in rem_lines]
    rem_matches = [m for m in rem_matches if m]
    if rem_matches:
        m = rem_matches[-1]
        ctrl = int(m.group(3), 16)
        st = int(m.group(4), 16)
        sa_on = (ctrl & 0x1) != 0
        rx_ok = (st & 0x1) != 0
        print(f"  status=0x{st:02x} (遥控在线={rx_ok}) | ctrl=0x{ctrl:08x} | SA总开关(bit0)={'开' if sa_on else '关'}")
        if not rx_ok:
            reasons.append("未收到有效遥控帧 (status bit0=0)。")
        elif not sa_on:
            reasons.append("遥控器 SA 总开关未打开（Control::Robot=0），所有云台电机锁零失能。")
    else:
        print("  !! 未采到 ecat_remote 日志")

    print("\n【二、四槽电机状态 (ecat_gimbal)】")
    ec_matches = [ECAT_GIMBAL_RE.search(l) for l in ecat_lines]
    ec_matches = [m for m in ec_matches if m]
    if ec_matches:
        m = ec_matches[-1]
        sts = [int(m.group(i + 1)) for i in range(4)]
        poss = [float(m.group(i + 5)) for i in range(4)]
        oms = [float(m.group(i + 9)) for i in range(4)]
        taus = [float(m.group(i + 13)) for i in range(4)]
        for i in range(4):
            st_s = STATE_NAMES.get(sts[i], f"未知({sts[i]})")
            print(f"  {SLOT_NAMES[i]:<13}: st={sts[i]}({st_s}) | pos={poss[i]:+.3f} rad | ω={oms[i]:+.2f} rad/s | τ={taus[i]:+.2f} N·m")
        if sts[3] != 2:
            reasons.append(f"DownPitch(槽3) 电机状态为 {sts[3]}({STATE_NAMES.get(sts[3], '?')})，未进入使能态(2)。")
        if 3 in sts:
            reasons.append("存在电机报错 (st=3)，GimbalGuard 已触发错误锁存并锁零所有力矩。")
    else:
        print("  !! 未采到 ecat_gimbal 日志")

    print("\n【三、小 Yaw 门禁 (gimbal_yaw)】")
    yw_matches = [YAW_RE.search(l) for l in yaw_lines]
    yw_matches = [m for m in yw_matches if m]
    sm_j = None
    if yw_matches:
        sm_js = [float(m.group(3)) for m in yw_matches]
        sm_j = statistics.fmean(sm_js)
        print(f"  world_tgt={float(yw_matches[-1].group(1)):+.2f}° | imu_yaw={float(yw_matches[-1].group(2)):+.2f}° | sm_j={sm_j:+.2f}° (门禁要求 |sm_j| <= 2.00°)")
        if abs(sm_j) > 2.0:
            reasons.append(f"小 yaw 门禁锁住：当前 sm_j={sm_j:+.2f}° 超出 ±2.00° 零位窗口，normal_coop 会把 down_pitch 锁在原地。")
    else:
        print("  !! 未采到 gimbal_yaw 日志")

    print("\n【四、下 Pitch 控制器输出 (gimbal_pitch_down)】")
    dn_matches = [DOWN_RE.search(l) for l in down_lines]
    dn_matches = [m for m in dn_matches if m]
    if dn_matches:
        tgts = [float(m.group(1)) for m in dn_matches]
        nows = [float(m.group(2)) for m in dn_matches]
        oms = [float(m.group(3)) for m in dn_matches]
        taus = [float(m.group(4)) for m in dn_matches]
        tgt_m = statistics.fmean(tgts)
        now_m = statistics.fmean(nows)
        tau_m = statistics.fmean(taus)
        om_m = statistics.fmean(oms)
        print(f"  target={tgt_m:+.2f}° | now={now_m:+.2f}° | 误差={now_m - tgt_m:+.2f}° | omega={om_m:+.3f} rad/s | torque={tau_m:+.2f} N·m")
        if abs(tgt_m - now_m) < 1.0 and now_m < 40.0:
            if sm_j is not None and abs(sm_j) > 2.0:
                reasons.append(f"down_pitch target 被门禁钳位在 {tgt_m:+.2f}°（等 sm_j 回 ±2° 内才会给 45°）。")
            else:
                reasons.append(f"down_pitch 当前 target={tgt_m:+.2f}°（未设为 45°），可能处于 LiftDown(cmd=3) 或标定后未重新抬升。")
        elif abs(tgt_m - now_m) > 3.0 and abs(om_m) < 0.05:
            reasons.append(f"target={tgt_m:+.2f}° 与 now={now_m:+.2f}° 相差 {tgt_m - now_m:+.2f}° 但几乎不动 (omega={om_m:+.3f})，请检查力矩 {tau_m:+.2f} N·m 是否不足、卡死或被限位/过流锁存。")
    else:
        print("  !! 未采到 gimbal_pitch_down 日志")

    print("\n【五、诊断结论】")
    if reasons:
        for i, r in enumerate(reasons, 1):
            print(f"  {i}) {r}")
    else:
        print("  ✓ 门禁、使能与控制输出均正常（可能已在目标位或正在平滑抬升中）。")
    print("=" * 78)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
