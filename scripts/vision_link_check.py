#!/usr/bin/env python3
"""视觉共享内存链路端到端测试脚本（RobotToVision 遥测 + VisionCommand 下发 + 云台响应）。

测试前先让云台电机回正（sm_j -> 0°, up_pitch -> 0°），然后通过
/dev/shm/dust_vision_mailbox 下发 VisionCommand，结合 /tmp/dust.log 的
`vision: rx` 与 `imu_attitude` 验证：
  1) 上行链路：RobotToVision 500 Hz 刷新、四元数与 imu_attitude RPY 一致
  2) 下行链路：trd_vision 收到 mode=1 命令并转发给 trd_gimbal
  3) 方向约定：左转(+Yaw) -> Δimu_yaw > 0；右转(-Yaw) -> Δimu_yaw < 0；
               抬头(+Pitch) -> Δimu_pitch > 0；低头(-Pitch) -> Δimu_pitch < 0
  4) 释放控制：mode=0 正常释放

用法：
  ./scripts/vision_link_check.py                 # 回正后完整测试视觉链路
  ./scripts/vision_link_check.py --yaw-deg 12 --pitch-deg 8
  ./scripts/vision_link_check.py --dry-run       # 只预览步骤，不连接不动作
"""

from __future__ import annotations

import argparse
import math
import mmap
import os
import re
import socket
import statistics
import struct
import sys
import time
from dataclasses import dataclass
from pathlib import Path

ANSI_RE = re.compile(r"\x1b\[[0-9;?]*[A-Za-z]")
GIMBAL_YAW_RE = re.compile(r"imu_yaw=([-+0-9.]+).*?sm_j=([-+0-9.]+)")
VISION_RX_RE = re.compile(r"vision:\s+rx\s+seq=(\d+)\s+mode=(\d+)\s+yaw=([-+0-9.]+)\s+pitch=([-+0-9.]+)")
ATTITUDE_RE = re.compile(
    r"\bver=(\d+)\s+seq=(\d+)\s+dt=([-+0-9.]+)\s+"
    r"pitch=([-+0-9.]+)\s+roll=([-+0-9.]+)\s+yaw=([-+0-9.]+)\s+"
    r"gyro=([-+0-9.]+)/([-+0-9.]+)/([-+0-9.]+)\s+"
    r"accel=([-+0-9.]+)/([-+0-9.]+)/([-+0-9.]+)"
)

SHM_VERSION = 0x48520003
SHM_REGION_SIZE = 88
ROBOT_SLOT_OFFSET = 8
ROBOT_SLOT_SIZE = 40
ROBOT_SLOT_FMT = "<II4ffffHBB"

CMD_SLOT_OFFSET = 48
CMD_PAYLOAD_OFFSET = 56
CMD_PAYLOAD_FMT = "<B3Bffffff"  # mode, reserved[3], yaw, yaw_vel, yaw_acc, pitch, pitch_vel, pitch_acc

RAD_TO_DEG = 57.29577951308232
DEG_TO_RAD = 0.017453292519943295


def wrap_deg(deg: float) -> float:
    return (deg + 180.0) % 360.0 - 180.0


def clamp(val: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, val))


def line_count(path: str) -> int:
    p = Path(path)
    if not p.exists():
        return 0
    with p.open("rb") as f:
        return sum(1 for _ in f)


def quat_to_rpy_deg(q: tuple[float, float, float, float]) -> tuple[float, float, float]:
    q0, q1, q2, q3 = q
    norm = math.sqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3)
    if norm <= 0.0:
        return (0.0, 0.0, 0.0)
    q0, q1, q2, q3 = q0 / norm, q1 / norm, q2 / norm, q3 / norm
    yaw = math.atan2(2.0 * (q0 * q3 + q1 * q2), 2.0 * (q0 * q0 + q1 * q1) - 1.0) * RAD_TO_DEG
    roll = math.atan2(2.0 * (q0 * q1 + q2 * q3), 2.0 * (q0 * q0 + q3 * q3) - 1.0) * RAD_TO_DEG
    pitch = math.asin(clamp(2.0 * (q0 * q2 - q1 * q3), -1.0, 1.0)) * RAD_TO_DEG
    return (roll, pitch, yaw)


def signed_peak(vals: list[float]) -> float:
    return max(vals, key=lambda v: abs(v)) if vals else 0.0


@dataclass
class RobotState:
    t: float
    seq: int
    q: tuple[float, float, float, float]
    yaw_vel: float
    pitch_vel: float


@dataclass
class AttSample:
    pitch: float
    roll: float
    yaw: float
    gyro: tuple[float, float, float]


class IpcSession:
    def __init__(self, sock_path: str, name: str = "vision_link_check") -> None:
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


class ShmMailboxClient:
    def __init__(self, path: str) -> None:
        self.path = path
        self._fd: int | None = None
        self._mm: mmap.mmap | None = None

    def open(self) -> None:
        if not os.path.exists(self.path):
            raise FileNotFoundError(f"找不到共享内存 {self.path}，请确认 dust_app 已启动")
        fd = os.open(self.path, os.O_RDWR)
        try:
            st = os.fstat(fd)
            if st.st_size < SHM_REGION_SIZE:
                raise RuntimeError(f"共享内存大小异常 ({st.st_size} < {SHM_REGION_SIZE})")
            mm = mmap.mmap(fd, SHM_REGION_SIZE, access=mmap.ACCESS_WRITE)
            ver = struct.unpack_from("<I", mm, 0)[0]
            if ver != SHM_VERSION:
                mm.close()
                raise RuntimeError(f"共享内存版本不匹配 (0x{ver:08x} != 0x{SHM_VERSION:08x})")
            self._fd = fd
            self._mm = mm
        except Exception:
            os.close(fd)
            raise

    def read_robot(self, t_now: float) -> RobotState | None:
        if self._mm is None:
            return None
        for _ in range(8):
            s1 = struct.unpack_from("<I", self._mm, ROBOT_SLOT_OFFSET)[0]
            if s1 == 0 or (s1 & 1) != 0:
                continue
            buf = self._mm[ROBOT_SLOT_OFFSET : ROBOT_SLOT_OFFSET + ROBOT_SLOT_SIZE]
            s2 = struct.unpack_from("<I", self._mm, ROBOT_SLOT_OFFSET)[0]
            if s1 == s2:
                vals = struct.unpack(ROBOT_SLOT_FMT, buf)
                return RobotState(
                    t=t_now,
                    seq=vals[0],
                    q=(vals[2], vals[3], vals[4], vals[5]),
                    yaw_vel=vals[6],
                    pitch_vel=vals[7],
                )
        return None

    def write_command(self, mode: int, yaw_rad: float = 0.0, pitch_rad: float = 0.0) -> int:
        if self._mm is None:
            raise RuntimeError("共享内存未打开")
        seq = struct.unpack_from("<I", self._mm, CMD_SLOT_OFFSET)[0]
        if (seq & 1) != 0:
            seq += 1
        # 奇数态通知读端正在更新
        struct.pack_into("<I", self._mm, CMD_SLOT_OFFSET, seq + 1)
        payload = struct.pack(
            CMD_PAYLOAD_FMT,
            mode,
            0, 0, 0,
            yaw_rad, 0.0, 0.0,
            pitch_rad, 0.0, 0.0,
        )
        self._mm[CMD_PAYLOAD_OFFSET : CMD_PAYLOAD_OFFSET + len(payload)] = payload
        # 偶数态提交
        even_seq = seq + 2
        struct.pack_into("<I", self._mm, CMD_SLOT_OFFSET, even_seq)
        return even_seq

    def close(self) -> None:
        if self._mm is not None:
            try:
                self._mm.close()
            except OSError:
                pass
            self._mm = None
        if self._fd is not None:
            try:
                os.close(self._fd)
            except OSError:
                pass
            self._fd = None


def parse_attitudes(log_path: str, start_line: int, end_line: int | None = None) -> list[AttSample]:
    rows: list[AttSample] = []
    with Path(log_path).open("r", encoding="utf-8", errors="replace") as f:
        for idx, raw in enumerate(f, 1):
            if idx <= start_line:
                continue
            if end_line is not None and idx > end_line:
                break
            m = ATTITUDE_RE.search(ANSI_RE.sub("", raw))
            if m:
                rows.append(
                    AttSample(
                        pitch=float(m.group(4)),
                        roll=float(m.group(5)),
                        yaw=float(m.group(6)),
                        gyro=(float(m.group(7)), float(m.group(8)), float(m.group(9))),
                    )
                )
    return rows


def parse_vision_rx(log_path: str, start_line: int, end_line: int | None = None) -> list[tuple[int, int, float, float]]:
    rx_list: list[tuple[int, int, float, float]] = []
    with Path(log_path).open("r", encoding="utf-8", errors="replace") as f:
        for idx, raw in enumerate(f, 1):
            if idx <= start_line:
                continue
            if end_line is not None and idx > end_line:
                break
            m = VISION_RX_RE.search(ANSI_RE.sub("", raw))
            if m:
                rx_list.append((int(m.group(1)), int(m.group(2)), float(m.group(3)), float(m.group(4))))
    return rx_list


def parse_gimbal_yaw_last(log_path: str, start_line: int) -> tuple[float, float] | None:
    last = None
    with Path(log_path).open("r", encoding="utf-8", errors="replace") as f:
        for idx, raw in enumerate(f, 1):
            if idx <= start_line:
                continue
            m = GIMBAL_YAW_RE.search(ANSI_RE.sub("", raw))
            if m:
                last = (float(m.group(1)), float(m.group(2)))
    return last


def sample_shm(shm: ShmMailboxClient, dur: float) -> list[RobotState]:
    samples: list[RobotState] = []
    t0 = time.perf_counter()
    deadline = t0 + dur
    last_seq = -1
    while True:
        now = time.perf_counter()
        if now >= deadline:
            break
        s = shm.read_robot(now - t0)
        if s is not None and s.seq != last_seq:
            samples.append(s)
            last_seq = s.seq
        rem = deadline - time.perf_counter()
        if rem > 0:
            time.sleep(min(0.005, rem))
    return samples


def unwrap_yaw(vals: list[float]) -> list[float]:
    if not vals:
        return []
    out = [vals[0]]
    for v in vals[1:]:
        out.append(out[-1] + wrap_deg(v - out[-1]))
    return out


def main() -> int:
    ap = argparse.ArgumentParser(description="视觉共享内存链路端到端测试")
    ap.add_argument("--yaw-deg", type=float, default=10.0, help="Yaw 相对增量测试幅值（度，默认 10.0）")
    ap.add_argument("--pitch-deg", type=float, default=8.0, help="Pitch 相对增量测试幅值（度，默认 8.0）")
    ap.add_argument("--dwell", type=float, default=1.8, help="每步下发后观测时长（秒，默认 1.8）")
    ap.add_argument("--center-dwell", type=float, default=1.5, help="测前电机回正等待时长（秒，默认 1.5）")
    ap.add_argument("--skip-center", action="store_true", help="跳过测前电机回正")
    ap.add_argument("--sock", default="/tmp/dust.sock", help="IPC 套接字路径")
    ap.add_argument("--log", default="/tmp/dust.log", help="日志文件路径")
    ap.add_argument("--shm", default="/dev/shm/dust_vision_mailbox", help="视觉共享内存路径")
    ap.add_argument("--dry-run", action="store_true", help="只预览计划步骤，不连接不动作")
    args = ap.parse_args()

    yaw_amp = abs(args.yaw_deg)
    pitch_amp = clamp(abs(args.pitch_deg), 1.0, 14.0)

    steps = [
        ("左转 (+Yaw)", 1, +yaw_amp, 0.0, "yaw", +1),
        ("Yaw 回中", 1, -yaw_amp, 0.0, "return", 0),
        ("右转 (-Yaw)", 1, -yaw_amp, 0.0, "yaw", -1),
        ("Yaw 回中", 1, +yaw_amp, 0.0, "return", 0),
        ("抬头 (+Pitch)", 1, 0.0, +pitch_amp, "pitch", +1),
        ("Pitch 回中", 1, 0.0, -pitch_amp, "return", 0),
        ("低头 (-Pitch)", 1, 0.0, -pitch_amp, "pitch", -1),
        ("Pitch 回中", 1, 0.0, +pitch_amp, "return", 0),
        ("释放控制 (mode=0)", 0, 0.0, 0.0, "release", 0),
    ]

    if args.dry_run:
        print(f"[dry-run] sock={args.sock} log={args.log} shm={args.shm}")
        if not args.skip_center:
            print(f"[dry-run] 0. 测前电机回正: sm_j -> 0°, gimbal_target_up -> 0.00° (dwell={args.center_dwell:.1f}s)")
        print("[dry-run] 1. 启用 vision_enable=1，采集 0.8s RobotToVision 上行遥测")
        for i, (label, mode, dy, dp, _, _) in enumerate(steps, 2):
            print(
                f"[dry-run] {i}. {label:<18} -> mode={mode}, yaw={dy:+.1f}° ({dy * DEG_TO_RAD:+.4f} rad), "
                f"pitch={dp:+.1f}° ({dp * DEG_TO_RAD:+.4f} rad), dwell={args.dwell:.1f}s"
            )
        print("[dry-run] 结束: 写 mode=0，恢复回正目标角并关闭日志流")
        return 0

    if not os.path.isfile(args.log):
        print(f"!! 找不到日志文件 {args.log}", file=sys.stderr)
        return 1

    shm = ShmMailboxClient(args.shm)
    ipc: IpcSession | None = None
    yaw_center: float | None = None

    try:
        shm.open()
        ipc = IpcSession(args.sock, "vision_link_check")
        ipc.send("var set vision_enable 1")

        # 0. 测前先让电机回正
        n0 = line_count(args.log)
        ipc.send("log on gimbal_yaw")
        time.sleep(0.25)
        ipc.send("log off")
        gy = parse_gimbal_yaw_last(args.log, n0)
        if gy is None:
            print("!! 未能读取 gimbal_yaw（确认 SA 已开且无故障锁存）", file=sys.stderr)
            return 1
        imu_y0, sm_j0 = gy
        yaw_center = wrap_deg(imu_y0 - sm_j0)

        if not args.skip_center:
            print(f"0) 测前电机回正: 当前 imu_yaw={imu_y0:+.2f}°, sm_j={sm_j0:+.2f}° -> 设定 yaw={yaw_center:+.2f}°, up=0.00°")
            ipc.send(f"var set gimbal_target_small_yaw {yaw_center:.2f}")
            ipc.send("var set gimbal_target_up 0.00")
            time.sleep(args.center_dwell)

            n1 = line_count(args.log)
            ipc.send("log on gimbal_yaw")
            time.sleep(0.2)
            ipc.send("log off")
            gy2 = parse_gimbal_yaw_last(args.log, n1)
            if gy2 is not None:
                print(f"   回正到位: imu_yaw={gy2[0]:+.2f}°, sm_j={gy2[1]:+.2f}°")
        else:
            print(f"0) 跳过回正: 当前 imu_yaw={imu_y0:+.2f}°, sm_j={sm_j0:+.2f}°")

        # 1. 上行链路 (RobotToVision) 检查
        ipc.send("log on imu_attitude")
        time.sleep(0.15)
        up_start = line_count(args.log)
        up_shm = sample_shm(shm, 0.8)
        up_end = line_count(args.log)
        up_att = parse_attitudes(args.log, up_start, up_end)

        print("\n" + "=" * 78)
        print("【一、上行链路检查 (RobotToVision -> 视觉)】")
        if len(up_shm) >= 2:
            dt_shm = (up_shm[-1].t - up_shm[0].t)
            seq_diff = (up_shm[-1].seq - up_shm[0].seq) // 2
            hz_est = seq_diff / dt_shm if dt_shm > 0 else 0.0
            q_last = up_shm[-1].q
            q_norm = math.sqrt(sum(x * x for x in q_last))
            rq, pq, yq = quat_to_rpy_deg(q_last)
            print(f"  SHM 遥测: 采样 {len(up_shm)} 帧, 估算更新率 ≈ {hz_est:.1f} Hz, |q|={q_norm:.5f}")
            print(f"  SHM q->RPY: roll={rq:+.2f}°, pitch={pq:+.2f}°, yaw={yq:+.2f}°")
            if up_att:
                a_last = up_att[-1]
                err_max = max(abs(wrap_deg(rq - a_last.roll)), abs(pq - a_last.pitch), abs(wrap_deg(yq - a_last.yaw)))
                print(f"  imu_attitude: roll={a_last.roll:+.2f}°, pitch={a_last.pitch:+.2f}°, yaw={a_last.yaw:+.2f}° (最大差={err_max:.2f}°)")
        else:
            print(f"  !! RobotToVision 采样不足 ({len(up_shm)} 帧)")

        # 2. 下行链路 (VisionCommand -> trd_vision -> trd_gimbal) 逐方向测试
        print("\n【二、下行链路与方向测试 (视觉 -> VisionCommand -> 云台)】")
        checks_ok = True
        issues: list[str] = []

        for label, mode, dy_deg, dp_deg, axis_kind, exp_sign in steps:
            s_line = line_count(args.log)
            seq_written = shm.write_command(mode, dy_deg * DEG_TO_RAD, dp_deg * DEG_TO_RAD)
            shm_win = sample_shm(shm, args.dwell)
            e_line = line_count(args.log)

            atts = parse_attitudes(args.log, s_line, e_line)
            rx_evts = parse_vision_rx(args.log, s_line, e_line)

            if len(atts) < 10:
                print(f"  [{label}] !! imu_attitude 样本不足 ({len(atts)} 帧)")
                checks_ok = False
                issues.append(f"{label}: imu_attitude 样本不足")
                continue

            yaws_u = unwrap_yaw([a.yaw for a in atts])
            steady_n = max(10, int(len(atts) * 0.3))
            dyaw = statistics.fmean(yaws_u[-steady_n:]) - yaws_u[0]
            dpitch = statistics.fmean(a.pitch for a in atts[-steady_n:]) - atts[0].pitch
            yv_peak = signed_peak([s.yaw_vel for s in shm_win])
            pv_peak = signed_peak([s.pitch_vel for s in shm_win])

            rx_tag = f"rx(mode={rx_evts[-1][1]})" if rx_evts else "rx(保持mode)"

            if axis_kind == "yaw":
                ok = (dyaw * exp_sign) > 2.0
                status = "PASS" if ok else "FAIL"
                if not ok:
                    checks_ok = False
                    issues.append(f"{label}: 期望 Δyaw {('>' if exp_sign > 0 else '<')} 0，实测 {dyaw:+.2f}°")
                print(
                    f"  [{label:<14}] {status} | shm_seq={seq_written} {rx_tag} | "
                    f"Δyaw={dyaw:+6.2f}° (耦合 Δpitch={dpitch:+.2f}°) | shm.yaw_vel峰={yv_peak:+.2f} rad/s"
                )
            elif axis_kind == "pitch":
                ok = (dpitch * exp_sign) > 2.0
                status = "PASS" if ok else "FAIL"
                if not ok:
                    checks_ok = False
                    issues.append(f"{label}: 期望 Δpitch {('>' if exp_sign > 0 else '<')} 0，实测 {dpitch:+.2f}°")
                print(
                    f"  [{label:<14}] {status} | shm_seq={seq_written} {rx_tag} | "
                    f"Δpitch={dpitch:+6.2f}° (耦合 Δyaw={dyaw:+.2f}°) | shm.pitch_vel峰={pv_peak:+.2f} rad/s"
                )
            elif axis_kind == "release":
                ok = any(ev[1] == 0 for ev in rx_evts)
                status = "PASS" if ok else "WARN"
                if not ok:
                    issues.append("未在日志中捕获到 mode=0 释放回执（可能此前已处于 mode=0）")
                print(f"  [{label:<18}] {status} | shm_seq={seq_written} {rx_tag} | 结束控制接管")
            else:
                print(f"  [{label:<14}] OK   | Δyaw={dyaw:+6.2f}°, Δpitch={dpitch:+6.2f}°")

        print("\n" + "=" * 78)
        if checks_ok and not issues:
            print("结论: 视觉共享内存收发与方向完全正常（左转=+Yaw，抬头=+Pitch，低头=-Pitch）。")
        else:
            print("结论: 存在以下异常/提示：")
            for it in issues:
                print(f"  ! {it}")
        print("=" * 78)
        return 0 if checks_ok else 2

    except KeyboardInterrupt:
        print("\n收到中止信号，正在释放视觉控制并回正…", file=sys.stderr)
        return 130
    except (OSError, RuntimeError) as exc:
        print(f"!! 运行失败: {exc}", file=sys.stderr)
        return 1
    finally:
        try:
            shm.write_command(0, 0.0, 0.0)
        except Exception:
            pass
        shm.close()
        if ipc is not None:
            if yaw_center is not None:
                try:
                    ipc.send(f"var set gimbal_target_small_yaw {yaw_center:.2f}")
                    ipc.send("var set gimbal_target_up 0.00")
                    time.sleep(0.3)
                except OSError:
                    pass
            try:
                ipc.send("log off")
            except OSError:
                pass
            ipc.close()


if __name__ == "__main__":
    raise SystemExit(main())
