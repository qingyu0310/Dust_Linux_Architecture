#!/usr/bin/env python3
"""操控云台遍历各个方向，验证 IMU 姿态角、陀螺仪、加速度计与视觉共享内存方向。

通过 /tmp/dust.sock 依次下发 Yaw / Pitch / 斜向目标角，采集 /tmp/dust.log 的
`imu_attitude` 日志流（以及可选的 /dev/shm/dust_vision_mailbox `RobotToVision` 槽），
逐段输出欧拉角变化、陀螺仪角速度积分与峰值、加速度计重力方向比对、
四元数一致性和自动方向诊断告警。

用法：
  ./scripts/imu_dir_check.py                     # 默认测试 Yaw/Pitch/斜向
  ./scripts/imu_dir_check.py --axes yaw          # 只测 Yaw 方向
  ./scripts/imu_dir_check.py --axes pitch        # 只测 Pitch 方向
  ./scripts/imu_dir_check.py --no-diag           # 跳过斜向测试
  ./scripts/imu_dir_check.py --dry-run           # 只预览动作序列，不连接不动作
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
ATTITUDE_RE = re.compile(
    r"\bver=(\d+)\s+seq=(\d+)\s+dt=([-+0-9.]+)\s+"
    r"pitch=([-+0-9.]+)\s+roll=([-+0-9.]+)\s+yaw=([-+0-9.]+)\s+"
    r"gyro=([-+0-9.]+)/([-+0-9.]+)/([-+0-9.]+)\s+"
    r"accel=([-+0-9.]+)/([-+0-9.]+)/([-+0-9.]+)"
)

SHM_VERSION = 0x48520003
SHM_REGION_SIZE = 88
SHM_ROBOT_SLOT_OFFSET = 8
SHM_ROBOT_SLOT_SIZE = 40
SHM_ROBOT_SLOT_FMT = "<II4ffffHBB"

GRAVITY = 9.807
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


def signed_peak(vals: list[float]) -> float:
    if not vals:
        return 0.0
    return max(vals, key=lambda v: abs(v))


def quat_to_rpy_deg(q: tuple[float, float, float, float]) -> tuple[float, float, float]:
    """与 algorithm/filter/quaternion/quaternion.cpp 保持完全一致的 ZYX 换算。"""
    q0, q1, q2, q3 = q
    norm = math.sqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3)
    if norm <= 0.0:
        return (0.0, 0.0, 0.0)
    q0, q1, q2, q3 = q0 / norm, q1 / norm, q2 / norm, q3 / norm
    yaw = math.atan2(2.0 * (q0 * q3 + q1 * q2), 2.0 * (q0 * q0 + q1 * q1) - 1.0) * RAD_TO_DEG
    roll = math.atan2(2.0 * (q0 * q1 + q2 * q3), 2.0 * (q0 * q0 + q3 * q3) - 1.0) * RAD_TO_DEG
    sinp = clamp(2.0 * (q0 * q2 - q1 * q3), -1.0, 1.0)
    pitch = math.asin(sinp) * RAD_TO_DEG
    return (roll, pitch, yaw)


def expected_gravity_body(roll_deg: float, pitch_deg: float) -> tuple[float, float, float]:
    """按 QuaternionEkf::ObserveFunc 约定计算静态比力理论值 (m/s²)。"""
    r = roll_deg * DEG_TO_RAD
    p = pitch_deg * DEG_TO_RAD
    return (
        -GRAVITY * math.sin(p),
        GRAVITY * math.cos(p) * math.sin(r),
        GRAVITY * math.cos(p) * math.cos(r),
    )


def avg_quat(qs: list[tuple[float, float, float, float]]) -> tuple[float, float, float, float]:
    if not qs:
        return (1.0, 0.0, 0.0, 0.0)
    ref = qs[0]
    sw = sx = sy = sz = 0.0
    for q in qs:
        dot = ref[0] * q[0] + ref[1] * q[1] + ref[2] * q[2] + ref[3] * q[3]
        sign = -1.0 if dot < 0.0 else 1.0
        sw += sign * q[0]
        sx += sign * q[1]
        sy += sign * q[2]
        sz += sign * q[3]
    norm = math.sqrt(sw * sw + sx * sx + sy * sy + sz * sz)
    if norm <= 0.0:
        return (1.0, 0.0, 0.0, 0.0)
    return (sw / norm, sx / norm, sy / norm, sz / norm)


@dataclass
class AttSample:
    ver: int
    seq: int
    dt: float
    pitch: float
    roll: float
    yaw: float
    gyro: tuple[float, float, float]
    accel: tuple[float, float, float]


@dataclass
class ShmSample:
    t: float
    seq: int
    q: tuple[float, float, float, float]
    yaw_vel: float
    pitch_vel: float


@dataclass
class TestStep:
    label: str
    kind: str  # base | yaw_pos | yaw_neg | pitch_pos | pitch_neg | diag_pos | diag_neg | return
    yaw_deg: float
    pitch_deg: float
    dyaw_cmd: float
    dpitch_cmd: float
    dwell: float
    hint: str


class IpcSession:
    def __init__(self, sock_path: str, name: str = "imu_dir_check") -> None:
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


class ShmReader:
    def __init__(self, path: str) -> None:
        self.path = path
        self._fd: int | None = None
        self._mm: mmap.mmap | None = None
        self.enabled = False
        self.reason = ""

    def open(self) -> bool:
        if not os.path.exists(self.path):
            self.reason = f"未找到 {self.path}"
            return False
        try:
            fd = os.open(self.path, os.O_RDONLY)
        except OSError as exc:
            self.reason = f"无法打开 {self.path}: {exc}"
            return False
        try:
            st = os.fstat(fd)
            if st.st_size < SHM_REGION_SIZE:
                os.close(fd)
                self.reason = f"shm 长度不足 ({st.st_size} < {SHM_REGION_SIZE})"
                return False
            mm = mmap.mmap(fd, SHM_REGION_SIZE, access=mmap.ACCESS_READ)
            ver = struct.unpack_from("<I", mm, 0)[0]
            if ver != SHM_VERSION:
                mm.close()
                os.close(fd)
                self.reason = f"shm 版本不匹配 (0x{ver:08x} != 0x{SHM_VERSION:08x})"
                return False
            self._fd = fd
            self._mm = mm
            self.enabled = True
            return True
        except OSError as exc:
            try:
                os.close(fd)
            except OSError:
                pass
            self.reason = f"mmap 失败: {exc}"
            return False

    def read(self, t_now: float) -> ShmSample | None:
        if not self.enabled or self._mm is None:
            return None
        for _ in range(8):
            s1 = struct.unpack_from("<I", self._mm, SHM_ROBOT_SLOT_OFFSET)[0]
            if s1 == 0 or (s1 & 1) != 0:
                continue
            buf = self._mm[SHM_ROBOT_SLOT_OFFSET : SHM_ROBOT_SLOT_OFFSET + SHM_ROBOT_SLOT_SIZE]
            s2 = struct.unpack_from("<I", self._mm, SHM_ROBOT_SLOT_OFFSET)[0]
            if s1 == s2:
                vals = struct.unpack(SHM_ROBOT_SLOT_FMT, buf)
                return ShmSample(
                    t=t_now,
                    seq=vals[0],
                    q=(vals[2], vals[3], vals[4], vals[5]),
                    yaw_vel=vals[6],
                    pitch_vel=vals[7],
                )
        return None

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
        self.enabled = False


def parse_attitude_range(log_path: str, start_line: int, end_line: int | None = None) -> list[AttSample]:
    """解析 (start_line, end_line] 区间内的 imu_attitude 行。"""
    rows: list[AttSample] = []
    with Path(log_path).open("r", encoding="utf-8", errors="replace") as f:
        for idx, raw in enumerate(f, 1):
            if idx <= start_line:
                continue
            if end_line is not None and idx > end_line:
                break
            m = ATTITUDE_RE.search(ANSI_RE.sub("", raw))
            if not m:
                continue
            rows.append(
                AttSample(
                    ver=int(m.group(1)),
                    seq=int(m.group(2)),
                    dt=float(m.group(3)),
                    pitch=float(m.group(4)),
                    roll=float(m.group(5)),
                    yaw=float(m.group(6)),
                    gyro=(float(m.group(7)), float(m.group(8)), float(m.group(9))),
                    accel=(float(m.group(10)), float(m.group(11)), float(m.group(12))),
                )
            )
    return rows


def unwrap_yaw_series(yaws: list[float]) -> list[float]:
    if not yaws:
        return []
    out = [yaws[0]]
    for y in yaws[1:]:
        out.append(out[-1] + wrap_deg(y - out[-1]))
    return out


def build_steps(
    yaw0: float,
    pitch0_cmd: float,
    yaw_amp: float,
    pitch_amp: float,
    pitch_limit: float,
    dwell: float,
    return_dwell: float,
    base_dur: float,
    axes: str,
    no_diag: bool,
) -> list[TestStep]:
    p_pos = clamp(pitch0_cmd + pitch_amp, -pitch_limit, pitch_limit)
    p_neg = clamp(pitch0_cmd - pitch_amp, -pitch_limit, pitch_limit)
    y_pos = wrap_deg(yaw0 + yaw_amp)
    y_neg = wrap_deg(yaw0 - yaw_amp)

    steps: list[TestStep] = [
        TestStep(
            label="基准静止 (Base)",
            kind="base",
            yaw_deg=yaw0,
            pitch_deg=pitch0_cmd,
            dyaw_cmd=0.0,
            dpitch_cmd=0.0,
            dwell=base_dur,
            hint="保持云台静止，采集初始姿态与重力向量基准",
        )
    ]

    if axes in ("all", "yaw"):
        steps += [
            TestStep(
                label=f"Yaw 正向 (+{yaw_amp:.1f}°)",
                kind="yaw_pos",
                yaw_deg=y_pos,
                pitch_deg=pitch0_cmd,
                dyaw_cmd=+yaw_amp,
                dpitch_cmd=0.0,
                dwell=dwell,
                hint="观察枪口转向（左转还是右转）及是否水平",
            ),
            TestStep(
                label="Yaw 回中",
                kind="return",
                yaw_deg=yaw0,
                pitch_deg=pitch0_cmd,
                dyaw_cmd=0.0,
                dpitch_cmd=0.0,
                dwell=return_dwell,
                hint="回到基准朝向",
            ),
            TestStep(
                label=f"Yaw 负向 (-{yaw_amp:.1f}°)",
                kind="yaw_neg",
                yaw_deg=y_neg,
                pitch_deg=pitch0_cmd,
                dyaw_cmd=-yaw_amp,
                dpitch_cmd=0.0,
                dwell=dwell,
                hint="观察枪口反向转向（应与 +Yaw 相反）",
            ),
            TestStep(
                label="Yaw 回中",
                kind="return",
                yaw_deg=yaw0,
                pitch_deg=pitch0_cmd,
                dyaw_cmd=0.0,
                dpitch_cmd=0.0,
                dwell=return_dwell,
                hint="回到基准朝向",
            ),
        ]

    if axes in ("all", "pitch"):
        dp_pos = p_pos - pitch0_cmd
        dp_neg = p_neg - pitch0_cmd
        steps += [
            TestStep(
                label=f"Pitch 正向 ({dp_pos:+.1f}°)",
                kind="pitch_pos",
                yaw_deg=yaw0,
                pitch_deg=p_pos,
                dyaw_cmd=0.0,
                dpitch_cmd=dp_pos,
                dwell=dwell,
                hint="观察枪口抬头还是低头（注意限位）",
            ),
            TestStep(
                label="Pitch 回中",
                kind="return",
                yaw_deg=yaw0,
                pitch_deg=pitch0_cmd,
                dyaw_cmd=0.0,
                dpitch_cmd=0.0,
                dwell=return_dwell,
                hint="回到基准俯仰",
            ),
            TestStep(
                label=f"Pitch 负向 ({dp_neg:+.1f}°)",
                kind="pitch_neg",
                yaw_deg=yaw0,
                pitch_deg=p_neg,
                dyaw_cmd=0.0,
                dpitch_cmd=dp_neg,
                dwell=dwell,
                hint="观察枪口反向俯仰（应与 +Pitch 相反）",
            ),
            TestStep(
                label="Pitch 回中",
                kind="return",
                yaw_deg=yaw0,
                pitch_deg=pitch0_cmd,
                dyaw_cmd=0.0,
                dpitch_cmd=0.0,
                dwell=return_dwell,
                hint="回到基准俯仰",
            ),
        ]

    run_diag = (axes == "diag") or (axes == "all" and not no_diag)
    if run_diag:
        dp_pos = p_pos - pitch0_cmd
        dp_neg = p_neg - pitch0_cmd
        steps += [
            TestStep(
                label=f"斜向 (+{yaw_amp:.1f}°, {dp_pos:+.1f}°)",
                kind="diag_pos",
                yaw_deg=y_pos,
                pitch_deg=p_pos,
                dyaw_cmd=+yaw_amp,
                dpitch_cmd=dp_pos,
                dwell=dwell,
                hint="观察双轴联动方向与滚转耦合",
            ),
            TestStep(
                label=f"斜向 (-{yaw_amp:.1f}°, {dp_neg:+.1f}°)",
                kind="diag_neg",
                yaw_deg=y_neg,
                pitch_deg=p_neg,
                dyaw_cmd=-yaw_amp,
                dpitch_cmd=dp_neg,
                dwell=dwell,
                hint="观察双轴反向联动",
            ),
            TestStep(
                label="最终回中",
                kind="return",
                yaw_deg=yaw0,
                pitch_deg=pitch0_cmd,
                dyaw_cmd=0.0,
                dpitch_cmd=0.0,
                dwell=return_dwell,
                hint="恢复到测试前基准姿态",
            ),
        ]

    return steps


def mean_std(vals: list[float]) -> tuple[float, float]:
    if not vals:
        return (0.0, 0.0)
    m = statistics.fmean(vals)
    s = statistics.stdev(vals) if len(vals) >= 2 else 0.0
    return (m, s)


def analyze_step(
    step: TestStep,
    samples: list[AttSample],
    shm_samples: list[ShmSample],
    base_res: dict | None,
) -> dict | None:
    if len(samples) < 10:
        return None

    steady_n = max(20, int(len(samples) * 0.35))
    steady_n = min(steady_n, len(samples))
    steady = samples[-steady_n:]

    yaws_u = unwrap_yaw_series([s.yaw for s in samples])
    steady_yaws_u = yaws_u[-steady_n:]
    pitches = [s.pitch for s in samples]
    rolls = [s.roll for s in samples]

    yaw_m, yaw_s = mean_std(steady_yaws_u)
    pitch_m, pitch_s = mean_std([s.pitch for s in steady])
    roll_m, roll_s = mean_std([s.roll for s in steady])

    # 相对本段起始的姿态变化（避免长流程累计漂移混淆单段动作）
    dyaw_step = yaw_m - yaws_u[0]
    dpitch_step = pitch_m - pitches[0]
    droll_step = roll_m - rolls[0]

    if base_res is not None:
        dyaw_base = wrap_deg(yaw_m - base_res["yaw_mean"])
        dpitch_base = pitch_m - base_res["pitch_mean"]
        droll_base = roll_m - base_res["roll_mean"]
    else:
        dyaw_base = dpitch_base = droll_base = 0.0

    # 陀螺仪运动积分（度）与带符号峰值（rad/s）
    gyro_int = [0.0, 0.0, 0.0]
    for s in samples:
        if 0.0 < s.dt <= 0.1:
            for k in range(3):
                gyro_int[k] += s.gyro[k] * s.dt * RAD_TO_DEG

    gyro_peak = tuple(signed_peak([s.gyro[k] for s in samples]) for k in range(3))

    # 稳态加速度与理论重力方向比对
    ax_m = statistics.fmean(s.accel[0] for s in steady)
    ay_m = statistics.fmean(s.accel[1] for s in steady)
    az_m = statistics.fmean(s.accel[2] for s in steady)
    a_norm = math.sqrt(ax_m * ax_m + ay_m * ay_m + az_m * az_m)
    a_exp = expected_gravity_body(roll_m, pitch_m)
    a_err = (ax_m - a_exp[0], ay_m - a_exp[1], az_m - a_exp[2])

    if base_res is not None:
        da_base = (
            ax_m - base_res["accel"][0],
            ay_m - base_res["accel"][1],
            az_m - base_res["accel"][2],
        )
    else:
        da_base = (0.0, 0.0, 0.0)

    # SHM 视觉槽统计
    shm_info = None
    if len(shm_samples) >= 5:
        sn = max(10, int(len(shm_samples) * 0.35))
        sn = min(sn, len(shm_samples))
        q_avg = avg_quat([s.q for s in shm_samples[-sn:]])
        rq, pq, yq = quat_to_rpy_deg(q_avg)
        err_r = abs(wrap_deg(rq - roll_m))
        err_p = abs(pq - pitch_m)
        err_y = abs(wrap_deg(yq - wrap_deg(yaw_m)))
        shm_yaw_int = 0.0
        shm_pitch_int = 0.0
        for a, b in zip(shm_samples, shm_samples[1:]):
            dt = b.t - a.t
            if 0.0 < dt <= 0.1:
                shm_yaw_int += 0.5 * (a.yaw_vel + b.yaw_vel) * dt * RAD_TO_DEG
                shm_pitch_int += 0.5 * (a.pitch_vel + b.pitch_vel) * dt * RAD_TO_DEG
        shm_info = {
            "count": len(shm_samples),
            "q": q_avg,
            "rpy": (rq, pq, yq),
            "max_rpy_err": max(err_r, err_p, err_y),
            "yaw_vel_peak": signed_peak([s.yaw_vel for s in shm_samples]),
            "pitch_vel_peak": signed_peak([s.pitch_vel for s in shm_samples]),
            "yaw_vel_int": shm_yaw_int,
            "pitch_vel_int": shm_pitch_int,
        }

    return {
        "step": step,
        "count": len(samples),
        "yaw_mean": wrap_deg(yaw_m),
        "yaw_std": yaw_s,
        "pitch_mean": pitch_m,
        "pitch_std": pitch_s,
        "roll_mean": roll_m,
        "roll_std": roll_s,
        "dyaw_step": dyaw_step,
        "dpitch_step": dpitch_step,
        "droll_step": droll_step,
        "dyaw_base": dyaw_base,
        "dpitch_base": dpitch_base,
        "droll_base": droll_base,
        "gyro_int": tuple(gyro_int),
        "gyro_peak": gyro_peak,
        "accel": (ax_m, ay_m, az_m),
        "accel_norm": a_norm,
        "accel_exp": a_exp,
        "accel_err": a_err,
        "daccel_base": da_base,
        "shm": shm_info,
    }


def dominant_axis(vec: tuple[float, float, float]) -> tuple[str, float]:
    names = ("X", "Y", "Z")
    idx = max(range(3), key=lambda i: abs(vec[i]))
    return (names[idx], vec[idx])


def sign_str(val: float, thresh: float = 1e-3) -> str:
    if val > thresh:
        return "+"
    if val < -thresh:
        return "-"
    return "0"


def print_step_detail(res: dict) -> None:
    st: TestStep = res["step"]
    gi = res["gyro_int"]
    gp = res["gyro_peak"]
    ax, ay, az = res["accel"]
    ex, ey, ez = res["accel_err"]
    da = res["daccel_base"]

    print(f"\n[{st.label}]  (样本 {res['count']} 帧)")
    print(
        f"  稳态欧拉角 : yaw={res['yaw_mean']:+7.2f}° (±{res['yaw_std']:.3f}) | "
        f"pitch={res['pitch_mean']:+6.2f}° (±{res['pitch_std']:.3f}) | "
        f"roll={res['roll_mean']:+6.2f}° (±{res['roll_std']:.3f})"
    )
    if st.kind != "base":
        print(
            f"  本段变化 Δ : Δyaw={res['dyaw_step']:+6.2f}° (相对基准 {res['dyaw_base']:+6.2f}°) | "
            f"Δpitch={res['dpitch_step']:+6.2f}° ({res['dpitch_base']:+6.2f}°) | "
            f"Δroll={res['droll_step']:+6.2f}° ({res['droll_base']:+6.2f}°)"
        )
    print(
        f"  Gyro 积分  : X={gi[0]:+6.2f}°  Y={gi[1]:+6.2f}°  Z={gi[2]:+6.2f}°   | "
        f"峰值(rad/s): X={gp[0]:+5.2f}  Y={gp[1]:+5.2f}  Z={gp[2]:+5.2f}"
    )
    print(
        f"  Accel 稳态 : ({ax:+6.3f}, {ay:+6.3f}, {az:+6.3f}) m/s², |a|={res['accel_norm']:.3f} | "
        f"与重力模型差=({ex:+.3f}, {ey:+.3f}, {ez:+.3f})"
    )
    if st.kind != "base":
        print(f"  Accel Δ基准: ({da[0]:+6.3f}, {da[1]:+6.3f}, {da[2]:+6.3f}) m/s²")

    shm = res["shm"]
    if shm is not None:
        q = shm["q"]
        rq, pq, yq = shm["rpy"]
        print(
            f"  SHM 视觉槽 : ({shm['count']}帧) q=({q[0]:+.4f},{q[1]:+.4f},{q[2]:+.4f},{q[3]:+.4f}) "
            f"-> RPY=({rq:+.2f},{pq:+.2f},{yq:+.2f})° | 最大差={shm['max_rpy_err']:.3f}°"
        )
        print(
            f"               yaw_vel 峰={shm['yaw_vel_peak']:+.3f} rad/s (∫={shm['yaw_vel_int']:+.1f}°) | "
            f"pitch_vel 峰={shm['pitch_vel_peak']:+.3f} rad/s (∫={shm['pitch_vel_int']:+.1f}°)"
        )


def print_summary(results: list[dict]) -> None:
    report_rows = [r for r in results if r["step"].kind != "return"]
    if not report_rows:
        return

    print("\n" + "=" * 96)
    print("【方向总表】")
    header = (
        f"{'步骤':<22} {'Δyaw(°)':>8} {'Δpitch(°)':>9} {'Δroll(°)':>8} "
        f"{'∫gx/gy/gz(°)':>20} {'主导AccelΔ':>14} {'|a|':>6}"
    )
    print(header)
    print("-" * 96)
    for r in report_rows:
        st: TestStep = r["step"]
        gi = r["gyro_int"]
        if st.kind == "base":
            dy = dp = dr = 0.0
            a_col = "基准"
        else:
            dy = r["dyaw_step"]
            dp = r["dpitch_step"]
            dr = r["droll_step"]
            a_axis, a_val = dominant_axis(r["daccel_base"])
            a_col = f"{a_axis}:{a_val:+.2f}"
        gi_str = f"{gi[0]:+.1f}/{gi[1]:+.1f}/{gi[2]:+.1f}"
        print(
            f"{st.label:<22} {dy:+8.2f} {dp:+9.2f} {dr:+8.2f} "
            f"{gi_str:>20} {a_col:>14} {r['accel_norm']:6.3f}"
        )
    print("=" * 96)

    print("\n【自动方向诊断】")
    warnings: list[str] = []

    by_kind = {r["step"].kind: r for r in report_rows}

    if "yaw_pos" in by_kind:
        r = by_kind["yaw_pos"]
        g_axis, g_val = dominant_axis(r["gyro_int"])
        shm = r["shm"]
        shm_txt = ""
        if shm is not None:
            shm_txt = f"，shm.yaw_vel 峰={shm['yaw_vel_peak']:+.2f} rad/s (∫={shm['yaw_vel_int']:+.1f}°)"
        print(
            f"  Yaw 指令 +  -> 实测 Δyaw={r['dyaw_step']:+.2f}° | 主导 Gyro {g_axis} (∫={g_val:+.2f}°, "
            f"符号 {sign_str(g_val)}){shm_txt} | 耦合 Δpitch={r['dpitch_step']:+.2f}°, Δroll={r['droll_step']:+.2f}°"
        )
        if abs(r["dyaw_step"]) < 2.0:
            warnings.append("Yaw 正向几乎未转动（|Δyaw|<2°），请检查遥控器 SA 使能或云台故障锁存。")
        elif g_axis != "Z":
            warnings.append(f"Yaw 正向主导陀螺仪轴为 {g_axis} 而非 Z，请核对 IMU 安装坐标轴。")
        elif abs(r["gyro_int"][2] - r["dyaw_step"]) > max(2.0, 0.25 * abs(r["dyaw_step"])):
            warnings.append(
                f"Yaw 正向 Gyro Z 积分 ({r['gyro_int'][2]:+.2f}°) 与 Δyaw ({r['dyaw_step']:+.2f}°) 符号或幅值偏差 >25%。"
            )
        if abs(r["droll_step"]) > 3.0:
            warnings.append(f"Yaw 正向出现较大 Roll 耦合 (Δroll={r['droll_step']:+.2f}°)。")

    if "yaw_neg" in by_kind:
        r = by_kind["yaw_neg"]
        if abs(r["dyaw_step"]) < 2.0:
            warnings.append("Yaw 负向几乎未转动（|Δyaw|<2°），请检查限位或使能状态。")

    if "pitch_pos" in by_kind:
        r = by_kind["pitch_pos"]
        g_axis, g_val = dominant_axis(r["gyro_int"])
        a_axis, a_val = dominant_axis(r["daccel_base"])
        shm = r["shm"]
        shm_txt = ""
        if shm is not None:
            shm_txt = f"，shm.pitch_vel 峰={shm['pitch_vel_peak']:+.2f} rad/s (∫={shm['pitch_vel_int']:+.1f}°)"
        print(
            f"  Pitch 指令 + -> 实测 Δpitch={r['dpitch_step']:+.2f}° | 主导 Gyro {g_axis} (∫={g_val:+.2f}°, "
            f"符号 {sign_str(g_val)}) | 主导 AccelΔ {a_axis} ({a_val:+.2f} m/s²){shm_txt} | 耦合 Δroll={r['droll_step']:+.2f}°"
        )
        if abs(r["dpitch_step"]) < 2.0:
            warnings.append("Pitch 正向几乎未转动（|Δpitch|<2°），请检查 SA 使能、限位或电机状态。")
        elif g_axis != "Y":
            warnings.append(f"Pitch 正向主导陀螺仪轴为 {g_axis} 而非 Y，请核对 IMU 安装坐标轴。")
        elif abs(r["gyro_int"][1] - r["dpitch_step"]) > max(2.0, 0.25 * abs(r["dpitch_step"])):
            warnings.append(
                f"Pitch 正向 Gyro Y 积分 ({r['gyro_int'][1]:+.2f}°) 与 Δpitch ({r['dpitch_step']:+.2f}°) 符号或幅值偏差 >25%。"
            )
        if abs(r["droll_step"]) > 3.0:
            warnings.append(f"Pitch 正向出现较大 Roll 耦合 (Δroll={r['droll_step']:+.2f}°)。")

    if "pitch_neg" in by_kind:
        r = by_kind["pitch_neg"]
        if abs(r["dpitch_step"]) < 2.0:
            warnings.append("Pitch 负向几乎未转动（|Δpitch|<2°），请检查限位或使能状态。")

    # 全局加速度模长与 SHM 四元数一致性检查
    for r in report_rows:
        st_label = r["step"].label
        if abs(r["accel_norm"] - GRAVITY) > 0.6:
            warnings.append(f"[{st_label}] |accel|={r['accel_norm']:.3f} m/s²，偏离 9.807 超过 0.6 m/s²。")
        shm = r["shm"]
        if shm is not None and shm["max_rpy_err"] > 1.0:
            warnings.append(
                f"[{st_label}] SHM 四元数 RPY 与 imu_attitude 最大偏差达 {shm['max_rpy_err']:.2f}° (>1.0°)。"
            )

    if warnings:
        print("\n【告警】")
        for w in warnings:
            print(f"  ! {w}")
    else:
        print("\n  ✓ 各项欧拉角、陀螺仪积分、加速度模长及视觉四元数一致性均正常。")

    print(
        "\n提示：请结合刚才肉眼观察到的枪口实际运动方向（左/右转、抬头/低头），\n"
        "      对照上方 Δyaw/Δpitch、Gyro 与 Accel 符号，确认是否符合目标右手系/视觉坐标系约定。"
    )


def main() -> int:
    ap = argparse.ArgumentParser(description="操控云台遍历各方向，检测 IMU 姿态/陀螺/加速度/SHM 方向")
    ap.add_argument("--axes", choices=("all", "yaw", "pitch", "diag"), default="all", help="测试轴组（默认 all）")
    ap.add_argument("--yaw-deg", type=float, default=20.0, help="Yaw 测试幅值（度，默认 20.0，位于 ±30° 软限内）")
    ap.add_argument("--pitch-deg", type=float, default=12.0, help="Pitch 测试幅值（度，默认 12.0）")
    ap.add_argument("--pitch-limit", type=float, default=15.0, help="Pitch 安全钳位（度，默认 15.0，位于 ±20° 限位内）")
    ap.add_argument("--dwell", type=float, default=2.0, help="每个测试方向驻留时长（秒，默认 2.0）")
    ap.add_argument("--return-dwell", type=float, default=1.4, help="回中驻留时长（秒，默认 1.4）")
    ap.add_argument("--base-dur", type=float, default=1.2, help="基准静止采集时长（秒，默认 1.2）")
    ap.add_argument("--no-diag", action="store_true", help="--axes all 时跳过斜向测试")
    ap.add_argument("--sock", default="/tmp/dust.sock", help="IPC 套接字路径")
    ap.add_argument("--log", default="/tmp/dust.log", help="日志文件路径")
    ap.add_argument("--shm", default="/dev/shm/dust_vision_mailbox", help="视觉共享内存路径")
    ap.add_argument("--no-shm", action="store_true", help="禁用共享内存四元数/角速度采样")
    ap.add_argument("--dry-run", action="store_true", help="只预览计划动作序列，不连接不动作")
    args = ap.parse_args()

    yaw_amp = abs(args.yaw_deg)
    pitch_amp = abs(args.pitch_deg)
    pitch_limit = max(1.0, abs(args.pitch_limit))

    if args.dry_run:
        yaw0 = 0.0
        pitch0_cmd = 0.0
        steps = build_steps(
            yaw0, pitch0_cmd, yaw_amp, pitch_amp, pitch_limit,
            args.dwell, args.return_dwell, args.base_dur, args.axes, args.no_diag,
        )
        print(f"[dry-run] sock={args.sock} log={args.log} shm={'disabled' if args.no_shm else args.shm}")
        print(f"[dry-run] 假定基准 yaw0={yaw0:+.2f}°, pitch0={pitch0_cmd:+.2f}°, 共 {len(steps)} 步：")
        for i, st in enumerate(steps, 1):
            print(
                f"  {i:2d}. {st.label:<22} -> yaw={st.yaw_deg:+6.2f}° pitch={st.pitch_deg:+6.2f}° "
                f"dwell={st.dwell:.1f}s  | {st.hint}"
            )
            print(f"      var set gimbal_target_small_yaw {st.yaw_deg:.2f}")
            print(f"      var set gimbal_target_up {st.pitch_deg:.2f}")
        print(f"[dry-run] 结束恢复: yaw={yaw0:+.2f}°, pitch={pitch0_cmd:+.2f}°; log off")
        return 0

    if not os.path.isfile(args.log):
        print(f"!! 找不到日志文件 {args.log}", file=sys.stderr)
        return 1

    shm = ShmReader(args.shm)
    if not args.no_shm:
        if shm.open():
            print(f"已连接视觉共享内存: {args.shm} (version=0x{SHM_VERSION:08x})")
        else:
            print(f"提示: 跳过共享内存检测（{shm.reason}），仅分析 imu_attitude 日志。")

    ipc: IpcSession | None = None
    yaw0: float | None = None
    pitch0_cmd: float | None = None
    step_records: list[tuple[TestStep, int, int, list[ShmSample]]] = []

    try:
        ipc = IpcSession(args.sock, "imu_dir_check")
        probe_start = line_count(args.log)
        ipc.send("log on imu_attitude")
        time.sleep(0.35)
        probe_rows = parse_attitude_range(args.log, probe_start)
        if len(probe_rows) < 5:
            print(
                "!! 未采集到足够的 imu_attitude 日志帧，请确认 dust_app 正在运行且日志落盘至 "
                f"{args.log}",
                file=sys.stderr,
            )
            return 1

        yaw0 = probe_rows[-1].yaw
        pitch0 = probe_rows[-1].pitch
        roll0 = probe_rows[-1].roll
        pitch0_cmd = clamp(pitch0, -pitch_limit, pitch_limit)

        steps = build_steps(
            yaw0, pitch0_cmd, yaw_amp, pitch_amp, pitch_limit,
            args.dwell, args.return_dwell, args.base_dur, args.axes, args.no_diag,
        )
        print(
            f"读取基准姿态: yaw0={yaw0:+.2f}°, pitch0={pitch0:+.2f}° (命令钳位 {pitch0_cmd:+.2f}°), "
            f"roll0={roll0:+.2f}°"
        )
        print(f"即将执行 {len(steps)} 步方向测试（Ctrl+C 可随时中止并自动回中）…")

        for idx, st in enumerate(steps, 1):
            print(
                f"\n>>> [{idx}/{len(steps)}] {st.label} | "
                f"目标 yaw={st.yaw_deg:+.2f}°, pitch={st.pitch_deg:+.2f}°, 驻留 {st.dwell:.1f}s"
            )
            print(f"    提示: {st.hint}")

            start_line = line_count(args.log)
            ipc.send(f"var set gimbal_target_small_yaw {st.yaw_deg:.2f}")
            ipc.send(f"var set gimbal_target_up {st.pitch_deg:.2f}")

            shm_samples: list[ShmSample] = []
            t0 = time.perf_counter()
            deadline = t0 + st.dwell
            last_seq = -1
            while True:
                now = time.perf_counter()
                if now >= deadline:
                    break
                if shm.enabled:
                    s = shm.read(now - t0)
                    if s is not None and s.seq != last_seq:
                        shm_samples.append(s)
                        last_seq = s.seq
                rem = deadline - time.perf_counter()
                if rem > 0:
                    time.sleep(min(0.01, rem))

            end_line = line_count(args.log)
            step_records.append((st, start_line, end_line, shm_samples))

    except KeyboardInterrupt:
        print("\n收到中止信号，正在恢复基准姿态并关闭日志流…", file=sys.stderr)
    except (OSError, RuntimeError) as exc:
        print(f"!! 连接或控制失败: {exc}", file=sys.stderr)
        return 1
    finally:
        if ipc is not None:
            try:
                if yaw0 is not None and pitch0_cmd is not None:
                    ipc.send(f"var set gimbal_target_small_yaw {yaw0:.2f}")
                    ipc.send(f"var set gimbal_target_up {pitch0_cmd:.2f}")
                    time.sleep(0.3)
            except OSError:
                pass
            try:
                ipc.send("log off")
            except OSError:
                pass
            ipc.close()
        shm.close()

    if not step_records:
        print("没有采集到任何有效步骤数据。", file=sys.stderr)
        return 1

    time.sleep(0.1)
    results: list[dict] = []
    base_res: dict | None = None
    for st, start_line, end_line, shm_samples in step_records:
        samples = parse_attitude_range(args.log, start_line, end_line)
        res = analyze_step(st, samples, shm_samples, base_res)
        if res is None:
            print(f"\n[{st.label}] 样本不足（{len(samples)} 帧），跳过。")
            continue
        if st.kind == "base" and base_res is None:
            base_res = res
        results.append(res)
        if st.kind != "return":
            print_step_detail(res)

    print_summary(results)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
