#!/usr/bin/env python3
"""上 Pitch 视觉接管等效阻尼与过冲诊断脚本（只读观测，不发控制指令）。

结合 `gimbal_pitch_up` (1 kHz) 与 `/dev/shm/dust_vision_mailbox` (`vision_to_robot`)，
实测验证视觉 MPC 前瞻增量 (`vcmd.pitch ≈ τ_p · ω`) 与速度前馈 (`vcmd.pitch_vel ≈ k_v · ω`)
是否吃掉 LQR 阻尼项 `-K_d · ω`，导致有效阻尼归零甚至正反馈振荡（如 ~2.7 Hz 过冲）：
  1) 线性回归识别视觉前瞻时间常数 τ_p (ms) 与速度耦合系数 k_v
  2) 核算等效阻尼系数 c_net = -K_d + k_v·ff_vel + K_p·τ_p 及等效阻尼比 ζ_eff
  3) 对 gyro_y / err 做 0.5~20 Hz FFT 频谱分析，定位振荡主峰并给出 ff_vel 建议值

用法：
  ./scripts/pitch_damping_audit.py                 # 默认只读采集 15.0 s 并自动分析
  ./scripts/pitch_damping_audit.py --dur 10.0
  ./scripts/pitch_damping_audit.py --dry-run
"""

from __future__ import annotations

import argparse
import cmath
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
PITCH_UP_RE = re.compile(
    r"\btarget=([-+0-9.]+)\s+now=([-+0-9.]+)\s+mpos=([-+0-9.]+)\s+"
    r"e_deg=([-+0-9.]+)\s+omega=([-+0-9.]+)\s+"
    r"gyro=([-+0-9.]+)/([-+0-9.]+)/([-+0-9.]+)\s+"
    r"z3=([-+0-9.]+)\s+torque=([-+0-9.]+)\s+tau_out=([-+0-9.]+)"
    r"(?:\s+st=\d+\s+dt=([-+0-9.]+))?"
)

SHM_VERSION = 0x48520003
SHM_REGION_SIZE = 88
CMD_SLOT_OFFSET = 48
CMD_SLOT_SIZE = 40
CMD_SLOT_FMT = "<IIB3Bffffff4x"

RAD_TO_DEG = 57.29577951308232
DEG_TO_RAD = 0.017453292519943295


def line_count(path: str) -> int:
    p = Path(path)
    if not p.exists():
        return 0
    with p.open("rb") as f:
        return sum(1 for _ in f)


def load_up_pitch_yaml(yaml_path: str) -> dict[str, float]:
    defaults = {"kp": 13.50, "kd": 0.78, "b0": 195.27, "ff_vel": 0.68, "ff_acc": 0.85}
    p = Path(yaml_path)
    if not p.exists():
        return defaults
    in_up = False
    for raw in p.read_text(encoding="utf-8", errors="replace").splitlines():
        s = raw.strip()
        if not s or s.startswith("#"):
            continue
        if not raw.startswith(" ") and s.endswith(":"):
            in_up = (s == "up_pitch:")
            continue
        if not in_up:
            continue
        m_k = re.match(r"lqr_k:\s*\[\s*([-+0-9.]+)\s*,\s*([-+0-9.]+)\s*\]", s)
        if m_k:
            defaults["kp"] = float(m_k.group(1))
            defaults["kd"] = float(m_k.group(2))
        for key, yaml_key in (("b0", "eso_b0"), ("ff_vel", "ff_vel"), ("ff_acc", "ff_acc")):
            m = re.match(rf"{yaml_key}:\s*([-+0-9.]+)", s)
            if m:
                defaults[key] = float(m.group(1))
    return defaults


@dataclass
class PitchSample:
    t: float
    target: float
    now: float
    gyro_y: float
    torque: float


@dataclass
class VisionSample:
    t: float
    seq: int
    mode: int
    pitch: float
    pitch_vel: float
    pitch_acc: float


class IpcSession:
    def __init__(self, sock_path: str, name: str = "pitch_damping_audit") -> None:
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


class ReadOnlyShmWatcher:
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
            self.reason = f"无法只读打开 {self.path}: {exc}"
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

    def read_vision_cmd(self, t_now: float) -> VisionSample | None:
        if not self.enabled or self._mm is None:
            return None
        for _ in range(8):
            s1 = struct.unpack_from("<I", self._mm, CMD_SLOT_OFFSET)[0]
            if s1 == 0 or (s1 & 1) != 0:
                continue
            buf = self._mm[CMD_SLOT_OFFSET : CMD_SLOT_OFFSET + CMD_SLOT_SIZE]
            s2 = struct.unpack_from("<I", self._mm, CMD_SLOT_OFFSET)[0]
            if s1 == s2:
                vals = struct.unpack(CMD_SLOT_FMT, buf)
                return VisionSample(
                    t=t_now,
                    seq=vals[0],
                    mode=vals[2],
                    pitch=vals[9],
                    pitch_vel=vals[10],
                    pitch_acc=vals[11],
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


def parse_pitch_logs(log_path: str, start_line: int) -> list[PitchSample]:
    rows: list[PitchSample] = []
    t_acc = 0.0
    with Path(log_path).open("r", encoding="utf-8", errors="replace") as f:
        for idx, raw in enumerate(f, 1):
            if idx <= start_line:
                continue
            m = PITCH_UP_RE.search(ANSI_RE.sub("", raw))
            if not m:
                continue
            dt = float(m.group(12)) if m.group(12) is not None else 0.001
            if not (0.0 < dt < 0.05):
                dt = 0.001
            t_acc += dt
            rows.append(
                PitchSample(
                    t=t_acc,
                    target=float(m.group(1)),
                    now=float(m.group(2)),
                    gyro_y=float(m.group(7)),
                    torque=float(m.group(10)),
                )
            )
    return rows


def linreg_zero_intercept(x: list[float], y: list[float]) -> tuple[float, float]:
    """过原点线性回归 y = k*x，返回 (k, R^2)。"""
    if len(x) < 10:
        return (0.0, 0.0)
    sxx = sum(xi * xi for xi in x)
    if sxx <= 1e-12:
        return (0.0, 0.0)
    sxy = sum(xi * yi for xi, yi in zip(x, y))
    k = sxy / sxx
    ym = statistics.fmean(y)
    sst = sum((yi - ym) ** 2 for yi in y)
    sse = sum((yi - k * xi) ** 2 for xi, yi in zip(x, y))
    r2 = 1.0 - (sse / sst) if sst > 1e-12 else 0.0
    return (k, r2)


def dft_peak(signal: list[float], fs: float, f_min: float = 0.5, f_max: float = 20.0) -> tuple[float, float, float]:
    """计算信号在 [f_min, f_max] 范围内的主峰频率、幅值与能量占比。"""
    n = len(signal)
    if n < 128:
        return (0.0, 0.0, 0.0)
    mean_v = statistics.fmean(signal)
    sig = [s - mean_v for s in signal]
    # Hann 窗
    w = [0.5 * (1.0 - math.cos(2.0 * math.pi * i / (n - 1))) for i in range(n)]
    sig_w = [s * wi for s, wi in zip(sig, w)]
    norm_w = sum(w) / 2.0

    # 分辨率约 0.1 Hz
    df = max(0.05, fs / n)
    freqs: list[float] = []
    amps: list[float] = []
    f = f_min
    while f <= f_max + 1e-9:
        ang = -2.0 * math.pi * f / fs
        acc = 0j
        for i, val in enumerate(sig_w):
            acc += val * cmath.exp(1j * ang * i)
        amp = abs(acc) / max(norm_w, 1e-9)
        freqs.append(f)
        amps.append(amp)
        f += df

    if not amps:
        return (0.0, 0.0, 0.0)
    total_pow = sum(a * a for a in amps)
    best_i = max(range(len(amps)), key=lambda i: amps[i])
    share = (amps[best_i] ** 2) / total_pow * 100.0 if total_pow > 1e-12 else 0.0
    return (freqs[best_i], amps[best_i], share)


def find_nearest(cmds: list[VisionSample], t_target: float) -> VisionSample | None:
    if not cmds:
        return None
    lo, hi = 0, len(cmds) - 1
    while lo < hi:
        mid = (lo + hi + 1) // 2
        if cmds[mid].t <= t_target:
            lo = mid
        else:
            hi = mid - 1
    return cmds[lo]


def main() -> int:
    ap = argparse.ArgumentParser(description="上 Pitch 视觉接管等效阻尼与过冲诊断")
    ap.add_argument("--dur", type=float, default=15.0, help="采集时长（秒，默认 15.0）")
    ap.add_argument("--poll-us", type=float, default=500.0, help="视觉 SHM 轮询间隔（微秒，默认 500）")
    ap.add_argument("--sock", default="/tmp/dust.sock", help="IPC 套接字路径")
    ap.add_argument("--log", default="/tmp/dust.log", help="日志文件路径")
    ap.add_argument("--shm", default="/dev/shm/dust_vision_mailbox", help="视觉共享内存路径")
    ap.add_argument("--yaml", default="project/thread/gimbal/gimbal.yaml", help="云台 YAML 配置路径")
    ap.add_argument("--dry-run", action="store_true", help="只预览采集与核算公式，不连接不动作")
    args = ap.parse_args()

    cfg = load_up_pitch_yaml(args.yaml)
    kp, kd, b0, ff_vel, ff_acc = cfg["kp"], cfg["kd"], cfg["b0"], cfg["ff_vel"], cfg["ff_acc"]

    if args.dry_run:
        print(f"[dry-run] yaml={args.yaml}: kp={kp:.2f}, kd={kd:.2f}, b0={b0:.2f}, ff_vel={ff_vel:.2f}, ff_acc={ff_acc:.2f}")
        print(f"[dry-run] 将只读开启 log on gimbal_pitch_up + 轮询 {args.shm} {args.dur:.1f}s")
        print("[dry-run] 核算 c_net = -kd + k_v*ff_vel + kp*tau_p，并与 gyro_y 频谱主峰对照")
        return 0

    if not os.path.isfile(args.log):
        print(f"!! 找不到日志文件 {args.log}", file=sys.stderr)
        return 1

    shm = ReadOnlyShmWatcher(args.shm)
    if not shm.open():
        print(f"!! 无法打开共享内存: {shm.reason}", file=sys.stderr)
        return 1

    cmds: list[VisionSample] = []
    start_line = line_count(args.log)
    ipc: IpcSession | None = None
    try:
        ipc = IpcSession(args.sock, "pitch_damping_audit")
        ipc.send("log on gimbal_pitch_up")
        print(f"正在只读采集 {args.dur:.1f}s（gimbal_pitch_up + vision_to_robot，不发任何控制指令）…")
        poll_s = max(0.0, args.poll_us * 1e-6)
        t0 = time.perf_counter()
        deadline = t0 + args.dur
        last_seq = -1
        while True:
            now = time.perf_counter()
            if now >= deadline:
                break
            c = shm.read_vision_cmd(now - t0)
            if c is not None and c.seq != last_seq:
                cmds.append(c)
                last_seq = c.seq
            rem = deadline - time.perf_counter()
            if rem > 0:
                time.sleep(min(poll_s, rem) if poll_s > 0 else 0.0)
    except KeyboardInterrupt:
        print("\n收到中止信号，正在关闭日志流并分析…", file=sys.stderr)
    finally:
        if ipc is not None:
            try:
                ipc.send("log off")
            except OSError:
                pass
            ipc.close()
        shm.close()

    time.sleep(0.12)
    rows = parse_pitch_logs(args.log, start_line)
    if len(rows) < 100 or len(cmds) < 20:
        print(f"!! 样本不足 (log={len(rows)}, shm={len(cmds)})", file=sys.stderr)
        return 1

    # 对齐采样：筛选视觉接管且角速度明显的运动点
    ws: list[float] = []
    vis_ps: list[float] = []
    vis_pvs: list[float] = []
    errs_pos_lead: list[float] = []

    for r in rows:
        c = find_nearest(cmds, r.t)
        if c is None or c.mode == 0:
            continue
        if abs(r.gyro_y) > 0.15:
            ws.append(r.gyro_y)
            vis_ps.append(c.pitch)
            vis_pvs.append(c.pitch_vel)
            errs_pos_lead.append((r.target - r.now) * DEG_TO_RAD)

    print("\n" + "=" * 86)
    print("【一、控制参数与纯 LQR 基准】")
    wn = math.sqrt(kp * b0)
    zeta_pure = (kd * b0) / (2.0 * wn)
    print(f"  YAML ({args.yaml}): kp={kp:.2f}, kd={kd:.2f}, b0={b0:.2f}, ff_vel={ff_vel:.2f}, ff_acc={ff_acc:.2f}")
    print(f"  纯 LQR 闭环: ω_n={wn:.1f} rad/s ({wn / (2 * math.pi):.2f} Hz), 阻尼比 ζ={zeta_pure:.2f}")

    print("\n【二、视觉前瞻与阻尼抵消实测】")
    if len(ws) >= 20:
        tau_p, r2_p = linreg_zero_intercept(ws, vis_ps)
        tau_tgt, r2_t = linreg_zero_intercept(ws, errs_pos_lead)
        k_v, r2_v = linreg_zero_intercept(ws, vis_pvs)

        c_lqr = -kd
        c_ff = k_v * ff_vel
        c_pos = kp * tau_p
        c_net = c_lqr + c_ff + c_pos
        zeta_eff = (-c_net * b0) / (2.0 * wn)

        print(f"  视觉相对增量回归: vcmd.pitch ≈ ({tau_p * 1000.0:+.2f} ms) · ω   (R²={r2_p:.3f})")
        print(f"  实际目标超前回归: target-now ≈ ({tau_tgt * 1000.0:+.2f} ms) · ω   (R²={r2_t:.3f})")
        print(f"  视觉速度前馈回归: vcmd.pitch_vel ≈ ({k_v:+.3f}) · ω           (R²={r2_v:.3f})")
        print("\n  合算含 ω 的阻尼项系数 [N·m/(rad/s)]:")
        print(f"    LQR 阻尼 (-K_d)          : {c_lqr:+.3f}")
        print(f"    速度前馈 (+k_v · ff_vel) : {c_ff:+.3f}")
        print(f"    位置前瞻 (+K_p · τ_p)    : {c_pos:+.3f}")
        print(f"    ----------------------------------------")
        print(f"    有效净阻尼系数 c_net     : {c_net:+.3f}  -> 等效阻尼比 ζ_eff = {zeta_eff:+.2f}")
    else:
        c_net = -kd
        zeta_eff = zeta_pure
        tau_p = 0.0
        k_v = 1.0
        print("  !! 采集期间视觉未接管或运动角速度过小（|ω|<=0.15 rad/s），无法回归 τ_p 与 k_v。")

    print("\n【三、时域振荡与频谱检查】")
    fs = len(rows) / rows[-1].t if rows[-1].t > 0 else 1000.0
    errs = [r.now - r.target for r in rows]
    gys = [r.gyro_y * RAD_TO_DEG for r in rows]
    f_gy, amp_gy, sh_gy = dft_peak(gys, fs, 0.5, 20.0)
    f_err, amp_err, sh_err = dft_peak(errs, fs, 0.5, 20.0)
    rms_err = math.sqrt(statistics.fmean(e * e for e in errs))
    print(f"  跟踪误差 RMS={rms_err:.2f}°, 最大|误差|={max(abs(e) for e in errs):.2f}°")
    print(f"  gyro_y 主峰 : {f_gy:.2f} Hz (幅值 {amp_gy:.1f} °/s, 能量占比 {sh_gy:.1f}%)")
    print(f"  误差   主峰 : {f_err:.2f} Hz (幅值 {amp_err:.2f}°, 能量占比 {sh_err:.1f}%)")

    print("\n【四、诊断结论与参数建议】")
    if len(ws) >= 20:
        if c_net >= -0.05:
            print(f"  ! 确认阻尼被吃光 (c_net={c_net:+.3f}, ζ_eff={zeta_eff:+.2f})，必然引发 {f_gy:.1f}~{f_err:.1f} Hz 过冲/自激！")
        elif zeta_eff < 0.6:
            print(f"  ! 有效阻尼偏低 (ζ_eff={zeta_eff:.2f} < 0.6)，存在明显欠阻尼过冲风险。")
        else:
            print(f"  ✓ 有效阻尼充足 (c_net={c_net:+.3f}, ζ_eff={zeta_eff:.2f})。")

        # 计算达到目标 ζ_target=0.80 所需的 ff_vel 建议上限
        c_req = -(2.0 * 0.80 * wn) / b0
        if k_v > 0.1:
            ff_rec = max(0.0, (c_req + kd - kp * tau_p) / k_v)
            print(f"  建议：若视觉保持 τ_p={tau_p * 1000:.1f} ms 前瞻，要维持 ζ_eff=0.80，")
            print(f"        建议将 up_pitch ff_vel 从 {ff_vel:.2f} 降至 ≈ {ff_rec:.2f}（或直接设为 0.0~0.25 测试）。")
    print("=" * 86)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
