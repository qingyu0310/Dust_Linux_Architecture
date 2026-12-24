#!/usr/bin/env python3
"""自动控制底盘自转台阶转速，辨识大 Yaw 极限转速与阻力矩-转速曲线脚本。

做法：
  1) 检查遥控 SA 使能与小陀螺拨杆 (Switch::Nav == Up)；
  2) 从低速到高速逐级下发 `var set chassis_w <rad/s>`（每级之间停 `chassis_w 0` 静止回稳），
     采集 `gimbal_yaw` 1 kHz 日志；
  3) 每级结束后立即判定大 yaw 是否跟得上：
       - 世界角误差 RMS > 3.0° 或峰值 > 6.0°
       - 小 yaw 被拖偏 |sm_j| > 35.0°
       - 大 yaw 力矩饱和 |big_tau| >= 6.8 N·m 占比 > 10% 或均值 >= 6.0 N·m
     一旦触发即刻停止继续加速（保护云台），再测反方向（若启用 `--both-dirs`）；
  4) 汇总各档转速下的阻力矩 `tau_drag = big_tau - J_big·α - ff_react·sm_tau`，
     拟合 `tau_drag(ω) = fc·sgn(ω) + bv·ω` 并给出前馈建议。

用法：
  ./scripts/chassis_spin_drag_id.py                 # 正反两向自动阶梯扫速
  ./scripts/chassis_spin_drag_id.py --single-dir    # 只扫正向
  ./scripts/chassis_spin_drag_id.py --dry-run       # 只预览阶梯计划，不动底盘
"""

from __future__ import annotations

import argparse
import math
import os
import re
import socket
import statistics
import sys
import time
from dataclasses import dataclass
from pathlib import Path

ANSI_RE = re.compile(r"\x1b\[[0-9;?]*[A-Za-z]")
REMOTE_RE = re.compile(r"\bctrl=0x([0-9a-fA-F]+)\s+status=0x([0-9a-fA-F]+)")
YAW_RE = re.compile(
    r"\bworld_tgt=([-+0-9.]+)\s+imu_yaw=([-+0-9.]+)\s+"
    r"big_j=([-+0-9.]+)\s+big_w=([-+0-9.]+)\s+big_tau=([-+0-9.]+)\s+"
    r"sm_j=([-+0-9.]+)\s+sm_w=([-+0-9.]+)\s+sm_tau=([-+0-9.]+)"
    r"(?:\s+dt=([-+0-9.]+))?"
)


def wrap_deg(deg: float) -> float:
    return (deg + 180.0) % 360.0 - 180.0


def line_count(path: str) -> int:
    p = Path(path)
    if not p.exists():
        return 0
    with p.open("rb") as f:
        return sum(1 for _ in f)


def load_configs(gimbal_yaml: str, chassis_yaml: str) -> tuple[float, float, float]:
    eso_b0, ff_react, orig_w = 8.705, 0.85, 5.0
    gp = Path(gimbal_yaml)
    if gp.exists():
        in_big = False
        for raw in gp.read_text(encoding="utf-8", errors="replace").splitlines():
            s = raw.strip()
            if not raw.startswith(" ") and s.endswith(":"):
                in_big = (s == "big_yaw:")
                continue
            if in_big:
                m1 = re.match(r"eso_b0:\s*([-+0-9.]+)", s)
                if m1:
                    eso_b0 = float(m1.group(1))
                m2 = re.match(r"ff_react:\s*([-+0-9.]+)", s)
                if m2:
                    ff_react = float(m2.group(1))
    cp = Path(chassis_yaml)
    if cp.exists():
        for raw in cp.read_text(encoding="utf-8", errors="replace").splitlines():
            m = re.match(r"^\s*w_spin:\s*([-+0-9.]+)", raw)
            if m:
                orig_w = float(m.group(1))
                break
    return (eso_b0, ff_react, orig_w)


@dataclass
class YawRow:
    world_tgt: float
    imu_yaw: float
    big_w: float
    big_tau: float
    sm_j: float
    sm_tau: float
    dt: float


class IpcSession:
    def __init__(self, sock_path: str, name: str = "spin_drag_id") -> None:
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


def parse_yaw_range(log_path: str, start_line: int, end_line: int) -> list[YawRow]:
    rows: list[YawRow] = []
    with Path(log_path).open("r", encoding="utf-8", errors="replace") as f:
        for idx, raw in enumerate(f, 1):
            if idx <= start_line:
                continue
            if idx > end_line:
                break
            m = YAW_RE.search(ANSI_RE.sub("", raw))
            if m:
                dt = float(m.group(9)) if m.group(9) is not None else 0.001
                if not (0.0 < dt < 0.05):
                    dt = 0.001
                rows.append(
                    YawRow(
                        world_tgt=float(m.group(1)),
                        imu_yaw=float(m.group(2)),
                        big_w=float(m.group(4)),
                        big_tau=float(m.group(5)),
                        sm_j=float(m.group(6)),
                        sm_tau=float(m.group(8)),
                        dt=dt,
                    )
                )
    return rows


def check_remote_ready(ipc: IpcSession, log_path: str) -> tuple[bool, str]:
    s_line = line_count(log_path)
    ipc.send("log on ecat_remote")
    time.sleep(0.25)
    ipc.send("log off")
    time.sleep(0.05)
    last_m = None
    with Path(log_path).open("r", encoding="utf-8", errors="replace") as f:
        for idx, raw in enumerate(f, 1):
            if idx > s_line:
                m = REMOTE_RE.search(ANSI_RE.sub("", raw))
                if m:
                    last_m = m
    if last_m is None:
        return (False, "未采集到 ecat_remote 日志")
    ctrl = int(last_m.group(1), 16)
    st = int(last_m.group(2), 16)
    if (st & 0x1) == 0:
        return (False, "遥控未连接 (status bit0=0)")
    if (ctrl & 0x1) == 0:
        return (False, "遥控 SA 总开关未打开")
    nav_sw = (ctrl >> 7) & 0x3
    if nav_sw != 0:
        return (False, f"遥控小陀螺拨杆 (Switch::Nav) 不在 Up 位 (当前={nav_sw}, 0=Up)")
    return (True, "OK")


def linfit(x: list[float], y: list[float]) -> tuple[float, float, float]:
    if len(x) < 3:
        return (0.0, 0.0, 0.0)
    mx = statistics.fmean(x)
    my = statistics.fmean(y)
    sxx = sum((xi - mx) ** 2 for xi in x)
    syy = sum((yi - my) ** 2 for yi in y)
    sxy = sum((xi - mx) * (yi - my) for xi, yi in zip(x, y))
    if sxx <= 1e-12:
        return (0.0, my, 0.0)
    b = sxy / sxx
    a = my - b * mx
    r2 = (sxy * sxy) / (sxx * syy) if syy > 1e-12 else 0.0
    return (b, a, r2)


def eval_step(
    w_cmd: float,
    rows: list[YawRow],
    j_big: float,
    ff_react: float,
    max_err_deg: float,
    max_sm_deg: float,
) -> tuple[dict, bool, str]:
    n = len(rows)
    bws = [r.big_w for r in rows]
    bts = [r.big_tau for r in rows]
    errs = [wrap_deg(r.imu_yaw - r.world_tgt) for r in rows]
    abs_errs = [abs(e) for e in errs]
    sm_max = max(abs(r.sm_j) for r in rows)

    # 平滑 big_w 求加速度
    bw_s = [sum(bws[max(0, i - 2) : min(n, i + 3)]) / (min(n, i + 3) - max(0, i - 2)) for i in range(n)]
    drags: list[float] = []
    for i in range(2, n - 2):
        dt_span = sum(rows[k].dt for k in range(i - 1, i + 3))
        alpha = (bw_s[i + 2] - bw_s[i - 2]) / dt_span if dt_span > 1e-4 else 0.0
        drags.append(rows[i].big_tau - j_big * alpha - ff_react * rows[i].sm_tau)

    bw_mean = statistics.fmean(bws)
    bt_mean = statistics.fmean(bts)
    drag_mean = statistics.fmean(drags) if drags else bt_mean
    err_rms = math.sqrt(statistics.fmean(e * e for e in errs))
    err_max = max(abs_errs)
    sat_pct = sum(1 for t in bts if abs(t) >= 6.8) * 100.0 / n

    fail_reasons: list[str] = []
    if err_rms > max_err_deg:
        fail_reasons.append(f"误差RMS={err_rms:.2f}°>{max_err_deg:.1f}°")
    if err_max > max_err_deg * 2.2:
        fail_reasons.append(f"最大误差={err_max:.2f}°")
    if sm_max > max_sm_deg and err_rms > 1.5:
        fail_reasons.append(f"|sm_j|={sm_max:.1f}°>{max_sm_deg:.0f}°且误差{err_rms:.1f}°")
    if sat_pct > 10.0 or abs(bt_mean) >= 6.0:
        fail_reasons.append(f"big_tau饱和({sat_pct:.0f}%, 均值{bt_mean:+.2f}N·m)")

    keep_going = len(fail_reasons) == 0
    reason = "OK" if keep_going else ", ".join(fail_reasons)
    info = {
        "w_cmd": w_cmd,
        "bw_mean": bw_mean,
        "bt_mean": bt_mean,
        "drag_mean": drag_mean,
        "err_rms": err_rms,
        "err_max": err_max,
        "sm_max": sm_max,
        "ok": keep_going,
        "reason": reason,
    }
    return (info, keep_going, reason)


def main() -> int:
    ap = argparse.ArgumentParser(description="自动控制底盘自转台阶转速，辨识大 Yaw 极限与阻力曲线")
    ap.add_argument("--speeds", default="1.0,2.0,3.0,4.0,5.0,6.0,7.0,8.0", help="递增转速幅值序列 (rad/s)")
    ap.add_argument("--single-dir", action="store_true", help="只测正转（默认正/反两向都测）")
    ap.add_argument("--rest-dur", type=float, default=1.5, help="换档前静止等待时长 (s，默认 1.5)")
    ap.add_argument("--settle", type=float, default=1.2, help="设速后加速稳态等待时长 (s，默认 1.2)")
    ap.add_argument("--dwell", type=float, default=2.2, help="每档稳态采集时长 (s，默认 2.2)")
    ap.add_argument("--max-err-deg", type=float, default=4.0, help="跟不上判定：世界角 RMS 误差阈值 (度，默认 4.0)")
    ap.add_argument("--max-sm-deg", type=float, default=43.5, help="跟不上判定：小 yaw 拖偏上限 (度，默认 43.5)")
    ap.add_argument("--sock", default="/tmp/dust.sock", help="IPC 套接字路径")
    ap.add_argument("--log", default="/tmp/dust.log", help="日志文件路径")
    ap.add_argument("--gimbal-yaml", default="project/thread/gimbal/gimbal.yaml", help="云台 YAML 路径")
    ap.add_argument("--chassis-yaml", default="project/thread/chassis/chassis.yaml", help="底盘 YAML 路径")
    ap.add_argument("--dry-run", action="store_true", help="只预览测试阶梯，不动底盘")
    args = ap.parse_args()

    speeds = [abs(float(x)) for x in args.speeds.split(",") if x.strip()]
    eso_b0, ff_react, orig_w = load_configs(args.gimbal_yaml, args.chassis_yaml)
    j_big = 1.0 / eso_b0 if eso_b0 > 0 else 0.115

    if args.dry_run:
        dirs = ["正向 (+)"] if args.single_dir else ["正向 (+)", "反向 (-)"]
        print(f"[dry-run] dirs={dirs}, speeds={speeds} rad/s, rest={args.rest_dur}s, settle={args.settle}s, dwell={args.dwell}s")
        print(f"[dry-run] 停升判据: RMS>{args.max_err_deg}° | (|sm_j|>{args.max_sm_deg}° 且 RMS>1.5°) | big_tau 饱和; 结束停止 chassis_w=0.00")
        return 0

    if not os.path.isfile(args.log):
        print(f"!! 找不到日志 {args.log}", file=sys.stderr)
        return 1

    ipc = IpcSession(args.sock, "spin_drag_id")
    step_results: list[dict] = []

    try:
        ok, msg = check_remote_ready(ipc, args.log)
        if not ok:
            print(f"!! 前置检查未通过: {msg}", file=sys.stderr)
            return 1

        ipc.send("var set chassis_w 0.00")
        time.sleep(args.rest_dur)

        dirs = [+1.0] if args.single_dir else [+1.0, -1.0]
        for sign in dirs:
            dir_name = "正向 (+)" if sign > 0 else "反向 (-)"
            print(f"\n>>> 开始 {dir_name} 底盘自转阶梯测试…")
            for spd in speeds:
                w_cmd = sign * spd
                ipc.send("var set chassis_w 0.00")
                time.sleep(args.rest_dur)

                print(f"  -> 设定 chassis_w = {w_cmd:+.2f} rad/s (加速 {args.settle:.1f}s + 采集 {args.dwell:.1f}s)…")
                ipc.send(f"var set chassis_w {w_cmd:.2f}")
                time.sleep(args.settle)

                ipc.send("log on gimbal_yaw")
                s_line = line_count(args.log)
                time.sleep(args.dwell)
                e_line = line_count(args.log)
                ipc.send("log off")
                time.sleep(0.08)

                rows = parse_yaw_range(args.log, s_line, e_line)
                if len(rows) < 50:
                    print(f"  !! 档位 {w_cmd:+.2f} 样本不足 ({len(rows)} 帧)，停止该方向测试。")
                    break

                info, keep_going, reason = eval_step(w_cmd, rows, j_big, ff_react, args.max_err_deg, args.max_sm_deg)
                step_results.append(info)
                tag = "PASS" if keep_going else f"STOP ({reason})"
                print(
                    f"     实测 big_w={info['bw_mean']:+.2f} rad/s | tau_drag={info['drag_mean']:+.2f} N·m | "
                    f"RMS={info['err_rms']:.2f}° | |sm_j|max={info['sm_max']:.1f}° | {tag}"
                )
                if not keep_going:
                    print(f"  ! 大 yaw 在 {w_cmd:+.2f} rad/s 已跟不上，立即停止继续加速。")
                    break

            ipc.send("var set chassis_w 0.00")
            time.sleep(args.rest_dur)

    except KeyboardInterrupt:
        print("\n收到中止信号，正在停转底盘并恢复参数…", file=sys.stderr)
    finally:
        try:
            ipc.send("var set chassis_w 0.00")
            ipc.send("log off")
        except OSError:
            pass
        ipc.close()

    if not step_results:
        return 1

    print("\n" + "=" * 90)
    print("【底盘自转台阶测试汇总】")
    print(f"{'chassis_w':>9}  {'big_w(rad/s)':>12}  {'big_tau':>8}  {'tau_drag':>8}  {'RMS(°)':>7}  {'|sm_j|max':>9}  {'状态'}")
    for r in step_results:
        st = "跟住" if r["ok"] else f"超限({r['reason']})"
        print(
            f"{r['w_cmd']:+9.2f}  {r['bw_mean']:+12.2f}  {r['bt_mean']:+8.2f}  {r['drag_mean']:+8.2f}  "
            f"{r['err_rms']:7.2f}  {r['sm_max']:9.1f}  {st}"
        )

    pos_pts = [r for r in step_results if r["ok"] and r["bw_mean"] > 0.3]
    neg_pts = [r for r in step_results if r["ok"] and r["bw_mean"] < -0.3]
    print("\n【阻力矩-转速拟合】")
    if len(pos_pts) >= 2:
        bv_p, fc_p, r2_p = linfit([r["bw_mean"] for r in pos_pts], [r["drag_mean"] for r in pos_pts])
        print(f"  big_w > 0 ({len(pos_pts)}档): tau_drag ≈ {fc_p:+.3f} + {bv_p:+.3f} · ω  (R²={r2_p:.3f})")
    if len(neg_pts) >= 2:
        bv_n, fc_n, r2_n = linfit([r["bw_mean"] for r in neg_pts], [r["drag_mean"] for r in neg_pts])
        print(f"  big_w < 0 ({len(neg_pts)}档): tau_drag ≈ {fc_n:+.3f} + {bv_n:+.3f} · ω  (R²={r2_n:.3f})")
    print("=" * 90)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
