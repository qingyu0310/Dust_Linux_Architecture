#!/usr/bin/env python3
"""EtherCAT 全链路数据更新检查脚本。

通过 /tmp/dust.sock 短时开启 ecat_* 调试日志并读取 /tmp/dust.log 新增片段，
自动汇总帧头、遥控器、IMU、底盘四轮、云台四轴、发射机构（两路摩擦轮+拨弹盘）
的在线状态与数据更新情况。

用法：
    ./scripts/ecat_data_check.py             # 采样 0.6 s
    ./scripts/ecat_data_check.py --dur 1.0   # 采样 1.0 s
    ./scripts/ecat_data_check.py --tx        # 同时检查上位机 Tx 下发命令（ecat_tx_gimbal / ecat_tx_command）
"""

import argparse
import re
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import dust_ctl  # noqa: E402

RX_STREAMS = [
    "ecat_header",
    "ecat_remote",
    "ecat_imu",
    "ecat_chassis",
    "ecat_gimbal",
    "ecat_friction",
]

TX_STREAMS = [
    "ecat_tx_gimbal",
    "ecat_tx_command",
]

GIMBAL_NAMES = ["大yaw", "小yaw", "上pitch", "下pitch"]
FRICTION_NAMES = ["摩擦轮0", "摩擦轮1", "拨弹盘"]
DM_STATE_MAP = {0: "未上电/离线", 1: "失能", 2: "使能", 3: "错误"}


def count_lines(path: Path) -> int:
    if not path.exists():
        return 0
    with path.open("r", errors="replace") as f:
        return sum(1 for _ in f)


ANSI_RE = re.compile(r"\x1b\[[0-9;]*m")


def read_new_lines(path: Path, start_line: int) -> list[str]:
    if not path.exists():
        return []
    with path.open("r", errors="replace") as f:
        lines = f.readlines()
    out = []
    for line in lines[start_line:]:
        cleaned = ANSI_RE.sub("", line).strip()
        if cleaned:
            out.append(cleaned)
    return out


def parse_series(lines: list[str], pattern: str) -> list[tuple[str, ...]]:
    rx = re.compile(pattern)
    out = []
    for line in lines:
        m = rx.search(line)
        if m:
            out.append(m.groups())
    return out


def main() -> int:
    parser = argparse.ArgumentParser(description="检查 EtherCAT 各路反馈与命令数据更新状态")
    parser.add_argument("-p", "--sock", default="/tmp/dust.sock", help="dust_app socket 路径")
    parser.add_argument("-l", "--log", default="/tmp/dust.log", help="dust_app 日志文件路径")
    parser.add_argument("-d", "--dur", type=float, default=0.15, help="每路日志采样时长（秒，默认 0.15）")
    parser.add_argument("--tx", action="store_true", help="同时抓取并显示上位机下发命令（ecat_tx_*）")
    args = parser.parse_args()

    log_path = Path(args.log)
    streams = list(RX_STREAMS) + (list(TX_STREAMS) if args.tx else [])
    start_line = count_lines(log_path)
    per_dur = max(0.05, args.dur)

    # 逐路开启/关闭，避免 1 kHz 下多路同时开启挤满日志环形队列
    for s in streams:
        try:
            rc = dust_ctl.send_lines([f"log on {s}"], args.sock, 0.0, name="ecat_check")
            if rc != 0:
                return rc
            time.sleep(per_dur)
        finally:
            dust_ctl.send_lines([f"log off {s}"], args.sock, 0.0, name="ecat_check")

    time.sleep(0.05)
    new_lines = read_new_lines(log_path, start_line)

    header_rows = parse_series(new_lines, r"^seq=(\d+)\s+tick_us=(\d+)\s+wkc=(\d+)/(\d+)$")
    remote_rows = parse_series(new_lines, r"^seq=(\d+)\s+tick_us=(\d+)\s+axis=([^\s]+)\s+ctrl=(0x[0-9a-fA-F]+)\s+status=(0x[0-9a-fA-F]+)$")
    imu_rows = parse_series(new_lines, r"^seq=(\d+)\s+tick_us=(\d+)\s+gyro=([^\s]+)\s+accel=([^\s]+)$")
    chassis_rows = parse_series(new_lines, r"^omega=([^\s]+)\s+current=([^\s]+)\s+status=(0x[0-9a-fA-F]+/0x[0-9a-fA-F]+/0x[0-9a-fA-F]+/0x[0-9a-fA-F]+)$")
    gimbal_rows = parse_series(new_lines, r"^st=(\d+/\d+/\d+/\d+)\s+pos=([^\s]+)\s+omega=([^\s]+)\s+torque=([^\s]+)$")
    friction_rows = parse_series(new_lines, r"^st=(\d+/\d+/\d+)\s+omega=([^\s]+)\s+current=([^\s]+)$")

    print(f"单路采样: {per_dur:.2f}s | 共 {len(streams)} 路 | 新增日志: {len(new_lines)} 行")
    print("=" * 78)

    # 1. Header
    if header_rows:
        seq0, seq1 = int(header_rows[0][0]), int(header_rows[-1][0])
        wkcs = {f"{r[2]}/{r[3]}" for r in header_rows}
        ok = (seq1 > seq0) and all(r[2] == r[3] for r in header_rows)
        tag = "[OK]" if ok else "[WARN]"
        print(f"{tag:6s} ecat_header   : {len(header_rows):4d} 帧 | seq {seq0} -> {seq1} | wkc={','.join(sorted(wkcs))}")
    else:
        print("[ERR]  ecat_header   : 无数据")

    # 2. Remote
    if remote_rows:
        seq0, seq1 = int(remote_rows[0][0]), int(remote_rows[-1][0])
        last = remote_rows[-1]
        ok = (seq1 > seq0) and (last[4] != "0x00")
        tag = "[OK]" if ok else "[WARN]"
        print(f"{tag:6s} ecat_remote   : {len(remote_rows):4d} 帧 | seq {seq0} -> {seq1} | status={last[4]} ctrl={last[3]} axis={last[2]}")
    else:
        print("[ERR]  ecat_remote   : 无数据")

    # 3. IMU
    if imu_rows:
        seq0, seq1 = int(imu_rows[0][0]), int(imu_rows[-1][0])
        last = imu_rows[-1]
        ok = seq1 > seq0
        tag = "[OK]" if ok else "[WARN]"
        print(f"{tag:6s} ecat_imu      : {len(imu_rows):4d} 帧 | seq {seq0} -> {seq1} | gyro={last[2]} accel={last[3]}")
    else:
        print("[ERR]  ecat_imu      : 无数据")

    # 4. Chassis
    if chassis_rows:
        sts = chassis_rows[-1][2].split("/")
        cur_vals = [set() for _ in range(4)]
        for r in chassis_rows:
            for idx, v in enumerate(r[1].split("/")):
                cur_vals[idx].add(v)
        online = [s != "0x0000" for s in sts]
        tag = "[OK]" if all(online) else "[WARN]"
        detail = " | ".join(
            f"轮{i}({'在线' if online[i] else '离线'} {sts[i]}, cur变化={len(cur_vals[i])})"
            for i in range(4)
        )
        print(f"{tag:6s} ecat_chassis  : {len(chassis_rows):4d} 帧 | {detail}")
    else:
        print("[ERR]  ecat_chassis  : 无数据")

    # 5. Gimbal
    if gimbal_rows:
        sts = [int(x) for x in gimbal_rows[-1][0].split("/")]
        poss = gimbal_rows[-1][1].split("/")
        oms = gimbal_rows[-1][2].split("/")
        trqs = gimbal_rows[-1][3].split("/")
        tag = "[OK]" if all(s != 0 for s in sts) else "[WARN]"
        print(f"{tag:6s} ecat_gimbal   : {len(gimbal_rows):4d} 帧")
        for i in range(4):
            st_str = DM_STATE_MAP.get(sts[i], f"未知({sts[i]})")
            mark = "OK" if sts[i] != 0 else "离线"
            print(f"       - slot{i} {GIMBAL_NAMES[i]:<6s}: [{mark:2s}] st={sts[i]}({st_str}) pos={poss[i]} omega={oms[i]} torque={trqs[i]}")
    else:
        print("[ERR]  ecat_gimbal   : 无数据")

    # 6. Friction + Feeder
    if friction_rows:
        sts = [int(x) for x in friction_rows[-1][0].split("/")]
        oms = friction_rows[-1][1].split("/")
        cur_vals = [set() for _ in range(3)]
        for r in friction_rows:
            for idx, v in enumerate(r[2].split("/")):
                cur_vals[idx].add(v)
        curs = friction_rows[-1][2].split("/")
        tag = "[OK]" if all(s != 0 for s in sts) else "[WARN]"
        print(f"{tag:6s} ecat_friction : {len(friction_rows):4d} 帧")
        for i in range(3):
            mark = "OK" if sts[i] != 0 else "离线"
            print(f"       - slot{i} {FRICTION_NAMES[i]:<6s}: [{mark:2s}] st={sts[i]} omega={oms[i]} current={curs[i]} (变化点数={len(cur_vals[i])})")
    else:
        print("[ERR]  ecat_friction : 无数据")

    if args.tx:
        tx_gimbal = parse_series(new_lines, r"^fresh=(\d+)\s+torque=([^\s]+)\s+cmd=([^\s]+)$")
        tx_chassis = parse_series(new_lines, r"^fresh=(\d+)\s+current=([^\s]+)$")
        print("-" * 78)
        if tx_gimbal:
            cmds = sorted({r[2] for r in tx_gimbal})
            print(f"[TX]   ecat_tx_gimbal: {len(tx_gimbal):4d} 帧 | fresh={tx_gimbal[-1][0]} torque={tx_gimbal[-1][1]} cmd种类={','.join(cmds)}")
        else:
            print("[TX]   ecat_tx_gimbal: 无数据")
        if tx_chassis:
            print(f"[TX]   ecat_tx_cmd   : {len(tx_chassis):4d} 帧 | fresh={tx_chassis[-1][0]} current={tx_chassis[-1][1]}")
        else:
            print("[TX]   ecat_tx_cmd   : 无数据")

    print("=" * 78)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
