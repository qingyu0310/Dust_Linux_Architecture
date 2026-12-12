#!/usr/bin/env bash
# 云台下 pitch 负载模型辨识 —— 阶段 2 环内力矩叠加激励脚本
#
# 用法：
#   ./scripts/gimbal_down_dyn_excite.sh                      # 默认 multi 多正弦力矩叠加（±1.5 N·m，25s）
#   ./scripts/gimbal_down_dyn_excite.sh --mode sweep         # 对数扫掠 0.3→4.0 Hz
#   ./scripts/gimbal_down_dyn_excite.sh --amp 1.8 --dur 30   # 自定义幅值与时长
#   ./scripts/gimbal_down_dyn_excite.sh -n                   # dry-run
#
# 安全：
#   1) 锁定 gimbal_target_up = 0°、gimbal_target_down = --mid（默认 40°，行程中点）；
#   2) dither 在 PitchDown::OnCompute 内部受 Clamp(7 N·m) 与限位单向规则保护；
#   3) 任何退出路径（含 Ctrl-C）均自动将 gimbal_dither_down 清零并关闭日志流。
set -euo pipefail

SOCK=/tmp/dust.sock
LOG=/tmp/dust.log
MODE=multi
AMP=1.5
DUR=25
MID=40
STEP=0.02
RESTORE=45
UP_TARGET=0
STREAM=gimbal_pitch_down
DRY=0

usage() { sed -n '2,14p' "$0" | sed 's/^# \{0,1\}//'; exit "${1:-0}"; }

while [[ $# -gt 0 ]]; do
    case "$1" in
        -m|--mode)     MODE="$2"; shift 2 ;;
        -a|--amp)      AMP="$2"; shift 2 ;;
        -d|--dur)      DUR="$2"; shift 2 ;;
        --mid)         MID="$2"; shift 2 ;;
        --step)        STEP="$2"; shift 2 ;;
        --restore)     RESTORE="$2"; shift 2 ;;
        --up-target)   UP_TARGET="$2"; shift 2 ;;
        -n|--dry-run)  DRY=1; shift ;;
        -p|--sock)     SOCK="$2"; shift 2 ;;
        -l|--log)      LOG="$2"; shift 2 ;;
        -h|--help)     usage 0 ;;
        *) echo "未知参数：$1" >&2; usage 1 ;;
    esac
done

CTL="$(cd "$(dirname "$0")" && pwd)/dust_ctl.py"
CMD_FILE="/tmp/gimbal_down_dyn_$$.txt"

cleanup() {
    rm -f "$CMD_FILE"
    if [[ "$DRY" -eq 0 ]]; then
        python3 "$CTL" -p "$SOCK" var set gimbal_dither_down 0 >/dev/null 2>&1 || true
        python3 "$CTL" -p "$SOCK" var set gimbal_target_down "$RESTORE" >/dev/null 2>&1 || true
        python3 "$CTL" -p "$SOCK" log off "$STREAM" >/dev/null 2>&1 || true
    fi
}
trap cleanup EXIT INT TERM

if [[ "$DRY" -eq 0 && ! -f "$LOG" ]]; then
    echo "找不到日志 $LOG：跑程序时加  ./cmd/build/dust run 2>&1 | tee $LOG" >&2
    exit 1
fi

awk -v mode="$MODE" -v dur="$DUR" -v amp="$AMP" -v step="$STEP" '
BEGIN {
    pi = 3.141592653589793
    n = int(dur / step)
    for (i = 0; i < n; i++) {
        t = i * step
        if (mode == "sweep") {
            f0 = 0.3; f1 = 4.0
            k  = log(f1 / f0)
            phase = 2 * pi * f0 * dur / k * ((f1 / f0) ^ (t / dur) - 1)
            v = amp * sin(phase)
        } else {
            v = (amp / 3.2) * (sin(2*pi*0.4*t) + sin(2*pi*0.9*t) + sin(2*pi*1.8*t) + sin(2*pi*3.2*t))
        }
        if (v >  3.0) v =  3.0
        if (v < -3.0) v = -3.0
        printf "var set gimbal_dither_down %.4f\n", v
    }
}' > "$CMD_FILE"

COUNT=$(wc -l < "$CMD_FILE")
echo "阶段 2 动态激励（mode=${MODE}，${DUR}s，${COUNT} 条，幅值 ±${AMP} N·m，中心 ${MID}°）"

if [[ "$DRY" -eq 1 ]]; then
    echo "dry-run：前 5 条预览："
    head -n 5 "$CMD_FILE"
    exit 0
fi

python3 "$CTL" -p "$SOCK" var set gimbal_target_up "$UP_TARGET" >/dev/null
python3 "$CTL" -p "$SOCK" var set gimbal_target_down "$MID" >/dev/null
python3 "$CTL" -p "$SOCK" var set gimbal_dither_down 0 >/dev/null
echo "等待 2.5s 到位中心角 ${MID}° …"
sleep 2.5

python3 "$CTL" -p "$SOCK" log on "$STREAM"
sleep 0.2
MARK=$(( $(wc -l < "$LOG") + 1 ))
echo "开始叠加力矩激励（日志从第 $MARK 行起算）"

python3 "$CTL" -p "$SOCK" -f "$CMD_FILE" -w "$STEP"

python3 "$CTL" -p "$SOCK" var set gimbal_dither_down 0 >/dev/null
python3 "$CTL" -p "$SOCK" var set gimbal_target_down "$RESTORE" >/dev/null
python3 "$CTL" -p "$SOCK" log off "$STREAM"
echo "已清零 dither 并写回目标角 ${RESTORE}°，日志流已关"

STATE=/tmp/gimbal_down_dyn_state
printf 'log=%s\nfrom=%s\nstream=%s\n' "$LOG" "$MARK" "$STREAM" > "$STATE"

echo
echo "拟合（自动读 $STATE）："
echo "  ./scripts/gimbal_down_dyn_fit.py"
