#!/usr/bin/env bash
# 云台小 yaw 摩擦与负载模型辨识 —— 激励脚本（通过 shell 套接字控场，零代码改动）
#
# 用法：
#   ./scripts/gimbal_small_yaw_excite.sh                     # 默认 both（慢速三角测摩擦 + 扫掠测惯量）
#   ./scripts/gimbal_small_yaw_excite.sh --mode slow         # 仅 0.04 Hz 慢速三角（[-35°, 35°] 测摩擦）
#   ./scripts/gimbal_small_yaw_excite.sh --mode sweep        # 仅 0.2→3.5 Hz 对数扫掠（测 J_eq / b）
#   ./scripts/gimbal_small_yaw_excite.sh --mode dither       # 环内力矩扫掠（0.3→4.0 Hz，±1.2 N·m，辨识 J_eq/b）
#   ./scripts/gimbal_small_yaw_excite.sh -n                  # dry-run
#
# 安全：
#   1) 目标角一律夹在 [--min, --max]（默认 -35° / +35°）；
#   2) 任何退出路径（含 Ctrl-C）均自动写回 gimbal_target_small_yaw = 0° 并关闭日志流。
set -euo pipefail

SOCK=/tmp/dust.sock
LOG=/tmp/dust.log
MODE=dither
VMIN=-42
VMAX=42
AMP=20
DITHER_AMP=1.2
DUR_SLOW=35
DUR_SWEEP=25
DUR_DITHER=25
STEP=0.02
RESTORE=0
STREAM=gimbal_yaw
DRY=0

usage() { sed -n '2,14p' "$0" | sed 's/^# \{0,1\}//'; exit "${1:-0}"; }

while [[ $# -gt 0 ]]; do
    case "$1" in
        -m|--mode)   MODE="$2"; shift 2 ;;
        --min)       VMIN="$2"; shift 2 ;;
        --max)       VMAX="$2"; shift 2 ;;
        -a|--amp)      AMP="$2"; shift 2 ;;
        --dither-amp)  DITHER_AMP="$2"; shift 2 ;;
        --dur-slow)    DUR_SLOW="$2"; shift 2 ;;
        --dur-sweep)   DUR_SWEEP="$2"; shift 2 ;;
        --dur-dither)  DUR_DITHER="$2"; shift 2 ;;
        --step)      STEP="$2"; shift 2 ;;
        --restore)   RESTORE="$2"; shift 2 ;;
        -n|--dry-run) DRY=1; shift ;;
        -p|--sock)   SOCK="$2"; shift 2 ;;
        -l|--log)    LOG="$2"; shift 2 ;;
        -h|--help)   usage 0 ;;
        *) echo "未知参数：$1" >&2; usage 1 ;;
    esac
done

CTL="$(cd "$(dirname "$0")" && pwd)/dust_ctl.py"
CMD_FILE="/tmp/gimbal_small_yaw_$$.txt"

cleanup() {
    rm -f "$CMD_FILE"
    if [[ "$DRY" -eq 0 ]]; then
        python3 "$CTL" -p "$SOCK" var set gimbal_dither_small_yaw 0 >/dev/null 2>&1 || true
        python3 "$CTL" -p "$SOCK" var set gimbal_cmd_ 0 >/dev/null 2>&1 || true
        python3 "$CTL" -p "$SOCK" log off "$STREAM" >/dev/null 2>&1 || true
    fi
}
trap cleanup EXIT INT TERM

if [[ "$DRY" -eq 0 && ! -f "$LOG" ]]; then
    echo "找不到日志 $LOG：跑程序时加  ./cmd/build/dust run 2>&1 | tee $LOG" >&2
    exit 1
fi

gen_wave() {
    local mode="$1" dur="$2" amp="$3"
    awk -v mode="$mode" -v dur="$dur" -v amp="$amp" -v step="$STEP" \
        -v lo="$VMIN" -v hi="$VMAX" '
    BEGIN {
        pi = 3.141592653589793
        n = int(dur / step)
        mid = 0.5 * (lo + hi)
        full_amp = 0.5 * (hi - lo)
        for (i = 0; i < n; i++) {
            t = i * step
            if (mode == "slow") {
                T = 25.0   # 0.04 Hz 慢速三角，覆盖全行程测静/动摩擦
                u = (t % T) / T
                tri = (u < 0.5) ? (4 * u - 1) : (3 - 4 * u)
                v = mid + full_amp * tri
                if (v < lo) v = lo
                if (v > hi) v = hi
                printf "var set gimbal_target_small_yaw %.3f\n", v
            } else if (mode == "dither") {
                f0 = 0.3; f1 = 4.0
                k  = log(f1 / f0)
                phase = 2 * pi * f0 * dur / k * ((f1 / f0) ^ (t / dur) - 1)
                v = amp * sin(phase)
                if (v < -3.0) v = -3.0
                if (v >  3.0) v =  3.0
                printf "var set gimbal_dither_small_yaw %.4f\n", v
            } else {
                f0 = 0.2; f1 = 3.5
                k  = log(f1 / f0)
                phase = 2 * pi * f0 * dur / k * ((f1 / f0) ^ (t / dur) - 1)
                v = mid + amp * sin(phase)
                if (v < lo) v = lo
                if (v > hi) v = hi
                printf "var set gimbal_target_small_yaw %.3f\n", v
            }
        }
    }'
}

run_phase() {
    local mode="$1" dur="$2" amp="$3"
    gen_wave "$mode" "$dur" "$amp" > "$CMD_FILE"
    local count
    count=$(wc -l < "$CMD_FILE")
    echo "  → ${mode}：${dur}s，${count} 条，间隔 ${STEP}s，限位 [${VMIN}°, ${VMAX}°]"
    if [[ "$DRY" -eq 1 ]]; then
        return 0
    fi
    python3 "$CTL" -p "$SOCK" -f "$CMD_FILE" -w "$STEP"
}

if [[ "$DRY" -eq 0 ]]; then
    python3 "$CTL" -p "$SOCK" var set gimbal_dither_small_yaw 0 >/dev/null
    python3 "$CTL" -p "$SOCK" var set gimbal_cmd_ 254 >/dev/null
    sleep 1.0
    python3 "$CTL" -p "$SOCK" log on "$STREAM"
    sleep 0.2
    MARK=$(( $(wc -l < "$LOG") + 1 ))
    echo "激励开始（日志流 ${STREAM} 已开，从第 $MARK 行起算，限位 [${VMIN}°, ${VMAX}°]）"
else
    MARK=1
    echo "激励开始（dry-run：限位 [${VMIN}°, ${VMAX}°]）"
fi

case "$MODE" in
    slow)   run_phase slow   "$DUR_SLOW"   0 ;;
    sweep)  run_phase sweep  "$DUR_SWEEP"  "$AMP" ;;
    dither) run_phase dither "$DUR_DITHER" "$DITHER_AMP" ;;
    both)   run_phase slow   "$DUR_SLOW"   0; run_phase sweep "$DUR_SWEEP" "$AMP" ;;
    *)      echo "未知 mode：$MODE（可选 slow / sweep / dither / both）" >&2; exit 1 ;;
esac

if [[ "$DRY" -eq 0 ]]; then
    python3 "$CTL" -p "$SOCK" var set gimbal_dither_small_yaw 0 >/dev/null
    python3 "$CTL" -p "$SOCK" var set gimbal_cmd_ 0 >/dev/null
    python3 "$CTL" -p "$SOCK" log off "$STREAM"
    echo "已清零 dither、锁存当前姿态并恢复协同模式，日志流已关"

    STATE=/tmp/gimbal_small_yaw_state
    printf 'log=%s\nfrom=%s\nstream=%s\n' "$LOG" "$MARK" "$STREAM" > "$STATE"

    sleep 0.3   # 等 tee 把管道尾部行落盘
    echo
    echo "开始拟合（自动读 $STATE）…"
    python3 "$(cd "$(dirname "$0")" && pwd)/gimbal_small_yaw_fit.py"
fi
