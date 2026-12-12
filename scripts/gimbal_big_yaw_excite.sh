#!/usr/bin/env bash
# 云台大 yaw 摩擦与负载模型辨识 —— 激励脚本（锁定小 yaw=0°，零协同）
#
# 用法：
#   ./scripts/gimbal_big_yaw_excite.sh                      # 默认 dither（0.3→4.0 Hz 力矩扫掠 ±1.8 N·m）
#   ./scripts/gimbal_big_yaw_excite.sh --mode slow          # 仅慢速往返参考（[-45°, 45°] 测摩擦）
#   ./scripts/gimbal_big_yaw_excite.sh --mode both          # 先 slow 测摩擦，再 dither 测惯量
#   ./scripts/gimbal_big_yaw_excite.sh -n                   # dry-run
#
# 安全：
#   1) 全程锁定 gimbal_target_small_yaw = 0°；
#   2) 任何退出路径（含 Ctrl-C）自动清零 gimbal_dither_big_yaw、写回目标 0° 并关流。
set -euo pipefail

SOCK=/tmp/dust.sock
LOG=/tmp/dust.log
MODE=both
DITHER_AMP=1.8
DUR_SLOW=25
DUR_DITHER=25
STEP=0.02
STREAM=gimbal_big_yaw
DRY=0

usage() { sed -n '2,13p' "$0" | sed 's/^# \{0,1\}//'; exit "${1:-0}"; }

while [[ $# -gt 0 ]]; do
    case "$1" in
        -m|--mode)     MODE="$2"; shift 2 ;;
        --dither-amp)  DITHER_AMP="$2"; shift 2 ;;
        --dur-slow)    DUR_SLOW="$2"; shift 2 ;;
        --dur-dither)  DUR_DITHER="$2"; shift 2 ;;
        --step)        STEP="$2"; shift 2 ;;
        -n|--dry-run)  DRY=1; shift ;;
        -p|--sock)     SOCK="$2"; shift 2 ;;
        -l|--log)      LOG="$2"; shift 2 ;;
        -h|--help)     usage 0 ;;
        *) echo "未知参数：$1" >&2; usage 1 ;;
    esac
done

CTL="$(cd "$(dirname "$0")" && pwd)/dust_ctl.py"
CMD_FILE="/tmp/gimbal_big_yaw_$$.txt"

cleanup() {
    rm -f "$CMD_FILE"
    if [[ "$DRY" -eq 0 ]]; then
        python3 "$CTL" -p "$SOCK" var set gimbal_dither_big_yaw 0 >/dev/null 2>&1 || true
        python3 "$CTL" -p "$SOCK" var set gimbal_target_big_yaw 0 >/dev/null 2>&1 || true
        python3 "$CTL" -p "$SOCK" log off "$STREAM" >/dev/null 2>&1 || true
    fi
}
trap cleanup EXIT INT TERM

if [[ "$DRY" -eq 0 && ! -f "$LOG" ]]; then
    echo "找不到日志 $LOG：跑程序时加  ./cmd/build/dust run 2>&1 | tee $LOG" >&2
    exit 1
fi

run_phase() {
    local mode="$1" dur="$2" amp="$3"
    awk -v mode="$mode" -v dur="$dur" -v amp="$amp" -v step="$STEP" '
    BEGIN {
        pi = 3.141592653589793
        n = int(dur / step)
        for (i = 0; i < n; i++) {
            t = i * step
            if (mode == "slow") {
                T = 25.0
                u = (t % T) / T
                tri = (u < 0.5) ? (4 * u - 1) : (3 - 4 * u)
                v = 45.0 * tri
                printf "var set gimbal_target_big_yaw %.3f\n", v
            } else {
                f0 = 0.3; f1 = 4.0
                k  = log(f1 / f0)
                phase = 2 * pi * f0 * dur / k * ((f1 / f0) ^ (t / dur) - 1)
                v = amp * sin(phase)
                if (v >  3.0) v =  3.0
                if (v < -3.0) v = -3.0
                printf "var set gimbal_dither_big_yaw %.4f\n", v
            }
        }
    }' > "$CMD_FILE"

    local count
    count=$(wc -l < "$CMD_FILE")
    echo "  → ${mode}：${dur}s，${count} 条，间隔 ${STEP}s"
    if [[ "$DRY" -eq 1 ]]; then
        return 0
    fi
    python3 "$CTL" -p "$SOCK" -f "$CMD_FILE" -w "$STEP"
    if [[ "$mode" == "slow" ]]; then
        python3 "$CTL" -p "$SOCK" var set gimbal_target_big_yaw 0 >/dev/null
        sleep 1.5
    fi
}

if [[ "$DRY" -eq 0 ]]; then
    python3 "$CTL" -p "$SOCK" var set gimbal_target_small_yaw 0 >/dev/null
    python3 "$CTL" -p "$SOCK" var set gimbal_target_big_yaw 0 >/dev/null
    python3 "$CTL" -p "$SOCK" var set gimbal_dither_big_yaw 0 >/dev/null
    sleep 1.0
    python3 "$CTL" -p "$SOCK" log on "$STREAM"
    sleep 0.2
    MARK=$(( $(wc -l < "$LOG") + 1 ))
    echo "激励开始（small_yaw=0°，日志流 ${STREAM} 已开，从第 $MARK 行起算）"
else
    MARK=1
    echo "激励开始（dry-run：small_yaw=0°）"
fi

case "$MODE" in
    slow)   run_phase slow   "$DUR_SLOW"   0 ;;
    dither) run_phase dither "$DUR_DITHER" "$DITHER_AMP" ;;
    both)   run_phase slow   "$DUR_SLOW"   0; run_phase dither "$DUR_DITHER" "$DITHER_AMP" ;;
    *)      echo "未知 mode：$MODE（可选 slow / dither / both）" >&2; exit 1 ;;
esac

if [[ "$DRY" -eq 0 ]]; then
    python3 "$CTL" -p "$SOCK" var set gimbal_dither_big_yaw 0 >/dev/null
    python3 "$CTL" -p "$SOCK" var set gimbal_target_big_yaw 0 >/dev/null
    python3 "$CTL" -p "$SOCK" log off "$STREAM"
    echo "已清零 dither、写回目标 0°，日志流已关"

    STATE=/tmp/gimbal_big_yaw_state
    printf 'log=%s\nfrom=%s\nstream=%s\n' "$LOG" "$MARK" "$STREAM" > "$STATE"

    echo
    echo "拟合（自动读 $STATE）："
    echo "  ./scripts/gimbal_big_yaw_fit.py"
fi
