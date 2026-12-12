#!/usr/bin/env bash
# 云台下 pitch 重力辨识 —— 阶段 1 准静态激励脚本（通过 shell 套接字控场，零代码改动）
#
# 用法：
#   ./scripts/gimbal_down_excite.sh                          # 默认 both（阶梯悬停 + 慢三角扫掠）
#   ./scripts/gimbal_down_excite.sh --mode step_hold         # 仅多点阶梯悬停（20°~60° 往返）
#   ./scripts/gimbal_down_excite.sh --mode slow --dur 70     # 仅 0.03 Hz 慢速三角扫掠
#   ./scripts/gimbal_down_excite.sh -n                       # dry-run（只预览命令序列，不发套接字）
#
# 原理与安全：
#   1) 全程锁定 gimbal_target_up = 0°，使上云台保持水平、消除 θ_up 耦合变量；
#   2) 目标角一律夹在 [--min, --max]（默认 20° / 60°，已扣零位后的关节系范围）；
#   3) 慢速/阶梯下跟踪误差远小于 ±10°（不会触发 up_allowed 门禁断力）；
#   4) 跑完自动把 gimbal_target_down 写回 --restore（默认 45°），随时可用 gimbal_cmd_=1 一键失能。
#
# 前提：dust_app 在跑（含套接字通道），stdout 落盘： ./cmd/build/dust run 2>&1 | tee /tmp/dust.log
set -euo pipefail

SOCK=/tmp/dust.sock
LOG=/tmp/dust.log
MODE=both
VMIN=20
VMAX=60
STEP_DEG=5
DWELL=3.5
DUR=70
DT=0.05
RESTORE=45
UP_TARGET=0
STREAM=gimbal_pitch_down
DRY=0

usage() { sed -n '2,18p' "$0" | sed 's/^# \{0,1\}//'; exit "${1:-0}"; }

while [[ $# -gt 0 ]]; do
    case "$1" in
        -m|--mode)     MODE="$2"; shift 2 ;;
        --min)         VMIN="$2"; shift 2 ;;
        --max)         VMAX="$2"; shift 2 ;;
        --step-deg)    STEP_DEG="$2"; shift 2 ;;
        --dwell)       DWELL="$2"; shift 2 ;;
        -d|--dur)      DUR="$2"; shift 2 ;;
        --dt)          DT="$2"; shift 2 ;;
        --restore)     RESTORE="$2"; shift 2 ;;
        --up-target)   UP_TARGET="$2"; shift 2 ;;
        -s|--stream)   STREAM="$2"; shift 2 ;;
        -n|--dry-run)  DRY=1; shift ;;
        -p|--sock)     SOCK="$2"; shift 2 ;;
        -l|--log)      LOG="$2"; shift 2 ;;
        -h|--help)     usage 0 ;;
        *) echo "未知参数：$1" >&2; usage 1 ;;
    esac
done

CTL="$(cd "$(dirname "$0")" && pwd)/dust_ctl.py"

if [[ "$DRY" -eq 0 && ! -f "$LOG" ]]; then
    echo "找不到日志 $LOG：跑程序时加  ./cmd/build/dust run 2>&1 | tee $LOG" >&2
    exit 1
fi

clamp_deg() {
    awk -v v="$1" -v lo="$VMIN" -v hi="$VMAX" 'BEGIN {
        if (v < lo) v = lo;
        if (v > hi) v = hi;
        printf "%.3f", v
    }'
}

run_step_hold() {
    local pts=()
    local a
    for ((a = VMIN; a <= VMAX; a += STEP_DEG)); do
        pts+=("$a")
    done
    if [[ "${pts[-1]}" -ne "$VMAX" ]]; then
        pts+=("$VMAX")
    fi
    for ((i = ${#pts[@]} - 2; i >= 0; i--)); do
        pts+=("${pts[$i]}")
    done

    echo "  → step_hold：${#pts[@]} 点（${VMIN}°↔${VMAX}°，步距 ${STEP_DEG}°），每点驻留 ${DWELL}s"
    if [[ "$DRY" -eq 1 ]]; then
        echo "    序列：${pts[*]}"
        return 0
    fi

    for p in "${pts[@]}"; do
        local v
        v=$(clamp_deg "$p")
        python3 "$CTL" -p "$SOCK" var set gimbal_target_down "$v" >/dev/null
        sleep "$DWELL"
    done
}

run_slow_tri() {
    local file=/tmp/gimbal_down_excite_$$.txt
    local mid amp
    mid=$(awk -v lo="$VMIN" -v hi="$VMAX" 'BEGIN { printf "%.3f", 0.5 * (lo + hi) }')
    amp=$(awk -v lo="$VMIN" -v hi="$VMAX" 'BEGIN { printf "%.3f", 0.5 * (hi - lo) }')

    awk -v dur="$DUR" -v dt="$DT" -v mid="$mid" -v amp="$amp" \
        -v lo="$VMIN" -v hi="$VMAX" '
    BEGIN {
        n = int(dur / dt)
        T = 33.333   # ~0.03 Hz，保证 2s 平滑曲线下跟踪误差远小于 10°
        for (i = 0; i < n; i++) {
            t = i * dt
            u = (t % T) / T
            tri = (u < 0.5) ? (4 * u - 1) : (3 - 4 * u)
            v = mid + amp * tri
            if (v < lo) v = lo
            if (v > hi) v = hi
            printf "var set gimbal_target_down %.3f\n", v
        }
    }' > "$file"

    local count
    count=$(wc -l < "$file")
    echo "  → slow：${DUR}s，${count} 条，间隔 ${DT}s，范围 [${VMIN}°, ${VMAX}°]"
    if [[ "$DRY" -eq 1 ]]; then
        rm -f "$file"
        return 0
    fi

    python3 "$CTL" -p "$SOCK" -f "$file" -w "$DT"
    rm -f "$file"
}

if [[ "$DRY" -eq 0 ]]; then
    python3 "$CTL" -p "$SOCK" var set gimbal_target_up "$UP_TARGET" >/dev/null
    python3 "$CTL" -p "$SOCK" log on "$STREAM"
    sleep 0.2
    MARK=$(( $(wc -l < "$LOG") + 1 ))
    echo "激励开始（gimbal_target_up=${UP_TARGET}°，日志流 ${STREAM} 已开，从第 $MARK 行起算）"
else
    MARK=1
    echo "激励开始（dry-run：不连套接字、不开日志流）"
fi

case "$MODE" in
    step_hold) run_step_hold ;;
    slow)      run_slow_tri ;;
    both)      run_step_hold; run_slow_tri ;;
    *)         echo "未知 mode：$MODE（可选 step_hold / slow / both）" >&2; exit 1 ;;
esac

if [[ "$DRY" -eq 0 ]]; then
    python3 "$CTL" -p "$SOCK" var set gimbal_target_down "$RESTORE" >/dev/null
    python3 "$CTL" -p "$SOCK" log off "$STREAM"
    echo "目标角已写回 ${RESTORE}°，日志流已关"

    INSTANCES=$(pgrep -c -f "dust_app" || true)
    if [[ "${INSTANCES:-0}" -gt 1 ]]; then
        echo "!! 有 ${INSTANCES} 个 dust_app 在跑：套接字与日志可能分属不同进程，先只留一个"
    fi

    DBG_LINES=$(tail -n "+${MARK}" "$LOG" 2>/dev/null | grep -c "now=" || true)
    if [[ "${DBG_LINES:-0}" -lt 100 ]]; then
        echo "!! 本次激励后 $LOG 里只有 ${DBG_LINES} 行 gimbal_pitch_down："
        echo "   ①程序要用  ./cmd/build/dust run 2>&1 | tee $LOG  起，且 --log 指同一个文件"
        echo "   ②确认只有一个实例在跑（pgrep -a dust_app）"
    fi

    STATE=/tmp/gimbal_down_state
    printf 'log=%s\nfrom=%s\nstream=%s\n' "$LOG" "$MARK" "$STREAM" > "$STATE"

    echo
    echo "拟合（不用带参数，自动读 $STATE）："
    echo "  python3 ./scripts/gimbal_down_fit.py"
fi
