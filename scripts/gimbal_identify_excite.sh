#!/usr/bin/env bash
# 云台 pitch 关节辨识 —— 激励脚本（**环内激励**：只改目标角，线程一行不改）
#
# 用法：
#   ./scripts/gimbal_identify_excite.sh --mode all                  # 全部波形依次跑
#   ./scripts/gimbal_identify_excite.sh --mode slow --amp 35 --dur 40   # 缓慢大行程（复核重力）
#   ./scripts/gimbal_identify_excite.sh --mode sweep --amp 6 --dur 40
#
# 波形（--mode）：
#   sweep  对数扫掠 0.05→3 Hz，中心 --mid，幅值 --amp
#   multi  多正弦 0.3/0.7/1.5/3/6 Hz
#   step   正反阶跃 --mid±--amp，每 1 s 翻一次
#   slow   0.05 Hz 三角（周期 20 s），大行程用 --amp 35
#   all    sweep → multi → step → slow 依次
#
# 安全：目标角一律夹在 [--min, --max]（默认 -20 / 20，与 kPitchUpConfig 的软件限位一致）；
#       跑完把 gimbal_target_up 写回 --restore（默认 0，与 kPitchUpTargetDeg 一致）；
#       随时可用 gimbal_cmd_=1 一键失能。
#
# 前提：dust_app 在跑（含套接字通道），stdout 落盘： ./cmd/build/dust run 2>&1 | tee /tmp/dust.log
set -euo pipefail

SOCK=/tmp/dust.sock
LOG=/tmp/dust.log
MODE=sweep
AMP=6
DUR=40
MID=14
STEP=0.02
VMIN=-20
VMAX=20
RESTORE=0
STREAM=gimbal_pitch_up
DRY=0

usage() { sed -n '2,20p' "$0" | sed 's/^# \{0,1\}//'; exit "${1:-0}"; }

while [[ $# -gt 0 ]]; do
    case "$1" in
        -m|--mode)    MODE="$2"; shift 2 ;;
        -a|--amp)     AMP="$2"; shift 2 ;;
        -d|--dur)     DUR="$2"; shift 2 ;;
        --mid)        MID="$2"; shift 2 ;;
        --step)       STEP="$2"; shift 2 ;;
        --min)        VMIN="$2"; shift 2 ;;
        --max)        VMAX="$2"; shift 2 ;;
        --restore)    RESTORE="$2"; shift 2 ;;
        -s|--stream)  STREAM="$2"; shift 2 ;;
        -n|--dry-run) DRY=1; shift ;;
        -p|--sock)    SOCK="$2"; shift 2 ;;
        -l|--log)     LOG="$2"; shift 2 ;;
        -h|--help)    usage 0 ;;
        *) echo "未知参数：$1" >&2; usage 1 ;;
    esac
done

CTL="$(cd "$(dirname "$0")" && pwd)/dust_ctl.py"

if [[ ! -f "$LOG" ]]; then
    echo "找不到日志 $LOG：跑程序时加  ./cmd/build/dust run 2>&1 | tee $LOG" >&2
    exit 1
fi

gen_wave() {   # $1=mode $2=dur $3=amp $4=mid $5=step
    awk -v mode="$1" -v dur="$2" -v amp="$3" -v mid="$4" -v step="$5" \
        -v vmin="$VMIN" -v vmax="$VMAX" '
    BEGIN {
        pi = 3.141592653589793
        n = int(dur / step)
        for (i = 0; i < n; i++) {
            t = i * step
            if (mode == "sweep") {
                f0 = 0.05; f1 = 3.0
                k  = log(f1 / f0)
                phase = 2 * pi * f0 * dur / k * ((f1 / f0) ^ (t / dur) - 1)   # 对数扫掠的相位积分
                v = mid + amp * sin(phase)
            } else if (mode == "multi") {
                v = mid + amp / 3 * (sin(2*pi*0.3*t) + sin(2*pi*0.7*t) + sin(2*pi*1.5*t) + sin(2*pi*3.0*t))
            } else if (mode == "step") {
                v = (int(t) % 2 == 0) ? mid + amp : mid - amp
            } else if (mode == "slow") {
                T = 20; u = (t % T) / T
                tri = (u < 0.5) ? (4*u - 1) : (3 - 4*u)
                v = mid + amp * tri
            } else {
                v = mid
            }
            if (v < vmin) v = vmin
            if (v > vmax) v = vmax
            printf "var set gimbal_target_up %.3f\n", v
        }
    }'
}

send_wave() {   # $1=mode $2=dur
    local file=/tmp/gimbal_excite_$$.txt
    gen_wave "$1" "$2" "$AMP" "$MID" "$STEP" > "$file"
    local count min max
    count=$(wc -l < "$file")
    min=$(awk -F' ' '{v=$4+0; if (NR==1 || v<m) m=v; if (NR==1 || v>M) M=v} END{printf "%.2f", m}' "$file")
    max=$(awk -F' ' '{v=$4+0; if (NR==1 || v<m) m=v; if (NR==1 || v>M) M=v} END{printf "%.2f", M}' "$file")
    local clamp_note=""
    if [[ "$min" == "$(printf '%.2f' "$VMIN")" || "$max" == "$(printf '%.2f' "$VMAX")" ]]; then
        clamp_note="  ← 触到夹紧边界"
    fi
    echo "  → $1：${2}s，${count} 条，间隔 ${STEP}s，目标角范围 [${min}, ${max}]${clamp_note}"
    if [[ "$DRY" -eq 1 ]]; then
        rm -f "$file"
        return 0
    fi
    python3 "$CTL" -p "$SOCK" -f "$file" -w "$STEP"
    rm -f "$file"
}

# 日志流由本脚本自己开、自己关（DBG 默认静默，不开就没有拟合要用的行）
if [[ "$DRY" -eq 0 ]]; then
    python3 "$CTL" -p "$SOCK" log on "$STREAM"
    sleep 0.2                                    # 等开流生效，再切行号
fi

MARK=$(( $(wc -l < "$LOG") + 1 ))
if [[ "$DRY" -eq 1 ]]; then
    echo "激励开始（dry-run：不连套接字、不开日志流）"
else
    echo "激励开始（日志流 ${STREAM} 已开，日志从第 $MARK 行起算）"
fi

if [[ "$MODE" == "all" ]]; then
    send_wave sweep "$(( DUR / 2 ))"
    send_wave multi "$(( DUR / 2 ))"
    send_wave step  "$(( DUR / 5 ))"
    send_wave slow  "$DUR"
else
    send_wave "$MODE" "$DUR"
fi

if [[ "$DRY" -eq 0 ]]; then
    python3 "$CTL" -p "$SOCK" var set gimbal_target_up "$RESTORE" >/dev/null
    python3 "$CTL" -p "$SOCK" log off "$STREAM"
    echo "目标角已写回 ${RESTORE}°，日志流已关"
fi
# 两条自检：多实例 / 日志没落在 --log 上（本轮跑完才发现就白跑）
INSTANCES=$(pgrep -c -f "dust_app" || true)
if [[ "$DRY" -eq 0 && "${INSTANCES:-0}" -gt 1 ]]; then
    echo "!! 有 ${INSTANCES} 个 dust_app 在跑：套接字与日志可能分属不同进程，先只留一个"
fi

DBG_LINES=$(tail -n "+${MARK}" "$LOG" 2>/dev/null | grep -c "now=" || true)
if [[ "$DRY" -eq 0 && "${DBG_LINES:-0}" -lt 100 ]]; then
    echo "!! 本次激励后 $LOG 里只有 ${DBG_LINES} 行 DBG（now=），样本不足，跳过自动拟合："
    echo "   ①确认 dust run 已启动且云台已使能"
    echo "   ②确认只有一个实例在跑（pgrep -a dust_app）"
fi

STATE=/tmp/gimbal_identify_state                       # 本次激励的日志与起始行号，fit 直接读
FIT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/gimbal_identify_fit.py"
if [[ "$DRY" -eq 0 ]]; then
    printf 'log=%s\nfrom=%s\nstream=%s\n' "$LOG" "$MARK" "$STREAM" > "$STATE"
    if [[ "${DBG_LINES:-0}" -ge 100 ]]; then
        echo
        echo "激励采集完成，开始自动拟合..."
        python3 "$FIT" --window 50 --align 0 --fit-gravity
    fi
else
    echo
    echo "dry-run 结束（正式运行后将自动执行: python3 $FIT --window 50 --align 0 --fit-gravity）"
fi
