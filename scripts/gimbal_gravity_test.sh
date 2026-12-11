#!/usr/bin/env bash
# 云台上 pitch 重力补偿效果验证：用 shell 套接字控场，解析日志算残差。
#
# 用法：
#   ./scripts/gimbal_gravity_test.sh --log /tmp/dust.log            # 开流→采集→关流→判定
#   ./scripts/gimbal_gravity_test.sh -n --log /tmp/dust.log         # 只解析（不发送命令）
#
# 前提：
#   1) dust_app 在跑，且构建时开了 CONFIG_DUST_CMD_SHELL_SOCKET（USE_CMD_SHELL 默认选上）；
#   2) 跑程序时 stdout 落盘：./cmd/build/dust run 2>&1 | tee /tmp/dust.log
#
# 判定模型（PitchUp 的重力前馈项，系数可经参数覆盖）：
#   torque_model = gravity_sin·sin(now°) + gravity_cos·cos(now°)
# 限位区间外按"只许往区间内出力"规则：torque 应为 0 或方向朝区间内。
set -euo pipefail

SOCK=/tmp/dust.sock
LOG=/tmp/dust.log
STREAM=gimbal_pitch_up
HOLD=15
GSIN=0.041619
GCOS=0.315195
MIN_DEG=-20
MAX_DEG=60
TOL=0.005
PARSE_ONLY=0

usage() {
    sed -n '2,12p' "$0" | sed 's/^# \{0,1\}//'
    exit "${1:-0}"
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        -n|--parse-only) PARSE_ONLY=1; shift ;;
        -l|--log)        LOG="$2"; shift 2 ;;
        -p|--sock)       SOCK="$2"; shift 2 ;;
        -s|--stream)     STREAM="$2"; shift 2 ;;
        -t|--hold)       HOLD="$2"; shift 2 ;;
        --gsin)          GSIN="$2"; shift 2 ;;
        --gcos)          GCOS="$2"; shift 2 ;;
        --min)           MIN_DEG="$2"; shift 2 ;;
        --max)           MAX_DEG="$2"; shift 2 ;;
        --tol)           TOL="$2"; shift 2 ;;
        -h|--help)       usage 0 ;;
        *) echo "未知参数：$1" >&2; usage 1 ;;
    esac
done

CTL="$(cd "$(dirname "$0")" && pwd)/dust_ctl.py"

if [[ ! -f "$LOG" ]]; then
    echo "找不到日志 $LOG" >&2
    echo "跑程序时加： ./cmd/build/dust run 2>&1 | tee $LOG" >&2
    exit 1
fi

MARK=0                                   # 只解析时统计整个文件
if [[ "$PARSE_ONLY" -eq 0 ]]; then
    if ! python3 "$CTL" -p "$SOCK" log on "$STREAM" 2>/dev/null; then
        echo "连不上套接字 $SOCK：确认程序在跑、且是开了 CONFIG_DUST_CMD_SHELL_SOCKET 的版本" >&2
        exit 1
    fi

    MARK=$(( $(wc -l < "$LOG") + 1 ))     # 只统计本次开流之后的行
    echo "已开流 $STREAM，采集 ${HOLD}s …"
    sleep "$HOLD"
    python3 "$CTL" -p "$SOCK" log off "$STREAM" >/dev/null
fi

echo "解析 $LOG 第 ${MARK} 行之后的内容（模型 ${GSIN}·sin + ${GCOS}·cos，限位 [${MIN_DEG}, ${MAX_DEG}] deg，容差 ${TOL} N·m）"
echo

awk -v gsin="$GSIN" -v gcos="$GCOS" -v mind="$MIN_DEG" -v maxd="$MAX_DEG" -v tol="$TOL" -v start="$MARK" '
function deg2rad(d) { return d * 3.141592653589793 / 180 }
NR <= start { next }
{
    seen_now = 0; seen_tor = 0
    for (i = 1; i <= NF; i++) {
        if ($i ~ /^now=/)    { split($i, a, "="); now = a[2] + 0; seen_now = 1 }
        if ($i ~ /^torque=/) { split($i, a, "="); tor = a[2] + 0; seen_tor = 1 }
    }
    if (!seen_now || !seen_tor) next

    model = gsin * sin(deg2rad(now)) + gcos * cos(deg2rad(now))
    res   = tor - model
    if (res < 0) res = -res

    n++

    if (now > mind && now < maxd) {
        in_range++
        sum_res += res                       # 残差只在区间内统计：区间外本就不该按模型出力
        if (res > max_res) max_res = res
        if (res > tol) bad++
        if (res <= tol && (model < 0 ? tor <= 0 : tor >= 0)) same++
    } else {
        outside++
        if (tor == 0)                    zeroed++
        else if (tor > 0 && now <= mind) inward++
        else if (tor < 0 && now >= maxd) inward++
        else                             outward++
    }
}
END {
    if (n == 0) { print "!! 没有可用采样：确认 log 流名、是否真的在动"; exit 2 }

    printf "采样点数        : %d\n", n
    printf "限位区间内      : %d 点，符号一致 %d 点\n", in_range, same
    printf "限位区间外      : %d 点（无出力 %d，朝内出力 %d，朝外出力 %d）\n", outside, zeroed, inward, outward
    printf "区间内残差 |torque-model| : 均值 %.4f，最大 %.4f N·m，超容差 %d 点\n", (in_range > 0 ? sum_res / in_range : 0), max_res, bad
    print  "--------------------------------------------------"
    if (bad == 0 && in_range > 0 && same == in_range && outward == 0)
        print "结论：重力补偿与模型一致（残差全在容差内、符号全对、限位规则无越界出力）"
    else
        print "结论：有偏差 —— 看上面哪一项不为零（符号全对但残差大 = 系数要重辨识；符号不对 = imu.pitch 方向或系数符号反）"
}' "$LOG"
