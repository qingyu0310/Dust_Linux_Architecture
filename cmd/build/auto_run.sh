#!/usr/bin/env bash
# 自动检测远端版本，有更新则拉取并增量编译后运行；一致或离线时直接运行本地版本。
#
# 用法：
#   ./cmd/build/auto_run.sh [选项] [-- 程序参数...]
#
# 选项：
#   --host-only             仅检测并更新上位机（Git 拉取 + 编译），不更新下位机固件
#   --fw-only               仅检测并更新下位机固件（Release 下载），不更新上位机代码
#   --remote <name>         远端名（默认: origin）
#   --branch <name>         分支名（默认: 当前分支，或 main）
#   --probe-timeout <sec>   版本探针超时秒数（默认: 5，也可用环境变量 DUST_PROBE_TIMEOUT）
#   --pull-timeout <sec>    拉取代码超时秒数（默认: 30，也可用环境变量 DUST_PULL_TIMEOUT）
#   --clean                 触发更新编译时执行全量重建（build.sh --clean）
#   -h, --help              显示本帮助

set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "${ROOT}"
APP="${ROOT}/project/build/project/dust_app"
FW_REPO="${DUST_FW_REPO:-HNUST-Dust/Dust_Sentinel_Robot_2027}"
FW_DIR="${ROOT}/firmware"
FW_BIN="${FW_DIR}/zephyr.bin"
FW_META="${FW_DIR}/release.meta"

REMOTE="${DUST_REMOTE:-origin}"
BRANCH="${DUST_BRANCH:-}"
PROBE_TIMEOUT="${DUST_PROBE_TIMEOUT:-5}"
PULL_TIMEOUT="${DUST_PULL_TIMEOUT:-30}"
CLEAN_BUILD=0
UPDATE_HOST=1
UPDATE_FW=1
APP_ARGS=()

while [[ $# -gt 0 ]]; do
    case "$1" in
        --host-only)     UPDATE_HOST=1; UPDATE_FW=0; shift ;;
        --fw-only)       UPDATE_HOST=0; UPDATE_FW=1; shift ;;
        --remote)        REMOTE="$2"; shift 2 ;;
        --branch)        BRANCH="$2"; shift 2 ;;
        --probe-timeout) PROBE_TIMEOUT="$2"; shift 2 ;;
        --pull-timeout)  PULL_TIMEOUT="$2"; shift 2 ;;
        --clean)         CLEAN_BUILD=1; shift ;;
        -h|--help)
            sed -n '2,16p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
            exit 0 ;;
        --)
            shift
            APP_ARGS=("$@")
            break ;;
        *)
            APP_ARGS+=("$1")
            shift ;;
    esac
done

validate_pos_int() {
    local name="$1" val="$2"
    if ! [[ "${val}" =~ ^[1-9][0-9]*$ ]]; then
        echo "[auto] 参数错误: ${name} 必须是正整数（当前: ${val}）" >&2
        exit 2
    fi
}

validate_pos_int "--probe-timeout" "${PROBE_TIMEOUT}"
validate_pos_int "--pull-timeout" "${PULL_TIMEOUT}"

run_build() {
    if [[ "${CLEAN_BUILD}" -eq 1 ]]; then
        "${ROOT}/cmd/build/build.sh" --clean
    else
        "${ROOT}/cmd/build/build.sh"
    fi
}

sync_firmware() {
    local proxy_env=()
    if [[ -z "${https_proxy:-}${HTTPS_PROXY:-}" ]] && timeout 1s bash -c 'cat < /dev/null > /dev/tcp/127.0.0.1/7897' 2>/dev/null; then
        proxy_env=(env http_proxy=http://127.0.0.1:7897 https_proxy=http://127.0.0.1:7897 HTTP_PROXY=http://127.0.0.1:7897 HTTPS_PROXY=http://127.0.0.1:7897)
    fi

    local api_url="https://api.github.com/repos/${FW_REPO}/releases/latest"
    local json=""
    if ! json="$("${proxy_env[@]}" curl -4 -fsSL --connect-timeout 4 -m "${PROBE_TIMEOUT}" -H "Accept: application/vnd.github+json" "${api_url}" 2>/dev/null)"; then
        echo "[auto] 警告: 检测下位机 Release 超时或网络不可达，保留本地固件" >&2
        return 0
    fi

    local parsed=""
    if ! parsed="$(python3 -c '
import datetime, json, sys
data = json.load(sys.stdin)
rel_id = str(data.get("id", ""))
tag = str(data.get("tag_name", ""))
updated = str(data.get("updated_at", ""))
pub = str(data.get("published_at") or updated or "")
rel_ts = 0
if pub:
    rel_ts = int(datetime.datetime.fromisoformat(pub.replace("Z", "+00:00")).timestamp())
url = ""
for a in data.get("assets", []):
    if a.get("name") == "zephyr.bin":
        url = a.get("browser_download_url", "")
        break
print(f"{rel_id}\t{tag}\t{updated}\t{rel_ts}\t{url}")
' <<< "${json}" 2>/dev/null)"; then
        echo "[auto] 警告: 解析下位机 Release 元数据失败，保留本地固件" >&2
        return 0
    fi

    local rel_id tag updated rel_ts dl_url
    IFS=$'\t' read -r rel_id tag updated rel_ts dl_url <<< "${parsed}"
    if [[ -z "${dl_url}" ]]; then
        echo "[auto] 警告: 最新 Release (${tag:-unknown}) 未附带 zephyr.bin，跳过下载" >&2
        return 0
    fi

    local cur_key=""
    if [[ -f "${FW_META}" ]]; then
        cur_key="$(head -n 1 "${FW_META}" 2>/dev/null || true)"
    fi
    local new_key="${rel_id}|${tag}|${updated}|${rel_ts}"
    if [[ "${cur_key}" == "${new_key}" && -s "${FW_BIN}" ]]; then
        echo "[auto] 下位机固件已是最新 Release (${tag})"
        return 0
    fi

    mkdir -p "${FW_DIR}"
    local tmp_bin="${FW_BIN}.tmp"
    echo "[auto] 发现下位机新固件 Release (${tag})，正在下载 zephyr.bin (超时 ${PULL_TIMEOUT}s)..."
    if "${proxy_env[@]}" curl -4 --http1.1 --connect-timeout 4 --retry 2 --retry-delay 1 -fsSL -m "${PULL_TIMEOUT}" -o "${tmp_bin}" "${dl_url}" && [[ -s "${tmp_bin}" ]]; then
        mv -f "${tmp_bin}" "${FW_BIN}"
        printf '%s\n' "${new_key}" > "${FW_META}"
        echo "[auto] 固件已更新至 ${FW_BIN} (${tag})"
    else
        rm -f "${tmp_bin}"
        echo "[auto] 警告: 下载 zephyr.bin 失败，保留本地固件" >&2
    fi
}

run_app() {
    local ota_mode="0"
    if [[ "${UPDATE_FW}" -eq 1 ]]; then
        sync_firmware
        if [[ "${UPDATE_HOST}" -eq 0 ]]; then
            ota_mode="force"
        else
            ota_mode="1"
        fi
    fi
    if [[ ! -x "${APP}" ]]; then
        echo "[auto] 本地尚无可执行程序，先执行编译..."
        run_build
    fi
    DUST_OTA="${ota_mode}" exec "${ROOT}/cmd/build/run.sh" "${APP_ARGS[@]}"
}

if [[ "${UPDATE_HOST}" -eq 0 ]]; then
    run_app
fi

if ! git -C "${ROOT}" rev-parse --is-inside-work-tree >/dev/null 2>&1; then
    echo "[auto] 警告: 当前目录不是 Git 仓库，跳过版本检测，直接运行本地版本" >&2
    run_app
fi

if [[ -z "${BRANCH}" ]]; then
    BRANCH="$(git -C "${ROOT}" symbolic-ref --quiet --short HEAD 2>/dev/null || echo "main")"
fi

LOCAL_SHA="$(git -C "${ROOT}" rev-parse HEAD)"
SSH_CMD="ssh -o ConnectTimeout=${PROBE_TIMEOUT} -o BatchMode=yes"
if command -v nc >/dev/null 2>&1 && timeout 1s bash -c 'cat < /dev/null > /dev/tcp/127.0.0.1/7897' 2>/dev/null; then
    SSH_CMD="${SSH_CMD} -o ProxyCommand=\"nc -X connect -x 127.0.0.1:7897 %h %p\""
fi

echo "[auto] 检测远端版本 (${REMOTE}/${BRANCH}, 探针超时 ${PROBE_TIMEOUT}s)..."
REMOTE_LINE=""
if ! REMOTE_LINE="$(GIT_SSH_COMMAND="${SSH_CMD}" timeout "${PROBE_TIMEOUT}s" \
    git -C "${ROOT}" ls-remote "${REMOTE}" "refs/heads/${BRANCH}" 2>/dev/null)"; then
    echo "[auto] 警告: 远端版本检测超时或网络不可达，降级运行本地版本 (${LOCAL_SHA:0:7})" >&2
    run_app
fi

REMOTE_SHA="$(awk 'NR==1 {print $1}' <<< "${REMOTE_LINE}")"
if [[ -z "${REMOTE_SHA}" ]]; then
    echo "[auto] 警告: 未找到远端分支 ${REMOTE}/${BRANCH}，降级运行本地版本 (${LOCAL_SHA:0:7})" >&2
    run_app
fi

HAS_DIRTY_TRACKED=0
if ! git -C "${ROOT}" diff --quiet || ! git -C "${ROOT}" diff --cached --quiet; then
    HAS_DIRTY_TRACKED=1
fi

if [[ "${LOCAL_SHA}" == "${REMOTE_SHA}" && "${HAS_DIRTY_TRACKED}" -eq 0 ]]; then
    echo "[auto] 已是最新版本 (${LOCAL_SHA:0:7})，直接运行"
    run_app
fi

if [[ "${LOCAL_SHA}" != "${REMOTE_SHA}" ]]; then
    echo "[auto] 发现新版本: 本地 ${LOCAL_SHA:0:7} -> 远端 ${REMOTE_SHA:0:7}"
else
    echo "[auto] 检测到本地存在未提交改动，将从远端覆盖同步 (${REMOTE_SHA:0:7})"
fi

echo "[auto] 正在拉取更新并覆盖本地 (超时 ${PULL_TIMEOUT}s)..."
if ! GIT_SSH_COMMAND="${SSH_CMD}" timeout "${PULL_TIMEOUT}s" \
    git -C "${ROOT}" fetch "${REMOTE}" "${BRANCH}"; then
    echo "[auto] 警告: 拉取远端更新失败或超时，降级运行本地版本 (${LOCAL_SHA:0:7})" >&2
    run_app
fi

git -C "${ROOT}" reset --hard "${REMOTE}/${BRANCH}"

echo "[auto] 代码已更新至 $(git -C "${ROOT}" rev-parse --short HEAD)，开始编译..."
run_build

echo "[auto] 编译完成，准备启动..."
run_app
