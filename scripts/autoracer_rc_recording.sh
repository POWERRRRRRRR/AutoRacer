#!/usr/bin/env bash
set -Eeuo pipefail

PRODUCT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
MAPPING_ROOT="${RC_MAPPING_ROOT:-${PRODUCT_ROOT}/data/mapping}"
RECORDINGS_ROOT="${MAPPING_ROOT}/recordings"
RUNTIME_ROOT="${MAPPING_ROOT}/.runtime"
ACTIVE_ROOT="${RUNTIME_ROOT}/active"
QOS_FILE="${PRODUCT_ROOT}/src/platform/rc/autoracer_rc_bringup/config/rc/mapping_recording_qos.yaml"
PREFLIGHT_TOOL="${PRODUCT_ROOT}/scripts/autoracer_rc_recording_preflight.py"
STOP_SCRIPT="${PRODUCT_ROOT}/scripts/autoracer_rc_recording_stop.sh"

source "$PRODUCT_ROOT/scripts/lib/rc/ports.bash"
G90_DEVICE="/dev/serial/by-id/usb-1a86_USB_Single_Serial_5AA6079369-if00"
G90_COM2_DEVICE="${RC_G90_COM2_DEVICE:-/dev/autoracer_g90_com2}"
G90_NTRIP_CONFIG_FILE="${RC_G90_NTRIP_CONFIG_FILE:-${XDG_CONFIG_HOME:-${HOME}/.config}/autoracer-rc/g90-ntrip.env}"
IMU_DEVICE="/dev/serial/by-id/usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_0003-if00-port0"

LOCKED_PILOT_HEAD="8ab7b803c8b5e78a8ee8cecefe22f8fd0fc5197f"
FIRMWARE_BASELINE="d31c6046234caa785f5ed5aa391b7fe0b16fb9c9"
RESERVED_FREE_BYTES=$((50 * 1024 * 1024 * 1024))
SPLIT_BYTES=$((4 * 1024 * 1024 * 1024))
CACHE_BYTES=$((256 * 1024 * 1024))

LABEL=""
SITE=""
OPERATOR_NAME="$(id -un)"
DRY_RUN="false"
VERBOSE="false"
ALLOW_DEGRADED_LIDAR="${RC_MAPPING_ALLOW_DEGRADED_LIDAR:-0}"
START_SUCCEEDED="false"
SESSION_DIR=""
MAPPING_DASHBOARD_ACTIVE="false"
MAPPING_DASHBOARD_FD=3
PREFLIGHT_GNSS_SUMMARY="RTK Fixed/Float，保留真实 quality"
RECORDING_STARTED_EPOCH=0
CAMERA_MODE="off"
CAMERA_PID=""
CAMERA_TOOL="${PRODUCT_ROOT}/scripts/autoracer_rc_recording_zed.py"
CAPTURE_MODE="strict"
MENU_TITLE="AutoRacer RC · 建图录制"
MONITOR_STATUS="ACQUIRING"
MONITOR_READY="false"
MONITOR_DETAIL="等待数据监测"
MONITOR_GNSS="尚无观测"
LAST_MONITOR_LINE=""

usage() {
  cat <<'EOF'
内部用法：
  autoracer_rc_recording.sh --site <场地> [--label <简短标签>] \
    [--operator <姓名>] [--camera off|zedx] [--capture-mode strict|gnss_degraded] [--verbose] [--dry-run]

说明：
  - 正式操作请在 ./AutoRacer maintenance 中选择 RC 和“录制建图数据”。
  - strict 模式接受 RTK Fixed/Float、完整 GST、THS A；两种模式均执行 5 秒质量窗口。
  - GGA quality 4/5 按原值记录，绝不把 Float 重标为 Fixed。
  - GNSS 退化建图采集要求 COM2/CORS 已连接；RTCM 新鲜度和 GNSS 定位质量仅记录。
  - 可选同时录制 ZED X 双目 SVO2；与 bag 共用 S/Q，不计算在线深度。
  - 只录 LiDAR/IMU/G90 及选中的相机原始数据；不启动底盘、Planning、Control 或车辆输出。
  - RC_MAPPING_ALLOW_DEGRADED_LIDAR=1 只为本会话审计放行 lidar_rate/
    lidar_maximum_gap；原始 FAIL 和实测值仍写入证据。
  - --dry-run 只检查命令、安装和静态条件，不启动节点、不打开设备、不创建会话。
EOF
}

fail() {
  if [[ "${MAPPING_DASHBOARD_ACTIVE:-false}" == "true" ]]; then
    local data_state="未开始"
    if [[ -r "${ACTIVE_ROOT}/recording_started" ]] \
      && [[ "$(<"${ACTIVE_ROOT}/recording_started")" == "true" ]]
    then
      data_state="已开始；确认后将安全停止并保留现有数据"
    fi
    printf '错误：%s\n' "$*" >>"${SESSION_DIR}/logs/dashboard.log" 2>/dev/null || true
    mapping_dashboard_render_failure "运行准备" "$*" "${data_state}"
    mapping_dashboard_wait_for_q
    exit 1
  fi
  printf '错误：%s\n' "$*" >&2
  if [[ "${CAPTURE_MODE}" == "gnss_degraded" && -n "${SESSION_DIR}" && -d "${ACTIVE_ROOT}" ]]; then
    printf '证据：%s/logs；按 Q 确认后清理。\n' "${SESSION_DIR}" >&2
    local key=""
    while IFS= read -r -s -n 1 key; do [[ "${key}" =~ ^[qQ]$ ]] && break; done
  fi
  exit 1
}

validate_text() {
  local field_name="$1"
  local value="$2"
  [[ -n "${value}" ]] || fail "${field_name} 不能为空"
  [[ ${#value} -le 128 ]] || fail "${field_name} 不能超过 128 个字符"
  [[ "${value}" != *$'\n'* && "${value}" != *$'\r'* && "${value}" != *$'\t'* ]] ||
    fail "${field_name} 不能包含控制字符"
}

mapping_dashboard_begin() {
  if [[ ! -t 0 || ! -t 1 || "${TERM:-dumb}" == "dumb" || "${VERBOSE}" == "true" ]]; then
    return 0
  fi
  if ! { exec 3>/dev/tty; } 2>/dev/null; then
    return 0
  fi
  MAPPING_DASHBOARD_ACTIVE="true"
  export RC_MAPPING_DASHBOARD_FD="${MAPPING_DASHBOARD_FD}"
  printf '\033[?1049h\033[?25l\033[H\033[2J' >&3
}

mapping_dashboard_end() {
  if [[ "${MAPPING_DASHBOARD_ACTIVE}" != "true" ]]; then
    return 0
  fi
  printf '\033[?25h\033[?1049l' >&3 2>/dev/null || true
  exec 3>&-
  unset RC_MAPPING_DASHBOARD_FD
  MAPPING_DASHBOARD_ACTIVE="false"
}

mapping_dashboard_columns() {
  local dimensions=""
  local columns=""
  dimensions="$(stty size </dev/tty 2>/dev/null || true)"
  columns="${dimensions##* }"
  if [[ ! "${columns}" =~ ^[0-9]+$ ]]; then
    columns=80
  fi
  ((columns < 4)) && columns=4
  printf '%s\n' "${columns}"
}

mapping_dashboard_fit() {
  local text="$1"
  local maximum_width="$2"
  local width=0
  local index character code character_width
  for ((index = 0; index < ${#text}; index += 1)); do
    character="${text:index:1}"
    printf -v code '%d' "'${character}"
    if ((code <= 127)); then
      character_width=1
    else
      character_width=2
    fi
    width=$((width + character_width))
  done
  if ((width <= maximum_width)); then
    printf '%s' "${text}"
    return 0
  fi

  local output=""
  local output_width=0
  local content_limit=$((maximum_width - 2))
  ((content_limit < 0)) && content_limit=0
  for ((index = 0; index < ${#text}; index += 1)); do
    character="${text:index:1}"
    printf -v code '%d' "'${character}"
    if ((code <= 127)); then
      character_width=1
    else
      character_width=2
    fi
    if ((output_width + character_width > content_limit)); then
      break
    fi
    output+="${character}"
    output_width=$((output_width + character_width))
  done
  printf '%s…' "${output}"
}

mapping_dashboard_draw() {
  [[ "${MAPPING_DASHBOARD_ACTIVE}" == "true" ]] || return 0
  local columns line line_number=0
  local line_count=$#
  columns="$(mapping_dashboard_columns)"
  columns=$((columns - 1))
  printf '\033[H' >&3
  for line in "$@"; do
    line_number=$((line_number + 1))
    [[ "${CAPTURE_MODE}" != "gnss_degraded" ]] || printf '\r\033[2K' >&3
    mapping_dashboard_fit "${line}" "${columns}" >&3
    if ((line_number < line_count)); then
      printf '\n' >&3
    fi
  done
  printf '\033[J' >&3
}

format_bytes() {
  local bytes="${1:-0}"
  awk -v bytes="${bytes}" 'BEGIN {
    split("B KiB MiB GiB TiB", units, " ")
    value = bytes + 0
    unit = 1
    while (value >= 1024 && unit < 5) { value /= 1024; unit += 1 }
    if (unit == 1) printf "%.0f %s", value, units[unit]
    else printf "%.1f %s", value, units[unit]
  }'
}

format_elapsed() {
  local total="${1:-0}"
  ((total < 0)) && total=0
  printf '%02d:%02d:%02d' \
    "$((total / 3600))" "$(((total % 3600) / 60))" "$((total % 60))"
}

mapping_dashboard_render_starting() {
  mapping_dashboard_draw \
    "${MENU_TITLE}" \
    "" \
    "阶段 1/6    设备预检" \
    "" \
    "场地        ${SITE}" \
    "会话        ${SESSION_ID}" \
    "Sensing     启动中" \
    "LiDAR       等待    驱动启动" \
    "IMU         等待    驱动启动" \
    "G90 COM1    等待    NMEA 驱动启动" \
    "G90 COM2    等待    差分 relay 启动" \
    "底盘        未启动（合同）" \
    "" \
    "状态        正在启动采集系统" \
    "" \
    "                                              [Q] 取消"
}

mapping_dashboard_render_ready() {
  local preflight_state="PASS"
  if [[ "${PREFLIGHT_OVERRIDE_ACCEPTED:-false}" == "true" ]]; then
    preflight_state="PASS（LiDAR 降级项已留证）"
  fi
  local gnss_rows=("GNSS 解算   ${PREFLIGHT_GNSS_SUMMARY}")
  if [[ "${CAPTURE_MODE}" == "gnss_degraded" ]]; then
    gnss_rows=("GNSS 观测   ${MONITOR_GNSS}" "开始条件    ${MONITOR_READY}（链路 ${MONITOR_STATUS}）")
  fi
  mapping_dashboard_draw \
    "${MENU_TITLE}" \
    "" \
    "阶段 3/6    READY" \
    "" \
    "设备预检    ${preflight_state}" \
    "质量窗口    PASS" \
    "${gnss_rows[@]}" \
    "相机录制    ${CAMERA_MODE:-off} ${CAMERA_DETAIL:-与 bag 共用 S/Q}" \
    "底盘        未启动" \
    "控制链      未启动" \
    "正式 rosbag 尚未开始" \
    "" \
    "场地        ${SITE}" \
    "会话        ${SESSION_ID}" \
    "磁盘可用    $(format_bytes "${AVAILABLE_BYTES}")" \
    "" \
    "                 [S] 开始录制    [Q] 取消"
}

mapping_dashboard_render_recording() {
  local now elapsed bag_bytes available sensing_state recorder_state
  now="$(date +%s)"
  elapsed=$((now - RECORDING_STARTED_EPOCH))
  bag_bytes="$(du -sb -- "${BAG_DIR}" 2>/dev/null | awk '{print $1}')"
  bag_bytes="${bag_bytes:-0}"
  available="${CURRENT_AVAILABLE_BYTES:-${AVAILABLE_BYTES}}"
  if kill -0 "${SENSING_PID}" >/dev/null 2>&1; then
    sensing_state="正常"
  else
    sensing_state="故障"
  fi
  if recorder_identity_matches; then
    recorder_state="正常"
  else
    recorder_state="故障"
  fi
  local monitor_rows=()
  if [[ "${CAPTURE_MODE}" == "gnss_degraded" ]]; then
    monitor_rows=("数据链路    ${MONITOR_STATUS}" "GNSS 观测   ${MONITOR_GNSS}")
  fi
  mapping_dashboard_draw \
    "${MENU_TITLE}" \
    "" \
    "阶段 4/6    正在录制" \
    "" \
    "录制时间    $(format_elapsed "${elapsed}")" \
    "已写入      $(format_bytes "${bag_bytes}")" \
    "磁盘可用    $(format_bytes "${available}")" \
    "磁盘保留线  $(format_bytes "${RESERVED_FREE_BYTES}")" \
    "" \
    "Sensing     ${sensing_state}" \
    "Recorder    ${recorder_state}" \
    "${monitor_rows[@]}" \
    "相机录制    ${CAMERA_MODE:-off} ${CAMERA_DETAIL:-与 bag 共用 S/Q}" \
    "底盘        未启动" \
    "控制链      未启动" \
    "会话        ${SESSION_ID}" \
    "" \
    "                         [Q] 正常停止并封存"
}

mapping_dashboard_render_stopping() {
  local reason="$1"
  mapping_dashboard_draw \
    "${MENU_TITLE}" \
    "" \
    "阶段 5/6    停止并封存" \
    "" \
    "停止 Recorder       进行中" \
    "等待数据落盘         等待" \
    "停止 Sensing         等待" \
    "检查 rosbag metadata 等待" \
    "检查必要 topic        等待" \
    "生成 manifest         等待" \
    "计算 SHA-256          等待" \
    "" \
    "停止原因    ${reason}" \
    "状态        请勿关闭终端或断电"
}

mapping_dashboard_render_failure() {
  local stage="$1"
  local reason="$2"
  local data_state="$3"
  mapping_dashboard_draw \
    "${MENU_TITLE}" \
    "" \
    "结果        FAIL" \
    "故障阶段    ${stage}" \
    "故障原因    ${reason}" \
    "" \
    "正式 rosbag ${data_state}" \
    "相机录制    ${CAMERA_MODE:-off} ${CAMERA_DETAIL:-与 bag 共用 S/Q}" \
    "底盘        未启动" \
    "控制链      未启动" \
    "会话        ${SESSION_ID}" \
    "证据目录    ${SESSION_DIR}" \
    "" \
    "故障结论已经固定，不会自动重试。" \
    "                              [Q] 确认并返回"
}

mapping_dashboard_render_result() {
  local stop_result="$1"
  local manifest="${SESSION_DIR}/manifests/stop_manifest.json"
  local summary=""
  local status="FAIL"
  local duration_ns="0"
  local total_raw_bytes="0"
  local message_count="0"
  local failures="封存结果不可用"
  if [[ -f "${manifest}" ]]; then
    summary="$(python3 - "${manifest}" <<'PY'
import json
from pathlib import Path
import sys

payload = json.loads(Path(sys.argv[1]).read_text(encoding="utf-8"))
values = (
    str(payload.get("status", "FAIL")),
    str((payload.get("metadata") or {}).get("duration_ns", 0)),
    str(payload.get("total_raw_bytes", 0)),
    str((payload.get("metadata") or {}).get("message_count", 0)),
    "、".join(str(item) for item in payload.get("failures") or []),
)
print("\t".join(value.replace("\t", " ").replace("\n", " ") for value in values))
PY
)"
    IFS=$'\t' read -r status duration_ns total_raw_bytes message_count failures <<<"${summary}"
  fi
  local result_row="结果        PASS"
  if [[ "${CAPTURE_MODE}" == "gnss_degraded" ]]; then
    result_row="封存结果    ${status}（不代表地图合格）"
  fi
  if ((stop_result == 0)) && [[ "${status}" == "PASS" || ( "${CAPTURE_MODE}" == "gnss_degraded" && "${status}" == "REVIEW_REQUIRED" ) ]]; then
    mapping_dashboard_draw \
      "${MENU_TITLE}" \
      "" \
      "阶段 6/6    完成" \
      "" \
      "${result_row}" \
      "录制时间    $(format_elapsed "$((duration_ns / 1000000000))")" \
      "数据大小    $(format_bytes "${total_raw_bytes}")" \
      "消息总数    ${message_count}" \
      "必要 topic  PASS" \
      "封存检查    PASS" \
      "SHA-256     PASS" \
      "" \
      "会话        ${SESSION_ID}" \
      "数据目录    ${SESSION_DIR}" \
      "" \
      "                              [Q] 返回主菜单"
  else
    failures="${failures:-封存校验失败，详见 stop_manifest.json}"
    mapping_dashboard_render_failure \
      "停止并封存" "${failures}" "已保留，但不可作为正式建图输入"
  fi
}

mapping_dashboard_wait_for_q() {
  [[ "${MAPPING_DASHBOARD_ACTIVE}" == "true" ]] || return 0
  local key=""
  while true; do
    key=""
    if ! IFS= read -r -s -n 1 key; then
      return 0
    fi
    [[ "${key}" =~ ^[qQ]$ ]] && return 0
  done
}

while (($# > 0)); do
  case "$1" in
    --camera)
      (($# >= 2)) || fail "--camera 缺少值"
      CAMERA_MODE="$2"
      shift 2
      ;;
    --capture-mode)
      (($# >= 2)) || fail "--capture-mode 缺少值"
      CAPTURE_MODE="$2"
      shift 2
      ;;
    --label)
      (($# >= 2)) || fail "--label 缺少值"
      LABEL="$2"
      shift 2
      ;;
    --site)
      (($# >= 2)) || fail "--site 缺少值"
      SITE="$2"
      shift 2
      ;;
    --operator)
      (($# >= 2)) || fail "--operator 缺少值"
      OPERATOR_NAME="$2"
      shift 2
      ;;
    --verbose)
      VERBOSE="true"
      shift
      ;;
    --dry-run)
      DRY_RUN="true"
      shift
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    --*)
      fail "未知参数 $1"
      ;;
    *)
      fail "未知位置参数 $1"
      ;;
  esac
done

case "${CAMERA_MODE}" in off|zedx) ;; *) fail "相机选项只能是 off 或 zedx" ;; esac

case "${CAPTURE_MODE}" in
  strict) ;;
  gnss_degraded) MENU_TITLE="AutoRacer RC · GNSS 退化建图采集" ;;
  *) fail "未知采集模式：${CAPTURE_MODE}" ;;
esac

if [[ -n "${LABEL}" ]]; then
  [[ "${LABEL}" =~ ^[A-Za-z0-9][A-Za-z0-9._-]{0,63}$ ]] ||
    fail "标签必须以字母或数字开头，只能包含字母、数字、点、下划线和连字符，最长 64 字符"
fi
validate_text "场地" "${SITE}"
validate_text "操作者" "${OPERATOR_NAME}"
[[ "${ALLOW_DEGRADED_LIDAR}" == "0" || "${ALLOW_DEGRADED_LIDAR}" == "1" ]] ||
  fail "RC_MAPPING_ALLOW_DEGRADED_LIDAR 只能为 0 或 1"
[[ "${CAPTURE_MODE}" != "gnss_degraded" || "${ALLOW_DEGRADED_LIDAR}" == "0" ]] ||
  fail "GNSS 退化建图采集必须满足 LiDAR 质量要求，不能同时使用 LiDAR 降级放行"

if [[ "${CAMERA_MODE}" == "zedx" ]]; then
  [[ -f "${CAMERA_TOOL}" ]] || fail "缺少 ZED 录制组件"
  # SDK is installed in the user's Python site; only the non-ROS camera worker
  # opts in. Keep the formal ROS graph on PYTHONNOUSERSITE=1.
  env -u PYTHONNOUSERSITE python3 -c 'import pyzed.sl' || fail "当前 Python 无法加载 ZED SDK"
fi

for required_file in "${QOS_FILE}" "${PREFLIGHT_TOOL}" "${STOP_SCRIPT}"; do
  [[ -f "${required_file}" ]] || fail "缺少 ${required_file}"
done

# Resolve the same verified ROS underlays as the driving task.
source "${PRODUCT_ROOT}/scripts/ros_env.sh"

for command_name in ros2 python3 setsid timeout sha256sum ip df du ps awk grep tr tail wc cp date readlink tee stat; do
  command -v "${command_name}" >/dev/null 2>&1 || fail "缺少命令 ${command_name}"
done

BRINGUP_PREFIX="$(ros2 pkg prefix autoracer_rc_bringup 2>/dev/null)" ||
  fail "当前 install 中找不到 autoracer_rc_bringup"
DESCRIPTION_PREFIX="$(ros2 pkg prefix autoracer_rc_description 2>/dev/null)" ||
  fail "当前 install 中找不到 autoracer_rc_description"
ros2 pkg prefix lslidar_driver >/dev/null 2>&1 || fail "当前环境找不到 lslidar_driver"
ros2 pkg prefix hipnuc_imu >/dev/null 2>&1 || fail "当前环境找不到 hipnuc_imu"
ros2 pkg prefix nmea_navsat_driver >/dev/null 2>&1 || fail "当前环境找不到 nmea_navsat_driver"
python3 "${PREFLIGHT_TOOL}" --self-test >/dev/null || fail "建图预检工具自测失败"

# A fresh checkout has no recording directory. Probe its filesystem without
# creating anything during a dry run.
disk_root="${MAPPING_ROOT}"
while [[ ! -e "$disk_root" ]]; do
  disk_root="$(dirname -- "$disk_root")"
done
[[ -d "$disk_root" ]] || fail "建图录制路径不是目录"
AVAILABLE_BYTES="$(df --output=avail -B1 -- "$disk_root" | tail -n 1 | tr -d ' ')"
[[ "${AVAILABLE_BYTES}" =~ ^[0-9]+$ ]] || fail "无法读取剩余磁盘空间"
REQUIRED_AVAILABLE_BYTES="${RESERVED_FREE_BYTES}"

if [[ "${DRY_RUN}" == "true" ]]; then
  printf 'DRY RUN：不会启动 ROS 节点、不会打开设备、不会创建录制目录。\n'
  printf '标签：%s\n场地：%s\n操作者：%s\n' \
    "${LABEL:-无}" "${SITE}" "${OPERATOR_NAME}"
  printf '录制时长：不限；磁盘保留线：%s bytes；当前可用：%s bytes\n' \
    "${RESERVED_FREE_BYTES}" "${AVAILABLE_BYTES}"
  [[ -e "${G90_DEVICE}" ]] && printf 'G90 稳定设备路径：存在\n' || printf 'G90 稳定设备路径：缺失\n'
  [[ -e "${G90_COM2_DEVICE}" ]] && printf 'G90 COM2 稳定设备路径：存在\n' || printf 'G90 COM2 稳定设备路径：缺失\n'
  [[ -f "${G90_NTRIP_CONFIG_FILE}" && ! -L "${G90_NTRIP_CONFIG_FILE}" ]] \
    && printf 'G90 私有差分配置：存在\n' \
    || printf 'G90 私有差分配置：缺失或类型错误\n'
  [[ -e "${IMU_DEVICE}" ]] && printf 'IMU 稳定设备路径：存在\n' || printf 'IMU 稳定设备路径：缺失\n'
  lidar_network_status && printf 'LiDAR 网络：就绪\n' ||
    printf 'LiDAR 网络：未就绪（LiDAR 关闭时这是预期结果）\n'
  printf '相机录制：%s；选中时 S/Q 同步管理，原始双目 960×600 15 fps LOSSLESS\n' "${CAMERA_MODE}"
  printf '底盘：不启动、不订阅\n'
  if [[ "${CAPTURE_MODE}" == "gnss_degraded" ]]; then
    printf 'GNSS 录制准入：要求 COM1 原始数据、COM2/CORS 连接和有效诊断；RTCM 新鲜度和解状态仅记录\n'
  else
    printf 'GNSS 录制准入：RTK Fixed（4）或 Float（5），保留真实 quality\n'
  fi
  printf 'LiDAR 降级放行：%s（仅限 rate/maximum_gap，按原值留证）\n' \
    "${ALLOW_DEGRADED_LIDAR}"
  printf '预检等待：不设超时，按 Q 取消；全部在线后固定质量窗口：5 秒\n'
  printf 'DRY RUN：静态命令检查完成。\n'
  START_SUCCEEDED="true"
  exit 0
fi

[[ -t 0 ]] || fail "正式录制必须在交互终端运行，以便用 S 开始、Q 停止"
((AVAILABLE_BYTES >= REQUIRED_AVAILABLE_BYTES)) ||
  fail "磁盘空间不足：必须至少保留 50 GiB"

[[ -e "${G90_DEVICE}" && -r "${G90_DEVICE}" && -w "${G90_DEVICE}" ]] ||
  fail "G90 稳定设备路径不存在或当前用户无读写权限：${G90_DEVICE}"
[[ -e "${G90_COM2_DEVICE}" && -r "${G90_COM2_DEVICE}" && -w "${G90_COM2_DEVICE}" ]] ||
  fail "G90 COM2 稳定设备路径不存在或当前用户无读写权限：${G90_COM2_DEVICE}"
[[ -f "${G90_NTRIP_CONFIG_FILE}" && ! -L "${G90_NTRIP_CONFIG_FILE}" ]] ||
  fail "G90 私有差分配置必须是普通文件：${G90_NTRIP_CONFIG_FILE}"
[[ "$(stat -Lc '%u' "${G90_NTRIP_CONFIG_FILE}")" == "$(id -u)" \
  && "$(stat -Lc '%a' "${G90_NTRIP_CONFIG_FILE}")" == "600" ]] ||
  fail "G90 私有差分配置必须由当前用户持有且权限严格为 0600"
if ! NTRIP_VALIDATION_ERROR="$(
  python3 - "${G90_NTRIP_CONFIG_FILE}" "${G90_COM2_DEVICE}" <<'PY' 2>&1
from pathlib import Path
import sys

from autoracer_rc_adapter.g90_ntrip_relay_node import (
    NtripConfigError,
    load_ntrip_config,
)

try:
    load_ntrip_config(
        Path(sys.argv[1]),
        serial_device=sys.argv[2],
        serial_baud=115200,
    )
except NtripConfigError as error:
    print(error)
    raise SystemExit(1)
PY
)"; then
  fail "G90 私有差分配置无效：${NTRIP_VALIDATION_ERROR}"
fi
[[ -e "${IMU_DEVICE}" && -r "${IMU_DEVICE}" && -w "${IMU_DEVICE}" ]] ||
  fail "IMU 稳定设备路径不存在或当前用户无读写权限：${IMU_DEVICE}"
lidar_network_status || fail "雷达有线网络未就绪，请检查供电、网线和有线连接配置"

if command -v fuser >/dev/null 2>&1; then
  fuser "$(readlink -f "${G90_DEVICE}")" >/dev/null 2>&1 &&
    fail "G90 串口已被其他进程占用；先停止旧 sensing/reader"
  fuser "$(readlink -f "${G90_COM2_DEVICE}")" >/dev/null 2>&1 &&
    fail "G90 COM2 已被其他进程占用；先停止旧差分 relay"
  fuser "$(readlink -f "${IMU_DEVICE}")" >/dev/null 2>&1 &&
    fail "IMU 串口已被其他进程占用；先停止旧 sensing/driver"
fi

mkdir -p "${RUNTIME_ROOT}" "${RECORDINGS_ROOT}"
mkdir "${ACTIVE_ROOT}" 2>/dev/null ||
  fail "已有活动建图会话；请先运行 ${STOP_SCRIPT}，不要启动第二套设备图"

SESSION_ID="$(date +%Y%m%dT%H%M%S%z)"
if [[ -n "${LABEL}" ]]; then
  SESSION_ID+="-${LABEL}"
fi
SESSION_DIR="${RECORDINGS_ROOT}/${SESSION_ID}"
if ! mkdir "${SESSION_DIR}"; then
  rmdir "${ACTIVE_ROOT}" 2>/dev/null || true
  fail "无法创建会话目录 ${SESSION_DIR}"
fi
mkdir -p \
  "${SESSION_DIR}/raw" \
  "${SESSION_DIR}/logs" \
  "${SESSION_DIR}/quality" \
  "${SESSION_DIR}/manifests/config_snapshot"

printf '%s\n' "${SESSION_ID}" >"${ACTIVE_ROOT}/session_id"
printf '%s\n' "${SESSION_DIR}" >"${ACTIVE_ROOT}/session_dir"
printf 'false\n' >"${ACTIVE_ROOT}/recording_started"

cleanup_failed_start() {
  local exit_code=$?
  if [[ "${START_SUCCEEDED}" != "true" && -n "${SESSION_DIR}" && -d "${ACTIVE_ROOT}" ]]; then
    if [[ ! -f "${ACTIVE_ROOT}/failure_reason" ]]; then
      printf 'autoracer_rc_recording.sh exited before recording became active (code %s)\n' "${exit_code}" \
        >"${ACTIVE_ROOT}/failure_reason"
    fi
    "${STOP_SCRIPT}" --automatic >/dev/null 2>&1 || true
  fi
  mapping_dashboard_end
}
trap cleanup_failed_start EXIT
trap 'exit 130' INT TERM

(cd "$PRODUCT_ROOT" && python3 -B -S -m autoracer.source "$SESSION_DIR/manifests")

cp -- "${BRINGUP_PREFIX}/share/autoracer_rc_bringup/launch/sensing.launch.py" \
  "${SESSION_DIR}/manifests/config_snapshot/"
cp -- "${BRINGUP_PREFIX}/share/autoracer_rc_bringup/config/rc/lidar.param.yaml" \
  "${SESSION_DIR}/manifests/config_snapshot/"
cp -- "${BRINGUP_PREFIX}/share/autoracer_rc_bringup/config/rc/imu.param.yaml" \
  "${SESSION_DIR}/manifests/config_snapshot/"
cp -- "${BRINGUP_PREFIX}/share/autoracer_rc_bringup/config/rc/g90.param.yaml" \
  "${SESSION_DIR}/manifests/config_snapshot/"
cp -- "${DESCRIPTION_PREFIX}/share/autoracer_rc_description/config/sensor_extrinsics.yaml" \
  "${SESSION_DIR}/manifests/config_snapshot/"
cp -- "${QOS_FILE}" "${SESSION_DIR}/manifests/config_snapshot/recording_qos.yaml"
if [[ "${CAPTURE_MODE}" == "gnss_degraded" || "${CAMERA_MODE}" == "zedx" ]]; then
  cp -- "${PRODUCT_ROOT}/AutoRacer" "${PRODUCT_ROOT}/scripts/lib/rc/adapter.bash" "${STOP_SCRIPT}" "${BASH_SOURCE[0]}" "${SESSION_DIR}/manifests/config_snapshot/"
fi
if [[ "${CAMERA_MODE}" == "zedx" ]]; then
  cp -- "${CAMERA_TOOL}" "${SESSION_DIR}/manifests/config_snapshot/"
fi
cp -- "${PREFLIGHT_TOOL}" "${SESSION_DIR}/manifests/config_snapshot/preflight_recording.py"
(
  cd "${SESSION_DIR}/manifests/config_snapshot"
  sha256sum ./* >../config_snapshot_sha256.txt
)

cat >"${SESSION_DIR}/manifests/required_topics.tsv" <<'EOF'
/sensing/lidar/raw/pointcloud	sensor_msgs/msg/PointCloud2
/sensing/imu/raw/imu_data	sensor_msgs/msg/Imu
/g90/raw/nmea_sentence	nmea_msgs/msg/Sentence
/tf_static	tf2_msgs/msg/TFMessage
EOF
cat >"${SESSION_DIR}/manifests/optional_topics.tsv" <<'EOF'
/tf	tf2_msgs/msg/TFMessage
/diagnostics	diagnostic_msgs/msg/DiagnosticArray
EOF

export SESSION_ID SESSION_DIR LABEL SITE OPERATOR_NAME
export LOCKED_PILOT_HEAD
export PRODUCT_ROOT FIRMWARE_BASELINE G90_DEVICE G90_COM2_DEVICE IMU_DEVICE
export CAPTURE_MODE CAMERA_MODE
if [[ "${CAPTURE_MODE}" == "gnss_degraded" ]]; then
  export RC_MAPPING_MENU_TITLE="${MENU_TITLE}"
else
  unset RC_MAPPING_MENU_TITLE
fi
export LIDAR_INTERFACE LIDAR_HOST_ADDRESS
export LIDAR_DEVICE_ADDRESS AVAILABLE_BYTES REQUIRED_AVAILABLE_BYTES ALLOW_DEGRADED_LIDAR
python3 - <<'PY'
import json
import os
from pathlib import Path
from datetime import datetime

session = Path(os.environ["SESSION_DIR"])
required = []
optional = []
for destination, values in ((required, "required_topics.tsv"), (optional, "optional_topics.tsv")):
    for line in (session / "manifests" / values).read_text(encoding="utf-8").splitlines():
        topic, message_type = line.split("\t", 1)
        destination.append({"topic": topic, "type": message_type})
payload = {
    "schema_version": 1,
    "kind": "rc_mapping_recording_session",
    "status": "PREPARING",
    "session_id": os.environ["SESSION_ID"],
    "created_at": datetime.now().astimezone().isoformat(timespec="seconds"),
    "label": os.environ["LABEL"],
    "site": os.environ["SITE"],
    "operator": os.environ["OPERATOR_NAME"],
    "clock": {"use_sim_time": False, "source": "ROS wall clock"},
    "capture": {
        "storage": "sqlite3",
        "compression": "none during capture",
        "split_bytes": 4294967296,
        "cache_bytes": 268435456,
        "maximum_duration": None,
        "raw_only": True,
        "degraded_lidar_override_requested": os.environ["ALLOW_DEGRADED_LIDAR"] == "1",
        "degraded_lidar_override_scope": [
            "lidar_rate",
            "lidar_maximum_gap",
        ],
        "required_topics": required,
        "optional_topics": optional,
    },
    "gnss_solution_policy": {
        "name": "RTK_FIXED_OR_FLOAT" if os.environ["CAPTURE_MODE"] == "strict" else "OBSERVE_GNSS_WITHOUT_FIX_GATE",
        "quality_required_for_start": os.environ["CAPTURE_MODE"] == "strict",
        "accepted_gga_qualities": [4, 5],
        "quality_labels_preserved": True,
        "rtk_float_is_not_relabelled_as_fixed": True,
        "scope": "raw mapping recording input only",
    },
    "camera_recording": {"enabled": os.environ["CAMERA_MODE"] == "zedx",
                         "raw_directory": "raw/zed", "time_alignment": "UNVERIFIED",
                         "extrinsic_status": "UNVERIFIED"},
    "devices": {
        "g90": {"path": os.environ["G90_DEVICE"], "baud": 115200, "expected_output": "GGA/GST/THS at 10 Hz; script sends no receiver configuration commands"},
        "g90_corrections": {"path": os.environ["G90_COM2_DEVICE"], "baud": 115200, "transport": "project-owned NTRIP relay; credentials excluded"},
        "imu": {"path": os.environ["IMU_DEVICE"]},
        "lidar": {"interface": os.environ["LIDAR_INTERFACE"], "host_address": os.environ["LIDAR_HOST_ADDRESS"], "device_address": os.environ["LIDAR_DEVICE_ADDRESS"]},
    },
    "product": {
        **json.loads((session / "manifests/product_version.json").read_bytes()),
        "locked_pilot_head": os.environ["LOCKED_PILOT_HEAD"],
        "locked_pilot_is_ancestor": None,
    },
    "firmware_baseline": os.environ["FIRMWARE_BASELINE"],
    "firmware_identity_source": "project declaration, not telemetry readback; no chassis opened",
    "capture_mode": os.environ["CAPTURE_MODE"],
    "mapping_eligibility": "NOT_EVALUATED",
    "continuity_monitor_required": os.environ["CAPTURE_MODE"] == "gnss_degraded",
    "disk_budget": {
        "available_bytes_at_start": int(os.environ["AVAILABLE_BYTES"]),
        "required_available_bytes": int(os.environ["REQUIRED_AVAILABLE_BYTES"]),
        "reserved_free_bytes": 50 * 1024**3,
        "continuous_monitoring": True,
    },
    "safety": {
        "starts_chassis": False,
        "starts_control_chain": False,
        "sends_vehicle_commands": False,
        "g90_credentials_recorded": False,
    },
}
if os.environ["CAPTURE_MODE"] == "strict":
    for key in ("firmware_identity_source", "capture_mode", "mapping_eligibility", "continuity_monitor_required"):
        payload.pop(key)
    payload["gnss_solution_policy"].pop("quality_required_for_start")
target = session / "manifests" / "session_manifest.json"
target.write_text(json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8")
PY

write_process_state() {
  local prefix="$1"
  local process_id="$2"
  local process_group=""
  local start_ticks
  local attempt
  for ((attempt = 0; attempt < 20; attempt += 1)); do
    process_group="$(ps -o pgid= -p "${process_id}" 2>/dev/null | tr -d ' ')"
    [[ "${process_group}" == "${process_id}" ]] && break
    sleep 0.05
  done
  [[ "${process_group}" == "${process_id}" ]] ||
    fail "${prefix} 没有形成独立且可安全停止的 process group"
  start_ticks="$(awk '{print $22}' "/proc/${process_id}/stat")"
  [[ "${process_group}" =~ ^[0-9]+$ && "${start_ticks}" =~ ^[0-9]+$ ]] ||
    fail "无法记录 ${prefix} 进程身份"
  printf '%s\n' "${process_id}" >"${ACTIVE_ROOT}/${prefix}_pid"
  printf '%s\n' "${process_group}" >"${ACTIVE_ROOT}/${prefix}_pgid"
  printf '%s\n' "${start_ticks}" >"${ACTIVE_ROOT}/${prefix}_start_ticks"
}

mapping_dashboard_begin
mapping_dashboard_render_starting

SENSING_COMMAND=(
  ros2 launch autoracer_rc_bringup sensing.launch.py
  launch_static_tf:=true
  launch_lidar:=true
  launch_imu:=true
  launch_g90:=false
  launch_g90_driver:=true
  launch_g90_corrections:=true
  "g90_device:=${G90_DEVICE}"
  "g90_com2_device:=${G90_COM2_DEVICE}"
  "g90_ntrip_config_file:=${G90_NTRIP_CONFIG_FILE}"
  g90_baud:=115200
  "imu_device:=${IMU_DEVICE}"
)
printf '%q ' "${SENSING_COMMAND[@]}" >"${SESSION_DIR}/manifests/sensing_command.txt"
printf '\n' >>"${SESSION_DIR}/manifests/sensing_command.txt"
setsid python3 -c '
import os
import signal
import sys
signal.signal(signal.SIGINT, signal.SIG_DFL)
signal.signal(signal.SIGTERM, signal.SIG_DFL)
os.execvp(sys.argv[1], sys.argv[1:])
' "${SENSING_COMMAND[@]}" \
  >>"${SESSION_DIR}/logs/sensing.log" 2>&1 &
SENSING_PID=$!
write_process_state "sensing" "${SENSING_PID}"
sleep 2
kill -0 "${SENSING_PID}" 2>/dev/null || fail \
  "RC sensing 启动即退出；查看 ${SESSION_DIR}/logs/sensing.log"

PREFLIGHT_COMMAND=(
  python3 "${PREFLIGHT_TOOL}"
  --output "${SESSION_DIR}/quality/preflight.json"
  --watch-pid "${SENSING_PID}"
  --lidar-probe-dir "${SESSION_DIR}/quality/lidar_probe_bag"
  --lidar-probe-log "${SESSION_DIR}/logs/lidar_probe.log"
  --lidar-qos-file "${QOS_FILE}"
)
if [[ "${CAPTURE_MODE}" == "gnss_degraded" ]]; then
  PREFLIGHT_COMMAND+=(--capture-mode gnss_degraded --sensing-log "${SESSION_DIR}/logs/sensing.log")
fi
printf '%q ' "${PREFLIGHT_COMMAND[@]}" >"${SESSION_DIR}/manifests/preflight_command.txt"
printf '\n' >>"${SESSION_DIR}/manifests/preflight_command.txt"
set +e
if [[ "${MAPPING_DASHBOARD_ACTIVE}" == "true" ]]; then
  "${PREFLIGHT_COMMAND[@]}" >"${SESSION_DIR}/logs/preflight.log" 2>&1
  PREFLIGHT_RESULT=$?
else
  if [[ "${CAPTURE_MODE}" == "strict" ]]; then
    printf '正在检查 LiDAR、IMU、RTK Fixed/Float、GST、THS A 和静态 TF。\n'
  else
    printf '采集模式：%s；检查 LiDAR、IMU、G90 数据链路和静态 TF。\n' "${CAPTURE_MODE}"
  fi
  printf '会持续逐项显示设备、差分和定位状态；按 Q 取消。全部在线后立即采样 5 秒，不再额外稳定等待。\n'
  printf '完整预检日志：%s\n' \
    "${SESSION_DIR}/logs/preflight.log"
  "${PREFLIGHT_COMMAND[@]}" 2>&1 | tee "${SESSION_DIR}/logs/preflight.log"
  PREFLIGHT_RESULT=${PIPESTATUS[0]}
fi
set -e
if ((PREFLIGHT_RESULT == 2)); then
  printf 'operator cancelled before mapping preflight reached READY\n' \
    >"${ACTIVE_ROOT}/failure_reason"
  "${STOP_SCRIPT}" --automatic >/dev/null 2>&1 || true
  START_SUCCEEDED="true"
  if [[ "${MAPPING_DASHBOARD_ACTIVE}" != "true" ]]; then
    printf '已取消；正式 rosbag 未开始。\n'
  fi
  exit 0
fi
PREFLIGHT_OVERRIDE_ACCEPTED="false"
if ((PREFLIGHT_RESULT == 3)) && [[ "${ALLOW_DEGRADED_LIDAR}" == "1" ]]; then
  if python3 - \
    "${SESSION_DIR}/quality/preflight.json" \
    "${SESSION_DIR}/quality/preflight_override.json" \
    "${SESSION_ID}" "${SITE}" "${OPERATOR_NAME}" <<'PY'
from datetime import datetime
import hashlib
import json
from pathlib import Path
import sys

preflight_path = Path(sys.argv[1])
override_path = Path(sys.argv[2])
session_id, site, operator = sys.argv[3:]
allowed_failures = {"lidar_rate", "lidar_maximum_gap"}

try:
    preflight_bytes = preflight_path.read_bytes()
    preflight = json.loads(preflight_bytes)
except Exception as error:
    print(f"LiDAR 降级放行拒绝：无法读取预检证据：{error}", file=sys.stderr)
    raise SystemExit(1)

failures = {str(item) for item in preflight.get("failures") or []}
failed_checks = {
    str(check.get("name"))
    for check in preflight.get("checks") or []
    if not bool(check.get("passed"))
}
if (
    preflight.get("status") != "FAIL"
    or not failures
    or failures != failed_checks
    or not failures <= allowed_failures
    or preflight.get("readiness_blockers")
    or preflight.get("details")
    or preflight.get("failure")
):
    print(
        "LiDAR 降级放行拒绝：只允许完整预检中 lidar_rate/"
        "lidar_maximum_gap 单独失败。",
        file=sys.stderr,
    )
    raise SystemExit(1)

checks = {
    str(check.get("name")): check
    for check in preflight.get("checks") or []
}
observed = {
    name: {
        "observed": checks[name].get("observed"),
        "required": checks[name].get("required"),
    }
    for name in sorted(failures)
}
payload = {
    "schema_version": 1,
    "kind": "rc_mapping_degraded_lidar_override",
    "status": "AUTHORIZED_DEGRADED_CAPTURE",
    "scope": "this recording session only",
    "session_id": session_id,
    "site": site,
    "operator": operator,
    "authorized_at": datetime.now().astimezone().isoformat(timespec="seconds"),
    "authorization_source": "RC_MAPPING_ALLOW_DEGRADED_LIDAR=1",
    "reason": (
        "operator-authorized known LiDAR throughput limitation; "
        "preserve actual LiDAR quality evidence"
    ),
    "original_preflight_status": "FAIL",
    "allowed_failures": sorted(allowed_failures),
    "accepted_failures": sorted(failures),
    "observed": observed,
    "preflight_sha256": hashlib.sha256(preflight_bytes).hexdigest(),
    "operator_start_confirmation_required": True,
}
temporary = override_path.with_name(f".{override_path.name}.tmp")
temporary.write_text(
    json.dumps(payload, indent=2, sort_keys=True) + "\n",
    encoding="utf-8",
)
temporary.replace(override_path)
PY
  then
    PREFLIGHT_OVERRIDE_ACCEPTED="true"
    if [[ "${MAPPING_DASHBOARD_ACTIVE}" == "true" ]]; then
      printf '警告：本会话仅放行已留证的 LiDAR 频率/最大间隔失败；其余预检均已通过。\n' \
        >>"${SESSION_DIR}/logs/preflight.log"
    else
      printf '警告：本会话仅放行已留证的 LiDAR 频率/最大间隔失败；其余预检均已通过。\n'
    fi
  fi
fi
if ((PREFLIGHT_RESULT != 0)) && [[ "${PREFLIGHT_OVERRIDE_ACCEPTED}" != "true" ]]; then
  printf 'preflight failed with code %s\n' "${PREFLIGHT_RESULT}" >"${ACTIVE_ROOT}/failure_reason"
  PREFLIGHT_FAILURE_DETAIL="$(python3 - "${SESSION_DIR}/quality/preflight.json" <<'PY' 2>&1 || true
import json
from pathlib import Path
import sys

path = Path(sys.argv[1])
if path.is_file():
    payload = json.loads(path.read_text(encoding="utf-8"))
    blockers = payload.get("readiness_blockers") or []
    failures = payload.get("failures") or []
    if blockers:
        print("未就绪原因：" + "；".join(str(item) for item in blockers), file=sys.stderr)
    if failures:
        print("质量失败：" + "；".join(str(item) for item in failures), file=sys.stderr)
    if payload.get("details"):
        print("未就绪原因：" + str(payload["details"]), file=sys.stderr)
PY
)"
  PREFLIGHT_FAILURE_DETAIL="${PREFLIGHT_FAILURE_DETAIL//$'\n'/；}"
  PREFLIGHT_FAILURE_DETAIL="${PREFLIGHT_FAILURE_DETAIL:-建图级预检未通过}"
  if [[ "${MAPPING_DASHBOARD_ACTIVE}" == "true" ]]; then
    mapping_dashboard_render_failure \
      "设备预检 / 质量窗口" "${PREFLIGHT_FAILURE_DETAIL}" "未开始"
    mapping_dashboard_wait_for_q
  else
    printf '%s\n' "${PREFLIGHT_FAILURE_DETAIL}" >&2
    printf '错误：建图级预检失败，正式 rosbag 没有开始。\n' >&2
    printf '证据：%s\n' "${SESSION_DIR}" >&2
    while true; do
      if ! IFS= read -r -s -n 1 -p '按 Q 确认结论并清理返回：' FAILURE_CHOICE; then
        printf '\n' >&2
        fail "无法读取失败确认"
      fi
      printf '\n'
      case "${FAILURE_CHOICE}" in
        q|Q) break ;;
        *) printf '请输入 Q。\n' ;;
      esac
    done
  fi
  "${STOP_SCRIPT}" --automatic >/dev/null 2>&1 || true
  START_SUCCEEDED="true"
  exit 1
fi

if ! PREFLIGHT_GNSS_SUMMARY="$(python3 - "${SESSION_DIR}/quality/preflight.json" <<'PY'
import json
from pathlib import Path
import sys

payload = json.loads(Path(sys.argv[1]).read_text(encoding="utf-8"))
checks = {str(item.get("name")): item for item in payload.get("checks") or []}
qualities = checks.get("gga_solution_quality", {}).get("observed") or []
labels = {4: "RTK Fixed", 5: "RTK Float"}
print(" / ".join(labels.get(int(value), f"quality={value}") for value in qualities))
PY
)"; then
  fail "无法读取预检 GNSS 解算摘要；证据：${SESSION_DIR}/quality/preflight.json"
fi
PREFLIGHT_GNSS_SUMMARY="${PREFLIGHT_GNSS_SUMMARY:-RTK Fixed/Float，保留真实 quality}"

if [[ "${CAPTURE_MODE}" == "gnss_degraded" ]]; then
MONITOR_FILE="${SESSION_DIR}/quality/continuity.json"
setsid python3 -c '
import os, signal, sys
signal.signal(signal.SIGINT, signal.SIG_DFL)
os.execvp(sys.argv[1], sys.argv[1:])
' python3 "${PREFLIGHT_TOOL}" --monitor --capture-mode "${CAPTURE_MODE}" \
  --output "${MONITOR_FILE}" --watch-pid "${SENSING_PID}" \
  --sensing-log "${SESSION_DIR}/logs/sensing.log" \
  </dev/null >"${SESSION_DIR}/logs/continuity.log" 2>&1 &
MONITOR_PID=$!
write_process_state "monitor" "${MONITOR_PID}"
fi

update_capture_monitor() {
  [[ "${CAPTURE_MODE}" == "gnss_degraded" ]] || return 0
  local fields
  if ! kill -0 "${MONITOR_PID}" 2>/dev/null; then
    MONITOR_STATUS="FAULT"; MONITOR_DETAIL="数据监测进程已退出"; return
  fi
  if grep -Eqi 'FATAL|process has died|process has finished|terminate called|Traceback|segmentation fault' "${SESSION_DIR}/logs/sensing.log"; then
    MONITOR_STATUS="FAULT"; MONITOR_DETAIL="传感器驱动退出或报错，详见 sensing.log"; return
  fi
  fields="$(python3 - "${MONITOR_FILE}" <<'PY'
import json, sys, time
from pathlib import Path
p = Path(sys.argv[1])
try:
    d = json.loads(p.read_text()) if p.exists() else {}
    status = d.get("status", "ACQUIRING")
    detail = "；".join(d.get("faults") or d.get("waiting") or [])
    if d and time.monotonic() - d["updated_monotonic"] > 3.0:
        status, detail = "FAULT", "数据监测心跳已中断"
    quality = d.get("gga_quality", "unknown")
    ths = d.get("ths_mode", "unknown")
    rtcm = {"true": "新鲜", "false": "无新鲜数据"}.get(d.get("rtcm_fresh"), "未知")
    gnss = f"quality={quality} THS={ths} RTCM={rtcm} " + ("当前观测有效" if d.get("gnss_observation_usable") else "当前观测不可用，原样留证")
    print("\t".join((status, str(d.get("start_ready", False)).lower(), detail or "数据链路正常", gnss)))
except (ValueError, KeyError, OSError):
    print("FAULT\tfalse\t监测证据无法读取\tunknown")
PY
)" || fields=$'FAULT\tfalse\t监测证据读取失败\tunknown'
  IFS=$'\t' read -r MONITOR_STATUS MONITOR_READY MONITOR_DETAIL MONITOR_GNSS <<<"${fields}"
  if [[ "${MAPPING_DASHBOARD_ACTIVE}" != "true" && "${LAST_MONITOR_LINE}" != "${fields}" ]]; then
    printf '[数据监测 %s] %s；%s\n' "${MONITOR_STATUS}" "${MONITOR_DETAIL}" "${MONITOR_GNSS}"
    LAST_MONITOR_LINE="${fields}"
  fi
}

capture_fault() {
  printf '%s\n' "${MONITOR_DETAIL}" >"${ACTIVE_ROOT}/failure_reason"
  if [[ "${MAPPING_DASHBOARD_ACTIVE}" == "true" ]]; then
    mapping_dashboard_render_failure "持续数据监测" "${MONITOR_DETAIL}" "保留已有数据；请先人工停车"
  else
    printf '\n[FAULT] %s\n请先人工停车。日志：%s\n按 Q 确认后停止并封存。\n' "${MONITOR_DETAIL}" "${SESSION_DIR}/logs"
  fi
  local key available read_result
  while true; do
    if IFS= read -r -s -n 1 -t 2 key; then
      [[ "${key}" =~ ^[qQ]$ ]] && break
    else
      read_result=$?
      ((read_result > 128)) || break
    fi
    # Waiting for acknowledgment must not disable the disk reserve guard.
    available="$(df --output=avail -B1 "${MAPPING_ROOT}" 2>/dev/null | tail -n 1 | tr -d ' ')" || available=""
    if [[ ! "${available}" =~ ^[0-9]+$ ]] || ((available <= RESERVED_FREE_BYTES)); then
      date --iso-8601=seconds >"${SESSION_DIR}/logs/disk_reserve_stop_requested.txt"
      break
    fi
  done
  exit 1  # EXIT trap seals data and stops only this entry's owned groups.
}

camera_health() {
  [[ "${CAMERA_MODE:-off}" == "zedx" ]] || return 0
  local fields
  if ! kill -0 "${CAMERA_PID}" 2>/dev/null; then
    MONITOR_DETAIL="ZED 采集进程退出；查看 logs/zed.log"
    capture_fault
  fi
  if ! fields="$(python3 "${CAMERA_TOOL}" health --session "${SESSION_DIR}")"; then
    MONITOR_DETAIL="${fields}；查看 logs/zed.log"
    capture_fault
  fi
  IFS=$'\t' read -r CAMERA_STATE CAMERA_DETAIL <<<"${fields}"
}

if [[ "${CAMERA_MODE:-off}" == "zedx" ]]; then
  printf '正在准备 ZED X；请勿同时启动旧独立录像。按 Q 可取消。\n'
  # No systemd service or auto-restart: this task owns the camera process group.
  setsid env -u PYTHONNOUSERSITE python3 "${CAMERA_TOOL}" worker --session "${SESSION_DIR}" \
    </dev/null >"${SESSION_DIR}/logs/zed.log" 2>&1 &
  CAMERA_PID=$!
  write_process_state "camera" "${CAMERA_PID}"
  while true; do
    if [[ -f "${SESSION_DIR}/quality/zed_status.json" ]]; then
      camera_health
      [[ "${CAMERA_STATE}" == "READY" ]] && break
    elif ! kill -0 "${CAMERA_PID}" 2>/dev/null; then
      MONITOR_DETAIL="ZED 启动失败；查看 logs/zed.log"; capture_fault
    fi
    if IFS= read -r -s -n 1 -t 1 CAMERA_KEY; then
      if [[ "${CAMERA_KEY}" =~ ^[qQ]$ ]]; then exit 0; fi
    else
      CAMERA_READ_RESULT=$?
      ((CAMERA_READ_RESULT > 128)) || fail "操作终端已关闭"
    fi
  done
fi

if [[ "${MAPPING_DASHBOARD_ACTIVE}" == "true" ]]; then
  mapping_dashboard_render_ready
elif [[ "${PREFLIGHT_OVERRIDE_ACCEPTED}" == "true" ]]; then
  printf '\n[READY] 建图输入已就绪；LiDAR 降级项已按本会话授权留证，尚未开始录制。\n'
else
  printf '\n[READY] 建图输入和固定质量窗口检查通过，尚未开始录制。\n'
fi
if [[ "${CAPTURE_MODE}" == "gnss_degraded" && "${MAPPING_DASHBOARD_ACTIVE}" != "true" ]]; then
  printf '持续检查数据链路；[S] 开始录制  [Q] 取消\n'
fi
while true; do
  if [[ "${CAPTURE_MODE}" == "strict" && "${CAMERA_MODE:-off}" == "off" ]]; then
    if [[ "${MAPPING_DASHBOARD_ACTIVE}" == "true" ]]; then
      if ! IFS= read -r -s -n 1 READY_CHOICE; then
        fail "无法读取开始确认"
      fi
    elif ! IFS= read -r -s -n 1 -p '[S] 开始录制  [Q] 取消：' READY_CHOICE; then
      printf '\n' >&2
      fail "无法读取开始确认"
    fi
  else
    camera_health
    update_capture_monitor
    [[ "${MONITOR_STATUS}" != "FAULT" ]] || capture_fault
    mapping_dashboard_render_ready
    READY_CHOICE=""
    if IFS= read -r -s -n 1 -t 1 READY_CHOICE; then
      :
    else
      READ_RESULT=$?
      if ((READ_RESULT > 128)); then continue; fi
      fail "操作终端已关闭，取消录制"
    fi
  fi
  [[ "${MAPPING_DASHBOARD_ACTIVE}" == "true" ]] || printf '\n'
  case "${READY_CHOICE}" in
    s|S)
      if [[ "${CAMERA_MODE:-off}" == "zedx" ]]; then
        camera_health
        [[ "${CAMERA_STATE}" == "READY" ]] || continue
      fi
      if [[ "${CAPTURE_MODE}" == "gnss_degraded" && "${MONITOR_READY}" != "true" ]]; then
        printf '尚未满足开始条件：%s；%s\n' "${MONITOR_DETAIL}" "${MONITOR_GNSS}"
        continue
      fi
      break
      ;;
    q|Q)
      printf 'operator cancelled after READY and before rosbag start\n' \
        >"${ACTIVE_ROOT}/failure_reason"
      "${STOP_SCRIPT}" --automatic >/dev/null 2>&1 || true
      START_SUCCEEDED="true"
      if [[ "${MAPPING_DASHBOARD_ACTIVE}" != "true" ]]; then
        printf '已取消；正式 rosbag 未开始。\n'
      fi
      exit 0
      ;;
    *)
      if [[ "${MAPPING_DASHBOARD_ACTIVE}" == "true" ]]; then
        mapping_dashboard_render_ready
      else
        printf '请输入 S 或 Q。\n'
      fi
      ;;
  esac
done

BAG_DIR="${SESSION_DIR}/raw/rosbag2"
TOPICS=(
  "/sensing/lidar/raw/pointcloud"
  "/sensing/imu/raw/imu_data"
  "/g90/raw/nmea_sentence"
  "/tf_static"
  "/tf"
  "/diagnostics"
)
if [[ "${CAMERA_MODE:-off}" == "zedx" ]]; then
  touch "${SESSION_DIR}/quality/zed_start"
fi
RECORDER_COMMAND=(
  ros2 bag record
  --storage sqlite3
  --output "${BAG_DIR}"
  --max-bag-size "${SPLIT_BYTES}"
  --max-cache-size "${CACHE_BYTES}"
  --compression-mode none
  --qos-profile-overrides-path "${QOS_FILE}"
  "${TOPICS[@]}"
)
printf '%q ' "${RECORDER_COMMAND[@]}" >"${SESSION_DIR}/manifests/record_command.txt"
printf '\n' >>"${SESSION_DIR}/manifests/record_command.txt"
printf 'true\n' >"${ACTIVE_ROOT}/recording_started"
date --iso-8601=seconds >"${SESSION_DIR}/manifests/recording_started_at.txt"
DISK_STOP_MARKER="${SESSION_DIR}/logs/disk_reserve_stop_requested.txt"
RECORDER_UNEXPECTED_MARKER="${SESSION_DIR}/logs/recorder_unexpected_exit.txt"
setsid python3 -c '
import os
import signal
import sys
signal.signal(signal.SIGINT, signal.SIG_DFL)
signal.signal(signal.SIGTERM, signal.SIG_DFL)
os.execvp(sys.argv[1], sys.argv[1:])
' "${RECORDER_COMMAND[@]}" \
  >>"${SESSION_DIR}/logs/recorder.log" 2>&1 &
RECORDER_PID=$!
write_process_state "recorder" "${RECORDER_PID}"
sleep 3
kill -0 "${RECORDER_PID}" 2>/dev/null || fail \
  "rosbag recorder 启动即退出；查看 ${SESSION_DIR}/logs/recorder.log"

recorder_identity_matches() {
  [[ -r "/proc/${RECORDER_PID}/stat" ]] || return 1
  local expected_ticks
  local expected_pgid
  local current_ticks
  local current_pgid
  IFS= read -r expected_ticks <"${ACTIVE_ROOT}/recorder_start_ticks"
  IFS= read -r expected_pgid <"${ACTIVE_ROOT}/recorder_pgid"
  current_ticks="$(awk '{print $22}' "/proc/${RECORDER_PID}/stat" 2>/dev/null || true)"
  current_pgid="$(ps -o pgid= -p "${RECORDER_PID}" 2>/dev/null | tr -d ' ')"
  [[ "${current_ticks}" == "${expected_ticks}" && "${current_pgid}" == "${expected_pgid}" ]]
}

finalize_recording() {
  local reason="$1"
  local automatic="$2"
  local stop_result
  mapping_dashboard_render_stopping "${reason}"
  set +e
  if [[ "${MAPPING_DASHBOARD_ACTIVE}" == "true" ]]; then
    if [[ "${automatic}" == "true" ]]; then
      "${STOP_SCRIPT}" --automatic >"${SESSION_DIR}/logs/stop_console.log" 2>&1
    else
      "${STOP_SCRIPT}" >"${SESSION_DIR}/logs/stop_console.log" 2>&1
    fi
  elif [[ "${automatic}" == "true" ]]; then
    "${STOP_SCRIPT}" --automatic
  else
    "${STOP_SCRIPT}"
  fi
  stop_result=$?
  set -e
  START_SUCCEEDED="true"
  if [[ "${MAPPING_DASHBOARD_ACTIVE}" == "true" ]]; then
    mapping_dashboard_render_result "${stop_result}"
    mapping_dashboard_wait_for_q
  fi
  return "${stop_result}"
}

RECORDING_STARTED_EPOCH="$(date +%s)"
CURRENT_AVAILABLE_BYTES="${AVAILABLE_BYTES}"
if [[ "${MAPPING_DASHBOARD_ACTIVE}" == "true" ]]; then
  mapping_dashboard_render_recording
else
  printf '\n[RECORDING] 正式原始 rosbag 已开始。\n'
  printf '会话：%s\n' "${SESSION_ID}"
  printf '目录：%s\n' "${SESSION_DIR}"
  printf '录制时长不限；按 Q 正常停止并封存。磁盘可用空间达到 50 GiB 保留线时会自动安全停止。\n'
fi

while recorder_identity_matches; do
  if [[ "${CAMERA_MODE:-off}" == "zedx" ]]; then camera_health; fi
  if [[ "${CAPTURE_MODE}" == "gnss_degraded" ]]; then
    update_capture_monitor
    [[ "${MONITOR_STATUS}" != "FAULT" ]] || capture_fault
  fi
  if IFS= read -r -s -n 1 -t 2 RECORDING_CHOICE; then
    if [[ "${RECORDING_CHOICE}" =~ ^[qQ]$ ]]; then
      if [[ "${MAPPING_DASHBOARD_ACTIVE}" != "true" ]]; then
        printf '\n正在停止、落盘、校验并计算 SHA-256...\n'
      fi
      if finalize_recording "操作员按 Q" false; then
        STOP_RESULT=0
      else
        STOP_RESULT=$?
      fi
      exit "${STOP_RESULT}"
    fi
  fi

  CURRENT_AVAILABLE_BYTES="$(
    df --output=avail -B1 "${MAPPING_ROOT}" 2>/dev/null | tail -n 1 | tr -d ' '
  )"
  if [[ ! "${CURRENT_AVAILABLE_BYTES}" =~ ^[0-9]+$ ]]; then
    printf 'disk monitor could not read available bytes\n' >"${ACTIVE_ROOT}/failure_reason"
    date --iso-8601=seconds >"${DISK_STOP_MARKER}"
    if [[ "${MAPPING_DASHBOARD_ACTIVE}" != "true" ]]; then
      printf '\n[WARN] 无法继续监控磁盘，正在安全停止并封存。\n' >&2
    fi
    if finalize_recording "磁盘状态读取失败" true; then
      STOP_RESULT=0
    else
      STOP_RESULT=$?
    fi
    exit "${STOP_RESULT}"
  fi
  if (( CURRENT_AVAILABLE_BYTES <= RESERVED_FREE_BYTES )); then
    printf '%s\n' "${CURRENT_AVAILABLE_BYTES}" >"${DISK_STOP_MARKER}"
    if [[ "${MAPPING_DASHBOARD_ACTIVE}" != "true" ]]; then
      printf '\n[WARN] 磁盘达到 50 GiB 保留线，正在自动安全停止并封存。\n' >&2
    fi
    if finalize_recording "磁盘达到 50 GiB 保留线" true; then
      STOP_RESULT=0
    else
      STOP_RESULT=$?
    fi
    exit "${STOP_RESULT}"
  fi
  mapping_dashboard_render_recording
done

date --iso-8601=seconds >"${RECORDER_UNEXPECTED_MARKER}"
printf 'recorder exited before an operator or disk-guard stop request\n' \
  >"${ACTIVE_ROOT}/failure_reason"
if [[ "${CAPTURE_MODE}" == "strict" ]]; then
  if [[ "${MAPPING_DASHBOARD_ACTIVE}" != "true" ]]; then
    printf '\n[FAIL] rosbag recorder 意外退出，正在保留并校验现有数据。\n' >&2
  fi
  if finalize_recording "rosbag recorder 意外退出" true; then
    STOP_RESULT=0
  else
    STOP_RESULT=$?
  fi
  if ((STOP_RESULT == 0)); then
    STOP_RESULT=1
  fi
  exit "${STOP_RESULT}"
else
  MONITOR_DETAIL="rosbag recorder 意外退出；保留现有数据"
  capture_fault
fi
