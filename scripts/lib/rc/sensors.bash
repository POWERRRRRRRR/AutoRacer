wait_for_topic() {
  local topic="$1"
  local attempts=$((TOPIC_WAIT_SEC * 2))
  local topic_type=""
  local attempt
  for ((attempt = 1; attempt <= attempts; attempt++)); do
    topic_type="$(ros2 topic type "${topic}" 2>/dev/null || true)"
    if [[ -n "${topic_type}" ]]; then
      verbose_ok "${topic} (${topic_type})"
      return 0
    fi
    sleep 0.5
  done
  fail "${TOPIC_WAIT_SEC}s 内未发现 ${topic}"
  return 1
}

observe_rate() {
  local topic="$1"
  local rate
  LAST_RATE=""
  rate="$(
    timeout "${RATE_WAIT_SEC}s" \
      env PYTHONUNBUFFERED=1 \
      ros2 topic hz --window 200 --wall-time "${topic}" 2>&1 |
      awk '/average rate:/ {print; exit}' || true
  )"
  if [[ -z "${rate}" ]]; then
    fail "${topic} 在最大等待 ${RATE_WAIT_SEC}s 内没有真实消息频率"
    return 1
  fi
  LAST_RATE="${rate##* }"
  verbose_ok "${topic}: ${rate}"
}

observe_field() {
  local topic="$1"
  local field="$2"
  local output
  local topic_type
  LAST_FIELD_OUTPUT=""
  topic_type="$(ros2 topic type "${topic}" 2>/dev/null || true)"
  if [[ -z "${topic_type}" ]]; then
    fail "${topic}.${field} 没有可用消息类型"
    return 1
  fi
  output="$(
    timeout "${SAMPLE_TIMEOUT_SEC}s" \
      ros2 topic echo --no-daemon "${topic}" "${topic_type}" \
        --once --field "${field}" 2>&1 || true
  )"
  if [[ -z "${output}" ]] || grep -Eq \
    'Could not determine|Unknown topic|Traceback|usage:' <<<"${output}"
  then
    fail "${topic}.${field} 在 ${SAMPLE_TIMEOUT_SEC}s 内没有真实样本"
    return 1
  fi
  LAST_FIELD_OUTPUT="${output}"
  if is_verbose; then
    printf '%s\n' "----- ${topic}.${field} -----"
    sed -n '1,24p' <<<"${output}"
  fi
}

observe_positive_field() {
  local topic="$1"
  local field="$2"
  local output
  local value
  LAST_VALUE=""
  output="$(
    timeout "${SAMPLE_TIMEOUT_SEC}s" \
      ros2 topic echo --no-daemon "${topic}" --once --field "${field}" 2>&1 || true
  )"
  value="$(awk '/^[[:space:]]*[0-9]+([.][0-9]+)?[[:space:]]*$/ {print $1; exit}' <<<"${output}")"
  if [[ -z "${value}" ]] || ! awk -v value="${value}" 'BEGIN {exit !(value > 0)}'; then
    fail "${topic}.${field} 没有观测到大于零的真实样本"
    return 1
  fi
  LAST_VALUE="${value}"
  verbose_ok "${topic}.${field}=${value}"
}

capture_topic_sample() {
  local topic="$1"
  local capture="$2"
  local omit_arrays="${3:-false}"
  local topic_type
  local error_capture="${capture}.stderr"
  local -a command
  LAST_SAMPLE_FILE=""

  ensure_session_root
  topic_type="$(ros2 topic type "${topic}" 2>/dev/null || true)"
  if [[ -z "${topic_type}" ]]; then
    fail "${topic} 没有可用消息类型"
    return 1
  fi
  command=(
    ros2 topic echo --no-daemon "${topic}" "${topic_type}" --once
  )
  if [[ "${omit_arrays}" == "true" ]]; then
    command+=(--no-arr)
  fi
  if ! timeout "${TOPIC_WAIT_SEC}s" "${command[@]}" \
    >"${capture}" 2>"${error_capture}"
  then
    fail "${topic} 在 ${TOPIC_WAIT_SEC}s 内没有收到完整真实样本；详情：${error_capture}"
    return 1
  fi
  if [[ ! -s "${capture}" ]] || grep -Eq \
    'Could not determine|Unknown topic|Traceback|usage:' \
    "${capture}" "${error_capture}"
  then
    fail "${topic} 没有生成可解析的真实样本；详情：${error_capture}"
    return 1
  fi
  LAST_SAMPLE_FILE="${capture}"
  if is_verbose; then
    printf '%s\n' "----- ${topic} coherent sample -----"
    sed -n '1,40p' "${capture}"
  fi
}

validate_lidar_snapshot() {
  local capture="$1"
  local parsed
  if ! parsed="$(python3 - "${capture}" <<'PY'
from pathlib import Path
import sys

import yaml

documents = yaml.safe_load_all(Path(sys.argv[1]).read_text(encoding="utf-8"))
message = next((item for item in documents if isinstance(item, dict)), None)
if message is None:
    raise SystemExit(1)
header = message.get("header")
stamp = header.get("stamp") if isinstance(header, dict) else None
if not isinstance(stamp, dict):
    raise SystemExit(1)
try:
    sec = int(stamp["sec"])
    nanosec = int(stamp["nanosec"])
    height = int(message["height"])
    width = int(message["width"])
    point_step = int(message["point_step"])
    row_step = int(message["row_step"])
except (KeyError, TypeError, ValueError):
    raise SystemExit(1)
frame_id = header.get("frame_id")
if (
    frame_id != "lidar_top"
    or sec < 0
    or nanosec < 0
    or (sec == 0 and nanosec == 0)
    or height <= 0
    or width <= 0
    or point_step <= 0
    or row_step < width * point_step
):
    raise SystemExit(1)
print(f"{frame_id}\t{width}\t{height}\t{point_step}\t{row_step}")
PY
  )"; then
    fail "正式 LiDAR 点云样本结构无效；采样输出：${capture}"
    return 1
  fi
  printf '%s\n' "${parsed}"
}

validate_imu_snapshot() {
  local capture="$1"
  local parsed
  if ! parsed="$(python3 - "${capture}" <<'PY'
from pathlib import Path
import math
import sys

import yaml

documents = yaml.safe_load_all(Path(sys.argv[1]).read_text(encoding="utf-8"))
message = next((item for item in documents if isinstance(item, dict)), None)
if message is None:
    raise SystemExit(1)
header = message.get("header")
stamp = header.get("stamp") if isinstance(header, dict) else None
if not isinstance(stamp, dict):
    raise SystemExit(1)
try:
    sec = int(stamp["sec"])
    nanosec = int(stamp["nanosec"])
except (KeyError, TypeError, ValueError):
    raise SystemExit(1)
if header.get("frame_id") != "imu_link" or (sec == 0 and nanosec == 0):
    raise SystemExit(1)
for field in ("angular_velocity", "linear_acceleration"):
    vector = message.get(field)
    if not isinstance(vector, dict):
        raise SystemExit(1)
    try:
        values = [float(vector[axis]) for axis in ("x", "y", "z")]
    except (KeyError, TypeError, ValueError):
        raise SystemExit(1)
    if not all(math.isfinite(value) for value in values):
        raise SystemExit(1)
covariance = message.get("angular_velocity_covariance")
if (
    not isinstance(covariance, list)
    or len(covariance) != 9
    or not all(math.isfinite(float(value)) for value in covariance)
):
    raise SystemExit(1)
print(
    f"{header['frame_id']}\t"
    f"{message['angular_velocity']['x']}\t"
    f"{message['linear_acceleration']['x']}"
)
PY
  )"; then
    fail "正式 IMU 样本结构无效；采样输出：${capture}"
    return 1
  fi
  printf '%s\n' "${parsed}"
}

read_g90_correction_snapshot() {
  local wait_sec="${1:-${TOPIC_WAIT_SEC}}"
  G90_CORRECTION_SEEN=0
  G90_CORRECTION_READY=0
  G90_CORRECTION_HARD_FAILURE=0
  G90_CORRECTION_LEVEL="unknown"
  G90_CORRECTION_MESSAGE="未观测"
  G90_CORRECTION_WORKER_ALIVE="unknown"
  G90_CORRECTION_SERIAL_OPEN="unknown"
  G90_CORRECTION_CASTER_CONNECTED="unknown"
  G90_CORRECTION_RTCM_FRESH="unknown"
  G90_CORRECTION_CREDENTIAL_EXPIRED="unknown"
  G90_CORRECTION_LAST_ERROR="unknown"

  ensure_session_root
  local capture="${SESSION_ROOT}/${TASK_INDEX}-g90-correction-diagnostic.yaml"
  if ! timeout "${wait_sec}s" \
    ros2 topic echo --no-daemon "/diagnostics" diagnostic_msgs/msg/DiagnosticArray \
      --filter "any(item.hardware_id == 'G90-COM2' for item in m.status)" \
      --once >"${capture}" 2>/dev/null
  then
    return 1
  fi

  local parsed
  if ! parsed="$(python3 - "${capture}" <<'PY'
from pathlib import Path
import sys

import yaml

documents = yaml.safe_load_all(Path(sys.argv[1]).read_text(encoding="utf-8"))
target = None
for document in documents:
    if not isinstance(document, dict):
        continue
    for status in document.get("status") or []:
        if status.get("hardware_id") == "G90-COM2":
            target = status
if target is None:
    raise SystemExit(1)
values = {
    str(item.get("key")): str(item.get("value"))
    for item in target.get("values") or []
}
level = target.get("level", "unknown")
if isinstance(level, str) and len(level) == 1:
    level = ord(level)
fields = (
    str(level),
    str(target.get("message", "unknown")),
    values.get("worker_alive", "unknown"),
    values.get("serial_open", "unknown"),
    values.get("caster_connected", "unknown"),
    values.get("rtcm_fresh", "unknown"),
    values.get("credential_expired", "unknown"),
    values.get("last_error", "unknown"),
)
print("\t".join(value.replace("\t", " ").replace("\n", " ") for value in fields))
PY
  )"; then
    return 1
  fi

  IFS=$'\t' read -r \
    G90_CORRECTION_LEVEL G90_CORRECTION_MESSAGE \
    G90_CORRECTION_WORKER_ALIVE G90_CORRECTION_SERIAL_OPEN \
    G90_CORRECTION_CASTER_CONNECTED G90_CORRECTION_RTCM_FRESH \
    G90_CORRECTION_CREDENTIAL_EXPIRED G90_CORRECTION_LAST_ERROR <<<"${parsed}"
  G90_CORRECTION_SEEN=1
  if [[ "${G90_CORRECTION_WORKER_ALIVE}" == "true" \
    && "${G90_CORRECTION_SERIAL_OPEN}" == "true" \
    && "${G90_CORRECTION_CASTER_CONNECTED}" == "true" \
    && "${G90_CORRECTION_RTCM_FRESH}" == "true" \
    && "${G90_CORRECTION_CREDENTIAL_EXPIRED}" == "false" ]]
  then
    G90_CORRECTION_READY=1
  fi
}

g90_correction_physical_failed() {
  (( G90_CORRECTION_SEEN == 1 )) || return 1
  if [[ "${G90_CORRECTION_CREDENTIAL_EXPIRED}" == "true" \
    || "${G90_CORRECTION_WORKER_ALIVE}" != "true" \
    || "${G90_CORRECTION_SERIAL_OPEN}" != "true" ]]
  then
    return 0
  fi
  return 1
}

g90_correction_runtime_hard_failed() {
  (( G90_CORRECTION_SEEN == 1 && G90_CORRECTION_HARD_FAILURE == 1 ))
}

observe_g90_corrections() {
  local require_fresh="${1:-false}"
  if ! read_g90_correction_snapshot; then
    fail "没有收到项目内 G90 差分节点的 diagnostics"
    return 1
  fi
  if g90_correction_physical_failed; then
    fail "G90 差分物理链路失败：${G90_CORRECTION_MESSAGE}（${G90_CORRECTION_LAST_ERROR}）"
    return 1
  fi
  if (( G90_CORRECTION_READY == 1 )); then
    ok "G90 差分：COM2、CORS 和新鲜 RTCM 正常"
    return 0
  fi
  if [[ "${require_fresh}" == "true" ]]; then
    fail "G90 差分尚未就绪：${G90_CORRECTION_MESSAGE}"
    return 1
  fi
  warn "G90 差分物理串口正常；${G90_CORRECTION_MESSAGE}。室内检查允许继续。"
  return 0
}

launch_sensing() {
  local label="$1"
  local launch_lidar="$2"
  local launch_imu="$3"
  local launch_g90="$4"
  local launch_g90_corrections="${5:-false}"
  start_launch \
    "${label}" \
    ros2 launch autoracer_rc_bringup sensing.launch.py \
    launch_static_tf:=true \
    launch_lidar:="${launch_lidar}" \
    launch_imu:="${launch_imu}" \
    launch_g90:="${launch_g90}" \
    launch_g90_driver:="${launch_g90}" \
    launch_g90_corrections:="${launch_g90_corrections}" \
    imu_device:="${IMU_DEVICE}" \
    g90_device:="${G90_DEVICE}" \
    g90_com2_device:="${G90_COM2_DEVICE}" \
    g90_ntrip_config_file:="${G90_NTRIP_CONFIG_FILE}" \
    g90_param_file:="${G90_PARAM_FILE}"
}

finish_test() {
  local result="$1"
  stop_active || result=1
  if (( result != 0 )); then
    fail "真实设备检查失败；启动日志：${ACTIVE_LOG}"
    return "${result}"
  fi
  return 0
}

test_lidar() {
  local result=0
  local frame_id="unknown"
  local width="unknown"
  local height="unknown"
  local point_step="unknown"
  local row_step="unknown"
  local parsed=""
  info "正在检查 LiDAR 数据..."
  ensure_environment || return 1
  report_lidar_network || return 1
  if ! launch_sensing "LiDAR-test" true false false; then
    return 1
  fi
  if is_dry_run; then
    return 0
  fi

  wait_for_topic /sensing/lidar/raw/pointcloud || result=1
  wait_for_topic /sensing/lidar/concatenated/pointcloud || result=1
  ensure_session_root
  capture_topic_sample \
    /sensing/lidar/raw/pointcloud \
    "${SESSION_ROOT}/${TASK_INDEX}-lidar-raw.yaml" true || result=1
  if capture_topic_sample \
    /sensing/lidar/concatenated/pointcloud \
    "${SESSION_ROOT}/${TASK_INDEX}-lidar-formal.yaml" true
  then
    if parsed="$(validate_lidar_snapshot "${LAST_SAMPLE_FILE}")"; then
      IFS=$'\t' read -r frame_id width height point_step row_step <<<"${parsed}"
      verbose_ok \
        "正式 LiDAR 点云：frame=${frame_id} width=${width} height=${height} point_step=${point_step} row_step=${row_step}"
    else
      result=1
    fi
  else
    result=1
  fi
  finish_test "${result}" || return 1
  ok "LiDAR：raw/正式点云均有完整真实样本，frame=${frame_id}，points=${width}"
}

test_imu() {
  local result=0
  local frame_id="unknown"
  local angular_velocity_x="unknown"
  local linear_acceleration_x="unknown"
  local parsed=""
  info "正在检查 IMU 数据..."
  device_available "IMU" "${IMU_DEVICE}" || return 1
  if ! launch_sensing "IMU-test" false true false; then
    return 1
  fi
  if is_dry_run; then
    return 0
  fi

  wait_for_topic /sensing/imu/raw/imu_data || result=1
  wait_for_topic /sensing/imu/imu_data || result=1
  ensure_session_root
  capture_topic_sample \
    /sensing/imu/raw/imu_data \
    "${SESSION_ROOT}/${TASK_INDEX}-imu-raw.yaml" false || result=1
  if capture_topic_sample \
    /sensing/imu/imu_data \
    "${SESSION_ROOT}/${TASK_INDEX}-imu-formal.yaml" false
  then
    if parsed="$(validate_imu_snapshot "${LAST_SAMPLE_FILE}")"; then
      IFS=$'\t' read -r \
        frame_id angular_velocity_x linear_acceleration_x <<<"${parsed}"
      verbose_ok \
        "正式 IMU：frame=${frame_id} angular_velocity.x=${angular_velocity_x} linear_acceleration.x=${linear_acceleration_x}"
    else
      result=1
    fi
  else
    result=1
  fi
  finish_test "${result}" || return 1
  ok "IMU：raw/正式数据均有完整真实样本，frame=${frame_id}"
}

g90_state_name() {
  case "$1" in
    4) printf 'RTK Fixed' ;;
    5) printf 'RTK Float' ;;
    2) printf 'DGPS' ;;
    1) printf 'Single' ;;
    0) printf 'No fix' ;;
    *) printf 'Unknown quality %s' "$1" ;;
  esac
}

observe_g90_raw_sample() {
  local capture="${SESSION_ROOT}/${TASK_INDEX}-g90-raw.yaml"
  local parsed
  if ! capture_topic_sample /g90/raw/nmea_sentence "${capture}" false; then
    return 1
  fi
  if ! parsed="$(python3 - "${capture}" <<'PY'
from pathlib import Path
import re
import sys

import yaml

documents = yaml.safe_load_all(Path(sys.argv[1]).read_text(encoding="utf-8"))
message = next((item for item in documents if isinstance(item, dict)), None)
if message is None:
    raise SystemExit(1)
header = message.get("header")
stamp = header.get("stamp") if isinstance(header, dict) else None
if not isinstance(stamp, dict):
    raise SystemExit(1)
try:
    sec = int(stamp["sec"])
    nanosec = int(stamp["nanosec"])
except (KeyError, TypeError, ValueError):
    raise SystemExit(1)
sentence = message.get("sentence")
if (
    (sec == 0 and nanosec == 0)
    or not isinstance(sentence, str)
    or re.fullmatch(r"\$[A-Z0-9]{5},.*\*[0-9A-Fa-f]{2}", sentence) is None
):
    raise SystemExit(1)
print(sentence[3:6])
PY
  )"; then
    fail "G90 原始 NMEA 样本无效；采样输出：${capture}"
    return 1
  fi
  G90_RAW_KIND="${parsed}"
  verbose_ok "G90 原始 NMEA 样本类型=${G90_RAW_KIND}"
}

read_g90_receiver_snapshot() {
  local capture="${SESSION_ROOT}/${TASK_INDEX}-g90-receiver-diagnostic.yaml"
  local parsed
  local age
  G90_QUALITY="unknown"
  G90_GST_STATE="未知"
  G90_THS_MODE="unknown"
  G90_HEADING_SOURCE="unknown"
  G90_GGA_AGE="unknown"
  G90_GST_AGE="unknown"
  G90_HEADING_AGE="unknown"
  G90_RECEIVER_FIX_USABLE="unknown"
  G90_RECEIVER_MESSAGE="未观测"
  G90_POSITION_READY=0

  if ! timeout "${TOPIC_WAIT_SEC}s" \
    ros2 topic echo --no-daemon "/diagnostics" diagnostic_msgs/msg/DiagnosticArray \
      --filter "any(item.hardware_id == 'G90' for item in m.status)" \
      --once >"${capture}" 2>/dev/null
  then
    fail "没有收到 G90 adapter 的 diagnostics"
    return 1
  fi
  if ! parsed="$(python3 - "${capture}" <<'PY'
from pathlib import Path
import sys

import yaml

documents = yaml.safe_load_all(Path(sys.argv[1]).read_text(encoding="utf-8"))
target = None
for document in documents:
    if not isinstance(document, dict):
        continue
    for status in document.get("status") or []:
        if status.get("hardware_id") == "G90":
            target = status
if target is None:
    raise SystemExit(1)
values = {
    str(item.get("key")): str(item.get("value"))
    for item in target.get("values") or []
}
fields = (
    str(target.get("message", "unknown")),
    values.get("gga_quality", "unknown"),
    values.get("last_gga_age_sec", "unknown"),
    values.get("heading_source", "unknown"),
    values.get("heading_mode", "unknown"),
    values.get("heading_age_sec", "unknown"),
    values.get("gst_age_sec", "unknown"),
    values.get("receiver_fix_usable", "unknown"),
)
print("\t".join(value.replace("\t", " ").replace("\n", " ") for value in fields))
PY
  )"; then
    fail "G90 adapter diagnostics 无法解析；采样输出：${capture}"
    return 1
  fi
  IFS=$'\t' read -r \
    G90_RECEIVER_MESSAGE G90_QUALITY G90_GGA_AGE \
    G90_HEADING_SOURCE G90_THS_MODE G90_HEADING_AGE \
    G90_GST_AGE G90_RECEIVER_FIX_USABLE <<<"${parsed}"

  if [[ ! "${G90_QUALITY}" =~ ^[0-9]+$ ]]; then
    fail "G90 diagnostics 尚无真实 GGA quality"
    return 1
  fi
  for age in "${G90_GGA_AGE}" "${G90_GST_AGE}" "${G90_HEADING_AGE}"; do
    if [[ ! "${age}" =~ ^[0-9]+([.][0-9]+)?$ ]]; then
      fail "G90 diagnostics 尚未形成完整 GGA/GST/THS 样本"
      return 1
    fi
  done
  if [[ "${G90_HEADING_SOURCE}" != "THS" ]]; then
    fail "G90 diagnostics 未观测到 THS 航向源（当前 ${G90_HEADING_SOURCE}）"
    return 1
  fi
  G90_GST_STATE="完整"
  if [[ "${G90_QUALITY}" =~ ^(4|5)$ ]] \
    && [[ "${G90_THS_MODE}" == "A" ]] \
    && [[ "${G90_RECEIVER_FIX_USABLE}" == "true" ]]
  then
    G90_POSITION_READY=1
  fi
  verbose_ok \
    "G90 adapter：quality=${G90_QUALITY} GGA_age=${G90_GGA_AGE}s GST_age=${G90_GST_AGE}s THS=${G90_THS_MODE} heading_age=${G90_HEADING_AGE}s"
}

observe_g90_fix_sample() {
  local capture="${SESSION_ROOT}/${TASK_INDEX}-g90-fix.txt"
  if ! capture_topic_sample /g90/fix "${capture}" false; then
    return 1
  fi

  local required_pattern
  for required_pattern in \
    '^header:$' \
    '^[[:space:]]+stamp:$' \
    '^[[:space:]]+sec: [1-9][0-9]*$' \
    '^[[:space:]]+frame_id: gnss_link$' \
    '^status:$' \
    '^latitude:' \
    '^longitude:'
  do
    if ! grep -Eq "${required_pattern}" "${capture}"; then
      fail \
        "/g90/fix 在 ${TOPIC_WAIT_SEC}s 内没有收到完整样本；采样输出：${capture}"
      return 1
    fi
  done

  if is_verbose; then
    printf '%s\n' "----- /g90/fix sample -----"
    sed -n '1,40p' "${capture}"
  fi
}

test_g90() {
  local result=0
  G90_POSITION_READY=0
  G90_CORRECTION_READY=0
  info "正在检查 G90 数据..."
  device_available "G90" "${G90_DEVICE}" || return 1
  validate_g90_correction_inputs || return 1
  if ! launch_sensing "G90-test" false false true true; then
    return 1
  fi
  if is_dry_run; then
    return 0
  fi

  wait_for_topic /g90/raw/nmea_sentence || result=1
  wait_for_topic /g90/fix || result=1
  observe_g90_raw_sample || result=1
  observe_g90_fix_sample || result=1
  read_g90_receiver_snapshot || result=1
  observe_g90_corrections false || result=1
  finish_test "${result}" || return 1

  if (( G90_POSITION_READY == 1 )); then
    ok "G90：raw NMEA、fix 和 diagnostics 完整，接收机数据有效（$(g90_state_name "${G90_QUALITY}")，GST完整，THS=A）；差分状态：${G90_CORRECTION_MESSAGE}"
  else
    warn \
      "G90：COM1/COM2、raw NMEA、fix 和 diagnostics 正常；定位未就绪（quality=${G90_QUALITY}，GST${G90_GST_STATE}，THS=${G90_THS_MODE}）；差分状态：${G90_CORRECTION_MESSAGE}"
  fi
  return 0
}

telemetry_authorized() {
  if is_dry_run; then
    return 0
  fi
  if (( INTERACTIVE == 1 )); then
    return 0
  fi
  if [[ "${RC_TELEMETRY_AUTHORIZED:-0}" == "1" ]]; then
    return 0
  fi

  fail "非交互底盘检查需要显式设置 RC_TELEMETRY_AUTHORIZED=1"
  return 1
}

start_chassis_telemetry() {
  telemetry_authorized || {
    fail "未获得本次 telemetry 授权"
    return 1
  }
  device_available "底盘" "${CHASSIS_DEVICE}" || return 1
  start_launch \
    "chassis-telemetry-test" \
    ros2 launch autoracer_rc_bringup vehicle.launch.py \
    serial_port:="${CHASSIS_DEVICE}" \
    telemetry_only:=true \
    use_sim_time:=false
}

test_chassis() {
  local result=0
  local feedback_rate="unknown"
  local velocity="unknown"
  local steering="unknown"
  local mode="unknown"
  info "正在检查底盘串口数据..."
  if ! start_chassis_telemetry; then
    return 1
  fi
  if is_dry_run; then
    return 0
  fi

  wait_for_topic /vehicle/status/velocity_status || result=1
  wait_for_topic /vehicle/status/steering_status || result=1
  wait_for_topic /vehicle/status/control_mode || result=1
  if observe_rate /vehicle/status/velocity_status; then
    feedback_rate="${LAST_RATE}"
  else
    result=1
  fi
  if observe_field /vehicle/status/velocity_status longitudinal_velocity; then
    velocity="$(
      awk '/^[[:space:]]*-?[0-9]+([.][0-9]+)?[[:space:]]*$/ {
        gsub(/[[:space:]]/, ""); print; exit
      }' <<<"${LAST_FIELD_OUTPUT}"
    )"
    velocity="${velocity:-unknown}"
  else
    result=1
  fi
  if observe_field /vehicle/status/steering_status steering_tire_angle; then
    steering="$(
      awk '/^[[:space:]]*-?[0-9]+([.][0-9]+)?[[:space:]]*$/ {
        gsub(/[[:space:]]/, ""); print; exit
      }' <<<"${LAST_FIELD_OUTPUT}"
    )"
    steering="${steering:-unknown}"
  else
    result=1
  fi
  if observe_field /vehicle/status/control_mode mode; then
    mode="$(
      awk '/^[[:space:]]*-?[0-9]+([.][0-9]+)?[[:space:]]*$/ {
        gsub(/[[:space:]]/, ""); print; exit
      }' <<<"${LAST_FIELD_OUTPUT}"
    )"
    mode="${mode:-unknown}"
  else
    result=1
  fi
  finish_test "${result}" || return 1
  ok "底盘：反馈 ${feedback_rate} Hz，速度=${velocity}，转角=${steering}，模式=${mode}"
}

test_all_devices() {
  local result=0
  test_lidar || result=1
  test_imu || result=1
  test_g90 || result=1
  test_chassis || result=1
  if is_dry_run; then
    return "${result}"
  fi
  if (( result == 0 )); then
    if (( G90_POSITION_READY == 1 )); then
      ok "设备链路 4/4 正常，G90 接收机数据有效"
    else
      warn "设备链路 4/4 正常；G90 定位结果未就绪"
    fi
  else
    fail "全部设备检查存在链路或真实数据故障"
  fi
  return "${result}"
}
