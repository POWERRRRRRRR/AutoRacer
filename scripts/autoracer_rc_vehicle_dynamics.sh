#!/usr/bin/env bash
set -Eeuo pipefail

export PYTHONNOUSERSITE=1

PRODUCT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd -P)"
AUTOTUNE_ROOT="${PRODUCT_ROOT}/tools/dynamics"
CONFIG_FILE="${RC_VEHICLE_DYNAMICS_CONFIG:-${AUTOTUNE_ROOT}/vehicle_dynamics.yaml}"
ANALYZER="${AUTOTUNE_ROOT}/vehicle_dynamics.py"
MONITOR="${PRODUCT_ROOT}/scripts/autoracer_rc_vehicle_dynamics_monitor.py"
QOS_SOURCE="${PRODUCT_ROOT}/src/platform/rc/autoracer_rc_bringup/config/rc/vehicle_dynamics_recording_qos.yaml"
LAUNCH_SOURCE="${PRODUCT_ROOT}/src/platform/rc/autoracer_rc_bringup/launch/vehicle_dynamics.launch.py"
CAMPAIGN_ROOT="${PRODUCT_ROOT}/data/vehicle_dynamics"
EPISODES_ROOT="${CAMPAIGN_ROOT}/episodes"

G90_DEVICE="${RC_G90_DEVICE:-/dev/serial/by-id/usb-1a86_USB_Single_Serial_5AA6079369-if00}"
G90_COM2_DEVICE="${RC_G90_COM2_DEVICE:-/dev/autoracer_g90_com2}"
G90_NTRIP_CONFIG_FILE="${RC_G90_NTRIP_CONFIG_FILE:-${XDG_CONFIG_HOME:-${HOME}/.config}/autoracer-rc/g90-ntrip.env}"
IMU_DEVICE="${RC_IMU_DEVICE:-/dev/serial/by-id/usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_0003-if00-port0}"
CHASSIS_DEVICE="${RC_CHASSIS_DEVICE:-/dev/autoracer_rc_chassis}"
FIRMWARE_BASELINE="d31c6046234caa785f5ed5aa391b7fe0b16fb9c9"

MODE="vehicle_dynamics"
DRY_RUN="false"
VERBOSE="false"
LABEL="${RC_VEHICLE_DYNAMICS_LABEL:-}"
OPERATOR_NAME="${RC_VEHICLE_DYNAMICS_OPERATOR:-$(id -un)}"
SESSION_ID=""
SESSION_DIR=""
STATUS_FILE=""
RECORDING_MARKER=""
FINALIZED="false"
declare -a OWNED_ORDER=()
declare -A OWNED_PID=()
declare -A OWNED_PGID=()
declare -A OWNED_TICKS=()

usage() {
  printf '%s\n' \
    'Internal usage:' \
    '  autoracer_rc_vehicle_dynamics.sh [--label NAME] [--operator NAME] [--verbose] [--dry-run]' \
    '' \
    'For an authorized measurement, use ./AutoRacer maintenance and select RC.' \
    'The mode opens the chassis read-only, never publishes control, waits for' \
    'stationary IMU + RTK/GST/THS/RTCM READY, and records only after S.'
}

fail() {
  printf '[FAIL] %s\n' "$*" >&2
  if [[ -n "${SESSION_DIR:-}" && -t 0 ]]; then
    printf 'Episode/logs: %s\n' "${SESSION_DIR}" >&2
    printf 'Press Q to acknowledge; owned processes will then be cleaned up.\n' >&2
    local acknowledgement=""
    while IFS= read -r -s -n 1 acknowledgement; do
      [[ "${acknowledgement}" =~ ^[qQ]$ ]] && break
    done
  fi
  exit 1
}

validate_text() {
  local name="$1"
  local value="$2"
  [[ ${#value} -le 96 ]] || fail "${name} is longer than 96 characters"
  [[ "${value}" != *$'\n'* && "${value}" != *$'\r'* && "${value}" != *$'\t'* ]] ||
    fail "${name} contains a control character"
}

while (( $# > 0 )); do
  case "$1" in
    --mode)
      (( $# >= 2 )) || fail "--mode requires a value"
      MODE="$2"
      shift 2
      ;;
    --label)
      (( $# >= 2 )) || fail '--label requires a value'
      LABEL="$2"
      shift 2
      ;;
    --operator)
      (( $# >= 2 )) || fail '--operator requires a value'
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
    *) fail "unknown argument: $1" ;;
  esac
done

case "${MODE}" in
  vehicle_dynamics) ;;
  manual_model)
    CONFIG_FILE="${PRODUCT_ROOT}/src/platform/rc/autoracer_rc_bringup/config/rc/manual_model.yaml"
    ANALYZER="${AUTOTUNE_ROOT}/manual_model.py"
    QOS_SOURCE="${PRODUCT_ROOT}/src/platform/rc/autoracer_rc_bringup/config/rc/manual_model_recording_qos.yaml"
    CAMPAIGN_ROOT="${PRODUCT_ROOT}/data/manual_model"
    EPISODES_ROOT="${CAMPAIGN_ROOT}/episodes"
    ;;
  *) fail "unknown measurement mode: ${MODE}" ;;
esac
CONFIG_BASENAME="${MODE}.yaml"
ANALYZER_BASENAME="${MODE}.py"
QOS_BASENAME="${MODE}_recording_qos.yaml"
validate_text "label" "${LABEL}"
validate_text "operator" "${OPERATOR_NAME}"
[[ -f "${CONFIG_FILE}" ]] || fail "measurement config missing: ${CONFIG_FILE}"
[[ "${DRY_RUN}" == "true" || -f "${ANALYZER}" ]] || fail "offline analyzer missing: ${ANALYZER}"
[[ -f "${MONITOR}" ]] || fail "live monitor missing: ${MONITOR}"
[[ -f "${QOS_SOURCE}" ]] || fail "recording QoS missing: ${QOS_SOURCE}"
[[ -f "${LAUNCH_SOURCE}" ]] || fail "measurement launch missing: ${LAUNCH_SOURCE}"

mapfile -t CONFIG_VALUES < <(
  python3 - "${CONFIG_FILE}" "${MODE}" <<'PY'
from pathlib import Path
import sys
import math
import yaml

config = yaml.safe_load(Path(sys.argv[1]).read_text(encoding="utf-8"))
if config.get("mode") != sys.argv[2]:
    raise SystemExit("config mode does not match selected mode")
recording = config["recording"]
for key in ("reserved_free_bytes", "split_bytes", "cache_bytes"):
    value = int(recording[key])
    if value <= 0:
        raise SystemExit(f"recording.{key} must be positive")
    print(value)
baseline_seconds = float(config["analysis"]["baseline_seconds"])
if not math.isfinite(baseline_seconds) or baseline_seconds <= 0.0:
    raise SystemExit("analysis.baseline_seconds must be positive")
startup_margin = float(config["analysis"]["recorder_startup_margin_seconds"])
if not math.isfinite(startup_margin) or startup_margin < 0.0:
    raise SystemExit("analysis.recorder_startup_margin_seconds must be non-negative")
print(math.ceil(baseline_seconds + startup_margin))
PY
)
(( ${#CONFIG_VALUES[@]} == 4 )) || fail "measurement config could not be decoded"
RESERVED_FREE_BYTES="${CONFIG_VALUES[0]}"
SPLIT_BYTES="${CONFIG_VALUES[1]}"
CACHE_BYTES="${CONFIG_VALUES[2]}"
POST_START_BASELINE_SECONDS="${CONFIG_VALUES[3]}"

if [[ "${DRY_RUN}" != "true" ]]; then
  [[ "$(readlink -e -- "${ANALYZER}")" == "${ANALYZER}" ]] ||
    fail "analysis must use this product's tools/dynamics"
  if [[ "${MODE}" == "manual_model" ]]; then
    [[ -f "${AUTOTUNE_ROOT}/manual_model_lio.py" && ! -L "${AUTOTUNE_ROOT}/manual_model_lio.py" ]] ||
      fail "offline LIO helper missing or linked"
  fi
  [[ -t 0 && -t 1 ]] || {
    [[ "${RC_TELEMETRY_AUTHORIZED:-0}" == "1" ]] ||
      fail "non-interactive telemetry requires RC_TELEMETRY_AUTHORIZED=1"
    fail "vehicle dynamics recording currently requires an interactive terminal for S/Q"
  }
fi

TOPICS=(
  /sensing/imu/raw/imu_data
  /vehicle/status/velocity_status
  /vehicle/status/steering_status
  /vehicle/status/gear_status
  /vehicle/status/control_mode
  /vehicle/status/battery_state
  /tf_static /tf /diagnostics
)
if [[ "${MODE}" == "manual_model" ]]; then
  TOPICS+=(/sensing/lidar/raw/pointcloud /vehicle/status/chassis_telemetry
           /vehicle/status/chassis_command_trace)
else
  TOPICS+=(/g90/raw/nmea_sentence)
fi
if [[ "${DRY_RUN}" == "true" ]]; then
  printf 'Measurement DRY RUN: mode=%s\nconfig: %s\nepisodes: %s\n' "${MODE}" "${CONFIG_FILE}" "${EPISODES_ROOT}"
  printf 'firmware baseline (declared, not read back): %s\n' "${FIRMWARE_BASELINE}"
  printf 'launch: vehicle_dynamics.launch.py mode:=%s telemetry_only=true\n' "${MODE}"
  if [[ "${MODE}" == "manual_model" ]]; then
    printf 'sensors: raw LiDAR + USB IMU + chassis trace + static TF; GNSS/NTRIP disabled\n'
    printf 'analysis: manual_model.py --episode EPISODE --config CONFIG; no GGV export\n'
  else
    printf 'sensors: USB IMU + G90 COM1/COM2/NTRIP + chassis + static TF; RTK required\n'
  fi
  [[ -f "${ANALYZER}" ]] || printf 'Analysis source pending integration: %s\n' "${ANALYZER}"
  printf 'record topic: %s\n' "${TOPICS[@]}"
  printf 'QoS: %s\ndisk reserve: %s bytes\n' "${QOS_SOURCE}" "${RESERVED_FREE_BYTES}"
  printf 'S starts recording; park by remote control before Q. Q never brakes.\n'
  printf 'DRY RUN complete: no device opened, no ROS node started, no episode created.\n'
  exit 0
fi

# A single product-owned measurement may hold the read-only UARTs at a time.
command -v flock >/dev/null 2>&1 || fail "missing command: flock"
exec 9>"/tmp/autoracer-rc-vehicle-dynamics-$(id -u).lock"
flock -n 9 || fail "another vehicle dynamics measurement owns the product devices"

set +u
# shellcheck disable=SC1091
source "${PRODUCT_ROOT}/scripts/ros_env.sh"
export AUTORACER_PRODUCT_ROOT
set -u

for command_name in ros2 python3 setsid sha256sum df du ps awk tr tail wc cp date readlink stat find sort xargs cmp sed; do
  command -v "${command_name}" >/dev/null 2>&1 || fail "missing command: ${command_name}"
done
python3 -m py_compile "${MONITOR}" "${ANALYZER}" || fail "Python source validation failed"

BRINGUP_PREFIX="$(ros2 pkg prefix autoracer_rc_bringup 2>/dev/null)" ||
  fail "autoracer_rc_bringup is absent from the product install"
ADAPTER_PREFIX="$(ros2 pkg prefix autoracer_rc_adapter 2>/dev/null)" ||
  fail "autoracer_rc_adapter is absent from the product install"
INSTALLED_LAUNCH="${BRINGUP_PREFIX}/share/autoracer_rc_bringup/launch/vehicle_dynamics.launch.py"
INSTALLED_QOS="${BRINGUP_PREFIX}/share/autoracer_rc_bringup/config/rc/${QOS_BASENAME}"
VEHICLE_BINARY="${ADAPTER_PREFIX}/lib/autoracer_rc_adapter/rc_vehicle_interface_node"
[[ -f "${INSTALLED_LAUNCH}" ]] || fail "measurement launch is not built; run scripts/build_product.sh --rc"
[[ -f "${INSTALLED_QOS}" ]] || fail "measurement QoS is not built; run scripts/build_product.sh --rc"
cmp -s "${LAUNCH_SOURCE}" "${INSTALLED_LAUNCH}" ||
  fail "installed measurement launch is stale; run scripts/build_product.sh --rc"
cmp -s "${QOS_SOURCE}" "${INSTALLED_QOS}" ||
  fail "installed measurement QoS is stale; run scripts/build_product.sh --rc"
[[ -x "${VEHICLE_BINARY}" ]] || fail "RC vehicle interface binary is missing"
[[ "${VEHICLE_BINARY}" -nt "${PRODUCT_ROOT}/src/platform/rc/autoracer_rc_adapter/src/rc_vehicle_interface_node.cpp" ]] ||
  fail "installed RC vehicle interface is older than its source; rebuild the RC product"


check_device() {
  local label="$1"
  local path="$2"
  local write_required="$3"
  [[ -e "${path}" && -r "${path}" ]] || fail "${label} is absent or unreadable: ${path}"
  if [[ "${write_required}" == "true" && ! -w "${path}" ]]; then
    fail "${label} is not writable: ${path}"
  fi
  if command -v fuser >/dev/null 2>&1 && fuser "$(readlink -f "${path}")" >/dev/null 2>&1; then
    fail "${label} is already owned by another process: ${path}"
  fi
}

if [[ "${MODE}" == "vehicle_dynamics" ]]; then
check_device "G90 COM1" "${G90_DEVICE}" true
check_device "G90 COM2" "${G90_COM2_DEVICE}" true
[[ -f "${G90_NTRIP_CONFIG_FILE}" && ! -L "${G90_NTRIP_CONFIG_FILE}" ]] ||
  fail "G90 private NTRIP config must be a regular file"
[[ "$(stat -Lc '%u' "${G90_NTRIP_CONFIG_FILE}")" == "$(id -u)" ]] ||
  fail "G90 private NTRIP config must be owned by the runtime user"
[[ "$(stat -Lc '%a' "${G90_NTRIP_CONFIG_FILE}")" == "600" ]] ||
  fail "G90 private NTRIP config permissions must be exactly 0600"
python3 - "${G90_NTRIP_CONFIG_FILE}" "${G90_COM2_DEVICE}" <<'PY' ||
from pathlib import Path
import sys
from autoracer_rc_adapter.g90_ntrip_relay_node import load_ntrip_config

load_ntrip_config(Path(sys.argv[1]), serial_device=sys.argv[2], serial_baud=115200)
PY
  fail "G90 private NTRIP config validation failed"
fi
check_device "IMU" "${IMU_DEVICE}" true
check_device "chassis telemetry UART" "${CHASSIS_DEVICE}" false
if [[ "${MODE}" == "manual_model" ]] && command -v fuser >/dev/null 2>&1; then
  for port in 2368 2369; do
    if fuser "${port}/udp" >/dev/null 2>&1; then
      fail "LiDAR UDP port ${port} is already owned by another process"
    fi
  done
fi

mkdir -p "${EPISODES_ROOT}"
AVAILABLE_BYTES="$(df --output=avail -B1 "${AUTOTUNE_ROOT}" | tail -n 1 | tr -d ' ')"
[[ "${AVAILABLE_BYTES}" =~ ^[0-9]+$ ]] || fail "could not read available disk space"
(( AVAILABLE_BYTES > RESERVED_FREE_BYTES )) || fail "disk is already below the configured reserve"

SESSION_ID="$(date +%Y%m%dT%H%M%S%z)"
if [[ -n "${LABEL}" ]]; then
  SAFE_LABEL="$(tr -cs 'A-Za-z0-9._-' '_' <<<"${LABEL}" | sed 's/^_*//;s/_*$//')"
  [[ -n "${SAFE_LABEL}" ]] || fail "label has no filesystem-safe characters"
  SESSION_ID+="-${SAFE_LABEL}"
fi
SESSION_DIR="${EPISODES_ROOT}/${SESSION_ID}"
mkdir "${SESSION_DIR}"
mkdir -p "${SESSION_DIR}/raw" "${SESSION_DIR}/logs" "${SESSION_DIR}/quality" "${SESSION_DIR}/manifests/config_snapshot"
STATUS_FILE="${SESSION_DIR}/quality/live_status.json"
RECORDING_MARKER="${SESSION_DIR}/manifests/recording_started_at.txt"
export ROS_LOG_DIR="${SESSION_DIR}/logs/ros"
mkdir -p "${ROS_LOG_DIR}"

(cd "$PRODUCT_ROOT" && python3 -B -S -m autoracer.source "$SESSION_DIR/manifests")

cp -- "${PRODUCT_ROOT}/src/platform/rc/autoracer_rc_bringup/config/rc/driving_profiles.yaml" "${SESSION_DIR}/manifests/config_snapshot/driving_profiles.yaml"
cp -- "${CONFIG_FILE}" "${SESSION_DIR}/manifests/config_snapshot/${CONFIG_BASENAME}"
cp -- "${ANALYZER}" "${SESSION_DIR}/manifests/config_snapshot/${ANALYZER_BASENAME}"
if [[ "${MODE}" == "manual_model" ]]; then
  cp -- "${AUTOTUNE_ROOT}/manual_model_lio.py" "${SESSION_DIR}/manifests/config_snapshot/manual_model_lio.py"
fi
cp -- "${MONITOR}" "${SESSION_DIR}/manifests/config_snapshot/vehicle_dynamics_monitor.py"
cp -- "${BASH_SOURCE[0]}" "${SESSION_DIR}/manifests/config_snapshot/vehicle_dynamics_entry.sh"
cp -- "${INSTALLED_LAUNCH}" "${SESSION_DIR}/manifests/config_snapshot/vehicle_dynamics.launch.py"
cp -- "${INSTALLED_QOS}" "${SESSION_DIR}/manifests/config_snapshot/${QOS_BASENAME}"
cp -- "${BRINGUP_PREFIX}/share/autoracer_rc_bringup/config/rc/imu.param.yaml" "${SESSION_DIR}/manifests/config_snapshot/imu.param.yaml"
cp -- "${BRINGUP_PREFIX}/share/autoracer_rc_bringup/config/rc/vehicle.param.yaml" "${SESSION_DIR}/manifests/config_snapshot/vehicle.param.yaml"
if [[ "${MODE}" == "vehicle_dynamics" ]]; then
  cp -- "${BRINGUP_PREFIX}/share/autoracer_rc_bringup/config/rc/g90.param.yaml" "${SESSION_DIR}/manifests/config_snapshot/g90.param.yaml"
else
  cp -- "${BRINGUP_PREFIX}/share/autoracer_rc_bringup/config/rc/lidar.param.yaml" "${SESSION_DIR}/manifests/config_snapshot/lidar.param.yaml"
fi
cp -- "${PRODUCT_ROOT}/scripts/autoracer_rc_recording_preflight.py" "${SESSION_DIR}/manifests/config_snapshot/autoracer_rc_recording_preflight.py"
cp -- "${PRODUCT_ROOT}/AutoRacer" "${PRODUCT_ROOT}/scripts/lib/rc/adapter.bash" "${SESSION_DIR}/manifests/config_snapshot/"
cp -- "${BRINGUP_PREFIX}/share/autoracer_rc_bringup/launch/sensing.launch.py" "${SESSION_DIR}/manifests/config_snapshot/sensing.launch.py"
cp -- "${BRINGUP_PREFIX}/share/autoracer_rc_bringup/launch/vehicle.launch.py" "${SESSION_DIR}/manifests/config_snapshot/vehicle.launch.py"
for source in rc_vehicle_interface_node.cpp rc_serial_protocol.cpp; do
  cp -- "${PRODUCT_ROOT}/src/platform/rc/autoracer_rc_adapter/src/${source}" "${SESSION_DIR}/manifests/config_snapshot/${source}"
done
sha256sum "${VEHICLE_BINARY}" >"${SESSION_DIR}/manifests/vehicle_binary_sha256.txt"
cp -- "${PRODUCT_ROOT}/src/platform/rc/autoracer_rc_description/config/sensor_extrinsics.yaml" "${SESSION_DIR}/manifests/config_snapshot/sensor_extrinsics.yaml"
(
  cd "${SESSION_DIR}/manifests/config_snapshot"
  find . -type f -print0 | sort -z | xargs -0 sha256sum
) >"${SESSION_DIR}/manifests/config_snapshot_sha256.txt"

export MODE SESSION_ID SESSION_DIR OPERATOR_NAME LABEL PRODUCT_ROOT
export FIRMWARE_BASELINE G90_DEVICE G90_COM2_DEVICE IMU_DEVICE CHASSIS_DEVICE AVAILABLE_BYTES RESERVED_FREE_BYTES
python3 - <<'PY'
from datetime import datetime
import json
import os
from pathlib import Path
import yaml

episode = Path(os.environ["SESSION_DIR"])
profiles = yaml.safe_load((episode / "manifests/config_snapshot/driving_profiles.yaml").read_text())
profile_id = profiles["active_profile_id"]
manifest = {
    "schema_version": 1,
    "kind": os.environ["MODE"] + "_episode",
    "mode": os.environ["MODE"],
    "clock": {"use_sim_time": False, "source": "ROS wall clock; trace also retains host steady time"},
    "status": "PREPARING",
    "session_id": os.environ["SESSION_ID"],
    "created_at": datetime.now().astimezone().isoformat(timespec="seconds"),
    "operator": os.environ["OPERATOR_NAME"],
    "label": os.environ["LABEL"],
    "profile_id": profile_id,
    "surface": profiles["profiles"][profile_id]["surface"],
    "product": {
        **json.loads((episode / "manifests/product_version.json").read_bytes()),
    },
    "firmware_baseline": os.environ["FIRMWARE_BASELINE"],
    "firmware_baseline_kind": "operator/project-declared; not readable from telemetry",
    "devices": {
        "g90_com1": os.environ["G90_DEVICE"],
        "g90_com2": os.environ["G90_COM2_DEVICE"],
        "imu": os.environ["IMU_DEVICE"],
        "chassis": os.environ["CHASSIS_DEVICE"],
    },
    "disk": {
        "available_bytes_at_start": int(os.environ["AVAILABLE_BYTES"]),
        "reserved_free_bytes": int(os.environ["RESERVED_FREE_BYTES"]),
    },
    "safety": {
        "chassis_access": "telemetry_only_read_only",
        "starts_lidar": os.environ["MODE"] == "manual_model",
        "starts_gnss": os.environ["MODE"] == "vehicle_dynamics",
        "starts_localization": False,
        "starts_planning": False,
        "starts_control": False,
        "publishes_vehicle_commands": False,
        "q_requests_braking": False,
        "credentials_recorded": False,
    },
    "outputs": {
        "bag": "raw/rosbag2",
        "live_status": "quality/live_status.json",
        "summary": "summary.json",
        "report": "report.html",
        "profile_candidate": "profile_candidate.yaml",
        "vehicle_capabilities": "vehicle_capabilities.json",
    },
}
if os.environ["MODE"] == "manual_model":
    manifest["devices"].pop("g90_com1")
    manifest["devices"].pop("g90_com2")
    manifest["devices"]["lidar"] = "C32 UDP 2368/2369; lidar.param.yaml snapshot"
    manifest["outputs"].pop("profile_candidate")
    manifest["outputs"].pop("vehicle_capabilities")
    manifest["gnss_required"] = False
    manifest["profile_context_only"] = True
    manifest["auto_apply_permitted"] = False
    manifest["outputs"]["summary"] = "analysis/summary.json"
    manifest["outputs"]["report"] = "analysis/report.html"
(episode / "manifests" / "session_manifest.json").write_text(
    json.dumps(manifest, indent=2, sort_keys=True) + "\n", encoding="utf-8"
)
PY

process_identity_matches() {
  local name="$1"
  local process_id="${OWNED_PID[${name}]:-}"
  local process_group="${OWNED_PGID[${name}]:-}"
  local expected_ticks="${OWNED_TICKS[${name}]:-}"
  [[ -n "${process_id}" && -r "/proc/${process_id}/stat" ]] || return 1
  [[ "$(awk '{print $22}' "/proc/${process_id}/stat" 2>/dev/null || true)" == "${expected_ticks}" ]] || return 1
  [[ "$(ps -o pgid= -p "${process_id}" 2>/dev/null | tr -d ' ')" == "${process_group}" ]]
}

start_owned() {
  local name="$1"
  local logfile="$2"
  shift 2
  if [[ "${VERBOSE}" == "true" ]]; then
    printf '[START] '
    printf '%q ' "$@"
    printf '\n'
  fi
  setsid python3 -c '
import os
import signal
import sys
signal.signal(signal.SIGINT, signal.SIG_DFL)
signal.signal(signal.SIGTERM, signal.SIG_DFL)
os.execvp(sys.argv[1], sys.argv[1:])
' "$@" >>"${logfile}" 2>&1 &
  local process_id=$!
  local process_group=""
  local attempt
  for ((attempt = 0; attempt < 20; attempt += 1)); do
    process_group="$(ps -o pgid= -p "${process_id}" 2>/dev/null | tr -d ' ')"
    [[ "${process_group}" == "${process_id}" ]] && break
    sleep 0.05
  done
  [[ "${process_group}" == "${process_id}" && -r "/proc/${process_id}/stat" ]] ||
    fail "${name} did not form an owned process group"
  OWNED_PID["${name}"]="${process_id}"
  OWNED_PGID["${name}"]="${process_group}"
  OWNED_TICKS["${name}"]="$(awk '{print $22}' "/proc/${process_id}/stat")"
  OWNED_ORDER+=("${name}")
}

stop_owned() {
  local name="$1"
  local signal_name="${2:-INT}"
  local grace_seconds="${3:-10}"
  process_identity_matches "${name}" || return 0
  local process_id="${OWNED_PID[${name}]}"
  local process_group="${OWNED_PGID[${name}]}"
  if [[ "${signal_name}" == "TERM" ]]; then
    kill -- "-${process_group}" 2>/dev/null || true
  else
    kill -s "${signal_name}" -- "-${process_group}" 2>/dev/null || true
  fi
  local iterations=$((grace_seconds * 5))
  local index
  for ((index = 0; index < iterations; index += 1)); do
    process_identity_matches "${name}" || {
      wait "${process_id}" 2>/dev/null || true
      return 0
    }
    sleep 0.2
  done
  kill -- "-${process_group}" 2>/dev/null || true
  for ((index = 0; index < 25; index += 1)); do
    process_identity_matches "${name}" || {
      wait "${process_id}" 2>/dev/null || true
      return 0
    }
    sleep 0.2
  done
  kill -KILL -- "-${process_group}" 2>/dev/null || true
  wait "${process_id}" 2>/dev/null || true
}

run_manual_analysis() {
  printf '录制已封存，原始数据及 SHA-256 已保存：%s\n' "${SESSION_DIR}"
  printf '正在离线分析；完成后将显示报告结果和路径。\n'
  printf '分析日志：%s\n' "${SESSION_DIR}/logs/analysis.log"
  # Keep the analyzer foreground and preserve its exact exit/signal semantics.
  # Only this UI heartbeat is owned separately; cleanup also stops it on exit.
  start_owned analysis_progress /dev/stdout python3 -u -c '
import os,signal,sys,time
from pathlib import Path
import yaml
def stop(*_):
    raise SystemExit(0)
signal.signal(signal.SIGINT, stop)
signal.signal(signal.SIGTERM, stop)
episode, config_path, parent_pid = Path(sys.argv[1]), Path(sys.argv[2]), int(sys.argv[3])
started = time.monotonic()
try:
    config = yaml.safe_load(config_path.read_text())
    rate = float((config.get("lio") or {}).get("replay_rate", 0.5))
    metadata = yaml.safe_load((episode / "raw/rosbag2/metadata.yaml").read_text())
    seconds = float(metadata["rosbag2_bagfile_information"]["duration"]["nanoseconds"]) / 1e9
    if rate > 0 and seconds >= 0:
        print(f"LIO 回放速率 {rate:g} 倍；{seconds:.1f} 秒录制仅回放约需 {seconds / rate:.0f} 秒。")
        print("默认半速回放约为录制时长的两倍；初始化、排空和报告计算还需额外时间。")
except (OSError, ValueError, KeyError, TypeError, yaml.YAMLError):
    print("默认 LIO 半速回放约需录制时长的两倍，另加初始化、排空和报告计算时间。")
while os.getppid() == parent_pid:
    print(f"离线分析进行中：已用 {int(time.monotonic() - started)} 秒（不是完成百分比）。", flush=True)
    time.sleep(5)
' "${SESSION_DIR}" "${SESSION_DIR}/manifests/config_snapshot/${CONFIG_BASENAME}" "${BASHPID}"
  # Keep the recorded sources as evidence only. Run code from this product.
  python3 -B "${ANALYZER}" \
    --episode "${SESSION_DIR}" --config "${SESSION_DIR}/manifests/config_snapshot/${CONFIG_BASENAME}" \
    >"${SESSION_DIR}/logs/analysis.log" 2>&1
  ANALYSIS_RESULT=$?
  stop_owned analysis_progress TERM 2
}

manual_stop_reason() {
  python3 - "${SESSION_DIR}" "${1:-entry_exit}" <<'PY'
import json,sys
from pathlib import Path
episode = Path(sys.argv[1]); fallback = sys.argv[2]
try:
    with (episode / "logs/recorder.log").open("rb") as stream:
        stream.seek(0, 2); stream.seek(max(0, stream.tell() - 65536))
        log = stream.read().decode("utf-8", errors="replace")
except OSError:
    log = ""
if "database is locked" in log:
    print("recorder_sqlite_locked")
elif "SqliteException" in log or "terminate called" in log:
    print("recorder_exception")
elif fallback == "capture_health_fault":
    try:
        status = json.loads((episode / "quality/live_status.json").read_text())
        faults = status.get("capture_faults", [])
        recorder_faults = [f for f in faults if f.startswith("recorder_")]
        print((recorder_faults or faults or ["monitor_status_unavailable"])[0])
    except (OSError, ValueError):
        print("monitor_status_unavailable")
else:
    print(fallback)
PY
}

manual_recording_interrupted() {
  [[ "${MODE}" == "manual_model" && -f "${RECORDING_MARKER}" ]] || return 0
  local reason
  reason="$(manual_stop_reason "${STOP_REASON:-entry_exit}")"
  python3 - "${SESSION_DIR}" "${reason}" "${1:-1}" <<'PY'
import hashlib,json,sys
from datetime import datetime
from pathlib import Path
episode = Path(sys.argv[1]); path = episode / "manifests/session_manifest.json"
value = json.loads(path.read_text())
# A completed seal must retain its separate analysis lifecycle.
if value.get("status") == "SEALED":
    raise SystemExit(0)
hashes = []
hash_errors = []
for raw in sorted((episode / "raw").rglob("*")):
    if raw.is_file():
        try:
            digest = hashlib.sha256()
            with raw.open("rb") as stream:
                for block in iter(lambda: stream.read(1024*1024), b""):
                    digest.update(block)
            hashes.append(f"{digest.hexdigest()}  {raw.relative_to(episode).as_posix()}\n")
        except OSError as error:
            hash_errors.append(dict(path=raw.relative_to(episode).as_posix(), error=str(error)))
(episode / "manifests/raw_sha256.txt").write_text("".join(hashes))
value.update(status="INTERRUPTED_RECOVERY_REQUIRED", stop_reason=sys.argv[2],
             analysis_status="SKIPPED_RECOVERY_REQUIRED", recovery_required=True,
             raw_hash_errors=hash_errors,
             entry_exit_code=int(sys.argv[3]),
             metadata_present=(episode / "raw/rosbag2/metadata.yaml").is_file(),
             finalized_at=datetime.now().astimezone().isoformat(timespec="seconds"))
temporary = path.with_suffix(".json.tmp")
temporary.write_text(json.dumps(value, indent=2, sort_keys=True) + "\n")
temporary.replace(path)
PY
}

cleanup() {
  local exit_code=$?
  local index
  for ((index = ${#OWNED_ORDER[@]} - 1; index >= 0; index -= 1)); do
    stop_owned "${OWNED_ORDER[index]}" INT 5
  done
  if [[ "${FINALIZED}" != "true" && -n "${SESSION_DIR}" ]]; then
    manual_recording_interrupted "${exit_code}"
    printf '%s\n' "entry exited before finalization (code ${exit_code})" >"${SESSION_DIR}/logs/unfinalized.txt"
  fi
}
trap cleanup EXIT
trap 'exit 130' INT TERM

LAUNCH_COMMAND=(
  ros2 launch autoracer_rc_bringup vehicle_dynamics.launch.py
  "mode:=${MODE}"
  "chassis_serial_port:=${CHASSIS_DEVICE}"
  "imu_device:=${IMU_DEVICE}"
  use_sim_time:=false
)
if [[ "${MODE}" == "vehicle_dynamics" ]]; then
  LAUNCH_COMMAND+=("g90_device:=${G90_DEVICE}" "g90_com2_device:=${G90_COM2_DEVICE}"
                   "g90_ntrip_config_file:=${G90_NTRIP_CONFIG_FILE}" g90_baud:=115200)
fi
MONITOR_COMMAND=(
  python3 "${MONITOR}"
  --mode "${MODE}"
  --output "${STATUS_FILE}"
  --recording-marker "${RECORDING_MARKER}"
  --config "${SESSION_DIR}/manifests/config_snapshot/${CONFIG_BASENAME}"
)
printf '%q ' "${LAUNCH_COMMAND[@]}" >"${SESSION_DIR}/manifests/launch_command.txt"
printf '\n' >>"${SESSION_DIR}/manifests/launch_command.txt"
printf '%q ' "${MONITOR_COMMAND[@]}" >"${SESSION_DIR}/manifests/monitor_command.txt"
printf '\n' >>"${SESSION_DIR}/manifests/monitor_command.txt"
start_owned "launch" "${SESSION_DIR}/logs/launch.log" "${LAUNCH_COMMAND[@]}"
sleep 2
process_identity_matches launch || fail "measurement launch exited; see ${SESSION_DIR}/logs/launch.log"
start_owned "monitor" "${SESSION_DIR}/logs/monitor.log" "${MONITOR_COMMAND[@]}"
sleep 1
process_identity_matches monitor || fail "read-only monitor exited; see ${SESSION_DIR}/logs/monitor.log"

status_ready() {
  [[ -s "${STATUS_FILE}" ]] || return 1
  python3 - "${STATUS_FILE}" <<'PY'
import json
import sys
from pathlib import Path

try:
    status = json.loads(Path(sys.argv[1]).read_text(encoding="utf-8"))
except (OSError, json.JSONDecodeError):
    raise SystemExit(1)
import time
raise SystemExit(0 if status.get("ready") is True and 0 <= time.time() - status.get("updated_at_epoch", 0) < 1.0 else 1)
PY
}

manual_status() {
  python3 - "${STATUS_FILE}" "$1" <<'PY'
import json,sys,time
from pathlib import Path
try:
    value = json.loads(Path(sys.argv[1]).read_text())
    fresh = 0 <= time.time() - value.get("updated_at_epoch", 0) < 1.0
except (OSError, ValueError):
    raise SystemExit(1)
if sys.argv[2] == "baseline":
    raise SystemExit(0 if fresh and value.get("recording_baseline_ready") else 1)
raise SystemExit(0 if fresh and not value.get("capture_faults") else 1)
PY
}

render_status() {
  local phase="$1"
  printf '\033[H\033[2J'
  printf 'Autoracer RC — Measurement\n\n'
  printf 'Mode          %s\n' "${MODE}"
  printf 'Phase         %s\n' "${phase}"
  printf 'Session       %s\n' "${SESSION_ID}"
  if [[ "${MODE}" == "manual_model" ]]; then
    printf 'Sensors       raw C32 + USB IMU + full chassis trace (read only)\n'
    printf 'GNSS/NTRIP    disabled\n\n'
  else
    printf 'Sensors       IMU + G90 RTK/THS + chassis read-only telemetry\n'
  fi
  if [[ -s "${STATUS_FILE}" ]]; then
    python3 - "${STATUS_FILE}" <<'PY'
import json
import math
import sys
from pathlib import Path

try:
    value = json.loads(Path(sys.argv[1]).read_text(encoding="utf-8"))
except (OSError, json.JSONDecodeError):
    print("Status         waiting for atomic monitor snapshot")
    raise SystemExit
live = value.get("live", {})
rates = value.get("rates_hz", {})
gnss = value.get("gnss", {})
gga = gnss.get("gga", {})
ths = gnss.get("ths", {})
corrections = value.get("corrections", {})
peaks = value.get("provisional_peaks", {})

def show(number, digits=3):
    return "unknown" if number is None or not math.isfinite(float(number)) else f"{float(number):.{digits}f}"

print(f"State          {'READY' if value.get('ready') else value.get('phase', 'WAITING')}")
print(f"IMU            {show(rates.get('imu'), 1)} Hz")
print(f"Chassis        {show(rates.get('velocity'), 1)} Hz / telemetry_only")
if value.get("mode") == "manual_model":
    print(f"LiDAR raw      {show(rates.get('lidar'), 1)} Hz")
    print(f"Chassis trace  {show(rates.get('chassis_trace'), 1)} Hz / schema-valid serial RX")
    trace = value.get("chassis_trace", {})
    print(f"Last serial RX PWM={trace.get('esc_pwm_us', 'unknown')} us  action={trace.get('esc_action', 'unknown')}  bits={trace.get('status_bits', 'unknown')}")
    esc_valid = value.get("esc_feedback_valid", False)
    esc_reasons = ", ".join(value.get("esc_feedback_reasons", []))
    print(f"ESC feedback   {'valid' if esc_valid else 'INVALID'}" + (f" / {esc_reasons}" if esc_reasons else ""))
else:
    print(f"RTK            quality={gga.get('quality', 'unknown')} diff_age={gga.get('differential_age_sec', 'unknown')}")
    print(f"THS            mode={ths.get('mode', 'unknown')} heading={ths.get('heading_true_deg', 'unknown')}")
    print(f"RTCM           {corrections.get('message', 'not observed')}")
if value.get("mode") == "manual_model":
    print(f"Baseline       {'captured (frozen for provisional display)' if value.get('recorded_baseline') else 'keep vehicle stationary'}")
    if value.get("phase") == "RECORDING":
        print(f"Recorder       required subscriptions={'observed' if value.get('recorder_subscriptions_ready') else 'waiting'}; storage={value.get('storage_bytes_observed', 0)} bytes")
        print("Persistence    topic counts unverified until recorder closes")
else:
    print(f"Baseline       {'complete' if value.get('baseline') else 'keep vehicle stationary'}")
print()
if value.get("mode") == "manual_model":
    print(f"ESC wheel ref  {show(live.get('speed_mps'))} m/s (not ground speed)")
    print(f"Provisional IMU ax={show(live.get('longitudinal_acceleration_mps2'))}  ay={show(live.get('lateral_acceleration_mps2'))} m/s²")
    print("               static baseline only; not calibrated ground acceleration")
    print("Offline report applies attitude, gravity and lever-arm correction.")
else:
    print(f"Speed          {show(live.get('speed_mps'))} m/s")
    print(f"Acceleration   ax={show(live.get('longitudinal_acceleration_mps2'))}  ay={show(live.get('lateral_acceleration_mps2'))} m/s²")
print(f"Steering       {show(live.get('steering_rad'))} rad (PWM estimate)")
print(f"Yaw rate       {show(live.get('heading_rate_radps'))} rad/s (adapter kinematic)")
print(f"Battery        {show(live.get('battery_voltage_v'))} V")
if value.get("mode") == "manual_model":
    print(f"Provisional peaks ESC wheel={show(peaks.get('maximum_absolute_speed_mps'))} m/s  static-baseline IMU={show(peaks.get('maximum_longitudinal_acceleration_mps2'))} m/s²")
else:
    print(f"Live peaks     speed={show(peaks.get('maximum_absolute_speed_mps'))} m/s  accel={show(peaks.get('maximum_longitudinal_acceleration_mps2'))} m/s²")
if value.get("mode") == "manual_model" and value.get("phase") == "RECORDING":
    warnings = value.get("capture_warnings", [])
    if warnings:
        print("Data warnings  " + ", ".join(warnings[:5]) + "; raw recording continues")
reasons = value.get("readiness_reasons", [])
if reasons and not value.get("phase") == "RECORDING":
    print()
    print("Waiting on     " + ", ".join(reasons[:5]))
PY
  else
    printf 'Status         waiting for first monitor snapshot\n'
  fi
  printf '\nQ never sends brake or any other vehicle command.\n'
  if [[ "${MODE}" == "manual_model" ]]; then
    printf '从低速分档：直行加速、保持、松油滑行、刹车分开记录；再做左右稳定转弯。\n'
    printf '只前进和刹车，逐档增加速度；不要一次冲极速。先用遥控器停车，再按 Q。\n'
  elif [[ "${phase}" == "READY" || "${phase}" == "RECORDING" ]]; then
    printf '测试建议（自由顺序，无动作考核）：\n'
    printf '  1. 直线全油门加速到计划使用的最高车速，再以最大可控制动力停车；重复 3–5 次。\n'
    printf '  2. 补做低、中、高起始车速的制动；每次完全停车后再开始。\n'
    printf '  3. 从约 0.3 m/s 开始，逐档稳定车速并缓慢增加转向；左右分别重复。\n'
    printf '     每约 0.5 m/s 一档，保留数秒稳定转弯；出现明显推头/甩尾即减速。\n'
    printf '  4. 在有余量的左右转弯中分别逐步加速、制动，并在不同速度重复。\n'
    printf '     只有直线加减速和匀速绕圈，无法提供组合工况 GGV 数据。\n'
    printf '  不要求故意打滑或一次冲到极速；软件不判断是否按动作清单驾驶。\n'
    printf '  使用封闭空旷场地并留足停车距离；Q 只结束记录，不会刹车。\n'
  fi
  if [[ "${phase}" == "READY" ]]; then
    printf '[S] start continuous recording    [Q] cancel\n'
  elif [[ "${phase}" == "RECORDING" ]]; then
    printf '[Q] finish recording and analyze\n'
  elif [[ "${phase}" == "POST_S_BASELINE" ]]; then
    printf 'Rosbag is active. Keep the vehicle stationary for the recorded zero baseline.\n'
    printf '[Q] finish early and preserve the partial bag\n'
  else
    printf '[Q] cancel\n'
  fi
}

while true; do
  process_identity_matches launch || fail "measurement launch exited; see ${SESSION_DIR}/logs/launch.log"
  process_identity_matches monitor || fail "measurement monitor exited; see ${SESSION_DIR}/logs/monitor.log"
  if status_ready; then
    render_status READY
  else
    render_status WAITING_FOR_READY
  fi
  if IFS= read -r -s -n 1 -t 0.5 choice; then
    case "${choice}" in
      [qQ])
        python3 - "${SESSION_DIR}/manifests/session_manifest.json" <<'PY'
import json
import sys
from datetime import datetime
from pathlib import Path
path = Path(sys.argv[1]); value = json.loads(path.read_text())
value["status"] = "CANCELLED_BEFORE_RECORDING"
value["finalized_at"] = datetime.now().astimezone().isoformat(timespec="seconds")
path.write_text(json.dumps(value, indent=2, sort_keys=True) + "\n")
PY
        FINALIZED="true"
        printf '\nCancelled before S; no rosbag was created.\n'
        exit 0
        ;;
      [sS])
        status_ready && break
        ;;
    esac
  fi
done

publish_latest_capabilities() {
  [[ "${MODE}" == "vehicle_dynamics" ]] || return 0
  python3 - "${CAMPAIGN_ROOT}/latest_vehicle_capabilities.json" "$1" "${SESSION_DIR}" <<'PY'
import json
import os
from pathlib import Path
import sys
import tempfile
destination, state, episode = Path(sys.argv[1]), sys.argv[2], Path(sys.argv[3])
content = ((episode / "vehicle_capabilities.json").read_bytes() if state == "COMPLETE"
           else (json.dumps({"schema_version": 2, "kind": "measured_ggv", "status": state,
                             "source_episode": {"session_id": episode.name}})+"\n").encode())
descriptor, temporary = tempfile.mkstemp(prefix=".capabilities-", dir=destination.parent)
try:
    with os.fdopen(descriptor, "wb") as stream:
        stream.write(content)
        stream.flush()
        os.fsync(stream.fileno())
    os.replace(temporary, destination)
finally:
    if os.path.exists(temporary):
        os.unlink(temporary)
PY
}
# Once a new measurement is authorized, old evidence must not remain active
# if recording, sealing or analysis subsequently fails or is interrupted.
publish_latest_capabilities RECORDING_IN_PROGRESS || fail "cannot invalidate previous GGV result"
BAG_DIR="${SESSION_DIR}/raw/rosbag2"
RECORDER_COMMAND=(
  ros2 bag record
  --storage sqlite3
  --output "${BAG_DIR}"
  --max-bag-size "${SPLIT_BYTES}"
  --max-cache-size "${CACHE_BYTES}"
  --compression-mode none
  --qos-profile-overrides-path "${INSTALLED_QOS}"
  "${TOPICS[@]}"
)
printf '%q ' "${RECORDER_COMMAND[@]}" >"${SESSION_DIR}/manifests/record_command.txt"
printf '\n' >>"${SESSION_DIR}/manifests/record_command.txt"
start_owned "recorder" "${SESSION_DIR}/logs/recorder.log" "${RECORDER_COMMAND[@]}"
date --iso-8601=seconds >"${RECORDING_MARKER}"
python3 - "${SESSION_DIR}/manifests/session_manifest.json" <<'PY'
import json
import sys
from pathlib import Path
path = Path(sys.argv[1]); value = json.loads(path.read_text())
value["status"] = "RECORDING"
path.write_text(json.dumps(value, indent=2, sort_keys=True) + "\n")
PY

STOP_REASON=""
BASELINE_DEADLINE=$(( $(date +%s) + POST_START_BASELINE_SECONDS ))
while (( $(date +%s) < BASELINE_DEADLINE )) || { [[ "${MODE}" == "manual_model" ]] && ! manual_status baseline; }; do
  process_identity_matches recorder || { STOP_REASON="recorder_exit"; break; }
  process_identity_matches launch || { STOP_REASON="launch_exit"; break; }
  process_identity_matches monitor || { STOP_REASON="monitor_exit"; break; }
  if [[ "${MODE}" == "manual_model" ]] && ! manual_status healthy; then
    STOP_REASON="capture_health_fault"
    break
  fi
  render_status POST_S_BASELINE
  if IFS= read -r -s -n 1 -t 0.5 choice && [[ "${choice}" =~ ^[qQ]$ ]]; then
    STOP_REASON="operator_q_during_recorded_baseline"
    break
  fi
done

while [[ -z "${STOP_REASON}" ]] && process_identity_matches recorder; do
  process_identity_matches launch || { STOP_REASON="launch_exit"; break; }
  process_identity_matches monitor || { STOP_REASON="monitor_exit"; break; }
  if [[ "${MODE}" == "manual_model" ]] && ! manual_status healthy; then
    STOP_REASON="capture_health_fault"
    break
  fi
  render_status RECORDING
  if IFS= read -r -s -n 1 -t 0.5 choice && [[ "${choice}" =~ ^[qQ]$ ]]; then
    STOP_REASON="operator_q"
    break
  fi
  CURRENT_AVAILABLE_BYTES="$(df --output=avail -B1 "${AUTOTUNE_ROOT}" | tail -n 1 | tr -d ' ')"
  if [[ ! "${CURRENT_AVAILABLE_BYTES}" =~ ^[0-9]+$ ]] || (( CURRENT_AVAILABLE_BYTES <= RESERVED_FREE_BYTES )); then
    STOP_REASON="disk_reserve"
    break
  fi
done
[[ -n "${STOP_REASON}" ]] || STOP_REASON="recorder_exit"
if [[ "${MODE}" == "manual_model" ]]; then
  STOP_REASON="$(manual_stop_reason "${STOP_REASON}")"
fi

printf '\033[H\033[2JRecording ended: %s. Stop the car using the remote; software sends no brake.\n' "${STOP_REASON}"
printf 'Stopping the owned recorder and flushing the bag...\n'
stop_owned recorder INT 30
stop_owned monitor INT 10
stop_owned launch INT 15
ros2 bag info "${BAG_DIR}" >"${SESSION_DIR}/quality/rosbag_info.txt" 2>&1 ||
  printf '%s\n' 'ros2 bag info failed' >"${SESSION_DIR}/quality/rosbag_info_failed.txt"
if [[ ! -s "${BAG_DIR}/metadata.yaml" ]]; then
  if [[ "${MODE}" == "manual_model" ]]; then
    case "${STOP_REASON}" in operator_q*) STOP_REASON="recorder_metadata_missing" ;; esac
    manual_recording_interrupted 1
    FINALIZED="true"
  fi
  fail "rosbag did not seal metadata.yaml; raw evidence retained, recovery required"
fi
if [[ "${MODE}" == "manual_model" ]]; then
  # The owned recorder is CLOSED above. Only now may SQLite readers inspect it.
  RECORDING_STOP_REASON="${STOP_REASON}"
  STOP_REASON="recorder_postclose_verification_failed"
  python3 - "${SESSION_DIR}" "${SESSION_DIR}/manifests/config_snapshot/${CONFIG_BASENAME}" <<'PY'
import json,sqlite3,sys,yaml
from pathlib import Path
episode = Path(sys.argv[1]); config = yaml.safe_load(Path(sys.argv[2]).read_text())
required = {config["topics"][k] for k in ("lidar", "imu", "chassis")} | {"/tf_static"}
counts = {}
for path in sorted((episode / "raw/rosbag2").glob("*.db3")):
    with sqlite3.connect(path.as_uri() + "?mode=ro", uri=True, timeout=1.0) as connection:
        for name, count in connection.execute("SELECT t.name,COUNT(m.id) FROM topics t LEFT JOIN messages m ON t.id=m.topic_id GROUP BY t.id"):
            counts[name] = counts.get(name, 0) + count
result = dict(status="VERIFIED_AFTER_RECORDER_CLOSED", counts=counts,
              required_topics_with_messages=all(counts.get(t, 0) > 0 for t in required),
              missing_required_topics=sorted(t for t in required if not counts.get(t, 0)))
(episode / "quality/recording_topics.json").write_text(json.dumps(result, indent=2, sort_keys=True) + "\n")
PY
  STOP_REASON="${RECORDING_STOP_REASON}"
fi
(
  cd "${SESSION_DIR}"
  find raw -type f -print0 | sort -z | xargs -0 sha256sum
) >"${SESSION_DIR}/manifests/raw_sha256.txt"
date --iso-8601=seconds >"${SESSION_DIR}/manifests/recording_stopped_at.txt"

if [[ "${MODE}" == "manual_model" ]]; then
  export STOP_REASON
  python3 - "${SESSION_DIR}/manifests/session_manifest.json" <<'PY'
import json,os,sys
from pathlib import Path
path = Path(sys.argv[1]); value = json.loads(path.read_text())
value.update(status="SEALED", stop_reason=os.environ["STOP_REASON"], analysis_status="PENDING")
payload = json.dumps(value, indent=2, sort_keys=True) + "\n"
path.write_text(payload)
# Analysis binds to this write-once recording snapshot. The session manifest
# remains mutable for the subsequent analysis lifecycle and finalization.
seal = path.with_name("recording_seal.json")
with seal.open("x", encoding="utf-8") as stream:
    stream.write(payload)
import hashlib
seal_hash = hashlib.sha256(seal.read_bytes()).hexdigest()
with path.with_name("recording_seal_sha256.txt").open("x", encoding="utf-8") as stream:
    stream.write(f"{seal_hash}  manifests/recording_seal.json\n")
PY
  set +e
  run_manual_analysis
  set -e
  if (( ANALYSIS_RESULT == 0 || ANALYSIS_RESULT == 2 )); then
    for artifact in analysis/summary.json analysis/report.html; do
      [[ -s "${SESSION_DIR}/${artifact}" ]] || ANALYSIS_RESULT=66
    done
  fi
  if (( ANALYSIS_RESULT == 2 )); then
    printf 'offline report has degraded evidence; see analysis/report.html\n' >"${SESSION_DIR}/quality/analysis_degraded.txt"
  elif (( ANALYSIS_RESULT != 0 )); then
    printf 'offline analysis failed: %s\n' "${ANALYSIS_RESULT}" >"${SESSION_DIR}/quality/analysis_failed.txt"
  fi
else
set +e
python3 -B "${ANALYZER}" analyze \
  "${SESSION_DIR}" \
  --config "${SESSION_DIR}/manifests/config_snapshot/${CONFIG_BASENAME}" \
  >"${SESSION_DIR}/logs/analysis.log" 2>&1
ANALYSIS_RESULT=$?
set -e
if (( ANALYSIS_RESULT == 0 )); then
  for required_artifact in \
    summary.json \
    report.html \
    telemetry.png \
    gg_diagram.png \
    ggv_diagram.png \
    trajectory.png \
    profile_candidate.yaml \
    vehicle_capabilities.json
  do
    if [[ ! -s "${SESSION_DIR}/${required_artifact}" ]]; then
      printf 'required analysis artifact is missing or empty: %s\n' \
        "${required_artifact}" >>"${SESSION_DIR}/logs/analysis.log"
      ANALYSIS_RESULT=66
    fi
  done
fi
if (( ANALYSIS_RESULT == 0 )); then
  # Each Episode retains its own file. Atomically publish the latest measurement,
  # including incomplete coverage, so planning cannot silently reuse stale data.
  if [[ "${STOP_REASON}" == "operator_q" ]]; then
    publish_latest_capabilities COMPLETE || fail "cannot publish the latest GGV result"
  else
    publish_latest_capabilities RECORDING_FAULT || fail "cannot record interrupted GGV measurement"
  fi
fi
if (( ANALYSIS_RESULT != 0 )); then
  publish_latest_capabilities ANALYSIS_FAILED || fail "cannot record failed GGV analysis"
  printf '%s\n' "offline analysis failed with code ${ANALYSIS_RESULT}" >"${SESSION_DIR}/quality/analysis_failed.txt"
fi

fi

export STOP_REASON ANALYSIS_RESULT
python3 - "${SESSION_DIR}/manifests/session_manifest.json" <<'PY'
import json
import os
import sys
from datetime import datetime
from pathlib import Path
path = Path(sys.argv[1]); value = json.loads(path.read_text())
value["status"] = "SEALED" if os.environ["ANALYSIS_RESULT"] == "0" else "SEALED_ANALYSIS_FAILED"
if os.environ["MODE"] == "manual_model":
    value["status"] = "SEALED"
    value["analysis_exit_code"] = int(os.environ["ANALYSIS_RESULT"])
    value["analysis_status"] = {"0": "QUALIFIED_WINDOWS", "2": "DEGRADED"}.get(os.environ["ANALYSIS_RESULT"], "FAILED")
value["stop_reason"] = os.environ["STOP_REASON"]
value["finalized_at"] = datetime.now().astimezone().isoformat(timespec="seconds")
path.write_text(json.dumps(value, indent=2, sort_keys=True) + "\n")
PY
(
  cd "${SESSION_DIR}"
  find . -maxdepth 1 -type f -print0 | sort -z | xargs -0 -r sha256sum
  if [[ "${MODE}" == "manual_model" && -d analysis ]]; then
    find analysis -type f -print0 | sort -z | xargs -0 -r sha256sum
  fi
) >"${SESSION_DIR}/manifests/report_sha256.txt"
FINALIZED="true"

printf '\033[H\033[2JVehicle Dynamics Measurement complete\n\n'
printf 'Episode       %s\n' "${SESSION_DIR}"
printf 'Stop reason   %s\n' "${STOP_REASON}"
printf 'Raw bag       %s\n' "${BAG_DIR}"
if [[ "${MODE}" == "manual_model" ]]; then
  case "${ANALYSIS_RESULT}" in
    0) printf '离线分析完成：存在合格观测窗口；不代表建模工况已完整覆盖。\n' ;;
    2) printf '离线分析完成：DEGRADED（证据或覆盖不足），请查看报告。\n' ;;
    *) printf '离线分析失败（退出码 %s）；原始数据保留，请查看分析日志。\n' "${ANALYSIS_RESULT}" ;;
  esac
  if [[ -s "${SESSION_DIR}/analysis/report.html" ]]; then
    printf '报告：%s\n' "${SESSION_DIR}/analysis/report.html"
  fi
  printf '分析日志：%s\n' "${SESSION_DIR}/logs/analysis.log"
elif (( ANALYSIS_RESULT == 0 )); then
  printf 'Summary       %s\n' "${SESSION_DIR}/summary.json"
  printf 'Report        %s\n' "${SESSION_DIR}/report.html"
  printf '规划能力文件  %s\n' "${SESSION_DIR}/vehicle_capabilities.json"
  printf '车辆能力记录    %s\n' "${CAMPAIGN_ROOT}/latest_vehicle_capabilities.json"
  python3 - "${SESSION_DIR}/vehicle_capabilities.json" <<'PY'
import json
from pathlib import Path
import sys
value = json.loads(Path(sys.argv[1]).read_text())
print(f"GGV 状态     {value['status']}")
print(f"连续覆盖车速  0–{value['planning_max_speed_mps']:.2f} m/s")
if value["missing_coverage"]:
    print("未覆盖的数据段（下次完整测试时补足；不是操作判定）：")
    for item in value["missing_coverage"][:16]:
        print("  " + item)
PY
  printf 'Candidate     %s (evidence only; manual review required)\n' \
    "${SESSION_DIR}/profile_candidate.yaml"
  printf 'Plots         telemetry.png / gg_diagram.png / ggv_diagram.png / trajectory.png\n'
else
  printf 'Analysis      FAILED; raw bag and logs are preserved\n'
  printf 'Log           %s\n' "${SESSION_DIR}/logs/analysis.log"
fi
[[ "${STOP_REASON}" == "operator_q" ]] || fail "measurement ended with ${STOP_REASON}; bag and reports preserved"
printf '\nPress Q to return to the Autoracer RC menu.\n'
while IFS= read -r -s -n 1 choice; do
  [[ "${choice}" =~ ^[qQ]$ ]] && break
done
if [[ "${MODE}" == "manual_model" && "${ANALYSIS_RESULT}" == "2" ]]; then
  exit 0  # Degraded evidence is a sealed report, not a failed recording.
fi
exit "${ANALYSIS_RESULT}"
