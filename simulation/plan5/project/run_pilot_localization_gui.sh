#!/usr/bin/env bash
set -euo pipefail

PROJECT_DIR="/opt/ipg/carmaker/linux64-15.1/SimProject_TianmenRace"
ROOT_DIR="/opt/ipg/carmaker/linux64-15.1"
AUTORACER_DIR="${ROOT_DIR}/autoracer_hooke"
AUTORACER_VENDOR_DIR="${AUTORACER_DIR}/vendor_ws"
AUTORACER_MODE="${PILOT_GUI_MODE:-localization}"
SENSOR_INPUT_MODE="${PILOT_GUI_SENSOR_INPUT_MODE:-hooke_normalized}"
MAP_PATH="${PILOT_GUI_MAP_PATH:-${AUTORACER_DIR}/maps/urbanroad_route271_20260710}"
COURSE_PATH="${PILOT_GUI_COURSE_PATH:-${AUTORACER_DIR}/courses/urbanroad_route271_unlimited}"
VEHICLE_INFO_PARAM_FILE="${PILOT_GUI_VEHICLE_INFO_PARAM_FILE:-${PROJECT_DIR}/Data/Config/AutoracerRaceVehicleInfo.param.yaml}"
SENSOR_EXTRINSICS_FILE="${PILOT_GUI_SENSOR_EXTRINSICS_FILE:-${AUTORACER_DIR}/src/platform/hooke2/hooke2_description/config/sensor_extrinsics.yaml}"
TESTRUN="${PILOT_GUI_TESTRUN:-AutoracerCollection_UrbanRoad}"
GUI_CONFIG="${PROJECT_DIR}/Data/Config/GUI"
GPU_CONFIG_NAME="GPUConfiguration_PilotLegacyMovieEGL"
GPU_CONFIG_FILE="${PROJECT_DIR}/Data/Config/${GPU_CONFIG_NAME}"
LIDAR_PROFILE="${PILOT_GUI_LIDAR_PROFILE:-${PROJECT_DIR}/Data/Sensor/LidarRSI_Pandar40}"
NDT_PARAM_FILE="${CM_LOCALIZATION_NDT_PARAM_PATH:-${AUTORACER_DIR}/src/core/autoracer_localization/config/pilot_compatible/ndt_scan_matcher/ndt_scan_matcher.param.yaml}"
RUNTIME_SENSOR_CONTRACT="${PILOT_GUI_RUNTIME_SENSOR_CONTRACT:-}"
AUTORUN_TCL="${PILOT_GUI_AUTORUN_TCL:-${PROJECT_DIR}/Data/Script/AutoRunPilotLocalizationVisible.tcl}"
HOOKE2_SENSING_WRAPPER="${PROJECT_DIR}/tools/carmaker_hooke2_sensing.launch.py"
CM_OFFICE="/opt/ipg/bin/CM_Office-15.1"
RUN_ROOT="${PILOT_GUI_RUN_ROOT:-/tmp/carmaker_pilot_online_gui}"
RUN_ID="$(date +%Y%m%d_%H%M%S)"
RUN_DIR="${RUN_ROOT}/${RUN_ID}"
LAUNCH_LOG="${RUN_DIR}/launcher.log"
ROS_LAUNCH_LOG="${RUN_DIR}/autoracer_launch.log"
STATUS_FILE="${RUN_DIR}/runtime_status.txt"
LOCK_DIR="/tmp/carmaker_pilot_online_gui.lock.d"

TACCEL="${PILOT_GUI_TACCEL:-1}"
if [[ "${AUTORACER_MODE}" == "planning_shadow" || "${AUTORACER_MODE}" == "race" ]]; then
    TSTOP="${PILOT_GUI_TSTOP_SEC:-3600}"
else
    TSTOP="${PILOT_GUI_TSTOP_SEC:-1350}"
fi
STARTUP_TIMEOUT_SEC="${PILOT_GUI_STARTUP_TIMEOUT_SEC:-120}"
RUNTIME_TOPIC_TIMEOUT_SEC="${PILOT_GUI_RUNTIME_TOPIC_TIMEOUT_SEC:-90}"
RUNTIME_TOPIC_MONITOR="${PILOT_GUI_RUNTIME_TOPIC_MONITOR:-1}"
MANUAL_START="${PILOT_GUI_MANUAL_START:-0}"
GUI_START_GATE="${CM_RC_GUI_START_GATE:-0}"
EAGER_CM_OFFICE="${PILOT_GUI_EAGER_CM_OFFICE:-0}"
RUNTIME_PROBE_OUTPUT="${PILOT_GUI_RUNTIME_PROBE_OUTPUT:-}"
RUNTIME_PROBE_SIM_DURATION="${PILOT_GUI_RUNTIME_PROBE_SIM_DURATION_SEC:-60}"
RUNTIME_PROBE_WALL_TIMEOUT="${PILOT_GUI_RUNTIME_PROBE_WALL_TIMEOUT_SEC:-180}"
RUNTIME_PROBE_CLOCK_STALL_TIMEOUT="${PILOT_GUI_RUNTIME_PROBE_CLOCK_STALL_TIMEOUT_SEC:-0}"
RUNTIME_PROBE_CLOCK_STALL_MIN_SIM_DURATION="${PILOT_GUI_RUNTIME_PROBE_CLOCK_STALL_MIN_SIM_DURATION_SEC:-0}"
RUNTIME_PROBE_COMPACT="${PILOT_GUI_RUNTIME_PROBE_COMPACT:-1}"
RUNTIME_PROBE_POINTCLOUD="${PILOT_GUI_RUNTIME_PROBE_POINTCLOUD:-1}"
RUNTIME_PROBE_SCRIPT="${PILOT_GUI_RUNTIME_PROBE_SCRIPT:-${PROJECT_DIR}/tools/localization_viz_runtime_probe.py}"
EXIT_AFTER_RUNTIME_PROBE="${PILOT_GUI_EXIT_AFTER_RUNTIME_PROBE:-0}"
RACE_DIAGNOSTIC_TRACE="${PILOT_GUI_RACE_DIAGNOSTIC_TRACE:-0}"
RACE_DIAGNOSTIC_TRACE_PERIOD_SEC="${PILOT_GUI_RACE_DIAGNOSTIC_TRACE_PERIOD_SEC:-0.1}"
RACE_MAX_SPEED_MPS="${PILOT_GUI_RACE_MAX_SPEED_MPS:-100.0}"
RACE_MAX_ACCEL_MPS2="${PILOT_GUI_RACE_MAX_ACCEL_MPS2:-0.8}"
RACE_MAX_DECEL_MPS2="${PILOT_GUI_RACE_MAX_DECEL_MPS2:--1.5}"
RACE_LOOKAHEAD_DISTANCE_M="${PILOT_GUI_RACE_LOOKAHEAD_DISTANCE_M:-40.0}"
RACE_VEHICLE_MAX_ACCEL_MPS2="${PILOT_GUI_RACE_VEHICLE_MAX_ACCEL_MPS2:-2.0}"
RACE_FULL_GAS_ACCEL_MPS2="${PILOT_GUI_RACE_FULL_GAS_ACCEL_MPS2:-8.0}"
RACE_FULL_BRAKE_DECEL_MPS2="${PILOT_GUI_RACE_FULL_BRAKE_DECEL_MPS2:-4.0}"
RACE_BRAKE_RESERVE_KNEE_MPS2="${PILOT_GUI_RACE_BRAKE_RESERVE_KNEE_MPS2:-4.0}"
RACE_MAX_COMBINED_ACCEL_MPS2="${PILOT_GUI_RACE_MAX_COMBINED_ACCEL_MPS2:-0.0}"
RACE_STEERING_RATIO="${PILOT_GUI_RACE_STEERING_RATIO:-16.70}"
RACE_GATE_PARAM_FILE="${PILOT_GUI_RACE_GATE_PARAM_FILE:-${AUTORACER_DIR}/src/core/autoracer_safety/config/race/vehicle_cmd_gate.safe.param.yaml}"
RACE_CONTROL_PARAM_FILE="${PILOT_GUI_RACE_CONTROL_PARAM_FILE:-${AUTORACER_DIR}/src/core/autoracer_control/config/race_controller.param.yaml}"
MODE="full"

case "${AUTORACER_MODE}" in
    localization|planning_shadow|race) ;;
    *)
        echo "Unsupported PILOT_GUI_MODE: ${AUTORACER_MODE}" >&2
        exit 2
        ;;
esac
case "${SENSOR_INPUT_MODE}" in
    hooke_normalized|rc_canonical) ;;
    *)
        echo "Unsupported PILOT_GUI_SENSOR_INPUT_MODE: ${SENSOR_INPUT_MODE}" >&2
        exit 2
        ;;
esac

if [[ $# -gt 0 ]]; then
    case "$1" in
        --smoke)
            MODE="smoke"
            TSTOP="${2:-75}"
            ;;
        *)
            echo "Usage: $0 [--smoke [seconds]]" >&2
            exit 2
            ;;
    esac
fi

mkdir -p "${RUN_DIR}/ros"
ln -sfn "${RUN_DIR}" "${RUN_ROOT}/latest"
exec >>"${LAUNCH_LOG}" 2>&1
echo "bootstrap=$(date --iso-8601=seconds) pid=$$"
trap 'early_status=$?; echo "early_exit_status=${early_status}"; rm -f "${LOCK_DIR}/pid"; rmdir "${LOCK_DIR}" 2>/dev/null || true; exit "${early_status}"' EXIT

notify_error() {
    local message="$1"
    notify-send "CarMaker online localization" "${message}" >/dev/null 2>&1 || true
}

notify_info() {
    local message="$1"
    notify-send "CarMaker online localization" "${message}" >/dev/null 2>&1 || true
}

fail() {
    echo "ERROR: $*" >&2
    notify_error "$*"
    exit 1
}

if ! mkdir "${LOCK_DIR}" 2>/dev/null; then
    lock_pid="$(cat "${LOCK_DIR}/pid" 2>/dev/null || true)"
    if [[ -n "${lock_pid}" ]] && kill -0 "${lock_pid}" >/dev/null 2>&1; then
        fail "Another online localization launcher is already running."
    fi
    rm -f "${LOCK_DIR}/pid"
    rmdir "${LOCK_DIR}" 2>/dev/null || fail "Unable to clear stale launcher lock: ${LOCK_DIR}"
    mkdir "${LOCK_DIR}" || fail "Unable to create launcher lock: ${LOCK_DIR}"
fi
printf '%s\n' "$$" >"${LOCK_DIR}/pid"

if [[ ! "${TACCEL}" =~ ^[0-9]+([.][0-9]+)?$ ]]; then
    fail "Invalid PILOT_GUI_TACCEL: ${TACCEL}"
fi
if [[ ! "${TSTOP}" =~ ^[0-9]+([.][0-9]+)?$ ]]; then
    fail "Invalid PILOT_GUI_TSTOP_SEC: ${TSTOP}"
fi
if [[ ! "${STARTUP_TIMEOUT_SEC}" =~ ^[0-9]+$ ]]; then
    fail "Invalid PILOT_GUI_STARTUP_TIMEOUT_SEC: ${STARTUP_TIMEOUT_SEC}"
fi
if [[ ! "${RUNTIME_TOPIC_TIMEOUT_SEC}" =~ ^[0-9]+$ ]] || \
    ((RUNTIME_TOPIC_TIMEOUT_SEC <= 0)); then
    fail "Invalid PILOT_GUI_RUNTIME_TOPIC_TIMEOUT_SEC: ${RUNTIME_TOPIC_TIMEOUT_SEC}"
fi
if [[ ! "${RUNTIME_PROBE_SIM_DURATION}" =~ ^[0-9]+([.][0-9]+)?$ ]]; then
    fail "Invalid PILOT_GUI_RUNTIME_PROBE_SIM_DURATION_SEC: ${RUNTIME_PROBE_SIM_DURATION}"
fi
if [[ ! "${RACE_STEERING_RATIO}" =~ ^[0-9]+([.][0-9]+)?$ ]] || \
    ! awk -v value="${RACE_STEERING_RATIO}" 'BEGIN { exit !(value >= 5.0 && value <= 30.0) }'; then
    fail "Invalid PILOT_GUI_RACE_STEERING_RATIO: ${RACE_STEERING_RATIO}"
fi
if [[ ! "${RUNTIME_PROBE_WALL_TIMEOUT}" =~ ^[0-9]+([.][0-9]+)?$ ]]; then
    fail "Invalid PILOT_GUI_RUNTIME_PROBE_WALL_TIMEOUT_SEC: ${RUNTIME_PROBE_WALL_TIMEOUT}"
fi
if [[ ! "${RUNTIME_PROBE_CLOCK_STALL_TIMEOUT}" =~ ^[0-9]+([.][0-9]+)?$ ]]; then
    fail "Invalid PILOT_GUI_RUNTIME_PROBE_CLOCK_STALL_TIMEOUT_SEC: ${RUNTIME_PROBE_CLOCK_STALL_TIMEOUT}"
fi
if [[ ! "${RUNTIME_PROBE_CLOCK_STALL_MIN_SIM_DURATION}" =~ ^[0-9]+([.][0-9]+)?$ ]]; then
    fail "Invalid PILOT_GUI_RUNTIME_PROBE_CLOCK_STALL_MIN_SIM_DURATION_SEC: ${RUNTIME_PROBE_CLOCK_STALL_MIN_SIM_DURATION}"
fi
if [[ ! "${RUNTIME_PROBE_COMPACT}" =~ ^[01]$ ]]; then
    fail "Invalid PILOT_GUI_RUNTIME_PROBE_COMPACT: ${RUNTIME_PROBE_COMPACT}"
fi
if [[ ! "${RUNTIME_PROBE_POINTCLOUD}" =~ ^[01]$ ]]; then
    fail "Invalid PILOT_GUI_RUNTIME_PROBE_POINTCLOUD: ${RUNTIME_PROBE_POINTCLOUD}"
fi
if [[ ! "${RUNTIME_TOPIC_MONITOR}" =~ ^[01]$ ]]; then
    fail "Invalid PILOT_GUI_RUNTIME_TOPIC_MONITOR: ${RUNTIME_TOPIC_MONITOR}"
fi
if [[ ! "${MANUAL_START}" =~ ^[01]$ ]]; then
    fail "Invalid PILOT_GUI_MANUAL_START: ${MANUAL_START}"
fi
if [[ ! "${GUI_START_GATE}" =~ ^[01]$ ]]; then
    fail "Invalid CM_RC_GUI_START_GATE: ${GUI_START_GATE}"
fi
if [[ ! "${EAGER_CM_OFFICE}" =~ ^[01]$ ]]; then
    fail "Invalid PILOT_GUI_EAGER_CM_OFFICE: ${EAGER_CM_OFFICE}"
fi
[[ -f "${AUTORUN_TCL}" ]] || fail "Missing CarMaker autorun script: ${AUTORUN_TCL}"
if [[ ! "${EXIT_AFTER_RUNTIME_PROBE}" =~ ^[01]$ ]]; then
    fail "Invalid PILOT_GUI_EXIT_AFTER_RUNTIME_PROBE: ${EXIT_AFTER_RUNTIME_PROBE}"
fi
if [[ "${EXIT_AFTER_RUNTIME_PROBE}" == "1" && -z "${RUNTIME_PROBE_OUTPUT}" ]]; then
    fail "PILOT_GUI_EXIT_AFTER_RUNTIME_PROBE requires PILOT_GUI_RUNTIME_PROBE_OUTPUT"
fi
if [[ -n "${RUNTIME_PROBE_OUTPUT}" && ! -f "${RUNTIME_PROBE_SCRIPT}" ]]; then
    fail "Missing PILOT_GUI_RUNTIME_PROBE_SCRIPT: ${RUNTIME_PROBE_SCRIPT}"
fi
# CarMaker may publish its final clock one scheduler tick below TSTOP.  When
# the probe owns smoke shutdown, leave a deterministic 0.2 s clock margin so
# it can observe its requested duration instead of waiting until wall timeout.
if [[ "${MODE}" == "smoke" && "${EXIT_AFTER_RUNTIME_PROBE}" == "1" ]] && \
    awk -v probe="${RUNTIME_PROBE_SIM_DURATION}" -v stop="${TSTOP}" \
        'BEGIN { exit !(probe >= stop) }'; then
    TSTOP="$(awk -v probe="${RUNTIME_PROBE_SIM_DURATION}" \
        'BEGIN { printf "%.3f", probe + 0.2 }')"
fi
if [[ ! "${RACE_DIAGNOSTIC_TRACE}" =~ ^[01]$ ]]; then
    fail "Invalid PILOT_GUI_RACE_DIAGNOSTIC_TRACE: ${RACE_DIAGNOSTIC_TRACE}"
fi
if [[ ! "${RACE_DIAGNOSTIC_TRACE_PERIOD_SEC}" =~ ^[0-9]+([.][0-9]+)?$ ]] || \
    ! awk -v value="${RACE_DIAGNOSTIC_TRACE_PERIOD_SEC}" \
        'BEGIN { exit !(value >= 0.01 && value <= 1.0) }'; then
    fail "Invalid PILOT_GUI_RACE_DIAGNOSTIC_TRACE_PERIOD_SEC: ${RACE_DIAGNOSTIC_TRACE_PERIOD_SEC}"
fi
if [[ ! "${RACE_MAX_SPEED_MPS}" =~ ^[0-9]+([.][0-9]+)?$ ]] || \
    ! awk -v value="${RACE_MAX_SPEED_MPS}" 'BEGIN { exit !(value > 0.0) }'; then
    fail "Invalid PILOT_GUI_RACE_MAX_SPEED_MPS: ${RACE_MAX_SPEED_MPS}"
fi
if [[ ! "${RACE_MAX_ACCEL_MPS2}" =~ ^[0-9]+([.][0-9]+)?$ ]] || \
    ! awk -v value="${RACE_MAX_ACCEL_MPS2}" 'BEGIN { exit !(value > 0.0) }'; then
    fail "Invalid PILOT_GUI_RACE_MAX_ACCEL_MPS2: ${RACE_MAX_ACCEL_MPS2}"
fi
if [[ ! "${RACE_MAX_DECEL_MPS2}" =~ ^-[0-9]+([.][0-9]+)?$ ]] || \
    ! awk -v value="${RACE_MAX_DECEL_MPS2}" 'BEGIN { exit !(value < 0.0) }'; then
    fail "Invalid PILOT_GUI_RACE_MAX_DECEL_MPS2: ${RACE_MAX_DECEL_MPS2}"
fi
if [[ ! "${RACE_LOOKAHEAD_DISTANCE_M}" =~ ^[0-9]+([.][0-9]+)?$ ]] || \
    ! awk -v value="${RACE_LOOKAHEAD_DISTANCE_M}" 'BEGIN { exit !(value >= 40.0 && value <= 500.0) }'; then
    fail "Invalid PILOT_GUI_RACE_LOOKAHEAD_DISTANCE_M: ${RACE_LOOKAHEAD_DISTANCE_M}"
fi
if [[ ! "${RACE_VEHICLE_MAX_ACCEL_MPS2}" =~ ^[0-9]+([.][0-9]+)?$ ]] || \
    ! awk -v value="${RACE_VEHICLE_MAX_ACCEL_MPS2}" \
        'BEGIN { exit !(value > 0.0 && value <= 8.0) }'; then
    fail "Invalid PILOT_GUI_RACE_VEHICLE_MAX_ACCEL_MPS2: ${RACE_VEHICLE_MAX_ACCEL_MPS2}"
fi
if [[ ! "${RACE_FULL_GAS_ACCEL_MPS2}" =~ ^[0-9]+([.][0-9]+)?$ ]] || \
    ! awk -v value="${RACE_FULL_GAS_ACCEL_MPS2}" \
        'BEGIN { exit !(value > 0.0 && value <= 8.0) }'; then
    fail "Invalid PILOT_GUI_RACE_FULL_GAS_ACCEL_MPS2: ${RACE_FULL_GAS_ACCEL_MPS2}"
fi
if [[ ! "${RACE_FULL_BRAKE_DECEL_MPS2}" =~ ^[0-9]+([.][0-9]+)?$ ]] || \
    ! awk -v value="${RACE_FULL_BRAKE_DECEL_MPS2}" \
        'BEGIN { exit !(value > 0.0 && value <= 20.0) }'; then
    fail "Invalid PILOT_GUI_RACE_FULL_BRAKE_DECEL_MPS2: ${RACE_FULL_BRAKE_DECEL_MPS2}"
fi
if [[ ! "${RACE_BRAKE_RESERVE_KNEE_MPS2}" =~ ^[0-9]+([.][0-9]+)?$ ]] || \
    ! awk -v value="${RACE_BRAKE_RESERVE_KNEE_MPS2}" \
        'BEGIN { exit !(value > 0.0 && value <= 4.0) }'; then
    fail "Invalid PILOT_GUI_RACE_BRAKE_RESERVE_KNEE_MPS2: ${RACE_BRAKE_RESERVE_KNEE_MPS2}"
fi
if [[ ! "${RACE_MAX_COMBINED_ACCEL_MPS2}" =~ ^[0-9]+([.][0-9]+)?$ ]] || \
    ! awk -v value="${RACE_MAX_COMBINED_ACCEL_MPS2}" \
        'BEGIN { exit !(value >= 0.0 && value <= 20.0) }'; then
    fail "Invalid PILOT_GUI_RACE_MAX_COMBINED_ACCEL_MPS2: ${RACE_MAX_COMBINED_ACCEL_MPS2}"
fi
if [[ ! "${CM_SINGLE_TESTRUN_SESSION:-1}" =~ ^[01]$ ]]; then
    fail "Invalid CM_SINGLE_TESTRUN_SESSION: ${CM_SINGLE_TESTRUN_SESSION}"
fi

for required_file in \
    "${CM_OFFICE}" \
    "${AUTORUN_TCL}" \
    "${HOOKE2_SENSING_WRAPPER}" \
    "${GPU_CONFIG_FILE}" \
    "${LIDAR_PROFILE}" \
    "${VEHICLE_INFO_PARAM_FILE}" \
    "${SENSOR_EXTRINSICS_FILE}" \
    "${RACE_GATE_PARAM_FILE}" \
    "${RACE_CONTROL_PARAM_FILE}" \
    "${AUTORACER_VENDOR_DIR}/install/local_setup.bash" \
    "${AUTORACER_DIR}/install/local_setup.bash" \
    "${MAP_PATH}/input_contract.json" \
    "${MAP_PATH}/map_projector_info.yaml" \
    "${MAP_PATH}/pointcloud_map_metadata.yaml" \
    "${PROJECT_DIR}/Data/TestRun/${TESTRUN}"
do
    [[ -e "${required_file}" ]] || fail "Missing required file: ${required_file}"
done
if [[ -n "${RUNTIME_SENSOR_CONTRACT}" && ! -f "${RUNTIME_SENSOR_CONTRACT}" ]]; then
    fail "Missing runtime sensor contract: ${RUNTIME_SENSOR_CONTRACT}"
fi
if [[ "${AUTORACER_MODE}" == "planning_shadow" || "${AUTORACER_MODE}" == "race" ]]; then
    for required_file in \
        "${COURSE_PATH}/manifest.json" \
        "${COURSE_PATH}/course.csv" \
        "${COURSE_PATH}/road_extents.csv"
    do
        [[ -e "${required_file}" ]] || fail "Missing required file: ${required_file}"
    done
fi
if [[ "${AUTORACER_MODE}" == "race" ]]; then
    [[ -e "${PROJECT_DIR}/Data/TestRun/${TESTRUN}.manifest.json" ]] || \
        fail "Missing race TestRun manifest: ${TESTRUN}.manifest.json"
    [[ -e "${COURSE_PATH}/profile_derivation.json" ]] || \
        fail "Missing race course profile derivation evidence"
fi
[[ -x "${CM_OFFICE}" ]] || fail "CM_Office is not executable: ${CM_OFFICE}"

# Derive the simulated GNSS encoder's horizontal origin from the exact map that Autoware loads.
# The installed Autoware map_projection_loader deliberately fixes LocalCartesian origin altitude
# to 0.0, so the bridge must use 0.0 as well for an identity ENU -> GNSS -> ENU round trip.
mapfile -t MAP_PROJECTOR_ORIGIN < <(
    /usr/bin/python3 - "${MAP_PATH}/map_projector_info.yaml" <<'PY'
import math
import sys

import yaml

path = sys.argv[1]
with open(path, encoding="utf-8") as stream:
    data = yaml.safe_load(stream) or {}
if data.get("projector_type") != "LocalCartesian":
    raise SystemExit(f"unsupported projector_type in {path}: {data.get('projector_type')!r}")
origin = data.get("map_origin") or {}
latitude = float(origin["latitude"])
longitude = float(origin["longitude"])
if not math.isfinite(latitude) or not -90.0 <= latitude <= 90.0:
    raise SystemExit(f"invalid map origin latitude in {path}: {latitude!r}")
if not math.isfinite(longitude) or not -180.0 <= longitude <= 180.0:
    raise SystemExit(f"invalid map origin longitude in {path}: {longitude!r}")
print(f"{latitude:.12f}")
print(f"{longitude:.12f}")
PY
)
[[ "${#MAP_PROJECTOR_ORIGIN[@]}" -eq 2 ]] || fail "Unable to read map projector origin"
export CM_MAP_PROJECTOR_ORIGIN_LATITUDE_DEG="${CM_MAP_PROJECTOR_ORIGIN_LATITUDE_DEG:-${MAP_PROJECTOR_ORIGIN[0]}}"
export CM_MAP_PROJECTOR_ORIGIN_LONGITUDE_DEG="${CM_MAP_PROJECTOR_ORIGIN_LONGITUDE_DEG:-${MAP_PROJECTOR_ORIGIN[1]}}"
export CM_MAP_PROJECTOR_ORIGIN_ALTITUDE_M="${CM_MAP_PROJECTOR_ORIGIN_ALTITUDE_M:-0.0}"

export DISPLAY="${DISPLAY:-:0}"
export XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-/run/user/$(id -u)}"
export XAUTHORITY="${XAUTHORITY:-${XDG_RUNTIME_DIR}/gdm/Xauthority}"
export __NV_PRIME_RENDER_OFFLOAD=1
export __GLX_VENDOR_LIBRARY_NAME=nvidia
export __VK_LAYER_NV_optimus=NVIDIA_only
export VK_ICD_FILENAMES="${VK_ICD_FILENAMES:-/usr/share/vulkan/icd.d/nvidia_icd.json}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-85}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
export FASTDDS_BUILTIN_TRANSPORTS="${FASTDDS_BUILTIN_TRANSPORTS:-UDPv4}"
export PYTHONNOUSERSITE=1
export ROS_LOG_DIR="${RUN_DIR}/ros"
unset PYTHONHOME CONDA_PREFIX CONDA_DEFAULT_ENV CONDA_EXE CONDA_PYTHON_EXE CONDA_SHLVL
unset http_proxy https_proxy all_proxy no_proxy HTTP_PROXY HTTPS_PROXY ALL_PROXY NO_PROXY
export PATH="/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin"
export LD_LIBRARY_PATH="/usr/lib/x86_64-linux-gnu:/lib/x86_64-linux-gnu"

if [[ "${SENSOR_INPUT_MODE}" == "rc_canonical" ]]; then
    EXPECTED_SENSOR_SUITE="rc"
    EXPECTED_RUNTIME_LIDAR_FRAME="lidar_top"
else
    EXPECTED_SENSOR_SUITE="hooke"
    EXPECTED_RUNTIME_LIDAR_FRAME="base_link"
fi
export CM_SENSOR_SUITE="${CM_SENSOR_SUITE:-${EXPECTED_SENSOR_SUITE}}"
[[ "${CM_SENSOR_SUITE}" == "${EXPECTED_SENSOR_SUITE}" ]] || \
    fail "Sensor input mode ${SENSOR_INPUT_MODE} requires CM_SENSOR_SUITE=${EXPECTED_SENSOR_SUITE}"
export CM_RUNTIME_LIDAR_FRAME_ID="${CM_RUNTIME_LIDAR_FRAME_ID:-${EXPECTED_RUNTIME_LIDAR_FRAME}}"
[[ "${CM_RUNTIME_LIDAR_FRAME_ID}" == "${EXPECTED_RUNTIME_LIDAR_FRAME}" ]] || \
    fail "Sensor input mode ${SENSOR_INPUT_MODE} requires runtime LiDAR frame ${EXPECTED_RUNTIME_LIDAR_FRAME}"
export CM_LIDAR_MIN_RANGE_M="${CM_LIDAR_MIN_RANGE_M:-0.3}"
export CM_LIDAR_MAX_RANGE_M="${CM_LIDAR_MAX_RANGE_M:-200.0}"
export CM_LIDAR_YAW_DEG="${CM_LIDAR_YAW_DEG:-90.0}"
export CM_LIDAR_POS_BASE_M="${CM_LIDAR_POS_BASE_M:-}"
export CM_LIDAR_RPY_BASE_DEG="${CM_LIDAR_RPY_BASE_DEG:-}"
# The file used to validate the map contract must also be the file consumed by
# User.cpp.  Leaving this empty silently made User.cpp fall back to Pandar40,
# even when PILOT_GUI_LIDAR_PROFILE selected the TM99 Pandar64 calibration.
export CM_LIDAR_BEAM_PROFILE_PATH="${CM_LIDAR_BEAM_PROFILE_PATH:-${LIDAR_PROFILE}}"
# Autoware's online localization crop-box input uses reliable QoS.  Make the
# launch contract explicit instead of depending on an inherited shell value;
# the bridge itself remains configurable for best-effort data collection.
export CM_LIDAR_QOS_RELIABILITY="${CM_LIDAR_QOS_RELIABILITY:-reliable}"
export CM_LIDAR_INTENSITY_SCALE="${CM_LIDAR_INTENSITY_SCALE:-0.03125}"
export CM_LIDAR_STAMP_OFFSET_SEC="${CM_LIDAR_STAMP_OFFSET_SEC:-0.0}"
export CM_LIDAR_FAULT_MODE="${CM_LIDAR_FAULT_MODE:-none}"
export CM_LIDAR_FAULT_TRIGGER="${CM_LIDAR_FAULT_TRIGGER:-sim_time}"
export CM_LIDAR_FAULT_START_SEC="${CM_LIDAR_FAULT_START_SEC:-60.0}"
export CM_LIDAR_FAULT_END_SEC="${CM_LIDAR_FAULT_END_SEC:-75.0}"
export CM_LIDAR_FAULT_START_M="${CM_LIDAR_FAULT_START_M:-150.0}"
export CM_LIDAR_FAULT_END_M="${CM_LIDAR_FAULT_END_M:-200.0}"
export CM_FIXPOSITION_PROFILE="${CM_FIXPOSITION_PROFILE:-pilot_like}"
export CM_MAP_INPUT_FIXPOSITION_PROFILE="${CM_MAP_INPUT_FIXPOSITION_PROFILE:-${CM_FIXPOSITION_PROFILE}}"
export CM_FIXPOSITION_QUALITY_PROFILE_JSON="${CM_FIXPOSITION_QUALITY_PROFILE_JSON:-}"
export CM_FIXPOSITION_NOISE_SEED="${CM_FIXPOSITION_NOISE_SEED:-20260606}"
export CM_LOCALIZATION_USE_GNSS_FUSION="${CM_LOCALIZATION_USE_GNSS_FUSION:-false}"
export CM_LOCALIZATION_EKF_PARAM_PATH="${CM_LOCALIZATION_EKF_PARAM_PATH:-${AUTORACER_DIR}/src/core/autoracer_localization/config/pilot_compatible/ekf_localizer.param.yaml}"
export CM_LOCALIZATION_MODIFIER_PARAM_PATH="${CM_LOCALIZATION_MODIFIER_PARAM_PATH:-${AUTORACER_DIR}/src/core/autoracer_localization/config/pilot_compatible/pose_covariance_modifier.param.yaml}"
export CM_LOCALIZATION_CROP_BOX_PARAM_PATH="${CM_LOCALIZATION_CROP_BOX_PARAM_PATH:-${AUTORACER_DIR}/src/core/autoracer_localization/config/pilot_compatible/ndt_scan_matcher/pointcloud_preprocessor/crop_box_filter_measurement_range.param.yaml}"
export CM_LOCALIZATION_VOXEL_GRID_PARAM_PATH="${CM_LOCALIZATION_VOXEL_GRID_PARAM_PATH:-${AUTORACER_DIR}/src/core/autoracer_localization/config/pilot_compatible/ndt_scan_matcher/pointcloud_preprocessor/voxel_grid_filter.param.yaml}"
# Keep the product default unchanged (-1/non-deterministic), but allow a
# byte-identified validation profile so A/B arms consume the exact same
# timestamp-derived random subset.
export CM_LOCALIZATION_RANDOM_DOWNSAMPLE_PARAM_PATH="${CM_LOCALIZATION_RANDOM_DOWNSAMPLE_PARAM_PATH:-${AUTORACER_DIR}/src/core/autoracer_localization/config/pilot_compatible/ndt_scan_matcher/pointcloud_preprocessor/random_downsample_filter.param.yaml}"
# Optional research/product-candidate overlay containing a byte-identified,
# pristine upstream Autoware EKF.  Both A/B arms must set the same value.  An
# empty value preserves the installed product stack and therefore remains
# backward compatible.
export CM_LOCALIZATION_EKF_OVERLAY_SETUP="${CM_LOCALIZATION_EKF_OVERLAY_SETUP:-}"
export CM_RACE_RUNTIME_PARAM_PATH="${CM_RACE_RUNTIME_PARAM_PATH:-${AUTORACER_DIR}/src/core/autoracer_safety/config/race/race_runtime.safe.param.yaml}"
export CM_FIXPOSITION_PUBLISH_PERIOD_SEC="${CM_FIXPOSITION_PUBLISH_PERIOD_SEC:-0.01}"
# The INS/IMU stream remains at 100 Hz. GNSS position fixes are intentionally
# admitted at 10 Hz so temporally correlated receiver solutions are not
# counted as 100 independent position measurements per second.
export CM_FIXPOSITION_POSITION_PUBLISH_PERIOD_SEC="${CM_FIXPOSITION_POSITION_PUBLISH_PERIOD_SEC:-0.10}"
export CM_FIXPOSITION_X_SIGMA_M="${CM_FIXPOSITION_X_SIGMA_M:-0.04133470640981919}"
export CM_FIXPOSITION_Y_SIGMA_M="${CM_FIXPOSITION_Y_SIGMA_M:-0.05684751874344688}"
export CM_FIXPOSITION_YAW_SIGMA_RAD="${CM_FIXPOSITION_YAW_SIGMA_RAD:-0.09000000357627869}"
export CM_FIXPOSITION_XY_WHITE_SIGMA_M="${CM_FIXPOSITION_XY_WHITE_SIGMA_M:-0.0001}"
export CM_FIXPOSITION_XY_BIAS_SIGMA_M="${CM_FIXPOSITION_XY_BIAS_SIGMA_M:-0.060}"
export CM_FIXPOSITION_YAW_WHITE_SIGMA_RAD="${CM_FIXPOSITION_YAW_WHITE_SIGMA_RAD:-0.00005}"
export CM_FIXPOSITION_YAW_BIAS_SIGMA_RAD="${CM_FIXPOSITION_YAW_BIAS_SIGMA_RAD:-0.012}"
export CM_FIXPOSITION_GAUSS_MARKOV_TAU_SEC="${CM_FIXPOSITION_GAUSS_MARKOV_TAU_SEC:-3600.0}"
export CM_LOCALIZATION_INITIALIZATION_MODE="${CM_LOCALIZATION_INITIALIZATION_MODE:-auto}"
export CM_LOCALIZATION_TRUSTED_GNSS_MIN_STAMP_SEC="${CM_LOCALIZATION_TRUSTED_GNSS_MIN_STAMP_SEC:-10.0}"
export CM_LOCALIZATION_TRUSTED_GNSS_MAX_AGE_SEC="${CM_LOCALIZATION_TRUSTED_GNSS_MAX_AGE_SEC:-0.35}"
export CM_LOCALIZATION_TRUSTED_GNSS_MAX_XY_STD_M="${CM_LOCALIZATION_TRUSTED_GNSS_MAX_XY_STD_M:-0.5}"
export CM_LOCALIZATION_TRUSTED_GNSS_MAX_YAW_STD_DEG="${CM_LOCALIZATION_TRUSTED_GNSS_MAX_YAW_STD_DEG:-5.0}"
export CM_LOCALIZATION_TRUSTED_GNSS_WALL_TIMEOUT_SEC="${CM_LOCALIZATION_TRUSTED_GNSS_WALL_TIMEOUT_SEC:-120.0}"
TRUSTED_GNSS_INITIALIZER="${PROJECT_DIR}/tools/initialize_localization_from_trusted_gnss.py"
case "${CM_LOCALIZATION_INITIALIZATION_MODE}" in
    auto)
        export CM_LOCALIZATION_AUTO_INIT_MIN_STAMP_SEC="${CM_LOCALIZATION_AUTO_INIT_MIN_STAMP_SEC:-6.0}"
        ;;
    trusted_gnss_direct)
        # Disable the periodic global AUTO request.  The dedicated helper below
        # sends exactly one official DIRECT request after a fresh RTK FIX pose
        # and its receiver status pass the frozen gates.
        export CM_LOCALIZATION_AUTO_INIT_MIN_STAMP_SEC=9999.0
        ;;
    *)
        fail "Invalid CM_LOCALIZATION_INITIALIZATION_MODE: ${CM_LOCALIZATION_INITIALIZATION_MODE}"
        ;;
esac
for value in \
    "${CM_LOCALIZATION_TRUSTED_GNSS_MIN_STAMP_SEC}" \
    "${CM_LOCALIZATION_TRUSTED_GNSS_MAX_AGE_SEC}" \
    "${CM_LOCALIZATION_TRUSTED_GNSS_MAX_XY_STD_M}" \
    "${CM_LOCALIZATION_TRUSTED_GNSS_MAX_YAW_STD_DEG}" \
    "${CM_LOCALIZATION_TRUSTED_GNSS_WALL_TIMEOUT_SEC}"; do
    if [[ ! "${value}" =~ ^[0-9]+([.][0-9]+)?$ ]]; then
        fail "Invalid trusted GNSS initialization numeric value: ${value}"
    fi
done
if [[ "${CM_LOCALIZATION_INITIALIZATION_MODE}" == "trusted_gnss_direct" ]]; then
    [[ -f "${TRUSTED_GNSS_INITIALIZER}" ]] || \
        fail "Missing trusted GNSS initializer: ${TRUSTED_GNSS_INITIALIZER}"
fi
export CM_LOCALIZATION_AUTO_RETRY_MAX_ATTEMPTS="${CM_LOCALIZATION_AUTO_RETRY_MAX_ATTEMPTS:-5}"
export CM_LOCALIZATION_AUTO_RETRY_MAX_GNSS_XY_M="${CM_LOCALIZATION_AUTO_RETRY_MAX_GNSS_XY_M:-1.0}"
export CM_LOCALIZATION_AUTO_RETRY_MAX_GNSS_YAW_DEG="${CM_LOCALIZATION_AUTO_RETRY_MAX_GNSS_YAW_DEG:-5.0}"
export CM_LOCALIZATION_AUTO_RETRY_DELAY_SEC="${CM_LOCALIZATION_AUTO_RETRY_DELAY_SEC:-0.2}"
export CM_LOCALIZATION_AUTO_RETRY_INITIALPOSE_TIMEOUT_SEC="${CM_LOCALIZATION_AUTO_RETRY_INITIALPOSE_TIMEOUT_SEC:-3.0}"
if [[ "${AUTORACER_MODE}" == "race" ]]; then
    export CM_HOLD_VEHICLE_UNTIL_LOCALIZATION_INITIALIZED=0
    export CM_IPGDRIVER_SPEED_LIMIT_MPS=0
elif [[ "${AUTORACER_MODE}" == "planning_shadow" ]]; then
    # IPGDriver still owns the vehicle in shadow mode.  Keep it parked until
    # the one-shot localization initialization has completed, otherwise the
    # vehicle can move several metres while NDT is starting and invalidate the
    # initialization consistency gate before planning receives its first pose.
    export CM_HOLD_VEHICLE_UNTIL_LOCALIZATION_INITIALIZED="${CM_HOLD_VEHICLE_UNTIL_LOCALIZATION_INITIALIZED:-1}"
    export CM_IPGDRIVER_SPEED_LIMIT_MPS="${CM_IPGDRIVER_SPEED_LIMIT_MPS:-8.3}"
else
    export CM_HOLD_VEHICLE_UNTIL_LOCALIZATION_INITIALIZED="${CM_HOLD_VEHICLE_UNTIL_LOCALIZATION_INITIALIZED:-1}"
    export CM_IPGDRIVER_SPEED_LIMIT_MPS="${CM_IPGDRIVER_SPEED_LIMIT_MPS:-8.3}"
fi
export CM_LOCALIZATION_HOLD_MAX_SEC="${CM_LOCALIZATION_HOLD_MAX_SEC:-25.0}"
export CM_LOCALIZATION_VIZ_ENABLED="${CM_LOCALIZATION_VIZ_ENABLED:-1}"
export CM_LOCALIZATION_VIZ_STALE_SEC="${CM_LOCALIZATION_VIZ_STALE_SEC:-0.2}"
export CM_LOCALIZATION_VIZ_GT_MATCH_MAX_SEC="${CM_LOCALIZATION_VIZ_GT_MATCH_MAX_SEC:-0.05}"
export CM_SINGLE_TESTRUN_SESSION="${CM_SINGLE_TESTRUN_SESSION:-1}"
export CM_VEHICLE_STATUS_PUBLISH_PERIOD_SEC="${CM_VEHICLE_STATUS_PUBLISH_PERIOD_SEC:-0.05}"
export CM_GROUND_TRUTH_PUBLISH_PERIOD_SEC="${CM_GROUND_TRUTH_PUBLISH_PERIOD_SEC:-0.01}"
export CM_MAP_BUILD_IPGDRIVER_SPEED_LIMIT_MPS="${CM_MAP_BUILD_IPGDRIVER_SPEED_LIMIT_MPS:-8.3}"
export CM_AUTORACER_MODE="${AUTORACER_MODE}"
export CM_RACE_MAX_NORMAL_ACCEL_MPS2="${RACE_VEHICLE_MAX_ACCEL_MPS2}"
export CM_RACE_FULL_GAS_ACCEL_MPS2="${RACE_FULL_GAS_ACCEL_MPS2}"
export CM_RACE_FULL_BRAKE_DECEL_MPS2="${RACE_FULL_BRAKE_DECEL_MPS2}"
export CM_RACE_BRAKE_RESERVE_KNEE_MPS2="${RACE_BRAKE_RESERVE_KNEE_MPS2}"
export CM_RACE_MAX_COMBINED_ACCEL_MPS2="${RACE_MAX_COMBINED_ACCEL_MPS2}"
export CM_RACE_STEERING_RATIO="${RACE_STEERING_RATIO}"
export CM_DESKTOP_TESTRUN="${TESTRUN}"
export CM_DESKTOP_TACCEL="${TACCEL}"
export CM_DESKTOP_TSTOP="${TSTOP}"
export CM_FORCE_TIME_ACCEL_FACTOR="${TACCEL}"

/usr/bin/python3 - \
    "${MAP_PATH}/input_contract.json" \
    "${LIDAR_PROFILE}" \
    "${RUNTIME_SENSOR_CONTRACT}" <<'PY'
import json
import hashlib
import math
import os
import sys
from pathlib import Path

map_contract = json.loads(Path(sys.argv[1]).read_text(encoding="utf-8"))
runtime_contract = (
    json.loads(Path(sys.argv[3]).read_text(encoding="utf-8"))
    if sys.argv[3]
    else map_contract
)
profile = {}
for raw_line in Path(sys.argv[2]).read_text(encoding="ascii", errors="replace").splitlines():
    line = raw_line.strip()
    if line.startswith("Beams.N"):
        profile["lidar_beams_n"] = line.split("=", 1)[1].strip()
    elif line.startswith("Beam.Rays"):
        profile["lidar_beam_rays"] = line.split("=", 1)[1].strip()

map_expected_exact = {
    "pointcloud_topic": "/sensing/lidar/concatenated/pointcloud",
    "pointcloud_frame_id": "base_link",
    "pointcloud_fields": ["x", "y", "z", "intensity", "return_type", "channel"],
    "point_step": 16,
    "cm_fixposition_profile": os.environ["CM_MAP_INPUT_FIXPOSITION_PROFILE"],
}
runtime_expected_exact = {
    "pointcloud_topic": "/sensing/lidar/concatenated/pointcloud",
    "pointcloud_frame_id": os.environ["CM_RUNTIME_LIDAR_FRAME_ID"],
    "pointcloud_fields": ["x", "y", "z", "intensity", "return_type", "channel"],
    "point_step": 16,
}
if os.environ["CM_SENSOR_SUITE"] == "rc":
    runtime_expected_exact["pointcloud_qos_reliability"] = os.environ[
        "CM_LIDAR_QOS_RELIABILITY"
    ]
for key, expected in map_expected_exact.items():
    if map_contract.get(key) != expected:
        raise SystemExit(
            f"map input contract mismatch for {key}: "
            f"{map_contract.get(key)!r} != {expected!r}"
        )
for key in ("lidar_beams_n", "lidar_beam_rays"):
    if str(runtime_contract.get(key)) != str(profile.get(key)):
        raise SystemExit(
            f"runtime sensor contract mismatch for {key}: "
            f"{runtime_contract.get(key)!r} != {profile.get(key)!r}"
        )

for key, expected in runtime_expected_exact.items():
    if runtime_contract.get(key) != expected:
        raise SystemExit(
            f"runtime sensor contract mismatch for {key}: "
            f"{runtime_contract.get(key)!r} != {expected!r}"
        )
if os.environ["CM_SENSOR_SUITE"] == "rc" and runtime_contract.get("sensor_suite") != "rc":
    raise SystemExit(
        f"runtime sensor contract mismatch for sensor_suite: "
        f"{runtime_contract.get('sensor_suite')!r} != 'rc'"
    )

# Runtime observation geometry is independent of the sensor that constructed
# the immutable map.  Legacy callers without a dedicated runtime contract keep
# the former behavior by validating these fields against input_contract.json.
optional_exact = {
    "cm_lidar_pos_base_m": os.environ["CM_LIDAR_POS_BASE_M"],
    "cm_lidar_rpy_base_deg": os.environ["CM_LIDAR_RPY_BASE_DEG"],
}
beam_profile_path = os.environ["CM_LIDAR_BEAM_PROFILE_PATH"]
if beam_profile_path:
    optional_exact["cm_lidar_beam_profile_sha256"] = hashlib.sha256(
        Path(beam_profile_path).read_bytes()
    ).hexdigest()
optional_exact["lidar_profile_sha256"] = hashlib.sha256(
    Path(sys.argv[2]).read_bytes()
).hexdigest()
for key, expected in optional_exact.items():
    if key in runtime_contract and str(runtime_contract[key]) != str(expected):
        raise SystemExit(
            f"runtime sensor contract mismatch for {key}: "
            f"{runtime_contract[key]!r} != {expected!r}"
        )

runtime_float_fields = {
    "cm_lidar_max_range_m": "CM_LIDAR_MAX_RANGE_M",
    "cm_lidar_yaw_deg": "CM_LIDAR_YAW_DEG",
    "cm_lidar_intensity_scale": "CM_LIDAR_INTENSITY_SCALE",
    "cm_lidar_stamp_offset_sec": "CM_LIDAR_STAMP_OFFSET_SEC",
}
if os.environ["CM_SENSOR_SUITE"] == "rc":
    runtime_float_fields["cm_lidar_min_range_m"] = "CM_LIDAR_MIN_RANGE_M"
map_float_fields = {
    "cm_fixposition_publish_period_sec": "CM_FIXPOSITION_PUBLISH_PERIOD_SEC",
    "cm_fixposition_gauss_markov_tau_sec": "CM_FIXPOSITION_GAUSS_MARKOV_TAU_SEC",
    "cm_ipgdriver_speed_limit_mps": "CM_MAP_BUILD_IPGDRIVER_SPEED_LIMIT_MPS",
}
for key, env_name in runtime_float_fields.items():
    actual = runtime_contract.get(key)
    expected = float(os.environ[env_name])
    if actual is None or not math.isclose(float(actual), expected, rel_tol=0.0, abs_tol=1e-6):
        raise SystemExit(
            f"runtime sensor contract mismatch for {key}: {actual!r} != {expected!r}"
        )
for key, env_name in map_float_fields.items():
    actual = map_contract.get(key)
    expected = float(os.environ[env_name])
    if actual is None or not math.isclose(float(actual), expected, rel_tol=0.0, abs_tol=1e-6):
        raise SystemExit(f"map input contract mismatch for {key}: {actual!r} != {expected!r}")
PY

echo "===== $(date '+%F %T') pilot online localization GUI ====="
echo "mode=${MODE}"
echo "autoracer_mode=${AUTORACER_MODE}"
echo "sensor_input_mode=${SENSOR_INPUT_MODE}"
echo "sensor_suite=${CM_SENSOR_SUITE}"
echo "testrun=${TESTRUN}"
echo "project=${PROJECT_DIR}"
echo "map=${MAP_PATH}"
echo "course=${COURSE_PATH}"
echo "vehicle_info_param_file=${VEHICLE_INFO_PARAM_FILE}"
echo "sensor_extrinsics_file=${SENSOR_EXTRINSICS_FILE}"
echo "lidar_profile=${LIDAR_PROFILE}"
echo "lidar_beam_profile_path=${CM_LIDAR_BEAM_PROFILE_PATH}"
echo "runtime_sensor_contract=${RUNTIME_SENSOR_CONTRACT:-map_input_contract_legacy}"
echo "lidar_qos_reliability=${CM_LIDAR_QOS_RELIABILITY}"
echo "lidar_runtime_frame=${CM_RUNTIME_LIDAR_FRAME_ID}"
echo "lidar_range_m=[${CM_LIDAR_MIN_RANGE_M},${CM_LIDAR_MAX_RANGE_M}]"
echo "taccel=${TACCEL}"
echo "forced_time_acceleration_factor=${CM_FORCE_TIME_ACCEL_FACTOR}"
echo "tstop=${TSTOP}"
echo "runtime_topic_timeout_sec=${RUNTIME_TOPIC_TIMEOUT_SEC}"
echo "runtime_topic_monitor=${RUNTIME_TOPIC_MONITOR}"
echo "eager_cm_office=${EAGER_CM_OFFICE}"
echo "ros_domain_id=${ROS_DOMAIN_ID}"
echo "localization_viz_enabled=${CM_LOCALIZATION_VIZ_ENABLED}"
echo "ground_truth_publish_period_sec=${CM_GROUND_TRUTH_PUBLISH_PERIOD_SEC}"
echo "single_testrun_session=${CM_SINGLE_TESTRUN_SESSION}"
echo "runtime_probe_output=${RUNTIME_PROBE_OUTPUT:-disabled}"
echo "runtime_probe_script=${RUNTIME_PROBE_SCRIPT}"
echo "runtime_probe_compact=${RUNTIME_PROBE_COMPACT}"
echo "runtime_probe_pointcloud=${RUNTIME_PROBE_POINTCLOUD}"
echo "exit_after_runtime_probe=${EXIT_AFTER_RUNTIME_PROBE}"
echo "race_max_speed_mps=${RACE_MAX_SPEED_MPS}"
echo "race_diagnostic_trace_period_sec=${RACE_DIAGNOSTIC_TRACE_PERIOD_SEC}"
echo "race_max_accel_mps2=${RACE_MAX_ACCEL_MPS2}"
echo "race_max_decel_mps2=${RACE_MAX_DECEL_MPS2}"
echo "race_lookahead_distance_m=${RACE_LOOKAHEAD_DISTANCE_M}"
echo "race_vehicle_max_accel_mps2=${CM_RACE_MAX_NORMAL_ACCEL_MPS2}"
echo "race_full_gas_accel_mps2=${CM_RACE_FULL_GAS_ACCEL_MPS2}"
echo "race_full_brake_decel_mps2=${CM_RACE_FULL_BRAKE_DECEL_MPS2}"
echo "race_brake_reserve_knee_mps2=${CM_RACE_BRAKE_RESERVE_KNEE_MPS2}"
echo "race_max_combined_accel_mps2=${CM_RACE_MAX_COMBINED_ACCEL_MPS2}"
echo "race_steering_ratio=${CM_RACE_STEERING_RATIO}"
echo "race_gate_param=${RACE_GATE_PARAM_FILE}"
echo "race_control_param=${RACE_CONTROL_PARAM_FILE}"
echo "fixposition_profile=${CM_FIXPOSITION_PROFILE}"
echo "map_input_fixposition_profile=${CM_MAP_INPUT_FIXPOSITION_PROFILE}"
echo "fixposition_quality_profile=${CM_FIXPOSITION_QUALITY_PROFILE_JSON:-disabled}"
echo "fixposition_noise_seed=${CM_FIXPOSITION_NOISE_SEED}"
echo "fixposition_sensor_period_sec=${CM_FIXPOSITION_PUBLISH_PERIOD_SEC}"
echo "fixposition_position_period_sec=${CM_FIXPOSITION_POSITION_PUBLISH_PERIOD_SEC}"
echo "lidar_fault=${CM_LIDAR_FAULT_MODE}:trigger=${CM_LIDAR_FAULT_TRIGGER}:time=[${CM_LIDAR_FAULT_START_SEC},${CM_LIDAR_FAULT_END_SEC})s:progress=[${CM_LIDAR_FAULT_START_M},${CM_LIDAR_FAULT_END_M})m"
echo "localization_gnss_fusion=${CM_LOCALIZATION_USE_GNSS_FUSION}"
echo "localization_initialization_mode=${CM_LOCALIZATION_INITIALIZATION_MODE}"
echo "localization_auto_init_min_stamp_sec=${CM_LOCALIZATION_AUTO_INIT_MIN_STAMP_SEC}"
echo "trusted_gnss_min_stamp_sec=${CM_LOCALIZATION_TRUSTED_GNSS_MIN_STAMP_SEC}"
echo "trusted_gnss_max_age_sec=${CM_LOCALIZATION_TRUSTED_GNSS_MAX_AGE_SEC}"
echo "trusted_gnss_max_xy_std_m=${CM_LOCALIZATION_TRUSTED_GNSS_MAX_XY_STD_M}"
echo "trusted_gnss_max_yaw_std_deg=${CM_LOCALIZATION_TRUSTED_GNSS_MAX_YAW_STD_DEG}"
echo "localization_ekf_param=${CM_LOCALIZATION_EKF_PARAM_PATH:-product_default}"
echo "localization_modifier_param=${CM_LOCALIZATION_MODIFIER_PARAM_PATH:-product_default}"
echo "localization_crop_box_param=${CM_LOCALIZATION_CROP_BOX_PARAM_PATH:-product_default}"
echo "localization_voxel_grid_param=${CM_LOCALIZATION_VOXEL_GRID_PARAM_PATH:-product_default}"
echo "localization_random_downsample_param=${CM_LOCALIZATION_RANDOM_DOWNSAMPLE_PARAM_PATH:-product_default}"
echo "localization_ekf_overlay_setup=${CM_LOCALIZATION_EKF_OVERLAY_SETUP:-product_install}"
echo "race_runtime_param=${CM_RACE_RUNTIME_PARAM_PATH}"
echo "pointcloud_visualization=published_PointCloud2_uniform_sample_512"
echo "planning_visualization=$([[ "${AUTORACER_MODE}" != "localization" ]] && echo published_Trajectory_sample_128 || echo disabled)"
echo "gpusensor_backend=legacy_MovieEGL"
echo "run_dir=${RUN_DIR}"
echo "rosbag_recording=disabled"

RUN_CONTRACT_FILES=(
    "${PROJECT_DIR}/run_pilot_localization_gui.sh"
    "${PROJECT_DIR}/launch_pilot_localization_gui_desktop.sh"
    "${HOOKE2_SENSING_WRAPPER}"
    "${AUTORUN_TCL}"
    "${LIDAR_PROFILE}"
    "${PROJECT_DIR}/src/CarMaker.linux64"
    "${PROJECT_DIR}/src/ROS2Bridge.cpp"
    "${PROJECT_DIR}/src/ROS2Bridge.h"
    "${PROJECT_DIR}/src/TM99GnssProfile.cpp"
    "${PROJECT_DIR}/src/TM99GnssProfile.h"
    "${PROJECT_DIR}/src/User.cpp"
    "${RUNTIME_PROBE_SCRIPT}"
    "${PROJECT_DIR}/tools/localization_probe_metrics.py"
    "${PROJECT_DIR}/tools/tm99_plan5_fusion.py"
    "${PROJECT_DIR}/tools/evaluate_tm99_plan5_ab.py"
    "${PROJECT_DIR}/run_tm99_plan5.sh"
    "${ROOT_DIR}/plan5.md"
    "${PROJECT_DIR}/Movie/3D/Vehicles/AutoracerLocalizationViz.tclgeo"
    "${PROJECT_DIR}/Data/TestRun/${TESTRUN}"
    "${AUTORACER_DIR}/dependencies/versions.lock.yaml"
    "${AUTORACER_DIR}/dependencies/patches/pose_covariance_modifier_ndt_primary.patch"
    "${AUTORACER_DIR}/dependencies/patches/pose_covariance_modifier_standard_loose_coupling_v86.patch"
    "${AUTORACER_DIR}/dependencies/patches/pose_covariance_modifier_standard_integrity_v95.patch"
    "${AUTORACER_DIR}/dependencies/patches/pose_covariance_modifier_standard_integrity_v95_1.patch"
    "${AUTORACER_DIR}/dependencies/patches/pose_covariance_modifier_receiver_state_integrity_v108.patch"
    "${AUTORACER_DIR}/dependencies/patches/pose_covariance_modifier_source_specific_freshness_v110.patch"
    "${AUTORACER_DIR}/dependencies/patches/ekf_position_only_queue_isolation_v57.patch"
    "${AUTORACER_DIR}/dependencies/patches/ekf_standard_position_innovation_v85.patch"
    "${AUTORACER_DIR}/src/core/autoracer_localization/launch/localization.launch.py"
    "${AUTORACER_DIR}/src/core/autoracer_localization/config/pilot_compatible/pose_covariance_modifier.param.yaml"
    "${AUTORACER_VENDOR_DIR}/src/autoware/core/localization/autoware_ekf_localizer/include/autoware/ekf_localizer/measurement.hpp"
    "${AUTORACER_VENDOR_DIR}/src/autoware/core/localization/autoware_ekf_localizer/src/measurement.cpp"
    "${AUTORACER_VENDOR_DIR}/src/autoware/core/localization/autoware_ekf_localizer/src/ekf_module.cpp"
    "${AUTORACER_VENDOR_DIR}/src/autoware/universe/localization/autoware_pose_covariance_modifier/src/pose_covariance_modifier.cpp"
    "${AUTORACER_VENDOR_DIR}/src/autoware/universe/localization/autoware_pose_covariance_modifier/src/include/pose_covariance_modifier.hpp"
    "${AUTORACER_DIR}/install/autoware_pose_covariance_modifier/lib/libautoware_pose_covariance_modifier.so"
    "${AUTORACER_DIR}/install/autoware_pose_covariance_modifier/lib/autoware_pose_covariance_modifier/autoware_pose_covariance_modifier_node"
    "${AUTORACER_DIR}/install/autoware_pose_covariance_modifier/share/autoware_pose_covariance_modifier/package.xml"
    "${AUTORACER_DIR}/install/autoware_pose_covariance_modifier/share/autoware_pose_covariance_modifier/launch/pose_covariance_modifier.launch.xml"
    "${AUTORACER_DIR}/src/platform/hooke2/autoracer_hooke2_bringup/launch/sensing.launch.py"
    "${AUTORACER_DIR}/src/platform/hooke2/hooke2_description/launch/static_tf.launch.py"
    "${SENSOR_EXTRINSICS_FILE}"
    "${AUTORACER_VENDOR_DIR}/src/autoware/launcher/tier4_universe_launch/tier4_localization_launch/launch/localization.launch.xml"
    "${AUTORACER_VENDOR_DIR}/src/autoware/launcher/tier4_universe_launch/tier4_localization_launch/launch/pose_twist_estimator/pose_twist_estimator.launch.xml"
)
if [[ -n "${RUNTIME_SENSOR_CONTRACT}" ]]; then
    RUN_CONTRACT_FILES+=("${RUNTIME_SENSOR_CONTRACT}")
fi
if [[ -n "${CM_FIXPOSITION_QUALITY_PROFILE_JSON}" ]]; then
    RUN_CONTRACT_FILES+=("${CM_FIXPOSITION_QUALITY_PROFILE_JSON}")
fi
if [[ -n "${CM_LOCALIZATION_EKF_PARAM_PATH}" ]]; then
    [[ -f "${CM_LOCALIZATION_EKF_PARAM_PATH}" ]] || fail "Missing EKF parameter file: ${CM_LOCALIZATION_EKF_PARAM_PATH}"
    RUN_CONTRACT_FILES+=("${CM_LOCALIZATION_EKF_PARAM_PATH}")
fi
if [[ -n "${CM_LOCALIZATION_MODIFIER_PARAM_PATH}" ]]; then
    [[ -f "${CM_LOCALIZATION_MODIFIER_PARAM_PATH}" ]] || fail "Missing modifier parameter file: ${CM_LOCALIZATION_MODIFIER_PARAM_PATH}"
    RUN_CONTRACT_FILES+=("${CM_LOCALIZATION_MODIFIER_PARAM_PATH}")
fi
if [[ -n "${CM_LOCALIZATION_CROP_BOX_PARAM_PATH}" ]]; then
    [[ -f "${CM_LOCALIZATION_CROP_BOX_PARAM_PATH}" ]] || fail "Missing crop-box parameter file: ${CM_LOCALIZATION_CROP_BOX_PARAM_PATH}"
    RUN_CONTRACT_FILES+=("${CM_LOCALIZATION_CROP_BOX_PARAM_PATH}")
fi
if [[ -n "${CM_LOCALIZATION_VOXEL_GRID_PARAM_PATH}" ]]; then
    [[ -f "${CM_LOCALIZATION_VOXEL_GRID_PARAM_PATH}" ]] || fail "Missing voxel-grid parameter file: ${CM_LOCALIZATION_VOXEL_GRID_PARAM_PATH}"
    RUN_CONTRACT_FILES+=("${CM_LOCALIZATION_VOXEL_GRID_PARAM_PATH}")
fi
if [[ -n "${CM_LOCALIZATION_RANDOM_DOWNSAMPLE_PARAM_PATH}" ]]; then
    [[ -f "${CM_LOCALIZATION_RANDOM_DOWNSAMPLE_PARAM_PATH}" ]] || fail "Missing random-downsample parameter file: ${CM_LOCALIZATION_RANDOM_DOWNSAMPLE_PARAM_PATH}"
    RUN_CONTRACT_FILES+=("${CM_LOCALIZATION_RANDOM_DOWNSAMPLE_PARAM_PATH}")
fi
if [[ "${CM_LOCALIZATION_INITIALIZATION_MODE}" == "trusted_gnss_direct" ]]; then
    RUN_CONTRACT_FILES+=("${TRUSTED_GNSS_INITIALIZER}")
fi
[[ -f "${NDT_PARAM_FILE}" ]] || fail "Missing NDT parameter file: ${NDT_PARAM_FILE}"
if [[ -n "${CM_LOCALIZATION_EKF_OVERLAY_SETUP}" ]]; then
    [[ -f "${CM_LOCALIZATION_EKF_OVERLAY_SETUP}" ]] || fail "Missing EKF overlay setup: ${CM_LOCALIZATION_EKF_OVERLAY_SETUP}"
    EKF_OVERLAY_ROOT="$(dirname "${CM_LOCALIZATION_EKF_OVERLAY_SETUP}")"
    EKF_OVERLAY_EXECUTABLE="${EKF_OVERLAY_ROOT}/lib/autoware_ekf_localizer/autoware_ekf_localizer_node"
    [[ -x "${EKF_OVERLAY_EXECUTABLE}" ]] || fail "Missing EKF overlay executable: ${EKF_OVERLAY_EXECUTABLE}"
    RUN_CONTRACT_FILES+=(
        "${CM_LOCALIZATION_EKF_OVERLAY_SETUP}"
        "${EKF_OVERLAY_EXECUTABLE}"
    )
    OVERLAY_MODIFIER_LIBRARY="${EKF_OVERLAY_ROOT}/lib/libautoware_pose_covariance_modifier.so"
    OVERLAY_MODIFIER_EXECUTABLE="${EKF_OVERLAY_ROOT}/lib/autoware_pose_covariance_modifier/autoware_pose_covariance_modifier_node"
    if [[ -e "${OVERLAY_MODIFIER_LIBRARY}" || -e "${OVERLAY_MODIFIER_EXECUTABLE}" ]]; then
        [[ -f "${OVERLAY_MODIFIER_LIBRARY}" ]] ||
            fail "Incomplete localization overlay, missing modifier library: ${OVERLAY_MODIFIER_LIBRARY}"
        [[ -x "${OVERLAY_MODIFIER_EXECUTABLE}" ]] ||
            fail "Incomplete localization overlay, missing modifier executable: ${OVERLAY_MODIFIER_EXECUTABLE}"
        RUN_CONTRACT_FILES+=(
            "${OVERLAY_MODIFIER_LIBRARY}"
            "${OVERLAY_MODIFIER_EXECUTABLE}"
        )
    fi
fi
if [[ "${AUTORACER_MODE}" == "planning_shadow" || "${AUTORACER_MODE}" == "race" ]]; then
    RUN_CONTRACT_FILES+=(
        "${AUTORACER_DIR}/src/core/autoracer_planning/autoracer_planning/fixed_course.py"
        "${AUTORACER_DIR}/src/core/autoracer_planning/autoracer_planning/fixed_course_publisher.py"
        "${AUTORACER_DIR}/src/core/autoracer_planning/autoracer_planning/local_trajectory_planner.py"
        "${AUTORACER_DIR}/src/core/autoracer_planning/launch/fixed_course_planning.launch.py"
        "${AUTORACER_DIR}/src/core/autoracer_bringup/launch/planning.launch.py"
        "${NDT_PARAM_FILE}"
        "${AUTORACER_DIR}/src/core/autoracer_localization/config/pilot_compatible/ndt_scan_matcher/pointcloud_preprocessor/crop_box_filter_measurement_range.param.yaml"
        "${AUTORACER_DIR}/src/core/autoracer_localization/config/pilot_compatible/ndt_scan_matcher/pointcloud_preprocessor/voxel_grid_filter.param.yaml"
        "${AUTORACER_DIR}/src/core/autoracer_localization/config/pilot_compatible/ndt_scan_matcher/pointcloud_preprocessor/random_downsample_filter.param.yaml"
        "${AUTORACER_DIR}/src/core/autoracer_localization/config/pilot_compatible/ekf_localizer.param.yaml"
        "${PROJECT_DIR}/tools/planning_shadow_log_report.py"
        "${COURSE_PATH}/manifest.json"
        "${COURSE_PATH}/course.csv"
        "${COURSE_PATH}/road_extents.csv"
        "${MAP_PATH}/input_contract.json"
        "${MAP_PATH}/map_projector_info.yaml"
        "${MAP_PATH}/pointcloud_map_metadata.yaml"
        "${MAP_PATH}/release_manifest.json"
    )
fi
if [[ "${AUTORACER_MODE}" == "race" ]]; then
    RUN_CONTRACT_FILES+=(
        "${AUTORACER_DIR}/src/core/autoracer_control/launch/race_control.launch.py"
        "${RACE_CONTROL_PARAM_FILE}"
        "${VEHICLE_INFO_PARAM_FILE}"
        "${AUTORACER_DIR}/src/core/autoracer_safety/launch/race_safety.launch.py"
        "${RACE_GATE_PARAM_FILE}"
    "${AUTORACER_DIR}/src/core/autoracer_safety/config/race/race_runtime.safe.param.yaml"
    "${AUTORACER_DIR}/src/core/autoracer_safety/autoracer_safety/race_runtime_manager.py"
    "${AUTORACER_DIR}/src/core/autoracer_safety/autoracer_safety/race_contract.py"
        "${AUTORACER_VENDOR_DIR}/src/autoware/universe/control/autoware_vehicle_cmd_gate/src/vehicle_cmd_gate.cpp"
        "${AUTORACER_DIR}/dependencies/patches/vehicle_cmd_gate_volatile_commands.patch"
        "${AUTORACER_DIR}/src/core/autoracer_bringup/launch/race.launch.py"
        "${PROJECT_DIR}/tools/derive_race_testrun.py"
        "${PROJECT_DIR}/tools/validate_race_testrun.py"
        "${PROJECT_DIR}/tools/race_runtime_probe.py"
        "${PROJECT_DIR}/tools/evaluate_tm99_race_contract.py"
        "${PROJECT_DIR}/tools/validate_course_profile_derivation.py"
        "${PROJECT_DIR}/tools/derive_unlimited_course_profile.py"
        "${PROJECT_DIR}/tools/derive_tm99_race_safety_course.py"
        "${PROJECT_DIR}/Data/TestRun/${TESTRUN}.manifest.json"
        "${COURSE_PATH}/profile_derivation.json"
)
[[ -f "${CM_RACE_RUNTIME_PARAM_PATH}" ]] || fail "Missing race runtime parameter file: ${CM_RACE_RUNTIME_PARAM_PATH}"
RUN_CONTRACT_FILES+=("${CM_RACE_RUNTIME_PARAM_PATH}")
fi
if [[ -f "${COURSE_PATH}/input_provenance.json" ]]; then
    RUN_CONTRACT_FILES+=("${COURSE_PATH}/input_provenance.json")
fi
if [[ "${AUTORACER_MODE}" == "planning_shadow" || "${AUTORACER_MODE}" == "race" ]]; then
    while IFS= read -r -d '' map_tile; do
        RUN_CONTRACT_FILES+=("${map_tile}")
    done < <(find "${MAP_PATH}" -maxdepth 1 -type f -name 'pointcloud_map_x*_y*.pcd' -print0 | sort -z)
fi
if [[ "${TESTRUN}" == "AutoracerRace_TM99_Downhill_Full_0000_10650_V1" ]]; then
    RUN_CONTRACT_FILES+=(
        "${PROJECT_DIR}/Data/Road/TM99_Downhill_Full_0000_10666_V1.rd5"
        "${PROJECT_DIR}/Data/Road/TM99_Downhill_Full_0000_10666_V2_RuntimeCompact027NoSurfels.rd5"
        "${PROJECT_DIR}/Data/Road/TM99_Downhill_Full_0000_10666_V3_MovieNXNative.rd5"
        "${PROJECT_DIR}/Data/Sensor/LidarRSI_Pandar64_TM99_PrimaryMeasured"
        "${PROJECT_DIR}/Data/Vehicle/AutoracerCollection_TM99_MappingPandar64PrimaryMeasuredRoadReferenced"
        "${PROJECT_DIR}/Data/TestRun/AutoracerCollection_TM99_Downhill_Full_0000_10666_V3MovieNXNativePhysicalReferenceSlow"
        "${PROJECT_DIR}/Data/TestRun/AutoracerCollection_TM99_Downhill_Full_0000_10666_V3MovieNXNativePhysicalReferenceSlow.manifest.json"
    )
    for scene_dir in \
        "${PROJECT_DIR}/Movie/3D/TM99/tm99_downhill_crossrun_full_0000_10666_v2_runtime_compact027_no_surfels" \
        "${PROJECT_DIR}/MovieNX/data/3D/TM99/tm99_downhill_crossrun_full_0000_10666_v3_movienx_native"; do
        while IFS= read -r -d '' scene_asset; do
            RUN_CONTRACT_FILES+=("${scene_asset}")
        done < <(find "${scene_dir}" -type f -print0 | sort -z)
    done
fi
sha256sum "${RUN_CONTRACT_FILES[@]}" >"${RUN_DIR}/run_contract_sha256.txt"

existing_gui="$(ps -u "$(id -u)" -o pid=,args= | rg '(/opt/ipg/bin/CM_Office-15\.1|/opt/ipg/carmaker/linux64-15\.1/(GUI/HIL\.exe|GUI/Movie\.exe|GUI/MovieEGL\.exe|SimProject_TianmenRace/src/CarMaker\.linux64)|/opt/ipg/movienx/linux64-15\.1/bin/MovieNX)' || true)"
if [[ -n "${existing_gui}" ]]; then
    echo "${existing_gui}"
    fail "CarMaker or IPGMovie is already running. Close it before launching online localization."
fi

cleanup_stale_localization_processes() {
    local pids=()
    local pid args process_domain
    while read -r pid args; do
        [[ -n "${pid}" && "${pid}" != "$$" && "${pid}" != "${BASHPID}" ]] || continue
        process_domain="$(
            tr '\0' '\n' 2>/dev/null <"/proc/${pid}/environ" \
                | awk -F= '$1 == "ROS_DOMAIN_ID" { print $2; exit }' \
                || true
        )"
        [[ "${process_domain}" == "${ROS_DOMAIN_ID}" ]] || continue
        case "${args}" in
            *"ros2 launch autoracer_localization localization.launch.py"* | \
            *"ros2 launch autoracer_bringup planning.launch.py"* | \
            *"ros2 launch autoracer_bringup race.launch.py"* | \
            *"carmaker_hooke2_sensing.launch.py"* | \
            *"__node:=fixed_course_publisher"* | \
            *"__node:=local_trajectory_planner"* | \
            *"${AUTORACER_DIR}/install/"* | \
            *"${AUTORACER_VENDOR_DIR}/install/"* | \
            *"/opt/ros/humble/lib/tf2_ros/static_transform_publisher "* | \
            *"__node:=map_projection_loader"* | \
            *"__node:=pointcloud_map_loader"* | \
            *"__node:=pointcloud_container"* | \
            *"__node:=localization_adapi_bridge"* | \
            *"__node:=fixposition_rawimu_to_sensing_imu_relay"* | \
            *"__node:=vehicle_velocity_converter"* | \
            *"__node:=gnss_poser"* | \
            *"__node:=ndt_scan_matcher"* | \
            *"__node:=gyro_odometer"* | \
            *"__node:=pose_initializer"* | \
            *"__node:=ekf_localizer"* | \
            *"__node:=stop_filter"*)
                pids+=("${pid}")
                ;;
        esac
    done < <(ps -u "$(id -u)" -o pid=,args=)

    if ((${#pids[@]} > 0)); then
        printf 'stopping stale localization pids:'
        printf ' %s' "${pids[@]}"
        printf '\n'
        kill "${pids[@]}" >/dev/null 2>&1 || true
        sleep 2
        kill -9 "${pids[@]}" >/dev/null 2>&1 || true
    fi
}

if rg -q '^CM\.Exe' "${GUI_CONFIG}"; then
    sed -i "s|^CM\.Exe =.*|CM.Exe = ${PROJECT_DIR}/run_carmaker.sh|" "${GUI_CONFIG}"
else
    printf '\nCM.Exe = %s/run_carmaker.sh\n' "${PROJECT_DIR}" >>"${GUI_CONFIG}"
fi
if rg -q '^GPUParameters\.FName' "${GUI_CONFIG}"; then
    sed -i "s|^GPUParameters\.FName =.*|GPUParameters.FName = ${GPU_CONFIG_NAME}|" "${GUI_CONFIG}"
else
    printf '\nGPUParameters.FName = %s\n' "${GPU_CONFIG_NAME}" >>"${GUI_CONFIG}"
fi

cleanup_stale_localization_processes

set +u
# shellcheck disable=SC1091
AUTORACER_PRODUCT_ROOT="${AUTORACER_DIR}"
AUTORACER_VENDOR_WS="${AUTORACER_VENDOR_DIR}"
source "${AUTORACER_DIR}/scripts/ros_env.sh"
if [[ -n "${CM_LOCALIZATION_EKF_OVERLAY_SETUP}" ]]; then
    # shellcheck disable=SC1090
    source "${CM_LOCALIZATION_EKF_OVERLAY_SETUP}"
fi
set -u
export LD_LIBRARY_PATH="/usr/lib/x86_64-linux-gnu:/lib/x86_64-linux-gnu:${LD_LIBRARY_PATH:-}"
timeout 5 ros2 daemon stop >/dev/null 2>&1 || true

AUTORACER_BRINGUP_SHARE="$(ros2 pkg prefix --share autoracer_bringup)"
HOOKE2_BRINGUP_SHARE="$(ros2 pkg prefix --share autoracer_hooke2_bringup)"
EKF_LOCALIZER_PREFIX="$(ros2 pkg prefix autoware_ekf_localizer)"
KALMAN_FILTER_PREFIX="$(ros2 pkg prefix autoware_kalman_filter)"
MODIFIER_PREFIX="$(ros2 pkg prefix autoware_pose_covariance_modifier)"
if [[ -n "${CM_LOCALIZATION_EKF_OVERLAY_SETUP}" ]]; then
    EKF_OVERLAY_ROOT="$(readlink -f "$(dirname "${CM_LOCALIZATION_EKF_OVERLAY_SETUP}")")"
    [[ "$(readlink -f "${EKF_LOCALIZER_PREFIX}")" == "${EKF_OVERLAY_ROOT}" ]] ||
        fail "EKF localizer did not resolve from the frozen overlay: ${EKF_LOCALIZER_PREFIX}"
    [[ "$(readlink -f "${KALMAN_FILTER_PREFIX}")" == "${EKF_OVERLAY_ROOT}" ]] ||
        fail "Kalman filter did not resolve from the frozen overlay: ${KALMAN_FILTER_PREFIX}"
    if [[ -f "${EKF_OVERLAY_ROOT}/share/autoware_pose_covariance_modifier/package.xml" ]]; then
        [[ "$(readlink -f "${MODIFIER_PREFIX}")" == "${EKF_OVERLAY_ROOT}" ]] ||
            fail "Pose covariance modifier did not resolve from the frozen overlay: ${MODIFIER_PREFIX}"
    fi
fi
for package_share in "${AUTORACER_BRINGUP_SHARE}" "${HOOKE2_BRINGUP_SHARE}"; do
    case "${package_share}" in
        "${AUTORACER_DIR}/install/"*) ;;
        *) fail "ROS package resolved outside current AutoRacer install: ${package_share}" ;;
    esac
done
# This is a manifest-verified deployment, with no Git working copy.
SOURCE_MANIFEST="$(cd "${PROJECT_DIR}" && pwd)/AutoRacer.sha256"
[[ -f "$SOURCE_MANIFEST" ]] || fail "Missing AutoRacer source identity"
SOURCE_DIGEST="$(sha256sum "$SOURCE_MANIFEST" | cut -d' ' -f1)"
AUTORACER_RACE_LAUNCH="$(readlink -f "${AUTORACER_BRINGUP_SHARE}/launch/race.launch.py")"
HOOKE2_SENSING_INSTALL_LAUNCH="$(readlink -f "${HOOKE2_BRINGUP_SHARE}/launch/sensing.launch.py")"
[[ -f "${AUTORACER_RACE_LAUNCH}" ]] || fail "Missing installed core race launch"
[[ -f "${HOOKE2_SENSING_INSTALL_LAUNCH}" ]] || fail "Missing installed Hooke2 sensing launch"

echo "autoracer_source_sha256=${SOURCE_DIGEST}"
echo "autoracer_bringup_share=${AUTORACER_BRINGUP_SHARE}"
echo "autoracer_race_launch=${AUTORACER_RACE_LAUNCH}"
echo "hooke2_bringup_share=${HOOKE2_BRINGUP_SHARE}"
echo "hooke2_sensing_launch=${HOOKE2_SENSING_INSTALL_LAUNCH}"
echo "ekf_localizer_prefix=${EKF_LOCALIZER_PREFIX}"
echo "kalman_filter_prefix=${KALMAN_FILTER_PREFIX}"

ROS_LAUNCH_PID=""
CM_OFFICE_PID=""
RUNTIME_MONITOR_PID=""
RUNTIME_PROBE_PID=""
VIEW_HELPER_PID=""
PLANNING_REPORT_PID=""
RACE_PROBE_PID=""
RACE_CONTRACT_PID=""
TRUSTED_GNSS_INITIALIZER_PID=""

stop_process_group() {
    local pid="$1"
    [[ -n "${pid}" ]] || return 0
    if ! kill -0 -- "-${pid}" >/dev/null 2>&1; then
        kill -TERM "${pid}" >/dev/null 2>&1 || true
        return 0
    fi
    kill -INT -- "-${pid}" >/dev/null 2>&1 || true
    for _ in {1..20}; do
        kill -0 -- "-${pid}" >/dev/null 2>&1 || return 0
        sleep 0.25
    done
    kill -TERM -- "-${pid}" >/dev/null 2>&1 || true
    for _ in {1..20}; do
        kill -0 -- "-${pid}" >/dev/null 2>&1 || return 0
        sleep 0.25
    done
    kill -KILL -- "-${pid}" >/dev/null 2>&1 || true
}

cleanup_project_gui_processes() {
    local pids=()
    local pid args
    while read -r pid args; do
        [[ -n "${pid}" && "${pid}" != "$$" && "${pid}" != "${BASHPID}" ]] || continue
        case "${args}" in
            *"MovieNX"*"-projectdir ${PROJECT_DIR}"* | \
            *"GUI/MovieEGL.exe"*"-projectdir ${PROJECT_DIR}"* | \
            *"GUI/Movie.exe"*"-projectdir ${PROJECT_DIR}"* | \
            "./src/CarMaker.linux64 "*)
                pids+=("${pid}")
                ;;
        esac
    done < <(ps -u "$(id -u)" -o pid=,args=)

    if ((${#pids[@]} > 0)); then
        kill "${pids[@]}" >/dev/null 2>&1 || true
        sleep 1
        kill -9 "${pids[@]}" >/dev/null 2>&1 || true
    fi
}

cleanup() {
    local status=$?
    set +e
    if [[ -n "${RUNTIME_MONITOR_PID}" ]] && kill -0 "${RUNTIME_MONITOR_PID}" >/dev/null 2>&1; then
        kill "${RUNTIME_MONITOR_PID}" >/dev/null 2>&1
    fi
    if [[ -n "${RUNTIME_PROBE_PID}" ]] && kill -0 "${RUNTIME_PROBE_PID}" >/dev/null 2>&1; then
        kill "${RUNTIME_PROBE_PID}" >/dev/null 2>&1
        wait "${RUNTIME_PROBE_PID}" >/dev/null 2>&1 || true
    fi
    if [[ -n "${VIEW_HELPER_PID}" ]] && kill -0 "${VIEW_HELPER_PID}" >/dev/null 2>&1; then
        kill "${VIEW_HELPER_PID}" >/dev/null 2>&1
        wait "${VIEW_HELPER_PID}" >/dev/null 2>&1 || true
    fi
    if [[ -n "${PLANNING_REPORT_PID}" ]] && kill -0 "${PLANNING_REPORT_PID}" >/dev/null 2>&1; then
        kill "${PLANNING_REPORT_PID}" >/dev/null 2>&1
        wait "${PLANNING_REPORT_PID}" >/dev/null 2>&1 || true
    fi
    if [[ -n "${RACE_PROBE_PID}" ]] && kill -0 "${RACE_PROBE_PID}" >/dev/null 2>&1; then
        kill "${RACE_PROBE_PID}" >/dev/null 2>&1
        wait "${RACE_PROBE_PID}" >/dev/null 2>&1 || true
    fi
    if [[ -n "${RACE_CONTRACT_PID}" ]] && kill -0 "${RACE_CONTRACT_PID}" >/dev/null 2>&1; then
        kill "${RACE_CONTRACT_PID}" >/dev/null 2>&1
        wait "${RACE_CONTRACT_PID}" >/dev/null 2>&1 || true
    fi
    if [[ -n "${TRUSTED_GNSS_INITIALIZER_PID}" ]] && \
        kill -0 "${TRUSTED_GNSS_INITIALIZER_PID}" >/dev/null 2>&1; then
        kill "${TRUSTED_GNSS_INITIALIZER_PID}" >/dev/null 2>&1
        wait "${TRUSTED_GNSS_INITIALIZER_PID}" >/dev/null 2>&1 || true
    fi
    if [[ -n "${CM_OFFICE_PID}" ]] && kill -0 "${CM_OFFICE_PID}" >/dev/null 2>&1; then
        kill "${CM_OFFICE_PID}" >/dev/null 2>&1
    fi
    cleanup_project_gui_processes
    stop_process_group "${ROS_LAUNCH_PID}"
    wait "${ROS_LAUNCH_PID}" >/dev/null 2>&1 || true
    rm -f "${LOCK_DIR}/pid"
    rmdir "${LOCK_DIR}" 2>/dev/null || true
    echo "launcher_exit_status=${status}" >>"${STATUS_FILE}"
    exit "${status}"
}
trap - EXIT
trap cleanup EXIT
trap 'exit 130' INT TERM

launch_cm_office() {
    if [[ -n "${CM_OFFICE_PID}" ]]; then
        return 0
    fi
    (
        cd "${PROJECT_DIR}"
        exec env -u LD_LIBRARY_PATH -u PYTHONPATH -u ROS_DISTRO \
            -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH \
            "${CM_OFFICE}" -debuggpu \
            -cmd "after 1500 {RunScript \"${AUTORUN_TCL}\"}"
    ) &
    CM_OFFICE_PID="$!"
    echo "cm_office_pid=${CM_OFFICE_PID}"
}

setsid ros2 launch "${HOOKE2_SENSING_WRAPPER}" \
    autoracer_mode:="${AUTORACER_MODE}" \
    sensor_input_mode:="${SENSOR_INPUT_MODE}" \
    localization_map_path:="${MAP_PATH}" \
    course_path:="${COURSE_PATH}" \
    use_sim_time:="true" \
    system_run_mode:="logging_simulation" \
    max_speed_mps:="${RACE_MAX_SPEED_MPS}" \
    max_accel_mps2:="${RACE_MAX_ACCEL_MPS2}" \
    max_decel_mps2:="${RACE_MAX_DECEL_MPS2}" \
    lookahead_distance_m:="${RACE_LOOKAHEAD_DISTANCE_M}" \
    gate_param_file:="${RACE_GATE_PARAM_FILE}" \
    control_param_file:="${RACE_CONTROL_PARAM_FILE}" \
    vehicle_info_param_file:="${VEHICLE_INFO_PARAM_FILE}" \
    sensor_extrinsics_file:="${SENSOR_EXTRINSICS_FILE}" \
    runtime_param_file:="${CM_RACE_RUNTIME_PARAM_PATH}" \
    >"${ROS_LAUNCH_LOG}" 2>&1 &
ROS_LAUNCH_PID="$!"
echo "ros_launch_pid=${ROS_LAUNCH_PID}"
echo "autoracer_composition=${SENSOR_INPUT_MODE}_plus_shared_core"

if [[ "${EAGER_CM_OFFICE}" == "1" ]]; then
    launch_cm_office
    echo "cm_office_launch_phase=eager_parallel_with_ros_readiness"
fi

wait_for_localization_nodes() {
    local required_nodes=(
        /map/pointcloud_map_loader
        /localization/util/crop_box_filter_measurement_range
        /localization/util/voxel_grid_downsample_filter
        /localization/util/random_downsample_filter
        /localization/pose_estimator/ndt_scan_matcher
        /localization/util/pose_initializer
        /localization/pose_twist_fusion_filter/ekf_localizer
    )
    if [[ "${SENSOR_INPUT_MODE}" == "hooke_normalized" ]]; then
        required_nodes+=(/gnss_poser)
    fi
    if [[ "${AUTORACER_MODE}" == "planning_shadow" || "${AUTORACER_MODE}" == "race" ]]; then
        required_nodes+=(/fixed_course_publisher /local_trajectory_planner)
    fi
    if [[ "${AUTORACER_MODE}" == "race" ]]; then
        required_nodes+=(/controller /vehicle_cmd_gate /race_runtime_manager)
    fi
    local start="${SECONDS}"
    local nodes node
    local -a missing_nodes=()
    while ((SECONDS - start < STARTUP_TIMEOUT_SEC)); do
        if ! kill -0 "${ROS_LAUNCH_PID}" >/dev/null 2>&1; then
            return 1
        fi
        nodes="$(
            timeout 5 ros2 node list --no-daemon --spin-time 2 \
                2>"${RUN_DIR}/nodes_discovery.stderr" || true
        )"
        missing_nodes=()
        for node in "${required_nodes[@]}"; do
            if ! printf '%s\n' "${nodes}" | rg -Fxq "${node}"; then
                missing_nodes+=("${node}")
            fi
        done
        printf '%s\n' "${nodes}" >"${RUN_DIR}/nodes_last_seen.txt"
        printf '%s\n' "${missing_nodes[@]}" >"${RUN_DIR}/nodes_missing.txt"
        if ((${#missing_nodes[@]} == 0)); then
            printf '%s\n' "${nodes}" >"${RUN_DIR}/nodes_ready.txt"
            return 0
        fi
        sleep 1
    done
    return 1
}

if ! wait_for_localization_nodes; then
    tail -n 100 "${ROS_LAUNCH_LOG}" || true
    fail "Localization nodes did not become ready within ${STARTUP_TIMEOUT_SEC}s. See ${ROS_LAUNCH_LOG}, ${RUN_DIR}/nodes_last_seen.txt, ${RUN_DIR}/nodes_missing.txt, and ${RUN_DIR}/nodes_discovery.stderr"
fi

echo "runtime_nodes=ready"
if [[ "${CM_LOCALIZATION_INITIALIZATION_MODE}" == "trusted_gnss_direct" ]]; then
    /usr/bin/python3 "${TRUSTED_GNSS_INITIALIZER}" \
        --min-stamp-sec "${CM_LOCALIZATION_TRUSTED_GNSS_MIN_STAMP_SEC}" \
        --max-age-sec "${CM_LOCALIZATION_TRUSTED_GNSS_MAX_AGE_SEC}" \
        --max-xy-std-m "${CM_LOCALIZATION_TRUSTED_GNSS_MAX_XY_STD_M}" \
        --max-yaw-std-deg "${CM_LOCALIZATION_TRUSTED_GNSS_MAX_YAW_STD_DEG}" \
        --wall-timeout-sec "${CM_LOCALIZATION_TRUSTED_GNSS_WALL_TIMEOUT_SEC}" \
        --output "${RUN_DIR}/trusted_gnss_direct_initialization.json" \
        >"${RUN_DIR}/trusted_gnss_direct_initialization.log" 2>&1 &
    TRUSTED_GNSS_INITIALIZER_PID="$!"
    echo "trusted_gnss_initializer_pid=${TRUSTED_GNSS_INITIALIZER_PID}"
fi

verify_trusted_gnss_initialization() {
    if [[ "${CM_LOCALIZATION_INITIALIZATION_MODE}" != "trusted_gnss_direct" ]]; then
        return 0
    fi
    local initializer_status=1
    if [[ -n "${TRUSTED_GNSS_INITIALIZER_PID}" ]]; then
        set +e
        wait "${TRUSTED_GNSS_INITIALIZER_PID}"
        initializer_status=$?
        set -e
        TRUSTED_GNSS_INITIALIZER_PID=""
    fi
    if ((initializer_status != 0)); then
        echo "trusted_gnss_initialization_status=${initializer_status}"
        return "${initializer_status}"
    fi
    if ! /usr/bin/python3 - "${RUN_DIR}/trusted_gnss_direct_initialization.json" <<'PY'
import json
import sys
from pathlib import Path

report = json.loads(Path(sys.argv[1]).read_text(encoding="utf-8"))
if report.get("status") != "PASS":
    raise SystemExit("trusted GNSS initializer report is not PASS")
if report.get("uses_ground_truth") is not False:
    raise SystemExit("trusted GNSS initializer must not consume ground truth")
if report.get("status_check", {}).get("solution_status") != "FIX":
    raise SystemExit("trusted GNSS initializer did not use an RTK FIX solution")
PY
    then
        return 1
    fi
    echo "trusted_gnss_initialization_status=0"
    return 0
}

if [[ "${AUTORACER_MODE}" == "race" ]]; then
    notify_info "The complete race stack is ready. Opening CarMaker and IPGMovie."
elif [[ "${AUTORACER_MODE}" == "planning_shadow" ]]; then
    notify_info "Localization and planning are ready. Opening CarMaker and IPGMovie."
else
    notify_info "Localization is ready. Opening CarMaker and IPGMovie."
fi

if [[ -n "${RUNTIME_PROBE_OUTPUT}" ]]; then
    mkdir -p "$(dirname "${RUNTIME_PROBE_OUTPUT}")"
    RUNTIME_PROBE_ARGS=(
        --output "${RUNTIME_PROBE_OUTPUT}"
        --sim-duration "${RUNTIME_PROBE_SIM_DURATION}"
        --wall-timeout "${RUNTIME_PROBE_WALL_TIMEOUT}"
        --clock-stall-timeout "${RUNTIME_PROBE_CLOCK_STALL_TIMEOUT}"
        --clock-stall-min-sim-duration "${RUNTIME_PROBE_CLOCK_STALL_MIN_SIM_DURATION}"
    )
    if [[ "${RUNTIME_PROBE_COMPACT}" == "1" ]]; then
        RUNTIME_PROBE_ARGS+=( --compact )
    fi
    if [[ "${RUNTIME_PROBE_POINTCLOUD}" == "0" ]]; then
        RUNTIME_PROBE_ARGS+=( --disable-pointcloud-subscription )
    fi
    /usr/bin/python3 "${RUNTIME_PROBE_SCRIPT}" \
        "${RUNTIME_PROBE_ARGS[@]}" \
        >"${RUN_DIR}/runtime_probe.log" 2>&1 &
    RUNTIME_PROBE_PID="$!"
    echo "runtime_probe_pid=${RUNTIME_PROBE_PID}"
fi

if [[ "${AUTORACER_MODE}" == "race" ]]; then
    RACE_PROBE_ARGS=(
        --course "${COURSE_PATH}"
        --output "${RUN_DIR}/race_runtime_report.json"
        --speed-limit-mps "${RACE_MAX_SPEED_MPS}"
    )
    if [[ "${RACE_DIAGNOSTIC_TRACE}" == "1" ]]; then
        RACE_PROBE_ARGS+=(
            --trace "${RUN_DIR}/race_diagnostic_trace.jsonl"
            --trace-period-sec "${RACE_DIAGNOSTIC_TRACE_PERIOD_SEC}"
        )
    fi
    /usr/bin/python3 "${PROJECT_DIR}/tools/race_runtime_probe.py" \
        "${RACE_PROBE_ARGS[@]}" \
        >"${RUN_DIR}/race_runtime_probe.log" 2>&1 &
    RACE_PROBE_PID="$!"
    echo "race_runtime_probe_pid=${RACE_PROBE_PID}"
fi

monitor_runtime_topics() {
    local deadline=$((SECONDS + RUNTIME_TOPIC_TIMEOUT_SEC))
    local fixposition_fix_ok=0
    local fixposition_gnss1_ok=0
    local fixposition_rawimu_ok=0
    local gnss_normalization_ok=0
    local imu_normalization_ok=0
    local lidar_ok=0
    local vehicle_status_ok=0
    local localization_ok=0
    local planning_ok=0
    local control_ok=0
    local runtime_ok=0
    local planning_status control_status runtime_status
    if [[ "${SENSOR_INPUT_MODE}" == "rc_canonical" ]]; then
        fixposition_fix_ok=1
        fixposition_gnss1_ok=1
        fixposition_rawimu_ok=1
    fi
    if [[ "${AUTORACER_MODE}" == "localization" ]]; then
        planning_ok=1
    fi
    if [[ "${AUTORACER_MODE}" != "race" ]]; then
        control_ok=1
        runtime_ok=1
    fi
    while ((SECONDS < deadline)); do
        if ((fixposition_fix_ok == 0)) && timeout 4 ros2 topic echo \
            /fixposition/fix --once --no-daemon \
            >"${RUN_DIR}/fixposition_fix_sample.yaml" 2>/dev/null; then
            fixposition_fix_ok=1
        fi
        if ((fixposition_gnss1_ok == 0)) && timeout 4 ros2 topic echo \
            /fixposition/gnss1 --once --no-daemon \
            >"${RUN_DIR}/fixposition_gnss1_sample.yaml" 2>/dev/null; then
            fixposition_gnss1_ok=1
        fi
        if ((fixposition_rawimu_ok == 0)) && timeout 4 ros2 topic echo \
            /fixposition/rawimu --once --no-daemon \
            >"${RUN_DIR}/fixposition_rawimu_sample.yaml" 2>/dev/null; then
            fixposition_rawimu_ok=1
        fi
        if ((gnss_normalization_ok == 0)) && timeout 4 ros2 topic echo \
            /sensing/gnss/pose_with_covariance --once --no-daemon \
            >"${RUN_DIR}/gnss_pose_with_covariance_sample.yaml" 2>/dev/null; then
            gnss_normalization_ok=1
        fi
        if ((imu_normalization_ok == 0)) && timeout 4 ros2 topic echo \
            /sensing/imu/imu_data --once --no-daemon \
            >"${RUN_DIR}/sensing_imu_sample.yaml" 2>/dev/null; then
            imu_normalization_ok=1
        fi
        if ((lidar_ok == 0)) && timeout 4 ros2 topic echo \
            /sensing/lidar/concatenated/pointcloud --once --no-daemon \
            --qos-reliability "${CM_LIDAR_QOS_RELIABILITY}" \
            >"${RUN_DIR}/lidar_sample.yaml" 2>/dev/null; then
            lidar_ok=1
        fi
        if ((vehicle_status_ok == 0)) && timeout 4 ros2 topic echo \
            /vehicle/status/velocity_status --once --no-daemon \
            >"${RUN_DIR}/vehicle_status_sample.yaml" 2>/dev/null; then
            vehicle_status_ok=1
        fi
        if ((localization_ok == 0)) && timeout 4 ros2 topic echo \
            /localization/kinematic_state --once --no-daemon \
            >"${RUN_DIR}/localization_sample.yaml" 2>/dev/null; then
            localization_ok=1
        fi
        if ((planning_ok == 0)) && timeout 4 ros2 topic echo \
            /planning/trajectory --once --no-daemon \
            >"${RUN_DIR}/planning_sample.yaml" 2>/dev/null; then
            planning_ok=1
        fi
        if ((control_ok == 0)) && timeout 4 ros2 topic echo \
            /control/command/control_cmd --once --no-daemon \
            >"${RUN_DIR}/control_sample.yaml" 2>/dev/null; then
            control_ok=1
        fi
        if ((runtime_ok == 0)) && timeout 4 ros2 topic echo \
            /system/race_runtime/state --once --full-length --no-daemon \
            >"${RUN_DIR}/race_runtime_candidate.yaml" 2>/dev/null; then
            if rg -q '"state": "ACTIVE"' "${RUN_DIR}/race_runtime_candidate.yaml"; then
                mv "${RUN_DIR}/race_runtime_candidate.yaml" \
                    "${RUN_DIR}/race_runtime_sample.yaml"
                runtime_ok=1
            fi
        fi
        if ((fixposition_fix_ok == 1 && fixposition_gnss1_ok == 1 && \
            fixposition_rawimu_ok == 1 && \
            gnss_normalization_ok == 1 && imu_normalization_ok == 1 && \
            lidar_ok == 1 && vehicle_status_ok == 1 && localization_ok == 1 && \
            planning_ok == 1 && control_ok == 1 && runtime_ok == 1)); then
            {
                echo "fixposition_fix=$([[ "${SENSOR_INPUT_MODE}" == "rc_canonical" ]] && echo disabled || echo online)"
                echo "fixposition_gnss1=$([[ "${SENSOR_INPUT_MODE}" == "rc_canonical" ]] && echo disabled || echo online)"
                echo "fixposition_rawimu=$([[ "${SENSOR_INPUT_MODE}" == "rc_canonical" ]] && echo disabled || echo online)"
                echo "gnss_normalization=online"
                echo "imu_normalization=online"
                echo "lidar=online"
                echo "vehicle_status=online"
                echo "localization=online"
                echo "planning=$([[ "${AUTORACER_MODE}" == "localization" ]] && echo disabled || echo online)"
                echo "control=$([[ "${AUTORACER_MODE}" == "race" ]] && echo online || echo disabled)"
                echo "race_runtime=$([[ "${AUTORACER_MODE}" == "race" ]] && echo active || echo disabled)"
                echo "verified_at=$(date --iso-8601=seconds)"
            } >"${STATUS_FILE}"
            if [[ "${AUTORACER_MODE}" == "race" ]]; then
                notify_info "LiDAR, localization, planning, control and safety are online."
            elif [[ "${AUTORACER_MODE}" == "planning_shadow" ]]; then
                notify_info "LiDAR, localization and planning are online."
            else
                notify_info "LiDAR and localization are online."
            fi
            return 0
        fi
        sleep 1
    done
    if [[ "${AUTORACER_MODE}" == "localization" ]]; then
        planning_status=disabled
    else
        planning_status=$([[ ${planning_ok} == 1 ]] && echo online || echo timeout)
    fi
    if [[ "${AUTORACER_MODE}" != "race" ]]; then
        control_status=disabled
        runtime_status=disabled
    else
        control_status=$([[ ${control_ok} == 1 ]] && echo online || echo timeout)
        runtime_status=$([[ ${runtime_ok} == 1 ]] && echo active || echo timeout)
    fi
    {
        echo "fixposition_fix=$([[ "${SENSOR_INPUT_MODE}" == "rc_canonical" ]] && echo disabled || ([[ ${fixposition_fix_ok} == 1 ]] && echo online || echo timeout))"
        echo "fixposition_gnss1=$([[ "${SENSOR_INPUT_MODE}" == "rc_canonical" ]] && echo disabled || ([[ ${fixposition_gnss1_ok} == 1 ]] && echo online || echo timeout))"
        echo "fixposition_rawimu=$([[ "${SENSOR_INPUT_MODE}" == "rc_canonical" ]] && echo disabled || ([[ ${fixposition_rawimu_ok} == 1 ]] && echo online || echo timeout))"
        echo "gnss_normalization=$([[ ${gnss_normalization_ok} == 1 ]] && echo online || echo timeout)"
        echo "imu_normalization=$([[ ${imu_normalization_ok} == 1 ]] && echo online || echo timeout)"
        echo "lidar=$([[ ${lidar_ok} == 1 ]] && echo online || echo timeout)"
        echo "vehicle_status=$([[ ${vehicle_status_ok} == 1 ]] && echo online || echo timeout)"
        echo "localization=$([[ ${localization_ok} == 1 ]] && echo online || echo timeout)"
        echo "planning=${planning_status}"
        echo "control=${control_status}"
        echo "race_runtime=${runtime_status}"
        echo "verified_at=$(date --iso-8601=seconds)"
    } >"${STATUS_FILE}"
    notify_error "Runtime topics did not become fully online. See ${RUN_DIR}."
    return 1
}

collect_runtime_monitor_after_probe() {
    local monitor_status

    if [[ -z "${RUNTIME_MONITOR_PID}" ]]; then
        echo "runtime_topic_monitor_status=disabled"
        return 0
    fi

    # A topic echo can already be inside its four-second timeout when the
    # runtime probe finishes.  Give that check five seconds to complete, but
    # never inherit the monitor's potentially long overall deadline.
    for _ in {1..20}; do
        if ! kill -0 "${RUNTIME_MONITOR_PID}" >/dev/null 2>&1; then
            break
        fi
        sleep 0.25
    done

    if kill -0 "${RUNTIME_MONITOR_PID}" >/dev/null 2>&1; then
        kill -TERM "${RUNTIME_MONITOR_PID}" >/dev/null 2>&1 || true
        wait "${RUNTIME_MONITOR_PID}" >/dev/null 2>&1 || true
        RUNTIME_MONITOR_PID=""
        echo "runtime_topic_monitor_status=1"
        echo "runtime_topic_monitor_completion=probe_grace_timeout"
        return 1
    fi

    set +e
    wait "${RUNTIME_MONITOR_PID}"
    monitor_status=$?
    set -e
    RUNTIME_MONITOR_PID=""
    echo "runtime_topic_monitor_status=${monitor_status}"
    return "${monitor_status}"
}

if [[ "${RUNTIME_TOPIC_MONITOR}" == "1" ]]; then
    monitor_runtime_topics &
    RUNTIME_MONITOR_PID="$!"
else
    echo "runtime_topic_monitor_process=disabled_by_contract"
fi

generate_planning_shadow_report() {
    while kill -0 "${CM_OFFICE_PID}" >/dev/null 2>&1; do
        if rg -q "Simulation stopped" "${LAUNCH_LOG}" 2>/dev/null; then
            for _ in 1 2 3; do
                if timeout 10 ros2 topic echo /planning/route_state --once \
                    --qos-reliability reliable \
                    --qos-durability transient_local \
                    --no-daemon >"${RUN_DIR}/final_route_state.yaml" 2>/dev/null; then
                    break
                fi
            done
            if /usr/bin/python3 "${PROJECT_DIR}/tools/planning_shadow_log_report.py" \
                --run-dir "${RUN_DIR}" \
                --course-dir "${COURSE_PATH}" \
                --workspace "${ROOT_DIR}" \
                --output "${RUN_DIR}/planning_shadow_report.json" \
                >"${RUN_DIR}/planning_shadow_report.log" 2>&1; then
                notify_info "Planning Shadow full-run report passed."
                return 0
            fi
            notify_error "Planning Shadow full-run report failed. See ${RUN_DIR}."
            return 1
        fi
        sleep 1
    done
    return 1
}

generate_race_contract_report() {
    local report="${RUN_DIR}/race_runtime_report.json"
    while kill -0 "${CM_OFFICE_PID}" >/dev/null 2>&1; do
        if [[ -f "${report}" ]] && rg -q '"result": "(PASS|FAIL)"' "${report}"; then
            if /usr/bin/python3 "${PROJECT_DIR}/tools/evaluate_tm99_race_contract.py" \
                --report "${report}" \
                --course "${COURSE_PATH}" \
                --speed-limit-mps "${RACE_MAX_SPEED_MPS}" \
                --output "${RUN_DIR}/race_contract_report.json" \
                >"${RUN_DIR}/race_contract_report.log" 2>&1; then
                notify_info "Race full-run contract passed."
                return 0
            fi
            notify_error "Race full-run contract failed. See ${RUN_DIR}."
            return 1
        fi
        if rg -q "Simulation stopped" "${LAUNCH_LOG}" 2>/dev/null; then
            for _ in {1..15}; do
                if [[ -f "${report}" ]] && \
                    rg -q '"result": "(PASS|FAIL)"' "${report}"; then
                    break
                fi
                sleep 1
            done
            if [[ ! -f "${report}" ]] || \
                ! rg -q '"result": "(PASS|FAIL)"' "${report}"; then
                notify_error "Race stopped without a terminal runtime report. See ${RUN_DIR}."
                return 1
            fi
        fi
        sleep 1
    done
    return 1
}

launch_cm_office

wait_for_manual_start() {
    local state_file="${RUN_DIR}/manual_start_runtime_state.yaml"
    local speed_file="${RUN_DIR}/manual_start_vehicle_speed.txt"
    local service_file="${RUN_DIR}/manual_start_service.txt"
    local key=""
    local speed=""
    local ready_announced=0
    local fault_announced=0

    if [[ "${GUI_START_GATE}" == "1" ]]; then
        notify_info "Waiting for the CarMaker GUI Start gate and stationary RC Simulator readiness."
    else
        notify_info "Waiting for stationary RC Simulator readiness. Press Q to stop."
    fi
    while kill -0 "${CM_OFFICE_PID}" >/dev/null 2>&1 && \
        kill -0 "${ROS_LAUNCH_PID}" >/dev/null 2>&1; do
        if timeout 10 ros2 topic echo /system/race_runtime/state --once \
            --qos-reliability reliable \
            --qos-durability transient_local \
            --full-length \
            --no-daemon >"${state_file}" 2>/dev/null; then
            if rg -q '"state": "FAULT"' "${state_file}"; then
                if ((fault_announced == 0)); then
                    notify_error "RC Simulator runtime reported FAULT before start. Press Q after reviewing ${RUN_DIR}."
                    fault_announced=1
                fi
            elif rg -q '"state": "IDLE"' "${state_file}" && \
                rg -q '"reason": "WAITING_FOR_START"' "${state_file}" && \
                rg -q '"ready": true' "${state_file}" && \
                rg -q '"control_enabled": false' "${state_file}" && \
                timeout 10 ros2 topic echo /vehicle/status/velocity_status \
                    --field longitudinal_velocity --once --no-daemon \
                    >"${speed_file}" 2>/dev/null; then
                speed="$(rg -m1 -o -- '-?[0-9]+([.][0-9]+)?([eE][+-]?[0-9]+)?' \
                    "${speed_file}" || true)"
                if [[ -n "${speed}" ]] && \
                    awk -v value="${speed}" \
                        'BEGIN { exit !(value >= -0.05 && value <= 0.05) }'; then
                    if ((ready_announced == 0)); then
                        echo "manual_start_precheck=PASS"
                        echo "manual_start_zero_speed_mps=${speed}"
                        if [[ "${GUI_START_GATE}" == "1" ]]; then
                            notify_info "CarMaker GUI Start accepted; RC Simulator is stationary and ready."
                        else
                            notify_info "RC Simulator is stationary and ready. [S] start once  [Q] stop"
                        fi
                        ready_announced=1
                    fi
                    if [[ "${GUI_START_GATE}" == "1" ]]; then
                        if timeout 10 ros2 service call /autoracer/race/start \
                            std_srvs/srv/Trigger '{}' >"${service_file}" 2>&1 && \
                            rg -q 'success=True' "${service_file}"; then
                            echo "gui_start_service=accepted"
                            notify_info "RC Simulator local start accepted from the CarMaker GUI gate."
                            return 0
                        fi
                        notify_error "RC Simulator local start request failed; the vehicle remains stopped."
                        return 1
                    fi
                else
                    ready_announced=0
                fi
            else
                ready_announced=0
            fi
        fi

        key=""
        if [[ "${MANUAL_START}" == "1" ]] && IFS= read -rsn1 -t 0.5 key; then
            case "${key}" in
                q|Q)
                    echo "manual_start_decision=Q"
                    return 2
                    ;;
                s|S)
                    if ((ready_announced == 0)); then
                        notify_error "Start ignored: the RC Simulator is not yet ready and stationary."
                        continue
                    fi
                    if timeout 10 ros2 service call /autoracer/race/start \
                        std_srvs/srv/Trigger '{}' >"${service_file}" 2>&1 && \
                        rg -q 'success=True' "${service_file}"; then
                        echo "manual_start_decision=S"
                        echo "manual_start_service=accepted"
                        notify_info "RC Simulator start accepted."
                        return 0
                    fi
                    notify_error "RC Simulator start request failed; the vehicle remains stopped."
                    ;;
            esac
        fi
    done
    return 1
}

if [[ "${MANUAL_START}" == "1" || "${GUI_START_GATE}" == "1" ]]; then
    manual_start_status=0
    wait_for_manual_start || manual_start_status=$?
    if ((manual_start_status == 2)); then
        exit 0
    fi
    if ((manual_start_status != 0)); then
        fail "RC Simulator exited before the manual start decision. See ${RUN_DIR}."
    fi
fi

bash "${PROJECT_DIR}/tools/configure_ipgmovie_localization_view.sh" 90 \
    >"${RUN_DIR}/ipgmovie_view.log" 2>&1 &
VIEW_HELPER_PID="$!"
echo "ipgmovie_view_helper_pid=${VIEW_HELPER_PID}"

if [[ "${AUTORACER_MODE}" == "planning_shadow" && "${MODE}" == "full" ]]; then
    generate_planning_shadow_report &
    PLANNING_REPORT_PID="$!"
    echo "planning_report_pid=${PLANNING_REPORT_PID}"
fi

if [[ "${AUTORACER_MODE}" == "race" && "${MODE}" == "full" ]]; then
    generate_race_contract_report &
    RACE_CONTRACT_PID="$!"
    echo "race_contract_pid=${RACE_CONTRACT_PID}"
fi

if [[ "${EXIT_AFTER_RUNTIME_PROBE}" == "1" ]]; then
    set +e
    wait "${RUNTIME_PROBE_PID}"
    probe_status=$?
    set -e
    RUNTIME_PROBE_PID=""
    echo "runtime_probe_status=${probe_status}"
    runtime_monitor_status=0
    collect_runtime_monitor_after_probe || runtime_monitor_status=$?
    initialization_status=0
    verify_trusted_gnss_initialization || initialization_status=$?
    if kill -0 "${CM_OFFICE_PID}" >/dev/null 2>&1; then
        kill -TERM "${CM_OFFICE_PID}" >/dev/null 2>&1 || true
    fi
    set +e
    wait "${CM_OFFICE_PID}"
    gui_status=$?
    set -e
    CM_OFFICE_PID=""
    echo "cm_office_status_after_probe=${gui_status}"
    if ((probe_status != 0)); then
        exit "${probe_status}"
    fi
    if ((initialization_status != 0)); then
        exit "${initialization_status}"
    fi
    exit "${runtime_monitor_status}"
fi

if [[ "${AUTORACER_MODE}" == "planning_shadow" && "${MODE}" == "full" ]]; then
    set +e
    wait "${PLANNING_REPORT_PID}"
    planning_report_status=$?
    set -e
    PLANNING_REPORT_PID=""
    echo "planning_report_status=${planning_report_status}"
    initialization_status=0
    verify_trusted_gnss_initialization || initialization_status=$?
    if kill -0 "${CM_OFFICE_PID}" >/dev/null 2>&1; then
        kill -TERM "${CM_OFFICE_PID}" >/dev/null 2>&1 || true
    fi
    set +e
    wait "${CM_OFFICE_PID}"
    gui_status=$?
    set -e
    CM_OFFICE_PID=""
    echo "cm_office_status_after_planning_report=${gui_status}"
    if ((planning_report_status != 0)); then
        exit "${planning_report_status}"
    fi
    exit "${initialization_status}"
fi

if [[ "${AUTORACER_MODE}" == "race" && "${MODE}" == "full" ]]; then
    set +e
    wait "${RACE_CONTRACT_PID}"
    race_contract_status=$?
    set -e
    RACE_CONTRACT_PID=""
    echo "race_contract_status=${race_contract_status}"
    initialization_status=0
    verify_trusted_gnss_initialization || initialization_status=$?
    if kill -0 "${CM_OFFICE_PID}" >/dev/null 2>&1; then
        kill -TERM "${CM_OFFICE_PID}" >/dev/null 2>&1 || true
    fi
    set +e
    wait "${CM_OFFICE_PID}"
    gui_status=$?
    set -e
    CM_OFFICE_PID=""
    echo "cm_office_status_after_race_contract=${gui_status}"
    if ((race_contract_status != 0)); then
        exit "${race_contract_status}"
    fi
    exit "${initialization_status}"
fi

set +e
wait "${CM_OFFICE_PID}"
gui_status=$?
set -e
CM_OFFICE_PID=""
echo "cm_office_status=${gui_status}"
initialization_status=0
verify_trusted_gnss_initialization || initialization_status=$?
if ((gui_status != 0)); then
    exit "${gui_status}"
fi
exit "${initialization_status}"
