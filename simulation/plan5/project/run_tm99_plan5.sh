#!/usr/bin/env bash
set -euo pipefail

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "${PROJECT_DIR}/.." && pwd)"
AUTORACER_DIR="${ROOT_DIR}/autoracer_hooke"

# TM99 product defaults are bound at this deployment entry, not in the
# reusable Autoware launch or EKF implementation.  Localization admission and
# health policy remain the V110/V110.2 qualified single-EKF chain.  The race
# course, observation cadence and actuation/controller envelope below are the
# exact V56 combination that subsequently passed the frozen 15-minute full-
# route contract; keeping them together prevents an untested mix of defaults.
# Runtime observation now uses the separately qualified Hooke2 Pandar40
# contract.  M0 remains the immutable Pandar64-built map, so changing the
# competition sensor never rewrites the map's construction provenance.
DEFAULT_PROFILE="${PROJECT_DIR}/docs/evidence/tm99_plan5_empirical_rtk_fusion_v7/tm99_empirical_downhill_gnss_profile_1m_v2.json"
DEFAULT_EKF_CONFIG="${PROJECT_DIR}/config/tm99_ekf_competition_high_dynamics_smoothing1_v19.param.yaml"
DEFAULT_MODIFIER_CONFIG="${PROJECT_DIR}/config/tm99_pose_covariance_modifier_official_ekf_v110.param.yaml"
DEFAULT_NDT_ONLY_MODIFIER_CONFIG="${PROJECT_DIR}/config/tm99_pose_covariance_modifier_official_ekf_v110_ndt_control.param.yaml"
DEFAULT_RUNTIME_CONFIG="${PROJECT_DIR}/config/tm99_race_runtime_industry_integrity_v110_2.param.yaml"
DEFAULT_EKF_OVERLAY_SETUP="${AUTORACER_DIR}/industry_v110_merged_install/local_setup.bash"
DEFAULT_MAP="${AUTORACER_DIR}/maps/tm99_uphill_official_axes_corrected_propagated_20260716"
DEFAULT_COURSE="${AUTORACER_DIR}/courses/tm99_downhill_full_0000_10650_race_competition_v56_v12geometry_two_heading_repairs"
DEFAULT_TESTRUN="AutoracerRace_TM99_Downhill_Full_Hooke2Pandar40_V1"
DEFAULT_LIDAR_PROFILE="${PROJECT_DIR}/Data/Sensor/LidarRSI_Pandar40"
DEFAULT_RUNTIME_SENSOR_CONTRACT="${PROJECT_DIR}/config/tm99_hooke2_pandar40_runtime_sensor_v1.json"
DEFAULT_RACE_CONTROL_CONFIG="${PROJECT_DIR}/config/tm99_race_controller_competition_15min_terminal_yaw_v43.param.yaml"
DEFAULT_RACE_GATE_CONFIG="${PROJECT_DIR}/config/tm99_vehicle_cmd_gate_competition_14min_jerk_consistent_v16.param.yaml"

# Preserve content-addressed experiment overrides.  Every selected file is
# validated and included in run_contract_sha256.txt by the lower-level runner.
PROFILE="${CM_FIXPOSITION_QUALITY_PROFILE_JSON:-${DEFAULT_PROFILE}}"

variant="fusion"
if [[ $# -gt 0 ]]; then
  case "$1" in
    fusion|ndt-only)
      variant="$1"
      shift
      ;;
    --smoke)
      # No explicit variant means the qualified TM99 product: fusion enabled.
      ;;
    *)
      echo "Usage: $0 [fusion|ndt-only] [--smoke [seconds]]" >&2
      exit 2
      ;;
  esac
fi

case "${variant}" in
  ndt-only)
    # Fair control: keep the same modifier, raw-NDT topic, QoS and official EKF
    # as the fusion arm.  Only GNSS x/y admission differs in the parameter
    # file.  Disabling the node itself would change the graph and invalidate
    # the runtime NDT-health comparison.
    export CM_LOCALIZATION_USE_GNSS_FUSION=true
    SELECTED_MODIFIER_CONFIG="${DEFAULT_NDT_ONLY_MODIFIER_CONFIG}"
    ;;
  fusion)
    export CM_LOCALIZATION_USE_GNSS_FUSION=true
    SELECTED_MODIFIER_CONFIG="${DEFAULT_MODIFIER_CONFIG}"
    ;;
esac

[[ -s "${PROFILE}" ]] || {
  echo "Missing Plan5 GNSS profile: ${PROFILE}" >&2
  exit 1
}

# CarMaker publishes the V56-qualified receiver-like, route-correlated 10 Hz
# GNSS stream from
# the frozen empirical TM99 profile.  The modifier admits qualified x/y GNSS
# as a second pose measurement to the same official EKF; NDT remains byte
# exact and no GNSS-only localization path exists.
export CM_FIXPOSITION_PROFILE=tm99_dynamic
export CM_MAP_INPUT_FIXPOSITION_PROFILE=pilot_like
export CM_FIXPOSITION_QUALITY_PROFILE_JSON="${PROFILE}"
export CM_FIXPOSITION_NOISE_SEED="${CM_FIXPOSITION_NOISE_SEED:-20260606}"
export CM_FIXPOSITION_POSITION_PUBLISH_PERIOD_SEC="${CM_FIXPOSITION_POSITION_PUBLISH_PERIOD_SEC:-0.1}"
export CM_LOCALIZATION_EKF_OVERLAY_SETUP="${CM_LOCALIZATION_EKF_OVERLAY_SETUP:-${DEFAULT_EKF_OVERLAY_SETUP}}"
export CM_LOCALIZATION_EKF_PARAM_PATH="${CM_LOCALIZATION_EKF_PARAM_PATH:-${DEFAULT_EKF_CONFIG}}"
export CM_LOCALIZATION_MODIFIER_PARAM_PATH="${CM_LOCALIZATION_MODIFIER_PARAM_PATH:-${SELECTED_MODIFIER_CONFIG}}"
export CM_RACE_RUNTIME_PARAM_PATH="${CM_RACE_RUNTIME_PARAM_PATH:-${DEFAULT_RUNTIME_CONFIG}}"
export CM_LIDAR_QOS_RELIABILITY="${CM_LIDAR_QOS_RELIABILITY:-reliable}"
export CM_LIDAR_MAX_RANGE_M="${CM_LIDAR_MAX_RANGE_M:-200}"
export CM_LIDAR_POS_BASE_M="${CM_LIDAR_POS_BASE_M:-1.90 0 1.384}"
export CM_LIDAR_RPY_BASE_DEG="${CM_LIDAR_RPY_BASE_DEG:-0 0 90}"
export CM_LIDAR_BEAM_PROFILE_PATH="${CM_LIDAR_BEAM_PROFILE_PATH:-${DEFAULT_LIDAR_PROFILE}}"

# Bind the canonical TM99 product world and route.  This changes no map,
# scene, TestRun, planning or control asset; it only makes the qualified
# existing identities the no-argument product entry.
export PILOT_GUI_MODE="${PILOT_GUI_MODE:-race}"
export PILOT_GUI_MAP_PATH="${PILOT_GUI_MAP_PATH:-${DEFAULT_MAP}}"
export PILOT_GUI_COURSE_PATH="${PILOT_GUI_COURSE_PATH:-${DEFAULT_COURSE}}"
export PILOT_GUI_TESTRUN="${PILOT_GUI_TESTRUN:-${DEFAULT_TESTRUN}}"
export PILOT_GUI_LIDAR_PROFILE="${PILOT_GUI_LIDAR_PROFILE:-${DEFAULT_LIDAR_PROFILE}}"
export PILOT_GUI_RUNTIME_SENSOR_CONTRACT="${PILOT_GUI_RUNTIME_SENSOR_CONTRACT:-${DEFAULT_RUNTIME_SENSOR_CONTRACT}}"
export PILOT_GUI_TSTOP_SEC="${PILOT_GUI_TSTOP_SEC:-1100}"
export PILOT_GUI_RUNTIME_TOPIC_TIMEOUT_SEC="${PILOT_GUI_RUNTIME_TOPIC_TIMEOUT_SEC:-1400}"
export PILOT_GUI_RACE_CONTROL_PARAM_FILE="${PILOT_GUI_RACE_CONTROL_PARAM_FILE:-${DEFAULT_RACE_CONTROL_CONFIG}}"
export PILOT_GUI_RACE_GATE_PARAM_FILE="${PILOT_GUI_RACE_GATE_PARAM_FILE:-${DEFAULT_RACE_GATE_CONFIG}}"
export PILOT_GUI_RACE_MAX_ACCEL_MPS2="${PILOT_GUI_RACE_MAX_ACCEL_MPS2:-4.0}"
export PILOT_GUI_RACE_MAX_DECEL_MPS2="${PILOT_GUI_RACE_MAX_DECEL_MPS2:--4.0}"
export PILOT_GUI_RACE_LOOKAHEAD_DISTANCE_M="${PILOT_GUI_RACE_LOOKAHEAD_DISTANCE_M:-170.0}"
export PILOT_GUI_RACE_VEHICLE_MAX_ACCEL_MPS2="${PILOT_GUI_RACE_VEHICLE_MAX_ACCEL_MPS2:-4.0}"
export PILOT_GUI_RACE_FULL_GAS_ACCEL_MPS2="${PILOT_GUI_RACE_FULL_GAS_ACCEL_MPS2:-4.0}"
export PILOT_GUI_RACE_FULL_BRAKE_DECEL_MPS2="${PILOT_GUI_RACE_FULL_BRAKE_DECEL_MPS2:-10.4}"
export PILOT_GUI_RACE_BRAKE_RESERVE_KNEE_MPS2="${PILOT_GUI_RACE_BRAKE_RESERVE_KNEE_MPS2:-3.6}"
export PILOT_GUI_RACE_MAX_COMBINED_ACCEL_MPS2="${PILOT_GUI_RACE_MAX_COMBINED_ACCEL_MPS2:-7.5}"
# Do not impose an additional product-entry speed cap.  The validated course
# remains authoritative for lateral acceleration, steering angle/rate and
# longitudinal limits; 100 m/s is deliberately above its 17.49 m/s peak and
# is therefore non-binding.
export PILOT_GUI_RACE_MAX_SPEED_MPS="${PILOT_GUI_RACE_MAX_SPEED_MPS:-100.0}"
export PILOT_GUI_RUNTIME_PROBE_POINTCLOUD="${PILOT_GUI_RUNTIME_PROBE_POINTCLOUD:-0}"

# The generic GUI runner intentionally keeps a desktop session open after a
# bounded smoke reaches tstop.  A product smoke is an automated acceptance
# command, so make the existing observer probe own its normal shutdown.  This
# affects only --smoke; a full race still exits through the race-contract
# process after FINISHED/STOP_CONFIRMED.
if [[ "${1:-}" == "--smoke" ]]; then
  smoke_duration_sec="${2:-75}"
  export PILOT_GUI_RUNTIME_PROBE_OUTPUT="${PILOT_GUI_RUNTIME_PROBE_OUTPUT:-/tmp/tm99_plan5_smoke_${$}_runtime_probe.json}"
  export PILOT_GUI_RUNTIME_PROBE_SIM_DURATION_SEC="${PILOT_GUI_RUNTIME_PROBE_SIM_DURATION_SEC:-${smoke_duration_sec}}"
  export PILOT_GUI_RUNTIME_PROBE_WALL_TIMEOUT_SEC="${PILOT_GUI_RUNTIME_PROBE_WALL_TIMEOUT_SEC:-600}"
  export PILOT_GUI_EXIT_AFTER_RUNTIME_PROBE="${PILOT_GUI_EXIT_AFTER_RUNTIME_PROBE:-1}"
fi

exec "${PROJECT_DIR}/run_pilot_localization_gui.sh" "$@"
