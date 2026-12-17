# Private device and observation functions. No command parsing or task selection.
(return 0 2>/dev/null) || { echo "请使用 ./AutoRacer" >&2; exit 2; }
set -Eeuo pipefail

# Keep the ROS 2 Humble runtime on Ubuntu's distro-managed Python packages.
export PYTHONNOUSERSITE=1

PRODUCT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
MAPPING_RECORDING_HELPER="${PRODUCT_ROOT}/scripts/autoracer_rc_recording.sh"
VEHICLE_DYNAMICS_HELPER="${PRODUCT_ROOT}/scripts/autoracer_rc_vehicle_dynamics.sh"
RUN_RECORDING_HELPER="${PRODUCT_ROOT}/scripts/autoracer_rc_run_recording.py"
FIELD_TEST_HELPER="${PRODUCT_ROOT}/scripts/autoracer_rc_gnss_ndt_field_test.py"
FIELD_TEST_PID=""
G90_PARAM_FILE="${RC_G90_PARAM_FILE:-${PRODUCT_ROOT}/src/platform/rc/autoracer_rc_bringup/config/rc/g90.param.yaml}"
source "${PRODUCT_ROOT}/scripts/lib/rc/ports.bash"
ACTIVE_PID=""
ACTIVE_OWNER=""
CLEANUP_FAILED=0
CLEANUP_FORCED=0
ACTIVE_LABEL=""
ACTIVE_LOG=""
SESSION_ROOT=""
TASK_INDEX=0
ENV_READY=0
INTERACTIVE=0
VERBOSE=0

LAST_RATE=""
LAST_FIELD_OUTPUT=""
LAST_VALUE=""
LAST_SAMPLE_FILE=""
G90_RAW_KIND="unknown"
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


source "${PRODUCT_ROOT}/scripts/lib/rc/console.bash"
source "${PRODUCT_ROOT}/scripts/lib/rc/process.bash"
source "${PRODUCT_ROOT}/scripts/lib/rc/sensors.bash"
source "${PRODUCT_ROOT}/scripts/lib/rc/acquisition.bash"
