#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
AUTORACER_WORKSPACE="${SCRIPT_DIR}/../autoracer_hooke"
ROS_SETUP="/opt/ros/humble/setup.bash"
AUTORACER_VENDOR_SETUP="${AUTORACER_WORKSPACE}/vendor_ws/install/local_setup.bash"
AUTORACER_SETUP="${AUTORACER_WORKSPACE}/install/setup.bash"

prepend_path()
{
    local var_name="$1"
    local value="$2"
    [[ -e "${value}" ]] || return 0
    local current="${!var_name:-}"
    case ":${current}:" in
        *":${value}:"*) ;;
        *) export "${var_name}=${value}${current:+:${current}}" ;;
    esac
}

if [[ -f "${ROS_SETUP}" ]]; then
    set +u
    # shellcheck disable=SC1090
    source "${ROS_SETUP}"
    set -u
fi

if [[ -f "${AUTORACER_VENDOR_SETUP}" ]]; then
    set +u
    # shellcheck disable=SC1090
    source "${AUTORACER_VENDOR_SETUP}"
    set -u
fi

if [[ -f "${AUTORACER_SETUP}" ]]; then
    set +u
    # shellcheck disable=SC1090
    source "${AUTORACER_SETUP}"
    set -u
fi

export ROS_DISTRO="${ROS_DISTRO:-humble}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
export DISPLAY="${DISPLAY:-:0}"
export XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-/run/user/$(id -u)}"
export __NV_PRIME_RENDER_OFFLOAD=1
export __GLX_VENDOR_LIBRARY_NAME=nvidia
export __VK_LAYER_NV_optimus=NVIDIA_only
export VK_ICD_FILENAMES="${VK_ICD_FILENAMES:-/usr/share/vulkan/icd.d/nvidia_icd.json}"

prepend_path AMENT_PREFIX_PATH "/opt/ros/humble"
prepend_path AMENT_PREFIX_PATH "${AUTORACER_WORKSPACE}/install"
prepend_path COLCON_PREFIX_PATH "/opt/ros/humble"
prepend_path COLCON_PREFIX_PATH "${AUTORACER_WORKSPACE}/install"

prepend_path LD_LIBRARY_PATH "/lib/x86_64-linux-gnu"
prepend_path LD_LIBRARY_PATH "/usr/lib/x86_64-linux-gnu"
prepend_path LD_LIBRARY_PATH "/opt/ros/humble/lib/x86_64-linux-gnu"
prepend_path LD_LIBRARY_PATH "/opt/ros/humble/lib"

shopt -s nullglob
for lib_dir in "${AUTORACER_WORKSPACE}/install"/*/lib; do
    prepend_path LD_LIBRARY_PATH "${lib_dir}"
done
shopt -u nullglob

cd "${SCRIPT_DIR}"

CM_RUNTIME_ARGS=()
if [[ -n "${CM_DESKTOP_TACCEL:-}" ]]; then
    if [[ ! "${CM_DESKTOP_TACCEL}" =~ ^[0-9]+([.][0-9]+)?$ ]]; then
        echo "Invalid CM_DESKTOP_TACCEL: ${CM_DESKTOP_TACCEL}" >&2
        exit 2
    fi
    CM_RUNTIME_ARGS+=( -taccel "${CM_DESKTOP_TACCEL}" )
fi
if [[ -n "${CM_DESKTOP_TSTOP:-}" ]]; then
    if [[ ! "${CM_DESKTOP_TSTOP}" =~ ^[0-9]+([.][0-9]+)?$ ]]; then
        echo "Invalid CM_DESKTOP_TSTOP: ${CM_DESKTOP_TSTOP}" >&2
        exit 2
    fi
    CM_RUNTIME_ARGS+=( -tstop "${CM_DESKTOP_TSTOP}" )
fi

exec "./src/CarMaker.linux64" "$@" "${CM_RUNTIME_ARGS[@]}"
