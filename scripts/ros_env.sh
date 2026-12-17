#!/usr/bin/env bash

if [[ "${BASH_SOURCE[0]}" == "${0}" ]]; then
  echo "source scripts/ros_env.sh from another script or shell"
  exit 0
fi

_autoracer_filter_path_var() {
  local var_name="$1"
  local blocked_prefix="$2"
  local value="${!var_name:-}"
  local filtered=""
  local entry

  [[ -n "${value}" ]] || return 0
  while IFS= read -r -d ':' entry; do
    [[ -n "${entry}" ]] || continue
    [[ "${entry}" == "${blocked_prefix}"* ]] && continue
    filtered="${filtered:+${filtered}:}${entry}"
  done < <(printf '%s:' "${value}")
  export "${var_name}=${filtered}"
}

_autoracer_filter_prefix() {
  local blocked_prefix="$1"
  local var_name
  for var_name in \
    AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH LD_LIBRARY_PATH \
    LIBRARY_PATH PKG_CONFIG_PATH PYTHONPATH PATH
  do
    _autoracer_filter_path_var "${var_name}" "${blocked_prefix}"
  done
}

_autoracer_filter_conda_paths() {
  local prefix
  for prefix in "/opt/anaconda3" "${HOME:-}/anaconda3" "${HOME:-}/miniconda3"; do
    [[ -n "${prefix}" ]] && _autoracer_filter_prefix "${prefix}"
  done
  export CMAKE_IGNORE_PREFIX_PATH="/opt/anaconda3${CMAKE_IGNORE_PREFIX_PATH:+:${CMAKE_IGNORE_PREFIX_PATH}}"
  export CMAKE_IGNORE_PATH="/opt/anaconda3/bin:/opt/anaconda3/include:/opt/anaconda3/lib${CMAKE_IGNORE_PATH:+:${CMAKE_IGNORE_PATH}}"
}

_autoracer_source_setup() {
  local setup_file="$1"
  local label="$2"
  local status=0
  if [[ ! -f "${setup_file}" ]]; then
    echo "[autoracer-env] Missing ${label} setup: ${setup_file}" >&2
    return 1
  fi
  set +u
  # shellcheck disable=SC1090
  source "${setup_file}" || status=$?
  if [[ "${_autoracer_had_nounset}" == "1" ]]; then
    set -u
  fi
  return "$status"
}

# Resolve from the selected script, even if an earlier shell sourced another product.
_autoracer_local_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd -P)"
if [[ -n "${AUTORACER_PRODUCT_ROOT:-}" && ! "${AUTORACER_PRODUCT_ROOT}" -ef "${_autoracer_local_root}" ]]; then
  echo "[autoracer-env] Foreign product root. Start a clean shell." >&2
  return 1
fi
AUTORACER_PRODUCT_ROOT="${_autoracer_local_root}"
unset _autoracer_local_root

# Check both the path from the shell and its resolved destination. Shared builds
# must not use a previously sourced private overlay, even from this checkout.
_autoracer_check_product_paths() {
  local name entry prefix
  local -a fields paths resolved
  for name in AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH \
              LIBRARY_PATH CPATH C_INCLUDE_PATH CPLUS_INCLUDE_PATH PKG_CONFIG_PATH PATH; do
    [[ -n "${!name:-}" ]] || continue
    IFS=: read -ra fields <<< "${!name}"
    paths=()
    for entry in "${fields[@]}"; do
      [[ -z "$entry" ]] || paths+=("$entry")
    done
    (( ${#paths[@]} )) || continue
    mapfile -d '' -t resolved < <(/usr/bin/realpath -mz -- "${paths[@]}")
    (( ${#resolved[@]} == ${#paths[@]} )) || return 1
    for entry in "${paths[@]}" "${resolved[@]}"; do
      [[ -n "$entry" ]] || continue
      if [[ "$entry/" == */.workspace/* ]]; then
        if [[ -n "$AUTORACER_COMMON_WS" && "${AUTORACER_BUILD_SHARED:-false}" != true ]]; then
          [[ "$entry/" == "$AUTORACER_VENDOR_WS/ros-deps/"* ]] && continue
          if [[ "$entry/" == "$AUTORACER_PRODUCT_WS/"* ]]; then
            [[ "$source_product" == true ]] && continue
          elif [[ "${AUTORACER_SOURCE_VENDOR_SETUP:-true}" == true &&
                  ( "$entry/" == "$AUTORACER_VENDOR_WS/"* || "$entry/" == "$AUTORACER_COMMON_WS/"* ) ]]; then
            continue
          fi
        fi
      elif [[ "$entry/" != */pilot-auto.x1/* ]]; then
        [[ "$entry/" == */install/* ]] || continue
        prefix="${entry%%/install/*}"
        prefix="${prefix%/install}"
        if [[ "$AUTORACER_PROFILE" == simulation &&
              ( "$prefix" -ef "$AUTORACER_PRODUCT_WS" || "$prefix" -ef "$AUTORACER_VENDOR_WS" ) ]]; then
          continue
        fi
        if [[ "$prefix" != */vendor_ws && "$prefix" != */vendor_ws_full &&
              "$entry" != */install/autoracer_* && ! -f "$prefix/scripts/ros_env.sh" &&
              ! -d "$prefix/install/share/autoracer_bringup" ]]; then
          continue
        fi
      fi
      echo "[autoracer-env] Foreign product overlay in ${name}. Start a clean shell." >&2
      return 1
    done
  done
}
source "$AUTORACER_PRODUCT_ROOT/scripts/lib/workspace.bash" || return 1
autoracer_select_workspace "$AUTORACER_PRODUCT_ROOT" "${AUTORACER_PROFILE:-rc}" || return 1
source_product="${AUTORACER_SOURCE_PRODUCT_SETUP:-${AUTORACER_SOURCE_LOCAL_SETUP:-true}}"
case "${AUTORACER_SOURCE_VENDOR_SETUP:-true}/$source_product" in
  true/true|true/false|false/false) ;;
  *) echo "[autoracer-env] Invalid setup selection. Product requires vendor dependencies." >&2; return 1 ;;
esac
_autoracer_check_product_paths || return 1
if [[ "${AUTORACER_BUILD_SHARED:-false}" != true && -d "$AUTORACER_VENDOR_WS/ros-deps/usr/include" ]]; then
  export CPATH="$AUTORACER_VENDOR_WS/ros-deps/usr/include${CPATH:+:$CPATH}"
fi
ROS_DISTRO_NAME="${ROS_DISTRO_NAME:-humble}"
ROS_SETUP="/opt/ros/${ROS_DISTRO_NAME}/setup.bash"

_autoracer_had_nounset=0
case $- in
  *u*) _autoracer_had_nounset=1 ;;
esac

unset AMENT_CURRENT_PREFIX COLCON_CURRENT_PREFIX
if [[ "${AUTORACER_FILTER_CONDA:-true}" == "true" ]]; then
  _autoracer_filter_conda_paths
fi
if [[ -x /usr/bin/protoc ]]; then
  export PATH="/usr/bin:${PATH}"
fi

_autoracer_source_setup "${ROS_SETUP}" "ROS" || return 1

if [[ "${AUTORACER_SOURCE_VENDOR_SETUP:-true}" == "true" ]]; then
  if [[ -n "$AUTORACER_COMMON_WS" ]]; then
    /usr/bin/python3 -I -B -S "$AUTORACER_PRODUCT_ROOT/scripts/lib/vendor.py" "$AUTORACER_PROFILE" \
      --installed "$source_product" || return 1
    _autoracer_source_setup "$AUTORACER_COMMON_WS/install/local_setup.bash" "shared underlay" || return 1
  fi
  _can_prefix="$AUTORACER_VENDOR_WS/ros-deps/opt/ros/humble"
  if [[ -d "$_can_prefix" && ! -d "/opt/ros/$ROS_DISTRO_NAME/share/can_msgs" ]]; then
    _autoracer_source_setup "$_can_prefix/share/can_msgs/local_setup.bash" "can_msgs" || return 1
    export CMAKE_PREFIX_PATH="$_can_prefix${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"
  fi
  unset _can_prefix
  _autoracer_source_setup "${AUTORACER_VENDOR_WS}/install/local_setup.bash" "vendor underlay" || return 1
fi

if [[ "${source_product}" == "true" ]]; then
  _autoracer_source_setup "${AUTORACER_PRODUCT_WS}/install/local_setup.bash" "product overlay" || return 1
fi

if [[ "${AUTORACER_FILTER_CONDA:-true}" == "true" ]]; then
  _autoracer_filter_conda_paths
fi

_autoracer_check_product_paths || return 1
