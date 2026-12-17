#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd -P)"
cd "${ROOT_DIR}"

profile="full"
allow_network=false
for argument in "$@"; do
  case "${argument}" in
    --rc) profile="rc" ;;
    --allow-network) allow_network=true ;;
    *)
      echo "Usage: $0 [--rc] [--allow-network]" >&2
      exit 2
      ;;
  esac
done

AUTORACER_SOURCE_VENDOR_SETUP=false
AUTORACER_SOURCE_PRODUCT_SETUP=false
# shellcheck source=scripts/lib/workspace.bash
source "$ROOT_DIR/scripts/lib/workspace.bash"
autoracer_select_workspace "$ROOT_DIR" "$profile"
VENDOR_WS="$AUTORACER_VENDOR_WS"
# shellcheck source=scripts/ros_env.sh
source "${ROOT_DIR}/scripts/ros_env.sh"

if [[ "${profile}" == "rc" ]]; then
  rc_unused_localization_keys=(
    autoware_ar_tag_based_localizer
    autoware_geo_pose_projector
    autoware_lidar_marker_localizer
    autoware_pose_estimator_arbiter
    eagleye_geo_pose_fusion
    eagleye_gnss_converter
    eagleye_rt
    yabloc_common
    yabloc_image_processing
    yabloc_monitor
    yabloc_particle_filter
    yabloc_pose_initializer
  )
  rc_skip_keys="ament_python ${rc_unused_localization_keys[*]}"
  rc_build_paths=(
    "$AUTORACER_COMMON_WS/src" "${VENDOR_WS}/src"
    "${ROOT_DIR}/src/core"
    "${ROOT_DIR}/src/platform/rc"
  )
  rc_test_paths=("${ROOT_DIR}/src/core" "${ROOT_DIR}/src/platform/rc")

  if [[ "${allow_network}" == true ]]; then
    rosdep update
    rosdep install \
      --from-paths "${rc_build_paths[@]}" \
      --ignore-src \
      --default-yes \
      --dependency-types build \
      --dependency-types build_export \
      --dependency-types buildtool \
      --dependency-types buildtool_export \
      --dependency-types exec \
      --skip-keys "${rc_skip_keys}"
    rosdep install \
      --from-paths "${rc_test_paths[@]}" \
      --ignore-src \
      --default-yes \
      --dependency-types test \
      --skip-keys pytest
  else
    rosdep db >/dev/null
    rosdep check \
      --from-paths "${rc_build_paths[@]}" \
      --ignore-src \
      --dependency-types build \
      --dependency-types build_export \
      --dependency-types buildtool \
      --dependency-types buildtool_export \
      --dependency-types exec \
      --skip-keys "${rc_skip_keys}"
    rosdep check \
      --from-paths "${rc_test_paths[@]}" \
      --ignore-src \
      --dependency-types test \
      --skip-keys pytest
  fi
else
  rosdep update
  rosdep install --from-paths "$AUTORACER_COMMON_WS/src" "${VENDOR_WS}/src" "${ROOT_DIR}/src" --ignore-src -y -r
fi
