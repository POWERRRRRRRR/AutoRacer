#!/usr/bin/env bash
set -euo pipefail
PRODUCT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd -P)"
case "${1:-}" in
  "") profile=full; manifest=vendor-packages.tsv ;;
  --rc) profile=rc; manifest=vendor-packages-rc.tsv ;;
  *) echo "Usage: $0 [--rc]" >&2; exit 2 ;;
esac
[[ $# -le 1 ]] || exit 2
export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
source "$PRODUCT_ROOT/scripts/lib/workspace.bash"
autoracer_select_workspace "$PRODUCT_ROOT" "$profile"
exec 9>"$PRODUCT_ROOT/.workspace/vendor.lock"
flock 9
python3 -B -S "$PRODUCT_ROOT/scripts/lib/vendor.py" "$profile"

# Both profiles consume the same built underlay. Build it against ROS alone.
common_list="$PRODUCT_ROOT/dependencies/vendor-common.tsv"
mapfile -t common_packages < <(cut -f1 "$common_list")
mapfile -t private_packages < <(LC_ALL=C comm -23 \
  <(cut -f1 "$PRODUCT_ROOT/dependencies/$manifest" | LC_ALL=C sort) \
  <(cut -f1 "$common_list" | LC_ALL=C sort))
(( ${#common_packages[@]} && ${#private_packages[@]} )) || exit 1
compile_packages() {
  colcon build --base-paths src --symlink-install \
    --parallel-workers "${COLCON_PARALLEL_WORKERS:-4}" "$@" --cmake-args \
    -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE="${CMAKE_BUILD_TYPE:-Release}" \
    "-DCMAKE_CXX_FLAGS=${CMAKE_CXX_FLAGS:-} -I$AUTORACER_COMMON_WS/install/autoware_lanelet2_extension/include"
}

(
  cd "$AUTORACER_COMMON_WS"
  AUTORACER_BUILD_SHARED=true
  AUTORACER_SOURCE_VENDOR_SETUP=false
  AUTORACER_SOURCE_PRODUCT_SETUP=false
  source "$PRODUCT_ROOT/scripts/ros_env.sh"
  compile_packages --allow-overriding autoware_adapi_v1_msgs autoware_internal_planning_msgs \
    autoware_lanelet2_extension autoware_map_msgs autoware_perception_msgs autoware_utils_geometry \
    --packages-select "${common_packages[@]}"
)

AUTORACER_SOURCE_VENDOR_SETUP=false
AUTORACER_SOURCE_PRODUCT_SETUP=false
source "$PRODUCT_ROOT/scripts/ros_env.sh"
_autoracer_source_setup "$AUTORACER_COMMON_WS/install/local_setup.bash" "shared underlay"
autoracer_build_environment "$PRODUCT_ROOT" "$profile"
cd "$AUTORACER_VENDOR_WS"
compile_packages --packages-select "${private_packages[@]}"
