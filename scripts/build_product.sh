#!/usr/bin/env bash
set -euo pipefail

PRODUCT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd -P)"

profile="full"
case "${1:-}" in
  "") ;;
  --rc) profile="rc" ;;
  *)
    echo "Usage: $0 [--rc]" >&2
    exit 2
    ;;
esac
[[ $# -le 1 ]] || {
  echo "Usage: $0 [--rc]" >&2
  exit 2
}

export PYTHONNOUSERSITE=1
AUTORACER_SOURCE_VENDOR_SETUP=true
AUTORACER_SOURCE_PRODUCT_SETUP=false
# shellcheck source=scripts/lib/workspace.bash
source "$PRODUCT_ROOT/scripts/lib/workspace.bash"
autoracer_build_environment "$PRODUCT_ROOT" "$profile"
# shellcheck source=scripts/ros_env.sh
source "${PRODUCT_ROOT}/scripts/ros_env.sh"

mkdir -p "$AUTORACER_PRODUCT_WS"
cd "$AUTORACER_PRODUCT_WS"
if [[ "${profile}" == "rc" ]]; then
  colcon build \
    --base-paths "$PRODUCT_ROOT/src/core" "$PRODUCT_ROOT/src/platform/rc" \
    --symlink-install \
    --parallel-workers "${COLCON_PARALLEL_WORKERS:-4}" \
    --packages-up-to autoracer_bringup autoracer_rc_bringup autoracer_rc_visualization \
    --cmake-args -DCMAKE_BUILD_TYPE="${CMAKE_BUILD_TYPE:-Release}"
else
  colcon build \
    --base-paths "$PRODUCT_ROOT/src/core" "$PRODUCT_ROOT/src/platform" \
    --symlink-install \
    --parallel-workers "${COLCON_PARALLEL_WORKERS:-4}" \
    --packages-up-to \
      autoracer_bringup \
      autoracer_hooke2_bringup \
      autoracer_rc_bringup \
      autoracer_rc_visualization \
    --cmake-args -DCMAKE_BUILD_TYPE="${CMAKE_BUILD_TYPE:-Release}"
fi
/usr/bin/python3 -I -B -S "$PRODUCT_ROOT/scripts/lib/vendor.py" "$profile" --installed true
