#!/usr/bin/env bash
# Repeat the repository boundary check on Linux with no host home, mounts, devices or network.
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd -P)"
case "${1:-}" in
  --tm99|--tm99-component) [[ $# == 3 && "$2" =~ ^(stream|ndt|coarse|sparse|fusion|covariance|response|fast)$ && "$3" =~ ^localization-series-[a-z0-9_]{8}$ ]] || exit 2 ;;
  --indoor) [[ $# == 6 || ( $# == 7 && "$6" =~ ^field(-(local|preview|width))?$ && "$7" =~ ^[0-9]{1,10}$ ) ]] || exit 2 ;;
  ""|--rc|--full) [[ $# -le 1 ]] || exit 2 ;;
  *) echo 'Usage: bash tests/verify_isolation.sh [--rc|--full|--indoor ...|--tm99 MODE SERIES|--tm99-component MODE SERIES]' >&2; exit 2 ;;
esac
extra=()
if [[ "${1:-}" == --tm99 || "${1:-}" == --tm99-component ]]; then
  src="$root/dist/tm99/pix/$3"
  [[ -d "$src" && ! -L "$src" ]] || exit 2
  extra=(--tmpfs "$root/dist" --tmpfs "$root/data/references")
  packet=paired.npy
  if [[ "$1" == --tm99-component ]]; then
    [[ "$2" != coarse && "$2" != sparse ]] || exit 2
    packet=packets.npy
  fi
  case "$2" in
    stream)
      [[ "$1" == --tm99 && -d "$src/agent" && ! -L "$src/agent" ]] || exit 2
      for f in pix_feedback.so map.pcd reference.csv; do
        [[ -f "$src/agent/$f" && ! -L "$src/agent/$f" ]] || exit 2
        extra+=(--ro-bind "$src/agent/$f" "/tmp/replay/$f")
      done ;;
    ndt|coarse|sparse)
      [[ -d "$src/lidar" && ! -L "$src/lidar" ]] || exit 2
      extra+=(--ro-bind "$src/lidar" /tmp/replay) ;;
    *)
      [[ -f "$src/$packet" && ! -L "$src/$packet" ]] || exit 2
      extra+=(--ro-bind "$src/$packet" /tmp/replay/packets.npy) ;;
  esac
fi
exec env -i PATH=/usr/bin:/bin LANG=C.UTF-8 USER=autoracer HOME=/tmp \
  PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 \
  ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=101 \
  bwrap --unshare-all --die-with-parent --ro-bind / / --dev /dev --proc /proc \
  --tmpfs /mnt --tmpfs /media --tmpfs /home --tmpfs /run --tmpfs /tmp \
  --ro-bind "$root" "$root" "${extra[@]}" --chdir "$root" bash -ec '
    if [[ "$1" == --tm99 || "${1:-}" == --tm99-component ]]; then
      export AUTORACER_PROFILE=full OPENBLAS_NUM_THREADS=1
      source scripts/ros_env.sh
      exec timeout --kill-after=5s 2700s python3 -B -u -m tests.tm99_nodes "$2" "$1"
    fi
    if [[ "$1" == --indoor ]]; then
      shift
      source scripts/ros_env.sh
      limit=150s
      if [[ "$5" =~ ^field(-(local|preview|width))?$ && $# == 6 ]]; then limit=1730s; fi
      exec timeout --kill-after=5s "$limit" python3 -B -u -m simulation.indoor.client "$@"
    elif [[ -n "$1" ]]; then
      if [[ "$1" == --full ]]; then
        export AUTORACER_PROFILE=full
      fi
      # Exercise the real interactive dispatcher in the empty device/network namespace only.
      timeout 100 python3 -B -S -m tests.verify_console
      python3 -B -S -c "from tests.test_headless import verify_rc; verify_rc()"
      source scripts/ros_env.sh
      # Only the RC underlay ships the C32 driver. Never borrow it from a
      # neighbouring install when checking the Hooke2 sensor stack.
      mapping_status=0
      RC_MAPPING_ROOT=/tmp/empty-site/mapping bash scripts/autoracer_rc_recording.sh \
        --dry-run --site isolated >/tmp/mapping-check.txt 2>&1 || mapping_status=$?
      if [[ "$1" == --full ]]; then
        (( mapping_status != 0 )) && grep -q "当前环境找不到 lslidar_driver" /tmp/mapping-check.txt ||
          { cat /tmp/mapping-check.txt >&2; exit 1; }
      else
        (( mapping_status == 0 )) && grep -q "LiDAR 网络：未就绪" /tmp/mapping-check.txt ||
          { cat /tmp/mapping-check.txt >&2; exit 1; }
      fi
      test ! -e /tmp/empty-site
      packages=(autoracer_planning autoracer_rc_bringup)
      if [[ "$1" == --full ]]; then
        packages+=(autoracer_hooke2_bringup autoracer_hooke2_adapter hooke2_interface hooke2_msgs can_driver hooke2_description)
      fi
      for pkg in "${packages[@]}"; do
        prefix="$(ros2 pkg prefix "$pkg")"
        [[ "$prefix" == "$AUTORACER_PRODUCT_WS/install/$pkg" ]] || { echo "Unexpected prefix $prefix" >&2; exit 1; }
      done
      if [[ "$1" == --full ]]; then
        python3 -B -m tests.verify_ros --hooke2
      fi
      g++ -std=c++14 -Wall -Wextra -Werror -Isrc/platform/hooke2/hooke2_interface/include \
        src/platform/hooke2/hooke2_interface/test/test_command_age.cpp -o /tmp/command_age
      /tmp/command_age
      export QT_QPA_PLATFORM=offscreen
      for suite in "$AUTORACER_PRODUCT_WS"/build/autoracer_rc_adapter/test_{c32_pointcloud_adapter,rc_serial_protocol,rc_vehicle_kinematics,rc_vehicle_state} \
                   "$AUTORACER_PRODUCT_WS"/build/autoracer_rc_visualization/test_{runtime_monitor,trajectory_display}; do
        "$suite"
      done
      python3 -B -m tests.verify_ros
      timeout --kill-after=5s 120s python3 -B -m tests.verify_chain
      timeout --kill-after=5s 120s python3 -B -m tests.verify_localization
      python3 -B -m pytest -q -p no:cacheprovider --tb=short src/core/*/test src/platform/rc/*/test
      python3 -B -m pytest -q -p no:cacheprovider --tb=short src/platform/hooke2/*/test/test_sensing_boundary.py
    else
      python3 -B -S -m tests.verify
    fi
  ' verify-isolation "${@:-}"
