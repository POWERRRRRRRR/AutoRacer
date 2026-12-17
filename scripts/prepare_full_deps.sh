#!/usr/bin/env bash
# Optional local fallback for Humble on Jammy arm64. No system package installation.
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd -P)"
source "$root/scripts/lib/workspace.bash"
autoracer_select_workspace "$root" full
vendor="$AUTORACER_VENDOR_WS"
target="$vendor/ros-deps"
if [[ $# != 2 || "$(dpkg --print-architecture)" != arm64 ]]; then
  echo "Usage: scripts/prepare_full_deps.sh <ros-humble-can-msgs.deb> <libpng++-dev.deb>" >&2
  exit 2
fi
check_package() {
  [[ -f "$1" && "$2" == "$(sha256sum <"$1" | cut -d' ' -f1)" ]] ||
    { echo "Unexpected or missing package: $1" >&2; exit 1; }
}
check_package "$1" 683717341c57816100ada35c35e63e6f4525a03413e864414be0626c705a78e1
check_package "$2" ab83c503321045115cb31f6c850cdf589082d0e04b6c48697e1849485dec40be
[[ -d "$vendor/src" && ! -L "$vendor" && ! -L "$target" && ! -e "$target" ]] ||
  { echo "Expected a prepared dependency workspace and absent ros-deps" >&2; exit 1; }
tmp="$(mktemp -d "$vendor/.ros-deps.XXXXXXXX")"
trap 'rm -rf -- "$tmp"' EXIT
dpkg-deb -x "$1" "$tmp"
dpkg-deb -x "$2" "$tmp"
test -f "$tmp/opt/ros/humble/share/can_msgs/local_setup.bash"
test -f "$tmp/usr/include/png++/image.hpp"
mv -T "$tmp" "$target"
