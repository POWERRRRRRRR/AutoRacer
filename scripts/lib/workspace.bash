# Explicit local underlays. Never accept a path from a different build profile.
autoracer_select_workspace() {
  local root profile="$2" vendor product common path
  root="$(cd "$1" && pwd -P)" || return 1
  case "$profile" in
    rc|full)
      common="$root/.workspace/common"
      vendor="$root/.workspace/$profile"
      product="$vendor/product"
      for path in "$root/.workspace" "$common" "$vendor" "$product" "$vendor/ros-deps" \
          {"$common","$vendor","$product"}/{src,build,install,log,install/local_setup.bash}; do
        if [[ -L "$path" ]]; then
          echo "Linked workspace component: $path" >&2
          return 1
        fi
      done ;;
    simulation)
      # Only the separately verified Plan 5 deployment includes this layout.
      [[ -n "${AUTORACER_SIMULATION_RELEASE:-}" && "$root" -ef "$AUTORACER_SIMULATION_RELEASE/product" &&
         -f "$AUTORACER_SIMULATION_RELEASE/source.sha256" && ! -e "$root/AutoRacer" ]] ||
        { echo "Unexpected simulation workspace" >&2; return 1; }
      common=""
      vendor="$root/vendor_ws"
      product="$root" ;;
    *) echo "Unknown AutoRacer profile" >&2; return 1 ;;
  esac
  if [[ "${AUTORACER_PROFILE:-$profile}" != "$profile" ||
        ( -n "${AUTORACER_VENDOR_WS:-}" && "$AUTORACER_VENDOR_WS" != "$vendor" && ! "$AUTORACER_VENDOR_WS" -ef "$vendor" ) ||
        ( -n "${AUTORACER_PRODUCT_WS:-}" && "$AUTORACER_PRODUCT_WS" != "$product" ) ||
        ( -n "${AUTORACER_COMMON_WS:-}" && "$AUTORACER_COMMON_WS" != "$common" ) ]]; then
    echo "Foreign product workspace or profile. Start a clean shell." >&2
    return 1
  fi
  export AUTORACER_PROFILE="$profile" AUTORACER_COMMON_WS="$common"
  export AUTORACER_VENDOR_WS="$vendor" AUTORACER_PRODUCT_WS="$product"
}

autoracer_build_environment() {
  autoracer_select_workspace "$1" "$2" || return 1
  if [[ "$2" == full ]]; then
    # Fixposition exports these two transitive libraries by name for GNU ld.
    export LIBRARY_PATH="$AUTORACER_VENDOR_WS/install/fixposition_driver_lib/lib:$AUTORACER_COMMON_WS/install/fpsdk_common/lib${LIBRARY_PATH:+:$LIBRARY_PATH}"
  fi
}
