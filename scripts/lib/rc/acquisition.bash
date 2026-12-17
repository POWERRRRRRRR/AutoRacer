record_mapping() {
  local capture_mode="${1:-strict}"
  local camera="${RC_MAPPING_CAMERA:-off}"
  local site="${RC_MAPPING_SITE:-}"
  local label="${RC_MAPPING_LABEL:-}"
  local operator_name="${RC_MAPPING_OPERATOR:-$(id -un)}"
  local entered=""

  if (( INTERACTIVE == 1 )); then
    while [[ -z "${site}" ]]; do
      read -r -p '场地（必填）：' entered || return 1
      site="${entered}"
      if [[ -z "${site}" ]]; then
        warn "场地不能为空"
      fi
    done
    read -r -p '会话标签（可选，留空则只用时间戳）：' entered || return 1
    if [[ -n "${entered}" ]]; then
      label="${entered}"
    fi
  fi

  if (( INTERACTIVE == 1 )); then
    read -r -p '同时录制 ZED X 双目视频？[Y/n，默认 Y]：' entered || return 1
    case "${entered}" in
      ""|y|Y) camera=zedx ;;
      n|N) camera=off ;;
      *) fail "请输入 Y 或 n"; return 1 ;;
    esac
  fi
  case "${camera}" in off|zedx) ;; *) fail "RC_MAPPING_CAMERA 只能为 off 或 zedx"; return 1 ;; esac

  if [[ -z "${site}" ]]; then
    fail "非交互录制需要设置 RC_MAPPING_SITE"
    return 1
  fi
  if [[ ! -x "${MAPPING_RECORDING_HELPER}" ]]; then
    fail "建图录制组件不存在或不可执行：${MAPPING_RECORDING_HELPER}"
    return 1
  fi

  local command=(
    "${MAPPING_RECORDING_HELPER}"
    --site "${site}"
    --operator "${operator_name}"
  )
  if [[ "${camera}" == "zedx" ]]; then command+=(--camera zedx); fi
  if [[ "${capture_mode}" != "strict" ]]; then
    command+=(--capture-mode "${capture_mode}")
  fi
  if [[ -n "${label}" ]]; then
    command+=(--label "${label}")
  fi
  if is_verbose; then
    command+=(--verbose)
  fi
  if is_dry_run; then
    command+=(--dry-run)
  fi
  "${command[@]}"
}

record_vehicle_dynamics() {
  local measurement_mode="${1:-vehicle_dynamics}"
  if [[ ! -x "${VEHICLE_DYNAMICS_HELPER}" ]]; then
    fail "车辆动力学测量组件不存在或不可执行：${VEHICLE_DYNAMICS_HELPER}"
    return 1
  fi

  local command=(
    "${VEHICLE_DYNAMICS_HELPER}"
    --mode "${measurement_mode}"
    --operator "${RC_VEHICLE_DYNAMICS_OPERATOR:-$(id -un)}"
  )
  if [[ -n "${RC_VEHICLE_DYNAMICS_LABEL:-}" ]]; then
    command+=(--label "${RC_VEHICLE_DYNAMICS_LABEL}")
  fi
  if is_verbose; then
    command+=(--verbose)
  fi
  if is_dry_run; then
    command+=(--dry-run)
  fi
  "${command[@]}"
}

gnss_ndt_field_test() {
  if [[ -n "${ACTIVE_PID}" ]]; then
    fail "请先结束当前设备任务"
    return 1
  fi
  local command=(python3 "${FIELD_TEST_HELPER}"
    --imu-device "${IMU_DEVICE}" --g90-device "${G90_DEVICE}"
    --g90-com2-device "${G90_COM2_DEVICE}" --chassis-device "${CHASSIS_DEVICE}"
    --ntrip-config "${G90_NTRIP_CONFIG_FILE}")
  if is_dry_run; then
    print_command "${command[@]}" "$@"
    return 0
  fi
  ensure_environment || return 1
  local result=0
  "${command[@]}" "$@" <&0 &
  FIELD_TEST_PID="$!"
  wait "${FIELD_TEST_PID}" || result=$?
  FIELD_TEST_PID=""
  return "${result}"
}
