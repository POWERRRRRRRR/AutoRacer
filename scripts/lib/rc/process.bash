ensure_session_root() {
  if [[ -n "${SESSION_ROOT}" ]]; then
    return 0
  fi
  SESSION_ROOT="$(mktemp -d /tmp/autoracer-rc.XXXXXX)"
  export ROS_LOG_DIR="${SESSION_ROOT}/ros-cli"
  mkdir -p "${ROS_LOG_DIR}"
  verbose_info "本次入口日志：${SESSION_ROOT}"
}

start_launch() {
  local label="$1"
  shift

  if [[ -n "${ACTIVE_PID}" ]]; then
    fail "已有任务运行：${ACTIVE_LABEL}"
    return 1
  fi

  verbose_info "启动：${label}"
  print_command "$@"
  if is_dry_run; then
    return 0
  fi

  ensure_environment || return 1
  ensure_session_root || return 1
  TASK_INDEX=$((TASK_INDEX + 1))
  local task_name
  task_name="${label//[^[:alnum:]_-]/_}"
  ACTIVE_LOG="${SESSION_ROOT}/${TASK_INDEX}-${task_name}.log"
  local ros_log_dir="${SESSION_ROOT}/${TASK_INDEX}-${task_name}-ros"
  mkdir -p "${ros_log_dir}" || return 1

  read -r ACTIVE_OWNER </proc/sys/kernel/random/uuid || return 1
  AUTORACER_RC_OWNER="$ACTIVE_OWNER" ROS_LOG_DIR="${ros_log_dir}" setsid "$@" </dev/null >"${ACTIVE_LOG}" 2>&1 &
  ACTIVE_PID="$!"
  ACTIVE_LABEL="${label}"

  sleep 1
  if ! kill -0 "${ACTIVE_PID}" >/dev/null 2>&1; then
    fail "${label} 启动后立即退出"
    tail -n 40 "${ACTIVE_LOG}" >&2 || true
    stop_active || true
    return 1
  fi
  verbose_ok "${label} 已启动，PID/PGID=${ACTIVE_PID}"
}

stop_owned_group() {
  local role="$1" pid="$2" owner="$3" result
  if ! result="$(python3 "$RUN_RECORDING_HELPER" stop-group --role "$role" --pgid "$pid" --owner "$owner")"; then
    CLEANUP_FAILED=1
    warn "$role 进程组 $pid 未确认回收，不向未核实归属的进程发送信号"
    return 1
  fi
  wait "$pid" 2>/dev/null || true
  if [[ "$result" == forced ]]; then
    CLEANUP_FORCED=1
    warn "$role 进程组 $pid 需要强制清理"
  fi
}

stop_active() {
  if [[ -n "$ACTIVE_PID" ]]; then
    stop_owned_group graph "$ACTIVE_PID" "$ACTIVE_OWNER" || return 1
    ACTIVE_PID=""
    ACTIVE_LABEL=""
  fi
  (( CLEANUP_FAILED == 0 ))
}

on_exit() {
  if [[ -n "${FIELD_TEST_PID}" ]]; then
    kill -TERM "${FIELD_TEST_PID}" 2>/dev/null || true
    wait "${FIELD_TEST_PID}" 2>/dev/null || true
    FIELD_TEST_PID=""
  fi
  stop_active || true
  if [[ -n "${SESSION_ROOT}" ]]; then
    info "运行日志保留在 ${SESSION_ROOT}"
  fi
}

trap on_exit EXIT
trap 'exit 130' INT TERM HUP
