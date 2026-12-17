# Diagnostics and capture only. Driving has no shell terminal.
info() { printf '[INFO] %s\n' "$*"; }
ok() { printf '[ OK ] %s\n' "$*"; }
warn() { printf '[WARN] %s\n' "$*" >&2; }
fail() { printf '[FAIL] %s\n' "$*" >&2; }

is_dry_run() {
  [[ "${RC_DRY_RUN:-0}" == "1" ]]
}

is_verbose() {
  (( VERBOSE == 1 ))
}

verbose_info() {
  if is_verbose; then
    info "$@"
  fi
}

verbose_ok() {
  if is_verbose; then
    ok "$@"
  fi
}

print_command() {
  if ! is_verbose && ! is_dry_run; then
    return 0
  fi
  printf '       '
  printf '%q ' "$@"
  printf '\n'
}
