# Local serial bindings shared by maintenance and the RC hardware preflight.
G90_DEVICE="${RC_G90_DEVICE:-/dev/serial/by-id/usb-1a86_USB_Single_Serial_5AA6079369-if00}"
G90_COM2_DEVICE="${RC_G90_COM2_DEVICE:-/dev/autoracer_g90_com2}"
G90_NTRIP_CONFIG_FILE="${RC_G90_NTRIP_CONFIG_FILE:-${XDG_CONFIG_HOME:-${HOME}/.config}/autoracer-rc/g90-ntrip.env}"
IMU_DEVICE="${RC_IMU_DEVICE:-/dev/serial/by-id/usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_0003-if00-port0}"
CHASSIS_DEVICE="${RC_CHASSIS_DEVICE:-/dev/autoracer_rc_chassis}"
LIDAR_INTERFACE="${RC_LIDAR_INTERFACE:-}"
LIDAR_HOST_ADDRESS="192.168.1.102/32"

SAMPLE_TIMEOUT_SEC="${RC_SAMPLE_TIMEOUT_SEC:-4}"
TOPIC_WAIT_SEC="${RC_TOPIC_WAIT_SEC:-10}"
RATE_WAIT_SEC="${RC_RATE_WAIT_SEC:-8}"

ensure_environment() {
  if (( ENV_READY == 1 )) || is_dry_run; then
    return 0
  fi

  # shellcheck source=scripts/ros_env.sh
  source "${PRODUCT_ROOT}/scripts/ros_env.sh" || return 1
  ENV_READY=1
}

device_available() {
  local label="$1"
  local path="$2"
  if is_dry_run; then
    return 0
  fi
  if [[ ! -e "${path}" ]]; then
    fail "${label} 设备路径未枚举：${path}"
    return 1
  fi
  if [[ ! -r "${path}" || ! -w "${path}" ]]; then
    fail "${label} 设备缺少当前用户读写权限：${path}"
    return 1
  fi
  verbose_ok "${label} 设备：${path} -> $(readlink -f "${path}")"
}

validate_drive_ports() {
  is_dry_run && return 0
  local -a ports=("$CHASSIS_DEVICE" "$IMU_DEVICE")
  local -A used=()
  local port device_id
  if [[ "$1" != ndt_only ]]; then
    ports+=("$G90_DEVICE" "$G90_COM2_DEVICE")
  fi
  for port in "${ports[@]}"; do
    if [[ "$port" != /* || ! -c "$port" ]]; then
      fail "驾驶串口必须使用字符设备的绝对路径：$port"
      return 1
    fi
    # Compare kernel device numbers so different by-id aliases cannot share a port.
    device_id="$(stat -Lc '%t:%T' -- "$port")" || return 1
    if [[ -n "${used[$device_id]:-}" ]]; then
      fail "驾驶串口绑定重复：$port"
      return 1
    fi
    used[$device_id]=1
  done
}

validate_g90_correction_inputs() {
  if is_dry_run; then
    return 0
  fi

  device_available "G90 COM2" "${G90_COM2_DEVICE}" || return 1
  if [[ ! -f "${G90_NTRIP_CONFIG_FILE}" || -L "${G90_NTRIP_CONFIG_FILE}" ]]; then
    fail "G90 差分配置必须是普通文件：${G90_NTRIP_CONFIG_FILE}"
    return 1
  fi

  local config_uid config_mode
  config_uid="$(stat -Lc '%u' "${G90_NTRIP_CONFIG_FILE}" 2>/dev/null || true)"
  config_mode="$(stat -Lc '%a' "${G90_NTRIP_CONFIG_FILE}" 2>/dev/null || true)"
  if [[ "${config_uid}" != "$(id -u)" || "${config_mode}" != "600" ]]; then
    fail "G90 差分配置必须由当前用户持有且权限严格为 0600"
    return 1
  fi

  if command -v fuser >/dev/null 2>&1 \
    && fuser "$(readlink -f "${G90_COM2_DEVICE}")" >/dev/null 2>&1
  then
    fail "G90 COM2 已被其他进程占用：${G90_COM2_DEVICE}"
    return 1
  fi

  ensure_environment || return 1
  local validation_error
  if ! validation_error="$(
    python3 - \
      "${G90_NTRIP_CONFIG_FILE}" "${G90_COM2_DEVICE}" <<'PY' 2>&1
from pathlib import Path
import sys

from autoracer_rc_adapter.g90_ntrip_relay_node import (
    NtripConfigError,
    load_ntrip_config,
)

try:
    load_ntrip_config(
        Path(sys.argv[1]),
        serial_device=sys.argv[2],
        serial_baud=115200,
    )
except NtripConfigError as error:
    print(error)
    raise SystemExit(1)
PY
  )"; then
    fail "G90 差分配置无效：${validation_error}"
    return 1
  fi
  verbose_ok "G90 COM2 与私有差分配置检查通过"
}

# Use the same sensor address as the driver. A successful ping on the management
# network cannot establish that the wired LiDAR path is usable.
lidar_network_status() {
  local binding
  binding="$(/usr/bin/python3 -I -B - "$PRODUCT_ROOT" "$LIDAR_HOST_ADDRESS" <<'PY'
from ipaddress import IPv4Address, IPv4Interface
import json
import os
from pathlib import Path
import subprocess
import sys

import yaml

def ip(*args):
    output = subprocess.check_output(["ip", "-4", "-j", *args], timeout=3, stderr=subprocess.DEVNULL)
    row, = json.loads(output)
    return row

root, address = sys.argv[1:]
config = Path(root) / "src/platform/rc/autoracer_rc_bringup/config/rc/lidar.param.yaml"
try:
    data = config.read_bytes()
    product = os.environ.get("AUTORACER_PRODUCT_WS")
    if product:
        share = Path(product) / "install/autoracer_rc_bringup/share/autoracer_rc_bringup"
        if (share / "config/rc/lidar.param.yaml").read_bytes() != data:
            raise SystemExit("安装的雷达配置与当前任务不一致，请重新构建 RC")
    params = yaml.safe_load(data)["/cx/lslidar_driver_node"]["ros__parameters"]
    target = str(IPv4Address(params["device_ip"]))
    if os.getenv("RC_LIDAR_IP") not in (None, "", target):
        raise SystemExit("RC_LIDAR_IP 与当前雷达配置不一致，请取消该环境变量")
    host = IPv4Interface(address)
    route = ip("route", "get", target)
    dev = route["dev"]
    src = route.get("prefsrc")
    if (route.get("dst", target) not in (target, target + "/32") or
            "gateway" in route or "via" in route or src != str(host.ip) or
            os.getenv("RC_LIDAR_INTERFACE") not in (None, "", dev) or
            any((Path("/sys/class/net") / dev / name).exists() for name in ("wireless", "phy80211"))):
        raise SystemExit(f"雷达 {target} 当前走 {dev}（源地址 {src}），应由 {host.ip} 通过有线网口直连")
    link = ip("addr", "show", "dev", dev)
    if (link["ifname"] != dev or link["operstate"] != "UP" or
            not {"UP", "LOWER_UP"}.issubset(link["flags"]) or "POINTOPOINT" in link["flags"] or
            not any(a.get("local") == src and a.get("prefixlen") == host.network.prefixlen
                    for a in link["addr_info"])):
        raise SystemExit(f"雷达网口 {dev} 未连接或缺少地址 {address}")
    print(dev, target)
except (OSError, ValueError, TypeError, KeyError, subprocess.SubprocessError, yaml.YAMLError):
    raise SystemExit("无法确认雷达地址或直连路由，请检查雷达供电、网线和有线网络配置")
PY
)" || return 1
  read -r LIDAR_INTERFACE LIDAR_DEVICE_ADDRESS <<< "$binding"
}

report_lidar_network() {
  is_dry_run && return 0
  lidar_network_status || return 1
  verbose_ok "LiDAR $LIDAR_DEVICE_ADDRESS 经 $LIDAR_INTERFACE 直连，等待点云"
}
