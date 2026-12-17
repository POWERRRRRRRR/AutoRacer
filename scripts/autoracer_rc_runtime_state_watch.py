#!/usr/bin/env python3

import argparse
import json
import math
import os
from pathlib import Path
import time

from autoware_vehicle_msgs.msg import ControlModeReport, GearReport, VelocityReport
from diagnostic_msgs.msg import DiagnosticArray
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from std_msgs.msg import String


STATE_FIELDS = (
    "state",
    "ready",
    "reason",
    "control_enabled",
    "control_mode",
    "gear",
    "engaged",
    "stamp",
    "raw_control_fresh",
    "final_control_fresh",
)
G90_CORRECTION_HARDWARE_ID = "G90-COM2"
G90_CORRECTION_NOT_OBSERVED = "未观测"
G90_CORRECTION_STARTING = "G90 correction relay is starting"
G90_CORRECTION_WAITING = (
    "G90 COM2 and caster connected; waiting for fresh RTCM"
)


def _diagnostic_boolean(values: dict[str, str], name: str) -> bool:
    value = values.get(name)
    if value == "true":
        return True
    if value == "false":
        return False
    raise ValueError(f"{name} is not a diagnostic boolean")


def g90_correction_snapshot(
    values: dict[str, str] | None,
    message: str,
    *,
    elapsed_sec: float,
) -> dict[str, object]:
    snapshot: dict[str, object] = {
        "g90_correction_seen": values is not None,
        "g90_correction_ready": False,
        "g90_correction_hard_failure": False,
        "g90_correction_message": message or G90_CORRECTION_NOT_OBSERVED,
        "g90_correction_worker_alive": None,
        "g90_correction_serial_open": None,
        "g90_correction_caster_connected": None,
        "g90_correction_rtcm_fresh": False,
        "g90_correction_credential_expired": None,
        "g90_correction_last_error": "unknown",
    }
    if values is None:
        return snapshot

    try:
        worker_alive = _diagnostic_boolean(values, "worker_alive")
        serial_open = _diagnostic_boolean(values, "serial_open")
        caster_connected = _diagnostic_boolean(values, "caster_connected")
        reported_rtcm_fresh = _diagnostic_boolean(values, "rtcm_fresh")
        credential_expired = _diagnostic_boolean(
            values, "credential_expired"
        )
        freshness_sec = float(values["rtcm_freshness_sec"])
        age_text = values.get("last_rtcm_age_sec", "unknown")
        last_rtcm_age_sec = (
            None if age_text == "unknown" else float(age_text)
        )
        if (
            not math.isfinite(elapsed_sec)
            or elapsed_sec < 0.0
            or not math.isfinite(freshness_sec)
            or freshness_sec <= 0.0
            or (
                last_rtcm_age_sec is not None
                and (
                    not math.isfinite(last_rtcm_age_sec)
                    or last_rtcm_age_sec < 0.0
                )
            )
        ):
            raise ValueError("invalid G90 correction diagnostic timing")
    except (KeyError, TypeError, ValueError) as error:
        snapshot["g90_correction_hard_failure"] = True
        snapshot["g90_correction_message"] = (
            f"Invalid G90 correction diagnostics: {error}"
        )
        return snapshot

    last_error = values.get("last_error", "unknown")
    hard_failure = bool(
        credential_expired
        or (not worker_alive and last_error != "none")
        or (
            not serial_open
            and last_error
            in ("serial_open_failed", "serial_read_failed", "worker_failed")
        )
    )
    effective_rtcm_fresh = bool(
        reported_rtcm_fresh
        and last_rtcm_age_sec is not None
        and last_rtcm_age_sec + elapsed_sec <= freshness_sec
    )
    ready = bool(
        worker_alive
        and serial_open
        and caster_connected
        and effective_rtcm_fresh
        and not credential_expired
    )
    effective_message = message or G90_CORRECTION_NOT_OBSERVED
    if (
        not hard_failure
        and last_error == "none"
        and (not worker_alive or not serial_open)
    ):
        effective_message = G90_CORRECTION_STARTING
    elif (
        reported_rtcm_fresh
        and not effective_rtcm_fresh
        and worker_alive
        and serial_open
        and caster_connected
        and not credential_expired
    ):
        effective_message = G90_CORRECTION_WAITING

    snapshot.update(
        {
            "g90_correction_ready": ready,
            "g90_correction_hard_failure": hard_failure,
            "g90_correction_message": effective_message,
            "g90_correction_worker_alive": worker_alive,
            "g90_correction_serial_open": serial_open,
            "g90_correction_caster_connected": caster_connected,
            "g90_correction_rtcm_fresh": effective_rtcm_fresh,
            "g90_correction_credential_expired": credential_expired,
            "g90_correction_last_error": last_error,
        }
    )
    return snapshot


def fresh_until(received, stamp, now, clock, window):
    """Expire on either source time or elapsed receipt time, even if the watcher dies."""
    if any(type(x) not in (float, int) or not math.isfinite(x) for x in (received, stamp, now, clock, window)):
        return 0.0
    if not (0 <= now - received < window and 0 <= clock - stamp < window):
        return 0.0
    return min(received + window, now + (window - (clock - stamp)))


def stop_feedback(state, feedback, limits, now, clock):
    """A terminal state alone is not evidence of standstill or relinquished control."""
    if (state.get("state") not in ("FINISHED", "FAULT") or state.get("engaged") is not False
            or state.get("control_enabled") is not False):
        return None
    until = state["fresh_until"]
    evidence = {"state": state["state"], "stamp": state["stamp"]}
    receipts = []
    for key in ("velocity", "control_mode", "gear"):
        if key not in feedback:
            return None
        value, stamp, received = feedback[key]
        window = limits["velocity_status_timeout_sec" if key == "velocity" else "vehicle_status_timeout_sec"]
        until = min(until, fresh_until(received, stamp, now, clock, window))
        if until <= now:
            return None
        if key == "velocity":
            if type(value) not in (float, int) or not abs(value) < limits["stop_speed_mps"]:
                return None
        elif (type(value) is not int or type(state.get(key)) is not int or value != state[key]
              or value not in ((0, 4) if key == "control_mode" else (1, 22))):
            return None
        evidence[key] = value
        evidence[key + "_stamp"] = stamp
        receipts.append(received)
    return dict(evidence, fresh_until=until, stop_speed_mps=limits["stop_speed_mps"],
                oldest_received=min(receipts), latest_received=max(receipts))


class RuntimeStateWatch(Node):
    def __init__(self, output_path: Path) -> None:
        super().__init__("autoracer_rc_runtime_state_watch")
        self._output_path = output_path
        self._temporary_path = output_path.with_name(
            f".{output_path.name}.{os.getpid()}.tmp"
        )
        self._last_payload = ""
        self._runtime_snapshot = {name: None for name in STATE_FIELDS}
        self._received = None
        self._feedback = {}
        import yaml
        config = Path(__file__).resolve().parents[1] / "src/platform/rc/autoracer_rc_bringup/config/rc"
        self._limits = yaml.safe_load((config / "race_runtime.param.yaml").read_text())["race_runtime_manager"]["ros__parameters"]
        self.create_subscription(VelocityReport, "/vehicle/status/velocity_status",
                                 lambda msg: self._observe("velocity", msg.longitudinal_velocity, msg.header.stamp), 1)
        self.create_subscription(ControlModeReport, "/vehicle/status/control_mode",
                                 lambda msg: self._observe("control_mode", msg.mode, msg.stamp), 1)
        self.create_subscription(GearReport, "/vehicle/status/gear_status",
                                 lambda msg: self._observe("gear", msg.report, msg.stamp), 1)
        self._correction_values: dict[str, str] | None = None
        self._correction_message = G90_CORRECTION_NOT_OBSERVED
        self._correction_receipt_monotonic: float | None = None
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            String,
            "/system/race_runtime/state",
            self._on_state,
            qos,
        )
        diagnostic_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.create_subscription(
            DiagnosticArray,
            "/diagnostics",
            self._on_diagnostics,
            diagnostic_qos,
        )
        self.create_timer(0.2, self._publish_snapshot)

    def _observe(self, key, value, stamp):
        self._feedback[key] = (value, stamp.sec + 1e-9 * stamp.nanosec, time.monotonic())

    def _on_state(self, message: String) -> None:
        try:
            document = json.loads(message.data)
            if not isinstance(document, dict):
                raise ValueError("state must be an object")
            snapshot = {name: document.get(name) for name in STATE_FIELDS}
        except (TypeError, ValueError) as error:
            self.get_logger().error(f"invalid race runtime state: {error}")
            return
        self._received = time.monotonic()
        self._runtime_snapshot = snapshot
        self._publish_snapshot()

    def _on_diagnostics(self, message: DiagnosticArray) -> None:
        for status in message.status:
            if status.hardware_id != G90_CORRECTION_HARDWARE_ID:
                continue
            self._correction_values = {
                str(item.key): str(item.value) for item in status.values
            }
            self._correction_message = str(status.message)
            self._correction_receipt_monotonic = time.monotonic()
            self._publish_snapshot()
            return

    def _publish_snapshot(self) -> None:
        now = time.monotonic()
        elapsed_sec = (
            0.0
            if self._correction_receipt_monotonic is None
            else max(0.0, now - self._correction_receipt_monotonic)
        )
        snapshot = dict(self._runtime_snapshot)
        clock = self.get_clock().now().nanoseconds * 1e-9
        snapshot["fresh_until"] = fresh_until(self._received, snapshot["stamp"], now, clock,
                                              self._limits["vehicle_status_timeout_sec"])
        evidence = stop_feedback(snapshot, self._feedback, self._limits, now, clock)
        if evidence is not None:
            # Timer and diagnostic callbacks must not renew an older runtime observation.
            evidence["oldest_received"] = min(evidence["oldest_received"], self._received)
            evidence["latest_received"] = max(evidence["latest_received"], self._received)
        snapshot["stop_evidence"] = evidence
        snapshot.update(
            g90_correction_snapshot(
                self._correction_values,
                self._correction_message,
                elapsed_sec=elapsed_sec,
            )
        )
        payload = json.dumps(snapshot, sort_keys=True, separators=(",", ":"))

        if payload == self._last_payload:
            return

        try:
            self._temporary_path.write_text(f"{payload}\n", encoding="utf-8")
            self._temporary_path.chmod(0o600)
            os.replace(self._temporary_path, self._output_path)
        except OSError as error:
            self.get_logger().error(f"cannot publish runtime snapshot: {error}")
            return
        self._last_payload = payload

    def clean_temporary_file(self) -> None:
        self._temporary_path.unlink(missing_ok=True)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=Path, required=True)
    arguments = parser.parse_args()
    output_path = arguments.output
    if not output_path.parent.is_dir():
        raise SystemExit(f"output directory does not exist: {output_path.parent}")
    output_path.unlink(missing_ok=True)

    rclpy.init()
    node = RuntimeStateWatch(output_path)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.clean_temporary_file()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
