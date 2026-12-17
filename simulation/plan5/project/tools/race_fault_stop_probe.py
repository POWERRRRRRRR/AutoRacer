#!/usr/bin/env python3

import argparse
import json
import math
from pathlib import Path
import time

from autoware_vehicle_msgs.msg import VelocityReport
from geometry_msgs.msg import PoseWithCovarianceStamped
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock


COMMAND_QOS = QoSProfile(
    depth=10,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.VOLATILE,
)


def stamp_seconds(stamp):
    return float(stamp.sec) + float(stamp.nanosec) * 1.0e-9


class RaceFaultStopProbe(Node):
    def __init__(self, trigger_file, ready_file, output, timeout_sec):
        super().__init__("race_fault_stop_probe")
        self._trigger_file = trigger_file
        self._ready_file = ready_file
        self._output = output
        self._timeout_sec = timeout_sec
        self._sim_clock_sec = None
        self._speed = None
        self._position = None
        self._triggered = False
        self._trigger_sim = None
        self._trigger_speed = None
        self._previous_position = None
        self._stop_distance = 0.0
        self._deceleration_start_sim = None
        self._stopped_since_sim = None
        self._finished = False
        self._started_wall = time.monotonic()
        self.create_subscription(Clock, "/clock", self._on_clock, COMMAND_QOS)
        self.create_subscription(
            PoseWithCovarianceStamped,
            "/carmaker/ground_truth/pose",
            self._on_pose,
            COMMAND_QOS,
        )
        self.create_subscription(
            VelocityReport,
            "/vehicle/status/velocity_status",
            self._on_velocity,
            COMMAND_QOS,
        )
        self.create_timer(0.02, self._on_timer)

    def _on_clock(self, msg):
        self._sim_clock_sec = stamp_seconds(msg.clock)

    def _on_pose(self, msg):
        position = msg.pose.pose.position
        current = (float(position.x), float(position.y))
        if self._triggered and self._previous_position is not None:
            step = math.hypot(
                current[0] - self._previous_position[0],
                current[1] - self._previous_position[1],
            )
            if step <= 1.0:
                self._stop_distance += step
        self._position = current
        if self._triggered:
            self._previous_position = current

    def _on_velocity(self, msg):
        self._speed = abs(float(msg.longitudinal_velocity))
        if not self._triggered or self._sim_clock_sec is None:
            return
        if (
            self._deceleration_start_sim is None
            and self._speed <= self._trigger_speed - 0.05
        ):
            self._deceleration_start_sim = self._sim_clock_sec
        if self._speed < 0.10:
            if self._stopped_since_sim is None:
                self._stopped_since_sim = self._sim_clock_sec
        else:
            self._stopped_since_sim = None

    def _on_timer(self):
        ready = (
            self._sim_clock_sec is not None
            and self._position is not None
            and self._speed is not None
            and self._speed >= 4.0
        )
        if ready and not self._ready_file.exists():
            self._ready_file.write_text("ready\n", encoding="utf-8")
        if not self._triggered and self._trigger_file.exists() and ready:
            self._triggered = True
            self._trigger_sim = self._sim_clock_sec
            self._trigger_speed = self._speed
            self._previous_position = self._position
        if self._triggered and self._stopped_since_sim is not None:
            if self._sim_clock_sec - self._stopped_since_sim >= 1.0:
                self._finish()
                return
        if time.monotonic() - self._started_wall >= self._timeout_sec:
            self._write("FAIL", "TIMEOUT")
            self._finished = True

    def _finish(self):
        deceleration_delay = (
            None
            if self._deceleration_start_sim is None
            else self._deceleration_start_sim - self._trigger_sim
        )
        stop_time = self._sim_clock_sec - self._trigger_sim
        passed = (
            self._trigger_speed >= 4.0
            and deceleration_delay is not None
            and deceleration_delay <= 0.30
            and self._stop_distance <= 8.0
            and stop_time <= 5.0
            and self._speed < 0.10
        )
        self._write("PASS" if passed else "FAIL", "STOP_CONFIRMED")
        self._finished = True

    def _write(self, result, reason):
        payload = {
            "schema_version": 1,
            "result": result,
            "reason": reason,
            "trigger_sim_sec": self._trigger_sim,
            "trigger_speed_mps": self._trigger_speed,
            "deceleration_delay_sec": (
                None
                if self._deceleration_start_sim is None or self._trigger_sim is None
                else self._deceleration_start_sim - self._trigger_sim
            ),
            "stop_time_sec": (
                None
                if self._trigger_sim is None or self._sim_clock_sec is None
                else self._sim_clock_sec - self._trigger_sim
            ),
            "stop_distance_m": self._stop_distance,
            "final_speed_mps": self._speed,
            "wall_elapsed_sec": time.monotonic() - self._started_wall,
        }
        self._output.write_text(
            json.dumps(payload, indent=2, sort_keys=True) + "\n",
            encoding="utf-8",
        )


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--trigger-file", type=Path, required=True)
    parser.add_argument("--ready-file", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--timeout-sec", type=float, default=20.0)
    args = parser.parse_args()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.ready_file.parent.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = RaceFaultStopProbe(
        args.trigger_file,
        args.ready_file,
        args.output,
        args.timeout_sec,
    )
    try:
        while rclpy.ok() and not node._finished:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        if not node._finished:
            node._write("FAIL", "INTERRUPTED")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
