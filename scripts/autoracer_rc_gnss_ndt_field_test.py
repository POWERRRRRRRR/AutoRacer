#!/usr/bin/env python3
"""Human-operated Stage 1. Called only by the formal AutoRacer entry.

No command publishers or vehicle services. The only children are the production
localization launch and rosbag recorder; each has a separately owned process group.
"""
from __future__ import annotations

import argparse
from collections import Counter
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import re
import select
import shutil
import signal
import subprocess
import sys
import tarfile
import tempfile
import termios
import time
import unicodedata

import yaml

from autoracer_rc_run_recording import atomic_json, digest, now, group_alive, BagProgress

ROOT = Path(__file__).resolve().parents[1]
RC = Path("src/platform/rc/autoracer_rc_bringup")
CONFIG = RC / "config/rc/gnss_ndt_field_test.yaml"
NDT = "/localization/pose_estimator/ndt_scan_matcher/pose_with_covariance"
EKF = "/localization/kinematic_state"
GNSS = "/sensing/gnss/pose_with_covariance"
SOURCE = "/localization/pose_estimator/pose_covariance_modifier_node/selected_pose_type"
EKF_DEBUG = "/localization/pose_twist_fusion_filter/debug/gnss_position_correction"
INIT = "/api/localization/initialization_state"
VELOCITY = "/vehicle/status/velocity_status"
CRITICAL = ("/sensing/lidar/concatenated/pointcloud", "/sensing/imu/imu_data", VELOCITY)
LATCHED = {"/tf_static", INIT, "/map/map_projector_info"}
FORBIDDEN_NODES = {"race_runtime_manager", "vehicle_cmd_gate", "local_trajectory_planner",
                   "controller_node", "trajectory_follower_node"}


class TerminalPanel:
    """Same bounded ANSI screen on a local TTY or SSH; plain text for log pipes."""

    def __init__(self, stream=None):
        self.stream = sys.stdout if stream is None else stream
        self.enabled = self.stream.isatty() and os.environ.get("TERM", "dumb") != "dumb"
        self.active = False

    @staticmethod
    def clip(line, width):
        result, cells = [], 0
        for char in str(line):
            # Never interpret control sequences from diagnostic text as terminal commands.
            if unicodedata.category(char).startswith("C"):
                char = " "
            size = 0 if unicodedata.combining(char) else (2 if unicodedata.east_asian_width(char) in "WF" else 1)
            if cells + size > width:
                break
            result.append(char)
            cells += size
        return "".join(result)

    def render(self, lines):
        if not self.enabled:
            print("\n".join(lines), file=self.stream, flush=True)
            return
        try:
            columns, rows = os.get_terminal_size(self.stream.fileno())
        except (OSError, ValueError):
            columns, rows = 80, 24
        # Leave the last row/column unused to prevent wrapping and terminal scrolling.
        visible = [self.clip(line, max(0, columns - 1)) for line in lines[:max(0, rows - 2)]]
        if rows >= 2:
            visible.append(self.clip("S 开始录制 | Q 停车后封存退出 | 无需回车 | 详情见 session/status.jsonl", max(0, columns - 1)))
        prefix = "" if self.active else "\x1b[?1049h"
        self.active = True
        self.stream.write(prefix + "\x1b[H" + "\r\n".join("\x1b[2K" + line for line in visible) + "\x1b[J")
        self.stream.flush()

    def close(self):
        if self.active:
            self.active = False
            try:
                self.stream.write("\x1b[?1049l")
                self.stream.flush()
            except OSError:
                # A disconnected SSH terminal must not interrupt child cleanup.
                pass


def panel_lines(state, episode, map_id, started, writing, elapsed, size, feedback, fault=None):
    """Operator decisions first; diagnostic values never imply recording or drive readiness."""
    status = ("故障 / 请人工停车" if fault else
              "正在录制 / 数据持续写入" if writing else
              "录制进程已启动 / 等待订阅或数据写入" if started else "尚未录制")
    movable = writing and state["drive_observation_ready"] and not state["critical"] and not fault
    action = ("定位已就绪，可进行人工遥控观察" if movable else "保持停车 / 不要开始动态测试")
    lines = ["GNSS–NDT Stage 1  |  " + status,
             action,
             f"录制计时 {int(elapsed)//60:02d}:{int(elapsed)%60:02d}  |  数据 {size / 1048576:.1f} MiB",
             "操作反馈：" + (feedback or "未按 S；录制条件满足后按一次 S"),
             "── 当前任务 ──"]
    if fault:
        lines.append("故障：" + fault)
    elif state["critical"]:
        lines.extend("等待：" + item for item in state["critical"])
    elif not state["drive_observation_ready"]:
        lines.append("仅限静止诊断录制；等待定位初始化、NDT 和 EKF 就绪")
    elif not started:
        lines.append("按 S 开始录制，确认数据持续写入后再遥控移动")
    elif not writing:
        lines.append("录制器准备中；请保持停车")
    else:
        lines.append("人工遥控采集；结束前先停车，再按 Q 封存")
    g90 = state["g90"]
    def value(key):
        result = g90.get(key)
        return "未知" if result in (None, "unknown") else result
    lines.extend(["── 定位状态 ──",
                  f"GNSS: {state['gnss_state']}  |  质量 {value('gga_quality')}  卫星 {value('satellites')}  HDOP {value('hdop')}",
                  f"NDT: {'新鲜' if state['ndt_fresh'] else '未就绪'}  |  EKF: {'新鲜' if state['ekf_fresh'] else '未就绪'}",
                  f"航向龄期 {value('heading_age_sec')} s  |  GST 龄期 {value('gst_age_sec')} s",
                  "── 会话 ──", "编号：" + episode.name, "地图：" + map_id,
                  "定位模式：ndt_gnss_fusion  |  软件不控制车辆、不制动"])
    if state["warnings"]:
        lines.append(f"诊断提示 {len(state['warnings'])} 项（完整内容保存在日志）")
        lines.extend("提示：" + item for item in state["warnings"])
    return lines


class OperatorKeys:
    """Single-key TTY input, preserving Ctrl-C and restoring the caller's settings."""

    def __init__(self, stream=None):
        self.stream = sys.stdin if stream is None else stream
        self.saved = None

    def start(self):
        if self.stream.isatty():
            fd = self.stream.fileno()
            self.saved = termios.tcgetattr(fd)
            current = termios.tcgetattr(fd)
            current[3] &= ~(termios.ICANON | termios.ECHO | termios.ECHONL)
            current[6][termios.VMIN] = 1
            current[6][termios.VTIME] = 0
            termios.tcsetattr(fd, termios.TCSANOW, current)

    def read(self):
        if not select.select([self.stream], [], [], 0)[0]:
            return None
        value = (os.read(self.stream.fileno(), 1).decode(errors="replace")
                 if self.saved is not None else self.stream.readline())
        if value == "":
            return "EOF"
        key = value.strip().lower()
        return key if key in {"s", "q"} else None

    def close(self):
        if self.saved is not None:
            saved, self.saved = self.saved, None
            try:
                termios.tcsetattr(self.stream.fileno(), termios.TCSANOW, saved)
            except (OSError, termios.error):
                pass


def safe_child(root, name):
    path = (root / name).resolve()
    path.relative_to(root.resolve())
    return path


def validate_map(product, map_id):
    if not re.fullmatch(r"[A-Za-z0-9_-]+", map_id):
        raise ValueError("invalid map_id")
    folder = safe_child(product / "maps", map_id)
    contract = json.loads((folder / "input_contract.json").read_text())
    release = json.loads((folder / "release_manifest.json").read_text())
    if any(x.get("map_id") != map_id or x.get("publication_status") != "PUBLISHED"
           for x in (contract, release)) or release.get("status") != "PASS":
        raise ValueError("map publication contract is not valid")
    projector = yaml.safe_load((folder / "map_projector_info.yaml").read_text())
    if projector.get("projector_type") != contract["projector"]["projector_type"] or projector.get("projector_type") == "Local":
        raise ValueError("map must retain its GNSS geographic projection")
    params = yaml.safe_load((product / RC / "config/rc/g90.param.yaml").read_text())["/g90/g90_nmea_adapter"]["ros__parameters"]
    if params["heading_mount_offset_deg"] != contract["projector"]["heading"]["mount_offset_deg"]:
        raise ValueError("map/G90 heading offset mismatch")
    extrinsics = yaml.safe_load((product / "src/platform/rc/autoracer_rc_description/config/sensor_extrinsics.yaml").read_text())
    for frame, xyz in contract["projector"]["lever_arms_base_link_m"].items():
        tf = next(t for t in extrinsics["transforms"] if t["child"] == frame)
        if tf["parent"] != "base_link" or any(abs(tf["translation"][k] - v) > 1e-9 for k, v in zip("xyz", xyz)):
            raise ValueError("map/vehicle extrinsics mismatch: " + frame)
    entries = [release["tiled_map"]["metadata"], *release["tiled_map"]["tiles"]]
    if not release["tiled_map"]["tiles"]:
        raise ValueError("map has no tiles")
    for row in entries:
        if digest(safe_child(folder, row["path"])) != row["sha256"]:
            raise ValueError("map hash mismatch: " + row["path"])
    return folder


def snapshot_context(product, episode, map_id):
    """Capture actual source inputs, not just the HEAD of a dirty tree."""
    from autoracer.source import capture, git
    folder = episode / "manifests"
    identity = capture(product, folder)
    index = json.loads((folder / "product_sources.json").read_bytes())
    paths = [p for p in index if p.startswith(("src/", "scripts/", "dependencies/", "autoracer/"))
             or p == "AutoRacer"]
    if (product / "README.md").is_file():
        paths.append("README.md")
    paths.extend(str(p.relative_to(product)) for p in sorted((product / "maps" / map_id).glob("*"))
                 if p.suffix in {".json", ".yaml"})
    # These dependencies contain the actual frozen fusion implementation. Keep
    # their local source as well as the product's dependency lock/patch files.
    for relative in (
        ".workspace/rc/src/autoware/core/localization/autoware_ekf_localizer",
        ".workspace/rc/src/autoware/core/localization/autoware_ndt_scan_matcher",
        ".workspace/rc/src/autoware/universe/localization/autoware_pose_covariance_modifier",
        ".workspace/rc/src/autoware/launcher/tier4_universe_launch/tier4_localization_launch",
    ):
        base = product / relative
        paths.extend(str(p.relative_to(product)) for p in sorted(base.rglob("*"))
                     if p.is_file() and p.suffix in {".cpp", ".hpp", ".h", ".xml", ".yaml", ".py", ".txt"})
    rows = []
    with tarfile.open(folder / "software_context.tar.gz", "w:gz") as archive:
        for name in paths:
            source = product / name
            if source.resolve() != source:
                raise ValueError("linked source in snapshot")
            if not source.is_file() or source.suffix in {".pcd", ".pyc"}:
                continue
            # Credentials have no place in source snapshots or test evidence.
            if source.suffix in {".env", ".pem", ".key"}:
                raise ValueError("private file in source snapshot selection")
            data = source.read_bytes()
            if re.search(rb"-----BEGIN (?:RSA |EC |OPENSSH )?PRIVATE KEY-----|(?:https?|ntrip)://[^\s/:]+:[^\s/@]+@", data):
                raise ValueError("credential-like content in source snapshot: " + name)
            if name in index and hashlib.sha256(data).hexdigest() != index[name]:
                raise RuntimeError("source changed during snapshot")
            archive.add(source, arcname=name, recursive=False)
            rows.append({"path": name, "sha256": hashlib.sha256(data).hexdigest()})
    with tarfile.open(folder / "software_context.tar.gz") as archive:
        for row in rows:
            if hashlib.sha256(archive.extractfile(row["path"]).read()).hexdigest() != row["sha256"]:
                raise RuntimeError("source changed during snapshot: " + row["path"])
    for name, args in (("staged.patch", ("diff", "--cached", "--binary", "--", "src", "scripts", "dependencies")),
                       ("unstaged.patch", ("diff", "--binary", "--", "src", "scripts", "dependencies"))):
        if identity["head"]:
            (folder / name).write_bytes(git(product, *args))
    atomic_json(folder / "source_hashes.json", {"files": rows})
    return {**identity,
            "source_archive": "manifests/software_context.tar.gz",
            "source_archive_sha256": digest(folder / "software_context.tar.gz")}


def create_session(product, campaign, map_id, operator):
    episodes = campaign / "episodes"
    episodes.mkdir(parents=True, exist_ok=True)
    episode = Path(tempfile.mkdtemp(prefix=time.strftime("%Y%m%dT%H%M%S%z-"), dir=episodes))
    episode.chmod(0o700)
    for name in ("manifests", "session", "raw"):
        (episode / name).mkdir()
    manifest = {"schema_version": 1, "kind": "gnss_ndt_field_test_stage1",
                "session_id": episode.name, "created_at": now(), "status": "PREPARING",
                "operator": operator, "localization_mode": "ndt_gnss_fusion", "map_id": map_id,
                "vehicle_operation": "human remote control; telemetry_only; no software actuation",
                "clock": {"use_sim_time": False, "source": "host ROS wall clock; receive monotonic time also retained"},
                "recording": {"status": "NOT_STARTED"}, "credentials_recorded": False}
    atomic_json(episode / "manifests/session_manifest.json", manifest)
    try:
        manifest["product"] = snapshot_context(product, episode, map_id)
        profile = yaml.safe_load((product / RC / "config/rc/driving_profiles.yaml").read_text())
        manifest["vehicle_profile_context_only"] = profile
    except Exception as error:
        manifest.update(status="FAILED", ended_at=now(), stop_reason="context snapshot failed: " + str(error))
        atomic_json(episode / "manifests/session_manifest.json", manifest)
        raise RuntimeError("context snapshot failed; evidence: " + str(episode)) from error
    atomic_json(episode / "manifests/session_manifest.json", manifest)
    return episode, manifest


class Evidence:
    """Observed availability only; never substitutes zeros for missing data."""
    def __init__(self):
        self.reset()

    def reset(self):
        self.counts = Counter()
        self.last_gnss = None

    def observe(self, state):
        gnss = state["gnss_state"]
        self.counts[gnss] += 1
        if gnss in {"accepted", "rejected", "stale"}:
            if self.last_gnss == "accepted" and gnss != "accepted":
                self.counts["valid_to_unavailable_observed"] += 1
            self.last_gnss = gnss
        if gnss in {"rejected", "stale"} and state["localization_ready"]:
            self.counts["ndt_ekf_available_without_usable_gnss"] += 1

    def summary(self):
        return {"observation_samples": dict(self.counts),
                "valid_to_unavailable_observed": self.counts["valid_to_unavailable_observed"] > 0,
                "fallback_continuity_requires_offline_review": True,
                "conclusion": "Observations only. No transition claim without valid then unavailable GNSS; no accuracy claim without a reference.",
                "ekf_acceptance": "Use recorded EKF accepted/rejected counter deltas; adapter acceptance and modifier source are not EKF acceptance."}


def evaluate(readings, diagnostics, now_ros, now_mono, config, ndt_timeout, ekf_timeout):
    def fresh(topic, age):
        row = readings.get(topic)
        return bool(row and row["valid"] and 0 <= now_mono-row["received"] <= age
                    and (row["stamp"] is None or 0 <= now_ros-row["stamp"] <= age))
    critical = [t for t in CRITICAL if not fresh(t, config["sensor_age_sec"])]
    ndt_ok, ekf_ok = fresh(NDT, ndt_timeout), fresh(EKF, ekf_timeout)
    g90 = diagnostics.get("G90")
    values = g90["values"] if g90 else {}
    if g90 is None:
        gnss = "unknown"
    elif now_mono-g90["received"] > config["diagnostic_age_sec"]:
        gnss = "stale"
    else:
        gnss = "accepted" if values.get("core_gnss_usable") == "true" else "rejected"
    warnings = []
    if gnss != "accepted":
        warnings.append("GNSS " + gnss + ": " + values.get("reason", "no current diagnostic"))
    if not ndt_ok or not ekf_ok:
        warnings.append("NDT/EKF not ready: stationary recording only; DO NOT DRIVE")
    debug = readings.get(EKF_DEBUG, {}).get("value") if fresh(EKF_DEBUG, config["sensor_age_sec"]) else None
    ekf_debug = None
    if isinstance(debug, list) and len(debug) >= 10:
        ekf_debug = {"accepted_total": debug[5], "nis_rejected_total": debug[6], "latest_nis": debug[7],
                     "standardized_innovation_xy": debug[8:10]}
    return {"critical": critical, "warnings": warnings, "gnss_state": gnss,
            "g90": values, "ndt_fresh": ndt_ok, "ekf_fresh": ekf_ok,
            "localization_ready": ndt_ok and ekf_ok,
            "gnss_observation_age_sec": None if GNSS not in readings else now_ros-readings[GNSS]["stamp"],
            "ndt_scores": {name: readings.get("/localization/pose_estimator/" + name, {}).get("value")
                if fresh("/localization/pose_estimator/" + name, config["sensor_age_sec"]) else None
                for name in ("transform_probability", "nearest_voxel_transformation_likelihood", "iteration_num")},
            "modifier_source": readings.get(SOURCE, {}).get("value") if fresh(SOURCE, config["sensor_age_sec"]) else None,
            "ekf_position_update_debug": ekf_debug}


class OwnedProcess:
    def __init__(self, argv, log, env=None):
        self.log = log.open("xb")
        self.process = subprocess.Popen(argv, stdin=subprocess.DEVNULL, stdout=self.log,
                                        stderr=self.log, start_new_session=True, env=env)
        self.pgid = self.process.pid

    def stop(self):
        forced = False
        for sig, seconds in ((signal.SIGINT, 15), (signal.SIGTERM, 3), (signal.SIGKILL, 3)):
            if not group_alive(self.pgid):
                break
            forced |= sig != signal.SIGINT
            try:
                os.killpg(self.pgid, sig)
            except ProcessLookupError:
                break
            until = time.monotonic()+seconds
            while group_alive(self.pgid) and time.monotonic() < until:
                self.process.poll()
                time.sleep(.05)
        self.process.wait(timeout=2)
        self.log.close()
        return forced


def recording_command(episode, config):
    qos = {t: {"history": "keep_last", "depth": 100,
               "reliability": "reliable" if t in LATCHED else "best_effort",
               "durability": "transient_local" if t in LATCHED else "volatile"}
           for t in config["topics"]}
    (episode / "manifests/recording_qos.yaml").write_text(yaml.safe_dump(qos))
    return ["ros2", "bag", "record", "--storage", "sqlite3", "--storage-preset-profile", "resilient",
            "--max-cache-size", "0", "--max-bag-size", str(config["split_bytes"]),
            "--qos-profile-overrides-path", str(episode / "manifests/recording_qos.yaml"),
            "--output", str(episode / "raw/rosbag2"), *config["topics"]]


def recorder_has_subscriptions(node, topics):
    return all(any(info.node_name.startswith("rosbag2_recorder")
                   for info in node.get_subscriptions_info_by_topic(topic)) for topic in topics)


def finalize(episode, manifest, config, evidence, forced=False):
    """Only called after recorder shutdown; never opens the recorder's active DB."""
    bag = episode / "raw/rosbag2"
    if bag.exists():
        try:
            metadata = yaml.safe_load((bag / "metadata.yaml").read_text())["rosbag2_bagfile_information"]
            progress = BagProgress()
            progress.update(bag)
            count = sum(t["count"] for t in progress.topics.values())
            complete = (not forced and not manifest["recording"].get("fault")
                        and count > 0 and count == metadata["message_count"]
                        and set(metadata["relative_file_paths"]) == {p.name for p in bag.glob("*.db3")})
            missing = [t for t in (*CRITICAL, "/diagnostics", "/tf_static") if t not in progress.topics]
            manifest["recording"].update(status="COMPLETE" if complete and not missing else "INCOMPLETE",
                actual_topics=progress.topics, missing_essential_topics=missing,
                unobserved_topics=[t for t in config["topics"] if t not in progress.topics],
                message_count=count, forced_shutdown=forced)
        except Exception as error:
            manifest["recording"].update(status="INCOMPLETE", error=str(error))
        manifest["recording"]["files"] = [{"path": str(f.relative_to(episode)), "sha256": digest(f),
                                               "size_bytes": f.stat().st_size} for f in sorted(bag.rglob("*")) if f.is_file()]
    manifest.update(ended_at=now(), observations=evidence.summary())
    atomic_json(episode / "manifests/session_manifest.json", manifest)
    hashes = {str(f.relative_to(episode)): digest(f) for f in sorted(episode.rglob("*")) if f.is_file()}
    atomic_json(episode / "manifests/session_hashes.json", hashes)


def parameter_contracts(product):
    def params(path):
        data = yaml.safe_load((product / path).read_text())
        return next(iter(data.values()))["ros__parameters"]
    def flatten(data, prefix=""):
        result = {}
        for key, value in data.items():
            name = prefix + key
            result.update(flatten(value, name + ".") if isinstance(value, dict) else {name: value})
        return result
    base = Path("src/core/autoracer_localization/config/pilot_compatible")
    contracts = {
        "/rc_vehicle_interface": {"telemetry_only": True, "use_sim_time": False},
        "/g90/g90_nmea_adapter": {**flatten(params(RC / "config/rc/g90.param.yaml")), "use_sim_time": False},
        "/localization/pose_estimator/ndt_scan_matcher": {
            **flatten(params(RC / "config/rc/ndt_scan_matcher.param.yaml")), "use_sim_time": False},
        "/localization/pose_estimator/pose_covariance_modifier_node": {
            **flatten(params(base / "pose_covariance_modifier.param.yaml")),
            "gnss_position_updates_enabled": True, "gnss_quality_status_required": False,
            "use_sim_time": False},
        "/localization/pose_twist_fusion_filter/ekf_localizer": {
            **flatten(params(base / "ekf_localizer.param.yaml")), "use_sim_time": False},
    }
    # This retained legacy YAML key is not declared by the locked EKF. Asking
    # rclcpp for it would reject the whole GetParameters request. Do not turn an
    # unused historical setting into a new outdoor preflight requirement.
    contracts["/localization/pose_twist_fusion_filter/ekf_localizer"].pop(
        "pose_measurement.pose_measure_uncertainty_time", None)
    return contracts


def make_monitor(config, episode):
    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import parameter_value_to_python
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from rcl_interfaces.srv import GetParameters
    from rosidl_runtime_py.utilities import get_message
    from tf2_ros import Buffer, TransformListener
    from rclpy.time import Time

    class Monitor(Node):
        def __init__(self):
            super().__init__("gnss_ndt_field_test_stage1")
            self.readings, self.diagnostics, self.subs, self.graph = {}, {}, {}, {}
            self.diagnostic_history = {}
            self.expected = parameter_contracts(ROOT)
            self.parameter_clients = {n: self.create_client(GetParameters, n + "/get_parameters") for n in self.expected}
            self.pending, self.actual, self.param_times = {}, {}, {}
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)
            self.timer = self.create_timer(1.0, self.discover)
            runtime = yaml.safe_load((ROOT / RC / "config/rc/race_runtime.param.yaml").read_text())["race_runtime_manager"]["ros__parameters"]
            self.ndt_timeout = runtime["ndt_pose_timeout_sec"]
            self.ekf_timeout = runtime["localization_timeout_sec"]

        def discover(self):
            mono = time.monotonic()
            graph = dict(self.get_topic_names_and_types())
            self.graph = {}
            for topic in config["topics"]:
                types = graph.get(topic, [])
                self.graph[topic] = {"types": types, "publisher_count": self.count_publishers(topic)}
                if topic in self.subs or len(types) != 1:
                    continue
                qos = QoSProfile(depth=100,
                    reliability=ReliabilityPolicy.RELIABLE if topic in LATCHED else ReliabilityPolicy.BEST_EFFORT,
                    durability=DurabilityPolicy.TRANSIENT_LOCAL if topic in LATCHED else DurabilityPolicy.VOLATILE)
                self.subs[topic] = self.create_subscription(get_message(types[0]), topic,
                    lambda msg, t=topic: self.receive(t, msg), qos)
            for name, expected in self.expected.items():
                if name in self.pending:
                    future, started = self.pending[name]
                    if future.done():
                        try:
                            response = future.result()
                            self.actual[name] = dict(zip(expected, [parameter_value_to_python(v) for v in response.values]))
                            self.param_times[name] = mono
                        except Exception:
                            self.actual.pop(name, None)
                        del self.pending[name]
                    elif mono-started > 3:
                        future.cancel()
                        del self.pending[name]
                elif mono-self.param_times.get(name, -10) >= 5 and self.parameter_clients[name].service_is_ready():
                    self.pending[name] = (self.parameter_clients[name].call_async(GetParameters.Request(names=list(expected))), mono)
            atomic_json(episode / "manifests/runtime_parameters.json", self.actual)
            atomic_json(episode / "manifests/topic_inventory.json", self.graph)

        def receive(self, topic, msg):
            stamp = getattr(getattr(msg, "header", None), "stamp", getattr(msg, "stamp", None))
            sec = None if stamp is None else stamp.sec + stamp.nanosec*1e-9
            valid = sec is None or sec > 0
            previous = self.readings.get(topic, {})
            regressed = sec is not None and previous.get("stamp") is not None and sec < previous["stamp"]
            # Independent producers share /diagnostics; their arrival order is
            # not a single timestamp sequence. Compare each status source below.
            if topic == "/diagnostics":
                regressed = False
            value = getattr(msg, "data", None)
            if hasattr(value, "tolist"):
                value = value.tolist()
            if isinstance(value, (bytes, bytearray)) or topic.endswith("pointcloud"):
                value = None
            if topic in (NDT, EKF, GNSS):
                p = msg.pose.pose
                valid &= all(math.isfinite(x) for x in (p.position.x, p.position.y, p.position.z,
                    p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w, *msg.pose.covariance))
                valid &= abs(sum(x*x for x in (p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w))-1) < .01
                valid &= msg.header.frame_id == "map"
            if topic.endswith("pointcloud"):
                valid &= msg.width*msg.height > 0 and bool(msg.header.frame_id)
            if topic == "/sensing/imu/imu_data":
                valid &= msg.header.frame_id == "imu_link" and all(math.isfinite(x) for x in (
                    msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z,
                    msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z))
            if topic == VELOCITY:
                valid &= math.isfinite(msg.longitudinal_velocity)
                value = msg.longitudinal_velocity
            if topic == INIT:
                value = msg.state
            self.readings[topic] = {"stamp": sec, "received": time.monotonic(), "valid": bool(valid and not regressed),
                "count": previous.get("count", 0)+1, "stamp_regressions": previous.get("stamp_regressions", 0)+int(regressed), "value": value}
            if topic == "/diagnostics":
                for status in msg.status:
                    # ROS byte fields are single-byte bytes on Humble. Normalize
                    # at receipt for both severity comparisons and JSON evidence.
                    level = status.level[0] if isinstance(status.level, (bytes, bytearray)) else int(status.level)
                    identity = (status.name, status.hardware_id)
                    last_stamp, regressions = self.diagnostic_history.get(identity, (None, 0))
                    if sec is not None and last_stamp is not None and sec < last_stamp:
                        regressions += 1
                    self.diagnostic_history[identity] = (sec, regressions)
                    entry = {"name": status.name, "hardware_id": status.hardware_id, "level": level,
                             "message": status.message, "values": {v.key: v.value for v in status.values},
                             "received": time.monotonic(), "stamp": sec, "stamp_regressions": regressions}
                    self.diagnostics["G90" if status.hardware_id == "G90" else status.name] = entry

        def state(self):
            mono = time.monotonic()
            state = evaluate(self.readings, self.diagnostics, self.get_clock().now().nanoseconds*1e-9,
                             mono, config, self.ndt_timeout, self.ekf_timeout)
            for name, expected in self.expected.items():
                actual = self.actual.get(name)
                if actual is None or mono-self.param_times.get(name, 0) > 10:
                    state["critical"].append("parameter readback unavailable: " + name)
                elif actual != expected:
                    different = [k for k in expected if actual.get(k) != expected[k]]
                    state["critical"].append("parameter mismatch: " + name + " " + ",".join(different))
            for frame in ("lidar_top", "imu_link", "gnss_link"):
                if not self.tf_buffer.can_transform("base_link", frame, Time()):
                    state["critical"].append("missing TF base_link -> " + frame)
            if state["localization_ready"] and not self.tf_buffer.can_transform("map", "base_link", Time()):
                state["localization_ready"] = False
                state["warnings"].append("missing TF map -> base_link: DO NOT DRIVE")
            nodes = self.get_node_names_and_namespaces()
            duplicates = [str(n) for n, count in Counter(nodes).items() if count > 1]
            if duplicates:
                state["critical"].append("duplicate ROS nodes: " + ",".join(duplicates))
            for name, namespace in nodes:
                if name in FORBIDDEN_NODES:
                    state["critical"].append("unexpected control node: " + namespace + "/" + name)
            for topic, _ in self.get_topic_names_and_types():
                if topic.startswith("/control/") and self.count_publishers(topic):
                    state["critical"].append("unexpected control publisher: " + topic)
            for topic in (*CRITICAL, NDT, EKF, GNSS):
                if self.count_publishers(topic) > 1:
                    state["critical"].append("duplicate publisher: " + topic)
            for topic, row in self.readings.items():
                if row["stamp_regressions"]:
                    state["warnings"].append("timestamp regression observed: " + topic)
            for key, diag in self.diagnostics.items():
                if diag.get("stamp_regressions", 0):
                    state["warnings"].append("timestamp regression observed: /diagnostics [" + diag["name"] + "]")
                if diag["level"] >= 2 and mono-diag["received"] <= config["diagnostic_age_sec"]:
                    state["warnings"].append(diag["name"] + ": " + diag["message"])
                    if "ndt" in diag["name"].lower() or "ekf" in diag["name"].lower():
                        state["localization_ready"] = False
            state["record_ready"] = not state["critical"]
            # Initialization state is latched; do not invent a timeout for it.
            from autoware_adapi_v1_msgs.msg import LocalizationInitializationState
            if self.readings.get(INIT, {}).get("value") != LocalizationInitializationState.INITIALIZED:
                state["localization_ready"] = False
                state["warnings"].append("localization initialization not confirmed: DO NOT DRIVE")
            state["drive_observation_ready"] = state["record_ready"] and state["localization_ready"]
            return state

    return Monitor()


def record_runtime_identity(episode):
    from ament_index_python.packages import get_package_prefix, get_package_share_directory
    packages = ("autoracer_rc_adapter", "autoracer_localization", "autoracer_rc_bringup",
                "autoware_ndt_scan_matcher", "autoware_ekf_localizer", "autoware_pose_covariance_modifier",
                "autoware_gnss_poser", "hipnuc_imu", "lslidar_driver", "nmea_navsat_driver")
    result = {}
    for name in packages:
        prefix = Path(get_package_prefix(name))
        share = Path(get_package_share_directory(name))
        files = set((prefix / "lib" / name).glob("*")) | set((prefix / "lib").glob("*.so*"))
        result[name] = {"prefix": str(prefix), "share": str(share), "files": [
            {"path": str(p), "resolved": str(p.resolve()), "sha256": digest(p)}
            for p in sorted(files) if p.is_file()]}
    atomic_json(episode / "manifests/installed_runtime.json", result)


def check_device_ownership(args):
    for device in (args.imu_device, args.g90_device, args.g90_com2_device, args.chassis_device):
        path = Path(device)
        if not path.exists() or not os.access(path, os.R_OK | os.W_OK):
            raise RuntimeError("device absent or inaccessible: " + device)
        if subprocess.run(["fuser", str(path.resolve())], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL).returncode == 0:
            raise RuntimeError("device is owned by another process: " + device)
    for port in (2368, 2369):
        if subprocess.run(["fuser", f"{port}/udp"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL).returncode == 0:
            raise RuntimeError("LiDAR UDP port is already in use")
    from autoracer_rc_adapter.g90_ntrip_relay_node import load_ntrip_config
    # The existing loader validates owner/mode/contents. Never copy or print credentials.
    load_ntrip_config(Path(args.ntrip_config), serial_device=args.g90_com2_device, serial_baud=115200)


def run_workflow(args, config, map_path):
    import rclpy
    lock = open(f"/tmp/autoracer-rc-gnss-ndt-stage1-{os.getuid()}.lock", "a")
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    episode, manifest = create_session(ROOT, ROOT / "data/gnss_ndt_stage1", args.map_id, args.operator)
    print("GNSS–NDT Field Test Stage 1\nSession: " + str(episode), flush=True)
    print("S = start recording. Manually stop the vehicle BEFORE Q. Software NEVER brakes or commands the car.", flush=True)
    graph = recorder = monitor = None
    panel = TerminalPanel()
    keys = OperatorKeys()
    evidence = Evidence()
    interrupted = False
    forced = False
    def interrupt(_sig, _frame):
        nonlocal interrupted
        interrupted = True
    old_handlers = {s: signal.signal(s, interrupt) for s in (signal.SIGINT, signal.SIGTERM)}
    try:
        check_device_ownership(args)
        record_runtime_identity(episode)
        try:
            sync = subprocess.run(["timedatectl", "show", "--property=NTPSynchronized", "--value"],
                                  capture_output=True, text=True, timeout=2)
            manifest["clock"]["ntp_synchronized"] = sync.stdout.strip() if sync.returncode == 0 else "unknown"
        except (OSError, subprocess.TimeoutExpired):
            manifest["clock"]["ntp_synchronized"] = "unknown"
        if shutil.disk_usage(episode).free < config["reserved_disk_bytes"]:
            raise RuntimeError("less than 10 GiB free")
        from rclpy.signals import SignalHandlerOptions
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        monitor = make_monitor(config, episode)
        until = time.monotonic()+2
        while time.monotonic() < until:
            rclpy.spin_once(monitor, timeout_sec=.1)
        for name, namespace in monitor.get_node_names_and_namespaces():
            if (namespace.startswith(("/localization", "/g90", "/cx", "/map")) or name in
                    FORBIDDEN_NODES | {"rc_vehicle_interface", "IMU_publisher", "imu_qos_adapter", "c32_pointcloud_adapter", "pointcloud_container"}):
                raise RuntimeError("production graph already active: " + namespace + "/" + name)
        for topic in (*CRITICAL, NDT, EKF, GNSS, "/map/map_projector_info"):
            if monitor.count_publishers(topic):
                raise RuntimeError("production publisher already active: " + topic)
        command = ["ros2", "launch", "autoracer_rc_bringup", "gnss_ndt_field_test.launch.py",
                   "localization_map_path:=" + str(map_path), "imu_device:=" + args.imu_device,
                   "g90_device:=" + args.g90_device, "g90_com2_device:=" + args.g90_com2_device,
                   "chassis_serial_port:=" + args.chassis_device, "g90_ntrip_config_file:=" + args.ntrip_config]
        manifest["launch_argv"] = command
        env = dict(os.environ, ROS_LOG_DIR=str(episode / "session/ros"))
        graph = OwnedProcess(command, episode / "session/localization.log", env)
        last_display, last_size, last_growth = 0, 0, time.monotonic()
        fault = None
        last_key_result = ""
        recording_started_mono = None
        keys.start()
        with (episode / "session/status.jsonl").open("x") as status_log:
            while not interrupted:
                rclpy.spin_once(monitor, timeout_sec=.05)
                mono = time.monotonic()
                key = keys.read()
                if key == "EOF":
                    interrupted = True
                    break
                if key is None and mono-last_display < config["status_period_sec"]:
                    continue
                last_display = mono
                state = monitor.state()
                state.update(time=now(), monotonic=mono, recording=recorder is not None)
                if graph.process.poll() is not None:
                    fault = "localization launch exited"
                if recorder and recorder.process.poll() is not None:
                    fault = "recorder exited unexpectedly"
                    manifest["recording"]["fault"] = fault
                if shutil.disk_usage(episode).free < config["reserved_disk_bytes"]:
                    fault = "disk reserve exhausted"
                if recorder:
                    size = sum(p.stat().st_size for p in (episode / "raw").rglob("*") if p.is_file())
                    if size > last_size:
                        last_growth = mono
                    last_size = size
                    if mono-last_growth > 10:
                        fault = "recorder files not growing; preserve incomplete evidence"
                        manifest["recording"]["fault"] = fault
                    evidence.observe(state)
                # An unsafe graph/telemetry mode must never be presented as a warning.
                if any("unexpected control" in x or "parameter mismatch: /rc_vehicle_interface" in x for x in state["critical"]):
                    fault = "receive-only safety boundary violated"
                if fault:
                    state["critical"].append(fault)
                status_log.write(json.dumps({"state": state, "topics": monitor.readings,
                                             "diagnostics": monitor.diagnostics}, ensure_ascii=False) + "\n")
                status_log.flush()
                required = (*CRITICAL, "/diagnostics", "/tf_static")
                if state["drive_observation_ready"]:
                    required += (NDT, EKF)
                writing = bool(recorder and recorder.process.poll() is None and last_size > 0
                               and mono-last_growth < 3 and recorder_has_subscriptions(monitor, required))
                if writing and last_key_result == "已收到 S，正在启动录制器":
                    last_key_result = "S 已执行，录制数据持续写入"
                elapsed = mono-recording_started_mono if recording_started_mono is not None else 0
                lines = panel_lines(state, episode, args.map_id, recorder is not None, writing,
                                    elapsed, last_size, last_key_result, fault)
                if manifest["clock"]["ntp_synchronized"] != "yes":
                    lines.append("WARN: host NTP synchronization unconfirmed; source timestamps/ages are recorded.")
                panel.render(lines)
                if fault == "disk reserve exhausted" and recorder:
                    manifest["recording"]["fault"] = fault
                    forced |= recorder.stop()
                    manifest["recording"]["exit_code"] = recorder.process.returncode
                    recorder = None
                if key is not None:
                    if key == "q":
                        manifest["status"] = "FAULT" if fault else ("COMPLETED" if recorder else "CANCELLED")
                        manifest["stop_reason"] = fault or "operator_q_after_manual_stop"
                        break
                    if key == "s" and recorder is None and state["record_ready"] and not fault:
                        cmd = recording_command(episode, config)
                        manifest["status"] = "RECORDING"
                        manifest["recording"] = {"status": "RECORDING", "started_at": now(), "argv": cmd,
                                                 "requested_topics": config["topics"]}
                        evidence.reset()
                        recorder = OwnedProcess(cmd, episode / "session/recorder.log", env)
                        last_growth = mono
                        recording_started_mono = mono
                        last_key_result = "已收到 S，正在启动录制器"
                        panel.render(panel_lines(state, episode, args.map_id, True, False,
                                                 0, 0, last_key_result))
                    elif key == "s":
                        last_key_result = ("已收到 S，录制进程已启动，无需重复按键" if recorder
                                           else "S 未执行：" + (fault or "; ".join(state["critical"]) or "预检未就绪"))
                        lines[3] = "操作反馈：" + last_key_result
                        panel.render(lines)
                atomic_json(episode / "manifests/session_manifest.json", manifest)
    except Exception as error:
        keys.close()
        panel.close()
        manifest.update(status="FAILED", stop_reason=str(error))
        print("FAILED: " + str(error) + "\nEvidence: " + str(episode), flush=True)
        if sys.stdin.isatty() and not interrupted:
            while input("Press Q to acknowledge and finish: ").strip().lower() != "q":
                pass
    finally:
        keys.close()
        panel.close()
        if interrupted:
            manifest.update(status="INTERRUPTED", stop_reason="signal_or_terminal_closed; manual stop required")
            print("Interrupted: stop the vehicle manually. Software sends no braking command.", flush=True)
        if recorder:
            forced |= recorder.stop()
            manifest["recording"]["exit_code"] = recorder.process.returncode
        if graph:
            graph.stop()
            manifest["launch_exit_code"] = graph.process.returncode
        if monitor:
            monitor.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        finalize(episode, manifest, config, evidence, forced)
        for sig, handler in old_handlers.items():
            signal.signal(sig, handler)
        lock.close()
    print("Session preserved: " + str(episode), flush=True)
    print("录制结果：" + manifest["recording"]["status"] + "（封存状态不代表定位验证通过）", flush=True)
    return 0 if manifest["status"] in {"COMPLETED", "CANCELLED"} and manifest["recording"]["status"] != "INCOMPLETE" else 1


def select_map(product):
    candidates = sorted(p.parent.name for p in (product / "maps").glob("*/release_manifest.json"))
    if not candidates:
        raise ValueError("No map release manifests found")
    print("请选择地图（选择后仍会校验发布状态与完整性）：")
    for number, name in enumerate(candidates, 1):
        print(f"  {number}. {name}")
    print("  0. 返回")
    while True:
        try:
            choice = input("地图编号：").strip()
        except EOFError:
            return None
        if choice.lower() in {"0", "q"}:
            return None
        if choice.isascii() and choice.isdecimal() and len(choice) <= len(str(len(candidates))):
            number = int(choice)
            if 1 <= number <= len(candidates):
                return candidates[number - 1]
        print(f"请输入 1–{len(candidates)} 的编号，或输入 0 返回。")


def main():
    parser = argparse.ArgumentParser(description="GNSS–NDT Field Test Stage 1: S record; stop vehicle, then Q finalize")
    parser.add_argument("--map-id")
    parser.add_argument("--operator", default=os.environ.get("USER", "unknown"))
    parser.add_argument("--check-only", action="store_true", help="validate local inputs; no ROS nodes or device access")
    parser.add_argument("--imu-device", required=True)
    parser.add_argument("--g90-device", required=True)
    parser.add_argument("--g90-com2-device", required=True)
    parser.add_argument("--chassis-device", required=True)
    parser.add_argument("--ntrip-config", required=True)
    args = parser.parse_args()
    config = yaml.safe_load((ROOT / CONFIG).read_text())
    if not args.map_id:
        args.map_id = select_map(ROOT)
        if args.map_id is None:
            return 0
    map_path = validate_map(ROOT, args.map_id)
    if args.check_only:
        print(json.dumps({"map": str(map_path), "mode": config["localization_mode"], "hardware_started": False}))
        return 0
    return run_workflow(args, config, map_path)


if __name__ == "__main__":
    raise SystemExit(main())
