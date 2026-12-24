"""B1 runs only the vehicle. The ROS test runs in the existing Orin sandbox."""

import hashlib
import json
import math
import re
import select
import subprocess
import sys
import tempfile
import time
from contextlib import contextmanager
from pathlib import Path

from autoracer.common import Invalid, canonical, file_hash, local, require
from autoracer.simulation import MESSAGE, SOCKET
from simulation.carmaker.transport import launch
from autoracer.source import execution_index

from . import field_course as field
from .scenes import BYPASS, HOLD, MAPS, SCENES, TURN

ROOT = Path(__file__).resolve().parents[2]
HERE = "simulation/indoor/"
ADAPTER = "src/platform/rc/autoracer_rc_adapter/"
ASSETS = "data/references/carmaker-rc/"
FILES = {
    "driver.cpp": HERE + "driver.cpp",
    "plant.py": HERE + "plant.py",
    "native.py": "simulation/carmaker/native.py",
    "rc_vehicle_kinematics.cpp": ADAPTER + "src/rc_vehicle_kinematics.cpp",
    "autoracer_rc_adapter/rc_vehicle_kinematics.hpp": ADAPTER
    + "include/autoracer_rc_adapter/rc_vehicle_kinematics.hpp",
    "Tire": ASSETS + "Tire",
    "Vehicle": ASSETS + "Vehicle",
}


@contextmanager
def process(args):
    proc = subprocess.Popen(args, cwd=ROOT, bufsize=0, stdin=subprocess.PIPE, stdout=subprocess.PIPE)
    try:
        yield proc
    finally:
        proc.stdin.close()
        proc.stdout.close()
        try:
            proc.wait(timeout=4)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()


def receive(proc, seconds):
    require(select.select([proc.stdout], [], [], seconds)[0], "室内仿真数据超时")
    row = proc.stdout.readline(4096)
    require(row.endswith(b"\n"), "室内仿真进程提前退出，保留本次记录")
    return row.strip()


def send(proc, data):
    packet = memoryview(data + b"\n")
    while packet:
        sent = proc.stdin.write(packet)
        if not sent:
            raise BrokenPipeError("short write")
        packet = packet[sent:]
    proc.stdin.flush()


def state(row, seq):
    fields = row.split()
    require(
        len(fields) == 11 and fields[0] == b"STATE" and fields[1] == str(seq).encode(),
        "车身采样帧次序错误",
    )
    values = list(map(float, fields[2:]))
    require(
        all(map(math.isfinite, values))
        and abs(values[0] - seq * 0.05) < 0.002
        and values[-2] >= abs(values[4]) - 1e-8
        and 0 <= values[-1] <= values[0] + 0.002,
        "车身采样时钟或数值无效",
    )
    return values


def passed(report):
    if report.get("variant") in field.VARIANTS:
        return field.passed(report)
    if (
        report["outcome"] not in ("reached", "planned_stop")
        or report.get("held_at") is not None
        or report["first_contact_s"]
        or report["overspeed_s"] > 0
        or report["peak_speed_mps"] > 0.5
        or report["first_error"] is not None
    ):
        return False
    if report["scene"] != "clear" and report["inserted_s"] is None:
        return False
    if report.get("perception") == "c32":
        if report["invalid_scans"] or (report["scene"] != "clear" and report["detections"] < 2):
            return False
    if report["scene"] in HOLD:
        return (
            report["outcome"] == "planned_stop"
            and report["min_stop_gap_m"] >= 0.30
            and abs(report["end_speed_mps"]) <= 0.01
        )
    if report["scene"] in BYPASS and not (report["bypass_seen"] and report["rejoined"]):
        return False
    return report["outcome"] == "reached" and report["end_s_m"] >= report["target_m"]


def inputs(version, historical=False):
    course = MAPS[version]
    files = execution_index(ROOT, course=course, services=("indoor_perception",))
    for name in (
        "tests/verify_chain.py",
        "tests/verify_isolation.sh",
        HERE + "client.py",
        HERE + "run.py",
        HERE + "lidar.py",
        HERE + "scenes.py",
        HERE + "field_course.py",
        HERE + "outdoor.py",
        f"maps/{course}/release_manifest.json",
        f"maps/{course}/input_contract.json",
        f"maps/{course}/pointcloud_map_metadata.yaml",
        *(
            [f"maps/{course}/indoor_perception.json", f"maps/{course}/indoor_grid.npz"]
            if version in ("v2", "v2_1")
            else []
        ),
    ):
        files[name] = file_hash(local(ROOT, name))
    if historical:
        files = {k: v for k, v in files.items() if not k.startswith(f"courses/{course}/")}
        files.update(field.archived(ROOT, version)[0])
    elif version == "wangu":
        # This historical racing line explicitly permits local simulation only.
        # Pin this exact diagnostic pairing. It cannot approve a changed release.
        require(
            files[f"maps/{course}/release_manifest.json"]
            == "d56924bb5383c01d024cef3c53924c25f0cb4d3670f932b1ea79b2f227622152"
            and files[f"maps/{course}/input_contract.json"]
            == "e6f03c8e753ec9714e5b002fe45fcacd45000c6eb8c9ac3d24eb14bdabe3c918"
            and files[f"maps/{course}/pointcloud_map_metadata.yaml"]
            == "487fef3366320069b3681b62651b07b30af7bd5dbadbc857c0ca0371416e32bb"
            and files[f"courses/{course}/course.csv"]
            == "062352165076daed63ddf1a2f068495f6b42ffb532bc7fa2569e9d893dd7d9ad",
            "Wangu 仿真资产版本变化",
        )
    return files


def run(version, scene, window, distance, variant, seed=None):
    historical = variant in field.VARIANTS
    require(
        (historical and field.valid_selection(version, variant, window) and scene in field.FIELD_SCENES
         and distance is None and type(seed) is int and 0 <= seed < 2**32)
        or (seed is None and version in MAPS
        and scene in SCENES
        and (scene not in TURN or distance >= 20)
        and window in ("stock", "3", "5", "7")
        and variant in ("original", "local", "restart", "tracking")
        and distance in (5, 10, 20, 30, 35)),
        "无效的 RC 仿真组合",
    )
    require(SOCKET.is_socket(), MESSAGE)
    speed = field.MAX_SPEED if historical else 0.5
    for asset in ("Vehicle", "Tire"):
        require((ROOT / ASSETS / asset).is_file(), "缺少 RC 仿真车模 " + ASSETS + asset)
    package = {key: local(ROOT, path).read_bytes().hex() for key, path in FILES.items()}
    if historical:
        package["historical"] = b"rc-field-4.3".hex()
        if variant == "field-hold":
            package["standstill"] = b"position".hex()
        distance = field.archived(ROOT, version)[2]
    payload = canonical(package)
    bundle = hashlib.sha256(payload + b"\n").hexdigest()
    manifest = canonical(inputs(version, historical)) + b"\n"
    cmd = launch("rc", bundle)
    test = [
        "bash",
        "tests/verify_isolation.sh",
        "--indoor",
        version,
        scene,
        window,
        str(distance),
        # The comparison changes only the stop response on B1. Reuse
        # precisely the same ROS test path and the original route width.
        "field-preview" if variant == "field-hold" else variant,
        *([str(seed)] if historical else []),
    ]
    parent = ROOT / "dist/indoor"
    parent.mkdir(parents=True, exist_ok=True)
    folder = Path(tempfile.mkdtemp(dir=parent, prefix=time.strftime("%Y%m%d-%H%M%S-")))
    report = {
        "vehicle": "rc",
        "variant": variant,
        "plant": "CarMaker 15.1 GhostRabbit",
        "map": version,
        "scene": scene,
        "window": window,
        "target_m": distance,
        "package_sha256": bundle,
        "diagnostic_only": True,
        "local_sha256": hashlib.sha256(manifest).hexdigest(),
        "perception": "c32",
        "map_binding": "simulation_only_hash_mismatch" if version == "wangu" else "simulation",
        "sensor_model": "360x32 flat PCD columns, 8 m, no camera",
        "localization": "simulated",
        "outcome": "incomplete",
        "passed": False,
        "evidence": str(folder.relative_to(ROOT)),
    }
    if historical:
        report.update(episode=field.EPISODES[version][0], seed=seed, max_speed_mps=speed,
                      map_binding="verified_episode", obstacle_stop_reserve_m=field.RESERVE,
                      vehicle_buffer_frames=3)
        if variant == "field-width":
            report.update(hypothetical_offset_m=field.WIDTH_TRIAL_M)
        if variant == "field-hold":
            report.update(plant="CarMaker 15.1 GhostRabbit · experimental standstill servo")
    (folder / "inputs.json").write_bytes(manifest)
    print("RC C32 仿真记录", report["evidence"], flush=True, file=sys.stderr)
    trace_digest = hashlib.sha256()
    phase, frames, progress = "initialization", 0, None
    try:
        with process(cmd) as plant, (folder / "trace.jsonl").open("xb") as trace:
            send(plant, payload)
            for key, pattern in (
                ("PACKAGE", r"autoracer-rc\.[a-z0-9_]{8}"),
                ("TRIAL", r"trial-[a-z0-9_]{8}"),
            ):
                prefix, name = receive(plant, 12).decode().split()
                require(key == prefix and re.fullmatch(pattern, name), "4090 返回了无效的试验标识")
                report[key.lower()] = name
            # Wait for the build and the first stationary frame before
            # enabling the ROS test. Its freshness clock runs in wall time.
            initial = state(receive(plant, 35), 0)
            sent = None
            with process(test) as ros:
                for seq in range(20 * (field.TIMEOUT + 2) if historical else 2600):
                    phase = "vehicle_state"
                    sample = initial if seq == 0 else state(receive(plant, 2), seq)
                    vehicle_ms = (time.monotonic() - sent) * 1000 if sent is not None else None
                    phase = "ros_response"
                    send(ros, canonical(sample))
                    size = int(receive(ros, (150 if historical else 45) if seq == 0 else 4))
                    phase = "ros_packet"
                    require(0 < size < 300000, "invalid frame length")
                    packet = bytearray()
                    while len(packet) < size:
                        require(select.select([ros.stdout], [], [], 2)[0], "scan timeout")
                        part = ros.stdout.read(size - len(packet))
                        require(part, "truncated scan")
                        packet.extend(part)
                    item = json.loads(packet)
                    if historical:
                        item["vehicle_wait_ms"] = round(vehicle_ms, 3) if seq else None
                    if not seq and "layout" in item:
                        (folder / "layout.json").write_bytes(canonical(item["layout"]) + b"\n")
                        report["layout_sha256"] = file_hash(folder / "layout.json")
                    row = (json.dumps([sample, item], allow_nan=False) + "\n").encode()
                    trace.write(row)
                    trace_digest.update(row)
                    frames, progress = seq + 1, item.get("s")
                    if not seq % 40:
                        trace.flush()
                    if "result" in item:
                        phase = "shutdown"
                        send(plant, b"STOP")
                        for tail in range(report.get("vehicle_buffer_frames", 0)):
                            # These are after the stop of the experiment and
                            # never enter ROS, the replay or scoring.
                            state(receive(plant, 2), seq + tail + 1)
                        require(
                            receive(plant, 12) == b"DONE" and plant.wait(5) == 0 and ros.wait(10) == 0,
                            "车身或 ROS 试验未正常结束",
                        )
                        report.update(item["result"])
                        report.update(trace_sha256=trace_digest.hexdigest(), frames=seq+1)
                        report["passed"] = passed(report)
                        break
                    v, angle = item["command"]
                    phase = "vehicle_command"
                    require(0 <= v <= speed and abs(angle) <= 0.34900001, "控制指令超出 RC 试验范围")
                    sent = time.monotonic()
                    send(plant, f"{seq} {v} {angle}".encode())
                else:
                    raise Invalid("超过室内试验时限")
    except (OSError, subprocess.SubprocessError, ValueError) as error:
        if isinstance(error, Invalid):
            report["error"] = str(error)
            raise
        report["error"] = type(error).__name__
        raise Invalid("室内试验中断，请检查 4090 会话和本地 RC 构建") from error
    finally:
        if report["outcome"] == "incomplete":
            report.update(interrupted_at=phase, frames=frames, last_s_m=progress,
                          trace_sha256=trace_digest.hexdigest())
        (folder / "report.json").write_bytes(canonical(report) + b"\n")
    return report


def diagnose(version, scene, window, distance, variant, seed=None):
    """One activation at a time, each with a fresh plant, ROS graph and report."""
    historical = variant in field.VARIANTS
    available = tuple(field.EPISODES) if historical else ("v2_1", "wangu", "site2")
    options = field.FIELD_SCENES if historical else SCENES
    maps = available if version == "all" else (version,)
    scenes = options if scene == "all" else (scene,)
    require(all(m in (available if historical else MAPS) for m in maps)
            and all(s in options for s in scenes), "未知仿真选择")
    if historical:
        seed = field.DEFAULT_SEED if seed is None else seed
        require(type(seed) is int and 0 <= seed < 2**32 and distance is None
                and all(field.valid_selection(m, variant, window) for m in maps),
                "室外全程不指定距离，种子须为 32 位无符号整数。field-width 仅支持 Wangu，"
                "field 和 field-local 使用原控制器窗口")
    else:
        require(seed is None, "仅室外全程支持随机种子")

    def trial(m, s):
        if historical:
            return run(m, s, window, None, variant, seed)
        return run(m, s, window, distance or (20 if s in TURN else 10), variant)
    require(
        distance is None or distance >= 20 or not set(scenes).intersection(TURN), "弯后场景至少需要 20 m"
    )
    if len(maps) * len(scenes) == 1:
        return trial(version, scene)
    folder = ROOT / "dist/indoor"
    folder.mkdir(parents=True, exist_ok=True)
    group = Path(tempfile.mkdtemp(dir=folder, prefix="c32-"))
    print("CarMaker", group.relative_to(ROOT), file=sys.stderr, flush=True)
    rows = []
    with (group / "runs.jsonl").open("x") as output:
        for s in scenes:
            for m in maps:
                report = trial(m, s)
                output.write(json.dumps(report, allow_nan=False) + "\n")
                output.flush()
                rows.append(report)
                print(m, s, report["outcome"], report["passed"], file=sys.stderr, flush=True)
    return {
        "evidence": str(group.relative_to(ROOT)),
        "runs": len(rows),
        "successes": sum(r["passed"] for r in rows),
        "passed": all(r["passed"] for r in rows),
    }
