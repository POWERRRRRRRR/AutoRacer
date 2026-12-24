"""Coordinate one sensor-only TM99 study. Physics and scoring stay outside ROS."""

from contextlib import contextmanager
import gzip
import hashlib
import json
from pathlib import Path
import select
import shutil
import subprocess
import tempfile
import time

import numpy as np

from . import pix, pix_course, pix_gnss, pix_score, pix_world, pix_scene
from .pix_cloud import check, digest, save


COMPARISON = {"pace": "ours", "pace-thu": "thu_adapted",
              "pace-thu-line": "thu_geometry", "pace-thu-speed": "thu_speed"}


def receive(proc, timeout=60):
    # A telemetry line and the next FRAME can arrive in the same SSH read.
    # Keep the tail in userspace, with one deadline for the entire line.
    deadline = time.monotonic() + timeout
    data = proc.pending
    while b"\n" not in data:
        remaining = deadline - time.monotonic()
        check(len(data) < 4096, "oversized simulation frame")
        check(
            remaining > 0 and select.select([proc.stdout], [], [], remaining)[0],
            "timed out waiting for simulator or estimator",
        )
        chunk = proc.stdout.read(4096 - len(data))
        check(chunk, "unexpected EOF, see run logs")
        data.extend(chunk)
    end = data.index(b"\n") + 1
    line = bytes(data[:end])
    del data[:end]
    return line


@contextmanager
def process(cmd, log):
    with (
        log.open("wb") as err,
        subprocess.Popen(
            cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=err, bufsize=0
        ) as proc,
    ):
        proc.pending = bytearray()
        try:
            yield proc
        finally:
            proc.stdin.close()
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                proc.kill()


def send(proc, data):
    rest = memoryview(data)
    while rest:
        n = proc.stdin.write(rest)
        if not n:
            raise BrokenPipeError("partial simulator exchange")
        rest = rest[n:]


def conditions(name, max_kmh=60, *, mip_camera=None):
    check(type(max_kmh) is int and 10 <= max_kmh <= 60, "车速上限须为 10–60 km/h 的整数")
    profile = name == "pace" or name.startswith("pace-")
    mode = "race" if name == "pace" else name.removeprefix("pace-")
    probe = name.removeprefix("pace-probe-") if name.startswith("pace-probe-") else None
    check((mode in ("race", "raw", "fog", "stop", "nominal") and name != "pace-race")
          or name in COMPARISON or probe in pix.SENSOR_PROBES
          or name in ("pace-brake", "pace-outage", "pace-ndt", "pace-lidar",
                      "pace-guard", "pace-manual"),
          "unknown live study")
    trial = dict(
        name=name, seed={"fog": 1823, "nominal": 7091}.get(mode, 452),
        variant="nominal" if mode == "nominal" else "combined",
        rolling=True, fog=mode == "fog", loss={"stop": 2600, "brake": 600}.get(mode),
        calibrate=mode != "raw", max_kmh=max_kmh, strict_peak_mps=max_kmh / 3.6,
        along_peak_m=.4, track_peak_m=.4,
    )
    if mip_camera is not None:
        from .pix_camera import live_profile
        trial["mip_camera"] = live_profile(mip_camera)
    if profile:
        trial["speed_profile"] = "clean_protected"
    if name in COMPARISON and name != "pace":
        check(max_kmh == 60, "当前路面清华对照只使用 60 km/h")
        trial["speed_profile"] = COMPARISON[name]
    if probe:
        trial["probe"] = dict(kind=probe, onset=600, end=1700)
    if mode in ("outage", "ndt", "lidar", "guard", "manual"):
        # Seed 452 delivers the first fixed solution on tick 2, while braked.
        # Without accepted fixes the standard scale estimator stays at 1.0.
        trial.update(gnss_cut=3, localization=mode, calibrate=False)
    if mode == "manual":
        # Operator staging assumption on the frozen map: about a metre along
        # the road from Link.0.Node0, rounded to a 25 cm grid and 5 degrees.
        # No plant log, route index or runtime station is used for this hint.
        trial.update(gnss_cut=0, manual_seed=[929.5, -1674.75, 713.5, float(np.deg2rad(135))])
    return trial


def validate_conditions(trial, *, archived=False):
    if archived and "max_kmh" not in trial:
        expected = conditions(trial["name"], 54)
        del expected["max_kmh"]
    else:
        expected = conditions(trial["name"], trial.get("max_kmh"),
                              mip_camera=trial.get("mip_camera", {}).get("name"))
    check(expected == trial, "changed sensor conditions")


def protected_profile(source, plan, trial):
    # Only the speed envelope may change between the two frozen profiles.
    wet = pix_gnss.frozen_route(source, plan, "buffer_rain")
    if "speed_profile" not in trial:
        return wet
    check(trial["speed_profile"] == "clean_protected", "wrong pace profile")
    ref = pix_gnss.frozen_route(source, plan, "buffer")
    x, y = pix_course.decode(wet), pix_course.decode(ref)
    check(np.array_equal(x[:, [0, 1, 3]], y[:, [0, 1, 3]])
          and 0 <= y[:, 2].min() and y[:, 2].max() <= 15.,
          "pace changed geometry or cap")
    return ref


def planning_surface(source, plan):
    terrain = source.parent / plan["geometry"]
    road = pix_course.checked(terrain / "TM99_joint.rd5", plan["joint_sha256"])
    center, bounds = pix_score.read_surface(road, variable=True)
    ribbon = pix_course.checked(terrain / "ribbon.bin",
        "aaa2787f082453a589285b2d690fe3785c7e70052dc9080b51a565fe439d3696")
    return center, bounds, np.frombuffer(ribbon, "<f8").reshape(-1, 7)


def comparison_references(source, plan):
    """Same TM99-Track-v1.0, pace grip budget and solver speed limit for both lines."""
    from . import pix_performance, pix_resilience

    check(digest(source / "plan.json") == pix_gnss.PLAN_HASH, "wrong comparison baseline")
    trial = conditions("pace", 60)
    pace = pix_course.decode(reference_data(source, plan, trial))
    center, bounds, surface = planning_surface(source, plan)
    a, e, b = pix_course.inputs()
    stats, match, _, _ = pix_course.align(a, e, b)
    check(stats["gates_s_m"] == plan["alignment"]["gates_s_m"], "different timing gates")
    _, corridor = pix_resilience.track_bounds(a, e, center, bounds)
    xy, match = pix_course.fit_thu(a, e, match, corridor, pace)
    yaw = pix_course.geometry(xy)[1]
    margin = pix_score.physical_margin(np.c_[a[:, 0], xy, a[:, 3], yaw], center, bounds)
    check(margin >= plan["limits"]["candidate_clearance_m"], "THU corners outside physical road")
    trusted = match[:, 4].astype(bool)
    requested = np.interp(match[:, 1], pix_course.arc(b[:, :2]), b[:, 4])
    requested[~trusted] = pace[~trusted, 2]
    cap = np.floor(trial["strict_peak_mps"] * 1e7) / 1e7

    def generate(line, demand=None):
        data = pix_performance.speeds(a, line, center, surface, plan["budgets"]["race"],
                                      max_speed=cap, requested=demand)
        ref = pix_course.decode(data)
        check(ref[:, 2].max() <= cap and ref[0, 2] == ref[-1, 2] == 0., "invalid comparison speed")
        return ref

    refs = dict(ours=pace, thu_adapted=generate(xy, requested), thu_geometry=generate(xy),
                thu_speed=generate(pace[:, :2], requested))
    stats.update(adapted_min_margin_m=float(match[:, 7].min()), physical_margin_m=margin,
                 adapted_peak_curvature=float(abs(pix_course.geometry(xy)[2]).max()),
                 adjusted_over_20cm=int(np.sum(trusted & (abs(match[:, 6] - match[:, 2]) > .2))))
    return stats, match, refs


def reference_data(source, plan, trial):
    """Keep archived references reproducible. Only named THU cases may change the pace line."""
    from . import pix_performance

    if trial["name"] in COMPARISON and trial["name"] != "pace":
        validate_conditions(trial)
        _, _, refs = comparison_references(source, plan)
        return pix_course.encode(refs[COMPARISON[trial["name"]]])
    ref = protected_profile(source, plan, trial)
    limit = trial["strict_peak_mps"]
    if limit == pix_course.CAP:
        return ref
    base = pix_course.decode(ref)
    center, _, surface = planning_surface(source, plan)
    budget = plan["budgets"]["race" if "speed_profile" in trial else "race_rain"]
    # The reference format has seven decimals. Round the ceiling towards zero.
    target = np.floor(limit * 1e7) / 1e7
    data = pix_performance.speeds(pix_course.inputs()[0], base[:, :2], center, surface,
                                  budget, max_speed=target)
    planned = pix_course.decode(data)
    check(np.array_equal(planned[:, :2], base[:, :2])
          and np.allclose(planned[:, 3], base[:, 3], rtol=0, atol=2e-6)
          and 0 <= planned[:, 2].min() and planned[:, 2].max() <= limit,
          "invalid re-planned speed or geometry")
    base[:, 2] = planned[:, 2]
    return pix_course.encode(base)


def active_limits(plan, trial):
    if "max_kmh" not in trial:
        return plan["limits"]
    return dict(plan["limits"], peak_mps=trial["strict_peak_mps"])


def localization_flags(trial):
    mode = trial.get("localization")
    flags = ""
    if mode in ("ndt", "lidar"):
        flags += "#define PIX_DIRECT_NDT 1\n"
    if mode == "lidar":
        flags += "#define PIX_LIDAR_ONLY 1\n"
    if mode in ("guard", "manual"):
        flags += "#define PIX_REFINED_ANCHOR 1\n"
    if mode == "manual":
        flags += "#define PIX_MANUAL_SEED " + ", ".join(map(repr, trial["manual_seed"])) + "\n"
    return flags


def prepare(out, trial):
    source = out.parent / pix_gnss.ARCHIVED
    check(digest(source / "plan.json") == pix_gnss.PLAN_HASH, "wrong frozen Plan")
    plan = json.loads((source / "plan.json").read_text())
    case = next(c for c in plan["cases"] if c["key"] == "shadow_protected")
    ref = reference_data(source, plan, trial)
    assets = pix_world.assets()
    check(digest(assets["road"]) == plan["joint_sha256"], "physical road mismatch")
    pix_world.ensure_beams()
    agent = out / "agent"
    agent.mkdir()
    shutil.copyfile(assets["pointcloud"], agent / "map.pcd")
    (agent / "reference.csv").write_bytes(ref)
    (agent / "feedback.h").write_text(
        pix.car.performance_header(**case["tuning"])
        + f"constexpr int max_fix_age={pix_gnss.MAX_AGE};\n"
        + f"#define PIX_SPEED_LIMIT_MPS {trial['strict_peak_mps']!r}\n"
        + localization_flags(trial)
        + ("" if trial["calibrate"] else "#define PIX_FIXED_RADIUS 1\n")
    )
    axis, data = pix_gnss.profiles(out)
    cfg = pix_gnss.scenario(axis, data, "downhill", trial["seed"], trial["fog"])
    return assets, case, plan, axis, cfg


def probe_frame(sensor, probe):
    """Return a new measurement. The driving process never sees the original or the schedule."""
    kind = probe["kind"]
    check(kind in pix.SENSOR_PROBES, "unknown sensor probe")
    m = sensor.copy()
    if sensor["tick"] < probe["onset"]:
        return m
    if kind in ("gnss", "dual"):
        m["fix"] = None
    if kind in ("lidar", "dual"):
        m["n"] = 0
    if kind == "imu-zero":
        m["imu"] = [0.] * 6
    elif kind == "wheel-zero":
        m["wheels"] = [0.] * 4
    elif kind == "one-wheel":
        m["wheels"] = [0., *sensor["wheels"][1:]]
    elif kind == "steer-zero":
        m["steer"] = [0.] * 4
    elif kind == "gnss-bias" and m["fix"] is not None:
        m["fix"] = sensor["fix"].copy()
        m["fix"][2] += 1.
    elif kind == "gyro-bias":
        m["imu"] = sensor["imu"].copy()
        m["imu"][2] += .05
    elif kind == "wheel-bias":
        m["wheels"] = [.9 * v for v in sensor["wheels"]]
    elif kind == "steer-bias":
        m["steer"] = [a + np.deg2rad(5.) for a in sensor["steer"]]
    return m


@contextmanager
def vehicle(out, world, *, cmd, probe=None):
    with (
        process(cmd, out / "ros.log") as proc,
        (out / "returns.bin").open("xb") as display,
        (out / "feedback.jsonl").open("x") as log,
    ):
        check(receive(proc, 95) == b"READY\n", "isolated nodes not ready")
        pending = None

        def log_reference():
            nonlocal pending
            if pending is None:
                return
            ref = json.loads(receive(proc))
            check(
                set(ref) == {"tick", "ekf", "ekf_gnss"} and ref["tick"] == pending["tick"],
                "out of order reference",
            )
            print(json.dumps(pending | ref, allow_nan=False), file=log, flush=True)
            pending = None

        print("ROS ready", flush=True)

        def step(tick, state):
            nonlocal pending
            begin = time.monotonic_ns()
            original, points = world.sense(tick, state)
            header = original
            if probe:
                header = probe_frame(original, probe)
                points = points[:header["n"]]
            # At most one in-flight reference. Drain it before advancing ROS.
            log_reference()
            send(proc, json.dumps(header, allow_nan=False).encode() + b"\n")
            if len(points):
                send(proc, points.tobytes())
            if tick % 5 == 0:
                display.write(pix_scene.sample_echoes(points, state))
            feedback = json.loads(receive(proc))
            check(feedback["tick"] == tick, "out of order control")
            values = feedback["output"]
            check(len(values) == 15 and np.isfinite(values).all(), "invalid controller response")
            pending = dict(sensor=header, cycle_ms=(time.monotonic_ns()-begin)/1e6,
                           cloud_sha256=hashlib.sha256(points.tobytes()).hexdigest(), **feedback)
            if probe:
                pending["pre_fault"] = original
            return values, feedback["speed"]

        yield step
        log_reference()
        send(proc, b"END\n")
        check(proc.wait(15) == 0, "sensor process failed")


def exchange(dest, cmd, payload, step, *, probe=None, camera=None):
    import re

    with (
        process(cmd, dest / "errors.txt") as proc,
        (dest / "states.txt").open("xb") as trace,
        (dest / "plant.txt").open("xb") as plant,
    ):
        send(proc, payload)
        for pattern in (rb"PACKAGE autoracer-pix\.[a-z0-9_]{8}\n", rb"TRIAL trial-[a-z0-9_]{8}\n"):
            line = receive(proc)
            check(re.fullmatch(pattern, line), "unexpected simulation package")
            trace.write(line)
        check(receive(proc) == b"READY\n", "CarMaker startup")
        tick = still = 0
        first_stop = None
        done = False
        while True:
            line = receive(proc)
            if line == b"DONE\n":
                check(done and proc.wait(10) == 0, "early simulator termination")
                trace.write(line)
                return
            check(not done and line.startswith(b"FRAME "), "unexpected simulator data")
            frame = np.asarray(line.split()[1:], float)
            check(
                frame.shape == (18,)
                and np.isfinite(frame).all()
                and frame[0] == tick
                and abs(frame[1] - 0.02 * tick) < 1e-5,
                "simulator frame clock",
            )
            plant.write(line)
            # One-way camera tap. The plant cannot advance until this tick's
            # capture and control finish. No poses or pixels enter the agent.
            if camera is not None and tick % 5 == 0:
                with camera(tick, frame[2:8].copy()):
                    result, speed = step(tick, frame[2:])
            else:
                result, speed = step(tick, frame[2:])
            gas, brake, curve = result[6:9]
            check(
                0 <= gas <= 0.442 and 0 <= brake <= 1 and abs(curve) <= 0.32 and gas * brake == 0,
                "controller envelope",
            )
            terminal = result[4] or result[5] >= 21303
            still = still + 1 if terminal and abs(speed) < 0.05 else 0
            done = still >= 101
            if probe:
                # End a measurement window only on a genuine brake command.
                # A failed speed reading cannot terminate the run prematurely.
                if result[4] and first_stop is None:
                    first_stop = tick
                done = (tick >= probe["end"] and gas == 0 and brake > 0
                        and (first_stop is None or tick - first_stop >= 400))
            send(proc, f"ACT {tick} {gas:.10f} {brake:.10f} {curve:.10f} {int(done)}\n".encode())
            line = receive(proc)
            check(line.startswith(b"S ") and len(line.split()) == 27, "missing plant trace")
            states = np.asarray(line.split()[1:], float)
            check(
                np.isfinite(states).all()
                and abs(states[0] - 0.02 * tick) < 1e-5
                and np.allclose(states[7:10], result[6:9], atol=1e-6, rtol=0),
                "plant applied a different command",
            )
            trace.write(line)
            if tick % 500 == 0:
                print(
                    "tick",
                    tick,
                    "route index",
                    int(result[5]),
                    "speed",
                    round(speed, 2),
                    "stop",
                    bool(result[4]),
                    flush=True,
                )
            tick += 1


def compiled_inputs(out):
    return {
        name: digest(out / name)
        for name in ("agent/pix_feedback.so", "agent/feedback.h", "gnss_config.h", "pix_world.so")
    }


WHEEL = "scipy-1.8.0-cp310-cp310-manylinux_2_17_x86_64.manylinux2014_x86_64.whl"
WHEEL_SHA = "937d28722f13302febde29847bbe554b89073fbb924a30475e5ed7b028898b5f"


def deployed_sources(*, camera=False):
    root = pix.HERE.parents[1]
    config = pix_world.CONTRACT.parent
    profile = root / "src/core/autoracer_localization/config/pilot_compatible"
    paths = [
        *(
            pix.HERE / (name + ".py")
            for name in (
                "pix",
                "pix_cloud",
                "pix_course",
                "pix_fusion",
                "pix_gnss",
                "pix_live",
                "pix_localization",
                "pix_performance",
                "pix_resilience",
                "pix_scene",
                "pix_score",
                "pix_sensors",
                "pix_server",
                "pix_stream",
                "pix_surface",
                "pix_validation",
                "pix_vehicle",
                "pix_world",
                "transport",
            )
        ),
        *(
            pix.HERE / name
            for name in (
                "pix_world.cpp",
                "pix_feedback.cpp",
                "pix_control.h",
                "pix_reference.h",
                "pix_gnss.h",
                "pix_observer.h",
                "pix_selection.h",
            )
        ),
        pix.FILTER,
        pix_world.CONTRACT,
        config / "tm99_pose_covariance_modifier_official_ekf_v110.param.yaml",
        config / "tm99_ekf_competition_high_dynamics_smoothing1_v19.param.yaml",
        *(
            profile / name
            for name in (
                "ekf_localizer.param.yaml",
                "pose_covariance_modifier.param.yaml",
                "ndt_scan_matcher/ndt_scan_matcher.param.yaml",
            )
        ),
        *(
            root / "autoracer" / (name + ".py")
            for name in ("__init__", "common", "simulation", "plan5", "tm99")
        ),
        *(root / "tests" / (name + ".py") for name in ("__init__", "tm99_nodes", "ros_isolation", "tm99_timing")),
    ]
    if camera:
        paths.extend(pix.HERE / n for n in ("pix_camera.py", "pix_fit_world.py", "pix_fit.py",
                                            "pix_fit_sort.cpp", "pix_fit_view.html"))
    return {str(p.relative_to(root)): p for p in paths}


def source_inputs(*, camera=False):
    return {
        (str(p.relative_to(pix.HERE.parents[1])) if p.name == "__init__.py" else p.name): digest(p)
        for p in [
            *deployed_sources(camera=camera).values(),
            pix.HERE / "pix_driver.cpp",
            pix.HERE / "pix_plant.py",
            pix.HERE / "native.py",
            pix.HERE / "pix_view.html",
        ]
    }


def package(path, out, payload):
    import zipfile

    wheel = pix.ARCHIVE / WHEEL
    check(
        wheel.is_file() and not wheel.is_symlink() and digest(wheel) == WHEEL_SHA,
        "缺少已核验的 B1 SciPy 1.8.0 x86_64 运行包",
    )
    with zipfile.ZipFile(path, "x", compression=zipfile.ZIP_DEFLATED, compresslevel=1) as z:
        camera = "mip_camera" in json.loads((out/"conditions.json").read_text())
        for name, p in deployed_sources(camera=camera).items():
            check(p.is_file() and not p.is_symlink(), "invalid sensor module " + name)
            z.write(p, "code/" + name)
        z.write(wheel, "scipy.whl", compress_type=zipfile.ZIP_STORED)
        for name in (
            "agent/map.pcd",
            "agent/feedback.h",
            "agent/reference.csv",
            "axis.npy",
            "profiles.json",
            "conditions.json",
        ):
            z.write(out / name, name)
        z.write(pix_world.assets()["scene"], "scene.glb")
        z.write(pix_world.BEAMS, "code/dist/tm99/pix/" + pix_world.BEAMS.name)
        z.writestr("plant.bundle", payload)


def deploy(dest, payload, out):
    import zipfile
    from . import pix_server, transport

    with tempfile.TemporaryDirectory(dir=out) as tmp:
        path = Path(tmp) / "upload.zip"
        package(path, out, payload)
        sha = digest(path)
        print("B1 upload", path.stat().st_size, sha, flush=True)
        with (
            path.open("rb") as f,
            subprocess.Popen(
                transport.sensors(sha), stdin=f, stdout=subprocess.PIPE, text=True
            ) as proc,
        ):
            session = None
            checksum = None
            for line in proc.stdout:
                print(line, end="", flush=True)
                if line.startswith("SESSION "):
                    session = line.split()[1]
                    (out / "session.txt").write_text(session + "\n")
                if line.startswith("COMPLETE "):
                    checksum = line.split()[1]
            check(proc.wait() == 0 and session and checksum, "B1 sensor execution failed")
        response = Path(tmp) / "session.zip"
        with response.open("xb") as f:
            subprocess.run(transport.results(session), stdout=f, check=True, timeout=600)
        check(digest(response) == checksum, "B1 output checksum")
        with zipfile.ZipFile(response) as z:
            results = pix_server.outputs(json.loads((out/"conditions.json").read_text()))
            check(sorted(z.namelist()) == sorted(results), "invalid B1 output manifest")
            for name in results:
                folder = dest if name in ("errors.txt", "states.txt", "plant.txt") else out
                with z.open(name) as src, (folder / name).open("xb") as dst:
                    shutil.copyfileobj(src, dst)
        receipt = json.loads((out / "execution.json").read_text())
        expected = {
            name: digest(out / name)
            for name in ("agent/map.pcd", "agent/reference.csv", "profiles.json", "conditions.json")
        }
        expected.update(
            {
                "scene.glb": digest(pix_world.assets()["scene"]),
                "plant.bundle": hashlib.sha256(payload).hexdigest(),
            }
        )
        check(
            receipt["inputs"] == expected
            and receipt["host"] == "b1-4090"
            and receipt["autoware"] == pix_server.LIBS
            and receipt["arch"] == "x86_64"
            and receipt["compiled"]["agent/feedback.h"] == digest(out / "agent/feedback.h")
            and receipt["compiled"]["gnss_config.h"]
            == json.loads((out / "plan.json").read_text())["gnss_config"],
            "B1 experiment mismatch",
        )
        save(out / "transfer.json", dict(session=session, sent=sha, received=checksum))


def compare(*, prepare_only):
    """Freeze the four input tables before launching either full sensor run."""
    from autoracer.common import require

    if not prepare_only:
        require(pix.SOCKET.is_socket(), pix.MESSAGE)
    source = pix.ARCHIVE / pix_gnss.ARCHIVED
    baseline = json.loads(pix_course.checked(source / "plan.json", pix_gnss.PLAN_HASH))
    stats, match, refs = comparison_references(source, baseline)
    mode = "prepare" if prepare_only else "compare"
    out = Path(tempfile.mkdtemp(prefix=mode + "-series-", dir=pix.ARCHIVE))
    print(out, flush=True)
    profiles = {}
    for key, ref in refs.items():
        path = out / (key + ".csv")
        path.write_bytes(pix_course.encode(ref))
        profiles[key] = digest(path)
    np.savetxt(out / "alignment.csv", match, fmt="%.7f", delimiter=",", comments="",
               header="s,source_s,offset,heading_error,trusted,raw_margin,adapted_offset,adapted_margin")
    cases = [] if prepare_only else ["pace", "pace-thu"]
    frozen = source_inputs()
    save(out / "plan.json", dict(mode=mode, cases=cases, max_kmh=60, source=frozen,
         assets={p.name: h for p, h in pix_course.HASHES.items()}, source_plan=pix_gnss.PLAN_HASH,
         route_format=pix_course.ROUTE_FORMAT, track=pix_world.TRACK, road=baseline["joint_sha256"],
         alignment=stats, profiles=profiles))
    if prepare_only:
        return dict(diagnostic=str(out), mode=mode, max_kmh=60, raw_eligible=stats["raw_eligible"])
    results = {}
    for name in cases:
        directory = Path(study(name, max_kmh=60)["summary"]).parent
        record = json.loads((directory / "plan.json").read_text())
        check(record["source"] == frozen and record["conditions"] == conditions(name, 60)
              and record["active_reference"] == profiles[COMPARISON[name]], "comparison inputs changed")
        row = json.loads((directory / "summary.json").read_text())
        results[name] = dict(series=directory.name, **{k: row[k] for k in (
            "run", "passed", "finished", "checks", "full_s", "gate_interval_s", "peak_kmh",
            "lateral_p95_m", "lateral_max_m", "min_margin_m", "held_margin_m", "unloaded_s")})
        with (out / "runs.txt").open("a") as log:
            print(name, directory.name, row["run"], file=log)
    passed = all(r["passed"] for r in results.values())
    delta = results["pace-thu"]["gate_interval_s"] - results["pace"]["gate_interval_s"] if passed else None
    summary = dict(passed=passed, results=results, thu_minus_pace_gate_s=delta)
    save(out / "summary.json", summary)
    if all(r["finished"] for r in results.values()):
        from .pix_report import sensor_comparison

        folders = {name: out.parent / r["series"] for name, r in results.items()}
        summary["report"] = str(sensor_comparison(out, out, folders))
    return dict(diagnostic=str(out), **summary)


def study(name="race", *, max_kmh=60, mip_camera=None):
    from autoracer.common import require

    trial = conditions(name, max_kmh, mip_camera=mip_camera)
    require(mip_camera is None or mip_camera in pix.MIP_CAMERAS, "旧版相机仅可复核记录")
    require(pix.SOCKET.is_socket(), pix.MESSAGE)
    out = Path(tempfile.mkdtemp(prefix="localization-series-", dir=pix.ARCHIVE))
    print(out, flush=True)
    source = source_inputs(camera=mip_camera is not None)
    assets, case, plan, axis, cfg = prepare(out, trial)
    save(out / "conditions.json", trial)
    record = dict(
        source=source,
        route_format=pix_course.ROUTE_FORMAT,
        active_reference=digest(out / "agent/reference.csv"),
        speed_peak_source="Car.Fr1.v_0 norm, every solver step",
        track=pix_world.TRACK,
        source_plan=pix_gnss.PLAN_HASH,
        case=case,
        conditions=trial,
        receiver=digest(out / "profiles.json"),
        beams=pix_world.PROFILE,
        limits=active_limits(plan, trial),
        scope="B1 x86_64 / CarMaker lockstep / CPU scene rays / ROS NDT / PIX feedback / ROS EKF shadow",
    )
    np.save(out / "axis.npy", axis, allow_pickle=False)
    record["wheel_calibration"] = "verified_chords" if trial["calibrate"] else "raw"
    record["x86_scipy"] = WHEEL_SHA
    record["gnss_config"] = hashlib.sha256(pix_gnss.config(axis, cfg)).hexdigest()
    save(out / "plan.json", record)
    frozen = digest(out / "plan.json")
    run = pix.trial(
        trial["variant"],
        (out / "agent/reference.csv").read_bytes(),
        source,
        True,
        controller="lqt",
        research=True,
        joint=gzip.compress(assets["road"].read_bytes(), mtime=0, compresslevel=5),
        feedback=out,
    )
    (out / "runs.txt").write_text(run.name + "\n")
    check(digest(out / "plan.json") == frozen and source_inputs(camera=mip_camera is not None) == source, "sensor study changed")
    return evaluate(out)


def pose_metrics(q, xy_heading):
    dx, dy = (xy_heading[:, :2] - q[:, 1:3]).T
    cross = np.abs(dy * np.cos(q[:, 4]) - dx * np.sin(q[:, 4]))
    along = np.abs(dx * np.cos(q[:,4])+dy * np.sin(q[:,4]))
    xy = np.hypot(dx,dy)
    yaw = np.abs(np.rad2deg(np.angle(np.exp(1j * (xy_heading[:, 2] - q[:, 4])))))
    return dict(
        pose_p95_m=float(np.percentile(cross, 95)),
        pose_peak_m=float(cross.max()),
        along_peak_m=float(along.max()), along_p95_m=float(np.percentile(along,95)),
        xy_peak_m=float(xy.max()), xy_p95_m=float(np.percentile(xy,95)),
        pose_yaw_p95_deg=float(np.percentile(yaw, 95)),
        samples=len(q),
    )


def audit_probe(rows, probe, stamps, quality, fresh):
    start, end = probe["onset"], probe["end"]
    check(len(rows) > end, "short probe window")
    changed = 0
    for i, row in enumerate(rows):
        raw, received = row.get("pre_fault"), row["sensor"]
        check(raw is not None and raw["tick"] == i and received == probe_frame(raw, probe),
              "incorrect fault injection")
        origin = raw["fix"][:2] if raw["fix"] else [-1, -1]
        check(origin == [stamps[i], quality[i]], "unexpected receiver before injection")
        if received["n"] == 0:
            check(row["cloud_sha256"] == hashlib.sha256(b"").hexdigest(), "cloud not removed")
        if start <= i <= end:
            changed += raw != received
    check(bool(changed) == (probe["kind"] != "clean"), "probe had no effect")
    if probe["kind"] in ("gnss", "dual"):
        stamps[start:] = quality[start:] = -1
        fresh[start:] = False


def audit_measurements(rows, q, axis, scenario, trial=None):
    # Independent geometry projection only AFTER commands have been applied.
    from scipy.spatial import cKDTree

    n = len(q)
    check(
        len(rows) == n and all(r["tick"] == r["sensor"]["tick"] == i for i, r in enumerate(rows)),
        "missing sensor frame",
    )
    outputs = np.asarray([r["output"] for r in rows])
    check(
        outputs.shape == (n, 15)
        and np.isfinite(outputs).all()
        and np.allclose(outputs[:, 6:9], q[:, 7:10], atol=1.0e-6, rtol=0),
        "unapplied or extra command",
    )
    started = np.flatnonzero(outputs[:, 3])
    check(
        len(started) > 0
        and np.array_equal(started, np.arange(started[0], n))
        and not np.any(q[: started[0], 7]),
        "initialization gap",
    )
    first = int(started[0])
    check(rows[first]["ndt"] is not None and first < (100 if trial else 15), "missing first LiDAR lock")
    if trial:
        check(np.all(q[:first, 8] > 0) and np.all(abs(q[:first, 5]) < .2), "unsafe prearm motion")
    captures = np.asarray([r["sensor"]["n"] for r in rows])
    scans = np.asarray([r["ndt"] is not None for r in rows])
    check(
        np.all((captures >= 0) & (captures <= 48000))
        and not np.any(scans & (captures == 0))
        and not np.any(captures[np.arange(n) % 5 != 0]),
        "matching without LiDAR",
    )
    cells = cKDTree(axis[:, 1:3]).query(q[:, 1:3])[1]
    # Use the same local 6-cell admissibility constraint at hairpins.
    pos = 0
    for i, j in enumerate(cells):
        if abs(j - pos) > 6:
            lo = max(pos - 6, 0)
            cells[i] = lo + np.argmin(np.sum((axis[lo : pos + 7, 1:3] - q[i, 1:3]) ** 2, axis=1))
        pos = cells[i]
    states, _, stamps, quality, fresh = pix_gnss.expected_stream(cells, scenario)
    if trial and trial.get("probe"):
        audit_probe(rows, trial["probe"], stamps, quality, fresh)
    cut = trial.get("gnss_cut") if trial else None
    if cut is not None:
        if cut:
            check(first >= cut and np.count_nonzero(stamps[:cut] >= 0) == 1
                  and quality[cut-1] == 0 and fresh[cut-1], "invalid stationary initialization")
        else:
            check(rows[0].get("initial_hint") == trial["manual_seed"]
                  and abs(q[0,5]) < .2 and all(r.get("initial_hint") is None for r in rows[1:]),
                  "manual seed must be supplied once at rest")
        stamps[cut:] = quality[cut:] = -1
        fresh[cut:] = False
    loss = trial and trial["loss"]
    if loss is not None:
        check(n > loss and not np.any(captures[loss:]), "dual loss absent")
        stamps[loss:] = quality[loss:] = -1
        fresh[loss:] = False
    fixes = np.array([r["sensor"]["fix"][:2] if r["sensor"]["fix"] else [-1, -1] for r in rows])
    check(
        np.array_equal(fixes, np.c_[stamps, quality]), "unexpected GNSS source, timing or quality"
    )
    admitted = fresh & (quality == 0) & (np.arange(n) > first)
    check(np.array_equal(outputs[:, 10], admitted), "stale, missing or degraded GNSS update")
    stop = np.flatnonzero(outputs[:, 4])
    if len(stop):
        check(np.all(outputs[stop[0] :, 4]) and not np.any(q[stop[0] :, 7]), "unsafe resume")
    end = int(stop[0]) + 1 if len(stop) else n
    if trial:
        taken = np.array([r["decisions"]["scan"] for r in rows], bool)
        fixes_used = np.array([r["decisions"]["fix"] for r in rows], bool)
        check(not (taken & ~scans).any() and not (fixes_used & ~admitted).any()
              and np.array_equal(np.maximum.accumulate(np.where(taken|fixes_used,np.arange(n),-1)),
                                 outputs[:,9]), "wrong source adoption")
    else:
        taken = scans & (outputs[:,9] == np.arange(n))
        fixes_used = admitted
    check(end > first + 1, "insufficient sensor data")
    shadow = np.asarray([r["ekf"] for r in rows[first : end - 1]], float)
    check(shadow.shape == (end - first - 1, 3) and np.isfinite(shadow).all(), "missing EKF outputs")
    stats = dict(
        first_ndt_tick=first,
        stop_tick=end - 1 if len(stop) else None,
        total_ticks=n,
        scans=int((captures > 0).sum()),
        ndt_returned=int(scans.sum()),
        ndt_accepted=int(taken.sum()),
        lidar_return_count=int(captures.sum()),
        gnss_received=int((stamps >= 0).sum()),
        gnss_screened=int(admitted.sum()), gnss_used=int(fixes_used.sum()),
        ekf_gnss_forwarded=(sum(r["ekf_gnss"] for r in rows) if "ekf_gnss" in rows[0] else None),
        gnss_propagated_used=int(np.count_nonzero(admitted & (quality == 4))),
        dual_updates=int(outputs[-1, 13]),
        rejects=int(outputs[-1, 14]),
        ekf_shadow=pose_metrics(q[first + 1 : end], shadow),
    )
    stats.update(pose_metrics(q[first:end], outputs[first:end, :3]))
    if cut is not None:
        check(not any(r["sensor"]["fix"] is not None for r in rows[cut:])
              and not fixes_used.any() and not stats["ekf_gnss_forwarded"]
              and all(r["wheel_scale"] == 1. for r in rows), "GNSS leaked into outage")
        if trial["localization"] in ("ndt", "lidar"):
            check(all(r["refined"] is None for r in rows)
                  and np.allclose(outputs[taken, :3],
                                  [rows[j]["ndt"][:3] for j in np.flatnonzero(taken)],
                                  atol=1e-8, rtol=0), "modified direct NDT pose")
        stats["gnss_cut_tick"] = cut
        stats["gnss_after_seed"] = 0
        stats["localization"] = trial["localization"]
        stats["ndt_raw"] = pose_metrics(q[taken], np.array([rows[j]["ndt"][:3]
                                                           for j in np.flatnonzero(taken)]))
    if trial:
        for field in ("compute_ms","match_ms","cycle_ms"):
            values = np.array([r[field] for r in rows if r[field] is not None])
            check(len(values)>0 and np.isfinite(values).all() and values.min()>=0,"timing")
            stats[field] = dict(zip(("p50","p95","p99","max"),
                                    np.percentile(values,[50,95,99,100]).tolist()))
            stats[field]["over_budget"] = int((values > (100 if field=="match_ms" else 20)).sum())
    ticks = np.arange(n)
    last_scan = np.maximum.accumulate(np.where(taken,ticks,-1))
    stats["max_age_s"] = float(np.max((ticks-outputs[:,9])[first:end])*.02)
    last_epoch = np.maximum.accumulate(np.maximum(np.where(taken, ticks, -1),
                                                  np.where(fixes_used, stamps, -1)))
    stats["max_capture_age_s"] = float((ticks - last_epoch)[first:end].max() * .02)
    admitted_epochs = ticks[fixes_used & (ticks < end)]
    stats["max_fix_gap_s"] = float(np.diff(np.r_[first, admitted_epochs, end - 1]).max() * .02)
    for key, mask in (
        ("propagated", states == 4),
        ("8.23km", (axis[cells, 0] >= 8228.69) & (axis[cells, 0] <= 8410.81)),
    ):
        mask &= (np.arange(n) >= first) & (np.arange(n) < end)
        stats[key] = dict(
            ticks=int(mask.sum()),
            ndt=int(taken[mask].sum()), returned=int(scans[mask].sum()),
            max_scan_age_s=float((ticks-last_scan)[mask].max()*.02) if mask.any() else None,
            gnss=int(fixes_used[mask].sum()),
            errors=pose_metrics(q[mask], outputs[mask, :3]) if mask.any() else None,
        )
    return stats


def audit_motion(rows, trial=None):
    from .pix_stream import RollingScale, motion, Inertial

    scale = RollingScale(adaptive=bool(trial and "max_kmh" in trial))
    inertial = Inertial()
    for tick, row in enumerate(rows):
        m = row["sensor"]
        if trial:
            check(len(m["imu"])==6,"unexpected tilt channel")
            m=inertial.level(m)
            check(np.allclose(m["imu"][:2],row["tilt"],rtol=0,atol=1e-8),"non-causal tilt")
        raw, rate = motion(m)
        check(
            abs(row["wheel_scale"] - scale.value) < 1e-9
            and abs(row["speed"] - raw * scale.value) < 1e-8
            and abs(row["rate"] - rate) < 1e-9,
            "non-causal wheel correction",
        )
        if not trial:
            scale.observe(tick, raw, rate, row["ndt"])
        elif trial["calibrate"]:
            scale.validated(tick,raw,rate,row["ndt"],row["decisions"])
    return dict(windows=scale.windows, final=scale.value)


def concurrent_passed(report, trial, source, ticks):
    """One finite B1 replay. This check cannot set real_time_verified."""
    return bool(
        report and report.get("passed") is True
        and report.get("source_sha256") == source and report.get("case") == trial["name"]
        and report.get("ticks") == ticks and report.get("timed") == ticks - 10
        and report.get("late") == 0 and report.get("locked") is True
        and report.get("fault_to_command_ms") is not None
        and 0 <= report["fault_to_command_ms"] <= 320
    )


def fault_checks(q, start, onset, limits):
    check(len(q) > onset, "fault not reached")
    elapsed = None if start is None else (start-onset)*.02
    distance = float(np.linalg.norm(np.diff(q[onset:,1:4],axis=0), axis=1).sum())
    checks = dict(
        deadline=elapsed is not None and 0 <= elapsed <= limits["deadline_s"] and q[onset,5]>2.,
        latched=(start is not None and len(q)-start>50 and np.all(q[start:,7]==0)
                 and np.all(q[start:,8]>0) and np.max(abs(q[-51:,5]))<.05),
        stop_distance=distance<=limits["stop_distance_m"],
    )
    return dict(fault_speed_mps=float(q[onset,5]), request_s=elapsed, distance_m=distance,
                checks={k:bool(v) for k,v in checks.items()})


def probe_metrics(rows, q, trace, held_trace, trial, limits, stop):
    """Score the predeclared interval separately from any simulator shutdown tail."""
    probe = trial["probe"]
    start, end = probe["onset"], probe["end"]
    check(start < end < len(rows) and (stop is None or stop >= start), "invalid probe onset")
    span = slice(start, end + 1)
    triggered = stop is not None and stop <= end
    active = slice(start, stop + 1 if triggered else end + 1)
    measured = np.array([r["speed"] for r in rows])
    data = dict(
        **probe, stop_tick=stop if triggered else None, tail_ticks=len(rows) - end - 1,
        start_m=float(trace[start, 1]), end_m=float(trace[end, 1]),
        peak_kmh=float(q[end, 23] * 3.6), unloaded_s=float(q[end, 24]),
        track_peak_m=float(trace[span, 5].max()), held_min_m=float(held_trace[span].min()),
        speed_error_peak_mps=float(abs(measured[active] - q[active, 5]).max()),
        gnss_used=sum(r["decisions"]["fix"] for r in rows[span]),
        ndt_used=sum(r["decisions"]["scan"] for r in rows[span]),
        pose=pose_metrics(q[active], np.array([r["output"][:3] for r in rows[active]])),
    )
    if triggered or probe["kind"] == "dual":
        data["braking"] = fault_checks(q[:end+1], data["stop_tick"], start, limits)
        data["braking"]["stable"] = bool(np.max(abs(q[end-50:end+1, 5])) < .05)
    return data


def evaluate(out):
    from . import pix_course, pix_resilience as rs
    import re

    case_record = json.loads((out / "plan.json").read_text())
    trial = case_record["conditions"]
    validate_conditions(trial, archived=True)
    check(trial == json.loads((out/"conditions.json").read_text()),
          "changed sensor conditions")
    source = out.parent / pix_gnss.ARCHIVED
    check(
        digest(source / "plan.json") == case_record["source_plan"] == pix_gnss.PLAN_HASH
        and digest(source / "summary.json")
        == "b5e759b20fda012768e598ac2019479688e73db77e826f14ede2121b7d1eaa9c",
        "changed study",
    )
    plan = json.loads((source / "plan.json").read_text())
    case = next(c for c in plan["cases"] if c["key"] == "shadow_protected")
    check(
        case == case_record["case"] and case_record["limits"] == active_limits(plan, trial),
        "changed controller or limits",
    )
    path = (out / "runs.txt").read_text().strip()
    check(re.fullmatch(trial["variant"]+"-[a-z0-9_]{8}", path), "invalid run")
    run = out.parent / path
    assets = pix_world.assets()
    road = assets["road"].read_bytes()
    meta = json.loads((run / "inputs.json").read_text())
    ref_sha = case_record.get("active_reference", plan["profiles"][case["key"]])
    ref = pix_course.recorded_csv(out / "agent", case_record, ref_sha)
    check(
        ref == reference_data(source, plan, trial)
        and digest(out / "agent/map.pcd") == digest(assets["pointcloud"])
        and case_record["receiver"] == digest(out / "profiles.json")
        and case_record["beams"] == pix_world.PROFILE
        and case_record["track"] == pix_world.TRACK,
        "changed sensor input",
    )
    expected = {
        n: case_record["source"][v]
        for n, v in (
            ("driver.cpp", "pix_driver.cpp"),
            ("plant.py", "pix_plant.py"),
            ("native.py", "native.py"),
            ("pix_vehicle.py", "pix_vehicle.py"),
        )
    }
    old = next(
        r
        for r in json.loads((source / "summary.json").read_text())["results"]
        if r["key"] == case["key"]
    )
    old_inputs = json.loads((out.parent / old["run"] / "inputs.json").read_text())["inputs"]
    expected.update({k: old_inputs[k] for k in ("joint.gz", "Tire", "Vehicle")})
    if pix_course.historical(case_record):
        expected["reference"] = ref_sha
    else:
        expected["reference.csv"] = ref_sha
        expected["pix_reference.h"] = case_record["source"]["pix_reference.h"]
    if trial["variant"]=="nominal":
        model = pix.car.VARIANTS["nominal"]
        for k, text in (("Tire",pix.car.tire(model)),("Vehicle",pix.car.vehicle(model))):
            expected[k]=hashlib.sha256(text.encode()).hexdigest()
    spec = (run / "spec.h").read_text()
    check(
        "#define PIX_SENSOR_LOOP 1\n" in spec
        and spec.count("#define") == 1
        and "PIX_REPLAY" not in spec,
        "wrong controller binding",
    )
    expected["spec.h"] = digest(run / "spec.h")
    check(
        meta["inputs"] == expected
        and f"ROAD TM99_joint.rd5 {plan['joint_sha256']}"
        in (run / "errors.txt").read_text().splitlines(),
        "unexpected simulator or replay input",
    )
    q = pix_score.load(run, trial["variant"], ref_sha)
    rows = [json.loads(line) for line in (out / "feedback.jsonl").read_text().splitlines()]
    a, e, _ = pix_course.inputs()
    cfg = pix_gnss.scenario(
        a, json.loads((out / "profiles.json").read_text()), "downhill", trial["seed"], trial["fog"]
    )
    sensors = audit_measurements(rows, q, a, cfg, trial)
    if "mip_camera" in trial:
        from .pix_camera import audit_live, preview_live
        camera = audit_live(out, run, trial["mip_camera"], len(rows))
        sensors["mip_camera"] = camera | preview_live(out, camera)
    if case_record["wheel_calibration"] in ("verified_chords","raw"):
        sensors["wheel_calibration"] = audit_motion(rows, trial)
        execution = json.loads((out / "execution.json").read_text())
        check(execution["frames"] == len(rows), "incomplete B1 execution")
        sensors["execution"] = {
            k: execution[k] for k in ("host", "frames", "elapsed_s", "hz", "realtime")
        }
        raw = np.asarray([r["speed"] / r["wheel_scale"] for r in rows])
        measured = np.asarray([r["speed"] for r in rows])
        m = q[:, 5] > 2.0
        if m.any():
            sensors["wheel_calibration"].update(
                raw_mae_mps=float(np.mean(abs(q[m, 5] - raw[m]))),
                corrected_mae_mps=float(np.mean(abs(q[m, 5] - measured[m]))),
            )
    limits = case_record["limits"]
    result, trace = pix_score.evaluate(a, e, plan["alignment"]["gates_s_m"], pix_course.decode(ref), q,
                                       peak_limit=limits["peak_mps"])
    center, bounds = pix_score.read_surface(road, variable=True)
    geometry = out.parent / plan["geometry"]
    rs.check_geometry(geometry, plan)
    margin = pix_score.physical_margin(q, center, bounds, trace=True)
    conservative = rs.held_bounds(geometry, bounds)
    held_trace = pix_score.physical_margin(q, center, conservative, trace=True)
    held = float(held_trace.min())
    with np.load(geometry/"checks.npz") as data:
        validated = data["held_ok"]
        support = validated.all(axis=1)
    # Sensitivity only. Unsupported edges have no independent measured width.
    unknown = ~validated[np.arange(len(conservative)) // 4]
    inward = pix_score.physical_margin(q, center, conservative - .30 * unknown)
    supported = support[np.floor(pix_score.project(q[:,1:4],center)/4).astype(int)]
    trace[:, 4] = np.minimum(trace[:, 4], margin)
    rs.write_trace(run, trace)
    result.update(
        run=run.name,
        scope=case_record["scope"],
        sensors=sensors,
        physical_margin_m=float(margin.min()),
        min_margin_m=float(trace[:, 4].min()),
        min_margin_at_m=float(trace[trace[:, 4].argmin(), 1]),
        held_margin_m=held,
        held_margin_at_m=float(trace[held_trace.argmin(), 1]),
        unknown_edge_30cm_sensitivity_m=inward,
        unsupported_center_samples=int((~supported).sum()),
        unsupported_sections=int((~support).sum()),
        independent_boundary_verified=False,
        trace_sha256=rs.sha(q.tobytes()),
        feedback_sha256=digest(out / "feedback.jsonl"),
        plant_sha256=digest(run / "plant.txt"),
        plan_sha256=digest(out / "plan.json"),
        returns_sha256=digest(out / "returns.bin"),
        baseline_full_s=old["full_s"],
    )
    checks = result["checks"]
    checks.update(
        continuous=sensors["stop_tick"] is None,
        live_ndt=all(sensors[k]["ndt"] > 0 and sensors[k]["max_scan_age_s"] < limits["deadline_s"]
                     for k in ("8.23km","propagated")),
        p95_regression=result["lateral_p95_m"] <= old["lateral_p95_m"] + limits["p95_regression_m"],
        buffer=result["min_margin_m"] >= limits["candidate_clearance_m"],
        held_margin=held >= limits["held_min_m"],
        time=bool(
            result["finished"]
            and result["full_s"] < plan["goal_s"]
            and result["gate_interval_s"] is not None
            and result["gate_interval_s"] < plan["goal_s"]
            and result["full_s"] <= old["full_s"] * (1 + limits["max_time_increase"])
        ),
    )
    for k in ("lateral_p95_m", "lateral_max_m", "brake_limit_fraction", "steering_limit_fraction"):
        checks[k] = bool(result[k] <= limits[k])
    for k in ("pose_p95_m", "pose_peak_m", "pose_yaw_p95_deg"):
        checks[k] = bool(sensors[k] <= limits[k])
    result["base_checks"] = checks.copy()
    if "gnss_cut" in trial:
        checks["outage"] = (sensors["gnss_received"] == int(trial["gnss_cut"] > 0)
                             and sensors["gnss_used"] == 0
                             and sensors["gnss_after_seed"] == 0)
    result["profile"] = trial.get("speed_profile", case["key"])
    result["real_time_verified"] = False
    result["vehicle_validated"] = False
    result["above_15_s"] = float(np.count_nonzero(q[:, 5] > 15.) * .02)
    result["max_kmh"] = trial.get("max_kmh", 54)
    result["peak_kmh"] = result["peak_speed_mps"] * 3.6
    result["speed_peak_source"] = case_record.get("speed_peak_source", "horizontal longitudinal")
    result["longitudinal_above_limit_s"] = float(
        np.count_nonzero(abs(q[:, 5]) > trial["strict_peak_mps"]) * .02
    )
    result["min_wheel_load_n"] = float(q[:, 19:23].min())
    result["challenge_scope"] = "Internal course projection, no official start or penalties"
    checks.update(
        strict_speed=result["peak_speed_mps"]<=trial["strict_peak_mps"],
        track_peak=result["lateral_max_m"]<=trial["track_peak_m"],
        along_peak=sensors["along_peak_m"]<=trial["along_peak_m"],
        capture_deadline=sensors["max_capture_age_s"] < limits["deadline_s"],
        calibrated=not trial["calibrate"] or sensors["wheel_calibration"]["windows"]>0,
    )
    if trial["loss"] is not None:
        result["fault"] = fault_checks(q,sensors["stop_tick"],trial["loss"],limits)
        receipt = json.loads((out / "execution.json").read_text())
        concurrent = receipt.get("concurrent")
        result["concurrent_replay"] = concurrent
        result["checks"] = checks = {
            **{k:checks[k] for k in ("progress","buffer","held_margin","contact","strict_speed","track_peak")},
            **result["fault"]["checks"],
        }
        if "tm99_timing.py" in case_record["source"]:
            checks["concurrent_replay"] = concurrent_passed(
                concurrent, trial, case_record["source"]["tm99_timing.py"], len(q)
            )
    result["passed"] = all(checks.values())
    result["driving_passed"] = all(ok for key, ok in checks.items() if key != "time")
    if "probe" in trial:
        check(not result["finished"], "probe cannot certify a full run")
        result["probe"] = probe_metrics(rows, q, trace, held_trace, trial, limits, sensors["stop_tick"])
    save(out / "summary.json", result)
    viewer = pix_scene.sensor_view(geometry, out, plan, rows, q, trace, result)
    return dict(
        viewer=str(viewer),
        summary=str(out / "summary.json"),
        passed=result["passed"],
        driving_passed=result["driving_passed"],
        max_kmh=result["max_kmh"], peak_kmh=result["peak_kmh"],
        failed=[k for k, v in checks.items() if not v],
        **({"probe": result["probe"]} if "probe" in result else {}),
        sensors=sensors,
    )


def scan_schedule(rows, *, max_age=8):
    """One matcher with a single pending scan. Prefer the newest waiting input."""
    import math

    events, stale, superseded = {}, 0, 0
    active = pending = None
    for tick, row in enumerate(rows):
        if active and active[0] <= tick:
            _, stamp = active
            if tick - stamp > max_age:
                stale += 1
            elif rows[stamp]["ndt"] is not None:
                events[tick] = stamp
            active = None
        if row["match_ms"] is not None and not row.get("blocked_start"):
            if pending is not None:
                superseded += 1
            pending = tick
        if pending is not None and active is None:
            duration = rows[pending]["compute_ms"]
            check(math.isfinite(duration) and duration >= 0, "invalid compute time")
            active = (tick + max(1, math.ceil(duration / 20)), pending)
            pending = None
    return events, stale, superseded


def delayed_feedback(out, rows, truth, *, stall=None):
    """Counterfactual downstream replay. The recorded motion and registrations stay fixed."""
    from . import pix_stream

    events, stale, superseded = scan_schedule(rows)
    if stall is not None:
        events = {tick: stamp for tick, stamp in events.items() if tick < stall}
    estimates, captures, costs = [], [], []
    history, last = [], -1
    with tempfile.TemporaryDirectory(dir=out) as tmp:
        base = Path(tmp)
        shutil.copyfile(out / "agent/feedback.h", base / "feedback.h")
        record = json.loads((out / "plan.json").read_text())
        ref_sha = record.get("active_reference")
        if ref_sha is None:
            plan = pix_course.checked(out.parent / pix_gnss.ARCHIVED / "plan.json", pix_gnss.PLAN_HASH)
            ref_sha = json.loads(plan)["profiles"][record["case"]["key"]]
        (base / "reference.csv").write_bytes(pix_course.recorded_csv(out / "agent", record, ref_sha))
        pix_world.build(base, "pix_feedback")
        drive = pix_stream.Feedback(base)
        inertial, scale = pix_stream.Inertial(), pix_stream.RollingScale()
        try:
            for tick, row in enumerate(rows):
                begin = time.monotonic_ns()
                m = inertial.level(row["sensor"])
                raw, rate = pix_stream.motion(m)
                fix = m["fix"] if stall is None or tick < stall else None
                stamp = events.get(tick)
                observed = rows[stamp] if stamp is not None else {}
                result = drive.update(tick, raw * scale.value, rate, fix, observed.get("ndt"),
                                      observed.get("refined"), scan_stamp=stamp)
                decision = drive.decisions
                history.append((raw, rate, decision))
                if decision["scan"]:
                    captures.append(tick - stamp)
                if drive.calibrate and stamp is not None:
                    # Only advance calibration on receipt of a scan. Replay
                    # historical motion once and invalidate any skipped arc.
                    for i in range(last + 1, stamp + 1):
                        speed, gyro, flags = history[i]
                        accepted = i == stamp and decision["scan"]
                        scale.validated(i, speed, gyro, observed["ndt"] if accepted else None,
                                        dict(flags, scan=accepted))
                    last = stamp
                estimates.append(result)
                costs.append((time.monotonic_ns() - begin) / 1e6)
        finally:
            drive.close()
    outputs = np.asarray(estimates)
    active = np.flatnonzero((outputs[:, 3] > 0) & (outputs[:, 4] == 0))
    requests = np.flatnonzero(outputs[:, 4])
    stop = int(requests[0]) if requests.size else None
    if stop is not None:
        check(np.all(outputs[stop:, 4]) and not np.any(outputs[stop:, 6]), "delayed unsafe recovery")
    return dict(
        scope="Fixed registered scans, measured B1 compute time, one worker, local controller replay only",
        accepted=len(captures), superseded=superseded, stale=stale,
        max_age_ms=max(captures, default=0)*20, windows=scale.windows, stop_tick=stop,
        fault_tick=stall, request_s=(stop-stall)*.02 if stall is not None and stop is not None and stop >= stall else None,
        premature=stall is not None and stop is not None and stop < stall,
        local_controller_ms=dict(zip(("p50","p95","p99","max"), np.percentile(costs,[50,95,99,100]).tolist())),
        active_pose=pose_metrics(truth[active],outputs[active,:3]) if active.size else None,
    )
