"""Isolated Plan 5 adapter. Also runs standalone via SSH stdin, without an install."""
import csv
import fcntl
import io
import math
import hashlib
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import time

BASE = Path("/srv/zjs-dev/runtime/autoracer-20261216")
SESSIONS = BASE.parent / "carmaker-recovery-20261113"
ROOT = BASE / "managed"
BUNDLE = "eedfb3ffcd10eb731caf591ec61c58720e30c6687db00cd484712497e694e6a5"
RELEASE = BASE / ("release-" + BUNDLE[:16])
TEST = "AutoracerRace_TM99_Downhill_Full_Hooke2Pandar40_V1"
MAP = "tm99_uphill_official_axes_corrected_propagated_20260716"
COURSE = "tm99_downhill_full_0000_10650_race_competition_v56_v12geometry_two_heading_repairs"
ROAD = RELEASE / "product/courses" / COURSE / "road_extents.csv"
ROAD_SHA = "3a0689fc0e2b8d28ca1ab1fc0dc8590106008964a38821e4e5145cf5741018e2"
ASSETS_SHA = "bed4d85fa24ba38d1dddb213628d3dfb8197b71548a45cce906c8702e3654606"
# Historical fingerprints are accepted only when reading matching archived attempts.
REPORT_ASSETS = {
    BUNDLE: ASSETS_SHA,
    "4f2ec35fceb483ce25d96539c6a4fd65460eaf5ab9ce0f23f7c631f66e026e9d": ASSETS_SHA,
    "b450b1ad5fd98106ec3c0351792a358b88602518bfaafa6d98df2916da51207c":
        "bed4d85fa24ba38d1dddb213628d3dfb8197b71548a45cce906c8702e3654606",
    "5b4fb0f59f156dab4226f5052b2e82e1510e5fa2c69a33faad76d0f00448f2c8":
        "73032440b05ab42d1d770f722ce1b92e6420a5d310406a89c0a91bf2824693cf",
    "757b1078eec61848c8f8ea29ab614fee060495dde57f6e3e00fa5440a6102055":
        "4c3964cc75c322559c8a4df441ef86c1251c013dad13cb7767313063e9155109",
    "8cbee6388d5ad199b6108d23141f3b483acfee194766a5905fc34c97c7d183d9":
        "4c3964cc75c322559c8a4df441ef86c1251c013dad13cb7767313063e9155109",
    "40d7f0535cf9128d32285edb0100d8b178cac2f894c091aa0b310e770b8d7b96":
        "4c3964cc75c322559c8a4df441ef86c1251c013dad13cb7767313063e9155109",
    "f25ca2d0650350da96e06f7389df4cc68642ceb873011f4f8eab2a65735d563f":
        "63359dc38a11605f99fede96d88e81ea2ec3ad4c5bf84f04b6e204f7a605fc22",
    "3c96739be158147af6eb76651364d75432d2a5e390e93d6782ef47c53930f989":
        "7c4a9162927da8ebedd3c56141357419bc318839c74a9496733de7246cf5dd69",
    "62056f973d4ca3134a848ea7502612fb3326a3b0ce0484b5e93e95a4aa627415":
        "83915af9653bd4864d9014a23eef98bde80c5bbf18250a20af91f2e2ad44238e",
}
# (planning limit in m/s, forward acceleration ceiling in m/s²)
PROFILES = {"course": (100.0, 4.0), "cap15": (15.0, 4.0), "cap10": (10.0, 4.0),
            "gentle10": (10.0, 1.5), "gentle9_4": (9.4, 1.5)}
LIMITS = {key: values[0] for key, values in PROFILES.items()}
CHOICES = dict(vehicle=("hooke2-pandar40",), route=("tm99-downhill",),
               localization=("fusion", "ndt-only"), profile=tuple(LIMITS), scope=("smoke", "full"))
ACTIVE = ("starting", "running", "stopping", "collecting")
SESSION = re.compile(r"session-\d{8}T\d{12}Z")
TICKET = re.compile(r"[a-f0-9]{32}")
PROGRESS = re.compile(rb"Vehicle progress: sim_time=([0-9.]+) road_s=[^ ]+ lateral_t=[^ ]+ distance=([0-9.]+) speed=([0-9.-]+) on_road=[01] roadeval_ok=[01]")


def valid(config):
    return (isinstance(config, dict) and config.keys() == CHOICES.keys()
            and all(config[k] in opts for k, opts in CHOICES.items()))


def command(config):
    if not valid(config):
        raise ValueError("unsupported simulation")
    cmd = [str(RELEASE / "host/tm99-envelope"), config["localization"]]
    if config["scope"] == "smoke":
        cmd.extend(["--smoke", "60"])
    # Do not inherit project, map, sensor, ROS or launch overrides from a login shell.
    env = {k: os.environ[k] for k in ("HOME", "USER", "LANG", "PATH") if k in os.environ}
    limit, accel = PROFILES[config["profile"]]
    env["PILOT_GUI_RACE_MAX_SPEED_MPS"] = str(limit)
    env["PILOT_GUI_RACE_MAX_ACCEL_MPS2"] = str(accel)
    return cmd, env


RUNTIME = (
    "product/build", "product/install", "product/courses", "product/maps", "product/vendor_ws",
    "product/industry_v110_merged_build", "product/industry_v110_merged_install",
    "project/Data", "project/Movie", "project/MovieNX", "project/docs", "project/src/CarMaker.linux64",
)


def verified(folder=None, identity=None, *, runtime=False):
    """The release may contain external SDKs and maps, never extra product implementations."""
    folder = RELEASE if folder is None else folder
    identity = BUNDLE if identity is None else identity
    try:
        ledger = folder / "source.sha256"
        if folder.resolve() != folder or ledger.is_symlink():
            return False
        manifest = ledger.read_bytes()
        if hashlib.sha256(manifest).hexdigest() != identity:
            return False
        if runtime:
            for item in RUNTIME:
                path = folder / item
                if path.resolve() != path or not (path.is_file() if item.endswith("linux64") else path.is_dir()):
                    return False
            live = folder / "product/build/autoracer_safety/autoracer_safety/race_runtime_manager.py"
            source = folder / "product/src/core/autoracer_safety/autoracer_safety/race_runtime_manager.py"
            road = folder / "product/courses" / COURSE / "road_extents.csv"
            hooke = "autoracer_hooke2_bringup"
            launch = folder / "product/install" / hooke / "share" / hooke / "launch/race.launch.py"
            egg = folder / "product/install/autoracer_safety/lib/python3.10/site-packages/autoracer-safety.egg-link"
            if (live.resolve(strict=True) != source or not os.access(folder / "project/src/CarMaker.linux64", os.X_OK)
                    or launch.resolve(strict=True) != folder / "product/src/platform/hooke2" / hooke / "launch/race.launch.py"
                    or egg.resolve() != egg or not egg.read_bytes().startswith(
                        b"/opt/ipg/carmaker/linux64-15.1/autoracer_hooke/build/autoracer_safety\n")
                    or not (folder / "product/maps" / MAP).is_dir() or road.resolve() != road
                    or hashlib.sha256(road.read_bytes()).hexdigest() != ROAD_SHA):
                return False
        expected = set()
        for row in manifest.decode().splitlines():
            sha, name = row.split("  ", 1)
            path = folder / name
            if not path.is_relative_to(folder) or path.resolve() != path or not path.is_file() or hashlib.sha256(path.read_bytes()).hexdigest() != sha:
                return False
            expected.add(path)
        # The SDK contributes directories such as Data/Config and Movie.
        # Entrypoints and the distinct lowercase config/ tree belong to the overlay.
        for path in (folder / "project").iterdir():
            if path.is_symlink() or (not path.is_dir() and path not in expected):
                return False
        for part in ("host", "autoracer", "product/src", "product/scripts", "product/dependencies",
                     "project/tools", "project/config"):
            for path in (folder / part).rglob("*"):
                if path.is_symlink() or (not path.is_dir() and path not in expected):
                    return False
        for name in ("host/tm99", "host/tm99-envelope", "host/report", "host/session.py",
                     "host/inside", "host/cache-start", "project/run_carmaker.sh"):
            if not os.access(folder / name, os.X_OK):
                return False
        return True
    except (OSError, RuntimeError, ValueError):
        return False


def route():
    raw = ROAD.read_bytes()
    if hashlib.sha256(raw).hexdigest() != ROAD_SHA:
        return {"error": "baseline"}
    rows = list(csv.DictReader(io.StringIO(raw.decode())))
    # Downsample and translate to the start. Never send map files or absolute coordinates.
    x0, y0 = float(rows[0]["x"]), float(rows[0]["y"])
    indices = range(0, len(rows) - 1, math.ceil(len(rows) / 900))
    points = [[round(float(r["s"]), 2), round(float(r["x"]) - x0, 2),
               round(float(r["y"]) - y0, 2)] for r in [*(rows[i] for i in indices), rows[-1]]]
    return {"points": points, "road": ROAD_SHA}


def witness(path):
    """Keep only clock values from the first stale input event."""
    pattern = re.compile(rb"stale-input witness: reason=(LOCALIZATION_STALE|NDT_POSE_STALE|VELOCITY_STALE|STEERING_STALE|GEAR_STALE|CONTROL_MODE_STALE|TRAJECTORY_STALE|RAW_CONTROL_STALE|FINAL_CONTROL_STALE) (\{.*\})")
    keys = ("now_sec", "receipt_sec", "source_stamp_sec", "receipt_age_sec", "source_age_sec",
            "source_timeout_sec", "receipt_timeout_sec", "timer_overrun_count")
    with path.open("rb") as log:
        for line in log:
            match = pattern.search(line)
            if not match:
                continue
            data = json.loads(match[2])
            selected = {key: data[key] for key in keys}
            if not all(type(v) in (int, float) and math.isfinite(v) and v >= 0
                       for v in selected.values()):
                return None
            # This is an offline reconstruction from logged seconds, not a new threshold.
            now = round(data["now_sec"] * 1e9)
            for label, stamp in (("source", "source_stamp_sec"), ("receipt", "receipt_sec")):
                if abs(data["now_sec"] - data[stamp] - data[label + "_age_sec"]) > 1e-9:
                    return None
                selected[label + "_excess_ns"] = (now - round(data[stamp] * 1e9)
                                                 - round(data[label + "_timeout_sec"] * 1e9))
            selected["reason"] = match[1].decode()
            if selected["reason"] not in ("LOCALIZATION_STALE", "NDT_POSE_STALE"):
                for field in ("last_timer_gap_wall_sec", "last_timer_duration_wall_sec", "max_timer_duration_wall_sec"):
                    v = data.get(field)
                    if type(v) in (float, int) and math.isfinite(v) and v >= 0:
                        selected[field] = v
            return selected
    return None


def telemetry(job):
    """Optional monitor values. Never substitute live metrics for the final report."""
    if not job.get("confirmed") or not SESSION.fullmatch(job.get("session", "")):
        return
    root = SESSIONS / job["session"] / "results"
    reports = list(root.glob("????????_??????/race_runtime_report.json"))
    if len(reports) != 1:
        return
    try:
        report = json.loads(reports[0].read_bytes())
        values = {k: report[k] for k in ("progress_s_m", "max_speed_mps", "configured_speed_limit_mps")}
        if all(type(v) in (int, float) and math.isfinite(v) for v in values.values()):
            job["telemetry"] = values
        if job.get("runtime") == "FAIL":
            job["event"] = witness(reports[0].parent / "autoracer_launch.log")
    except (ValueError, KeyError, OSError):
        pass


def save(path, data):
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(data, allow_nan=False))
    tmp.replace(path)


def matches(text, config):
    fields = dict(line.split("=", 1) for line in text.splitlines() if "=" in line)
    variant = "_ndt_control" if config["localization"] == "ndt-only" else ""
    prefix = "/opt/ipg/carmaker/linux64-15.1/"
    return all(fields.get(k) == v for k, v in {
        "testrun": TEST, "race_max_speed_mps": str(LIMITS[config["profile"]]),
        "race_max_accel_mps2": str(PROFILES[config["profile"]][1]),
        "map": prefix + "autoracer_hooke/maps/" + MAP,
        "course": prefix + "autoracer_hooke/courses/" + COURSE,
        "localization_modifier_param": prefix + "SimProject_TianmenRace/config/tm99_pose_covariance_modifier_official_ekf_v110" + variant + ".param.yaml",
    }.items())


def observe(job, folder):
    if "session" not in job:
        text = (folder / "launch.log").read_text(errors="replace")
        for line in text.splitlines():
            if line.startswith("session=" + str(SESSIONS) + "/"):
                name = line.split("/")[-1]
                if SESSION.fullmatch(name):
                    job["session"] = name
    if "session" not in job:
        return
    root = SESSIONS / job["session"]
    runs = [p for p in (root / "results").glob("*") if re.fullmatch(r"\d{8}_\d{6}", p.name)]
    if len(runs) != 1:
        return
    run = runs[0]
    log = run / "launcher.log"
    if log.is_file() and not job.get("confirmed"):
        with log.open("rb") as f:
            header = f.read(65536).decode(errors="replace")
        if matches(header, job["config"]):
            job["confirmed"] = True
    job["nodes_ready"] = (run / "nodes_ready.txt").is_file()
    logs = list((root / "SimOutput").glob("*/Log/*.log"))
    if len(logs) == 1:
        with logs[0].open("rb") as f:
            f.seek(max(0, os.fstat(f.fileno()).st_size - 131072))
            chunk = f.read()
            if not job.get("sim_started"):
                start = re.search(rb"^SIM_START[^\n]*" + TEST.encode(), chunk, re.M)
                if not start:
                    return run
                job["sim_started"] = True
                chunk = chunk[start.end():]
            elif b"SIM_START" in chunk:
                chunk = chunk.rsplit(b"SIM_START", 1)[1]
            samples = PROGRESS.findall(chunk)
        if samples:
            job["latest"] = list(map(float, samples[-1]))
    return run


def collect(job, folder):
    run = observe(job, folder)
    if not run or not job.get("confirmed"):
        return "unconfirmed"
    report = json.loads((run / "race_runtime_report.json").read_bytes())
    if report.get("configured_speed_limit_mps") != LIMITS[job["config"]["profile"]]:
        return "unconfirmed"
    job["limit_mps"] = report["configured_speed_limit_mps"]
    result = subprocess.run([str(RELEASE / "host/report"), job["session"]], stdout=subprocess.PIPE,
                            timeout=60, check=True)
    data = json.loads(result.stdout)
    expected = "fusion" if job["config"]["localization"] == "fusion" else "ndt-control"
    if (data["session"] != job["session"] or data["variant"] != expected
            or data["fixed_assets_sha256"] != ASSETS_SHA or data["road_extents_sha256"] != ROAD_SHA):
        return "unconfirmed"
    save(folder / "snapshot.json", data)
    job.update(snapshot=True, contract=data["contract"], runtime=data["runtime"],
               progress_m=data["progress_m"], failed_checks=data["failed_checks"])
    if job["config"]["scope"] == "smoke":
        complete = (job["exit"] == 0 and data["samples"] and data["samples"][-1][0] >= 60
                    and not data["faults"] and data["runtime"] != "FAIL")
        return "sampled" if complete else "failed"
    if data["contract"] == "FAIL":
        return "rejected"
    return "passed" if data["contract"] == "PASS" and job["exit"] == 0 else "failed"


def terminate(child):
    # Only the session created here. Keep the leader unreaped until the group is signalled.
    os.killpg(child.pid, signal.SIGTERM)
    try:
        child.wait(timeout=12)
    except subprocess.TimeoutExpired:
        os.killpg(child.pid, signal.SIGKILL)
        child.wait()


def supervise(job, folder):
    path = folder / "state.json"
    job["status"] = "failed"
    try:
        cmd, env = command(job["config"])
        deadline = time.monotonic() + 2100
        with (folder / "launch.log").open("wb") as log:
            child = subprocess.Popen(cmd, env=env, start_new_session=True, stdout=log,
                                     stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL)
            try:
                while child.poll() is None:
                    stop = (folder / "cancel").exists()
                    if stop or time.monotonic() >= deadline:
                        job.update(status="stopping")
                        save(path, job)
                        terminate(child)
                        job.update(status="cancelled" if stop else "timeout", exit=child.returncode)
                        return
                    observe(job, folder)
                    job.update(status="running")
                    save(path, job)
                    time.sleep(1)
            finally:
                if child.poll() is None:
                    terminate(child)
        job.update(status="collecting", exit=child.returncode)
        save(path, job)
        job["status"] = collect(job, folder)
    except Exception:
        job["status"] = "failed"
    finally:
        job["finished"] = int(time.time())
        save(path, job)


def lock(handle):
    try:
        fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
        return True
    except BlockingIOError:
        return False


def dispatch(op, ticket="", config=None):
    if os.uname().nodename != "b1-4090" or os.getuid() != 1019:
        return {"error": "baseline"}
    if op in ("start", "route") and not verified(runtime=True):
        return {"error": "baseline"}
    if op == "route":
        return route()
    os.umask(0o077)
    ROOT.mkdir(exist_ok=True)
    if op != "status" and not TICKET.fullmatch(ticket):
        return {"error": "ticket"}
    with (ROOT / "mutex").open("a") as mutex, (ROOT / "worker").open("a") as guard:
        fcntl.flock(mutex, fcntl.LOCK_EX)
        current = ROOT / "current.json"
        last = json.loads(current.read_bytes()) if current.exists() else ""
        idle = lock(guard)
        if op == "status" and not last:
            return {"status": "idle"}
        folder = ROOT / (last if op == "status" else ticket)
        state = folder / "state.json"
        if op == "start" and not folder.exists():
            if hashlib.sha256(ROAD.read_bytes()).hexdigest() != ROAD_SHA:
                return {"error": "baseline"}
            if not valid(config):
                return {"error": "config"}
            with (BASE / "experiment.lock").open("a") as external:
                if not idle or not lock(external):
                    return {"error": "busy"}
            folder.mkdir()
            job = dict(ticket=ticket, config=config, status="starting", started=int(time.time()),
                       launcher=BUNDLE)
            save(state, job)
            save(current, ticket)
            if not os.fork():
                try:
                    mutex.close()
                    os.setsid()
                    with open(os.devnull, "r+b") as dev:
                        for fd in range(3):
                            os.dup2(dev.fileno(), fd)
                    supervise(job, folder)
                finally:
                    os._exit(0)
            return job
        if not state.exists():
            return {"error": "ticket"}
        job = json.loads(state.read_bytes())
        if job["status"] in ACTIVE and (idle or folder.name != last):
            job.update(status="interrupted")
        if op == "stop":
            if ticket != last or job["status"] not in ("running", "starting", "stopping"):
                return {"error": "stale"}
            (folder / "cancel").touch()
            job.update(status="stopping")
        elif op == "start" and (config != job["config"] or job.get("launcher") != BUNDLE):
            return {"error": "stale"}
        if op in ("status", "fetch", "start"):
            telemetry(job)
        if job.get("snapshot"):
            job["report"] = json.loads((folder / "snapshot.json").read_bytes())
        return job
