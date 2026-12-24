"""Inside one B1 sensor experiment. The two sandboxes share no state files."""

import hashlib
import json
import os
from pathlib import Path
import shutil
import sys
import time
import zipfile

ROS = Path("/srv/zjs-dev/apps/ros/releases/humble-20261113")
SUPPORT = Path("/srv/zjs-dev/runtime/autoracer-20261216")
VENDOR = SUPPORT / "release-b450b1ad5fd98106/product"
LIBS = {
    "libautoware_ekf_localizer.so": "856100cd3b5727db77054a1cfc5af4ebe5d314e2a073f78b0d257aece8e0b547",
    "libautoware_pose_covariance_modifier.so": "de7eb0d230a489dae5c9c5217a40c71eaae917c57c8b13c6e91b668cd5e8f8d1",
    "libautoware_kalman_filter.so": "01f38bc375fab11499e945a22b7b19bc17c02132534b3bae7e43d08d3c94355e",
    "libautoware_ndt_scan_matcher.so": "261dbee4d4e2757c4b6e508a1d0c50daffb9bd17836d64010218187fc698f514",
    "libmultigrid_ndt_omp.so": "3fa086d9ae55f34e435d0cdc0a27f7f87cb47d73d4af3f0ec9008199943e31f0",
}
VENDOR_PACKAGES = (
    "autoware_ndt_scan_matcher",
    "autoware_internal_debug_msgs",
    "autoware_internal_localization_msgs",
    "autoware_interpolation",
    "autoware_localization_util",
    "autoware_map_msgs",
    "autoware_utils_diagnostics",
    "autoware_utils_geometry",
    "autoware_utils_logging",
    "fixposition_driver_msgs",
)
RESULTS = (
    "feedback.jsonl",
    "returns.bin",
    "ros.log",
    "states.txt",
    "plant.txt",
    "errors.txt",
    "execution.json",
)


def outputs(trial):
    if "mip_camera" not in trial:
        return RESULTS
    from .pix import MIP_MESH_KINDS
    atlas = ("camera.atlas.json",) if trial["mip_camera"]["name"] in MIP_MESH_KINDS else ()
    return RESULTS + ("camera.mjpg", "camera.jsonl") + atlas


def dependencies(root):
    """Materialize only x86 third-party binaries and interface data, no old product scripts."""
    lib = root / "lib"
    lib.mkdir(parents=True)
    for prefix in [
        VENDOR / "industry_v110_merged_install",
        *(VENDOR / "vendor_ws/install" / p for p in VENDOR_PACKAGES),
    ]:
        for f in (prefix / "lib").glob("*.so*"):
            if f.is_file():
                shutil.copyfile(f, lib / f.name)
        for name in (
            "autoware_ndt_scan_matcher",
            "autoware_ekf_localizer",
            "autoware_pose_covariance_modifier",
        ):
            node = prefix / "lib" / name / (name + "_node")
            if node.is_file():
                (lib / name).mkdir()
                shutil.copy(node, lib / name / node.name)
                for key in ("packages", "rclcpp_components"):
                    path = Path("share/ament_index/resource_index") / key / name
                    (root / path).parent.mkdir(parents=True, exist_ok=True)
                    shutil.copyfile(prefix / path, root / path)
    for name, expected in LIBS.items():
        if hashlib.sha256((lib / name).read_bytes()).hexdigest() != expected:
            raise RuntimeError("B1 Autoware binary mismatch: " + name)
    messages = "fixposition_driver_msgs"
    shutil.copytree(
        VENDOR / "vendor_ws/install" / messages / "local/lib/python3.10/dist-packages" / messages,
        root / "python" / messages,
        ignore=shutil.ignore_patterns("*.c", "__pycache__"),
    )


def isolated(base):
    # Match verify_isolation.sh restrictions. In particular, hide the plant,
    # the scene, ground truth journal and the entire server project tree.
    cmd = [
        "/usr/bin/env",
        "-i",
        "PATH=/usr/bin:/bin",
        "HOME=/tmp",
        "LANG=C.UTF-8",
        "USER=autoracer",
        "OPENBLAS_NUM_THREADS=1",
        "OMP_NUM_THREADS=2",
        "OMP_WAIT_POLICY=PASSIVE",
        "ROS_DOMAIN_ID=101",
        "ROS_LOCALHOST_ONLY=1",
        "PYTHONNOUSERSITE=1",
        "RMW_IMPLEMENTATION=rmw_fastrtps_cpp",
        "AMENT_PREFIX_PATH=/opt/deps:/opt/ros/humble",
        "PYTHONPATH=/opt/wheel:/opt/deps/python:/opt/ros/humble/lib/python3.10/site-packages:/opt/ros/humble/local/lib/python3.10/dist-packages:/opt/cli:/opt/pylibs",
        "LD_LIBRARY_PATH=/opt/deps/lib:/opt/ros/humble/lib:/opt/numeric:/opt/extra:/opt/bridge",
        "/usr/bin/bwrap",
        "--unshare-all",
        "--die-with-parent",
        "--ro-bind",
        "/",
        "/",
        "--dev",
        "/dev",
        "--proc",
        "/proc",
    ]
    for directory in ("/home", "/mnt", "/tmp", "/run", "/srv", "/media", "/opt", "/var/tmp"):
        cmd.extend(["--tmpfs", directory])
    binds = [
        (base / "code", "/opt/autoracer"),
        (base / "deps", "/opt/deps"),
        (base / "wheel", "/opt/wheel"),
        (ROS / "tree/opt/ros", "/opt/ros"),
        (ROS / "numeric-libs", "/opt/numeric"),
        (ROS / "cli/tree/usr/lib/python3/dist-packages", "/opt/cli"),
        (ROS / "dependencies/tree/usr/lib/python3/dist-packages", "/opt/pylibs"),
        (SUPPORT / "tools/usr/lib/x86_64-linux-gnu", "/opt/extra"),
        (Path("/opt/ipg/migration/bridge-libs"), "/opt/bridge"),
    ]
    for name in ("map.pcd", "reference.csv", "pix_feedback.so"):
        binds.append((base / "agent" / name, "/tmp/replay/" + name))
    for src, dest in binds:
        cmd.extend(["--ro-bind", str(src), dest])
    cmd.extend(
        [
            "--tmpfs",
            "/opt/autoracer/dist",
            "--chdir",
            "/opt/autoracer",
            "--",
            "python3",
            "-B",
            "-u",
            "-m",
            "tests.tm99_nodes",
            "stream",
            "--tm99",
        ]
    )
    return cmd


def run_concurrent(base):
    """Replay the short loss case in separate processes. Preserve the closed loop on failure."""
    import subprocess

    script = base / "code/tests/tm99_timing.py"
    before = hashlib.sha256(script.read_bytes()).hexdigest()
    program = (
        "import sys; from tests import tm99_timing; "
        "tm99_timing.trial(open(tm99_timing.__file__).read())"
    )
    try:
        run = subprocess.run(
            [sys.executable, "-B", "-u", "-c", program],
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=300,
        )
        print(run.stdout[-2500:], flush=True)
        rows = [json.loads(line) for line in run.stdout.splitlines() if line.startswith('{"session":')]
        if (len(rows) != 1 or rows[0]["source_sha256"] != before or rows[0]["session"] != base.name
                or rows[0]["case"] not in ("stop", "pace-stop", "pace-brake")):
            return dict(passed=False, reason="missing or inconsistent concurrent receipt")
        return dict(rows[0], passed=run.returncode == 0)
    except (subprocess.TimeoutExpired, OSError, ValueError, KeyError) as exc:
        return dict(passed=False, reason=type(exc).__name__)


def execute(base):
    import numpy as np
    from . import pix_live, pix_world, pix_gnss, transport
    from .pix_cloud import digest, save

    started = time.monotonic()
    dependencies(base / "deps")
    pix_world.build(base / "agent", "pix_feedback")
    axis = np.load(base / "axis.npy", allow_pickle=False)
    trial = json.loads((base / "conditions.json").read_text())
    pix_live.validate_conditions(trial)
    flags = "".join(line for line in (base / "agent/feedback.h").read_text().splitlines(True)
                    if line.startswith(("#define PIX_DIRECT_NDT", "#define PIX_LIDAR_ONLY",
                                        "#define PIX_REFINED_ANCHOR", "#define PIX_MANUAL_SEED")))
    if flags != pix_live.localization_flags(trial):
        raise ValueError("wrong localization mode")
    if f"#define PIX_SPEED_LIMIT_MPS {trial['strict_peak_mps']!r}\n" not in (
        base / "agent/feedback.h"
    ).read_text().splitlines(keepends=True):
        raise ValueError("wrong compiled vehicle speed limit")
    cfg = pix_gnss.scenario(
        axis, json.loads((base / "profiles.json").read_text()), "downhill", trial["seed"], trial["fog"]
    )
    world = pix_world.World(base, base / "scene.glb", axis, cfg, rolling=trial["rolling"],
                            fog=trial["fog"], loss=trial["loss"], gnss_cut=trial.get("gnss_cut"))
    compiled = pix_live.compiled_inputs(base)
    payload = (base / "plant.bundle").read_bytes()
    cmd = [
        sys.executable,
        "-I",
        "-B",
        "-u",
        "-c",
        transport.BOOT,
        hashlib.sha256(payload).hexdigest(),
        "pix",
    ]
    try:
        from contextlib import nullcontext
        camera = nullcontext()
        if "mip_camera" in trial:
            from .pix_camera import live
            camera = live(base, trial["mip_camera"])
        probe = trial.get("probe")
        with camera as capture, pix_live.vehicle(base, world, cmd=isolated(base), probe=probe) as step:
            ready = time.monotonic()
            pix_live.exchange(base, cmd, payload, step, probe=probe, camera=capture)
            done = time.monotonic()
    finally:
        world.close()
    if compiled != pix_live.compiled_inputs(base):
        raise RuntimeError("sensor binaries changed")
    ticks = world.tick
    save(
        base / "execution.json",
        dict(
            host=os.uname().nodename,
            arch=os.uname().machine,
            compiled=compiled,
            autoware=LIBS,
            frames=ticks,
            setup_s=ready - started,
            elapsed_s=done - ready,
            hz=ticks / (done - ready),
            realtime=ticks * 0.02 / (done - ready),
            inputs={
                k: digest(base / k)
                for k in (
                    "agent/map.pcd",
                    "agent/reference.csv",
                    "scene.glb",
                    "profiles.json",
                    "conditions.json",
                    "plant.bundle",
                )
            },
        ),
    )
    if trial["loss"] is not None:
        receipt = json.loads((base / "execution.json").read_text())
        receipt["concurrent"] = run_concurrent(base)
        save(base / "execution.json", receipt)
    with zipfile.ZipFile(
        base / "session.zip", "x", compression=zipfile.ZIP_DEFLATED, compresslevel=1
    ) as result:
        for name in outputs(trial):
            result.write(base / name, name)
    print("COMPLETE", digest(base / "session.zip"), flush=True)


if __name__ == "__main__":
    base = Path.cwd().parent
    if (
        base.parent != Path("/srv/zjs-dev/runtime")
        or not base.name.startswith("autoracer-live.")
        or os.getuid() != 1019
        or os.uname().nodename != "b1-4090"
    ):
        raise SystemExit("not a private B1 deployment")
    try:
        execute(base)
    except BaseException:
        for name in ("ros.log", "errors.txt"):
            if (base / name).exists():
                print((base / name).read_text(errors="replace")[-1800:], file=sys.stderr)
        raise
