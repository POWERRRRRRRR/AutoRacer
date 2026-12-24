"""Content identity for the installed product. Git metadata is optional and never grants approval."""
from pathlib import Path
import os
import re
import shutil
import subprocess

from .common import canonical, digest, file_hash, identifier, local, require

ROOT = Path(__file__).resolve().parents[1]
MISSION_EXAMPLES = ("missions/rc-campus.json", "missions/rc-indoor-v2.json",
                    "missions/rc-indoor-v2-1.json", "missions/tm99.json", "missions/replay.json")
WEB_FILES = frozenset({"autoracer/studio.py", "autoracer/studio.html", "autoracer/studio.css", "autoracer/studio.js"})

RESEARCH_FILES = frozenset({"autoracer/research.py", "autoracer/research_probes.py", "autoracer/tuning.py"})

# The import ledger describes a historical snapshot. Current sources are selected by role.
SOURCE_TYPES = {
    "scripts": {"sh", "bash", "py"},
    "src": set("xml h hpp cpp py yaml msg md rviz txt cfg xacro rules sh".split()),
    "dependencies": {"patch", "repos", "tsv", "yaml"},
    "courses": {"csv", "json"},
    "tools": {"py", "yaml", "patch"},
    "simulation/plan5": set("xml h cpp c sh py yaml json tcl sha256".split()),
    "simulation/carmaker": {"py", "cpp", "h", "cu"},
    "simulation/indoor": {"py", "cpp"},
}
EXCEPTIONS = {
    "simulation/carmaker/pix_view.html",
    "simulation/carmaker/pix_sensor_view.html",
    "simulation/carmaker/pix_compare.html",
    "simulation/carmaker/pix_fit.html",
    "simulation/carmaker/pix_fit_course.html",
    "simulation/carmaker/pix_fit_distill.html",
    "simulation/carmaker/pix_fit_hd.html",
    "simulation/carmaker/pix_fit_view.html",
    "simulation/carmaker/pix_fit_build.sh",
    "simulation/carmaker/pix_hybrid.html",
    "simulation/carmaker/pix_hybrid.js",
    "src/platform/hooke2/hooke2_description/mesh/dtv.fbx",
    "simulation/plan5/project/src/Makefile",
    *("simulation/plan5/host/" + name for name in
      ("OuterSkin.obj", "inside", "cache-start", "display", "tm99", "tm99-envelope", "report")),
    *("src/platform/rc/autoracer_rc_adapter/scripts/" + name for name in
      ("g90_nmea_adapter", "g90_ntrip_relay", "manual_initial_pose_bridge",
       "rc_indoor_perception", "rc_obstacle_avoidance")),
}


def implementation_files(root=ROOT, *, parts=None):
    files = [] if parts else ["AutoRacer", ".gitattributes", "defaults.env", "migration.sha256", "tests/verify_isolation.sh",
             "tests/tm99_nodes.py", "tests/tm99_gnss.cpp", "tests/tm99_observer.cpp", "tests/tm99_control.cpp",
             "docs/rc_temporary_steering_polarity.md", *MISSION_EXAMPLES]
    for part, extensions in SOURCE_TYPES.items():
        if parts and part not in parts:
            continue
        base = root / part
        require(base.is_dir() and not base.is_symlink(), "missing or linked source directory")
        for p in base.rglob("*"):
            require(not p.is_symlink(), "linked source input")
            if "__pycache__" in p.parts or ".pytest_cache" in p.parts or p.is_dir():
                continue
            name = str(p.relative_to(root))
            resource = part == "src" and p.parent.name == "resource" and p.name == p.parent.parent.name
            require(p.is_file() and (name in EXCEPTIONS or resource or p.suffix[1:] in extensions),
                    "unclassified source input: " + name)
            files.append(name)
    return sorted(files)


def _index(root, excluded):
    root = root.resolve()
    if root == ROOT or (root / "migration.sha256").exists():
        names = implementation_files(root)
        names += [str(p.relative_to(root)) for p in (root / "autoracer").iterdir()
                  if p.suffix in {".py", ".json", ".js", ".html", ".css"}]
    else:
        # Standalone component fixtures can still produce a bounded source archive.
        names = implementation_files(root, parts={"src"})
    require(bool(names), "missing product source")
    return {name: file_hash(local(root, name)) for name in sorted(names) if name not in excluded}


def index(root):
    """Audit the full installed product, including the optional web interface when present."""
    return _index(root, ())


def _rc_inputs(root, course, services):
    """Bind the shared driving packages and just the services assembled by this task."""
    require(identifier(course), "invalid RC course")
    route = f"courses/{course}/"
    rc = "src/platform/rc/autoracer_rc_"
    adapter, bringup, viewer = (rc + part + "/" for part in ("adapter", "bringup", "visualization"))
    inputs = {"AutoRacer", route + "course.csv", route + "manifest.json",
              "scripts/ros_env.sh", "scripts/lib/workspace.bash", "scripts/lib/vendor.py",
              "dependencies/autoracer-rc.repos", "dependencies/vendor-packages-rc.tsv",
              "dependencies/vendor-common.tsv", "dependencies/versions-rc.lock.yaml"}
    # Use the same declared patch stack as scripts/import_dependencies.sh.
    lock = local(root, "dependencies/versions-rc.lock.yaml").read_text()
    patches = re.findall(r"(?m)^[ \t]*-[ \t]+(dependencies/patches/\S+\.patch)[ \t]*$", lock)
    require(patches, "missing RC dependency patches")
    inputs.update(patches)
    inputs.update(f"autoracer/{name}.py" for name in (
        "__init__", "__main__", "common", "source", "mission", "vehicles", "routes", "operations",
        "console", "console_tools", "terminal", "rc", "rc_runtime", "field", "lifecycle",
        "experiments", "assets", "episode", "bag"))
    inputs.update(f"scripts/autoracer_rc_{name}.py" for name in (
        "speed_profile", "run_recording", "runtime_state_watch"))
    inputs.update("scripts/lib/rc/" + name for name in (
        "prepare.py", "assets.py", "arguments.py", "readback.py", "ports.bash", "console.bash"))
    # Namespace packages can gain executable initializers without changing imports.
    for folder in ("scripts", "scripts/lib", "scripts/lib/rc"):
        init = f"{folder}/__init__.py"
        if (root / init).exists() or (root / init).is_symlink():
            inputs.add(init)
    inputs.update(bringup + "launch/" + name + ".launch.py" for name in ("race", "vehicle", "sensing"))
    inputs.update(bringup + "config/rc/" + name + ".yaml" for name in (
        "driving_profiles", "imu.param", "lidar.param", "g90.param", "ndt_scan_matcher.param",
        "crop_box_filter_measurement_range.param", "race_runtime.param", "vehicle.param",
        "vehicle_cmd_gate.param", "vehicle_info.param"))
    # Require the shared launch chain and entry points even before the first review.
    inputs.update(f"src/core/autoracer_{package}/launch/{name}.launch.py" for package, name in (
        ("bringup", "race"), ("bringup", "planning"), ("localization", "localization"),
        ("planning", "fixed_course_planning"), ("control", "race_control"), ("safety", "race_safety")))
    inputs.update(("src/core/autoracer_planning/autoracer_planning/local_trajectory_planner.py",
                   "src/core/autoracer_safety/autoracer_safety/race_runtime_manager.py",
                   "src/core/autoracer_control/config/race_controller.param.yaml",
                   adapter + "src/rc_vehicle_interface_node.cpp",
                   rc + "description/config/sensor_extrinsics.yaml"))

    # File names are explicit for optional nodes. Absence of a selected input is an
    # error even on the first preview. Both shadow and enabled consume perception.
    roles = {
        "gnss": ("g90_adapter_node.py", "g90_ntrip_relay_node.py", "nmea_gnss.py",
                 "g90_nmea_adapter", "g90_ntrip_relay"),
        "rviz_initial_pose": ("manual_initial_pose_bridge.py", "manual_initial_pose_bridge"),
        "indoor_perception": ("avoidance.py", "avoidance_node.py", "indoor_contract.py",
                              "indoor_perception.py", "indoor_perception_node.py", "indoor_planning.py",
                              "zed_depth_worker.py", "indoor_grid_kernel.cpp", "indoor_algorithms.cpp", "rc_indoor_perception",
                              "rc_obstacle_avoidance"),
    }
    optional = set()
    for service, files in roles.items():
        for name in files:
            folder = {".py": "autoracer_rc_adapter/", ".cpp": "src/"}.get(Path(name).suffix, "scripts/")
            path = adapter + folder + name
            optional.add(path)
            if service in services:
                inputs.add(path)
    if "rviz_initial_pose" in services:
        inputs.update(("scripts/lib/rc/viewer.py", viewer + "launch/viewer.launch.py",
                       viewer + "rviz/rc_runtime.rviz"))

    # The bringup packages also install independent acquisition, map viewer and
    # bench tasks. Bind their driving inputs above and track shared sources here.
    for path in implementation_files(root, parts={"src", "courses"}):
        if not path.startswith((route, "src/core/", rc)) or "/test/" in path:
            continue
        if path.startswith((bringup + "launch/", bringup + "config/",
                            "src/core/autoracer_bringup/launch/", "src/core/autoracer_bringup/rviz/")):
            continue
        if path in optional or (path.startswith(viewer) and "rviz_initial_pose" not in services):
            continue
        inputs.add(path)
    return inputs


def execution_index(root, *, course=None, services=()):
    """Index a selected RC task or the general installation without optional clients."""
    if course is not None:
        return {name: file_hash(local(root, name)) for name in sorted(_rc_inputs(root, course, services))}
    probes = {f"autoracer/{p.name}" for p in (root / "autoracer").iterdir()
              if re.fullmatch(r"research_[a-z][a-z0-9_]{0,39}\.py", p.name)}
    return _index(root, WEB_FILES | RESEARCH_FILES | probes)


def git(root, *args):
    env = {k: v for k, v in os.environ.items() if not k.startswith("GIT_")}
    env["GIT_OPTIONAL_LOCKS"] = "0"
    return subprocess.check_output(["git", "-C", str(root), *args], env=env, stderr=subprocess.DEVNULL)


def capture(root, folder):
    root = root.resolve()
    files = index(root)
    revision = digest(canonical(files))
    head, branch, status = None, "", "no_commit"
    if (root / ".git").exists() and shutil.which("git"):
        require(Path(git(root, "rev-parse", "--show-toplevel").decode().strip()).resolve() == root,
                "wrong git worktree")
        branch = git(root, "branch", "--show-current").decode().strip()
        try:
            head = git(root, "rev-parse", "--verify", "--quiet", "HEAD").decode().strip()
        except subprocess.CalledProcessError as error:
            if error.returncode != 1 or not branch:
                raise
        if head:
            require(bool(re.fullmatch("[a-f0-9]{40}", head)), "invalid product commit")
            status = git(root, "status", "--porcelain=v1", "--untracked-files=all", "--",
                         "src", "scripts", "dependencies", "autoracer", "AutoRacer", "simulation",
                         "courses", "tools", "defaults.env", *MISSION_EXAMPLES).decode()
    (folder / "product_git_status.txt").write_text(status)
    (folder / "product_sources.json").write_bytes(canonical(files))
    return dict(root=str(root), branch=branch, head=head, status=status,
                dirty_entry_count=len(status.splitlines()) if head else None,
                status_file="manifests/product_git_status.txt",
                source_index="manifests/product_sources.json", source_sha256=revision)


if __name__ == "__main__":
    import sys
    directory = Path(sys.argv[1]).resolve(strict=True)
    (directory / "product_version.json").write_bytes(canonical(capture(ROOT, directory)))
