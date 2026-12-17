"""Build a clean simulation source overlay for the independent B1 binary/asset installation."""
import argparse
import hashlib
from pathlib import Path
import shutil

ROOT = Path(__file__).resolve().parents[1]

# Keep the deployed project closed. A new experiment cannot become a launch
# input by being dropped next to the existing scripts, tools or calibration.
PROJECT = {
    "host": "OuterSkin.obj cache-start display inside report road.sha256 session.py tm99 tm99-envelope",
    "project": """launch_pilot_localization_gui_desktop.sh run_carmaker.sh
                  run_pilot_localization_gui.sh run_tm99_plan5.sh""",
    "project/Data/Script": "AutoRunPilotLocalizationVisible.tcl",
    "project/src": """CM_Main.cpp CM_Vehicle.cpp IO.cpp IOVec.h LocalizationVizMath.h Makefile
                      ROS2Bridge.cpp ROS2Bridge.h TM99GnssProfile.cpp TM99GnssProfile.h User.cpp User.h""",
    "project/config": """
        tm99_ekf_competition_high_dynamics_smoothing1_v19.param.yaml
        tm99_ekf_official_core_v106.param.yaml tm99_hooke2_pandar40_runtime_sensor_v1.json
        tm99_pose_covariance_modifier_official_ekf_v108.param.yaml
        tm99_pose_covariance_modifier_official_ekf_v108_ndt_control.param.yaml
        tm99_pose_covariance_modifier_official_ekf_v110.param.yaml
        tm99_pose_covariance_modifier_official_ekf_v110_ndt_control.param.yaml
        tm99_race_controller_competition_15min_terminal_yaw_v43.param.yaml
        tm99_race_runtime_industry_integrity_v110_1.param.yaml
        tm99_race_runtime_industry_integrity_v110_2.param.yaml
        tm99_vehicle_cmd_gate_competition_14min_jerk_consistent_v16.param.yaml""",
    "project/tools": """
        build_cross_scene_fixed_course.py build_tm99_fixed_course.py carmaker_hooke2_sensing.launch.py
        configure_ipgmovie_localization_view.sh derive_cross_scene_collection_testrun.py
        derive_race_testrun.py derive_tm99_competition_speed_profile.py derive_tm99_elapsed_from_logs.py
        derive_tm99_race_safety_course.py derive_unlimited_course_profile.py evaluate_tm99_plan5_ab.py
        evaluate_tm99_race_contract.py initialize_localization_from_trusted_gnss.py
        localization_probe_metrics.py localization_viz_runtime_probe.py movienx_cpu_count_compat.c
        planning_shadow_log_report.py race_fault_stop_probe.py race_runtime_probe.py
        score_tm99_physical_reference.py tm99_empirical_gnss_model.py tm99_localization_runtime_integrity.py
        tm99_plan5_fusion.py validate_course_profile_derivation.py validate_fixed_course_roadeval.cpp
        validate_fixed_course_roadeval.sh validate_race_testrun.py""",
}

# Keep ROS launch descriptions and executable Python modules scoped to their
# owning package. A file extension alone cannot distinguish a test controller.
ROS_SCRIPTS = {
    "autoracer_bringup": "map_rviz.launch.py planning.launch.py race.launch.py",
    "autoracer_control": "race_control.launch.py",
    "autoracer_localization": "localization.launch.py",
    "autoracer_planning": """fixed_course_planning.launch.py fixed_course.py fixed_course_publisher.py
                             local_trajectory_planner.py measured_dynamics.py""",
    "autoracer_safety": "race_safety.launch.py race_contract.py race_runtime_manager.py",
    "autoracer_sensing": "localization_adapi_bridge.py",
    "autoracer_hooke2_adapter": "velocity_to_fixposition_speed.py",
    "autoracer_hooke2_bringup": """bench.launch.py lidar_rviz.launch.py lidar_vehicle_rviz.launch.py
                                   race.launch.py sensing.launch.py vehicle.launch.py""",
    "can_driver": "can_driver_node_socket_can0.launch.xml",
    "hooke2_description": "sensor_mounts_rviz.launch.py static_tf.launch.py vehicle_rviz.launch.py",
    "hooke2_interface": "hooke2_interface.launch.xml",
}


def source_files(base):
    if base.resolve() != base or not base.is_dir():
        raise ValueError(f"missing or linked source directory: {base}")
    for path in base.rglob("*"):
        if path.is_symlink():
            raise ValueError(f"source symlink: {path}")
        rel = path.relative_to(base)
        if path.is_dir() or {"__pycache__", ".pytest_cache", ".git", "test"}.intersection(rel.parts):
            continue
        yield rel


def product_file(rel):
    """Ship ROS packages without standalone harnesses or third-party binaries."""
    package, *parts = rel.parts
    if len(parts) == 1:
        return rel.name in {"CMakeLists.txt", "package.xml", "README.md", "setup.cfg", "setup.py"}
    if not parts:
        return False
    role = parts[0]
    if role == "resource":
        return parts == ["resource", package]
    if role in {"launch", package}:
        if parts == [package, "__init__.py"]:
            return True
        return (len(parts) == 2 and rel.name in ROS_SCRIPTS.get(package, "").split()
                and (role == "launch") == (".launch." in rel.name))
    if role == "can_client":
        return package == "can_driver" and "/".join(parts[1:]) in {"can_client.hpp", "socket/socket_can_client.hpp"}
    return rel.suffix in {
        "config": {".yaml", ".xml"}, "rviz": {".rviz"}, "urdf": {".xacro"}, "mesh": {".fbx"},
        "src": {".cpp"}, "include": {".hpp"}, "msg": {".msg"},
    }.get(role, ())


def inputs():
    sim = ROOT / "simulation/plan5"
    expected = {Path(folder) / name for folder, names in PROJECT.items() for name in names.split()}
    differences = expected.symmetric_difference(source_files(sim))
    if differences:
        raise ValueError(f"undeclared or missing Plan 5 input: {min(differences)}")
    for rel in expected:
        yield sim / rel, rel
    for name in ("__init__.py", "tm99.py", "common.py"):
        yield ROOT / "autoracer" / name, Path("autoracer") / name
    for name in ("scripts/ros_env.sh", "scripts/lib/workspace.bash", "defaults.env"):
        yield ROOT / name, Path("product") / name
    for part in ("src/core", "src/platform/hooke2", "dependencies"):
        for rel in source_files(ROOT / part):
            if part == "dependencies":
                allowed = rel.suffix in {".repos", ".tsv", ".yaml", ".patch"}
            else:
                allowed = product_file(rel) and (ROOT / part / rel.parts[0] / "package.xml").is_file()
            if not allowed:
                raise ValueError(f"undeclared product input: {part}/{rel}")
            yield ROOT / part / rel, Path("product") / part / rel


def pack(target):
    files = sorted(inputs())
    for src, _ in files:
        if src.resolve() != src or not src.is_file():
            raise ValueError(f"missing or linked source file: {src}")
    target.mkdir(mode=0o700, parents=True, exist_ok=False)
    for src, rel in files:
        dest = target / rel
        dest.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(src, dest)
    # The overlay is verified again at launch. Binary dependencies and the test assets have
    # their own producer manifest, checked when collecting the simulation report.
    paths = sorted(p for p in target.rglob("*") if p.is_file())
    manifest = "".join(f"{hashlib.sha256(p.read_bytes()).hexdigest()}  {p.relative_to(target)}\n"
                       for p in paths).encode()
    (target / "source.sha256").write_bytes(manifest)
    return hashlib.sha256(manifest).hexdigest()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("target", type=Path)
    print(pack(parser.parse_args().target.resolve()))
