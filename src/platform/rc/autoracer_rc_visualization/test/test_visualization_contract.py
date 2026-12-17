from pathlib import Path
import runpy
import subprocess

import pytest


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
REPOSITORY_ROOT = Path(__file__).resolve().parents[5]


def test_viewer_launch_starts_only_rviz():
    source = (PACKAGE_ROOT / "launch" / "viewer.launch.py").read_text()
    assert source.count("Node(") == 1
    assert 'package="rviz2"' in source
    assert 'executable="rviz2"' in source
    assert "IncludeLaunchDescription" not in source
    assert "ExecuteProcess" not in source
    assert "parameters=" not in source
    assert "remappings=" not in source


def test_rviz_config_exposes_only_the_guarded_initial_pose_write_path():
    config = (PACKAGE_ROOT / "rviz" / "rc_runtime.rviz").read_text()
    required = {
        "/map/pointcloud_map",
        "/sensing/lidar/concatenated/pointcloud",
        "/planning/global_trajectory",
        "/planning/trajectory",
        "/localization/kinematic_state",
        "autoracer_rc_visualization/RuntimePanel",
        "autoracer_rc_visualization/Trajectory",
        "rviz_default_plugins/Odometry",
        "rviz_default_plugins/SetInitialPose",
        "/initialpose",
    }
    for value in required:
        assert value in config

    forbidden_classes = {
        "rviz_default_plugins/SetGoal",
        "rviz_default_plugins/PublishPoint",
        "rviz_default_plugins/InteractiveMarkers",
        "rviz_default_plugins/Marker",
        "rviz_default_plugins/MarkerArray",
        "rviz_default_plugins/Path",
    }
    for class_name in forbidden_classes:
        assert class_name not in config


def test_manual_guidance_and_layers_are_visible_without_expanding_properties():
    import yaml

    config = yaml.safe_load((PACKAGE_ROOT / "rviz" / "rc_runtime.rviz").read_text())
    panel, layers = config["Panels"][:2]
    assert panel["Class"] == "autoracer_rc_visualization/RuntimePanel"
    assert (panel["Name"], layers["Name"]) == ("RC Runtime", "Displays")
    for dock in (panel, layers):
        assert config["Window Geometry"][dock["Name"]]["collapsed"] is False
    assert layers["Property Tree Widget"]["Expanded"] == []
    manager = config["Visualization Manager"]
    displays = {row["Name"]: row for row in manager["Displays"]}
    assert displays["Ground Grid"]["Class"] == "rviz_default_plugins/Grid"
    for name, topic in (
        ("PCD Map", "/map/pointcloud_map"),
        ("Live LiDAR", "/sensing/lidar/concatenated/pointcloud"),
        ("Global Course", "/planning/global_trajectory"),
        ("Local Trajectory", "/planning/trajectory"),
        ("Vehicle Pose Trail", "/localization/kinematic_state"),
    ):
        assert displays[name]["Topic"]["Value"] == topic
    # Moving the view stays the default. Marking a pose requires deliberate selection.
    move, pose = manager["Tools"][:2]
    assert move["Class"] == "rviz_default_plugins/MoveCamera"
    assert pose == {"Class": "rviz_default_plugins/SetInitialPose", "Topic": "/initialpose"}


def test_production_plugin_code_has_no_ros_write_path():
    production_files = [
        PACKAGE_ROOT / "include" / "autoracer_rc_visualization" / "runtime_monitor.hpp",
        PACKAGE_ROOT / "include" / "autoracer_rc_visualization" / "rc_runtime_panel.hpp",
        PACKAGE_ROOT / "include" / "autoracer_rc_visualization" / "trajectory_display.hpp",
        PACKAGE_ROOT / "src" / "runtime_monitor.cpp",
        PACKAGE_ROOT / "src" / "rc_runtime_panel.cpp",
        PACKAGE_ROOT / "src" / "trajectory_display.cpp",
    ]
    source = "\n".join(path.read_text() for path in production_files)
    forbidden = {
        "create_publisher",
        "create_client",
        "create_service",
        "async_send_request",
        "set_parameter",
        "set_parameters",
        ".publish(",
        "/initialpose",
        "/goal_pose",
        "/clicked_point",
    }
    for token in forbidden:
        assert token not in source


def test_plugin_manifest_exports_only_panel_and_direct_trajectory_display():
    manifest = (PACKAGE_ROOT / "plugins_description.xml").read_text()
    assert manifest.count("<class") == 2
    assert 'base_class_type="rviz_common::Panel"' in manifest
    assert 'base_class_type="rviz_common::Display"' in manifest
    assert "autoware_planning_msgs/msg/Trajectory" in manifest
    assert "Marker" not in manifest
    assert "Path" not in manifest


def test_trajectory_display_clears_transform_error_after_recovery():
    source = (PACKAGE_ROOT / "src" / "trajectory_display.cpp").read_text()
    transform_error = source.index(
        '"Transform", "Could not transform trajectory into the fixed frame."'
    )
    failed_transform_return = source.index("return;", transform_error)
    transform_clear = source.index(
        'deleteStatus(QStringLiteral("Transform"));', failed_transform_return
    )
    successful_trajectory_status = source.index(
        "rviz_common::properties::StatusProperty::Ok,", transform_clear
    )

    assert source.count('deleteStatus(QStringLiteral("Transform"));') == 1
    assert (
        transform_error
        < failed_transform_return
        < transform_clear
        < successful_trajectory_status
    )


def test_both_product_builds_include_the_viewer_without_a_standalone_script():
    build_script = (REPOSITORY_ROOT / "scripts" / "build_product.sh").read_text()
    assert build_script.count("autoracer_rc_visualization") == 2
    assert not (REPOSITORY_ROOT / "scripts/autoracer_rc_viewer.sh").exists()
    for path in (REPOSITORY_ROOT / "scripts/lib/rc").glob("*.bash"):
        assert "autoracer_rc_visualization" not in path.read_text()


def test_desktop_preflight_rejects_headless_or_stale_displays(monkeypatch):
    check = runpy.run_path(str(REPOSITORY_ROOT / "scripts/lib/rc/viewer.py"))["check_display"]
    monkeypatch.delenv("DISPLAY", raising=False)
    with pytest.raises(ValueError, match="RViz"):
        check()
    monkeypatch.setenv("DISPLAY", ":9999999")
    monkeypatch.setenv("QT_QPA_PLATFORM", "offscreen")
    with pytest.raises(ValueError, match="xcb"):
        check()
    monkeypatch.setenv("QT_QPA_PLATFORM", "xcb")
    with pytest.raises(ValueError, match="GLX"):
        check()


def test_display_probe_bounded_against_a_hung_xserver(monkeypatch):
    check = runpy.run_path(str(REPOSITORY_ROOT / "scripts/lib/rc/viewer.py"))["check_display"]
    monkeypatch.setenv("DISPLAY", ":9999999")
    monkeypatch.delenv("QT_QPA_PLATFORM", raising=False)

    def timeout(args, *, timeout, **kwargs):
        assert 0 < timeout <= 3
        raise subprocess.TimeoutExpired(args, timeout)

    monkeypatch.setattr(subprocess, "run", timeout)
    with pytest.raises(ValueError, match="GLX"):
        check()


@pytest.mark.parametrize("has_glx", [True, False])
def test_display_probe_requires_glx_and_closes_the_connection(monkeypatch, has_glx):
    import ctypes
    from unittest.mock import Mock

    library = Mock()
    library.XOpenDisplay.return_value = 42
    library.XQueryExtension.return_value = has_glx
    monkeypatch.setattr(ctypes, "CDLL", lambda name: library)
    module = str(REPOSITORY_ROOT / "scripts/lib/rc/viewer.py")
    if has_glx:
        runpy.run_path(module, run_name="__main__")
    else:
        with pytest.raises(SystemExit) as error:
            runpy.run_path(module, run_name="__main__")
        assert error.value.code == 1
    assert library.XQueryExtension.call_args.args[1] == b"GLX"
    assert library.XCloseDisplay.call_args.args[0].value == 42
