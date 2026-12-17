import importlib.util
import shutil
import subprocess
from pathlib import Path
from rc_source import entry_source, run_adapter

import pytest
import yaml


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
RC_ROOT = PACKAGE_ROOT.parent
REPOSITORY_ROOT = next(
    parent for parent in Path(__file__).resolve().parents if (parent / "dependencies").is_dir()
)
SENSING_SOURCE = (PACKAGE_ROOT / "launch" / "sensing.launch.py").read_text(
    encoding="utf-8"
)
RACE_LAUNCH_SOURCE = (PACKAGE_ROOT / "launch" / "race.launch.py").read_text(
    encoding="utf-8"
)
BRINGUP_PACKAGE_SOURCE = (PACKAGE_ROOT / "package.xml").read_text(encoding="utf-8")
LIDAR_CONFIG_SOURCE = (PACKAGE_ROOT / "config" / "rc" / "lidar.param.yaml").read_text(
    encoding="utf-8"
)
IMU_CONFIG_SOURCE = (PACKAGE_ROOT / "config" / "rc" / "imu.param.yaml").read_text(
    encoding="utf-8"
)
RC_CROP_CONFIG_PATH = (
    PACKAGE_ROOT
    / "config"
    / "rc"
    / "crop_box_filter_measurement_range.param.yaml"
)
RC_NDT_CONFIG_PATH = PACKAGE_ROOT / "config" / "rc" / "ndt_scan_matcher.param.yaml"
CORE_CROP_CONFIG_PATH = (
    REPOSITORY_ROOT
    / "src"
    / "core"
    / "autoracer_localization"
    / "config"
    / "pilot_compatible"
    / "ndt_scan_matcher"
    / "pointcloud_preprocessor"
    / "crop_box_filter_measurement_range.param.yaml"
)
ADAPTER_NODE_SOURCE = (
    RC_ROOT / "autoracer_rc_adapter" / "src" / "c32_pointcloud_adapter_node.cpp"
).read_text(encoding="utf-8")
IMU_ADAPTER_NODE_SOURCE = (
    RC_ROOT / "autoracer_rc_adapter" / "src" / "imu_qos_adapter_node.cpp"
).read_text(encoding="utf-8")
G90_ADAPTER_SOURCE = (
    RC_ROOT
    / "autoracer_rc_adapter"
    / "autoracer_rc_adapter"
    / "g90_adapter_node.py"
).read_text(encoding="utf-8")
G90_PARSER_SOURCE = (
    RC_ROOT / "autoracer_rc_adapter" / "autoracer_rc_adapter" / "nmea_gnss.py"
).read_text(encoding="utf-8")
G90_NTRIP_RELAY_SOURCE = (
    RC_ROOT
    / "autoracer_rc_adapter"
    / "autoracer_rc_adapter"
    / "g90_ntrip_relay_node.py"
).read_text(encoding="utf-8")
ADAPTER_PACKAGE_SOURCE = (
    RC_ROOT / "autoracer_rc_adapter" / "package.xml"
).read_text(encoding="utf-8")
ADAPTER_CMAKE_SOURCE = (
    RC_ROOT / "autoracer_rc_adapter" / "CMakeLists.txt"
).read_text(encoding="utf-8")
G90_CONFIG_PATH = PACKAGE_ROOT / "config" / "rc" / "g90.param.yaml"
DEPENDENCY_ROOT = REPOSITORY_ROOT / "dependencies"
RC_REPOSITORIES_PATH = DEPENDENCY_ROOT / "autoracer-rc.repos"
FULL_PACKAGES_PATH = DEPENDENCY_ROOT / "vendor-packages.tsv"
RC_PACKAGES_PATH = DEPENDENCY_ROOT / "vendor-packages-rc.tsv"
LOCK_PATH = DEPENDENCY_ROOT / "versions-rc.lock.yaml"
LIDAR_SHUTDOWN_PATCH_PATH = (
    DEPENDENCY_ROOT / "patches" / "lslidar_ros2_clean_shutdown.patch"
)
NMEA_RUNTIME_PATCH_PATH = (
    DEPENDENCY_ROOT / "patches" / "nmea_navsat_driver_tf_transformations.patch"
)
LAUNCHER_PATCH_PATH = (
    DEPENDENCY_ROOT / "patches" / "localization_gnss_initializer_switch.patch"
)
FIXPOSITION_CMAKE_PATCH_PATH = (
    DEPENDENCY_ROOT / "patches" / "fixposition_transitive_cmake_exports.patch"
)
FIXPOSITION_TARGET_PATCH_PATH = (
    DEPENDENCY_ROOT / "patches" / "fixposition_target_include_exports.patch"
)
G90_UDEV_PATH = PACKAGE_ROOT / "udev" / "99-autoracer-rc-g90.rules"
IMPORT_SCRIPT_PATH = REPOSITORY_ROOT / "scripts" / "import_dependencies.sh"
BUILD_SCRIPT_PATH = REPOSITORY_ROOT / "scripts" / "build.sh"
BUILD_VENDOR_SCRIPT_PATH = REPOSITORY_ROOT / "scripts" / "build_vendor.sh"
BUILD_PRODUCT_SCRIPT_PATH = REPOSITORY_ROOT / "scripts" / "build_product.sh"
INSTALL_ROSDEPS_SCRIPT_PATH = REPOSITORY_ROOT / "scripts" / "install_rosdeps.sh"
RC_ENTRY_PATH = REPOSITORY_ROOT / "AutoRacer"
RC_ENTRY_SOURCE = entry_source()
RUNTIME_STATE_WATCH_PATH = (
    REPOSITORY_ROOT / "scripts" / "autoracer_rc_runtime_state_watch.py"
)
RUNTIME_STATE_WATCH_SOURCE = RUNTIME_STATE_WATCH_PATH.read_text(encoding="utf-8")
MAPPING_RECORDING_PATH = REPOSITORY_ROOT / "scripts" / "autoracer_rc_recording.sh"
MAPPING_RECORDING_SOURCE = MAPPING_RECORDING_PATH.read_text(encoding="utf-8")
MAPPING_STOP_PATH = REPOSITORY_ROOT / "scripts" / "autoracer_rc_recording_stop.sh"
MAPPING_STOP_SOURCE = MAPPING_STOP_PATH.read_text(encoding="utf-8")
MAPPING_PREFLIGHT_PATH = (
    REPOSITORY_ROOT / "scripts" / "autoracer_rc_recording_preflight.py"
)
MAPPING_PREFLIGHT_SOURCE = MAPPING_PREFLIGHT_PATH.read_text(encoding="utf-8")
MAPPING_QOS_PATH = PACKAGE_ROOT / "config" / "rc" / "mapping_recording_qos.yaml"
DRIVING_PROFILES_PATH = PACKAGE_ROOT / "config" / "rc" / "driving_profiles.yaml"
SPEED_PROFILE_SOURCE = (
    REPOSITORY_ROOT / "scripts" / "autoracer_rc_speed_profile.py"
).read_text(encoding="utf-8")


def _yaml(path):
    return yaml.safe_load(path.read_text(encoding="utf-8"))


def _bash_function(source, name, following_name):
    start = source.index(f"{name}()")
    end = source.index(f"{following_name}()", start)
    return source[start:end]


def _load_runtime_state_watch():
    spec = importlib.util.spec_from_file_location(
        "autoracer_rc_runtime_state_watch_test_module",
        RUNTIME_STATE_WATCH_PATH,
    )
    assert spec is not None
    assert spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _shell_fit(function_source, function_name, text, columns):
    result = subprocess.run(
        [
            "bash",
            "-c",
            function_source + f'\n{function_name} "$1" "$2"',
            "bash",
            text,
            str(columns),
        ],
        check=True,
        capture_output=True,
        text=True,
    )
    return result.stdout


def _dashboard_width(text):
    return sum(1 if ord(character) <= 127 else 2 for character in text)


def test_rc_sensing_terminates_at_platform_independent_topics():
    assert '"/sensing/lidar/concatenated/pointcloud"' in SENSING_SOURCE
    assert '"/sensing/imu/imu_data"' in SENSING_SOURCE
    assert '"/sensing/gnss/pose"' in SENSING_SOURCE
    assert '"/sensing/gnss/pose_with_covariance"' in SENSING_SOURCE
    assert '"/sensing/gnss/fixed"' in SENSING_SOURCE
    assert 'package="autoracer_rc_adapter"' in SENSING_SOURCE


def test_rc_race_selects_only_the_three_approved_localization_modes():
    for token in (
        'localization_mode = LaunchConfiguration("localization_mode")',
        'gnss_enabled = NotEqualsSubstitution(localization_mode, "ndt_only")',
        'localization_mode, "ndt_gnss_fusion"',
        'choices=["ndt_only", "ndt_gnss_init", "ndt_gnss_fusion"]',
        'name="CM_LOCALIZATION_GNSS_INITIALIZER_ENABLED"',
        'value=gnss_enabled',
        'name="CM_LOCALIZATION_USE_GNSS_FUSION"',
        'value=gnss_fusion_enabled',
        'name="CM_LOCALIZATION_NDT_PARAM_PATH"',
        'value=_rc_config("ndt_scan_matcher.param.yaml")',
        'name="CM_LOCALIZATION_CROP_BOX_PARAM_PATH"',
        'value=_rc_config("crop_box_filter_measurement_range.param.yaml")',
    ):
        assert token in RACE_LAUNCH_SOURCE
    assert 'default_value="ndt_gnss_init"' not in RACE_LAUNCH_SOURCE
    assert "enable_selected_map_load" not in RACE_LAUNCH_SOURCE
    assert "fixposition" not in RACE_LAUNCH_SOURCE.lower()
    assert "fixposition" not in SENSING_SOURCE.lower()

    rc_crop = _yaml(RC_CROP_CONFIG_PATH)["/**"]["ros__parameters"]
    core_crop = _yaml(CORE_CROP_CONFIG_PATH)["/**"]["ros__parameters"]
    assert rc_crop["input_qos_reliable"] is False
    assert core_crop["input_qos_reliable"] is True

    rc_ndt = _yaml(RC_NDT_CONFIG_PATH)["/**"]["ros__parameters"]
    covariance = rc_ndt["covariance"]["output_pose_covariance"]
    assert covariance[0] == 0.0225
    assert covariance[7] == 0.0225


def test_rc_runtime_ndt_health_consumes_the_actual_ndt_output():
    remap_start = RACE_LAUNCH_SOURCE.index("SetRemap(")
    core_race_include = RACE_LAUNCH_SOURCE.index(
        '_launch_file("autoracer_bringup", "race.launch.py")'
    )
    remap_contract = RACE_LAUNCH_SOURCE[remap_start:core_race_include]

    assert "from launch_ros.actions import Node, SetRemap" in RACE_LAUNCH_SOURCE
    assert (
        '"/localization/pose_estimator/ndt_scan_matcher/"\n'
        '                    "pose_with_covariance"'
    ) in remap_contract
    assert (
        'dst="/localization/pose_estimator/pose_with_covariance"'
        in remap_contract
    )
    assert (
        'NotEqualsSubstitution(\n'
        '                        localization_mode, "ndt_gnss_fusion"'
    ) in remap_contract
    assert remap_start < core_race_include


def test_rc_entry_uses_distro_managed_python_environment():
    python_isolation = "export PYTHONNOUSERSITE=1"
    ros_environment = 'source "${PRODUCT_ROOT}/scripts/ros_env.sh"'
    assert python_isolation in RC_ENTRY_SOURCE
    assert RC_ENTRY_SOURCE.index(python_isolation) < RC_ENTRY_SOURCE.index(
        ros_environment
    )


def test_g90_uses_pinned_upstream_transport_without_vendor_example_workspace():
    repositories = RC_REPOSITORIES_PATH.read_text(encoding="utf-8")
    packages = RC_PACKAGES_PATH.read_text(encoding="utf-8")
    assert "420cb44ec980f24216fffa2d491a72578c867efd" in repositories
    assert "6b1195aac34de64e88bcc476fd425900256095f1" in repositories
    assert "nmea_msgs\tvendor/nmea_msgs" in packages
    assert "nmea_navsat_driver\tvendor/nmea_navsat_driver" in packages
    assert "wheeltec_gps" not in repositories


def test_rc_dependency_profile_keeps_pilot_compile_contract_and_excludes_unused():
    full_packages = {
        line.split("\t", 1)[0]
        for line in FULL_PACKAGES_PATH.read_text(encoding="utf-8").splitlines()
        if line
    }
    rc_packages = {
        line.split("\t", 1)[0]
        for line in RC_PACKAGES_PATH.read_text(encoding="utf-8").splitlines()
        if line
    }
    pilot_localization_compile_dependencies = {
        "fixposition_driver_lib",
        "fixposition_driver_msgs",
        "fixposition_driver_ros2",
        "fpsdk_common",
        "fpsdk_ros2",
        "rtcm_msgs",
    }
    rc_unused = {
        "nebula_core_common",
        "nebula_core_decoders",
        "nebula_core_hw_interfaces",
        "nebula_core_ros",
        "nebula_hesai",
        "nebula_hesai_common",
        "nebula_hesai_decoders",
        "nebula_hesai_hw_interfaces",
        "nebula_msgs",
        "pandar_msgs",
        "sync_tooling_msgs",
        "tier4_api_msgs",
        "tier4_debug_msgs",
    }
    rc_platform_drivers = {
        "hipnuc_imu",
        "hipnuc_lib_package",
        "lslidar_driver",
        "lslidar_msgs",
        "nmea_msgs",
        "nmea_navsat_driver",
    }
    assert len(full_packages) == 99
    assert len(rc_packages) == 92
    assert full_packages - rc_packages == rc_unused
    assert rc_packages - full_packages == rc_platform_drivers
    assert pilot_localization_compile_dependencies <= rc_packages

    rc_repositories = _yaml(RC_REPOSITORIES_PATH)["repositories"]
    assert "whale_components" in rc_repositories
    assert "vendor/nebula" not in rc_repositories
    assert "vendor/sync_tooling_msgs" not in rc_repositories
    launcher = rc_repositories["autoware/launcher"]
    assert launcher["url"] == "https://github.com/tier4/autoware_launch.x1.git"
    assert launcher["version"] == "d9fa76bfb2201d6015c0544765d6bfa67430e7d2"

    rc_lock = _yaml(LOCK_PATH)
    assert rc_lock["repository_manifest"] == "dependencies/autoracer-rc.repos"
    assert rc_lock["package_manifest"] == "dependencies/vendor-packages-rc.tsv"
    assert rc_lock["package_count"] == 92
    assert len(rc_lock["repositories"]) == 16
    assert len(rc_lock["patches"]) == 35
    assert rc_lock["patches"][-1] == "dependencies/patches/ndt_manual_yaw_window.patch"

    import_script = IMPORT_SCRIPT_PATH.read_text(encoding="utf-8")
    assert "--network-rc" in import_script
    assert "--reuse-rc" in import_script
    assert "--refresh-rc" in import_script
    assert "--verify-only-rc" in import_script
    assert 'vcs import --shallow "${temporary_checkout}/src"' in import_script
    assert "--reverse --forward" in import_script

    build_script = BUILD_SCRIPT_PATH.read_text(encoding="utf-8")
    build_vendor_script = BUILD_VENDOR_SCRIPT_PATH.read_text(encoding="utf-8")
    build_product_script = BUILD_PRODUCT_SCRIPT_PATH.read_text(encoding="utf-8")
    install_rosdeps_script = INSTALL_ROSDEPS_SCRIPT_PATH.read_text(encoding="utf-8")
    assert '"${PRODUCT_ROOT}/scripts/import_dependencies.sh" --verify-only-rc' in (
        build_script
    )
    assert '"${PRODUCT_ROOT}/scripts/build_vendor.sh" --rc' in build_script
    assert '"${PRODUCT_ROOT}/scripts/build_product.sh" --rc' in build_script
    assert "vendor-packages-rc.tsv" in build_vendor_script
    assert 'cd "$AUTORACER_PRODUCT_WS"' in build_product_script
    assert '--base-paths "$PRODUCT_ROOT/src/core" "$PRODUCT_ROOT/src/platform/rc"' in build_product_script
    assert "export PYTHONNOUSERSITE=1" in build_vendor_script
    assert "export PYTHONNOUSERSITE=1" in build_product_script
    assert "autoracer_hooke2_bringup" not in build_product_script.split(
        'if [[ "${profile}" == "rc" ]]', 1
    )[1].split("else", 1)[0]
    assert '"${ROOT_DIR}/src/platform/rc"' in install_rosdeps_script
    assert "rosdep db >/dev/null" in install_rosdeps_script
    assert "rosdep check" in install_rosdeps_script
    assert "--allow-network" in install_rosdeps_script
    assert "autoware_ar_tag_based_localizer" in install_rosdeps_script
    assert "eagleye_rt" in install_rosdeps_script
    assert "yabloc_common" in install_rosdeps_script
    assert "yabloc_particle_filter" in install_rosdeps_script
    assert "--dependency-types test" in install_rosdeps_script


def test_locked_vendor_patches_preserve_launcher_and_clean_lidar_shutdown():
    lock = _yaml(LOCK_PATH)
    assert "dependencies/patches/lslidar_ros2_clean_shutdown.patch" in lock[
        "patches"
    ]
    assert (
        "dependencies/patches/localization_gnss_initializer_switch.patch"
        in lock["patches"]
    )
    assert (
        "dependencies/patches/nmea_navsat_driver_tf_transformations.patch"
        in lock["patches"]
    )
    assert (
        "dependencies/patches/fixposition_transitive_cmake_exports.patch"
        in lock["patches"]
    )
    assert (
        "dependencies/patches/fixposition_target_include_exports.patch"
        in lock["patches"]
    )

    lidar_patch = LIDAR_SHUTDOWN_PATCH_PATH.read_text(encoding="utf-8")
    for token in (
        "+        virtual ~LslidarDriver();",
        "+        return rclcpp::ok() ? 0 : 1;",
        "+            difop_thread_->join();",
        "+            poll_thread_->join();",
        "-    signal(SIGINT, my_handler);",
    ):
        assert token in lidar_patch

    launcher_patch = LAUNCHER_PATCH_PATH.read_text(encoding="utf-8")
    assert '+  <arg name="gnss_enabled" default="true"/>' in launcher_patch
    assert (
        '+      <arg name="gnss_enabled" value="$(var gnss_enabled)"/>'
        in launcher_patch
    )

    fixposition_cmake_patch = FIXPOSITION_CMAKE_PATCH_PATH.read_text(encoding="utf-8")
    assert "+find_dependency(fpsdk_common REQUIRED)" in fixposition_cmake_patch
    assert (
        "+        rosidl_default_runtime fpsdk_common fixposition_driver_lib)"
        in fixposition_cmake_patch
    )

    fixposition_target_patch = FIXPOSITION_TARGET_PATCH_PATH.read_text(
        encoding="utf-8"
    )
    assert "+target_include_directories(${PROJECT_NAME}" in fixposition_target_patch
    assert "+    $<INSTALL_INTERFACE:include>" in fixposition_target_patch

    nmea_runtime_patch = NMEA_RUNTIME_PATCH_PATH.read_text(encoding="utf-8")
    assert "-    <exec_depend>python3-transforms3d</exec_depend>" in (
        nmea_runtime_patch
    )
    assert "+    <exec_depend>tf_transformations</exec_depend>" in (
        nmea_runtime_patch
    )


def test_g90_udev_identity_is_unique_and_does_not_change_access_policy():
    rule = G90_UDEV_PATH.read_text(encoding="utf-8")
    for token in (
        'KERNEL=="ttyCH343USB*"',
        'ATTRS{idVendor}=="1a86"',
        'ATTRS{idProduct}=="55d4"',
        'ATTRS{serial}=="5AA6079369"',
        'SYMLINK+="serial/by-id/',
        "5AA6079369-if00",
    ):
        assert token in rule
    for token in (
        'KERNEL=="ttyUSB*"',
        'ATTRS{idProduct}=="7523"',
        'SYMLINK+="autoracer_g90_com2"',
    ):
        assert token in rule
    assert "ID_PATH" not in rule
    assert "MODE=" not in rule
    assert "GROUP=" not in rule


def test_g90_platform_boundary_matches_fixposition_normalized_outputs():
    for token in (
        'executable="g90_nmea_adapter"',
        'get_package_share_directory("autoware_gnss_poser")',
        '"/g90/raw/nmea_sentence"',
        '"/g90/fix"',
        '"/g90/autoware_orientation"',
        '"/sensing/gnss/pose"',
        '"/sensing/gnss/pose_with_covariance"',
        '"/sensing/gnss/fixed"',
    ):
        assert token in SENSING_SOURCE
    assert "/fixposition/" not in SENSING_SOURCE + G90_ADAPTER_SOURCE


def test_g90_formal_pose_uses_the_published_map_heading_contract():
    params = _yaml(G90_CONFIG_PATH)["/g90/g90_nmea_adapter"]["ros__parameters"]
    assert params["frame_id"] == "gnss_link"
    assert params["base_frame"] == "base_link"
    assert params["enable_localization_output"] is True
    assert params["allow_statusless_hdt"] is False
    assert params["heading_mount_offset_deg"] == 90.0
    assert params["yaw_stddev_deg"] == 10.0
    for reason in (
        "localization_output_disabled",
        "yaw_covariance_unconfigured",
        "map_projector_local",
        "base_transform_missing",
    ):
        assert reason in G90_ADAPTER_SOURCE
    assert "covariance_missing" in G90_PARSER_SOURCE
    assert 'sentence_type == "THS"' in G90_PARSER_SOURCE
    assert "heading_status_unavailable" in G90_ADAPTER_SOURCE
    assert '"GB"' in G90_PARSER_SOURCE


def test_g90_launch_is_opt_in_and_requires_discovered_usb_identity():
    assert 'DeclareLaunchArgument("launch_g90", default_value="false")' in SENSING_SOURCE
    assert 'default_value=launch_g90' in SENSING_SOURCE
    assert '"g90_device",\n                default_value=""' in SENSING_SOURCE
    assert "/dev/serial/by-id" in SENSING_SOURCE
    assert "/dev/autoracer_rc_g90" not in SENSING_SOURCE
    assert 'DeclareLaunchArgument("g90_baud", default_value="115200")' in SENSING_SOURCE
    assert 'executable="nmea_topic_serial_reader"' in SENSING_SOURCE
    assert "respawn=" not in SENSING_SOURCE
    for unstable_name in (
        "/dev/ttyUSB",
        "/dev/ttyACM",
        "/dev/ttyCH343",
        "/dev/wheeltec_gps",
    ):
        assert unstable_name not in SENSING_SOURCE


def test_g90_corrections_are_project_owned_private_and_launch_scoped():
    for token in (
        'executable="g90_ntrip_relay"',
        'DeclareLaunchArgument(\n                "launch_g90_corrections"',
        'default_value="/dev/autoracer_g90_com2"',
        '"config_file": ParameterValue(',
        'condition=IfCondition(launch_g90_corrections)',
    ):
        assert token in SENSING_SOURCE
    assert 'default_value="false"' in SENSING_SOURCE
    assert '"launch_g90_corrections": gnss_enabled' in RACE_LAUNCH_SOURCE
    assert '"g90_ntrip_config_file": g90_ntrip_config_file' in RACE_LAUNCH_SOURCE

    assert "<exec_depend>ntrip_client</exec_depend>" in ADAPTER_PACKAGE_SOURCE
    assert "<exec_depend>python3-serial</exec_depend>" in ADAPTER_PACKAGE_SOURCE
    assert "scripts/g90_ntrip_relay" in ADAPTER_CMAKE_SOURCE
    assert "test/test_g90_ntrip_relay_node.py" in ADAPTER_CMAKE_SOURCE

    for token in (
        "mode must be exactly 0600",
        "NTRIP credentials are expired",
        "G90-COM2",
        "rtcm_fresh",
        "rtcm_freshness_sec",
        "serial_open",
        "caster_connected",
        "client.send_nmea(sentence)",
        "self._serial.write(raw_packet)",
    ):
        assert token in G90_NTRIP_RELAY_SOURCE
    for forbidden in (
        'declare_parameter("username"',
        'declare_parameter("password"',
        "subprocess",
        "str2str",
        "systemctl",
    ):
        assert forbidden not in G90_NTRIP_RELAY_SOURCE

    for token in (
        'G90_COM2_DEVICE="${RC_G90_COM2_DEVICE:-/dev/autoracer_g90_com2}"',
        "validate_g90_correction_inputs",
        "read_g90_correction_snapshot",
        'ros2 topic echo --no-daemon "/diagnostics"',
        "level = ord(level)",
        "observe_g90_corrections false",
        'launch_g90_corrections:="${launch_g90_corrections}"',
        'g90_ntrip_config_file:="${G90_NTRIP_CONFIG_FILE}"',
    ):
        assert token in RC_ENTRY_SOURCE
    assert "systemctl" not in RC_ENTRY_SOURCE
    assert "str2str" not in RC_ENTRY_SOURCE


def test_single_rc_entry_uses_real_devices_and_owned_process_cleanup():
    from autoracer.operations import RC_MAINTENANCE
    from autoracer.rc import ACTIONS

    assert len(RC_MAINTENANCE) == len({title for title, _ in RC_MAINTENANCE})
    assert sorted(action for _, action in RC_MAINTENANCE) == sorted(ACTIONS)
    for sensor in ("lidar", "imu", "g90", "chassis"):
        assert ACTIONS["check " + sensor] == "test_" + sensor
    assert ACTIONS["check devices"] == "test_all_devices"
    assert ACTIONS["record mapping"] == "record_mapping"
    assert ACTIONS["record mapping_degraded"] == "record_mapping gnss_degraded"
    assert "start autonomy" not in ACTIONS
    assert not (REPOSITORY_ROOT / "scripts/autoracer_rc.sh").exists()

    for token in (
        "test_lidar",
        "test_imu",
        "test_g90",
        "test_chassis",
        "test_all_devices",
        "record_mapping",
        "/sensing/lidar/raw/pointcloud",
        "/sensing/lidar/concatenated/pointcloud",
        "/sensing/imu/raw/imu_data",
        "/sensing/imu/imu_data",
        "/g90/raw/nmea_sentence",
        "/vehicle/status/velocity_status",
        "/dev/serial/by-id/usb-1a86_USB_Single_Serial_5AA6079369-if00",
        "/dev/autoracer_g90_com2",
        "ros2 topic hz",
        "setsid",
        'stop_owned_group graph "$ACTIVE_PID" "$ACTIVE_OWNER"',
        'return "${result}"',
        "telemetry_only:=true",
    ):
        assert token in RC_ENTRY_SOURCE
    for forbidden in (
        "pkill",
        "killall",
        "rc-stage-work",
        "colcon build",
        "colcon test",
        "vcs import",
        "180",
        "全部传感器持续启动",
        "当前完整系统启动",
        "scripts/rc",
        "test_all_sensors",
        "检查底盘反馈（只读，需授权）",
        "检查全部传感器数据",
        "/dev/autoracer_rc_g90",
        "setup_udev_rules",
        "setup udev",
        "udevadm control --reload-rules",
        "floor1_mapping_101",
        "start_stage4_bench",
        "start stage4-bench",
        "hold_active_profile",
    ):
        assert forbidden not in RC_ENTRY_SOURCE

    for legacy in ("start_autonomy", "race.launch.py", "/autoracer/race/", "wait_for_autonomy_ready"):
        assert legacy not in RC_ENTRY_SOURCE
    assert 'kill -INT "${pid}"' not in RC_ENTRY_SOURCE

    all_devices_start = RC_ENTRY_SOURCE.index("test_all_devices()")
    all_devices_end = RC_ENTRY_SOURCE.index("record_mapping()")
    all_devices = RC_ENTRY_SOURCE[all_devices_start:all_devices_end]
    calls = [
        all_devices.index("test_lidar || result=1"),
        all_devices.index("test_imu || result=1"),
        all_devices.index("test_g90 || result=1"),
        all_devices.index("test_chassis || result=1"),
    ]
    assert calls == sorted(calls)


def test_maintenance_menu_has_no_drive_or_legacy_rc_entry():
    from autoracer.operations import RC_MAINTENANCE

    for args in ([], ["-v"], ["--verbose"]):
        menu = subprocess.check_output([str(RC_ENTRY_PATH), "maintenance", *args],
                                       input="1\n0\n", text=True, cwd=REPOSITORY_ROOT, timeout=10)
        for label, _ in RC_MAINTENANCE:
            assert label in menu
        assert "启动自动驾驶" not in menu
    old = subprocess.run([str(RC_ENTRY_PATH), "rc"], input="0\n", text=True,
                         cwd=REPOSITORY_ROOT, capture_output=True, timeout=10)
    assert old.returncode != 0


def test_maintenance_requires_approval_and_cannot_start_a_drive(monkeypatch):
    from contextlib import nullcontext
    from types import SimpleNamespace
    from autoracer import operations, rc
    from autoracer.common import Invalid

    calls = []
    tty = SimpleNamespace(isatty=lambda: True)
    monkeypatch.setattr(rc, "sys", SimpleNamespace(stdin=tty, stdout=tty))
    monkeypatch.setattr(operations, "system_state", lambda: {"vehicles": {"rc": {"missing_packages": []}}})
    monkeypatch.setattr(rc, "field_lease", lambda vehicle: nullcontext(17))
    monkeypatch.setattr(rc, "_supervise", lambda args, fds: calls.append((args, fds)) or 0)
    rc.maintenance("rc", "record mapping", lambda *_: False)
    for invalid in ("start autonomy", "start_autonomy", "record mapping; exit 1"):
        with pytest.raises(Invalid):
            rc.maintenance("rc", invalid, lambda *_: True)
    assert not calls
    for verbose in (False, True):
        rc.maintenance("rc", "record mapping", lambda vehicle, *_: vehicle == "rc", verbose)
        args, fds = calls.pop()
        assert args == rc._shell("record_mapping", verbose)
        assert fds == (17,)


@pytest.mark.parametrize("case", [
    "wired", "wrong_device", "wrong_target", "management", "gateway", "via", "no_route",
    "link_down", "wrong_mask", "tunnel", "other_dst", "stale_install",
])
def test_drive_checks_wired_lidar_before_starting_graph(tmp_path, monkeypatch, case):
    from autoracer import rc_runtime
    from autoracer.common import Invalid

    # Exercise the real preflight without a ROS installation or hardware.
    for name in ("scripts/lib/rc/console.bash", "scripts/lib/rc/ports.bash",
                 "src/platform/rc/autoracer_rc_bringup/config/rc/lidar.param.yaml"):
        (tmp_path / name).parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(REPOSITORY_ROOT / name, tmp_path / name)
    (tmp_path / "scripts/ros_env.sh").write_text('export AUTORACER_PRODUCT_WS="$PWD/product"\n')
    installed = tmp_path / "product/install/autoracer_rc_bringup/share/autoracer_rc_bringup/config/rc/lidar.param.yaml"
    installed.parent.mkdir(parents=True)
    installed.write_text(LIDAR_CONFIG_SOURCE if case != "stale_install" else "other")
    ip = tmp_path / "ip"
    ip.write_text("""#!/usr/bin/python3 -I
import json, os, sys
case = os.environ["CASE"]
if sys.argv[1:] == ["-4", "-j", "route", "get", "192.168.1.200"]:
    if case == "no_route":
        sys.exit(2)
    route = dict(dev="sensor_test", prefsrc="192.168.1.102", dst="192.168.1.200")
    if case == "management":
        route.update(dev="wifi_test", prefsrc="192.168.1.136")
    if case in ("gateway", "via"):
        route[case] = "192.168.1.1"
    if case == "other_dst":
        route["dst"] = "192.168.1.201"
    print(json.dumps([route]))
elif sys.argv[1:] == ["-4", "-j", "addr", "show", "dev", "sensor_test"]:
    print(json.dumps([dict(ifname="sensor_test", operstate="DOWN" if case == "link_down" else "UP",
                           flags=["UP", "LOWER_UP"] + (["POINTOPOINT"] if case == "tunnel" else []),
                           addr_info=[dict(local="192.168.1.102",
                           prefixlen=24 if case == "wrong_mask" else 32)])]))
else:
    sys.exit(3)
""")
    ip.chmod(0o700)
    monkeypatch.setattr(rc_runtime, "ROOT", tmp_path)
    env = dict(PATH=f"{tmp_path}:/usr/bin:/bin", HOME=str(tmp_path), CASE=case, LANG="C.UTF-8",
               RC_CHASSIS_DEVICE="/dev/null", RC_IMU_DEVICE="/dev/zero")
    if case == "wrong_device":
        env["RC_LIDAR_INTERFACE"] = "other"
    if case == "wrong_target":
        env["RC_LIDAR_IP"] = "192.168.1.1"
    monkeypatch.setattr("autoracer.rc._env", lambda: dict(env))
    if case == "wired":
        assert rc_runtime.prepare_environment("ndt_only", tmp_path)["IMU_DEVICE"] == "/dev/zero"
    else:
        with pytest.raises(Invalid, match="雷达有线网络未就绪"):
            rc_runtime.prepare_environment("ndt_only", tmp_path)


def test_mapping_recording_is_manual_unlimited_fixed_or_float_and_sensor_only():
    for path in (
        RC_ENTRY_PATH,
        MAPPING_RECORDING_PATH,
        MAPPING_STOP_PATH,
        MAPPING_PREFLIGHT_PATH,
    ):
        assert path.stat().st_mode & 0o100

    for source in (MAPPING_RECORDING_SOURCE, MAPPING_STOP_SOURCE):
        assert "/home/wheeltec/Desktop/work" not in source
        assert 'MAPPING_ROOT="${RC_MAPPING_ROOT:-${PRODUCT_ROOT}/data/mapping}"' in (
            source
        )
    assert 'source "$PRODUCT_ROOT/scripts/lib/rc/ports.bash"' in MAPPING_RECORDING_SOURCE
    assert "lidar_network_status || fail" in MAPPING_RECORDING_SOURCE
    assert "lidar_network_status()" not in MAPPING_RECORDING_SOURCE
    assert 'python3 -B -S -m autoracer.source "$SESSION_DIR/manifests"' in MAPPING_RECORDING_SOURCE
    assert "enP8p1s0" not in MAPPING_RECORDING_SOURCE

    for token in (
        'MAPPING_RECORDING_HELPER="${PRODUCT_ROOT}/scripts/autoracer_rc_recording.sh"',
        "record_mapping()",
        "RC_MAPPING_SITE",
        "RC_MAPPING_LABEL",
        "RC_MAPPING_OPERATOR",
    ):
        assert token in RC_ENTRY_SOURCE

    # The recorder owns the two degraded capture policies. They cannot be combined.
    conflict = run_adapter("""
export RC_MAPPING_ALLOW_DEGRADED_LIDAR=1
RC_MAPPING_SITE=test
RC_MAPPING_OPERATOR=tester
RC_DRY_RUN=1
record_mapping gnss_degraded
""")
    assert conflict.returncode != 0 and "不能同时使用 LiDAR 降级放行" in conflict.stderr

    for token in (
        "RESERVED_FREE_BYTES=$((50 * 1024 * 1024 * 1024))",
        "预检等待：不设超时，按 Q 取消",
        "--watch-pid",
        "[READY]",
        "[S] 开始录制  [Q] 取消",
        "[RECORDING]",
        "read -r -s -n 1 -t 2",
        "disk_reserve_stop_requested.txt",
        "录制时长不限",
        '"maximum_duration": None',
        '"name": "RTK_FIXED_OR_FLOAT"',
        '"accepted_gga_qualities": [4, 5]',
        '"quality_labels_preserved": True',
        'ALLOW_DEGRADED_LIDAR="${RC_MAPPING_ALLOW_DEGRADED_LIDAR:-0}"',
        "PREFLIGHT_RESULT == 3",
        "preflight_override.json",
        '"AUTHORIZED_DEGRADED_CAPTURE"',
        '"operator_start_confirmation_required": True',
        '"scope": "this recording session only"',
        'allowed_failures = {"lidar_rate", "lidar_maximum_gap"}',
        '"starts_chassis": False',
        '"starts_control_chain": False',
        '"sends_vehicle_commands": False',
        "launch_g90_corrections:=true",
        '"transport": "project-owned NTRIP relay; credentials excluded"',
    ):
        assert token in MAPPING_RECORDING_SOURCE

    ready = MAPPING_RECORDING_SOURCE.index("[READY]")
    start_choice = MAPPING_RECORDING_SOURCE.index("s|S)", ready)
    recorder_start = MAPPING_RECORDING_SOURCE.index(
        '"${RECORDER_COMMAND[@]}"', start_choice
    )
    assert ready < start_choice < recorder_start

    assert "WINDOW_SECONDS = 5.0" in MAPPING_PREFLIGHT_SOURCE
    assert "READINESS_STABILITY_SECONDS = 0.0" in MAPPING_PREFLIGHT_SOURCE
    for token in (
        "DiagnosticArray",
        'DIAGNOSTICS_TOPIC = "/diagnostics"',
        'status.hardware_id != "G90-COM2"',
        "diagnostic_level(status.level)",
        '(b"\\x01", 1)',
        "g90_com2_ready",
        "os.get_terminal_size(sys.stdin.fileno()).columns",
        "display_width",
        "render_status_rows",
        "changed_status_items",
        "readiness_summary",
        "status_items",
        "status_snapshot",
        "[设备预检",
        "[质量窗口]",
        "所有必需输入已同时在线；不再增加稳定等待",
    ):
        assert token in MAPPING_PREFLIGHT_SOURCE
    assert 'f"设备：LiDAR {lidar} ｜' not in MAPPING_PREFLIGHT_SOURCE
    assert '"  等待条件：" + "；".join(blockers)' not in MAPPING_PREFLIGHT_SOURCE
    assert "next_window_report" not in MAPPING_PREFLIGHT_SOURCE
    assert (
        '"${PREFLIGHT_COMMAND[@]}" 2>&1 | tee '
        '"${SESSION_DIR}/logs/preflight.log"'
    ) in MAPPING_RECORDING_SOURCE
    assert (
        'MINIMUM_RATE_HZ = {"lidar": 18.0, "imu": 90.0, '
        '"GGA": 9.5, "GST": 9.5, "THS": 9.5}'
    ) in MAPPING_PREFLIGHT_SOURCE
    assert "ACCEPTED_GGA_QUALITIES = frozenset({4, 5})" in MAPPING_PREFLIGHT_SOURCE
    assert "class OperatorCancelInput" in MAPPING_PREFLIGHT_SOURCE
    assert "ensure_process_alive(arguments.watch_pid)" in MAPPING_PREFLIGHT_SOURCE
    assert '"status": "CANCELLED"' in MAPPING_PREFLIGHT_SOURCE
    assert '"failure": "operator_cancelled"' in MAPPING_PREFLIGHT_SOURCE
    assert '"RTK_FIXED_OR_FLOAT"' in MAPPING_PREFLIGHT_SOURCE
    assert '"quality_labels_preserved": True' in MAPPING_PREFLIGHT_SOURCE

    for token in (
        "manual_stop_requested",
        "disk_reserve_stop_requested",
        "runtime_failure_reason_absent",
        "raw_sha256.txt",
        "stop_manifest.json",
        '"preflight_accepted"',
        "an exact audited override limited to lidar_rate/lidar_maximum_gap",
        'kill -INT -- "-${pgid}"',
        'kill -TERM -- "-${pgid}"',
    ):
        assert token in MAPPING_STOP_SOURCE
    assert MAPPING_STOP_SOURCE.index('kill -INT -- "-${pgid}"') < (
        MAPPING_STOP_SOURCE.index('kill -TERM -- "-${pgid}"')
    )

    recording_contract = (
        MAPPING_RECORDING_SOURCE
        + MAPPING_STOP_SOURCE
        + MAPPING_PREFLIGHT_SOURCE
        + MAPPING_QOS_PATH.read_text(encoding="utf-8")
    )
    for forbidden in (
        "--max-minutes",
        "--allow-rtk-float",
        "FIXED_ONLY_GGA_QUALITIES",
        "RTK_FIXED_ONLY",
        "user_accepted_rtk_float",
        "--with-hall",
        "/vehicle/status/",
        "/dev/autoracer_rc_chassis",
        "race_runtime_manager",
        "vehicle_cmd_gate",
        "/control/command/control_cmd",
        "ACQUISITION_TIMEOUT_SECONDS",
        "--acquisition-timeout",
        "acquisition_timeout",
    ):
        assert forbidden not in recording_contract

    assert set(_yaml(MAPPING_QOS_PATH)) == {
        "/sensing/lidar/raw/pointcloud",
        "/sensing/imu/raw/imu_data",
        "/g90/raw/nmea_sentence",
        "/tf_static",
        "/tf",
        "/diagnostics",
    }
    recording_qos = _yaml(MAPPING_QOS_PATH)
    assert (
        recording_qos["/sensing/lidar/raw/pointcloud"]["reliability"]
        == "reliable"
    )
    assert "def subscription_ready(self)" in MAPPING_PREFLIGHT_SOURCE
    assert "while not lidar_probe.subscription_ready()" in MAPPING_PREFLIGHT_SOURCE


def test_mapping_dashboard_is_fixed_screen_and_width_aware():
    for token in ("\\033[?1049h", "\\033[?25l", "\\033[?25h", "\\033[?1049l", "\\033[J",
                  "stty size </dev/tty", "mapping_dashboard_fit()", "mapping_dashboard_draw()"):
        assert token in MAPPING_RECORDING_SOURCE

    mapping_fit = _bash_function(
        MAPPING_RECORDING_SOURCE,
        "mapping_dashboard_fit",
        "mapping_dashboard_draw",
    )
    sample = "状态        这是一条很长的真实故障原因 / rc-map-id-with-long-name"
    for width in (20, 40, 60):
        rendered = _shell_fit(mapping_fit, "mapping_dashboard_fit", sample, width)
        assert _dashboard_width(rendered) <= width
        assert rendered.endswith("…")

    for stage in (1, 3, 4, 5, 6):
        assert f"阶段 {stage}/6" in MAPPING_RECORDING_SOURCE
    assert "stage_number=2" in MAPPING_PREFLIGHT_SOURCE
    assert 'stage_name="固定质量窗口"' in MAPPING_PREFLIGHT_SOURCE
    assert 'DASHBOARD_FD_ENV = "RC_MAPPING_DASHBOARD_FD"' in (
        MAPPING_PREFLIGHT_SOURCE
    )
    assert "class TerminalDashboard" in MAPPING_PREFLIGHT_SOURCE
    assert '"\\x1b[H" + "\\n".join(frame) + "\\x1b[J"' in (
        MAPPING_PREFLIGHT_SOURCE
    )
    assert "render_dashboard_status_rows" in MAPPING_PREFLIGHT_SOURCE
    assert "self-test dashboard changed its fixed row count" in (
        MAPPING_PREFLIGHT_SOURCE
    )
    assert "for columns in (20, 40, 60, 80, 120)" in MAPPING_PREFLIGHT_SOURCE
    assert (
        '"${PREFLIGHT_COMMAND[@]}" >"${SESSION_DIR}/logs/preflight.log" 2>&1'
        in MAPPING_RECORDING_SOURCE
    )
    assert '"${SESSION_DIR}/logs/stop_console.log"' in MAPPING_RECORDING_SOURCE

    mapping_failure = _bash_function(
        MAPPING_RECORDING_SOURCE, "fail", "validate_text"
    )
    assert mapping_failure.index("mapping_dashboard_render_failure") < (
        mapping_failure.index("mapping_dashboard_wait_for_q")
    )
    mapping_finalize = MAPPING_RECORDING_SOURCE[
        MAPPING_RECORDING_SOURCE.index("finalize_recording()"):
        MAPPING_RECORDING_SOURCE.index('RECORDING_STARTED_EPOCH="$(date +%s)"')
    ]
    assert mapping_finalize.index("mapping_dashboard_render_result") < (
        mapping_finalize.index("mapping_dashboard_wait_for_q")
    )


def test_automatic_driving_entry_uses_the_user_approved_runtime_speed_profile():
    document = _yaml(DRIVING_PROFILES_PATH)
    assert document["schema_version"] == 4
    assert document["active_profile_id"] in document["profiles"]
    assert document["firmware_contract"]["commit"] == (
        "d31c6046234caa785f5ed5aa391b7fe0b16fb9c9"
    )
    assert document["firmware_contract"]["maximum_forward_speed_mps"] == 10.0
    calibration = document["vehicle_calibration"]
    assert calibration == {
        "wheel_base_m": 0.6,
        "max_steering_tire_angle_rad": 0.349,
    }
    assert calibration["max_steering_tire_angle_rad"] == document[
        "firmware_contract"
    ]["protocol_steering_full_scale_rad"]
    profile = document["profiles"][document["active_profile_id"]]
    assert profile["approved"] is True
    operating = profile["operating"]
    evidence = profile["evidence"]
    dynamic = evidence["dynamic_steering_evidence"]
    assert dynamic["positive_left_equivalent_steering_rad"] == 0.237
    assert dynamic["negative_right_equivalent_steering_rad"] == 0.227
    assert dynamic["permitted_use"] == "diagnostic evidence only"
    assert "curvature_speed_caps" not in operating
    assert 0 < operating["maximum_speed_mps"] <= evidence["demonstrated_speed_mps"]
    assert 0 < operating["max_lateral_accel_mps2"] <= evidence[
        "demonstrated_lateral_accel_mps2"
    ]
    assert 0 < operating["max_accel_mps2"] <= evidence[
        "demonstrated_longitudinal_accel_mps2"
    ]
    assert 0 < abs(operating["max_decel_mps2"]) <= evidence[
        "demonstrated_braking_decel_mps2"
    ]
    assert operating["departure_speed_mps"] >= document["firmware_contract"][
        "minimum_nonzero_speed_mps"
    ]
    assert operating["max_lateral_accel_mps2"] <= evidence[
        "demonstrated_lateral_accel_mps2"
    ]
    assert operating["max_accel_mps2"] > 0.0
    assert operating["max_decel_mps2"] < 0.0
    assert profile["controller"]["longitudinal_max_accel_mps2"] >= operating[
        "max_accel_mps2"
    ]
    assert profile["command_gate"]["maximum_lateral_accel_mps2"] >= operating[
        "max_lateral_accel_mps2"
    ]
    assert "<exec_depend>autoracer_bringup</exec_depend>" in BRINGUP_PACKAGE_SOURCE

    for token in (
        'DeclareLaunchArgument("localization_map_path")',
        'DeclareLaunchArgument("course_path")',
        'DeclareLaunchArgument("max_speed_mps")',
        'DeclareLaunchArgument("departure_speed_mps")',
        '"departure_speed_mps": departure_speed_mps',
        'name="CM_LOCALIZATION_CROP_BOX_PARAM_PATH"',
        '"launch_lidar": "true"',
        '"launch_imu": "true"',
        '"launch_g90": gnss_enabled',
        '"launch_g90_driver": gnss_enabled',
        '"launch_g90_corrections": gnss_enabled',
        'executable="manual_initial_pose_bridge"',
        'EqualsSubstitution(localization_mode, "ndt_only")',
        '"g90_param_file": g90_param_file',
        '"telemetry_only": "false"',
        '"maximum_command_speed_mps": max_speed_mps',
        '"use_sim_time": "false"',
        '"system_run_mode": "online"',
        '"vehicle_param_file": vehicle_param_file',
        '"vehicle_info_param_file": vehicle_info_param_file',
        '"gate_param_file": gate_param_file',
        '"race_runtime.param.yaml"',
        '_launch_file("autoracer_bringup", "race.launch.py")',
    ):
        assert token in RACE_LAUNCH_SOURCE

    # Resolve the actual operating profile rather than inspecting menu code.
    from autoracer.routes import driving_plan
    plan = driving_plan(REPOSITORY_ROOT, dict(map="rc_campus_long_route_v1", vehicle="rc",
                                             localization="ndt_gnss_fusion", avoidance="off"))
    assert plan["profile"] == document["active_profile_id"]
    assert plan["envelope"]["max_speed_mps"] == operating["maximum_speed_mps"]
    assert plan["envelope"]["departure_speed_mps"] == operating["departure_speed_mps"]
    assert plan["checks"] and all(value is True for value in plan["checks"].values())
    assert not plan["execution_authorized"]

    for removed in ("offline_race_plan()", "select_localization_mode()", "select_autonomy_asset()",
                    "select_avoidance_mode()", "select_driving_profile()", "select_runtime_speed()",
                    "prepare_runtime_speed_profile()", "race_launch_arguments()", "RC_AUTONOMY_AUTHORIZED",
                    "RC_AUTONOMY_MAX_SPEED", "请选择运行方案：", "请输入本次最高速度"):
        assert removed not in RC_ENTRY_SOURCE
    assert "formal runtime accepts only active_profile_id" in SPEED_PROFILE_SOURCE
    assert "ACTIVE_APPROVED_PRODUCT_PROFILE" in SPEED_PROFILE_SOURCE
    assert "AUTONOMY_READY_TIMEOUT_SEC" not in RC_ENTRY_SOURCE
    assert "RC_AUTONOMY_READY_TIMEOUT_SEC" not in RC_ENTRY_SOURCE
    assert "floor1_mapping_101" not in RACE_LAUNCH_SOURCE
    assert "floor1_mapping_101" not in RC_ENTRY_SOURCE
    assert "stage4-bench" not in RC_ENTRY_SOURCE


def test_runtime_observer_uses_the_live_state_and_diagnostics_contract():
    for token in (
        '"/system/race_runtime/state"',
        '"/diagnostics"',
        "DiagnosticArray",
        'G90_CORRECTION_HARDWARE_ID = "G90-COM2"',
        'values["rtcm_freshness_sec"]',
        'values.get("last_rtcm_age_sec", "unknown")',
        '"g90_correction_hard_failure"',
        'G90_CORRECTION_STARTING = "G90 correction relay is starting"',
        "time.monotonic()",
        "g90_correction_snapshot",
        "ReliabilityPolicy.RELIABLE",
        "DurabilityPolicy.TRANSIENT_LOCAL",
        "STATE_FIELDS",
        "os.replace",
        "output_path.unlink(missing_ok=True)",
    ):
        assert token in RUNTIME_STATE_WATCH_SOURCE


def test_localization_mode_machine_names_and_gnss_port_requirements_are_exact():
    from autoracer.common import Invalid
    from autoracer.operations import LOCALIZATION
    from autoracer.routes import MODES, driving_plan

    assert MODES == ("ndt_only", "ndt_gnss_init", "ndt_gnss_fusion")
    assert set(LOCALIZATION) == set(MODES) and len(set(LOCALIZATION.values())) == len(MODES)
    for invalid in ("", "NDT_ONLY", "ndt"):
        with pytest.raises(Invalid):
            driving_plan(REPOSITORY_ROOT, dict(map="rc_campus_long_route_v1", vehicle="rc",
                                               localization=invalid, avoidance="off"))

    # Inspect only synthetic device numbers, never opening the paths.
    for mode in MODES:
        result = run_adapter(r"""
CHASSIS_DEVICE=/dev/null
IMU_DEVICE=/dev/zero
G90_DEVICE=/missing
G90_COM2_DEVICE=/missing
validate_drive_ports "$1"
""", mode)
        assert (result.returncode == 0) == (mode == "ndt_only")
        if mode != "ndt_only":
            assert "/missing" in result.stderr
        duplicate = run_adapter(r"""
CHASSIS_DEVICE=/dev/null
IMU_DEVICE=/dev/null
validate_drive_ports "$1"
""", mode)
        assert duplicate.returncode != 0 and "驾驶串口绑定重复" in duplicate.stderr


def test_manual_yaw_window_and_start_remaps_are_scoped_to_ndt_only():
    import math
    from launch import LaunchContext
    from launch.actions import GroupAction
    from launch_ros.actions import SetParameter, SetRemap

    spec = importlib.util.spec_from_file_location("rc_manual_launch_test", PACKAGE_ROOT / "launch/race.launch.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    for mode in ("ndt_only", "ndt_gnss_init", "ndt_gnss_fusion"):
        context = LaunchContext()
        context.launch_configurations["localization_mode"] = mode
        description = module.generate_launch_description()
        context.launch_configurations["avoidance_mode"] = "off"
        group = next(action for action in description.entities if isinstance(action, GroupAction))
        # Execute only parameter/remap actions, never a node or an included launch.
        for action in group.get_sub_entities():
            if isinstance(action, (SetParameter, SetRemap)) and action.condition.evaluate(context):
                action.execute(context)
        params = dict(context.launch_configurations.get("global_params", []))
        remaps = dict(context.launch_configurations.get("ros_remaps", []))
        if mode == "ndt_only":
            assert params["initial_pose_estimation.yaw_search_range_rad"] == math.radians(30.0)
            assert remaps["/autoracer/race/start"] == "/autoracer/race/core_start"
            assert remaps["/system/race_runtime/state"] == "/system/race_runtime/core_state"
        else:
            assert params == {}
            assert remaps == {}


def test_runtime_state_watch_ages_the_last_g90_snapshot_against_relay_deadline():
    module = _load_runtime_state_watch()
    values = {
        "worker_alive": "true",
        "serial_open": "true",
        "caster_connected": "true",
        "rtcm_fresh": "true",
        "credential_expired": "false",
        "rtcm_freshness_sec": "5.000",
        "last_rtcm_age_sec": "0.750",
        "last_error": "none",
    }

    fresh = module.g90_correction_snapshot(
        values,
        "Fresh RTCM is being written to G90 COM2",
        elapsed_sec=4.240,
    )
    assert fresh["g90_correction_seen"] is True
    assert fresh["g90_correction_ready"] is True
    assert fresh["g90_correction_hard_failure"] is False
    assert fresh["g90_correction_rtcm_fresh"] is True

    stale = module.g90_correction_snapshot(
        values,
        "Fresh RTCM is being written to G90 COM2",
        elapsed_sec=4.260,
    )
    assert stale["g90_correction_seen"] is True
    assert stale["g90_correction_ready"] is False
    assert stale["g90_correction_hard_failure"] is False
    assert stale["g90_correction_rtcm_fresh"] is False
    assert "waiting for fresh RTCM" in stale["g90_correction_message"]

    starting_values = dict(values)
    starting_values.update(
        {
            "serial_open": "false",
            "caster_connected": "false",
            "rtcm_fresh": "false",
            "last_rtcm_age_sec": "unknown",
            "last_error": "none",
        }
    )
    starting = module.g90_correction_snapshot(
        starting_values,
        "G90 COM2 is not open",
        elapsed_sec=0.0,
    )
    assert starting["g90_correction_ready"] is False
    assert starting["g90_correction_hard_failure"] is False
    assert starting["g90_correction_message"] == module.G90_CORRECTION_STARTING

    failed_values = dict(starting_values)
    failed_values["last_error"] = "serial_open_failed"
    failed = module.g90_correction_snapshot(
        failed_values,
        "G90 COM2 is not open",
        elapsed_sec=0.0,
    )
    assert failed["g90_correction_ready"] is False
    assert failed["g90_correction_hard_failure"] is True
    assert failed["g90_correction_message"] == "G90 COM2 is not open"


def test_rc_entry_rate_probe_is_limited_to_stateful_chassis_feedback():
    probe_start = RC_ENTRY_SOURCE.index("observe_rate()")
    probe_end = RC_ENTRY_SOURCE.index("observe_field()")
    probe = RC_ENTRY_SOURCE[probe_start:probe_end]

    assert 'RATE_WAIT_SEC="${RC_RATE_WAIT_SEC:-8}"' in RC_ENTRY_SOURCE
    assert 'timeout "${RATE_WAIT_SEC}s"' in probe
    assert "env PYTHONUNBUFFERED=1" in probe
    assert 'ros2 topic hz --window 200 --wall-time "${topic}"' in probe
    assert "awk '/average rate:/ {print; exit}'" in probe
    assert 'sleep "${RATE_WAIT_SEC}"' not in probe

    lidar = RC_ENTRY_SOURCE[
        RC_ENTRY_SOURCE.index("test_lidar()"):RC_ENTRY_SOURCE.index("test_imu()")
    ]
    imu = RC_ENTRY_SOURCE[
        RC_ENTRY_SOURCE.index("test_imu()"):RC_ENTRY_SOURCE.index("g90_state_name()")
    ]
    g90 = RC_ENTRY_SOURCE[
        RC_ENTRY_SOURCE.index("test_g90()"):RC_ENTRY_SOURCE.index(
            "telemetry_authorized()"
        )
    ]
    for stateless_check in (lidar, imu, g90):
        assert "observe_rate" not in stateless_check
        assert "ros2 topic hz" not in stateless_check
    assert "observe_rate /vehicle/status/velocity_status" in RC_ENTRY_SOURCE

    field_start = RC_ENTRY_SOURCE.index("observe_field()")
    field_end = RC_ENTRY_SOURCE.index("observe_positive_field()")
    field_probe = RC_ENTRY_SOURCE[field_start:field_end]
    assert 'topic_type="$(ros2 topic type "${topic}"' in field_probe
    assert (
        'ros2 topic echo --no-daemon "${topic}" "${topic_type}" \\\n'
        '        --once --field "${field}"'
    ) in field_probe


def test_rc_entry_uses_coherent_samples_for_stateless_sensor_checks():
    for token in (
        "capture_topic_sample()",
        'ros2 topic echo --no-daemon "${topic}" "${topic_type}" --once',
        "validate_lidar_snapshot()",
        "validate_imu_snapshot()",
        "observe_g90_raw_sample()",
        "read_g90_receiver_snapshot()",
        "G90 adapter diagnostics",
    ):
        assert token in RC_ENTRY_SOURCE

    lidar = RC_ENTRY_SOURCE[
        RC_ENTRY_SOURCE.index("test_lidar()"):RC_ENTRY_SOURCE.index("test_imu()")
    ]
    imu = RC_ENTRY_SOURCE[
        RC_ENTRY_SOURCE.index("test_imu()"):RC_ENTRY_SOURCE.index("g90_state_name()")
    ]
    assert lidar.count("capture_topic_sample") == 2
    assert imu.count("capture_topic_sample") == 2
    for field in ("header", "width", "height", "point_step", "row_step"):
        assert f"observe_field /sensing/lidar/concatenated/pointcloud {field}" not in lidar
    for field in (
        "header",
        "angular_velocity",
        "linear_acceleration",
        "angular_velocity_covariance",
    ):
        assert f"observe_field /sensing/imu/imu_data {field}" not in imu


def test_rc_entry_is_concise_by_default_and_has_one_explicit_verbose_mode():
    result = run_adapter("""
if is_verbose; then exit 10; fi
verbose_ok hidden
VERBOSE=1
verbose_ok shown
""")
    assert result.returncode == 0, result.stderr
    assert "shown" in result.stdout and "hidden" not in result.stdout
    for token in (
        "LiDAR：raw",
        "IMU：raw",
        "底盘：反馈",
        "设备链路 4/4 正常",
    ):
        assert token in RC_ENTRY_SOURCE
    assert "RC_VERBOSE" not in RC_ENTRY_SOURCE
    assert 'verbose_ok "${topic} (${topic_type})"' in RC_ENTRY_SOURCE
    assert 'verbose_ok "${topic}: ${rate}"' in RC_ENTRY_SOURCE


def test_rc_entry_uses_g90_snapshots_and_separates_link_from_position():
    probe_start = RC_ENTRY_SOURCE.index("observe_g90_raw_sample()")
    probe_end = RC_ENTRY_SOURCE.index("telemetry_authorized()")
    probe = RC_ENTRY_SOURCE[probe_start:probe_end]

    for token in (
        '[[ "${G90_QUALITY}" =~ ^(4|5)$ ]]',
        '[[ "${G90_THS_MODE}" == "A" ]]',
        '[[ "${G90_RECEIVER_FIX_USABLE}" == "true" ]]',
        'G90_HEADING_SOURCE="unknown"',
        'G90_GST_STATE="完整"',
        "G90_POSITION_READY=1",
        "observe_g90_raw_sample()",
        "read_g90_receiver_snapshot()",
        "observe_g90_fix_sample()",
        'capture_topic_sample /g90/fix "${capture}" false',
        "item.hardware_id == 'G90'",
        'values.get("last_gga_age_sec", "unknown")',
        'values.get("gst_age_sec", "unknown")',
        'values.get("heading_age_sec", "unknown")',
        "frame_id: gnss_link",
        "COM1/COM2、raw NMEA、fix 和 diagnostics 正常",
        "定位未就绪",
    ):
        assert token in probe
    assert "nmea_sentence_count" not in probe
    assert "latest_nmea_sentence" not in probe
    assert probe.count('capture_topic_sample /g90/fix "${capture}" false') == 1
    for field in (
        "header",
        "status",
        "latitude",
        "longitude",
        "position_covariance",
    ):
        assert f"observe_field /g90/fix {field}" not in probe


def test_rc_sensing_is_sensor_only():
    forbidden = (
        "autoracer_bringup",
        "autoracer_control",
        "localization",
        "map_loader",
        "race.launch",
        "vehicle_cmd",
        "chassis",
    )
    for token in forbidden:
        assert token not in SENSING_SOURCE


def test_lidar_configuration_matches_confirmed_c32_connection_and_axis_mode():
    params = _yaml(PACKAGE_ROOT / "config" / "rc" / "lidar.param.yaml")[
        "/cx/lslidar_driver_node"
    ]["ros__parameters"]
    assert params["device_ip"] == "192.168.1.200"
    assert params["msop_port"] == 2368
    assert params["difop_port"] == 2369
    assert params["frame_id"] == "lidar_top"
    assert params["topic_name"] == "/sensing/lidar/raw/pointcloud"
    assert params["coordinate_opt"] is True
    assert params["pcl_type"] is False


def test_c32_raw_frames_are_reliable_until_normalization():
    assert "raw_qos.reliable().durability_volatile()" in ADAPTER_NODE_SOURCE
    assert '"output", rclcpp::SensorDataQoS()' in ADAPTER_NODE_SOURCE


def test_imu_uses_stable_overridable_usb_identity():
    assert "/dev/serial/by-id/" in SENSING_SOURCE
    assert "0003-if00-port0" in SENSING_SOURCE
    assert 'LaunchConfiguration("imu_device")' in SENSING_SOURCE
    assert "serial_port" not in IMU_CONFIG_SOURCE
    for unstable_name in ("/dev/ttyUSB", "/dev/ttyCH343", "/dev/wheeltec_"):
        assert unstable_name not in SENSING_SOURCE


def test_imu_publishes_native_measurement_without_refusion():
    params = _yaml(PACKAGE_ROOT / "config" / "rc" / "imu.param.yaml")[
        "IMU_publisher"
    ]["ros__parameters"]
    assert params["baud_rate"] == 115200
    assert params["frame_id"] == "imu_link"
    assert params["imu_topic"] == "/sensing/imu/raw/imu_data"
    assert params["imu_switch"] is True
    assert all(
        params[name] is False
        for name in (
            "euler_switch",
            "magnetic_switch",
            "temperature_switch",
            "pressure_switch",
        )
    )
    assert "madgwick" not in (
        SENSING_SOURCE + IMU_CONFIG_SOURCE + IMU_ADAPTER_NODE_SOURCE
    ).lower()


def test_imu_qos_and_unknown_gyro_covariance_are_normalized_at_platform_boundary():
    assert '("input", "/sensing/imu/raw/imu_data")' in SENSING_SOURCE
    assert '("output", "/sensing/imu/imu_data")' in SENSING_SOURCE
    assert "input_qos.best_effort().durability_volatile()" in IMU_ADAPTER_NODE_SOURCE
    assert "output_qos.reliable().durability_volatile()" in IMU_ADAPTER_NODE_SOURCE
    params = _yaml(PACKAGE_ROOT / "config" / "rc" / "imu.param.yaml")[
        "imu_qos_adapter"
    ]["ros__parameters"]
    assert params["fallback_angular_velocity_stddev_radps"] == 0.02
    assert "parameters=[ParameterFile(imu_param_file" in SENSING_SOURCE
    assert "auto output = *message" in IMU_ADAPTER_NODE_SOURCE
    assert "normalize_angular_velocity_covariance" in IMU_ADAPTER_NODE_SOURCE
    assert "publisher_->publish(output)" in IMU_ADAPTER_NODE_SOURCE
    for measurement in ("angular_velocity.x", "angular_velocity.y", "angular_velocity.z"):
        assert measurement + " =" not in IMU_ADAPTER_NODE_SOURCE


def test_static_sensor_transforms_are_unique_and_match_confirmed_measurements():
    transforms = _yaml(
        RC_ROOT / "autoracer_rc_description" / "config" / "sensor_extrinsics.yaml"
    )["transforms"]
    assert len(transforms) == 3
    assert len({item["child"] for item in transforms}) == 3
    by_child = {item["child"]: item for item in transforms}

    assert by_child["lidar_top"]["parent"] == "base_link"
    assert by_child["lidar_top"]["translation"] == {
        "x": 0.280,
        "y": 0.0,
        "z": 0.3465,
    }
    assert by_child["imu_link"]["parent"] == "base_link"
    assert by_child["imu_link"]["translation"] == {
        "x": 0.200,
        "y": 0.0,
        "z": 0.240,
    }
    assert by_child["gnss_link"]["parent"] == "base_link"
    assert by_child["gnss_link"]["translation"] == {
        "x": 0.280,
        "y": 0.140,
        "z": 0.240,
    }
    for transform in transforms:
        assert transform["rotation_rpy"] == {"roll": 0.0, "pitch": 0.0, "yaw": 0.0}


def test_menu_and_preflight_apply_identical_asset_contract():
    from autoracer.operations import field_options
    from autoracer.routes import catalog, inspect_route
    from scripts.lib.rc.assets import inspect_pair

    g90 = PACKAGE_ROOT / "config/rc/g90.param.yaml"
    visible = catalog(REPOSITORY_ROOT)
    assert {"rc_indoor01_run02_lio_loop_v2_1", "rc_campus_long_route_v1"} <= set(visible)
    for mid in visible:
        folder = REPOSITORY_ROOT / "maps" / mid
        course = REPOSITORY_ROOT / "courses" / mid / "course.csv"
        options = field_options(REPOSITORY_ROOT, "rc", mid)
        route = inspect_route(REPOSITORY_ROOT, mid)
        if route["map_mismatches"]:
            assert options["blockers"]
            with pytest.raises(ValueError):
                inspect_pair(folder, course, g90)
            continue
        projector, offset, speed, count, length = inspect_pair(folder, course, g90).split("\t")
        assert options["localization"] == route["map_modes"] and not options["blockers"]
        assert float(length) == pytest.approx(route["shape"]["length_m"])
        assert int(count) > 1 and 0 < float(speed) <= route["course_speed_mps"]
        if projector == "Local":
            assert offset == "N/A" and options["localization"] == ["ndt_only"]


def test_rc_preflight_rejects_wrong_heading_and_external_paths(tmp_path):
    from autoracer.common import Invalid
    from autoracer.routes import inspect_route
    from scripts.lib.rc.assets import inspect_pair

    mid = "rc_campus_long_route_v1"
    folder = REPOSITORY_ROOT / "maps" / mid
    course = REPOSITORY_ROOT / "courses" / mid / "course.csv"
    incorrect = tmp_path / "g90.yaml"
    incorrect.write_text("/g90/g90_nmea_adapter:\n  ros__parameters:\n    heading_mount_offset_deg: -31\n")
    with pytest.raises(ValueError, match="地图航向补偿与 G90 运行参数不一致"):
        inspect_pair(folder, course, incorrect)
    foreign = tmp_path / mid
    foreign.symlink_to(folder, target_is_directory=True)
    with pytest.raises(ValueError, match="不允许符号链接"):
        inspect_pair(foreign, course, PACKAGE_ROOT / "config/rc/g90.param.yaml")
    with pytest.raises(Invalid):
        inspect_route(REPOSITORY_ROOT, str(foreign))


def test_stopped_requires_fresh_and_matching_chassis_feedback():
    watch = _load_runtime_state_watch()
    limits = _yaml(PACKAGE_ROOT / "config/rc/race_runtime.param.yaml")["race_runtime_manager"]["ros__parameters"]
    state = dict(state="FINISHED", control_mode=4, gear=1, engaged=False, control_enabled=False,
                 stamp=99.97, fresh_until=10.1)
    feedback = dict(velocity=(0.0, 99.98, 9.98), gear=(1, 99.95, 9.95), control_mode=(4, 99.95, 9.95))
    evidence = watch.stop_feedback(state, feedback, limits, 10, 100)
    assert evidence["velocity"] == 0.0
    assert (evidence["oldest_received"], evidence["latest_received"]) == (9.95, 9.98)
    assert watch.stop_feedback(dict(state, state="FAULT"), feedback, limits, 10, 100)
    assert not watch.stop_feedback(dict(state, engaged=True), feedback, limits, 10, 100)
    assert not watch.stop_feedback(dict(state, control_enabled=True), feedback, limits, 10, 100)
    for key in feedback:
        changed = feedback.copy()
        value, stamp, received = changed.pop(key)
        assert not watch.stop_feedback(state, changed, limits, 10, 100)
        for replacement in ((value, 97, received), (value, stamp, 0), (value, 101, received), (3, stamp, received)):
            changed[key] = replacement
            assert not watch.stop_feedback(state, changed, limits, 10, 100)
        for receipt, key_name in ((9.91, "oldest_received"), (9.99, "latest_received")):
            changed[key] = value, stamp, receipt
            assert watch.stop_feedback(state, changed, limits, 10, 100)[key_name] == receipt


@pytest.mark.parametrize("received,expected", [
    (9.90, (9.90, 9.98)), (9.96, (9.95, 9.98)), (9.99, (9.95, 9.99)),
    (9.5, None), (10.1, None),
])
def test_stop_snapshot_includes_runtime_receipt_and_never_renews_it(tmp_path, monkeypatch, received, expected):
    import json
    from types import SimpleNamespace

    watch = _load_runtime_state_watch()
    state = dict(state="FINISHED", gear=1, control_mode=4, engaged=False, control_enabled=False, stamp=99.97)
    output = tmp_path / "snapshot.json"
    fixture = SimpleNamespace(
        _received=received, _runtime_snapshot=state,
        _feedback=dict(velocity=(0., 99.98, 9.98), gear=(1, 99.96, 9.96), control_mode=(4, 99.95, 9.95)),
        _limits=dict(stop_speed_mps=.1, velocity_status_timeout_sec=1.75, vehicle_status_timeout_sec=.25),
        _correction_receipt_monotonic=None, _correction_values=None, _correction_message="",
        _last_payload=None, _temporary_path=tmp_path / "pending", _output_path=output,
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=100_000_000_000)))
    for now in (10., 10.01):
        monkeypatch.setattr(watch, "time", SimpleNamespace(monotonic=lambda: now))
        watch.RuntimeStateWatch._publish_snapshot(fixture)
        evidence = json.loads(output.read_text())["stop_evidence"]
        if expected is None:
            assert evidence is None
        else:
            assert (evidence["oldest_received"], evidence["latest_received"]) == expected


@pytest.mark.parametrize("response,expected", [
    ("std_srvs.srv.Trigger_Response(success=True, message='accepted')", "accepted"),
    ("waiting for service to become available...\nrequester: making request: "
     "std_srvs.srv.Trigger_Request()\n\nresponse:\nstd_srvs.srv.Trigger_Response(success=True, message='')", "accepted"),
    ("std_srvs.srv.Trigger_Response(success=False, message='expected success=True')", "rejected"),
    ("std_srvs.srv.Trigger_Response(success=False, message='RC_MANUAL_START_NOT_READY: busy')", "manual_wait"),
    ("std_srvs.srv.Trigger_Response(success=False, message='error RC_MANUAL_START_NOT_READY: busy')", "rejected"),
    ("success=False, message='expected success=True'", "rejected"),
    ("success=False, message='RC_MANUAL_START_NOT_READY: busy'", "manual_wait"),
    ("success=True", None),
    ("message='success=True'", None),
    ("std_srvs.srv.Trigger_Response(success=True, message='ok', success=False)", None),
    ("std_srvs.srv.Trigger_Response(success=True, message='ok')\n"
     "std_srvs.srv.Trigger_Response(success=False, message='failed')", None),
    ("std_srvs.srv.Trigger_Response(success=False, message='failed')\n"
     "std_srvs.srv.Trigger_Response(success=True, message='ok')", None),
])
def test_trigger_uses_single_typed_success_field(response, expected):
    from autoracer.common import Invalid
    from autoracer.rc_runtime import trigger_response

    if expected is None:
        with pytest.raises(Invalid):
            trigger_response(response)
    else:
        assert trigger_response(response) == expected


@pytest.mark.parametrize("mode,action,expected", [
    ("ndt_only", "start", 3), ("ndt_only", "stop", 1), ("ndt_gnss_init", "start", 1),
    ("ndt_gnss_fusion", "start", 1),
])
def test_only_manual_start_can_retry_initialization(mode, action, expected, tmp_path, monkeypatch):
    from autoracer.rc_runtime import RuntimeIO

    io = RuntimeIO({"request": {"localization": mode}}, tmp_path, lease=-1)
    monkeypatch.setattr(io, "alive", lambda role: True)
    calls = []

    def response(args, **kwargs):
        assert args == ["ros2", "service", "call", "/autoracer/race/" + action, "std_srvs/srv/Trigger", "{}"]
        assert kwargs["timeout"] > 0
        calls.append(action)
        if len(calls) == 1:
            return subprocess.CompletedProcess(args, 0, stdout=b"success=False, message='RC_MANUAL_START_NOT_READY: busy'")
        if len(calls) == 2:
            return subprocess.CompletedProcess(args, 0, stdout=b"success=False, message='real failure'")
        raise subprocess.TimeoutExpired(args, kwargs["timeout"])

    monkeypatch.setattr(subprocess, "run", response)
    assert io.service(action) == expected
    assert io.service(action) == 1
    assert io.service(action) == 2
    assert len(calls) == 3


def test_operator_reads_only_complete_current_watcher_snapshot(monkeypatch, tmp_path):
    from autoracer.rc_runtime import RuntimeIO

    io = RuntimeIO({"request": {"localization": "ndt_only"}}, tmp_path, lease=-1)
    io.directory.mkdir()
    monkeypatch.setattr(io, "watcher_alive", lambda: True)
    assert io.snapshot() is None
    for bad in (b'{', b'["IDLE"]', b'{"ready":true}\n{"ready":false}', b'{"state":"IDLE"}' + b" " * 65536):
        io.watch.write_bytes(bad)
        assert io.snapshot() is None
    io.watch.write_text('{"state":"IDLE"}\n')
    assert io.snapshot() == {"state": "IDLE"}
    monkeypatch.setattr(io, "watcher_alive", lambda: False)
    assert io.snapshot() is None
    old = io.watch.rename(tmp_path / "other-session.json")
    io.watch.symlink_to(old)
    monkeypatch.setattr(io, "watcher_alive", lambda: True)
    assert io.snapshot() is None
