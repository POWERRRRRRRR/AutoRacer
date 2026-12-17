"""Run the same repository checks in the working tree and the clean source archive."""
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch

from autoracer import plan5, vehicles
from autoracer.common import Invalid
from autoracer.integration import provenance
from autoracer.routes import catalog, inspect_route
from scripts.pack_plan5 import pack
from tests.delivery import FILES, ROOT


class Repository(unittest.TestCase):
    def test_import_does_not_require_upstream_refs(self):
        with patch("subprocess.run", side_effect=AssertionError("unexpected external command")):
            status = provenance(ROOT)
        self.assertEqual(status["imported_files"], 446)
        self.assertEqual(status["hooke"]["wheelbase_m"], 1.9)
        for flag in ("auto_start", "ndt_health_disabled", "chained_timeout"):
            self.assertFalse(status["hooke"][flag], flag)
        impl = (ROOT / vehicles.HOOKE / "hooke2_interface/src/hooke2_interface/hooke2_interface.cpp").read_text()
        for method in ("publishCommands", "publishCan"):
            body = impl.split("void Hooke2Interface::" + method + "()", 1)[1].split("\n}", 1)[0]
            self.assertIn("cached_command_age_.expired(", body)
            self.assertIn("allow_command_path(", body)
        self.assertNotIn("std::thread", impl)
        self.assertNotIn("Request::AUTONOMOUS_STEER_ONLY", impl)
        self.assertNotIn("Request::AUTONOMOUS_VELOCITY_ONLY", impl)
        manual = impl.split("Request::MANUAL", 1)[1].split("return;", 1)[0]
        self.assertIn("disable_auto_mode_ = true", manual)
        header = (ROOT / vehicles.HOOKE / "hooke2_interface/include/hooke2_interface/hooke2_interface.hpp").read_text()
        self.assertIn("bool disable_auto_mode_ = true", header)
        self.assertFalse(status["execution_authorized"])
        self.assertTrue(status["blockers"])
        retired = {
            "scripts/autoracer_rc.sh", "scripts/autoracer_rc_viewer.sh",
            "scripts/request_autonomous_mode.sh", "scripts/hooke2_autoware_control_smoke_test.sh",
            "scripts/hooke2_can_test.sh", "scripts/hooke2_control_can_test.sh", "scripts/check_sensor_status.sh",
            "scripts/run_map_rviz.sh", "scripts/run_lidar_rviz.sh",
            "src/platform/rc/autoracer_rc_bringup/config/rc/driving_profiles_racing_simulation.yaml",
            vehicles.PARAM + "controller.param.yaml", vehicles.PARAM + "vehicle_cmd_gate.param.yaml",
        }
        retired.update(vehicles.HOOKE + "/" + name for name in (
            "hooke2_description/config/vehicle_info.param.yaml", "hooke2_interface/config/hooke2.param.yaml",
            "hooke2_interface/tools/__init__.py", "hooke2_interface/tools/vehicle_interface_test_script.py",
            "can_driver/launch/can_driver_node.launch.xml", "can_driver/launch/can_driver_node_socket.launch.xml",
            "can_driver/launch/can_driver_node_socket_can1.launch.xml", "can_driver/can_client/CMakeLists.txt",
        ))
        client = vehicles.HOOKE + "/can_driver/can_client/"
        vendor = {p for p in status["removed_since_import"]
                  if p.startswith(tuple(client + d for d in ("esd/", "innodisk/", "kvaser/", "third_lib/")))}
        self.assertEqual(len(vendor), 50)
        self.assertEqual(set(status["removed_since_import"]), retired | vendor)
        self.assertFalse((retired | vendor).intersection(FILES))
        self.assertIn(client + "socket/socket_can_client.hpp", FILES)

    def test_vehicle_models_need_only_their_own_configuration(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            for name in (vehicles.RC_PROFILE, vehicles.PARAM + "vehicle_info.param.yaml"):
                path = root / name
                path.parent.mkdir(parents=True)
                path.write_bytes((ROOT / name).read_bytes())
            self.assertEqual(vehicles.route_models(root), vehicles.route_models(ROOT))
            path.write_bytes(path.read_bytes() + b"    wheel_base: 2.0\n")
            with self.assertRaises(Invalid):
                vehicles.hooke_model(root)

    def test_private_rc_library_and_unique_functions(self):
        import re

        entry = (ROOT / "scripts/lib/rc/adapter.bash").read_text()
        modules = re.findall(r'^source "\$\{PRODUCT_ROOT\}/(scripts/lib/rc/[a-z_]+\.bash)"$', entry, re.M)
        self.assertEqual(sorted(modules), [x for x in FILES if x.startswith("scripts/lib/rc/") and x.endswith(".bash") and not x.endswith("/adapter.bash")])
        functions = set()
        for name in ["scripts/lib/rc/adapter.bash", *modules]:
            subprocess.run(["bash", "-n", str(ROOT / name)], check=True)
            for symbol in re.findall(r"^([a-z_0-9]+)\(\) \{", (ROOT / name).read_text(), re.M):
                self.assertNotIn(symbol, functions, name)
                functions.add(symbol)
        result = subprocess.run(["bash", str(ROOT / "scripts/lib/rc/adapter.bash"), "start", "autonomy"],
                                capture_output=True, stdin=subprocess.DEVNULL, timeout=5,
                                env=dict(PATH="/usr/bin:/bin", LANG="C.UTF-8", RC_DRY_RUN="1"))
        self.assertEqual(result.returncode, 2)
        self.assertNotIn(b"ros2 launch", result.stdout + result.stderr)

    def test_source_is_self_contained(self):
        for name in FILES:
            path = ROOT / name
            self.assertFalse(path.is_symlink(), name)
            self.assertFalse(name.startswith(("data/", "maps/", "install/", "build/", "vendor_ws/")))
            if path.suffix == ".md":
                continue
            text = path.read_bytes()
            if name.startswith(("src/", "scripts/", "tools/")):
                self.assertNotRegex(text, rb"\bautoracer_hooke\b", name)
            for legacy in ("rc-" + "workspace", "rc-" + "autotune", "rc-" + "mapping",
                           ".staging/" + "unified-", "staging/" + "unified-"):
                self.assertNotIn(legacy.encode(), text, name)
        for name in ("src/core/autoracer_planning/package.xml", "scripts/lib/rc/adapter.bash",
                     "src/platform/hooke2/hooke2_interface/package.xml", "simulation/plan5/project/run_carmaker.sh"):
            self.assertIn(name, FILES)

    def test_plan5_rebuild_without_a_checkout(self):
        with tempfile.TemporaryDirectory() as tmp:
            target = Path(tmp) / "deployment"
            self.assertEqual(pack(target), plan5.BUNDLE)
            self.assertTrue((target / "product/scripts/lib/workspace.bash").is_file())
            self.assertTrue((target / "project/tools/evaluate_tm99_race_contract.py").is_file())
            self.assertTrue((target / "product" / vehicles.HOOKE /
                             "can_driver/launch/can_driver_node_socket_can0.launch.xml").is_file())
            with patch.object(plan5, "RELEASE", target):
                self.assertTrue(plan5.verified())
                self.assertFalse(plan5.verified(runtime=True))
                backend = target / "project/run_carmaker.sh"
                self.assertTrue(os.access(backend, os.X_OK))
                for tree in ("src", "scripts", "dependencies"):
                    deployed = target / "product" / tree
                    for path in deployed.rglob("*"):
                        if path.is_file():
                            original = ROOT / path.relative_to(target / "product")
                            self.assertEqual(path.read_bytes(), original.read_bytes(), original)
                extra = target / "product/src/stale.py"
                extra.touch()
                self.assertFalse(plan5.verified())
                extra.unlink()
                backend.chmod(0o600)
                self.assertFalse(plan5.verified())
                backend.chmod(0o700)
                backend.unlink()
                self.assertFalse(plan5.verified())

    def test_plan5_rejects_experiments_and_independent_controllers_before_copy(self):
        # Start from a complete, otherwise buildable tree. Testing only a partial
        # fixture can hide a permissive packer behind an unrelated missing file.
        with tempfile.TemporaryDirectory() as tmp:
            fixture = Path(tmp) / "fixture"
            identity = pack(fixture)
            root = fixture / "product"
            sim = root / "simulation/plan5"
            sim.mkdir(parents=True)
            for name in ("host", "project"):
                (fixture / name).rename(sim / name)
            (fixture / "autoracer").rename(root / "autoracer")
            with patch("scripts.pack_plan5.ROOT", root):
                self.assertEqual(pack(Path(tmp) / "control"), identity)
                for path in (
                    sim / "project/tools/tm99_plan5_release_cleanup_v1.py",
                    sim / "project/config/cross_scene_ekf_3d_v1.param.yaml",
                    sim / "project/tools/unregistered_experiment.py",
                    sim / "host/drive",
                    root / vehicles.HOOKE / "hooke2_interface/tools/vehicle_interface_test_script.py",
                    root / vehicles.HOOKE / "can_driver/launch/can_driver_node_socket_can1.launch.xml",
                    root / vehicles.HOOKE / "can_driver/can_client/third_lib/kvaser_can/include/canlib.h",
                    root / "src/core/autoracer_control/launch/drive.launch.py",
                ):
                    with self.subTest(path=path.relative_to(root)):
                        path.parent.mkdir(parents=True, exist_ok=True)
                        path.write_text("unexpected input\n")
                        with self.assertRaisesRegex(ValueError, "undeclared"):
                            pack(Path(tmp) / "rejected")
                        self.assertFalse((Path(tmp) / "rejected").exists())
                        path.unlink()
                (sim / "project/run_tm99_plan5.sh").unlink()
                with self.assertRaisesRegex(ValueError, "missing"):
                    pack(Path(tmp) / "incomplete")

    def test_plan5_binds_workspace_to_the_supplied_release(self):
        import runpy

        with tempfile.TemporaryDirectory() as tmp:
            release = Path(tmp) / "release"
            pack(release)
            product = release / "product"
            session = runpy.run_path(str(release / "host/session.py"))
            with patch.dict(os.environ, {"PATH": "/usr/bin:/bin", "AUTORACER_PROFILE": "rc"}, clear=True):
                env = session["session_environment"](release)

            def select(**overrides):
                return subprocess.run(["bash", "-eu", "-c", """
                    source scripts/lib/workspace.bash
                    autoracer_select_workspace "$PWD" "$AUTORACER_PROFILE"
                    autoracer_select_workspace "$PWD" "$AUTORACER_PROFILE"
                    [[ "$AUTORACER_PRODUCT_WS" == "$PWD" && -z "$AUTORACER_COMMON_WS" &&
                       "$AUTORACER_VENDOR_WS" == "$PWD/vendor_ws" ]]
                """], cwd=product, env={**env, **overrides}, stdin=subprocess.DEVNULL,
                    capture_output=True, text=True, timeout=5)

            result = select()
            self.assertEqual(result.returncode, 0, result.stderr)
            other = Path(tmp) / "other"
            (other / "product").mkdir(parents=True)
            (other / "source.sha256").write_bytes((release / "source.sha256").read_bytes())
            self.assertNotEqual(select(AUTORACER_SIMULATION_RELEASE=str(other)).returncode, 0)
            self.assertNotEqual(select(AUTORACER_SIMULATION_RELEASE="").returncode, 0)
            (product / "AutoRacer").touch()
            self.assertNotEqual(select().returncode, 0)
            (product / "AutoRacer").unlink()
            (release / "source.sha256").unlink()
            self.assertNotEqual(select().returncode, 0)

    def test_plan5_runtime_separates_external_assets_from_deployed_scripts(self):
        from autoracer.common import digest

        with tempfile.TemporaryDirectory() as tmp:
            release = Path(tmp) / "release"
            identity = pack(release)
            for item in plan5.RUNTIME:
                path = release / item
                if item.endswith("linux64"):
                    path.touch(mode=0o700)
                else:
                    path.mkdir(parents=True, exist_ok=True)
            project = release / "project"
            (project / "Data/Config").mkdir()
            (project / "Data/Config/VehicleInfo.param.yaml").write_text("external asset")
            product = release / "product"
            (product / "maps" / plan5.MAP).mkdir()
            route = product / "courses" / plan5.COURSE
            route.mkdir()
            (route / "road_extents.csv").write_bytes(b"road")
            egg = product / "install/autoracer_safety/lib/python3.10/site-packages/autoracer-safety.egg-link"
            egg.parent.mkdir(parents=True)
            egg.write_text("/opt/ipg/carmaker/linux64-15.1/autoracer_hooke/build/autoracer_safety\n")
            hooke = "autoracer_hooke2_bringup"
            runtime = "autoracer_safety/autoracer_safety/race_runtime_manager.py"
            for link, original in (
                (product / "build" / runtime, product / "src/core" / runtime),
                (product / "install" / hooke / "share" / hooke / "launch/race.launch.py",
                 product / vehicles.HOOKE / hooke / "launch/race.launch.py"),
            ):
                link.parent.mkdir(parents=True)
                link.symlink_to(original)
            # Check the actual runtime verifier against a synthetic filesystem.
            # No installed ROS or simulator process is needed.
            with patch.object(plan5, "ROAD_SHA", digest(b"road")):
                self.assertTrue(plan5.verified(release, identity, runtime=True))
                for name in ("config/override.param.yaml", "run_override.sh", "drive"):
                    with self.subTest(extra=name):
                        extra = project / name
                        extra.touch(mode=0o700)
                        self.assertFalse(plan5.verified(release, identity, runtime=True))
                        extra.unlink()
                        self.assertTrue(plan5.verified(release, identity, runtime=True))

    def test_foreign_ros_overlay_rejected_before_setup(self):
        for name, value in (("AUTORACER_PRODUCT_ROOT", "/other/product"),
                            ("AMENT_PREFIX_PATH", "/other/install/autoracer_planning"),
                            ("PYTHONPATH", "/other/install/autoracer_control/lib/python")):
            with self.subTest(name=name):
                result = subprocess.run(
                    ["bash", "-c", "source scripts/ros_env.sh"], cwd=ROOT,
                    env={"PATH": "/usr/bin:/bin", name: value},
                    capture_output=True, text=True,
                )
                self.assertEqual(result.returncode, 1)
                self.assertIn("Foreign product", result.stderr)

    def test_rc_setup_failure_is_not_cached_inside_condition(self):
        with tempfile.TemporaryDirectory() as tmp:
            (Path(tmp) / "setup.bash").write_text("return 7\n")
            result = subprocess.run(["bash", "-c", """
                source scripts/lib/rc/adapter.bash
                AUTORACER_PRODUCT_ROOT="$HOME"
                if ensure_environment; then exit 11; fi
                [[ "$ENV_READY" == 0 ]]
                unset AUTORACER_PRODUCT_ROOT
                ROS_DISTRO_NAME=autoracer-missing-setup
                if ensure_environment; then exit 12; fi
                [[ "$ENV_READY" == 0 ]]
                if _autoracer_source_setup "$HOME/setup.bash" fixture; then exit 13; fi
                [[ $- == *u* ]]
            """], cwd=ROOT, env=dict(PATH="/usr/bin:/bin", HOME=tmp), capture_output=True,
                text=True, stdin=subprocess.DEVNULL, timeout=5)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertIn("Foreign product", result.stderr)
            self.assertIn("Missing ROS setup", result.stderr)

    def test_rc_drive_checks_only_selected_serial_bindings(self):
        # Only stat standard Unix pseudo-devices. No serial port, launch or ROS setup.
        with tempfile.TemporaryDirectory() as tmp:
            (Path(tmp) / "alias").symlink_to("/dev/null")
            (Path(tmp) / "file").touch()
            result = subprocess.run(["bash", "-c", """
                source scripts/lib/rc/adapter.bash
                AUTONOMY_LOCALIZATION_MODE=ndt_only
                CHASSIS_DEVICE=/dev/null
                IMU_DEVICE="$HOME/file"
                if validate_drive_ports "$AUTONOMY_LOCALIZATION_MODE"; then exit 11; fi
                RC_DRY_RUN=1 validate_drive_ports "$AUTONOMY_LOCALIZATION_MODE"
                IMU_DEVICE="$HOME/alias"
                if validate_drive_ports "$AUTONOMY_LOCALIZATION_MODE"; then exit 12; fi
                IMU_DEVICE=/dev/zero
                G90_DEVICE=/dev/full
                G90_COM2_DEVICE="$HOME/alias"
                validate_drive_ports "$AUTONOMY_LOCALIZATION_MODE"
                AUTONOMY_LOCALIZATION_MODE=ndt_gnss_fusion
                if validate_drive_ports "$AUTONOMY_LOCALIZATION_MODE"; then exit 13; fi
                G90_COM2_DEVICE=/dev/urandom
                validate_drive_ports "$AUTONOMY_LOCALIZATION_MODE"
            """], cwd=ROOT, env=dict(PATH="/usr/bin:/bin", HOME=tmp), capture_output=True,
                text=True, stdin=subprocess.DEVNULL, timeout=5)
            self.assertEqual(result.returncode, 0, result.stderr)

    def test_no_fallback_when_data_missing(self):
        with tempfile.TemporaryDirectory() as tmp:
            self.assertEqual(catalog(tmp), [])
            with self.assertRaises(Invalid):
                inspect_route(tmp, "rc_campus_long_route_v1")
