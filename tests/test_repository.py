"""Run the same repository checks in the working tree and the clean source archive."""
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch

from autoracer import vehicles
from autoracer.common import Invalid
from autoracer.integration import provenance
from autoracer.routes import catalog, inspect_route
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
                     "src/platform/hooke2/hooke2_interface/package.xml"):
            self.assertIn(name, FILES)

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


class SeparateSimulator(unittest.TestCase):
    def test_vehicle_archive_has_driver_and_no_engine(self):
        import ast
        for name in FILES:
            self.assertFalse(name.startswith(("platforms/", "simulation/", "scripts/pack_plan5",
                                              "scripts/stage_plan5", "tests/test_pix")), name)
            if not name.endswith(".py"):
                continue
            for node in ast.walk(ast.parse((ROOT / name).read_bytes())):
                imports = ([n.name for n in node.names] if isinstance(node, ast.Import) else
                           [node.module] if isinstance(node, ast.ImportFrom) and not node.level else [])
                self.assertFalse(any((n or "").split(".")[0] in ("platforms", "simulation", "carla")
                                     for n in imports), name)
        from autoracer import plan5
        from tests.delivery import check_profile
        check_profile(FILES)
        standard = "src/core/autoracer_planning/autoracer_planning/fixed_course.py"
        with self.assertRaisesRegex(Invalid, "standard"):
            check_profile(set(FILES) - {standard})
        for name in plan5.PIX_FILES:
            self.assertEqual(name in FILES, plan5.PIX_EXPERIMENT)
            with self.assertRaisesRegex(Invalid, "PIX"):
                check_profile(set(FILES) ^ {name})

    def test_pix_never_falls_back_to_a_previous_installation(self):
        from autoracer import plan5, simulation
        with patch.object(simulation, "installed") as installed, patch("subprocess.call") as execute:
            if plan5.PIX_EXPERIMENT:
                installed.return_value = ROOT
                simulation.run_external(["pix", "prepare"])
                execute.assert_called_once_with(simulation.external_command(ROOT, ["pix", "prepare"]), cwd=ROOT)
                execute.reset_mock()
                installed.reset_mock()
            with patch.object(plan5, "PIX_EXPERIMENT", False):
                with self.assertRaisesRegex(Invalid, "tm99-racing 产品包"):
                    simulation.run_external(["pix", "prepare"])
                installed.assert_not_called()
                execute.assert_not_called()

    def test_start_dispatches_only_the_installation_it_verified(self):
        from autoracer import simulation, plan5
        from autoracer.common import canonical
        config = {key: values[0] for key, values in plan5.CHOICES.items()}
        ticket = "1" * 32
        with tempfile.TemporaryDirectory() as tmp:
            roots = [Path(tmp) / name for name in ("checked", "changed")]
            for root in roots:
                (root / "autoracer").mkdir(parents=True)
                (root / "platforms/carmaker").mkdir(parents=True)
                (root / "autoracer/plan5.py").write_text(root.name)
                (root / "platforms/carmaker/manager.py").write_text("manager")
            reply = dict(ticket=ticket, config=config, launcher=plan5.BUNDLE)
            with (patch.object(simulation, "installed", side_effect=roots) as resolve,
                  patch.object(simulation, "SOCKET") as socket, patch("subprocess.run") as run):
                socket.is_socket.return_value = True
                run.side_effect = [
                    subprocess.CompletedProcess([], 0, stdout=canonical(dict(launcher=plan5.BUNDLE, passed=True))),
                    subprocess.CompletedProcess([], 0, stdout=canonical(reply)),
                ]
                self.assertEqual(simulation.request("start", ticket, config), reply)
                self.assertEqual(run.call_args_list[0].kwargs["cwd"], roots[0])
                self.assertTrue(run.call_args_list[1].kwargs["input"].startswith(b"checked\nmanager\n"))
                resolve.assert_called_once_with()

    def test_installation_cannot_inject_or_replace_driver(self):
        from autoracer import simulation
        from autoracer.common import canonical, digest
        from tests.delivery import snapshot
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            from io import BytesIO
            from zipfile import ZipFile
            product = snapshot()
            with ZipFile(BytesIO(product)) as archive:
                files = {item.filename: archive.read(item) for item in archive.infolist()}
                executables = {item.filename for item in archive.infolist() if item.external_attr >> 16 & 0o111}
            files.update({"platforms/carmaker/manager.py": b"# mock backend", "run.py": b"# mock CLI"})
            record = canonical(dict(schema=1, profile=simulation.plan5.PROFILE, product=digest(product),
                                    files={k: [digest(v), k in executables] for k, v in files.items()}))
            sha = digest(record)
            root = folder / sha
            for name, contents in files.items():
                (root / name).parent.mkdir(parents=True, exist_ok=True)
                (root / name).write_bytes(contents)
                if name in executables:
                    (root / name).chmod(0o700)
            (root / "release.json").write_bytes(record)
            with patch.object(simulation, "BINDING", folder / "binding"), patch("subprocess.call") as run:
                with self.assertRaises(Invalid):
                    simulation.run_external(["indoor"])
                with self.assertRaises(Invalid):
                    simulation.bind(root, "0" * 64)
                self.assertFalse(simulation.bind(root, sha)["execution_authorized"])
                self.assertEqual(simulation.installed(), root)
                (root / "extra.py").touch()
                with self.assertRaises(Invalid):
                    simulation.run_external(["indoor"])
                (root / "extra.py").unlink()
                (root / "run.py").write_text("raise SystemExit(1)")
                with self.assertRaises(Invalid):
                    simulation.run_external(["indoor"])
                run.assert_not_called()
