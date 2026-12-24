"""Tests for the behavior at the operator boundary, independent of a web server."""
from pathlib import Path
import subprocess
import unittest
from unittest.mock import Mock, patch

from autoracer.common import Invalid, parse
from autoracer.source import ROOT


class Missions(unittest.TestCase):
    def test_rc_plan_binds_selected_services_and_shared_sources(self):
        from autoracer import mission, source
        from tests.test_headless import product_copy

        def preview(name="rc-indoor-v2-1", **overrides):
            request = dict(mission.named(name), **overrides)
            # Freeze the materialized values so only a source change can affect this comparison.
            actual = dict(profile=request.pop("profile"), envelope={"max_speed_mps": 0.5})
            request.pop("environment")
            return mission.vehicle_plan(root, request, actual)["plan_sha256"]

        with product_copy() as root:
            before = preview()
            off, shadow = preview(avoidance="off"), preview(avoidance="shadow")
            campus = preview("rc-campus")
            complete = source.index(root)
            adapter = "src/platform/rc/autoracer_rc_adapter/autoracer_rc_adapter/"
            config = "src/platform/rc/autoracer_rc_bringup/config/rc/"
            independent = ("autoracer/plan5.py", "scripts/autoracer_rc_recording.sh",
                           "tools/mapping/mapping_core.py", "autoracer/simulation.py",
                           "autoracer/replay.py", "courses/rc_indoor01_run02_lio_loop_v2/course.csv",
                           config + "manual_model.yaml")
            for name in independent:
                with (root / name).open("ab") as stream:
                    stream.write(b"\n")
            changed = source.index(root)
            self.assertEqual({name for name in complete if changed[name] != complete[name]}, set(independent))
            self.assertEqual(before, preview())
            for name in ("scripts/ros_env.sh", "scripts/lib/vendor.py", "scripts/lib/rc/ports.bash",
                         "scripts/lib/rc/readback.py", "scripts/autoracer_rc_runtime_state_watch.py",
                         "scripts/autoracer_rc_run_recording.py", "scripts/autoracer_rc_speed_profile.py",
                         "dependencies/patches/mpc_dynamic_prediction_coordinate.patch",
                         "src/core/autoracer_safety/autoracer_safety/race_runtime_manager.py",
                         config + "vehicle_cmd_gate.param.yaml", config + "driving_profiles.yaml",
                         "courses/rc_indoor01_run02_lio_loop_v2_1/course.csv",
                         adapter + "avoidance_node.py", adapter + "g90_adapter_node.py",
                         "scripts/lib/rc/viewer.py"):
                with self.subTest(name=name):
                    path = root / name
                    original = path.read_bytes()
                    path.write_bytes(original + b"\n")
                    if name.endswith("g90_adapter_node.py"):
                        self.assertEqual(before, preview())
                        self.assertNotEqual(campus, preview("rc-campus"))
                    else:
                        self.assertNotEqual(before, preview())
                    if name.endswith("avoidance_node.py"):
                        self.assertEqual(off, preview(avoidance="off"))
                        self.assertNotEqual(shadow, preview(avoidance="shadow"))
                    if name.endswith("viewer.py"):
                        self.assertEqual(campus, preview("rc-campus"))
                    path.write_bytes(original)
            self.assertEqual(before, preview())
            initializer = root / "scripts/lib/rc/__init__.py"
            initializer.write_text("# new code at import time\n")
            self.assertNotEqual(before, preview())
            initializer.unlink()
            (root / (adapter + "indoor_perception.py")).unlink()
            self.assertEqual(off, preview(avoidance="off"))
            with self.assertRaises(Invalid):
                preview()
            ports = root / "scripts/lib/rc/ports.bash"
            ports.unlink()
            with self.assertRaises(Invalid):
                preview(avoidance="off")
            ports.symlink_to("console.bash")
            with self.assertRaises(Invalid):
                preview(avoidance="off")

    def test_replay_preflight_rejects_unsealed_and_fault_as_scoring(self):
        from autoracer import mission
        from tests.verify import CASES
        for index, actions in [(2, ("variants", "chain", "straight", "replay")), (1, ("straight", "replay"))]:
            for action in actions:
                with self.subTest(index=index, action=action), self.assertRaises(Invalid):
                    mission.resolve(dict(environment="replay", episode=CASES[index][0], action=action))

    def test_shortcuts_and_queue_cannot_bypass_mission(self):
        from autoracer.__main__ import main
        from autoracer.studio import Experiments
        from autoracer.common import file_hash
        from tests.verify import CASES
        episode = ROOT / "data/episodes" / CASES[0][0]
        worker = Mock(root=ROOT, inputs=episode.parent)
        with patch("autoracer.mission.execute", side_effect=RuntimeError("mission sentinel")):
            for name in ("replay", "chain", "variants"):
                with self.subTest(action=name), self.assertRaisesRegex(RuntimeError, "mission sentinel"):
                    main([name, str(episode)])
            with self.assertRaisesRegex(RuntimeError, "mission sentinel"):
                Experiments.compute(worker, dict(action="straight", episode=episode.name,
                    manifest=file_hash(episode / "manifests/session_manifest.json")))

    def test_no_parallel_entry(self):
        self.assertFalse((ROOT / "scripts/autoracer_rc.sh").exists())
        for file in (ROOT / "scripts/lib/rc").glob("*.bash"):
            self.assertNotIn("RC_AUTONOMY_AUTHORIZED", file.read_text())

    def test_config_cli(self):
        config = ROOT / "missions/tm99.json"
        result = subprocess.run([ROOT / "AutoRacer", "plan", "--config", config], cwd="/tmp",
                                capture_output=True, timeout=15)
        self.assertEqual(result.returncode, 0, result.stderr)
        plan = parse(result.stdout)
        self.assertEqual(plan["request"], parse(config.read_bytes()))
        self.assertFalse(plan["execution_authorized"])
        for flags in (["run", "--dry-run", "--expect", "0" * 64], ["plan", "--vehicle", "rc"]):
            rejected = subprocess.run([ROOT / "AutoRacer", *flags, "--config", config], cwd="/tmp",
                                      capture_output=True, timeout=15)
            self.assertEqual(rejected.returncode, 2)
            self.assertTrue(parse(rejected.stderr)["error"])

    def test_plan_equivalence_and_refusal(self):
        from autoracer import mission, operations
        item = mission.load(ROOT / "missions/tm99.json")
        preview = mission.resolve(item)
        config = {key: value for key, value in item.items() if key != "environment"}
        self.assertEqual(operations.simulation_plan(config), preview)
        manager = Mock()
        mission.execute(preview, manager=manager, ticket="a" * 32)
        manager.handle.assert_called_once_with("start", dict(config=config, ticket="a" * 32))
        manager.reset_mock()
        with patch("autoracer.simulation.verify_local") as check:
            self.assertEqual(mission.execute(preview, dry_run=True)["status"], "verified")
            check.assert_called_once()
        with patch("autoracer.simulation.BINDING", ROOT / "missing-sim"), self.assertRaises(Invalid):
            mission.execute(preview, dry_run=True, manager=manager)
        for bad in (dict(item, control="duplicate"), dict(item, vehicle="rc"), dict(item, environment="unknown"),
                    dict(item, authorization="true"), dict(item, profile="unregistered")):
            with self.assertRaises(Invalid):
                mission.resolve(bad)
        with self.assertRaises(Invalid):
            mission.execute(dict(preview, limit_mps=99), manager=manager)
        # Re-signing modified fields cannot bypass fresh resolution against current inputs.
        forged = dict(preview, limit_mps=99)
        from autoracer.common import canonical, digest
        del forged["plan_sha256"]
        forged["plan_sha256"] = digest(canonical(forged))
        with self.assertRaises(Invalid):
            mission.execute(forged, manager=manager)
        manager.handle.assert_not_called()

    def test_registration_and_removal(self):
        from autoracer import mission
        before = mission.resolve(mission.load(ROOT / "missions/tm99.json"))
        request = {"environment": "vehicle", "vehicle": "fixture"}
        test = mission.Adapter("vehicle", "fixture", lambda root, data: mission.seal(
            request, dict(model=data["vehicle"]), {}), Mock(return_value="fixture"))
        with self.assertRaises(Invalid):
            mission.registry(test, test)
        with patch.dict(mission.ADAPTERS, mission.registry(test)):
            plan = mission.resolve(request)
            self.assertEqual(mission.execute(plan), "fixture")
            test.consume.assert_called_once_with(ROOT, plan)
        with self.assertRaises(Invalid):
            mission.resolve(request)
        self.assertEqual(before, mission.resolve(before["request"]))

    def test_disallow_replay_path_and_vehicle_injection(self):
        from autoracer import mission, rc
        with self.assertRaises(Invalid):
            parse(b'{"map":"one","map":"two"}')
        for bad in ("../outside", "/dev/null", ""):
            with self.assertRaises(Invalid):
                mission.resolve(dict(environment="replay", episode=bad, action="variants"))
        with patch("subprocess.run") as run:
            for key in rc.OVERRIDES:
                with self.assertRaises(Invalid):
                    rc.check_environment({key: "1"})
            for command in ("start autonomy", "plan", "check lidar; exit"):
                with self.assertRaises(Invalid):
                    rc.maintenance("rc", command, lambda *_: True)
            run.assert_not_called()

    def test_no_shell_driving_or_separate_viewer(self):
        from autoracer import rc
        self.assertFalse((ROOT / "scripts/autoracer_rc_viewer.sh").exists())
        library = ROOT / "scripts/lib/rc"
        for old in ("session", "supervision", "observation", "selection", "recording", "display"):
            self.assertFalse((library / (old + ".bash")).exists())
        for path in library.glob("*.bash"):
            for token in ("start_autonomy_session", "/autoracer/race/start", "autoracer_rc_bringup race.launch.py"):
                self.assertNotIn(token, path.read_text(), path)
        self.assertEqual({k.split()[0] for k in rc.ACTIONS}, {"check", "record", "field-test"})
        with patch("autoracer.rc.sys.stdin.isatty", return_value=False), self.assertRaises(Invalid):
            rc._operator("rc", lambda *_: True)
