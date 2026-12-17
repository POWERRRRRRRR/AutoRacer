from pathlib import Path
from tempfile import TemporaryDirectory
import subprocess
import unittest
from unittest.mock import patch

from autoracer import operations, source
from autoracer.common import Invalid, digest, parse
from autoracer.console import tm99_plan


class Operations(unittest.TestCase):
    def test_single_registration_drives_menu_and_plan_without_field_authority(self):
        from unittest.mock import Mock
        from autoracer import console, mission, vehicles

        request = dict(environment="vehicle", vehicle="fixture", map="example",
                       localization="ndt_only", avoidance="off")
        model = dict(wheel_base_m=.4, max_steering_tire_angle_rad=.45)
        spec = vehicles.VehicleSpec("测试底盘", lambda root: model)
        consumer = Mock()
        entry = mission.Adapter("vehicle", "fixture",
                                lambda root, item: mission.seal(dict(environment="vehicle", **item), model, {}),
                                consumer, spec)
        before = vehicles.route_models(source.ROOT)
        with patch.dict(mission.ADAPTERS, mission.registry(entry)):
            installed = operations.system_state()["vehicles"]["fixture"]
            self.assertEqual(installed["model"], model)
            self.assertFalse(installed["field_authorized"])
            screening = dict(models={"fixture": dict(**model, feasible=True)},
                             map_mismatches=[], map_modes=["ndt_only"])
            with patch("autoracer.console.catalog", return_value=["example"]), \
                    patch("autoracer.operations.inspect_route", return_value=screening), \
                    patch("builtins.input", side_effect=["3", "1", "1", "1"]), patch("builtins.print") as output:
                menu = console.field_plan()
            self.assertIn("测试底盘", str(output.call_args_list))
            self.assertEqual(menu, mission.resolve(request))
            self.assertFalse(menu["execution_authorized"])
            self.assertEqual(mission.execute(menu, dry_run=True)["status"], "verified")
            with self.assertRaisesRegex(Invalid, "未接入现场"):
                mission.execute(menu, operator=lambda *_: True)
            consumer.assert_not_called()
        self.assertEqual(vehicles.route_models(source.ROOT), before)
        self.assertNotIn("fixture", vehicles.vehicle_specs())
        with self.assertRaises(Invalid):
            mission.resolve(request)

    def test_capture_without_commit(self):
        with TemporaryDirectory() as name:
            root = Path(name)
            (root / "src").mkdir()
            (root / "src/node.py").write_text("v = 1")
            (root / "private.dat").write_text("private")
            first = source.capture(root, root)
            with patch.dict("os.environ", {"GIT_DIR": "/no-such-checkout"}):
                subprocess.run(["git", "init", "--quiet", str(root)], check=True,
                               env={"PATH": "/usr/bin:/bin", "HOME": name})
                second = source.capture(root, root)
            self.assertIsNone(second["head"])
            self.assertEqual(second["status"], "no_commit")
            index = (root / "product_sources.json").read_bytes()
            self.assertEqual(list(parse(index)), ["src/node.py"])
            self.assertEqual(first["source_sha256"], digest(index))
            self.assertEqual(first["source_sha256"], second["source_sha256"])
            (root / "src/node.py").write_text("v = 2")
            self.assertNotEqual(first["source_sha256"], source.capture(root, root)["source_sha256"])
            (root / "src/link.py").symlink_to(root / "private.dat")
            with self.assertRaises(Invalid):
                source.capture(root, root)

    def test_source_index_and_launchers(self):
        files = source.index(source.ROOT)
        self.assertTrue({"AutoRacer", "autoracer/source.py", "autoracer/mission.py", "scripts/lib/rc/adapter.bash"} <= files.keys())
        self.assertFalse(any(k.startswith(("maps/", "data/", "dist/", ".git/")) for k in files))

    def test_simulation_plan(self):
        pick = tm99_plan("fusion", "cap15", "full")
        self.assertFalse(pick["execution_authorized"])
        self.assertEqual(pick["limit_mps"], 15)
        self.assertNotEqual(pick["plan_sha256"], tm99_plan("fusion", "cap15", "smoke")["plan_sha256"])
        with self.assertRaises(Invalid):
            operations.simulation_plan(dict(**pick["config"], command="test"))

    def test_blockers_are_vehicle_specific(self):
        models = {"rc": dict(feasible=True), "hooke2": dict(feasible=False, required_rad=.6,
                                                             max_steering_tire_angle_rad=.488)}
        data = dict(models=models, map_mismatches=[], map_modes=["ndt_only"])
        self.assertFalse(operations.route_options(data, "rc", "example")["blockers"])
        self.assertIn("转角", operations.route_options(data, "hooke2", "example")["blockers"][0])
        data["map_mismatches"].append("sha256")
        self.assertTrue(operations.route_options(data, "rc", "example")["blockers"])

    def test_completed_run_is_not_qualification(self):
        from autoracer.tm99 import CHECKS
        n = len(CHECKS)
        config = tm99_plan("fusion", "cap15", "full")["config"]
        item = dict(managed=dict(config=config, exit=0, status="passed"), session="test",
                    sha256="a" * 64, progress_m=104, course_m=105, stopped=True, faults=0,
                    failed_checks=[], runtime="PASS", contract="PASS",
                    metrics=dict(heading_p95_deg=3., physical_margin_m=.20, steady_speed_max_mps=1.,
                                 tracking_heading_max_deg=8., speed_peak_mps=15.5, localization_p95_m=1.,
                                 tracking_p95_m=.5, apply_age_p95_s=.05))
        self.assertEqual(operations.diagnostic(item, n, n)["outcome"], "passed")
        self.assertEqual(operations.diagnostic(item, n-1, n)["outcome"], "incomplete")
        item["metrics"]["speed_peak_mps"] = 15.500001
        with self.assertRaises(Invalid):
            operations.diagnostic(item, n, n)
        item.update(contract="FAIL", failed_checks=["physical_road_margin", "heading_error_p95",
                                                   "course_tracking_heading_error_max", "speed_bounded"])
        item["metrics"].update(physical_margin_m=.11, steady_speed_max_mps=.85, heading_p95_deg=3.1,
                               tracking_heading_max_deg=8.04, speed_peak_mps=15.819)
        report = operations.diagnostic(item, n, n)
        self.assertEqual(report["outcome"], "rejected")
        self.assertEqual(report["passed_checks"], n - 4)
        self.assertEqual(report["measured"]["speed_peak_mps"], 15.819)
        clearance = dict(extent_m=2., half_width_m=.9, heading_sweep_m=.2, toward_edge_m=.79, margin_m=.11)
        location = {"min_physical_road_margin": 13.5}
        detail = operations.diagnostic(dict(item, extrema_m=location, clearance=clearance), n, n)
        self.assertEqual(detail["extrema_m"], location)
        with self.assertRaises(Invalid):
            operations.diagnostic(dict(item, clearance=dict(clearance, extent_m=3)), n, n)
        with self.assertRaises(Invalid):
            operations.diagnostic(dict(item, failed_checks=item["failed_checks"] * 2), n, n)
        for metric, expected in dict(physical_margin_m=-.09, steady_speed_max_mps=.15, heading_p95_deg=-.1,
                                     tracking_heading_max_deg=-.04, speed_peak_mps=-.319).items():
            self.assertAlmostEqual(report["headroom"][metric], expected)
        config["scope"] = "smoke"
        report = operations.diagnostic(item, n, n)
        self.assertEqual((report["outcome"], report["headroom"]), ("smoke", {}))
        self.assertIsNone(report["passed_checks"])
        from autoracer import console
        with (patch("autoracer.console.choose", return_value="report"),
              patch("autoracer.operations.coverage", return_value=dict(launcher="1" * 64, reports=[report, detail])),
              patch("autoracer.simulation.Manager.handle", side_effect=AssertionError("unexpected network request")),
              patch("builtins.print") as printer):
            console.simulator()
            text = str(printer.call_args_list)
            for term in ("无完整全程评分", "最小余量位置 13.500 m", "15.819 m/s", "未通过"):
                self.assertIn(term, text)
        with TemporaryDirectory() as tmp:
            state = operations.coverage(Path(tmp), [dict(managed={"launcher": "old"})])
            self.assertFalse(state["robustness_verified"])
            self.assertEqual(state["reports"], [])

    def test_interactive_authority_is_not_inherited(self):
        from autoracer.console import supervised
        with patch("autoracer.console.sys.stdin.isatty", return_value=False), \
                patch("autoracer.rc.subprocess.run") as run:
            with self.assertRaises(Invalid):
                supervised("rc", "check devices")
            run.assert_not_called()

    def test_job_client_cannot_invoke_vehicle_or_simulator(self):
        from autoracer.jobs import request
        for op in ("rc/start", "sim/start", "sim/stop", "status", "jobs/../sim/start"):
            with self.assertRaises(Invalid):
                request(op, {})

    def test_avoidance_requires_bound_publication(self):
        from autoracer.episode import recorded_avoidance
        from autoracer.common import canonical
        doc = dict(map_id="fixture")
        self.assertIsNone(recorded_avoidance(None, doc, set()))
        doc["avoidance_mode"] = "shadow"
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            folder = "manifests/config_snapshot/maps/fixture/"
            (root / folder).mkdir(parents=True)
            release, contract = folder + "release_manifest.json", folder + "indoor_perception.json"
            proof = {release, contract}
            (root / contract).write_bytes(b"{}")
            (root / release).write_bytes(canonical(dict(
                map_id="fixture", status="PASS", publication_status="PUBLISHED",
                perception_contract_sha256=digest(b"{}"))))
            self.assertEqual(recorded_avoidance(root, doc, proof), "shadow")
            with self.assertRaises(Invalid):
                recorded_avoidance(root, doc, {release})
            (root / contract).write_bytes(b"{ }")
            with self.assertRaises(Invalid):
                recorded_avoidance(root, doc, proof)


class VehicleQualification(unittest.TestCase):
    def test_offline_readiness_distinguishes_declarations_from_installed_hardware(self):
        from autoracer import integration

        with patch("subprocess.run", side_effect=AssertionError("unexpected process")):
            data = integration.provenance(source.ROOT)
        gaps, hooke = data["vehicle_gaps"], data["hooke"]
        self.assertEqual(hooke["template_limits_mps"], dict(interface=5., launch_default=100.,
                                                           nominal=100., on_transition=100.))
        self.assertEqual(hooke["timeouts_ms"], dict(runtime_control=200., interface_command=1000.))
        self.assertFalse(hooke["timeout_chain_verified"])
        self.assertFalse(gaps["execution_authorized"])
        self.assertFalse(gaps["rc"]["firmware_attested"])
        self.assertIn("firmware_identity_unverified", gaps["rc"]["blockers"])
        self.assertIn("speed_limit_templates_not_aligned", gaps["hooke2"]["blockers"])
        self.assertNotIn("speed_limit_templates_not_aligned", gaps["rc"]["blockers"])
        self.assertAlmostEqual(gaps["hooke2"]["minimum_radius_m"], 3.579355, places=5)
        for key in ("rc", "hooke2"):
            item = gaps[key]
            self.assertIn("no_motion_authorization", item["blockers"])
            self.assertTrue(item["next_checks"])
            self.assertEqual([row["map"] for row in item["routes"]], integration.catalog(source.ROOT))
            for row in item["routes"]:
                self.assertEqual("steering_geometry" in row["blockers"], row["steering_margin_rad"] < 0)
                self.assertGreaterEqual(row["peak_s_m"], 0)
            if not item["routes"]:
                self.assertIn("local_route_assets_missing", item["blockers"])

    def test_hooke_templates_reject_ambiguous_or_invalid_scalars(self):
        from autoracer import integration, vehicles

        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            for name in (vehicles.PARAM + "vehicle_info.param.yaml", vehicles.PARAM + "race_runtime.param.yaml",
                         "src/core/autoracer_safety/config/race/vehicle_cmd_gate.safe.param.yaml", vehicles.PARAM + "hooke2.param.yaml",
                         vehicles.HOOKE + "/hooke2_interface/src/hooke2_interface/hooke2_interface.cpp",
                         vehicles.HOOKE + "/autoracer_hooke2_bringup/launch/race.launch.py"):
                (root / name).parent.mkdir(parents=True, exist_ok=True)
                (root / name).write_bytes((source.ROOT / name).read_bytes())
            gate = root / "src/core/autoracer_safety/config/race/vehicle_cmd_gate.safe.param.yaml"
            gate.write_text(gate.read_text().replace("vel_lim: 100.0", "vel_lim: 5.0"))
            self.assertEqual(integration.hooke_diagnostics(root)["template_limits_mps"]["nominal"], 5.)
            self.assertFalse(integration.hooke_diagnostics(root)["template_limits_aligned"])
            settings = root / vehicles.PARAM / "hooke2.param.yaml"
            original = settings.read_text()
            for bad in ("0", "-1", ".nan", "1000\n    command_timeout_ms: 300"):
                settings.write_text(original.replace("command_timeout_ms: 1000", "command_timeout_ms: " + bad))
                with self.assertRaises(Invalid):
                    integration.hooke_diagnostics(root)

    def test_rc_history_cannot_supply_hooke_calibration_or_firmware_evidence(self):
        from autoracer import integration

        meta = dict(map_id="test", firmware_declared="0" * 40, profile="old", instance=None, use="check_window")
        assets = dict(session_csv="fixture", current_matches_snapshot=True, readbacks={"controller": "match"},
                      geometry=dict(peak_curvature_per_m=.05, required_rad=.03, limit_rad=.349, nominal_feasible=True))
        with (patch.object(integration, "audit", return_value=meta),
              patch.object(integration, "inspect_assets", return_value=assets),
              patch.object(integration, "checked_document", return_value={"profile": {}})):
            result = integration.readiness(source.ROOT, source.ROOT)
        self.assertFalse(result["execution_authorized"])
        self.assertIn("firmware_contract_mismatch", result["rc"]["blockers"])
        self.assertIn("recorded_profile_mismatch", result["rc"]["blockers"])
        self.assertIn("parameter_readback_incomplete", result["rc"]["blockers"])
        self.assertNotIn("steering_geometry", result["hooke2"]["blockers"])
        self.assertIn("reference_transform_unverified", result["hooke2"]["blockers"])
        self.assertIn("hooke_calibration_missing", result["hooke2"]["blockers"])
        self.assertNotIn("firmware_contract_mismatch", result["hooke2"]["blockers"])
