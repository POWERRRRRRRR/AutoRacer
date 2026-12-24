"""Local negative paths. No SSH, simulator license, ROS or device needed."""
from pathlib import Path
import json
import tempfile
import unittest
from unittest.mock import patch

from autoracer import plan5, routes, simulation, vehicles
from autoracer.common import Invalid, canonical

CONFIG = dict(vehicle="hooke2-pandar40", route="tm99-downhill", localization="fusion",
              profile="cap10", scope="smoke")
TICKET = "1" * 32


class IndoorDiagnosticsTests(unittest.TestCase):
    def test_hold_is_a_separate_plant_comparison_with_the_same_ros_inputs(self):
        from simulation.indoor import run
        from simulation.indoor.replay import trial_detail

        def capture(variant):
            with tempfile.TemporaryDirectory() as tmp, patch.object(run, "ROOT", Path(tmp)), \
                    patch.object(run, "SOCKET") as socket, patch.object(run, "FILES", {}), \
                    patch.object(run.field, "archived", return_value=({}, {}, 191.93)), \
                    patch.object(run, "inputs", return_value={}), \
                    patch.object(run, "process") as process, \
                    patch.object(run, "send") as send, patch.object(run, "receive") as receive, patch("sys.stderr"):
                socket.is_socket.return_value = True
                assets = Path(tmp) / run.ASSETS
                assets.mkdir(parents=True)
                for filename in ("Vehicle", "Tire"):
                    (assets / filename).touch()
                receive.side_effect = (b"PACKAGE autoracer-rc.abcdefgh", b"TRIAL trial-12345678",
                                       b"STATE 0 0 0 0 0 0 0 0 0 0", Invalid("end of fixture"))
                with self.assertRaisesRegex(Invalid, "end of fixture"):
                    run.run("wangu", "random", "5", None, variant, 17)
                report = json.loads(next((Path(tmp)/"dist/indoor").glob("*/report.json")).read_bytes())
                self.assertEqual(report["variant"], variant)
                self.assertFalse(report["passed"])
                self.assertEqual(report["outcome"], "incomplete")
                self.assertEqual("停车位置保持" in trial_detail(report), variant == "field-hold")
                self.assertNotIn("hypothetical_offset_m", report)
                return json.loads(send.call_args_list[0].args[1]), process.call_args_list[1].args[0]

        baseline, ros = capture("field-preview")
        comparison, other = capture("field-hold")
        self.assertEqual(ros, other)
        self.assertEqual(ros[-2:], ["field-preview", "17"])
        self.assertEqual(baseline, {"historical": b"rc-field-4.3".hex()})
        self.assertEqual(comparison, baseline | {"standstill": b"position".hex()})

    def test_field_matrix_has_four_full_trials_and_rejects_partial_or_unbound_runs(self):
        from simulation.indoor import run
        with tempfile.TemporaryDirectory() as tmp, patch.object(run, "ROOT", Path(tmp)), \
             patch.object(run, "run", return_value={"passed": False, "outcome": "no_departure"}) as trial, \
             patch("sys.stderr"):
            for args in (("v2_1", "clear", "stock", None, "field", 1),
                         ("site2", "wall", "stock", None, "field", 1),
                         ("all", "all", "stock", 20, "field", 1),
                         ("wangu", "random", "5", None, "field", 1),
                         ("site2", "clear", "5", None, "field-local", 1),
                         ("site2", "random", "5", None, "field-width", 1),
                         ("all", "random", "5", None, "field-width", 1),
                         ("all", "all", "stock", None, "restart", 1),
                         *(("all", "all", "stock", None, "field", n) for n in (-1, 2**32, True, 3.5))):
                with self.assertRaises(Invalid):
                    run.diagnose(*args)
            trial.assert_not_called()
            result = run.diagnose("all", "all", "stock", None, "field")
            self.assertEqual(result["runs"], 4)
            self.assertEqual({c.args for c in trial.call_args_list},
                             {(m, s, "stock", None, "field", 20261218)
                              for m in ("wangu", "site2") for s in ("clear", "random")})

    def test_historical_input_change_is_rejected_before_staging(self):
        from simulation.indoor import field_course as field
        from autoracer.common import file_hash

        root = Path(__file__).resolve().parents[1]
        if not all((root / field.directory(m)).is_dir() for m in field.EPISODES):
            self.skipTest("historical field archives absent in this checkout")
        for version, length in (("wangu", 191.93), ("site2", 996.69)):
            files, _, target = field.archived(root, version)
            self.assertAlmostEqual(target, length, places=2)
            for relative in files:
                if not relative.endswith(("resolved_profile.json", "release_manifest.json",
                                          "控制器.actual.params.yaml")):
                    continue
                def changed(path):
                    return "0" * 64 if path == root / relative else file_hash(path)
                with patch.object(field, "file_hash", side_effect=changed), self.assertRaises(Invalid):
                    field.archived(root, version)

    def test_field_scoring_needs_confirmation_and_each_individual_pass(self):
        from simulation.indoor.run import passed
        row = dict(variant="field", map="wangu", scene="clear", outcome="finished",
                   terminal="STOP_CONFIRMED", arrived=True, parked=True, end_s_m=191., target_m=191.93,
                   goal_error_m=.95, end_speed_mps=0., first_contact_s={}, held_at=None,
                   overspeed_s=0., peak_speed_mps=4.3, first_error=None, invalid_scans=0,
                   max_step_s=.08, perception="c32", emergency_clear=True, objects=[],
                   emergency_status_messages=3000, max_emergency_gap_ms=60.)
        self.assertTrue(passed(row))
        for change in (dict(outcome="held"), dict(end_s_m=.2), dict(goal_error_m=2.2),
                       dict(end_speed_mps=.02), dict(terminal="ACTIVE"), dict(arrived=False), dict(parked=False),
                       dict(peak_speed_mps=4.30001), dict(overspeed_s=.001),
                       dict(first_contact_s={"margin": 0.}), dict(first_error="STALE_GRID"),
                       dict(invalid_scans=1), dict(held_at=5.05), dict(max_step_s=.201),
                       dict(emergency_clear=False), dict(max_emergency_gap_ms=251.),
                       dict(emergency_status_messages=0), dict(perception="truth")):
            self.assertFalse(passed(row | change), change)
        items = [dict(id=k+1, s_m=11.+30*k, seen=2, passed=True, rejoined=True, gap_m=.11,
                      first_seen_s=5.+30*k, pass_s=11.+30*k, rejoin_s=14.+30*k) for k in range(6)]
        trial = row | dict(scene="random", objects=items, inserted_s=0.)
        self.assertTrue(passed(trial))
        self.assertFalse(passed(trial | dict(inserted_s=2.)))
        self.assertFalse(passed(trial | dict(objects=items[:-1])))
        for change in (dict(id=1), dict(s_m=1.), dict(seen=1), dict(passed=False),
                       dict(rejoined=False), dict(gap_m=None), dict(gap_m=.1),
                       dict(first_seen_s=165.), dict(rejoin_s=101.)):
            self.assertFalse(passed(trial | dict(objects=items[:-1] + [items[-1] | change])), change)

    def test_sampling_requires_order_finite_values_and_consistent_timing(self):
        from simulation.indoor.run import state
        row = b"STATE 1 .05 2 3 0 .43 .02 .1 .501 .001"
        self.assertEqual(state(row, 1)[-2:], [.501, .001])
        for bad in (row.replace(b"1 .05", b"0 .05"), row.replace(b".05", b".09"),
                    row.replace(b".43", b"nan"), row.replace(b".501", b".2"),
                    row.replace(b".001", b"-.001"), row + b" 1"):
            with self.assertRaises(Invalid):
                state(bad, 1)

    def test_diagnostic_requires_outcome_and_measured_clearance(self):
        from simulation.indoor.run import passed
        row = dict(scene="clear", outcome="reached", end_s_m=10., target_m=10,
                   first_contact_s={}, first_error=None, peak_speed_mps=.5, overspeed_s=0.)
        self.assertTrue(passed(row))
        for change in (dict(end_s_m=9.), dict(peak_speed_mps=.500001), dict(overspeed_s=.001),
                       dict(first_contact_s={"margin": 0.}), dict(first_error="STALE_FUSED"),
                       dict(outcome="fault"), dict(outcome="incomplete")):
            self.assertFalse(passed(row | change))
        side = row | dict(scene="side", inserted_s=1., bypass_seen=True, rejoined=True)
        self.assertTrue(passed(side))
        for field in ("rejoined", "inserted_s", "bypass_seen"):
            self.assertFalse(passed(side | {field: None}))
        for scene in ("wall", "center"):
            stop = row | dict(scene=scene, outcome="planned_stop", end_s_m=.7, inserted_s=2.,
                              end_speed_mps=0., min_stop_gap_m=.3)
            self.assertTrue(passed(stop))
            for change in (dict(outcome="fault"), dict(end_speed_mps=.02),
                           dict(min_stop_gap_m=.299), dict(inserted_s=None)):
                self.assertFalse(passed(stop | change))

    def test_no_remote_writes_on_unknown_user_or_invalid_selection(self):
        from simulation.carmaker.transport import BOOT
        from simulation.indoor import run
        from types import SimpleNamespace
        with patch("os.uname", return_value=SimpleNamespace(nodename="b1-4090")), \
             patch("os.getuid", return_value=1019), \
             patch("pwd.getpwuid", return_value=SimpleNamespace(pw_name="other")), \
             patch("tempfile.mkdtemp") as staging, self.assertRaises(SystemExit):
            exec(BOOT, {})
        staging.assert_not_called()
        with patch.object(Path, "is_socket", return_value=True), patch("subprocess.Popen") as ssh:
            for version, scene, window, variant in (("tm99", "wall", "3", "local"),
                                                    ("v2", "unknown", "5", "local"),
                                                    ("v2_1", "side", "5", "vehicle")):
                with self.assertRaises(Invalid):
                    run.run(version, scene, window, 10, variant)
            ssh.assert_not_called()

    def test_c32_diagnostics_need_confirmed_returns_and_a_complete_maneuver(self):
        from simulation.indoor.run import passed
        row = dict(perception="c32", invalid_scans=0, detections=2, scene="cone",
                   inserted_s=0., outcome="reached", end_s_m=20., target_m=20.,
                   first_contact_s={}, first_error=None, peak_speed_mps=.5, overspeed_s=0.,
                   bypass_seen=True, rejoined=True)
        self.assertTrue(passed(row))
        for change in (dict(invalid_scans=1), dict(detections=1), dict(rejoined=False),
                       dict(bypass_seen=False), dict(outcome="held"), dict(held_at=5.05),
                       dict(inserted_s=None)):
            self.assertFalse(passed(row | change))
        self.assertFalse(passed({"outcome": "no_departure"}))
        self.assertTrue(passed(row | dict(scene="clear", detections=0, inserted_s=None)))

    def test_three_map_matrix_has_fresh_trials_and_no_short_turns(self):
        from simulation.indoor import run
        with tempfile.TemporaryDirectory() as tmp, patch.object(run, "ROOT", Path(tmp)), \
             patch.object(run, "run", return_value={"passed": False, "outcome": "held"}) as trial, patch("sys.stderr"):
            with self.assertRaises(Invalid):
                run.diagnose("all", "all", "5", 10, "restart")
            trial.assert_not_called()
            group = run.diagnose("all", "all", "5", None, "restart")
            self.assertEqual((group["runs"], group["successes"], group["passed"]), (90, 0, False))
            self.assertEqual(len((Path(tmp) / group["evidence"] / "runs.jsonl").read_text().splitlines()), 90)
            params = {call.args for call in trial.call_args_list}
            self.assertEqual(len(params), 90)
            self.assertEqual(params, {(m, s, "5", 20 if s in run.TURN else 10, "restart")
                                      for m in ("v2_1", "wangu", "site2") for s in run.SCENES})

    def test_pedestrians_remain_in_the_scene_and_cross_continuously(self):
        from simulation.indoor.scenes import layout, SCENES, WALKING, observe_until
        from simulation.indoor.replay import NAMES
        self.assertEqual(set(NAMES), set(SCENES))
        for s in SCENES:
            self.assertTrue(layout(s, 0) or s == "clear")
        for s in ("walk", "latewalk"):
            left = [layout(s, k*.05)[0][1] for k in range(301)]
            self.assertEqual((left[0], left[-1]), (-1.18, 1.18))
            self.assertTrue(all(0 <= b - a < .04 for a, b in zip(left, left[1:])))
        self.assertEqual(len(layout("wait", 25)), 4)
        self.assertEqual(observe_until("side"), 0)
        self.assertGreater(observe_until("wait"), 12.46)
        for s, (start, duration) in WALKING.items():
            self.assertEqual(layout(s, start), layout(s, 0.))
            self.assertNotEqual(layout(s, start), layout(s, start + duration / 2))
            self.assertEqual(layout(s, observe_until(s) - 1.), layout(s, 100.))
            self.assertGreater(observe_until(s), start + duration)

    def test_portable_replay_rejects_missing_frames_and_changed_inputs(self):
        import zipfile
        from autoracer.common import file_hash
        from simulation.indoor import replay

        with tempfile.TemporaryDirectory() as tmp, patch.object(replay, "ROOT", Path(tmp)):
            trial = Path(tmp, "dist/indoor/trial-one")
            trial.mkdir(parents=True)
            batch = trial.parent / "batch"
            batch.mkdir()
            key = f"courses/{replay.MAPS['site2']}/course.csv"
            course = Path(tmp, key)
            course.parent.mkdir(parents=True)
            course.write_text("s,x,y\n0,0,0\n1,1,0\n")
            manifest = trial / "inputs.json"
            manifest.write_text(json.dumps({key: file_hash(course)}))
            end = dict(outcome="fault", first_error="NO_VERIFIED_STOPPING_PATH", fault_t=.05)
            report = dict(map="site2", scene="walk", passed=False, evidence="dist/indoor/trial-one",
                          variant="restart", target_m=20, local_sha256=file_hash(manifest), **end)
            (trial / "report.json").write_text(json.dumps(report))
            (batch / "runs.jsonl").write_text(json.dumps(report))
            frame = dict(mode="ACTIVE", plan="BYPASS", at=[0., 0.], yaw=0., s=0., path=[],
                         contacts={}, command=[.2, 0.], reason="VERIFIED",
                         scan=dict(floor="OBSERVED", cloud="eJxjYAABAAAGAAE=", returns=1))
            trace = trial / "trace.jsonl"
            lines = [json.dumps([[k*.05] + [0.]*8, item]) for k, item in
                     enumerate([frame, frame | dict(plan="UNAVAILABLE", result=end)])]
            trace.write_text("\n".join(lines))
            summary = dict(evidence="dist/indoor/batch", runs=1, successes=0)
            paths = replay.export(summary)
            with zipfile.ZipFile(Path(tmp, paths["portable"])) as archive:
                self.assertEqual(set(archive.namelist()), {"trial-one.html", "index.html", "results.csv"})
                self.assertIn(b'"fail":1', archive.read("trial-one.html"))
                self.assertIn(b'"route":[[0.0,0.0,0.0],[1.0,0.0,1.0]]', archive.read("trial-one.html"))
                self.assertIn("未通过", archive.read("index.html").decode())
            for bad in lines:
                trace.write_text(bad)
                with self.assertRaises(ValueError):
                    replay.export(summary)
            trace.write_text("\n".join(lines))
            course.write_text("changed")
            with self.assertRaises(ValueError):
                replay.export(summary)

    def test_map_player_binds_map_layout_and_trace_without_scan_sidecars(self):
        import base64
        import zlib
        from autoracer.common import file_hash
        from simulation.indoor import replay

        with tempfile.TemporaryDirectory() as tmp, patch.object(replay, "ROOT", Path(tmp)):
            root = Path(tmp)
            trial = root / "dist/indoor/map-trial"
            trial.mkdir(parents=True)
            course = root / replay.directory("site2") / "course/course.csv"
            release = root / "maps" / replay.MAPS["site2"] / "release_manifest.json"
            for path in (course, release):
                path.parent.mkdir(parents=True)
            course.write_text("s,x,y\n0,2,3\n1,3,3\n")
            release.write_text("{}")
            inputs, layout, trace = (trial / name for name in ("inputs.json", "layout.json", "trace.jsonl"))
            inputs.write_bytes(canonical({str(p.relative_to(root)): file_hash(p) for p in (course, release)}))
            actors = [dict(id=k+1, s_m=k+1., actor=[k+1., 3., 0., .3, .3, .7, "cone"])
                      for k in range(replay.COUNT["site2"])]
            layout.write_bytes(canonical(actors))
            end = dict(outcome="fault", first_error="NO_VERIFIED_STOPPING_PATH", fault_t=.05,
                       objects=[dict(id=a["id"], s_m=a["s_m"]) for a in actors])
            frame = dict(mode="ACTIVE", plan="BYPASS", at=[2., 3.], yaw=0., s=0., path=[[2.5, 3.1]],
                         contacts={}, command=[.2, 0.], reason="VERIFIED",
                         scan=dict(floor="OBSERVED", cloud="private-scan", returns=10))
            trace.write_text("\n".join(json.dumps([[k*.05]+[0.]*8, f]) for k, f in enumerate(
                [frame | dict(layout=actors), frame | dict(result=end, plan="UNAVAILABLE")])))
            report = dict(map="site2", variant="field-preview", scene="random", seed=18, window="5",
                          evidence="dist/indoor/map-trial", target_m=30, max_speed_mps=4.3, passed=False,
                          local_sha256=file_hash(inputs), trace_sha256=file_hash(trace),
                          layout_sha256=file_hash(layout), **end)
            (trial / "report.json").write_bytes(canonical(report))
            out = root / "map.html"
            with patch.object(replay, "_map_geometry", return_value=({}, b"pcd")) as geometry:
                replay.write_map_replay([report], out)
            geometry.assert_called_once_with(release.parent, [[2., 3., 0.], [3., 3., 1.]])
            page = out.read_text()
            self.assertNotIn("c32LoadPart", page)
            payload = json.JSONDecoder().raw_decode(page.split("const D=", 1)[1])[0]
            self.assertEqual(zlib.decompress(base64.b64decode(payload["cloud"])), b"pcd")
            data = json.loads(zlib.decompress(base64.b64decode(payload["runs"][0]["data"])))
            self.assertEqual(data["fail"], 1)
            self.assertEqual(data["actors"], [a["actor"] for a in actors])
            self.assertEqual(data["frames"][0]["path"], frame["path"])
            self.assertTrue(all(f.get("cloud") is None for f in data["frames"]))
            for path in (release, layout, trace, inputs):
                saved = path.read_bytes()
                path.write_bytes(saved + b" ")
                with self.assertRaises(ValueError):
                    replay.write_map_replay([report], out)
                path.write_bytes(saved)
            self.assertEqual(page, out.read_text())

    def test_startup_explanation_requires_both_recorded_speed_samples(self):
        from simulation.indoor.replay import describe

        report = dict(first_error="NO_POSITIVE_FOLLOW", proposed_mps=[0.], outcome="no_departure",
                      passed=False, reference_mps=[.3])
        self.assertIn("主规划请求起步，避障输出为零", describe(report))
        for values in (dict(proposed_mps=[.3]), dict(reference_mps=[]), dict(reference_mps=[0.])):
            self.assertNotIn("避障输出为零", describe({**report, **values}))

    def test_stop_explanation_distinguishes_fault_hold_and_planned_stop(self):
        from simulation.indoor.replay import describe

        fault = dict(outcome="fault", first_error="NO_VERIFIED_STOPPING_PATH",
                     scene="random", passed=False, proposed_mps=[0.])
        self.assertIn("末帧仍在行驶 1.024 m/s", describe(dict(fault, end_speed_mps=1.024)))
        self.assertIn("末帧车速接近零", describe(dict(fault, end_speed_mps=-.01)))
        for value in (None, "0", False, float("nan")):
            self.assertNotIn("末帧", describe(dict(fault, end_speed_mps=value)))
        self.assertNotIn("末帧", describe(fault))
        self.assertIn("尚不能据此判定封路", describe(dict(
            outcome="held", scene="random", passed=False, end_speed_mps=0.)))
        self.assertEqual("通过 · 计划停车", describe(dict(
            outcome="planned_stop", scene="wall", passed=True, end_speed_mps=0.)))

    def test_outdoor_segments_and_obstacle_table_are_bound_to_the_recorded_layout(self):
        import zipfile
        from autoracer.common import file_hash
        from simulation.indoor import replay

        with tempfile.TemporaryDirectory() as tmp, patch.object(replay, "ROOT", Path(tmp)), \
             patch.object(replay, "INLINE_LIMIT", 1), patch.object(replay, "FRAMES_PER_PART", 1):
            trial = Path(tmp, "dist/indoor/full")
            trial.mkdir(parents=True)
            batch = trial.parent / "batch"
            batch.mkdir()
            key = replay.directory("wangu") + "/course/course.csv"
            course = Path(tmp, key)
            course.parent.mkdir(parents=True)
            course.write_text("s,x,y\n0,0,0\n1,1,0\n")
            inputs = trial / "inputs.json"
            inputs.write_bytes(canonical({key: file_hash(course)}))
            items = [dict(id=k+1, s_m=11.+30*k, offset_m=.3, actor=[1., 2., 0., .3, .3, .7, "cone"])
                     for k in range(6)]
            layout = trial / "layout.json"
            layout.write_bytes(canonical(items))
            end = dict(outcome="held", objects=[dict(id=x["id"], s_m=x["s_m"], passed=False,
                                                     rejoined=False, seen=0) for x in items])
            frame = dict(mode="ACTIVE", plan="FOLLOW", at=[0., 0.], yaw=0., s=0., path=[],
                         contacts={}, command=[.2, 0.], reason="VERIFIED",
                         scan=dict(floor="OBSERVED", cloud="eJxjYAABAAAGAAE=", returns=1))
            trace = trial / "trace.jsonl"
            rows = [json.dumps([[k*.05] + [0.]*8, item]) for k, item in
                    enumerate([frame | dict(layout=items), frame | dict(result=end)])]
            trace.write_text("\n".join(rows))
            report = dict(map="wangu", scene="random", variant="field-width", window="5", seed=0,
                          target_m=191.93, max_speed_mps=4.3, evidence="dist/indoor/full", passed=False,
                          local_sha256=file_hash(inputs), layout_sha256=file_hash(layout),
                          trace_sha256=file_hash(trace), **end)
            (trial / "report.json").write_bytes(canonical(report))
            (batch / "runs.jsonl").write_bytes(canonical(report))
            summary = dict(runs=1, successes=0, evidence="dist/indoor/batch")
            (batch / "replays/full.cloud").mkdir(parents=True)
            (batch / "replays/full.cloud/other.js").write_text("unrelated")
            with zipfile.ZipFile(Path(tmp, replay.export(summary)["portable"])) as archive:
                self.assertEqual(set(archive.namelist()), {"full.html", "index.html", "results.csv",
                                                           "obstacles.csv", "full.cloud/0.js", "full.cloud/1.js"})
                self.assertIn('每侧 1 米假设', archive.read("index.html").decode())
                self.assertEqual(len(archive.read("obstacles.csv").splitlines()), 7)
            layout.write_bytes(canonical(items[::-1]))
            with self.assertRaises(ValueError):
                replay.export(summary)
            layout.write_bytes(canonical(items))
            trace.write_text(rows[1])
            with self.assertRaises(ValueError):
                replay.export(summary)


class SimulationTests(unittest.TestCase):
    def test_staging_preserves_identity_and_rejects_non_manifest_files(self):
        import io
        import zipfile
        from autoracer.common import digest
        from scripts.stage_plan5 import unpack, stage
        with patch("subprocess.run") as ssh, self.assertRaises(Invalid):
            stage("changed")
        ssh.assert_not_called()
        ledger = (digest(b"test") + "  host/test\n").encode()
        for i, name in enumerate(("host/test", "extra", "../test")):
            blob = io.BytesIO()
            with zipfile.ZipFile(blob, "w") as z:
                z.writestr("source.sha256", ledger)
                z.writestr(name, b"test")
            folder = self.root / str(i)
            folder.mkdir()
            with self.assertRaises(ValueError):
                unpack(blob.getvalue(), folder, "a" * 64)
            if i == 0:
                unpack(blob.getvalue(), folder, digest(ledger))
                self.assertEqual((folder / name).read_bytes(), b"test")
            else:
                with self.assertRaises(ValueError):
                    unpack(blob.getvalue(), folder, digest(ledger))
                self.assertEqual(list(folder.iterdir()), [])

    def test_late_clock_evidence_does_not_replace_an_attempt(self):
        path = self.root / "clock.log"
        witness = dict(now_sec=11.976, source_stamp_sec=11.549999999, receipt_sec=11.557,
                       source_age_sec=.426000001, receipt_age_sec=.419,
                       source_timeout_sec=.25, receipt_timeout_sec=.25, timer_overrun_count=1,
                       last_timer_gap_wall_sec=.358, extra="private")
        path.write_text("stale-input witness: reason=VELOCITY_STALE " + json.dumps(witness))
        event = plan5.witness(path)
        self.assertEqual(event["source_excess_ns"], 176000001)
        self.assertEqual(event["receipt_excess_ns"], 169000000)
        self.assertEqual(event["last_timer_gap_wall_sec"], .358)
        self.assertNotIn("extra", event)
        item = dict(ticket=TICKET, started=10, config=CONFIG, status="failed", event=None)
        simulation.remember(item, self.root)
        target = self.root / (TICKET + ".json")
        prior = target.read_bytes()
        simulation.remember(dict(item, event=event), self.root)
        self.assertEqual(prior, target.read_bytes())
        self.assertEqual(simulation.attempts(self.root)[0]["event"], event)
        with self.assertRaises(Invalid):
            simulation.remember(dict(item, event=dict(event, receipt_excess_ns=1)), self.root)

    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)

    def test_launch_profiles_are_effective(self):
        for profile, (limit, accel) in {"course": (100.0, 4.0), "cap10": (10.0, 4.0),
                                        "cap15": (15.0, 4.0), "gentle10": (10.0, 1.5),
                                        "gentle9_4": (9.4, 1.5)}.items():
            for variant in ("fusion", "ndt-only"):
                cfg = dict(CONFIG, profile=profile, localization=variant)
                with patch.dict("os.environ", {"PILOT_GUI_MAP_PATH": "/other"}):
                    cmd, env = plan5.command(cfg)
                self.assertNotIn("PILOT_GUI_MAP_PATH", env)
                self.assertEqual(cmd[1:], [variant, "--smoke", "60"])
                self.assertEqual(env["PILOT_GUI_RACE_MAX_SPEED_MPS"], str(limit))
                self.assertEqual(env["PILOT_GUI_RACE_MAX_ACCEL_MPS2"], str(accel))
                self.assertEqual(plan5.command(dict(cfg, scope="full"))[0][1:], [variant])

    def test_profile_readback_needs_speed_and_acceleration(self):
        config = dict(CONFIG, profile="gentle10")
        prefix = "/opt/ipg/carmaker/linux64-15.1/"
        text = "\n".join([
            "testrun=" + plan5.TEST, "race_max_speed_mps=10.0",
            "map=" + prefix + "autoracer_hooke/maps/" + plan5.MAP,
            "course=" + prefix + "autoracer_hooke/courses/" + plan5.COURSE,
            "localization_modifier_param=" + prefix + "SimProject_TianmenRace/config/"
            "tm99_pose_covariance_modifier_official_ekf_v110.param.yaml",
        ])
        self.assertFalse(plan5.matches(text, config))
        self.assertFalse(plan5.matches(text + "\nrace_max_accel_mps2=4.0", config))
        self.assertTrue(plan5.matches(text + "\nrace_max_accel_mps2=1.5", config))

    def test_offline_plan_disallows_overrides_and_external_scripts(self):
        options = dict(vehicle="rc", map="example", localization="ndt_only", avoidance="off")
        for selection in (options, dict(options, speed=75), dict(options, argv=["start"])):
            with self.assertRaises(Invalid):
                routes.driving_plan(self.root, selection)

    def test_no_arbitrary_input_reaches_ssh(self):
        with patch("subprocess.run") as ssh:
            for change in (dict(vehicle="rc"), dict(route="../bad"), dict(localization="x;false"),
                           dict(scope="run"), dict(speed=10), dict(profile=True)):
                with self.assertRaises(Invalid):
                    simulation.request("start", TICKET, dict(CONFIG, **change))
            for op, args in (("start", {}), ("status", {"target": "localhost"}),
                             ("stop", {"ticket": "../../other"}), ("run", {})):
                with self.assertRaises(Invalid):
                    simulation.Manager(self.root).handle(op, args)
            ssh.assert_not_called()

    def test_changed_local_source_cannot_launch_stale_deployment(self):
        with patch("scripts.pack_plan5.pack", return_value="changed"), patch("subprocess.run") as ssh:
            with self.assertRaisesRegex(Invalid, "本地源码"):
                simulation.request("start", TICKET, CONFIG)
            ssh.assert_not_called()

    def test_missing_socket_is_not_an_interactive_login(self):
        with patch.object(simulation, "SOCKET", self.root / "missing"), patch("subprocess.run") as ssh:
            with self.assertRaises(Invalid):
                simulation.request("status")
            ssh.assert_not_called()

    def test_exact_ticket_cancellation_and_duplicate_submission(self):
        job = dict(ticket=TICKET, config=CONFIG, status="running", launcher=plan5.BUNDLE)
        folder = self.root / TICKET
        folder.mkdir()
        plan5.save(self.root / "current.json", TICKET)
        plan5.save(folder / "state.json", job)
        with (patch.object(plan5, "ROOT", self.root), patch.object(plan5, "verified", return_value=True),
              patch("os.uname") as host, patch("os.getuid", return_value=1019),
              patch("os.fork") as fork, (self.root / "worker").open("a") as guard):
            host.return_value.nodename = "b1-4090"
            self.assertTrue(plan5.lock(guard))
            self.assertEqual(plan5.dispatch("start", TICKET, CONFIG), job)
            with patch.object(plan5, "BUNDLE", "f" * 64):
                self.assertEqual(plan5.dispatch("start", TICKET, CONFIG), {"error": "stale"})
                self.assertEqual(plan5.dispatch("fetch", TICKET, None), job)
            self.assertIn("error", plan5.dispatch("start", TICKET, dict(CONFIG, scope="full")))
            self.assertIn("error", plan5.dispatch("stop", "2" * 32))
            self.assertFalse((folder / "cancel").exists())
            self.assertEqual(plan5.dispatch("stop", TICKET)["status"], "stopping")
            self.assertTrue((folder / "cancel").is_file())
            guard.close()
            self.assertEqual(plan5.dispatch("status")["status"], "interrupted")
            fork.assert_not_called()

    def test_transport_loss_retries_only_reads_and_keeps_the_ticket(self):
        import subprocess
        with (patch.object(simulation, "SOCKET") as sock, patch.object(simulation, "verify_local"),
              patch("subprocess.run") as ssh):
            sock.is_socket.return_value = True
            lost = subprocess.TimeoutExpired("ssh", 15)
            row = dict(ticket=TICKET, status="running")
            ssh.side_effect = [lost, subprocess.CompletedProcess([], 0, stdout=canonical(row))]
            self.assertEqual(simulation.request("fetch", TICKET), row)
            self.assertEqual(ssh.call_count, 2)
            for op, config in (("start", CONFIG), ("stop", None)):
                ssh.reset_mock()
                ssh.side_effect = lost
                with self.assertRaisesRegex(Invalid, "sim fetch " + TICKET):
                    simulation.request(op, TICKET, config)
                ssh.assert_called_once()

    def test_attempts_are_immutable_even_when_cancelled(self):
        item = dict(ticket=TICKET, started=10, config=CONFIG, status="cancelled")
        simulation.remember(item, self.root)
        simulation.remember(item, self.root)
        self.assertEqual(simulation.attempts(self.root), [item])
        with self.assertRaises(Invalid):
            simulation.remember(dict(item, status="passed"), self.root)
        (self.root / (TICKET + ".json")).write_bytes(canonical(dict(record=item, sha256="x")))
        with self.assertRaises(Invalid):
            simulation.attempts(self.root)

    def test_no_prestart_samples(self):
        sid = "session-20261216T123456789012Z"
        log = self.root / sid / "SimOutput/host/Log/sim.log"
        log.parent.mkdir(parents=True)
        (self.root / sid / "results/20261216_123456").mkdir(parents=True)
        job = dict(session=sid)
        sample = "Vehicle progress: sim_time=1 road_s=3 lateral_t=1 distance=1 speed=2 on_road=1 roadeval_ok=1"
        with patch.object(plan5, "SESSIONS", self.root):
            log.write_text(sample + "\nSIM_START " + plan5.TEST + "\n")
            plan5.observe(job, self.root)
            plan5.observe(job, self.root)
            self.assertNotIn("latest", job)
            with log.open("a") as stream:
                stream.write(sample + "\n")
            plan5.observe(job, self.root)
            self.assertEqual(job["latest"], [1, 1, 2])

    def test_clock_boundary_and_real_overrun(self):
        path = self.root / "clock"
        for delta in (-1, 0, 1, 1000000):
            now = (20400000000 + delta) * 1e-9
            witness = dict(now_sec=now, source_stamp_sec=20.2, receipt_sec=20.201,
                           source_age_sec=now-20.2, receipt_age_sec=now-20.201,
                           source_timeout_sec=.2, receipt_timeout_sec=.2,
                           timer_overrun_count=0, extra="private")
            path.write_text("stale-input witness: reason=LOCALIZATION_STALE " + json.dumps(witness))
            event = plan5.witness(path)
            self.assertEqual(event["source_excess_ns"], delta)
            self.assertNotIn("extra", event)
            if delta == 0:
                self.assertGreater(event["source_age_sec"], .2)
                self.assertEqual(event["receipt_excess_ns"], -1000000)

    def test_local_route_access_and_localization(self):
        for mid in ("/tmp", "x/y", ".", "..", None):
            with self.assertRaises(Invalid):
                routes.inspect_route(self.root, mid)
        geo = "projector_type: LocalCartesianUTM"
        self.assertEqual(routes.compatible_modes({}, {}, "projector_type: Local"), ["ndt_only"])
        self.assertEqual(routes.compatible_modes({}, dict(no_gnss_runtime=True), geo), ["ndt_only"])
        self.assertEqual(routes.compatible_modes({"allowed_localization_modes": ["ndt_only"]},
                         {"allowed_localization_modes": ["ndt_gnss_init"]}, geo), [])
        with self.assertRaises(Invalid):
            vehicles.rc_model(b"active_profile_id: unknown")
