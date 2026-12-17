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
