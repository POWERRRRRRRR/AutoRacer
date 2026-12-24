"""Offline PIX plant checks. No network, vehicle, CM license or ROS."""

import io
import json
import sys
import tempfile
import unittest
from contextlib import redirect_stdout
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from autoracer.common import Invalid
from simulation.carmaker import pix
from simulation.carmaker import pix_vehicle as model


def setUpModule():
    # Match the numerical package source of the isolated sim pix dispatcher.
    if sys.flags.no_site:
        system = "/usr/lib/python3/dist-packages"
        if system not in sys.path:
            sys.path.append(system)
            unittest.addModuleCleanup(sys.path.remove, system)


def straight_route(speed=5):
    from simulation.carmaker import pix_course as course
    import numpy as np

    ref = np.zeros((course.SAMPLES, 4))
    ref[:, 0] = np.arange(course.SAMPLES) * 0.5
    ref[:, 2] = speed
    return course.encode(ref)


class HookeTests(unittest.TestCase):
    def test_rescore_keeps_trace_readable_during_report(self):
        from simulation.carmaker.pix_resilience import write_trace

        with tempfile.TemporaryDirectory() as folder:
            run = Path(folder)
            path = run / "metrics.csv"
            write_trace(run, [[1] * 8])
            before = path.read_bytes()
            with path.open("rb") as reader:
                write_trace(run, [[2] * 8, [3] * 8])
                self.assertEqual(reader.read(), before)
            self.assertEqual(len(path.read_text().splitlines()), 3)
            final = path.read_bytes()
            with patch("numpy.savetxt", side_effect=OSError("interrupted")):
                with self.assertRaises(OSError):
                    write_trace(run, [[4] * 8])
            self.assertEqual(path.read_bytes(), final)
            self.assertEqual(list(run.iterdir()), [path])

    def test_mass_geometry_and_actuator_selection(self):
        for variant in model.VARIANTS.values():
            c = dict(r.split(" = ", 1) for r in model.vehicle(variant).splitlines() if " = " in r)
            self.assertAlmostEqual(
                sum(float(v) for k, v in c.items() if k.endswith(".mass")), variant.mass
            )
            self.assertEqual(c["PowerTrain.Kind"], "PIXHub 1")
            self.assertEqual(c["Steering.Kind"], "PIX4WS 1")
            self.assertEqual(c["SuspR.Kin.0.L.rz"], "0 0 0")
            self.assertNotIn("PowerTrain.Engine.Kind", c)

            def xyz(k):
                return [float(x) for x in c["Wheel." + k + ".pos"].split()]

            self.assertAlmostEqual(xyz("fl")[0] - xyz("rl")[0], 1.9)
            self.assertAlmostEqual(xyz("fl")[1] - xyz("fr")[1], 1.465)
            self.assertIn("Scale.LMUY = " + str(variant.grip), model.tire(variant))

    def test_hub_power_and_torque_reserves(self):
        """Compile the actual CM callback with inert wheel ports, no CM libraries."""
        import subprocess

        source = (pix.HERE / "pix_driver.cpp").read_text()
        motors = source[source.index("double drive, braking,"):source.index("void *motors(")]
        hub = source[source.index("int hub("):source.index("void *steer_init(")]
        peak, power, rated, sustained = model.ELECTRIC
        fixture = f"""
#include <algorithm>
#include <cassert>
#include <cmath>
constexpr double peak_nm={peak}, peak_w={power}, rated_nm={rated}, rated_w={sustained};
enum {{ SCState_Simulate, SCState_EndIdleGet, SCState_EndIdleSet, OperState_Driving }};
struct {{ int State = SCState_Simulate; }} SimCore;
struct Wheel {{ double rotv, Trq_Drive, Trq_Supp2WC, rot; }};
struct tPowerTrainIF {{
    int OperationState, SelectorCtrl_In, SelectorCtrl_Out;
    Wheel WheelOut[4];
}};
int PowerTrain_TargetOperationState() {{ return 0; }}
void PT_Wheels_UpdateTrq(double, double *, double *inertia, double *) {{
    std::fill_n(inertia, 4, 1.);
}}
{motors}
{hub}
"""
        with tempfile.TemporaryDirectory() as folder:
            exe = Path(folder) / "hub"
            fixture += """
int main() {
    Motors m{};
    tPowerTrainIF hub_if{};
    auto step = [&](int n) {
        for (int j = 0; j < n; ++j) {
            for (int k = 0; k < 4; ++k)
                hub_if.WheelOut[k].rotv = k == 0 ? 50. : 10.;
            hub(&m, &hub_if, nullptr, .02);
        }
    };
    drive = .442;
    step(145);
    assert(torque[0] == peak_w / 50. && torque[1] == drive * peak_nm);
    step(200);
    assert(torque[0] == rated_w / 50. && m.boost[1] == 0.);
    drive = 1.;
    step(1);
    assert(torque[1] == peak_nm && torque[0] == rated_w / 50.);
    step(160);
    assert(torque[1] == rated_nm);
    drive = 0.;
    step(605);
    assert(torque[0] == 0 && m.boost[0] == 0.);
    drive = .442;
    step(1);
    assert(torque[0] == peak_w / 50.);
}
"""
            subprocess.run(
                ["g++", "-std=c++17", "-x", "c++", "-", "-o", str(exe)],
                input=fixture, text=True, check=True,
            )
            subprocess.run([str(exe)], check=True)

    def test_missing_connection_and_wrong_scope(self):
        from simulation.carmaker.transport import launch

        with patch.object(pix, "SOCKET") as s, patch.object(pix.subprocess, "run") as remote:
            s.is_socket.return_value = False
            with self.assertRaises(Invalid):
                pix.trial("nominal")
            with self.assertRaises(ValueError):
                launch("field", "a" * 64)
            remote.assert_not_called()

    def test_sensor_plant_excludes_pose_replay_and_ideal_control(self):
        import gzip

        options = dict(
            reference=straight_route(),
            long_preview=True,
            controller="lqt",
            research=True,
            joint=gzip.compress(b"joint"),
            feedback=object(),
        )
        with patch.object(pix, "SOCKET") as sock, patch.object(pix, "launch") as launch:
            sock.is_socket.return_value = False
            with self.assertRaises(Invalid):
                pix.experiment("sensors")
            sock.is_socket.return_value = True
            for invalid in (
                dict(replay=(2, True, b"stale")),
                dict(receiver=({}, b"extra")),
                dict(controller="pursuit"),
                dict(reference=None),
                dict(stress=True),
            ):
                with self.assertRaises(Invalid):
                    pix.trial("combined", **(options | invalid))
            launch.assert_not_called()
            with (
                tempfile.TemporaryDirectory() as d,
                patch.object(pix, "ARCHIVE", Path(d)),
                patch("simulation.carmaker.pix_live.deploy") as exchange,
            ):
                pix.trial("combined", **options)
                _, payload, callback = exchange.call_args.args
                self.assertIs(callback, options["feedback"])
                items = json.loads(payload)
                self.assertNotIn("observations", items)
                self.assertNotIn("pix_observer.h", items)
                flags = bytes.fromhex(items["spec.h"])
                self.assertIn(b"#define PIX_SENSOR_LOOP 1", flags)
                self.assertNotIn(b"PIX_REPLAY", flags)

    def test_sensor_packets_refuse_pose_clock_and_lidar_substitution(self):
        import numpy as np
        from simulation.carmaker.pix_stream import read_frame, XYZIRC

        frame = dict(tick=0, imu=[0.0] * 8, wheels=[1.0] * 4, steer=[0.0] * 4, fix=None, n=1)
        pt = np.zeros(1, XYZIRC)

        def packet(change, payload=pt):
            return io.BytesIO(json.dumps(frame | change).encode() + b"\n" + payload.tobytes())

        self.assertEqual(len(read_frame(packet({}), 0)[1]), 1)
        for extra in (
            dict(x=0.0),
            dict(prior=[0] * 3),
            dict(station=100),
            dict(fix=[1, 0, 0, 0, 0, 0]),
            dict(tick=1),
            dict(tick=False),
            dict(imu=[float("nan")] * 8),
            dict(n=2),
            dict(n=48001),
            dict(wheels=[0.0] * 3),
        ):
            with self.assertRaises(ValueError):
                read_frame(packet(extra), 0)
        pt["channel"] = 40
        with self.assertRaises(ValueError):
            read_frame(packet({}), 0)
        with self.assertRaises(ValueError):
            read_frame(packet(dict(tick=1)), 1)

    def test_sensor_b1_module_closure_and_restricted_mounts(self):
        import ast
        from simulation.carmaker import pix_live, pix_server, transport

        files = pix_live.deployed_sources()
        for name, path in files.items():
            self.assertTrue(path.is_file() and not path.is_symlink(), name)
            self.assertEqual(path.resolve().relative_to(pix.HERE.parents[1]), Path(name))
            self.assertIn(path.suffix, (".py", ".cpp", ".h", ".hpp", ".yaml", ".json"))
            if path.suffix != ".py":
                continue
            # Import-time dependencies must be present on a clean x86 host.
            for item in ast.parse(path.read_text()).body:
                if isinstance(item, ast.ImportFrom) and item.level:
                    required = [item.module] if item.module else [a.name for a in item.names]
                    for module in required:
                        self.assertIn(str(Path(name).with_name(module + ".py")), files)
        base = Path("/srv/zjs-dev/runtime/autoracer-live.abcdefgh")
        cmd = pix_server.isolated(base)
        self.assertIn("--unshare-all", cmd)
        self.assertNotIn("--dev-bind", cmd)
        self.assertNotIn("--bind", cmd)
        self.assertIn("/srv", [cmd[i + 1] for i, x in enumerate(cmd) if x == "--tmpfs"])
        mounts = {cmd[i + 2]: cmd[i + 1] for i, x in enumerate(cmd) if x == "--ro-bind"}
        self.assertEqual(
            {k: v for k, v in mounts.items() if v.startswith(str(base))},
            {
                "/opt/autoracer": str(base / "code"),
                "/opt/deps": str(base / "deps"),
                "/opt/wheel": str(base / "wheel"),
                **{
                    "/tmp/replay/" + k: str(base / "agent" / k)
                    for k in ("pix_feedback.so", "map.pcd", "reference.csv")
                },
            },
        )
        self.assertIn("tests.tm99_nodes", cmd)
        self.assertIn("stream", cmd)
        for invalid in ("../escape", "autoracer-live.abcdefgh/run", "autoracer-live.abcdefg;"):
            with self.assertRaises(ValueError):
                transport.results(invalid)
        self.assertIn(base.name, transport.results(base.name)[-1])

    def test_sensor_exchange_read_ahead_deadline_and_corruption(self):
        import os
        from simulation.carmaker.pix_live import receive

        r, w = os.pipe()
        with os.fdopen(r, "rb", buffering=0) as source, os.fdopen(w, "wb", buffering=0) as sink:
            proc = SimpleNamespace(stdout=source, pending=bytearray())
            sink.write(b"S 1\nFRAME 2\n")
            self.assertEqual(receive(proc), b"S 1\n")
            self.assertEqual(receive(proc), b"FRAME 2\n")
            sink.write(b"partial")
            with self.assertRaisesRegex(ValueError, "timed out"):
                receive(proc, 0.02)
            sink.write(b"x" * 4096)
            with self.assertRaisesRegex(ValueError, "oversized"):
                receive(proc)

    def test_sensor_rolling_scale_uses_only_completed_lidar_windows(self):
        from simulation.carmaker.pix_stream import RollingScale
        from simulation.carmaker.pix_live import audit_motion

        scale = RollingScale()
        rows = []
        for tick in range(801):
            # Nominal wheel speed 10 m/s, measured travel 9.9 m/s.
            fix = [9.9 * tick * 0.02, 0.0, 0.0, 0.0] if tick % 5 == 0 else None
            if tick <= 300:
                self.assertEqual(scale.value, 1.0)
            rows.append(
                dict(
                    sensor=dict(wheels=[10] * 4, steer=[0] * 4, imu=[0] * 8),
                    ndt=fix,
                    rate=0.0,
                    speed=10 * scale.value,
                    wheel_scale=scale.value,
                )
            )
            scale.observe(tick, 10, 0, fix)
        self.assertAlmostEqual(scale.value, 0.99 + 0.01 * 0.99**500, places=10)
        self.assertEqual(audit_motion(rows)["windows"], 8)
        rows[5]["wheel_scale"] = 0.99
        with self.assertRaisesRegex(ValueError, "non-causal"):
            audit_motion(rows)
        for reason in ("missing", "outlier", "yaw", "crawl", "slip"):
            scale = RollingScale()
            for tick in range(801):
                disp = {"outlier": 30.0, "slip": 9.61}.get(reason, 9.9)
                fix = [disp * tick * 0.02, 0.0] if tick % 5 == 0 else None
                if reason == "missing" and tick % 100 == 95:
                    fix = None
                scale.observe(
                    tick, 1 if reason == "crawl" else 10, 0.4 if reason == "yaw" else 0.0, fix
                )
            if reason == "slip":
                self.assertGreaterEqual(scale.value, 0.98)
                self.assertLess(scale.value, 0.981)
            else:
                self.assertEqual(scale.value, 1.0)
                self.assertEqual(scale.windows, 0)

    def test_sensor_profile_rejects_substitution_and_never_overwrites_cache(self):
        import hashlib
        from simulation.carmaker import pix_world as w

        data = b"pinned directions"
        with (
            tempfile.TemporaryDirectory() as folder,
            patch.object(w, "BEAMS", Path(folder) / "beams"),
            patch.object(w, "PROFILE", hashlib.sha256(data).hexdigest()),
            patch.object(pix, "SOCKET") as sock,
            patch.object(w.subprocess, "run") as fetch,
        ):
            sock.is_socket.return_value = True
            fetch.side_effect = lambda cmd, **kw: kw["stdout"].write(b"untrusted")
            with self.assertRaises(ValueError):
                w.ensure_beams()
            self.assertFalse(w.BEAMS.exists())
            fetch.side_effect = lambda cmd, **kw: kw["stdout"].write(data)
            w.ensure_beams()
            self.assertEqual(w.BEAMS.read_bytes(), data)
            fetch.reset_mock()
            w.ensure_beams()
            w.BEAMS.write_bytes(b"modified")
            with self.assertRaises(ValueError):
                w.ensure_beams()
            self.assertEqual(w.BEAMS.read_bytes(), b"modified")
            w.BEAMS.unlink()
            w.BEAMS.symlink_to(Path(folder) / "missing")
            with self.assertRaises(ValueError):
                w.ensure_beams()
            fetch.assert_not_called()

    def test_sensor_audit_checks_applied_command_clock_and_return_origin(self):
        import numpy as np
        from simulation.carmaker import pix_live as study

        q = np.zeros((3, 26))
        out = np.zeros(15)
        out[3] = 1.0
        rows = [
            dict(
                tick=i,
                sensor=dict(tick=i, n=250 if i == 0 else 0, fix=None),
                output=out.tolist(),
                ndt=[0.0, 0.0, 0.0, 0.0] if i == 0 else None,
                ekf=[0.0, 0.0, 0.0],
            )
            for i in range(3)
        ]
        axis = np.array([[0.0, 0.0, 0.0], [1.0, 1.0, 0.0]])
        expected = (np.full(3, 4), None, np.full(3, -1), np.full(3, -1), np.zeros(3, bool))

        def audit():
            return study.audit_measurements(rows, q, axis, {})

        with patch.object(study.pix_gnss, "expected_stream", return_value=expected):
            self.assertEqual(audit()["propagated"]["ndt"], 1)
            for obj, key, val in (
                (rows[1], "ndt", [0.0] * 4),
                (rows[0]["sensor"], "n", 0),
                (rows[2], "tick", 1),
                (rows[2]["output"], 6, 0.1),
                (rows[2]["output"], 10, 1),
                (rows[1], "ekf", None),
            ):
                old = obj[key]
                obj[key] = val
                with self.assertRaises(ValueError):
                    audit()
                obj[key] = old

    def test_probe_injection_is_only_in_the_measurement_stream(self):
        import copy
        import hashlib
        import numpy as np
        from simulation.carmaker import pix_live as live

        base = live.conditions("pace")
        self.assertNotIn("probe", base)
        with self.assertRaises(ValueError):
            live.conditions("pace-probe-unknown")
        original = dict(tick=600, fix=[598, 0, 1., 2., 3., 4.], n=300,
                        imu=[.01, .02, .03, .04, .05, 9.8],
                        wheels=[10., 11., 12., 13.], steer=[.1, .2, .3, .4])
        expected = {
            "clean": {}, "gnss": dict(fix=None), "lidar": dict(n=0),
            "dual": dict(fix=None, n=0), "imu-zero": dict(imu=[0.]*6),
            "wheel-zero": dict(wheels=[0.]*4), "one-wheel": dict(wheels=[0.,11.,12.,13.]),
            "steer-zero": dict(steer=[0.]*4), "gnss-bias": dict(fix=[598,0,2.,2.,3.,4.]),
            "gyro-bias": dict(imu=[.01,.02,.08,.04,.05,9.8]),
            "wheel-bias": dict(wheels=[9.,9.9,10.8,11.7]),
            "steer-bias": dict(steer=np.array([.1,.2,.3,.4])+np.pi/36),
        }
        self.assertEqual(set(pix.SENSOR_PROBES), set(expected))
        for kind, changes in expected.items():
            trial = live.conditions("pace-probe-" + kind)
            probe = trial["probe"]
            self.assertEqual(trial, base | dict(name=trial["name"], probe=dict(kind=kind, onset=600, end=1700)))
            with self.assertRaises(ValueError):
                live.validate_conditions(trial | dict(probe=probe | dict(onset=599)))
            before = original | dict(tick=599)
            self.assertEqual(live.probe_frame(before, probe), before)
            raw = copy.deepcopy(original)
            altered = live.probe_frame(raw, probe)
            self.assertEqual(original, raw)
            self.assertEqual(set(altered), set(original))
            for field, value in (original | changes).items():
                if value is None:
                    self.assertIsNone(altered[field])
                else:
                    np.testing.assert_allclose(altered[field], value, atol=1e-12, rtol=0)
        probe = dict(kind="dual", onset=1, end=2)
        frames = []
        for i in range(3):
            raw = original | dict(tick=i, fix=[i,0,1.,2.,3.,4.])
            frames.append(dict(pre_fault=raw, sensor=live.probe_frame(raw,probe),
                               cloud_sha256=hashlib.sha256(b"").hexdigest()))
        def audit():
            s, k, f = np.arange(3), np.zeros(3,int), np.ones(3,bool)
            live.audit_probe(frames, probe, s, k, f)
            self.assertEqual(s.tolist(), [0,-1,-1])
            self.assertEqual(f.tolist(), [True,False,False])
        audit()
        for obj, key, bad in ((frames[0]["sensor"], "n", 0),
                              (frames[1]["sensor"], "fix", original["fix"]),
                              (frames[2], "cloud_sha256", "not-empty")):
            old = obj[key]
            obj[key] = bad
            with self.assertRaises(ValueError):
                audit()
            obj[key] = old

    def test_probe_does_not_credit_tail_brakes_or_a_failed_speed_sensor(self):
        import numpy as np
        from simulation.carmaker import pix_live as live

        rows = [dict(speed=0., output=[0.]*15, decisions=dict(fix=False, scan=False)) for _ in range(160)]
        q = np.zeros((160,26))
        q[:,5] = 12.
        q[:,8] = .6
        q[:,1] = np.arange(len(q))*.24
        probe = dict(probe=dict(kind="wheel-zero", onset=10, end=120))
        def score(stop):
            return live.probe_metrics(rows, q, np.zeros_like(q), np.ones(len(q)), probe,
                                      dict(deadline_s=.32, stop_distance_m=40.), stop)
        self.assertNotIn("braking", score(121))
        self.assertEqual(score(16)["speed_error_peak_mps"], 12.)
        self.assertFalse(score(16)["braking"]["stable"])
        self.assertFalse(score(16)["braking"]["checks"]["latched"])
        q[55:,5] = 0.
        self.assertTrue(score(16)["braking"]["checks"]["latched"])
        self.assertFalse(score(30)["braking"]["checks"]["deadline"])
        with self.assertRaises(ValueError):
            score(9)

    def test_outage_audit_rejects_extra_fix_or_modified_ndt(self):
        import numpy as np
        from simulation.carmaker import pix_live as study

        trial = study.conditions("pace-ndt")
        axis = np.array([[0., 0., 0.], [1., 1., 0.]])
        q = np.zeros((8, 26))
        q[:5, 8] = .55
        rows = []
        for i in range(len(q)):
            out = np.zeros(15)
            out[3], out[7], out[9] = i >= 5, q[i, 8], 5 if i >= 5 else -1
            rows.append(dict(
                tick=i, output=out.tolist(), ndt=[0.]*4 if i == 5 else None,
                sensor=dict(tick=i, n=250 if i % 5 == 0 else 0, fix=[0, 0, 0., 0., 0., 0.] if i == 2 else None),
                decisions=dict(fix=False, scan=i == 5), ekf=[0.]*3, ekf_gnss=False,
                refined=None, wheel_scale=1., compute_ms=1., cycle_ms=2., match_ms=1.,
            ))

        def expected(cells, scenario):
            stamps = np.array([-1, -1, 0, -1, -1, -1, 5, -1])
            return np.zeros(8, int), None, stamps, np.minimum(stamps, 0), stamps >= 0

        with patch.object(study.pix_gnss, "expected_stream", expected):
            self.assertEqual(study.audit_measurements(rows, q, axis, {}, trial)["gnss_received"], 1)
            for obj, key, value in (
                (rows[6]["sensor"], "fix", [5, 0, 0., 0., 0., 0.]),
                (rows[6], "ekf_gnss", True),
                (rows[6], "wheel_scale", .99),
                (rows[5], "refined", [0., 0., 0.]),
                (rows[5]["output"], 0, .05),
            ):
                saved = obj[key]
                obj[key] = value
                with self.assertRaises(ValueError):
                    study.audit_measurements(rows, q, axis, {}, trial)
                obj[key] = saved

    def test_sensor_rays_stop_at_first_surface_and_exclude_scene_vertices(self):
        import ctypes as ct
        import numpy as np
        from simulation.carmaker import pix_world as w, pix_stream

        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            scenario = dict(
                quality=np.zeros(2, int), bias=np.zeros(2), cadence=np.array([[10, 1]]), seed=10
            )
            (root / "gnss_config.h").write_bytes(w.pix_gnss.config(np.zeros((2, 4)), scenario))
            lib = ct.CDLL(str(w.build(root, "pix_world")))
            ptr, i = ct.c_void_p, ct.c_int
            mesh = np.asarray([(8, -2, -2), (8, 2, -2), (8, 0, 2)], np.float32)
            points = np.asarray([(5, 0, 0), (-3, 0, 0)], np.float32)
            world = w.bind(lib, "build_scene", ptr, ptr, i, ptr, i)(
                mesh.ctypes.data, 1, points.ctypes.data, 2
            )
            scan = w.bind(lib, "ranges", None, ptr, ptr, ptr, i, ptr)
            rays = np.asarray([(1, 0, 0), (-1, 0, 0), (0, 1, 0)], np.float32)
            try:
                for origin, want in (
                    ((0, 0, 0), [5, 3, 0]),
                    ((1, 0, 0), [4, 4, 0]),
                    ((0, 0.5, 0), [8, 0, 0]),
                ):
                    pos = np.array(origin, np.float32)
                    values = np.zeros(3, np.float32)
                    scan(world, pos.ctypes.data, rays.ctypes.data, 3, values.ctypes.data)
                    np.testing.assert_allclose(values, want)
            finally:
                w.bind(lib, "free_scene", None, ptr)(world)
            raw = np.arange(24 * 4).reshape(-1, 4)
            with patch.object(pix_stream, "cloud", return_value=raw):
                tiles = pix_stream.MapTiles(None)
            keep = np.concatenate(list(tiles.tiles.values()))
            np.testing.assert_array_equal(np.sort(keep[:, 0]), raw[np.arange(24) % 6 != 0, 0])

    def test_sensor_controller_rejects_bad_updates_and_latches_stop(self):
        from simulation.carmaker import pix_world, pix_stream

        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            (root / "feedback.h").write_text(
                model.performance_header(
                    response=[0.0001, 0.15, 0.001, 0.4, -0.003],
                    slow=[0.0002, 0.17, 0.001, 0.4, -0.005],
                    telemetry=True,
                    spatial=True,
                    selection=[0.06, 0.1, 0.0],
                    consistency=True,
                    slip=[[0.0] * 5, [0.0] * 5],
                )
                + "constexpr int max_fix_age=8;\n"
            )
            (root / "reference.csv").write_bytes(straight_route())
            pix_world.build(root, "pix_feedback")
            drive = pix_stream.Feedback(root)
            try:
                r = drive.update(0, 0, 0, [0, 0, 8, 5], None)
                self.assertEqual(r[3], 0)
                self.assertEqual(r[6], 0)
                r = drive.update(1, 0, 0, None, [0, 0, 0])
                self.assertTrue(r[3] and r[6] > 0)
                r = drive.update(2, 0, 0, [2, 0, 0, 0], [0, 0, 0])
                self.assertEqual(r[13], 1)
                for j in range(3, 19):
                    stamp, quality = (j, 4) if j < 16 else (3, 0)
                    r = drive.update(j, 0, 0, [stamp, quality, 5, 5], None)
                    self.assertEqual(r[10], 0)
                    self.assertEqual(r[4], int(j >= 18))
                self.assertEqual(r[6], 0)
                self.assertGreater(r[7], 0)
                after = drive.update(19, 0, 0, None, [0, 0, 0])
                self.assertTrue(after[4] and not after[6])
                with self.assertRaises(ValueError):
                    drive.update(21, 0, 0, None, None)
            finally:
                drive.close()

    def test_governor_uses_compiled_cap_even_with_high_reference(self):
        from simulation.carmaker import pix_world, pix_stream

        for cap in (10, 20, 54, 60):
            with self.subTest(cap=cap), tempfile.TemporaryDirectory() as tmp:
                root = Path(tmp)
                (root / "feedback.h").write_text(
                    model.performance_header(
                        response=[.0001, .15, .001, .4, -.003],
                        slow=[.0002, .17, .001, .4, -.005], telemetry=True, spatial=True,
                        selection=[.06, .1, 0.], consistency=True, slip=[[0.] * 5] * 2,
                    ) + f"constexpr int max_fix_age=8;\n#define PIX_SPEED_LIMIT_MPS {cap/3.6!r}\n"
                )
                (root / "reference.csv").write_bytes(straight_route(17))
                pix_world.build(root, "pix_feedback")
                for v, brake in ((cap/3.6, True), (cap/3.6 - .65, False)):
                    drive = pix_stream.Feedback(root)
                    try:
                        result = drive.update(0, v, 0., None, [0., 0., 0.])
                        self.assertEqual(result[3:5], [1., 0.])
                        self.assertEqual(result[6] > 0., not brake)
                        self.assertEqual(result[7] > 0., brake)
                        for tick in range(1, 17):
                            cmd = drive.update(tick, v, 0., None, None)
                        self.assertTrue(cmd[4])
                        self.assertEqual(cmd[6], 0.)
                        self.assertLessEqual(cmd[7], 1.)
                        if cap == 60:
                            self.assertGreater(cmd[7], .95)
                            # Slipping wheels cannot revoke the latched emergency request.
                            slower = drive.update(17, 6., 0., None, None)
                            self.assertGreater(slower[7], .95)
                        elif cap <= 20:
                            self.assertAlmostEqual(cmd[7], .75)
                    finally:
                        drive.close()

    def test_turn_compensation_respects_speed_direction_and_response(self):
        import subprocess

        fixture = r"""
#include <cassert>
#define PIX_ADAPTIVE 1
#define PIX_SPEED_LIMIT_MPS (60. / 3.6)
namespace pix { struct { double weight; } response; }
#include "pix_control.h"
int main() {
    for (double sign : {-1., 1.}) {
        std::vector<pix::Point> line;
        for (int i = 0; i < 200; ++i) {
            double a = i * .5 / 80.;
            line.push_back({80. * sin(a), sign * 80. * (1. - cos(a)), 16., 0., sign * a, 0.});
        }
        auto steer = [&](double v, double lag, double offset) {
            pix::response.weight = lag;
            pix::Tracker follower{line,true,false,false,false,true,true,nullptr};
            auto cmd = follower.step(0., offset, 0., v, 0., false, 0);
            return cmd.curvature;
        };
        for (double v : {10./3.6, 20./3.6, 6.})
            assert(steer(v, 0., .1) == steer(v, 1., .1));
        // At speed, increase steering into the turn only with estimated lag.
        double nominal = steer(16., 0., 0.);
        double slow = steer(16., 1., 0.);
        assert(sign * (slow - nominal) > 0. && std::abs(slow - nominal) < .01);
        assert(sign * (steer(16., 1., -sign * .1) - slow) > 0.);
    }
}
"""
        with tempfile.TemporaryDirectory() as folder:
            exe = Path(folder) / "turn"
            subprocess.run(
                ["g++", "-std=c++17", "-I" + str(pix.HERE), "-x", "c++", "-", "-o", str(exe)],
                input=fixture, text=True, check=True,
            )
            subprocess.run([str(exe)], check=True, cwd=folder)

    def test_reject_corrupt_or_truncated_transport(self):
        import gzip

        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)
            raw = path / "response"
            raw.write_bytes(b"TRACE.gz\n" + gzip.compress(b"S 0 0 CONTACT mixed\n") + b"DONE\n")
            with self.assertRaises(Invalid):
                pix.extract_trace(path, 0)
            raw.write_bytes(b"TRACE.gz\n" + gzip.compress(b"S" + b" 0" * 26 + b"\n"))
            with self.assertRaises(Invalid):
                pix.extract_trace(path, 0)
            (path / "errors.txt").write_bytes(b"CarMaker failed")
            pix.extract_trace(path, 1)
            self.assertTrue((path / "states.txt").read_bytes().endswith(b"ABORT\n"))


class VirtualCameraTests(unittest.TestCase):
    def test_recast_camera_reads_current_pose_and_accounts_for_world_meshes(self):
        self._check_mesh_camera("recast")

    def test_layered_camera_reads_back_every_resident_layer(self):
        self._check_mesh_camera("layered")

    def test_restored_camera_reads_the_repaired_layers_in_place(self):
        self._check_mesh_camera("restored")

    def test_layered_prefetch_is_bounded_and_preserves_exact_materials(self):
        import gzip
        from concurrent.futures import ThreadPoolExecutor
        import cv2
        import numpy as np
        from simulation.carmaker import pix_fit_world as world

        with tempfile.TemporaryDirectory() as tmp, ThreadPoolExecutor(3) as workers:
            root = Path(tmp)
            raw = np.arange(15,dtype="<f4").tobytes()+np.arange(3,dtype="<u4").tobytes()
            pixels = np.arange(256,dtype="u1").reshape(8,8,4)
            ok, png = cv2.imencode(".png",pixels)
            self.assertTrue(ok)
            rows = []
            for i in range(48):
                key = f"u{i:04d}"
                sha = world._emit(root,key,gzip.compress(raw),png.tobytes())
                rows.append(dict(name=key,sha=sha,vertices=3,indices=3,
                                 origin=[10.+i*.1,0.,0.],radius=10.))
            queue = world._MaterialLookahead(rows,root,workers)
            queue.prepare(np.zeros(3),{"u0000"})
            self.assertEqual(list(queue.pending),[r["name"] for r in rows[1:33]])
            # A prefetched page and a sudden jump outside the cache decode identically.
            expected = pixels[:,:,[2,1,0,3]].copy()
            expected[:,:,:3] = (expected[:,:,:3].astype("u2")*expected[:,:,3:4]+127)//255
            for row in (rows[1],rows[-1]):
                buf,rgba = queue.take(row)
                self.assertEqual(buf,raw)
                np.testing.assert_array_equal(rgba,expected)
            queue.close()
            self.assertFalse(queue.pending)
            # A failed decode may never substitute a neighbouring or older page.
            (root/"u0001.js").write_bytes(b"bad")
            queue.prepare(np.zeros(3),set())
            with self.assertRaisesRegex(ValueError,"corrupt world asset"):
                queue.take(rows[1])
            queue.close()

    def _check_mesh_camera(self, name):
        import hashlib
        import numpy as np
        from autoracer.__main__ import main
        from simulation.carmaker import pix_camera as cam, pix_fit_world, pix_live, pix_server

        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            folder = {"recast":"next/recast/export", "layered":"next/recast/multi/export",
                      "restored":"next/recast/multi/restored"}[name]
            self.assertEqual(cam.MIP_SCENES[name][0],folder)
            scene = root/folder
            tiles = scene/"tiles"
            tiles.mkdir(parents=True)
            mesh = []
            kinds = [1,2,3,4,5] if name in ("layered","restored") else [3]
            for i,kind in enumerate(kinds*2):
                key = f"u{i:04d}"
                raw = key.encode()
                (tiles/(key+".js")).write_bytes(raw)
                mesh.append(dict(kind=kind, name=key, origin=[5*(i//len(kinds)),0.,1.5], radius=2.,
                                 sha=hashlib.sha256(raw).hexdigest()))
            atlas = json.dumps(dict(relief=mesh)).encode()
            (scene/"atlas.json").write_bytes(atlas)
            scenes = {**cam.MIP_SCENES, name:(folder,hashlib.sha256(atlas).hexdigest())}
            seen = []
            prepared = []
            class Fixture:
                def __init__(self,*args,**kwargs):
                    seen.append(kwargs["scene"])
                    self.meta = json.loads((kwargs["scene"]/"atlas.json").read_bytes())
                    self.ctx = SimpleNamespace(info={"GL_RENDERER":"fixture"})
                def prepare_materials(self):
                    prepared.append("materials")
                def preload(self):
                    prepared.append("world")
                def render(self,eye,rot,lens):
                    seen.append((eye.tolist(),rot.copy(),lens))
                    self.relief_cache = {p["name"]:None for p in mesh if p["origin"][0]==eye[0]}
                    return np.full((600,960,3),int(eye[0]*20),"u1")
                def close(self):
                    seen.append("released")
            with patch.object(cam,"MIP_ROOT",root), patch.object(cam,"MIP_SCENES",scenes), \
                    patch.object(pix_fit_world,"World",Fixture), patch("subprocess.run"), redirect_stdout(io.StringIO()):
                args = ["sim","pix","sensors","--case","pace-brake","--mip-camera",name]
                with patch.object(pix_live,"study",return_value={"passed":True}) as study:
                    self.assertEqual(main(args),0)
                    study.assert_called_once_with("pace-brake",max_kmh=60,mip_camera=name)
                trial = pix_live.conditions("pace-brake",mip_camera=name)
                profile = trial["mip_camera"]
                pix_live.validate_conditions(trial)
                self.assertEqual(set(pix_server.outputs(trial))-set(pix_server.RESULTS),
                                 {"camera.mjpg","camera.jsonl","camera.atlas.json"})
                with cam.live(root,profile) as dispatch, (root/"plant.txt").open("w") as plant:
                    for t in range(11):
                        pose = np.array([5. if t==5 else 0.,0.,0.,0.,0.,0.])
                        print("FRAME",t,.02*t,*pose,file=plant)
                        if not t%5:
                            with dispatch(t,pose):
                                pass
                self.assertEqual(seen[0],scene)
                self.assertEqual(prepared,["materials","world"] if name in ("layered","restored") else ["world"])
                self.assertEqual(seen[-1],"released")
                self.assertEqual([x[0] for x in seen[1:-1]],[[0.,0.,1.5],[5.,0.,1.5],[0.,0.,1.5]])
                def audit():
                    return cam.audit_live(root,root,profile,11)
                report = audit()
                self.assertEqual((report["mesh_frames"],report["mesh_pages"],report["distinct"]),(3,2*len(kinds),2))
                if name in ("layered","restored"):
                    self.assertEqual(report["resident_layers"],
                                     {str(k):dict(frames=3,loaded=2,total=2) for k in kinds})
                    for kind in kinds:
                        with self.assertRaises(Invalid):
                            cam._world_meshes({"relief":[r for r in mesh if r["kind"]!=kind]},kinds)
                else:
                    self.assertNotIn("resident_layers",report)
                self.assertFalse(report["driving_input"])
                path = root/"camera.jsonl"
                good = path.read_text()
                rows = list(map(json.loads,good.splitlines()))
                for field,wrong in (("mesh_pages",rows[1]["mesh_pages"][:-1]),("atlas_sha256","0"*64)):
                    path.write_text("".join(json.dumps(dict(r,**{field:wrong}) if i==1 else r)+"\n"
                                            for i,r in enumerate(rows)))
                    with self.assertRaises(Invalid):
                        audit()
                # Freeze the image while still reporting all the correct poses,
                # timestamps, geometry and packet digests, including the return.
                stream = root/"camera.mjpg"
                original = stream.read_bytes()
                stream.write_bytes(original[:rows[0]["size"]]*3)
                repeat = {key:rows[0][key] for key in ("size","rgb_sha256","jpg_sha256")}
                path.write_text("".join(json.dumps(dict(r,**repeat))+"\n" for r in rows))
                with self.assertRaisesRegex(Invalid,"未变"):
                    audit()
                stream.write_bytes(original)
                path.write_text(good)
                (root/"camera.atlas.json").write_bytes(b"{}")
                with self.assertRaises(Invalid):
                    audit()
                (tiles/"u0001.js").unlink()
                with self.assertRaises(Invalid):
                    with cam.live(root/"new",profile):
                        self.fail("missing surface was silently skipped")

    def test_mip_camera_is_opt_in_and_isolated(self):
        from autoracer.__main__ import main
        from simulation.carmaker import pix_camera, pix_live, pix_server
        self.assertEqual(set(pix.MIP_CAMERAS),set(pix_camera.MIP_SCENES)-{"continuous"})
        digests = {pix_camera.live_profile(name)["atlas_sha256"] for name in pix.MIP_CAMERAS}
        self.assertEqual(len(digests),len(pix.MIP_CAMERAS))
        self.assertTrue(all(len(bytes.fromhex(sha))==32 for sha in digests))
        args = ["sim","pix","sensors","--case","pace-probe-dual","--mip-camera","refined"]
        with patch.object(pix_live,"study",return_value={"passed":True}) as run, redirect_stdout(io.StringIO()):
            self.assertEqual(main(args),0)
            run.assert_called_once_with("pace-probe-dual",max_kmh=60,mip_camera="refined")
            with self.assertRaises(Invalid):
                pix.experiment("camera",mip_camera="refined")
        with self.assertRaises(Invalid):
            pix_live.conditions("race",mip_camera="/tmp/custom")
        with self.assertRaises(Invalid):
            pix_live.study("race",mip_camera="continuous")
        plain = pix_live.conditions("race")
        trial = pix_live.conditions("race",mip_camera="refined")
        self.assertEqual({**plain,"mip_camera":pix_camera.live_profile("refined")},trial)
        pix_live.validate_conditions(trial)
        trial["mip_camera"]["hz"] = 11
        with self.assertRaises(ValueError):
            pix_live.validate_conditions(trial)
        optional = {"pix_camera.py","pix_fit.py","pix_fit_world.py","pix_fit_sort.cpp","pix_fit_view.html"}
        old = pix_live.deployed_sources()
        self.assertFalse({v.name for v in old.values()}&optional)
        added = pix_live.deployed_sources(camera=True).keys()-old.keys()
        self.assertEqual({Path(p).name for p in added},optional)
        self.assertEqual(pix_server.outputs(plain),pix_server.RESULTS)
        self.assertEqual(set(pix_server.outputs(trial))-set(pix_server.RESULTS),{"camera.mjpg","camera.jsonl"})
        with tempfile.TemporaryDirectory() as folder, patch.object(pix_camera,"MIP_ROOT",Path(folder)):
            with self.assertRaises(Invalid):
                with pix_camera.live(Path(folder),pix_camera.live_profile("refined")):
                    self.fail("missing asset must fail before startup")

    def test_mip_camera_exposes_only_current_pose_and_cannot_mutate_control(self):
        import numpy as np
        from contextlib import contextmanager, nullcontext
        from simulation.carmaker import pix_live
        lines = [b"PACKAGE autoracer-pix.abcdefgh\n",b"TRIAL trial-12345678\n",b"READY\n"]
        for tick in range(6):
            pose = [tick, tick*.02, tick+1, *([0]*15)]
            state = [tick*.02,*([0]*6),0,.2,0,*([0]*16)]
            lines.extend([("FRAME "+" ".join(map(str,pose))+"\n").encode(),
                          ("S "+" ".join(map(str,state))+"\n").encode()])
        lines.append(b"DONE\n")
        calls = []
        @contextmanager
        def capture(tick,pose):
            self.assertEqual(pose.shape,(6,))
            self.assertEqual(pose[0],tick+1)
            calls.append(("camera",tick))
            pose[:] = -999
            yield "never used as control input"
            calls.append(("joined",tick))
        def drive(tick,state):
            self.assertEqual(state.shape,(16,))
            self.assertEqual(state[0],tick+1)
            calls.append(("drive",tick))
            result = np.zeros(15)
            result[7] = .2
            return result,0
        def execute(path,tap):
            proc = SimpleNamespace(wait=lambda _:0)
            with patch.object(pix_live,"process",return_value=nullcontext(proc)), \
                    patch.object(pix_live,"receive",side_effect=lines), \
                    patch.object(pix_live,"send") as send, redirect_stdout(io.StringIO()):
                pix_live.exchange(path,[],b"data",drive,probe={"end":5},camera=tap)
            return [c.args[1] for c in send.call_args_list]
        with tempfile.TemporaryDirectory() as a, tempfile.TemporaryDirectory() as b:
            baseline = execute(Path(a),None)
            calls.clear()
            self.assertEqual(execute(Path(b),capture),baseline)
            self.assertEqual(calls,[("camera",0),("drive",0),("joined",0),
                                    *(("drive",k) for k in range(1,5)),("camera",5),("drive",5),("joined",5)])

    def test_mip_worker_joins_before_releasing_and_propagates_failures(self):
        import hashlib
        import threading
        import numpy as np
        from simulation.carmaker import pix_camera as cam, pix_fit_world
        main = threading.get_ident()
        seen = []
        class Fake:
            def __init__(self,*args,**kwargs):
                self.ctx = SimpleNamespace(info={"GL_RENDERER":"mock"})
                seen.append(("created",threading.get_ident()))
            def preload(self):
                seen.append(("preloaded",threading.get_ident()))
            def render(self,eye,rot,lens):
                seen.append(("render",threading.get_ident()))
                if eye[0] > 0:
                    raise RuntimeError("draw failed")
                return np.zeros((600,960,3),"u1")
            def close(self):
                seen.append(("closed",threading.get_ident()))
        with tempfile.TemporaryDirectory() as tmp:
            base = Path(tmp)
            path = base/"refine/export/atlas.json"
            path.parent.mkdir(parents=True)
            path.write_bytes(b"{}")
            scenes = {"refined":("refine/export",hashlib.sha256(b"{}").hexdigest())}
            with patch.object(cam,"MIP_ROOT",base), patch.object(cam,"MIP_SCENES",scenes), \
                    patch.object(pix_fit_world,"World",Fake), patch("subprocess.run"), redirect_stdout(io.StringIO()):
                with self.assertRaisesRegex(RuntimeError,"draw failed"):
                    with cam.live(base,cam.live_profile("refined")) as dispatch:
                        with dispatch(0,np.zeros(6)):
                            pass
                        self.assertTrue((base/"camera.mjpg").stat().st_size)
                        with dispatch(5,np.ones(6)):
                            pass
                        self.fail("failed capture silently accepted")
            self.assertEqual([k for k,i in seen],["created","preloaded","render","render","closed"])
            self.assertEqual(len(set(i for k,i in seen)),1)
            self.assertNotEqual(seen[0][1],main)

    def test_mip_camera_clock_extrinsics_and_stream_audit(self):
        import cv2
        import hashlib
        import numpy as np
        from simulation.carmaker import pix_camera as cam
        profile = cam.live_profile("refined")
        eye,rot = cam.live_pose([10.,11.,12.,0.,0.,np.pi/2],profile)
        np.testing.assert_allclose(eye,[10.,11.,13.5])
        np.testing.assert_allclose(rot[0],[1.,0.,0.],atol=1.e-8)
        self.assertAlmostEqual(rot[2,2],-np.sin(np.pi/30.))
        self.assertAlmostEqual(np.linalg.det(rot),1.)
        with self.assertRaises(Invalid):
            cam.live_pose(np.full(6,np.nan),profile)
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            rows = []
            data = b""
            with (root/"plant.txt").open("w") as plant:
                for tick in range(6):
                    pose = [tick,0.,0.,0.,0.,0.]
                    print("FRAME",tick,tick*.02,*pose,file=plant)
                    if tick%5:
                        continue
                    eye,rot = cam.live_pose(pose,profile)
                    ok,image = cv2.imencode(".jpg",np.full((600,960,3),tick*50,"u1"))
                    self.assertTrue(ok)
                    data += image.tobytes()
                    rows.append(dict(tick=tick,stamp_ns=tick*20_000_000,eye=eye.tolist(),rot=rot.tolist(),
                                     started_ns=1+tick,rendered_ns=2+tick,written_ns=3+tick,
                                     size=len(image),jpg_sha256=hashlib.sha256(image).hexdigest()))
            def audit():
                (root/"camera.jsonl").write_text("".join(json.dumps(r)+"\n" for r in rows))
                return cam.audit_live(root,root,profile,6)
            (root/"camera.mjpg").write_bytes(data)
            self.assertEqual(audit()["distinct"],2)
            rows[1]["stamp_ns"] += 1
            with self.assertRaises(Invalid):
                audit()
            rows[1]["stamp_ns"] -= 1
            rows[1]["eye"][0] -= .1
            with self.assertRaises(Invalid):
                audit()
            rows[1]["eye"][0] += .1
            (root/"camera.mjpg").write_bytes(data[:-1])
            with self.assertRaises(Invalid):
                audit()

    def test_road_straddling_camera_keeps_visible_depth_and_uv(self):
        import ctypes as ct
        import numpy as np
        from simulation.carmaker.pix_camera import renderer

        with tempfile.TemporaryDirectory() as tmp:
            coordinates = renderer(tmp).coordinates
            coordinates.restype = None
            coordinates.argtypes = [ct.c_int, ct.c_int, ct.c_void_p, ct.c_void_p,
                                    ct.c_int, ct.c_void_p, ct.c_void_p]
            view = np.array([0, 0, 0, *np.eye(3).ravel(), 16, 16, 16, 0, 0], np.float32)
            road = np.array([[[-1, 1, z], [1, 1, z]] for z in (-1, 8)], np.float32)
            depth = np.empty((33, 33), np.float32)
            uv = np.empty((33, 33, 2), np.float32)

            def draw():
                coordinates(33, 33, view.ctypes.data, road.ctypes.data, 2,
                            depth.ctypes.data, uv.ctypes.data)

            draw()
            for x in (12, 16, 20):
                self.assertAlmostEqual(depth[24, x], 2., places=5)
                np.testing.assert_allclose(uv[24, x], [(x-8)/16, 1/3], atol=1e-5)
            self.assertTrue(np.all(uv[:16] == -1))
            road[:, :, 2] -= 9
            draw()
            self.assertTrue(np.all(depth == 100))
            self.assertTrue(np.all(uv == -1))

    def test_offline_only(self):
        from simulation.carmaker import pix_live

        with patch.object(pix_live, "study") as drive:
            for args in (dict(station_m=2), dict(visual_map="."), dict(appearance="."), dict(baseline_m=.12), dict(yaw_deg=0), dict(lateral_m=0)):
                for mode in ("sensors", "zed-shadow"):
                    with self.assertRaises(Invalid):
                        pix.experiment(mode, **args)
            for args in ({}, dict(svo="video"), dict(sensor_case="race"), dict(roles=True),
                         dict(max_kmh=60), dict(visual_map=".", station_m=1)):
                with self.assertRaises(Invalid):
                    pix.experiment("camera", **args)
            drive.assert_not_called()

    def test_splat_never_replaces_photos_or_includes_sky(self):
        import numpy as np
        from simulation.carmaker import pix_splat as gs

        rgb = np.full((1, 4, 3), 10, np.uint8)
        origin = np.array([[4, 0, 0, 0]], np.uint8)
        layers = dict(road_mask=np.array([[True, True, False, False]]),
                      gs_mask=np.array([[True, True, True, False]]),
                      road=rgb*2, projection=rgb*3, preview=rgb*4)
        projected, source = gs.supplement(rgb, origin, layers)
        self.assertEqual(source.tolist(), [[1, 2, 3, 0]])
        self.assertEqual(projected[:, :, 0].tolist(), [[10, 20, 30, 0]])
        self.assertTrue(np.all(rgb == 10))
        with tempfile.TemporaryDirectory() as tmp, patch.object(gs, "build") as build:
            root = Path(tmp)
            with self.assertRaises(Invalid):
                gs.Appearance(SimpleNamespace(root=root), root, root)
            (root/"scene.json").write_text(json.dumps(dict(schema=1, atlas_sha256="a"*64)))
            (root/"atlas.npz").write_bytes(b"wrong map")
            with self.assertRaises(Invalid):
                gs.Appearance(SimpleNamespace(root=root), root, root)
            build.assert_not_called()

    def test_stereo_range_requires_image_disparity(self):
        import numpy as np
        from simulation.carmaker.pix_camera import stereo_depth_mm

        left = np.random.default_rng(9).integers(1, 256, size=(90, 240, 3), dtype=np.uint8)
        right = np.roll(left, -8, axis=1)
        right[20:70, 110:140] = 0
        z = stereo_depth_mm(left, right, 200, .12)
        self.assertAlmostEqual(float(np.median(z[10:80, 60:100])), 3000, delta=30)
        self.assertFalse(z[25:65, 124:142].any())
        self.assertFalse(stereo_depth_mm(left, left, 200, .12).any())

    def test_projection_and_evidence(self):
        import numpy as np
        import cv2
        from autoracer.__main__ import main
        from simulation.carmaker.pix_camera import VisualMap

        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            names = [f"{tag}-{cam}-rgb.npy" for tag in ("uphill", "downhill") for cam in (1, 2)]
            color = np.zeros((1, 384, 512, 3), np.uint8)
            color[0, :, :, 0] = np.arange(512)//2
            color[0, :, :, 1] = 135
            for n in names:
                np.save(root/n, color)
            # Straight road towards east, left edge to the north. One source looking east.
            s = np.arange(24.)
            axis = np.zeros((len(s), 3))
            axis[:, 0] = s
            road = np.stack((axis+[0, 5, 0], axis-[0, 5, 0]), axis=1)
            source = np.array([[0, 0, 1.5, 0, -1, 0, 0, 0, -1, 1, 0, 0, 215, 256, 192, 0, 0]])
            np.savez(root/"atlas.npz", names=names, axis=axis, road=road, s=s,
                     poses=source, row=np.array([[0, 0, 13, 14, 15, 16]], np.int64))
            np.save(root/"sorted.npy", np.array([[8, 1, 0, 1]], np.float32))
            np.savez(root/"cells.npz", label=[200400050], start=[0, 1])
            camera = VisualMap(root, build_dir=root)
            pose = camera.course(0)
            raw, depth, mask, ids = camera.capture(*pose)
            self.assertEqual(ids[0, 2], 13)
            self.assertEqual(mask[220, 256], 1)
            self.assertGreater(depth[220, 256], 0)
            self.assertFalse(np.any(raw[mask == 0]))
            preview = np.zeros_like(raw)
            again = camera.capture(*pose, far_layer=preview)
            for a, b in zip((raw, depth, mask, ids), again):
                np.testing.assert_array_equal(a, b)
            self.assertTrue(np.any(preview))
            self.assertFalse(np.any(preview[mask != 0]))
            offset = camera.capture(*camera.course(0, lateral=.6))[0]
            self.assertLess(offset[220, 256, 0], raw[220, 256, 0])
            left, right = camera.stereo(*pose, baseline_m=.12, principal=(255.5, 143.5))
            np.testing.assert_array_equal(left[0], raw)
            self.assertGreater(right[0][220, 256, 0], raw[220, 256, 0])
            with self.assertRaises(ValueError):
                camera.stereo(*pose, baseline_m=0)
            with self.assertRaises(ValueError):
                camera.stereo(*pose, baseline_m=.12, far_layer=preview)
            excluded = camera.capture(*pose, exclude=[0])
            self.assertFalse(np.any(excluded[0]) or np.any(excluded[2]))
            self.assertTrue(np.any(excluded[1]))
            for args in (dict(fov=190), dict(width=1.5), dict(limit=100), dict(far_layer=raw[:, ::-1]),
                         dict(principal=(4000, 4000))):
                with self.assertRaises(ValueError):
                    camera.capture(*pose, **args)
            with self.assertRaises(ValueError):
                camera.capture(pose[0], -pose[1])
            with self.assertRaises(ValueError):
                camera.course(25)
            log = io.StringIO()
            with patch.object(pix, "ARCHIVE", root), redirect_stdout(log):
                self.assertEqual(main(["sim", "pix", "camera", "--visual-map", tmp, "--station-m", "0"]), 0)
            result = json.loads(log.getvalue())
            self.assertFalse(result["execution_authorized"])
            saved = cv2.imread(str(Path(result["folder"])/"rgb.png"))
            np.testing.assert_array_equal(saved[:, :, ::-1], raw)
            self.assertFalse(list(root.glob("camera-build-*")))


class ZedShadowTests(unittest.TestCase):
    def setUp(self):
        from simulation.carmaker import pix_zed

        self.z = pix_zed
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.meta = dict(model="ZED_X", frame="zed_left_flu", fps=20,
                         count=3, device_sha256="a"*64)

    def row(self, i, **changes):
        return dict(index=i, stamp_ns=10**9 + i*50_000_000, tracking="OK", odometry="OK",
                    fusion="VISUAL_INERTIAL", pose=[.1*i, 0, 0, 0, 0, 0, 1],
                    confidence=100, imu=None, decode_ns=1) | changes

    def test_no_control_path_no_implicit_camera_or_simulator_pairing(self):
        from autoracer.__main__ import main
        from simulation.carmaker import pix_live

        with patch.object(pix_live, "study") as drive, patch.object(self.z, "run_decoder") as decoder:
            for kw in (dict(svo=Path("x.svo2")), dict(alignment=Path("x")),
                       dict(reference=Path("x")), dict(roles=True)):
                with self.assertRaises(Invalid):
                    pix.experiment("sensors", **kw)
            for kw in ({}, dict(sensor_case="pace"), dict(max_kmh=10), dict(roles=True)):
                with self.assertRaises(Invalid):
                    pix.experiment("zed-shadow", **kw)
            raw = self.root / "feedback.jsonl"
            raw.write_bytes(b'{"sensor":{"imu":[],"fix":null,"wheels":[],"steer":[],"tick":0,"n":0}}\n')
            (self.root / "plan.json").write_text("{}")
            (self.root / "summary.json").write_text(json.dumps(dict(
                plan_sha256=self.z.digest(b"{}"), feedback_sha256=self.z.file_hash(raw))))
            with self.assertRaises(Invalid):
                pix.experiment("zed-shadow", svo=Path("movie.svo2"), reference=self.root)
            with patch.object(pix, "ARCHIVE", self.root), redirect_stdout(io.StringIO()) as log:
                self.assertEqual(main(["sim","pix","zed-shadow","--reference",str(self.root)]), 1)
            self.assertEqual(json.loads(log.getvalue())["status"], "no_stereo_in_pix")
            self.assertEqual(self.z.file_hash(raw), json.loads(
                (self.root / "summary.json").read_text())["feedback_sha256"])
            drive.assert_not_called()
            decoder.assert_not_called()
        self.assertFalse(any("pix_zed" in p for p in pix_live.deployed_sources()))

    def test_batch_counts_do_not_hide_out_of_order_future_or_missing_data(self):
        from simulation.carmaker.pix_zed_roles import imu_stats

        rows = [dict(stamp_ns=t*10**6, batch=[dict(stamp_ns=s*10**6) for s in batch])
                for t, batch in [(100, [95, 100]), (150, [110, 110, 105, 155]), (200, [])]]
        r = imu_stats(rows)
        self.assertEqual((r["unique"], r["duplicate"], r["nonmonotonic"]), (4, 1, 2))
        self.assertEqual((r["future_in_batch"], r["empty_batches"], r["max_gap_ms"]), (1, 1, 45))

    def test_depth_optical_to_flu_plane_and_degeneracy(self):
        import numpy as np
        from simulation.carmaker import pix_zed_roles as roles

        meta = dict(depth_step=2, fx_px=20, fy_px=20, cx_px=2, cy_px=2)
        k = roles.intrinsics(meta)
        depth = np.zeros((3, 3), dtype='<u2')
        depth[0, 2] = 2000
        np.testing.assert_allclose(roles.cloud(depth, k, 1), [[2., -.2, .2]])
        x, y = np.meshgrid(np.linspace(2, 6, 20), np.linspace(-1, 1, 20))
        pts = np.column_stack([x.ravel(), y.ravel(), (.05*x-.4).ravel()])
        self.assertAlmostEqual(roles.plane(pts)["height_m"], .4)
        pts[:, 1] *= .1
        self.assertIsNone(roles.plane(pts))
        self.assertIsNone(roles.plane(pts[:0]))
        with self.assertRaises(Invalid):
            roles.intrinsics(meta | dict(fx_px=0))

    def test_stereo_is_independent_of_vio_and_rejects_gaps(self):
        import numpy as np
        from simulation.carmaker import pix_zed_roles as roles

        try:
            cv = roles.opencv()
        except Invalid:
            self.skipTest("optional OpenCV unavailable")
        h, w = 200, 320
        meta = self.meta | dict(count=5, height=h*2, width=w*2, depth_step=2,
                                fx_px=500, fy_px=500, cx_px=w, cy_px=h)
        depth = np.full((5, h, w), 5000, dtype='<u2')
        gray = np.random.default_rng(9).integers(0, 255, (h, w), dtype='uint8')
        moved = cv.warpAffine(gray, cv.getRotationMatrix2D((w/2, h/2), 0., 5/4.9), (w, h))
        frames = np.stack([gray, moved, moved, gray, moved])
        np.repeat(np.repeat(frames, 2, 1), 2, 2).tofile(self.root/"left.u8")
        rows = [self.row(i, batch=[], pose=None, depth_valid=w*h, tracking="SEARCHING")
                for i in (0, 1, 2, 3, 6)]
        (self.root/"depth.u16").write_bytes(b"")
        with self.assertRaises(Invalid):
            roles.analyze(meta, rows, self.root)
        depth.tofile(self.root/"depth.u16")
        result = roles.analyze(meta, rows, self.root)
        self.assertEqual(result["stereo_intervals"], 1)
        self.assertFalse(result["observed"]["batch_imu"])
        obs = [json.loads(s) for s in (self.root/"roles.jsonl").read_text().splitlines()]
        self.assertAlmostEqual(obs[1]["vo"]["forward_mps"], 2., delta=.2)
        self.assertEqual(result["repeated_frames"], 1)
        self.assertTrue(obs[2]["repeated"])
        self.assertFalse(obs[3]["repeated"])
        self.assertEqual([r["vo"] for r in obs[2:]], [None, None, None])
        self.assertIsNone(roles.stereo_motion(cv, gray, moved, depth[0]*0, roles.intrinsics(meta), .05))

    def test_discontinuity_never_spans_a_gap_loss_or_inertial_coast(self):
        rows = [self.row(i) for i in range(12)]
        rows[2]["fusion"] = "INERTIAL"
        rows[4]["confidence"] = 0
        rows[6]["tracking"] = "SEARCHING"
        rows[8]["pose"] = [0.] * 7
        rows[10]["stamp_ns"] += 40_000_000
        rows[11]["stamp_ns"] += 40_000_000
        rows[1]["imu"] = dict(stamp_ns=rows[1]["stamp_ns"]+2000)
        result = self.z.summarize(self.meta | dict(count=12), rows, self.root)
        self.assertEqual(result["intervals"]["ok"], 2)
        self.assertEqual(result["imu_after_image"], 1)
        data = [json.loads(l) for l in (self.root/"motion.jsonl").read_text().splitlines()]
        self.assertEqual([i for i,r in enumerate(data) if r["motion"]], [1,11])
        self.assertEqual(data[10]["interval"], "image_gap")
        self.assertEqual(result["abs_disagreement"], {})
        with self.assertRaises(Invalid):
            self.z.summarize(self.meta, [self.row(0), self.row(1), self.row(2, stamp_ns=10**9)], self.root)

    def test_camera_dependency_failure_stays_in_offline_process(self):
        import subprocess
        from simulation.carmaker import pix_live

        svo = self.root/"camera.svo2"
        svo.write_bytes(b"offline fixture")
        with patch.object(pix_live, "study") as drive, patch.object(
                self.z.subprocess, "run",
                side_effect=[SimpleNamespace(returncode=3), subprocess.TimeoutExpired("decoder", 1),
                             KeyboardInterrupt()]) as run:
            for error in (Invalid, Invalid, KeyboardInterrupt):
                with self.assertRaises(error):
                    self.z.study(self.root, svo)
            drive.assert_not_called()
            self.assertEqual(run.call_count, 3)
            self.assertEqual(run.call_args.args[0][-1], str(svo.resolve()))
            self.assertEqual(run.call_args.kwargs["stdin"], subprocess.DEVNULL)
            self.assertFalse(list(self.root.rglob("summary.json")))

    def test_rotation_lever_arm_and_pair_identity(self):
        import numpy as np
        identity = np.eye(4)
        identity[0,3] = 1
        document = dict(svo_sha256="s", manifest_sha256="b", device_sha256="d",
                        approved=True, evidence="fixture", same_capture=True,
                        camera_frame="zed_left_flu", camera_time_to_ros_sec=.005,
                        T_base_camera=identity.tolist())
        transform, delta = self.z.alignment(document,"s","b","d")
        self.assertEqual(delta, 5_000_000)
        a = self.z.transform(self.row(0,pose=[1,0,0,0,0,0,1]),transform)[0]
        h = 2**-.5
        b = self.z.transform(self.row(1,pose=[0,1,0,0,0,h,h]),transform)[0]
        m = self.z.motion(a,b,1.)
        np.testing.assert_allclose(m["displacement_m"],0,atol=1e-10)
        self.assertAlmostEqual(m["yaw_rate_rad_s"],np.pi/2)
        for bad in (dict(manifest_sha256="other"), dict(svo_sha256="other"),
                    dict(device_sha256="other"), dict(camera_time_to_ros_sec=float("nan")),
                    dict(T_base_camera=np.diag([-1,1,1,1])), dict(approved=False),
                    dict(same_capture=False)):
            with self.assertRaises(Invalid):
                self.z.alignment(document | bad,"s","b","d")

    def test_high_confidence_vertical_jump_is_not_forward_motion(self):
        rows = [self.row(i) for i in range(5)]
        for row in rows[2:]:
            row["pose"][2] = -14.
        result = self.z.summarize(self.meta | dict(count=len(rows)), rows, self.root)
        self.assertEqual(result["jumps"][0]["index"], 2)
        data = [json.loads(l) for l in (self.root/"motion.jsonl").read_text().splitlines()]
        self.assertEqual([r["interval"] for r in data], ["warmup","ok","pose_jump","warmup","ok"])
        self.assertIsNone(data[2]["motion"])
        self.assertIsNone(data[3]["motion"])
        self.assertAlmostEqual(data[4]["motion"]["forward_mps"], 2.)

    def test_only_arrived_fresh_samples_can_be_compared(self):
        event = self.z.bag.Event
        t = 10**9
        events = [event(t,t,"speed",3),event(t+1,t+20_000_000,"speed",7)]
        a,b,c = list(self.z.reference_samples(events, [t,t+20_000_000,t+200_000_000]))
        self.assertEqual(a["speed"].value,3)
        self.assertEqual(b["speed"].value,7)
        self.assertEqual(c,{})
        self.assertEqual(self.z.compare(dict(forward_mps=7),a,b,t,t+20_000_000),{})
        with self.assertRaises(Invalid):
            list(self.z.reference_samples([event(t+1,t,"speed",0)],[t]))
        with self.assertRaises(Invalid):
            list(self.z.reference_samples(events + [events[0]], [t+100_000_000]))

    def test_vehicle_bag_is_read_only_and_only_compared_after_alignment(self):
        import sqlite3
        import struct
        import numpy as np
        root = self.root / "bag"
        root.mkdir()
        (root/"metadata.yaml").write_text("rosbag2_bagfile_information: {}")
        dbfile = root/"part.db3"
        db = sqlite3.connect(dbfile)
        db.executescript("CREATE TABLE topics(id,name,type,serialization_format);"
                         "CREATE TABLE messages(id,topic_id,timestamp,data);")
        for n,(topic,(kind,typ)) in enumerate(self.z.bag.STREAMS.items()):
            db.execute("INSERT INTO topics VALUES (?,?,?,?)",(n,topic,typ,"cdr"))
            for i in range(3):
                t = self.row(i)["stamp_ns"]
                packet=bytearray(716 if kind == "odom" else 40)
                struct.pack_into("<4sII",packet,0,b"\0\1\0\0",t//10**9,t%10**9)
                if kind == "odom":
                    packet[12:34]=b"\4\0\0\0map\0\12\0\0\0base_link\0"
                    struct.pack_into("<7d",packet,36,.1*i,0,0,0,0,0,1)
                elif kind == "speed":
                    packet[12:26]=b"\12\0\0\0base_link\0"
                    struct.pack_into("<f",packet,28,2.0)
                else:
                    packet=b"forbidden control input"
                db.execute("INSERT INTO messages VALUES (?,?,?,?)",(i,n,t,packet))
        db.commit()
        db.close()
        before = self.z.file_hash(dbfile)
        def decode(svo, out):
            items = [self.meta, *(self.row(i) for i in range(3))]
            (out/"zed.jsonl").write_text("".join(json.dumps(r)+"\n" for r in items))
        svo = self.root/"test.svo2"
        svo.write_bytes(b"offline fixture")
        with patch.object(self.z, "run_decoder", decode):
            a = self.z.study(self.root,svo,root)
            self.assertFalse(a["paired"])
            self.assertEqual(a["abs_disagreement"], {})
            config = self.root/"calibration.json"
            config.write_text(json.dumps(dict(
                svo_sha256=a["svo_sha256"], device_sha256=self.meta["device_sha256"],
                manifest_sha256=a["reference"]["manifest_sha256"], same_capture=True,
                approved=True, evidence="fixture", camera_frame="zed_left_flu",
                camera_time_to_ros_sec=0, T_base_camera=np.eye(4).tolist())))
            b = self.z.study(self.root,svo,root,config)
            self.assertTrue(b["paired"])
            self.assertFalse(b["execution_authorized"])
            for value in b["abs_disagreement"].values():
                self.assertEqual(value["count"],2)
                self.assertAlmostEqual(value["peak"],0.)
        self.assertEqual(self.z.file_hash(dbfile),before)


class ReferenceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        try:
            from simulation.carmaker import pix_course, pix_score
        except ImportError:
            raise unittest.SkipTest("isolated numerical tests require system numpy/scipy")
        cls.score, cls.course, cls.np = pix_score, pix_course, pix_course.np

    def test_route_csv_contract_in_python_and_cpp(self):
        import subprocess

        course = self.course
        plain = straight_route()
        self.assertEqual(plain.splitlines()[0], b"east_m,north_m,target_mps,grade_dz_ds")
        rows = course.decode(plain)
        rows[:, 3] = -.125
        learned = course.encode(self.np.c_[rows, self.np.full(len(rows), .003)])
        self.np.testing.assert_array_equal(course.decode(learned, learning=True)[:, :4], rows)
        self.assertRaises(ValueError, course.decode, learned)
        self.assertRaises(ValueError, course.decode, plain, learning=True)
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            cpp = r"""
#include "pix_reference.h"
#include <sys/resource.h>
int main(int argc, char **) {
    rlimit no_core{0,0};
    setrlimit(RLIMIT_CORE, &no_core);
    auto line = pix::load(argc > 1);
    auto p = line[21];
    return !(line.size() == 21305 && p.x == 10.5 && p.y == 0 && p.speed == 5 &&
             p.grade == (argc > 1 ? -.125 : 0.) && p.correction == (argc > 1 ? .003 : 0.));
}
"""
            exe = root / "read"
            subprocess.run(["g++", "-std=c++17", "-I", str(pix.HERE), "-x", "c++", "-", "-o", str(exe)],
                           input=cpp, text=True, check=True)
            path = root / "reference.csv"
            path.write_bytes(learned)
            subprocess.run([exe, "learn"], cwd=root, check=True)
            path.write_bytes(plain)
            subprocess.run([exe], cwd=root, check=True)
            for bad in (plain.partition(b"\n")[2].replace(b",", b" "),
                        plain.replace(b"east_m,north_m", b"north_m,east_m"),
                        plain.replace(b",5.0000000,", b",nan,", 1),
                        plain.replace(b",5.0000000,", b",-1,", 1),
                        plain.replace(b",5.0000000,", b",5,1,", 1),
                        plain[:plain.rfind(b"\n", 0, -1)], plain + b"1,2,3,4\n", learned):
                with self.assertRaises(ValueError):
                    course.decode(bad)
                path.write_bytes(bad)
                result = subprocess.run([exe], cwd=root, capture_output=True)
                self.assertNotEqual(result.returncode, 0)
                self.assertIn(b"Invalid TM99 CSV", result.stderr)

    def test_historical_route_requires_digest_and_never_replaces_current_csv(self):
        from simulation.carmaker.pix_cloud import digest

        course = self.course
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            data = straight_route()
            old = root / "reference"
            old.write_bytes(data.partition(b"\n")[2].replace(b",", b" "))
            old_sha = digest(old)
            archive = {"source": {}}
            current = {"source": {"pix_reference.h": "reader"}, "route_format": course.ROUTE_FORMAT}
            self.assertEqual(course.recorded_csv(root, archive, old_sha), data)
            self.assertEqual(course.recorded_digest(archive, data), old_sha)
            with self.assertRaises(Invalid):
                course.recorded_csv(root, current, old_sha)
            with self.assertRaises(ValueError):
                course.recorded_csv(root, {"source": current["source"]}, old_sha)
            csv = root / "reference.csv"
            csv.write_bytes(data)
            self.assertEqual(course.recorded_csv(root, current, digest(csv)), data)
            old.write_bytes(old.read_bytes() + b"\n")
            with self.assertRaises(ValueError):
                course.recorded_csv(root, archive, old_sha)

    def test_localization_study_cannot_start_b1_without_session(self):
        from autoracer import simulation

        with (
            patch.object(simulation, "SOCKET") as sock,
            patch("simulation.carmaker.pix_localization.prepare") as prepare,
        ):
            sock.is_socket.return_value = False
            with self.assertRaisesRegex(Invalid, "4090"):
                pix.experiment("reliability")
            prepare.assert_not_called()
        with self.assertRaises(ValueError):
            model.performance_header(telemetry=True, consistency=True)
        with self.assertRaises(ValueError):
            model.performance_header(telemetry=True, spatial=True, selection=[0.06, 0.10, -1])

    def test_distinct_simulation_and_recorded_sensor_commands(self):
        from autoracer.__main__ import main
        from simulation.carmaker import pix_localization as pl

        with (
            patch.object(pl, "campaign", return_value={"passed": True}) as study,
            patch.object(pl, "sensor_campaign", return_value={"passed": True}) as replay,
            patch("simulation.carmaker.pix_live.study",return_value={"passed":True}) as live,
            patch("sys.path", list(sys.path)),
            redirect_stdout(io.StringIO()),
        ):
            for mode, road in (("reliability", True), ("localization", False)):
                self.assertEqual(main(["sim", "pix", mode]), 0)
                study.assert_called_once_with(road=road)
                study.reset_mock()
            replay.assert_not_called()
            self.assertEqual(main(["sim", "pix", "sensor-replay"]), 0)
            replay.assert_called_once_with()
            study.assert_not_called()
            live.assert_not_called()
            self.assertEqual(main(["sim","pix","sensors"]),0)
            live.assert_called_once_with("race", max_kmh=60)
            for case in ("raw", "stop", "nominal", "fog",
                         *("pace-probe-" + key for key in pix.SENSOR_PROBES)):
                live.reset_mock()
                self.assertEqual(main(["sim","pix","sensors","--case",case]),0)
                live.assert_called_once_with(case, max_kmh=60)
            live.reset_mock()
            self.assertEqual(main(["sim","pix","sensors","--case","pace","--max-kmh","54"]),0)
            live.assert_called_once_with("pace", max_kmh=54)
            with self.assertRaises(Invalid):
                pix.experiment("bench", max_kmh=60)
            with self.assertRaises(Invalid):
                pix.experiment("bench", sensor_case="raw")
            replay.assert_called_once_with()
            study.assert_not_called()

    def test_raw_imu_deskew_and_time_bounds(self):
        import numpy as np
        from simulation.carmaker.pix_stream import Inertial, TIMED, read_frame

        imu = [0., 0., 0., 0., 0., 9.80665]
        frame = dict(tick=5, imu=imu, steer=[0.]*4, wheels=[0.]*4, fix=None, n=2)
        history = Inertial()
        self.assertEqual(history.level(frame)["imu"][:2], [0.,0.])
        with self.assertRaises(ValueError):
            Inertial().level(dict(frame,wheels=[2.]*4))
        pts = np.zeros(2, TIMED)
        pts["offset_ns"] = [-80000000,0]
        pts["xyz"][:,0] = [10.8,10.]
        def packet():
            return io.BytesIO(json.dumps(frame).encode()+b"\n"+pts.tobytes())
        with self.assertRaises(ValueError):
            Inertial().deskew(pts, [0.,0.,*imu], 10)
        for _ in range(4):
            history.deskew(pts[:0], [0.,0.,*imu], 10)
        _, scan = read_frame(packet(),5)
        np.testing.assert_allclose(history.deskew(scan,[0.,0.,*imu],10)[:,0],10,atol=1e-6)
        for offset in (-100000001,1):
            pts["offset_ns"][0]=offset
            with self.assertRaises(ValueError):
                read_frame(packet(),5)

    def test_rejected_scan_cannot_train_circumference(self):
        from simulation.carmaker.pix_stream import RollingScale

        for blocked in ("scan", "fix", "none"):
            scale = RollingScale()
            for j in range(801):
                dec = dict(fix=blocked!="fix",scan=not (blocked=="scan" and j%100==95),
                           fix_fault=0)
                scale.validated(j,10.,0.,[.198*j,0.] if j%5==0 else None,dec)
            if blocked=="none":
                self.assertEqual(scale.windows,8)
                self.assertLess(scale.value,1.)
            else:
                self.assertEqual((scale.windows,scale.value),(0,1.))

    def test_deadline_queue_discards_backlog_and_stale_observations(self):
        from simulation.carmaker.pix_live import scan_schedule

        rows = [dict(match_ms=None, compute_ms=.1, ndt=None) for _ in range(36)]
        for i, cost in ((0, 215.), (5, 40.), (10, 60.), (15, 160.), (25, 161.)):
            rows[i].update(match_ms=cost / 2, compute_ms=cost, ndt=[0, 0, 0])
        events, stale, dropped = scan_schedule(rows)
        self.assertEqual(events, {14: 10, 23: 15})
        self.assertEqual((stale, dropped), (2, 1))
        rows[0]["compute_ms"] = float("nan")
        with self.assertRaises(ValueError):
            scan_schedule(rows)

    def test_concurrent_scan_pipeline_never_reuses_stale_data_or_partial_motion(self):
        import queue
        from tests.tm99_timing import eligible, scan_prior, submit_sweep

        scan = dict(ndt=[1., 2., .1, 4.], refined=None, blocked_start=False)
        replies = {0: (10, scan), 5: (101, scan), 10: (80, dict(scan, blocked_start=True))}
        self.assertEqual(eligible(replies, 5, 10)["stamp"], 0)
        self.assertIsNone(eligible(replies, 6, 100))
        self.assertIsNone(eligible(replies, 10, 100))
        self.assertIsNone(eligible(replies, 15, 100))
        self.assertIsNone(eligible(replies, 20, 100))
        feedback = dict(tick=20, output=[1., 2., .4, 1., 0.], height=4.)
        self.assertEqual(scan_prior(feedback, 20), [1., 2., 4., .4])
        with self.assertRaises(ValueError):
            scan_prior(feedback, 19)
        with self.assertRaises(ValueError):
            scan_prior(dict(feedback, height=float("nan")), 20)
        feedback["output"][4] = 1.
        self.assertIsNone(scan_prior(feedback, 20))
        # Backpressure may discard a sweep. It cannot crash the controller or
        # leave five nonconsecutive gyro readings for the next deskew.
        channel = queue.Queue(1)
        motion = [(i, [0.] * 8, 9.) for i in range(1, 16)]
        self.assertTrue(submit_sweep(channel, 5, [1], motion[:5], [2]))
        self.assertFalse(submit_sweep(channel, 10, [1], motion[5:10], [2]))
        self.assertEqual(channel.get_nowait()[0], 5)
        with self.assertRaises(ValueError):
            submit_sweep(channel, 15, [1], motion[9:14], [2])
        self.assertTrue(submit_sweep(channel, 15, [1], motion[10:], [2]))
        self.assertEqual([t for t, _, _ in channel.get_nowait()[2]], list(range(11, 16)))

    def test_concurrent_replay_must_match_the_case_and_full_recording(self):
        from simulation.carmaker.pix_live import concurrent_passed, conditions

        case = conditions("pace-stop")
        report = dict(
            case="pace-stop", passed=True, ticks=2924, timed=2914, late=0,
            source_sha256="source", locked=True, fault_to_command_ms=220.7,
        )
        self.assertTrue(concurrent_passed(report, case, "source", 2924))
        self.assertFalse(concurrent_passed(None, case, "source", 2924))
        for change in (
            dict(case="stop"), dict(locked=False), dict(late=1), dict(timed=2913),
            dict(source_sha256="stale"), dict(fault_to_command_ms=320.01),
            dict(fault_to_command_ms=-20), dict(passed=False),
        ):
            self.assertFalse(concurrent_passed(report | change, case, "source", 2924))

    def test_recorded_alignment_does_not_restore_masked_or_rejected_data(self):
        from simulation.carmaker import pix_sensors as sensors

        np = self.np
        stream = np.zeros((1100, 9))
        stream[::5, 7] = 1
        stream[2::10, 8] = 1
        stream[2::10, 5:7] = [1.5, .6]
        fit = np.zeros((220, 7))
        fit[:, -1] = 1
        stream[110, 7] = 0
        for name in ("dual", "ndt_gap", "stale", "clock_jump"):
            x = sensors.verify_matches(stream, fit, name)
            self.assertTrue(x[110, 7])
            self.assertFalse(np.any(x[300:450, 7]))
            self.assertFalse(np.any(x[300:450, 2:5]))
        x = sensors.verify_matches(stream, fit, "bias_25")
        self.assertFalse(x[300:450, 7].any())
        x = sensors.verify_matches(stream, fit, "ramp_25")
        self.assertTrue(x[::5, 7].all())
        self.assertFalse(x[:, 2:5].any())
        ages = np.zeros(len(stream))
        ages[2:33:10] = [-.02, .18, float("nan"), .16]
        adjusted, offsets = sensors.receiver_alignment(stream, ages, [1.3, .5])
        self.assertFalse(adjusted[:32, 5:7].any())
        self.assertFalse(adjusted[:32, 8].any())
        self.assertEqual(adjusted[32, 8], 1)
        self.assertAlmostEqual(offsets[200, 0], .2)
        stream[502:, 5] += 1.
        changed, after = sensors.receiver_alignment(stream, ages, [1.3, .5])
        np.testing.assert_array_equal(changed[:502], adjusted[:502])
        np.testing.assert_array_equal(offsets, after)

    def test_repeated_scan_fault_requires_two_consecutive_confirmations(self):
        from simulation.carmaker import pix_sensors as sensors

        np = self.np
        live = np.zeros((1100, 9))
        live[::5, 7] = 1
        # The disagreement decreases after two bad scans. The first
        # plausible point must not reset the 320 ms watchdog.
        live[300:310:5, 3] = .25
        fits = np.zeros((220, 7))
        fits[:, 6] = 1
        replay = sensors.verify_matches(live, fits, "clear")
        self.assertFalse(replay[300:315, 7].any())
        self.assertTrue(replay[315, 7])
        fits[63, 6] = 0
        replay = sensors.verify_matches(live, fits, "clear")
        self.assertFalse(replay[300:325, 7].any())
        self.assertTrue(replay[325, 7])
        live[305, 3] = 0
        replay = sensors.verify_matches(live, fits, "clear")
        self.assertTrue(replay[305, 7])

    def test_recorded_icp_never_resets_to_a_distant_match(self):
        from scipy.spatial.transform import Rotation
        from simulation.carmaker import pix_sensors as sensors

        np = self.np
        rows = [
            dict(window=0, frame=i, speed=0., pose=[float(i > 0), 0., 0., 0.])
            for i in range(sensors.WARMUP + 2)
        ]
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            (root / "windows.json").write_text('[{"initial":[0,0,0,0,0]}]')
            np.save(root / "gyro0.npy", np.zeros(5 * len(rows)))
            def fit(tree, points, center, rotation, iterations):
                return center, rotation, True
            with (
                patch.object(sensors, "scan", return_value=np.array([[5., 0., 0.]])),
                patch.object(sensors, "register_cloud", side_effect=fit),
            ):
                aligned = sensors.align_scans(root, 0, rows, "ndt", None)
                np.testing.assert_array_equal(aligned[:2, 0], 0.)
                for row in rows:
                    row["pose"] = None
                with patch.object(sensors, "start_search", return_value=None):
                    aligned = sensors.align_scans(root, 0, rows, "ndt", None)
                    self.assertFalse(aligned[:, -1].any())
                seed = (np.array([3., 2., 0.]), Rotation.identity())
                with patch.object(sensors, "start_search", return_value=seed):
                    aligned = sensors.align_scans(root, 0, rows, "ndt", None)
                    np.testing.assert_array_equal(aligned[:2, 0], 3.)
                    self.assertTrue(aligned[:2, -1].all())

    def test_alternate_pace_table_preserves_geometry_and_strict_cap(self):
        from simulation.carmaker import pix_live as live
        from simulation.carmaker.pix_cloud import digest

        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            # Only the immutable, digest-bound archive is in the old format.
            wet, pace = root / "buffer_rain.txt", root / "buffer.txt"
            wet.write_bytes(straight_route(10).split(b"\n", 1)[1].replace(b",", b" "))
            plan = dict(profiles=dict(shadow_protected=digest(wet)))
            self.assertEqual(live.protected_profile(root, plan, live.conditions("race")), straight_route(10))
            original = straight_route(15).split(b"\n", 1)[1].replace(b",", b" ")
            pace.write_bytes(original)
            plan["profiles"]["clean_protected"] = digest(pace)
            for name in ("pace", "pace-raw", "pace-fog", "pace-nominal"):
                self.assertEqual(live.protected_profile(root, plan, live.conditions(name)), straight_route(15))
            for invalid in (b"0 0 15.01 0", b"2 0 14 0", b"0 0 14 .2"):
                pace.write_bytes(invalid + b"\n" + original.split(b"\n", 1)[1])
                plan["profiles"]["clean_protected"] = digest(pace)
                with self.assertRaises(ValueError):
                    live.protected_profile(root, plan, live.conditions("pace"))

    def test_sensor_speed_limits_bind_plan_and_prevent_relabeling(self):
        from simulation.carmaker import pix_live as live

        plan = {"limits": {"peak_mps": 15.5, "deadline_s": .32}}
        for cap in (10, 20, 54, 60):
            case = live.conditions("pace-stop", cap)
            live.validate_conditions(case)
            self.assertEqual(case["loss"], 2600)
            early = live.conditions("pace-brake", cap)
            self.assertEqual(early, case | {"name": "pace-brake", "loss": 600})
            self.assertEqual(live.active_limits(plan, case), {"peak_mps": cap/3.6, "deadline_s": .32})
            with self.assertRaises(ValueError):
                live.validate_conditions(case | {"strict_peak_mps": cap/3.6 + .5})
        for invalid in (0, -1, 9, 61, 54.5, True, None):
            with self.assertRaises(ValueError):
                live.conditions("pace", invalid)
        archived = live.conditions("pace", 54)
        del archived["max_kmh"]
        live.validate_conditions(archived, archived=True)
        self.assertEqual(live.active_limits(plan, archived)["peak_mps"], 15.5)
        with self.assertRaises(ValueError):
            live.validate_conditions(archived)
        with self.assertRaises(ValueError):
            live.validate_conditions(archived | {"strict_peak_mps": 60/3.6}, archived=True)

    def test_comparison_speed_and_sensor_binding(self):
        from simulation.carmaker import pix_live as live
        from autoracer.__main__ import main

        with patch.object(live, "compare", return_value={"passed": True}) as paired:
            for mode in ("prepare", "compare"):
                pix.experiment(mode)
                paired.assert_called_once_with(prepare_only=mode == "prepare")
                paired.reset_mock()
                with self.assertRaises(Invalid):
                    pix.experiment(mode, max_kmh=55)
                paired.assert_not_called()
        with (patch.object(live, "study", return_value={"passed":True}) as study,
              patch("sys.path", list(sys.path)), redirect_stdout(io.StringIO())):
            for name, key in live.COMPARISON.items():
                if name == "pace":
                    continue
                self.assertEqual(main(["sim","pix","sensors","--case",name]),0)
                study.assert_called_with(name, max_kmh=60)
                case = live.conditions(name)
                self.assertEqual(case, live.conditions("pace") | dict(name=name, speed_profile=key))
                with self.assertRaises(ValueError):
                    live.validate_conditions(case | dict(speed_profile="clean_protected"))
                with self.assertRaises(ValueError):
                    live.conditions(name, 54)

    def test_thu_fit_is_bounded_and_pins_untrusted_samples(self):
        np = self.np
        n = 301
        a = np.zeros((n, 5))
        a[:, 0] = a[:, 1] = np.arange(n)
        e = np.full((n, 8), 4.)
        e[:, 7] = 2.5
        corridor = np.tile([2.4, 4.], (n, 1))
        m = np.zeros((n, 8))
        m[:, 0], m[:, 4] = a[:, 0], 1
        m[:150, 2], m[150:, 2] = 4., -4.
        m[150, 4] = 0
        xy, adjusted = self.course.fit_thu(a, e, m, corridor, a[:, 1:3])
        np.testing.assert_array_equal(xy[[0,150,-1]], a[[0,150,-1], 1:3])
        self.assertAlmostEqual(xy[60, 1], .7, places=3)
        self.assertAlmostEqual(xy[240, 1], -.8, places=3)
        np.testing.assert_allclose(xy[:, 1], adjusted[:, 6])
        self.assertLessEqual(xy[:, 1].max(), .700001)
        self.assertGreaterEqual(xy[:, 1].min(), -.800001)
        corridor[150] = [.1, 4]
        with self.assertRaises(ValueError):
            self.course.fit_thu(a, e, m, corridor, a[:, 1:3])

    def test_compare_freezes_pair_and_never_awards_failed_runs(self):
        from simulation.carmaker import pix_live as live, pix_gnss, pix_report
        from simulation.carmaker.pix_cloud import save, digest

        np = self.np
        profiles = {k: self.course.decode(straight_route(10+i))
                    for i, k in enumerate(live.COMPARISON.values())}
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            source = root / pix_gnss.ARCHIVED
            source.mkdir()
            save(source/"plan.json", {"joint_sha256": "road"})
            invoked = []
            def study(name, *, max_kmh):
                self.assertEqual(max_kmh, 60)
                invoked.append(name)
                folder = root / name
                folder.mkdir(exist_ok=True)
                comparison = sorted(root.glob("compare-series-*/plan.json"), key=lambda f:f.stat().st_mtime_ns)[-1]
                key = live.COMPARISON[name]
                ref = comparison.parent/(key+".csv")
                self.assertEqual(ref.read_bytes(), self.course.encode(profiles[key]))
                save(folder/"plan.json", dict(source={}, conditions=live.conditions(name),
                     active_reference=digest(ref) if not wrong else "changed"))
                save(folder/"summary.json", dict(run=name, passed=name=="pace", finished=finished,
                    checks=dict(time=name=="pace"), full_s=912. if finished else None,
                    gate_interval_s=870. if finished else None, peak_kmh=59., lateral_p95_m=.1,
                    lateral_max_m=.25, min_margin_m=.6, held_margin_m=.55, unloaded_s=0.))
                return {"summary": str(folder/"summary.json")}

            with (patch.object(pix, "ARCHIVE", root), patch.object(pix, "SOCKET") as sock,
                  patch.object(pix_gnss, "PLAN_HASH", digest(source/"plan.json")),
                  patch.object(live, "comparison_references", return_value=(
                      {"raw_eligible": False}, np.zeros((2,8)), profiles)),
                  patch.object(live, "source_inputs", return_value={}),
                  patch.object(pix_report, "sensor_comparison", return_value=root/"TM99-60.html") as report,
                  patch.object(live, "study", side_effect=study), redirect_stdout(io.StringIO())):
                sock.is_socket.return_value = False
                pix.experiment("prepare", max_kmh=60)
                self.assertRaises(Invalid, pix.experiment, "compare")
                self.assertFalse(invoked)
                sock.is_socket.return_value = True
                finished, wrong = False, False
                result = pix.experiment("compare")
                self.assertEqual(invoked, ["pace", "pace-thu"])
                self.assertFalse(result["passed"])
                self.assertIsNone(result["thu_minus_pace_gate_s"])
                report.assert_not_called()
                finished = True
                result = pix.experiment("compare", max_kmh=60)
                report.assert_called_once()
                self.assertIsNone(result["thu_minus_pace_gate_s"])
                self.assertTrue(result["report"].endswith("TM99-60.html"))
                report.reset_mock()
                wrong = True
                with self.assertRaisesRegex(ValueError, "comparison inputs changed"):
                    pix.experiment("compare")
                report.assert_not_called()

    def test_thu_demand_is_applied_before_braking(self):
        np = self.np
        a = np.zeros((450, 4))
        a[:, 1] = np.arange(len(a))
        requested = np.full(len(a), 17.)
        requested[200] = 6.
        with patch.object(self.course, "road_samples", return_value=(None, [0], np.zeros(1), None)):
            def plan():
                return self.course.envelope(a, a[:, 1:3], max_speed=60/3.6, requested=requested)[:, 2]
            v = plan()
            self.assertAlmostEqual(v.max(), 60 / 3.6)
            self.assertEqual(v[200], 6.)
            self.assertLess(v[199], 7.)
            self.assertLess(v[201], 7.)
            self.assertTrue(np.all(v <= requested))
            for invalid in (np.nan, -1):
                requested[200] = invalid
                with self.assertRaises(ValueError):
                    plan()

    def test_planned_times_use_arc_length_shared_gates_and_frozen_files(self):
        from simulation.carmaker import pix_live, pix_report
        from simulation.carmaker.pix_cloud import digest

        np = self.np
        with tempfile.TemporaryDirectory() as tmp:
            directory = Path(tmp)
            r = self.course.decode(straight_route(10))
            r[[0, -1], 2] = 0.
            station = r[:, 0].copy()
            manifest = {"profiles": {}}
            for key in pix_live.COMPARISON.values():
                data = r.copy()
                if key in ("thu_geometry", "thu_adapted"):
                    data[:, 0] *= 1.1
                path = directory / (key + ".csv")
                path.write_bytes(self.course.encode(data))
                manifest["profiles"][key] = digest(path)
            def calculate():
                return pix_report.planned_intervals(directory, manifest, station, [4., 104.])
            intervals = calculate()
            self.assertAlmostEqual(intervals["ours"], 10.)
            self.assertAlmostEqual(intervals["thu_geometry"], 11.)
            key = "thu_geometry"
            path = directory / (key + ".csv")
            path.write_bytes(self.course.encode(r))
            self.assertRaises(ValueError, calculate)
            r[10, 2] = 17.
            path.write_bytes(self.course.encode(r))
            manifest["profiles"][key] = digest(path)
            self.assertRaises(ValueError, calculate)

    def test_sensor_envelope_replans_only_within_grip_and_braking_limits(self):
        np = self.np
        a = np.zeros((600, 4))
        angles = np.clip(np.arange(len(a)) - 275, 0, 50) / 20
        xy = np.cumsum(np.c_[np.cos(angles), np.sin(angles)], axis=0)
        # Use a smooth synthetic bend between long straights, without a road file.
        with patch.object(self.course, "road_samples", return_value=(None, [0], np.zeros(1), None)):
            for cap in (10, 20, 54, 60):
                limit = cap / 3.6
                ref = self.course.envelope(a, xy, lateral=4.7, max_speed=limit)
                np.testing.assert_array_equal(ref[:, :2], xy)
                v = ref[:, 2]
                self.assertEqual(v[0], 0.)
                self.assertEqual(v[-1], 0.)
                self.assertEqual(v.max(), limit)
                self.assertAlmostEqual(v[300], min(limit, np.sqrt(4.7 * 20)))
                self.assertLessEqual(np.max(np.diff(v**2)), 2*1.85 + 1e-8)
                self.assertGreaterEqual(np.min(np.diff(v**2)), -2*2.6 - 1e-8)

    def test_sensor_speed_gate_uses_solver_peak_even_between_control_samples(self):
        np = self.np
        a = np.zeros((100, 5))
        a[:, 0] = a[:, 1] = np.arange(100)
        e = np.full((100, 8), 5.)
        ref = np.c_[a[:, 1:3], np.ones(100), np.zeros(100)]
        q = np.zeros((100, 26))
        q[:, 0] = np.arange(100) * .02
        q[:, 1] = q[:, 0] + 10.
        q[:, 5] = 1.
        for cap in (10, 20, 54, 60):
            for delta in (0., .000001):
                q[:, 23] = cap/3.6 + delta
                score, _ = self.score.evaluate(a, e, [1., 98.], ref, q, peak_limit=cap/3.6)
                self.assertEqual(score["checks"]["speed"], delta == 0.)

    def test_calibrate_low_speed_by_distance_and_reset_on_scan_loss(self):
        from simulation.carmaker.pix_stream import RollingScale

        for speed in (2.4, 5.2):
            for interrupted in (False, True):
                scale = RollingScale()
                for tick in range(1051):
                    scan = tick % 5 == 0 and not (interrupted and tick % 105 == 0)
                    xy = [speed * tick * .02 * .99, 0.] if scan else None
                    scale.validated(tick, speed, 0., xy, dict(fix=True, fix_fault=0, scan=scan))
                    if tick * .02 * speed < 12:
                        self.assertEqual(scale.windows, 0)
                if interrupted:
                    self.assertEqual(scale.windows, 0)
                    self.assertEqual(scale.value, 1.)
                else:
                    self.assertGreaterEqual(scale.windows, 3)
                    self.assertAlmostEqual(scale.value, .99, delta=.001)

    def test_cold_start_and_quality_require_fixed_seed(self):
        from simulation.carmaker import pix_stream as flow, pix_world as world

        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "reference.csv").write_bytes(straight_route())
            (root/"feedback.h").write_text(model.performance_header(
                telemetry=True, spatial=True, selection=[.06, .1, 0], consistency=True,
                response=[.0001, .15, .001, .4, -.003], slow=[.0002, .17, .001, .4, -.005],
                slip=[[0.]*5, [0.]*5])+"constexpr int max_fix_age=8;\n")
            world.build(root,"pix_feedback")
            for quality in (None, 1, 2, 3, 4, 5, 6, 0):
                def read_frame(_, tick):
                    if tick > 105:
                        return None
                    obs = None if quality is None else [tick, quality, 0., 0., 0., 0.]
                    points = self.np.zeros(200 if not tick % 5 else 0, dtype=world.TIMED)
                    points["xyz"] = 5.
                    return dict(imu=[0., 0., 0., 0., 0., 9.81], wheels=[0.]*4,
                                steer=[0.]*4, fix=obs), points

                calls, outputs = [], []
                with (patch.object(flow, "read_frame", read_frame), redirect_stdout(io.StringIO())):
                    flow.run(root, calls.append, lambda *_: [0., 0., 0., 0.], lambda *_: None,
                             lambda *args: outputs.append(args[-1]),
                             SimpleNamespace(refine=lambda *_: [0., 0., 0.]))
                self.assertEqual(len(calls), int(quality == 0))
                if quality == 0:
                    self.assertTrue(outputs[-1][3] and outputs[-1][10])
                else:
                    self.assertTrue(all(not row[3] and not row[6] and row[7] > 0 for row in outputs))
                    self.assertEqual(next(i for i, row in enumerate(outputs) if row[4]), 100)

            drive = flow.Feedback(root)
            try:
                drive.update(0, 0., 0., None, [0.,0.,0.])
                for tick, quality in enumerate((1, 2, 3, 4, 5, 6, 0), 1):
                    report = drive.update(tick, 0., 0., [tick, quality, 0., 0.], None)
                    self.assertEqual(bool(report[10]), quality == 0)
                    self.assertEqual(drive.decisions["fix"], quality == 0)
            finally:
                drive.close()

    def test_direct_ndt_pose_and_lidar_motion_isolation(self):
        from simulation.carmaker import pix_stream as flow, pix_world as world, pix_live as live

        for mode in ("pace-outage", "pace-ndt", "pace-lidar"):
            trial = live.conditions(mode)
            self.assertEqual(trial["gnss_cut"], 3)
            with self.assertRaises(ValueError):
                live.validate_conditions(trial | {"gnss_cut": 6})
            with tempfile.TemporaryDirectory() as directory:
                root = Path(directory)
                (root / "reference.csv").write_bytes(straight_route())
                (root/"feedback.h").write_text(model.performance_header(
                    telemetry=True, spatial=True, selection=[.06, .1, 0], consistency=True,
                    response=[.0001, .15, .001, .4, -.003], slow=[.0002, .17, .001, .4, -.005],
                    slip=[[0.]*5, [0.]*5])+"constexpr int max_fix_age=8;\n"
                    + live.localization_flags(trial) + "#define PIX_FIXED_RADIUS 1\n")
                world.build(root, "pix_feedback")
                drive = flow.Feedback(root)
                try:
                    self.assertFalse(drive.calibrate)
                    drive.update(0, 0., 0., None, [0.,0.,0.])
                    for j in range(1,6):
                        y = drive.update(j, 0., 0., None, [.1, 0., .01] if j == 5 else None)
                    if mode == "pace-outage":
                        self.assertTrue(0. < y[0] < .1)
                        continue
                    self.assertEqual(y[:3], [.1, 0., .01])
                    y = drive.update(6, 4., .2, None, None)
                    if mode == "pace-lidar":
                        self.np.testing.assert_allclose(y[:3], [.12, 0., .012], atol=1e-10)
                    else:
                        self.assertGreater(y[0], .17)
                    with self.assertRaises(ValueError):
                        drive.update(7, 4., 0., [7, 0, 0., 0.], None)
                    with self.assertRaises(ValueError):
                        drive.update(7, 4., 0., None, [.1, 0., 0.], [.2, 0., 0.])
                finally:
                    drive.close()

    def test_outage_reference_matches_accepted_position_and_keeps_jump_veto(self):
        from simulation.carmaker import pix_stream as flow, pix_world as world, pix_live as live

        for mode in ("pace-outage", "pace-guard", "pace-manual"):
            trial = live.conditions(mode)
            with tempfile.TemporaryDirectory() as directory:
                root = Path(directory)
                (root / "reference.csv").write_bytes(straight_route())
                (root/"feedback.h").write_text(model.performance_header(
                    telemetry=True, spatial=True, selection=[.06, .1, 0], consistency=True,
                    response=[.0001, .15, .001, .4, -.003], slow=[.0002, .17, .001, .4, -.005],
                    slip=[[0.]*5, [0.]*5])+"constexpr int max_fix_age=8;\n"
                    + live.localization_flags(trial) + "#define PIX_FIXED_RADIUS 1\n")
                world.build(root, "pix_feedback")
                drive = flow.Feedback(root)
                try:
                    self.assertEqual(drive.seed, trial.get("manual_seed"))
                    if mode == "pace-manual":
                        self.assertEqual(trial["gnss_cut"], 0)
                        with self.assertRaises(ValueError):
                            drive.update(0, 0., 0., [0, 0, 0., 0.], None)
                    for tick in range(21):
                        raw = {0: 0., 5: .12, 10: -.12, 15: 0., 20: .24}.get(tick)
                        ndt = [0., raw, 0.] if raw is not None else None
                        ref = [0., .24 if tick == 15 else 0., 0.] if ndt else None
                        drive.update(tick, 0., 0., None, ndt, ref)
                        if tick in (0, 5):
                            self.assertTrue(drive.decisions["scan"])
                        if tick == 10:
                            self.assertEqual(drive.decisions["scan"], mode != "pace-outage")
                        if tick in (15, 20) and mode != "pace-outage":
                            self.assertEqual(drive.decisions["scan_fault"], 1)
                            self.assertFalse(drive.decisions["scan"])
                finally:
                    drive.close()

    def test_simultaneous_sources_and_wrong_fix(self):
        from simulation.carmaker import pix_stream as flow, pix_world as world

        seed = [0., 0., 1., 0.]
        good = [.03, .02, .01, 1.]
        self.assertTrue(flow.initial_agreement(seed, good, [.03, .01, 1.]))
        for bad in ([.8, 0., 0., 1.], [0., 0., .15, 1.], [0., 0., 0., 3.]):
            self.assertFalse(flow.initial_agreement(seed, bad, [0., 0., 1.]))
        self.assertFalse(flow.initial_agreement(seed, good, None))
        self.assertFalse(flow.initial_agreement(seed, good, [5., 0., 1.]))
        with tempfile.TemporaryDirectory() as d:
            root=Path(d)
            (root / "reference.csv").write_bytes(straight_route())
            (root/"feedback.h").write_text(model.performance_header(
                telemetry=True,spatial=True,selection=[.06,.10,0],consistency=True,
                response=[.0001,.15,.001,.4,-.003],slow=[.0002,.17,.001,.4,-.005],
                slip=[[0.]*5,[0.]*5])+"constexpr int max_fix_age=8;\n")
            world.build(root,"pix_feedback")
            for activation in (25, 105):
                f = flow.Feedback(root)
                try:
                    for i in range(activation):
                        y = f.update(i, 0., 0., None, None)
                        self.assertEqual(y[6], 0.)
                        self.assertGreater(y[7], 0.)
                    y = f.update(activation, 0., 0., None, [0., 0., 0.])
                    self.assertEqual(bool(y[4]), activation > 100)
                    self.assertEqual(y[6] > 0., activation < 100)
                finally:
                    f.close()
            for gnss in (None,[5,0,0,0]):
                f=flow.Feedback(root)
                try:
                    f.update(0,0,0,None,[0,0,0])
                    for t in range(1,5):
                        f.update(t,0,0,None,None)
                    y=f.update(5,0,0,gnss,[0,1,0])
                    self.assertFalse(f.decisions["scan"])
                    self.assertEqual(f.decisions["fix"],bool(gnss))
                    self.assertEqual(y[9],5 if gnss else 0)
                    for t in range(6,60):
                        y=f.update(t,0,0,[t,0,0,.5],[0,0,0] if t%5==0 else None)
                        self.assertFalse(f.decisions["fix"])
                        self.assertEqual(y[1],0)
                        self.assertFalse(y[4])
                finally:
                    f.close()
            f = flow.Feedback(root)
            try:
                for t in range(23):
                    delayed = t in (8, 9, 12, 15)
                    stamp = {8: 0, 9: 0, 12: 4, 15: 5}.get(t)
                    y = f.update(t, 0., 0., None, [0., 0., 0.] if delayed else None,
                                 scan_stamp=stamp)
                    self.assertEqual(f.decisions["scan"], t in (8, 12))
                    self.assertEqual(bool(y[4]), t >= 20)
                with self.assertRaises(ValueError):
                    f.update(23, 0., 0., None, [0., 0., 0.], scan_stamp=24)
            finally:
                f.close()

    def test_failure_stop_measures_travel_and_latch(self):
        import numpy as np
        from simulation.carmaker.pix_live import fault_checks

        q=np.zeros((100,26))
        q[:30,5]=10
        q[16:,8]=.55
        def checks(t):
            return fault_checks(q,t,0,dict(deadline_s=.32,stop_distance_m=40))["checks"]
        self.assertTrue(all(checks(16).values()))
        self.assertFalse(checks(17)["deadline"])
        self.assertFalse(checks(None)["latched"])
        q[40,7]=.01
        self.assertFalse(checks(16)["latched"])
        q[30,1]=21
        self.assertFalse(checks(16)["stop_distance"])

    def test_closed_loop_payload_and_entry_guards(self):
        from autoracer import simulation
        from simulation.carmaker.transport import launch

        replay = (2, True, b"observations")
        with (
            tempfile.TemporaryDirectory() as temp,
            patch.object(pix, "ARCHIVE", Path(temp)),
            patch.object(pix, "SOCKET") as sock,
            patch.object(pix, "extract_trace"),
            patch.object(pix.subprocess, "run", return_value=SimpleNamespace(returncode=0)) as run,
        ):
            sock.is_socket.return_value = True
            options = dict(controller="lqt", research=True, joint=b"surface", replay=replay)
            for bad in (dict(joint=None), dict(stress=True), dict(controller="pursuit")):
                with self.assertRaisesRegex(Invalid, "联合路面"):
                    pix.trial("nominal", b"route", **(options | bad))
            self.assertTrue(launch("rc", "a" * 64)[-1].endswith(" rc"))
            with patch("scripts.pack_plan5.pack", return_value=simulation.plan5.BUNDLE):
                simulation.verify_local()
            run.assert_not_called()
            with self.assertRaises(ValueError):
                pix.trial("nominal", b"route", **options)
            run.assert_not_called()
            route = straight_route()
            dest = pix.trial("nominal", route, **options)
            self.assertEqual((dest / "reference.csv").read_bytes(), route)
            self.assertFalse((dest / "reference").exists())
            run.assert_called_once()
            items = json.loads(run.call_args.kwargs["input"])
            self.assertEqual(bytes.fromhex(items["reference.csv"]), route)
            self.assertNotIn("reference", items)
            self.assertEqual(bytes.fromhex(items["pix_reference.h"]), (pix.HERE / "pix_reference.h").read_bytes())
            self.assertIn("pose_filter.hpp", items)
            self.assertIn("pix_observer.h", items)
            self.assertNotIn("pix_selection.h", items)
            self.assertIn(b"#define PIX_REPLAY 1", bytes.fromhex(items["spec.h"]))
            self.assertEqual(bytes.fromhex(items["observations"]), replay[2])

    def test_pp7_clock_deduplicates_and_never_uses_future_fix(self):
        from simulation.carmaker.pix_gnss import timing

        stamps = [
            (0, 0.095, 0, 0.001, 0.001),
            (0, 0.03, 0, 0.001, 0.001),
            (200000000, -0.01, 0, 0.001, 0.001),
            (600000000, 0.02, 0, 0.001, 0.001),
        ]
        periods, stats = timing(stamps)
        self.assertEqual(periods, [[10, 2], [20, 0]])
        self.assertEqual(stats["negative_offsets"], 1)
        with self.assertRaisesRegex(ValueError, "off-grid"):
            timing(stamps + [(601000000, 0.01, 0, 0.001, 0.001)])

    def test_gnss_coverage_stress_and_clock_audit(self):
        from simulation.carmaker import pix_gnss as g

        np = self.np
        axis = np.zeros((2000, 3))
        axis[:, 0] = axis[:, 1] = np.arange(len(axis))
        a = np.zeros(len(axis), dtype=int)
        a[10:40] = 4
        event = dict(start_m=11, end_m=39)
        profile = dict(
            quality=a.tolist(),
            timing=[[10, 0], [10, 0]],
            intervals=dict(propagated=[event, event], nonfixed=[event]),
        )
        inputs = {"downhill": profile}
        scenario = g.scenario(axis, inputs, "downhill", 11, False)
        self.assertEqual([r["fraction"] for r in g.coverage(axis, scenario, profile)], [1.0] * 3)
        with self.assertRaisesRegex(ValueError, "coverage"):
            g.coverage(axis, dict(scenario, quality=np.zeros_like(a)), profile)
        samples = [g.scenario(axis, inputs, "downhill", seed, True) for seed in (11, 11, 12)]
        self.assertEqual(g.config(axis, samples[0]), g.config(axis, samples[1]))
        self.assertNotEqual(samples[0]["fault"], samples[2]["fault"])
        self.assertTrue((samples[0]["quality"] == 5).any())
        scenario["cadence"][0, 1] = 24
        tick = np.arange(160)
        states, sent, received, quality, fresh = g.expected_stream(tick, scenario)
        self.assertEqual(received[24], 0)
        self.assertFalse(fresh[24])
        self.assertTrue((states[40:90] == 6).all())
        self.assertEqual(states[90], 0)
        q = np.zeros((len(tick), 26))
        q[:, 1] = tick
        x = np.zeros((len(tick), 14))
        x[:, 0] = tick
        x[:, 4] = states == 4
        x[:, 6:12] = np.c_[tick, states, sent, received, quality, fresh & (quality == 0)]
        g.audit_receiver(q, x, axis, scenario, True)
        for i, col, value in ((10, 11, 1), (24, 11, 1), (55, 9, 60), (90, 6, 94), (21, 4, 0)):
            bad = x.copy()
            bad[i, col] = value
            with self.assertRaises(ValueError):
                g.audit_receiver(q, bad, axis, scenario, True)

    def test_receiver_propagation_and_reacquisition_cpp(self):
        import shutil
        import subprocess

        from simulation.carmaker import pix_gnss as g

        if not shutil.which("g++"):
            self.skipTest("g++ needed")
        np = self.np
        axis = np.zeros((180, 3))
        axis[:, 1] = np.arange(len(axis))
        flags = np.zeros(len(axis), dtype=int)
        flags[14:42] = 4
        flags[110:121] = 5
        profile = dict(quality=flags.tolist(), timing=[[10, 0]])
        cfg = g.scenario(axis, {"downhill": profile}, "downhill", 452, False)
        source = r"""
#include "pix_gnss.h"
#include <cassert>
int main(){
    pix::Receiver a,b;
    autoracer::localization::Observer o;
    o.started=true;
    for(int i=0;i<170;i++){
        auto raw=a.step(i,{double(i),0.,0.},50.,0.,o,false);
        auto guarded=b.step(i,{double(i),(i>=14 && i<42)?3.:0.,0.},50.,0.,o,true);
        if (i==20 || i==30 || i==40) {
            assert(raw.valid && !guarded.valid && b.quality==4);
            assert(a.measured.x==b.measured.x && a.measured.y==b.measured.y);
            assert(a.measured.x>i-.5 && a.measured.x<i+.5);
        }
        if (i==50 || i==90) assert(raw.valid && !guarded.valid && b.quality==6);
        if (i==100) assert(guarded.valid && b.quality==0);
        if (i==110) assert(!raw.valid && !guarded.valid && b.quality==5);
    }
}
"""
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            (folder / "gnss_config.h").write_bytes(g.config(axis, cfg))
            subprocess.run(
                [
                    "g++",
                    "-std=c++17",
                    "-Wall",
                    "-Wextra",
                    "-Werror",
                    "-I",
                    tmp,
                    "-I",
                    str(pix.HERE),
                    "-I",
                    str(pix.FILTER.parent),
                    "-x",
                    "c++",
                    "-",
                    "-o",
                    str(folder / "check"),
                ],
                input=source.encode(),
                check=True,
            )
            subprocess.run([str(folder / "check")], check=True)

    def test_gnss_loop_requires_session_and_audited_configuration(self):
        from simulation.carmaker import pix_gnss as g

        with patch.object(pix, "SOCKET") as sock, patch.object(g, "profiles") as data:
            sock.is_socket.return_value = False
            with self.assertRaisesRegex(Invalid, "4090"):
                pix.experiment("gnss-loop")
            data.assert_not_called()
            sock.is_socket.return_value = True
            with patch.object(pix.subprocess, "run") as launch:
                for mode, guard in ((1, True), (2, False), (2, True)):
                    with self.assertRaises(Invalid):
                        pix.trial(
                            "combined",
                            b"ref",
                            research=True,
                            controller="lqt",
                            joint=b"joint",
                            replay=(mode, guard, b"stream"),
                            tuning=dict(spatial=True, telemetry=True, selection=[0.06, 0.1, 0]),
                            receiver=({"screen": True, "sha256": "a" * 64}, b"changed"),
                        )
                launch.assert_not_called()

    def test_component_packets_mask_reference_and_gnss_outage(self):
        from simulation.carmaker.pix_localization import component_packets

        a = self.np.ones((1, 1100, 11))
        a[:, :10, 10] = 0
        got = component_packets(a)
        a[:, :, :3] = 99
        a[:, 10:, 8:10] = 99
        self.np.testing.assert_array_equal(got, component_packets(a))
        self.assertEqual(got[0, 0].tolist(), [1] * 9)
        self.assertEqual(got[0, 1].tolist(), [1, 1] + [0] * 7)
        self.assertEqual(got[0, 10].tolist(), [1, 1, 1, 1, 1, 0, 0, 1, 0])

    def test_sensor_packets_reject_reference_and_masked_observations(self):
        from simulation.carmaker import pix_sensors as s

        np = self.np
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp)
            x = np.zeros((1, 1100, 9))
            x[:, ::5, 7] = 1
            np.save(out / "packets.npy", x)
            np.testing.assert_equal(x, s.packets(out))
            for wrong in [np.zeros((1, 1100, 11)), np.zeros_like(x)]:
                np.save(out / "packets.npy", wrong)
                with self.assertRaises(ValueError):
                    s.packets(out)
            for col, val in ((2, 1.0), (5, 1.0), (7, 2.0), (8, -1.0), (0, np.nan)):
                wrong = x.copy()
                wrong[0, 1, col] = val
                np.save(out / "packets.npy", wrong)
                with self.assertRaises(ValueError):
                    s.packets(out)

    def test_missing_prior_receipts_cannot_be_scored(self):
        from simulation.carmaker import pix_sensors as s
        from simulation.carmaker.pix_score import check_scan_receipts

        with (
            tempfile.TemporaryDirectory() as tmp,
            patch.object(s, "OFFSETS", (0,)),
            patch.object(s, "SCANS", 2),
        ):
            out = Path(tmp)
            records = [json.dumps(dict(window=0, frame=i, prior_confirmed=True)) for i in range(2)]
            for mode in ("ndt", "coarse", "sparse"):
                (out / (mode + ".jsonl")).write_text("\n".join(records))
            check_scan_receipts(out)
            for bad in [records[:1], records[::-1], [records[0], '{"window":0,"frame":1}']]:
                (out / "sparse.jsonl").write_text("\n".join(bad))
                with self.assertRaisesRegex(ValueError, "prior confirmation"):
                    check_scan_receipts(out)

    def test_dropout_and_packet_clock_faults_remove_samples(self):
        from simulation.carmaker import pix_sensors as s

        np = self.np
        x = np.ones((1100, 9))
        x[1:, 7] = 0
        x[::5, 7] = 1
        for mode in s.CASES:
            z, loss, rejected = s.fault(x, mode)
            self.assertFalse(z[loss, 5:7].any())
            self.assertFalse(z[loss, 8].any())
            self.assertFalse(z[z[:, 7] == 0, 2:5].any())
            self.assertEqual(
                rejected, {"stale": 30, "clock_jump": 30, "reordered": 15}.get(mode, 0)
            )
            if mode in ("dual", "clock_jump", "stale"):
                self.assertFalse(z[300:450, 7:9].any())
        for mode, n in (("clear", 0), ("dense", 400), ("long", 800)):
            self.assertEqual(s.fault(x, mode)[1].sum(), n)

    def test_gyro_bootstrap_uses_past_arrivals_only(self):
        from simulation.carmaker import pix_sensors as s

        np = self.np
        imu = [[i / 100, i / 100, 1.0] for i in range(100)]
        gps = [[0.6, 0.61, 0, 0, 0]]
        velocity = [[0.5, 0.53, 5.0, 0.0]]
        p, a, v = s.bootstrap(gps, velocity, imu, 1.0)
        self.assertAlmostEqual(a, 0.5)
        self.assertGreater(p[0], 1.8)
        np.testing.assert_allclose(
            s.asof([[0.98, 0.99, 4.0], [0.99, 1.25, 999.0], [1.01, 1.0, 777.0]], [1.0], 0.08),
            [[4.0]],
        )
        with self.assertRaises(ValueError):
            s.asof([[0.92, 1.32, 12.0]], [1.0], 0.08)
        with self.assertRaises(ValueError):
            s.bootstrap(gps, velocity, imu[:2], 1.0)

    def test_stopped_before_fault_is_not_a_pass(self):
        from simulation.carmaker import pix_localization as pl
        from simulation.carmaker import pix_score as score

        r = self.np.zeros((1100, 3))
        c = dict(outage=[150, 949], expected="stop")
        self.assertEqual(score.pose_trial(c, r, r, pl.LIMITS)["outcome"], "no_stop_output")
        for tick, outcome in [
            (299, "premature"),
            (300, "requested"),
            (316, "requested"),
            (317, "late"),
            (1100, "missed"),
        ]:
            p = self.np.zeros((1100, 4))
            p[tick:, 3] = 1
            z = score.pose_trial(c, r, p, pl.LIMITS)
            self.assertEqual(z["outcome"], outcome)
            self.assertEqual(z["passed"], outcome == "requested")

    def test_shift_only_gnss_along_measured_heading(self):
        from simulation.carmaker import pix_sensors as s

        np = self.np
        x = np.zeros((5, 9))
        x[0, 7] = 1
        x[0, 4] = np.pi / 2
        x[2, 8] = 1
        x[2, 5:7] = [10, 11]
        y = s.translate_fix(x, [1.0, 0.5])
        np.testing.assert_allclose(y[2, 5:7], [10.5, 10.0])
        np.testing.assert_equal(x[:, :5], y[:, :5])
        np.testing.assert_equal(x[3:], y[3:])
        x[0, 7] = 0
        with self.assertRaises(ValueError):
            s.translate_fix(x, [1.0, 0.5])

    def test_confirmed_replay_needs_every_filter_callback(self):
        from simulation.carmaker import pix_localization as pl

        x = self.np.zeros((1, 1100, 9))
        x[:, ::5, 7] = 1
        r = dict(
            batch=0,
            counts=[220, 0],
            ndt_std=0.05,
            smoothing=1,
            noise=[0.12, 0.24, 0.48],
            outputs=self.np.zeros((1100, 3, 3)).tolist(),
            delivered=[[0, 0, [0, 0, 0] if j % 5 == 0 else None, None] for j in range(1100)],
        )
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp)
            self.np.save(p / "paired.npy", x)
            for count in (None, 3959, 3960):
                if count is not None:
                    r["queued_callbacks"] = count
                (p / "fast.jsonl").write_text(json.dumps(r))
                if count == 3960:
                    self.assertEqual(len(pl.ros_results(p, "fast", x)), 3)
                else:
                    with self.assertRaises(ValueError):
                        pl.ros_results(p, "fast", x)

    def test_estimate_distinct_from_path_and_deadline(self):
        from simulation.carmaker import pix_localization as pl

        np = self.np
        batch = np.zeros((1100, 11))
        batch[:, 2] = np.pi / 2
        batch[151:900, 10] = 1
        observed = np.c_[batch[:, :3], np.zeros(len(batch))]
        observed[:, 2] += np.pi * 2
        observed[:, 1] += 1.0
        observed[0, 0] = 2.0
        observed[200, 0] = 0.39
        e = pl.evaluate(batch, observed, pl.LIMITS)
        self.assertTrue(e["passed"])
        self.assertAlmostEqual(e["outage_max_m"], 0.39)
        self.assertAlmostEqual(e["return_peak_m"], 0.0)
        for i, j, z in [
            (0, 3, 1),
            (201, 0, 0.42),
            (slice(None), 0, 0.21),
            (slice(None), 2, np.pi / 2 + 0.03),
        ]:
            r = observed.copy()
            r[i, j] = z
            self.assertFalse(pl.evaluate(batch, r, pl.LIMITS)["passed"])
        with self.assertRaises(ValueError):
            pl.evaluate(batch, observed[:-1], pl.LIMITS)
        observed[0, 0] = np.nan
        with self.assertRaises(ValueError):
            pl.evaluate(batch, observed, pl.LIMITS)

    def test_motion_guard_rejects_jumps_but_not_single_spikes(self):
        import shutil
        import subprocess

        if not shutil.which("g++"):
            self.skipTest("g++ needed")
        code = r"""
#include "pix_selection.h"
#include <cassert>
using namespace autoracer::localization;
int main() {
    for (double offset : {-.25,.25}) {
        Observer o;
        o.check_motion=true;
        o.update(0,{0,{},{},{Pose{},true}},true);
        o.update(5,{5,{},{},{{0,offset,0},true}},true);
        o.deadline(5);
        assert(o.reject==1 && o.accepted==0 && !o.stop);
        o.update(10,{10,{},{},{{0,.02,0},true}},true);
        assert(o.accepted==10);
        for(int i=11;i<=26;++i){
            o.update(i,{i,{},{},{{0,offset,0},true}},true);
            o.deadline(i);
        }
        assert(o.stop && o.accepted==10 && o.first_stop==26);
    }
    pix::Selection gated(.06,.04,9.21), plain(.06,.04,0);
    for(auto o:{&gated,&plain}){
        o->fuse(0,{},{{},true});
        o->fuse(5,{{3.,0.,0.},true},{{.02,.03,0.},true});
        assert(o->accepted==5);
        o->fuse(10,{},{{0.,2.,0.},true});
    }
    assert(gated.pose.x<.03 && gated.accepted==5);
    assert(plain.pose.x>.1 && plain.accepted==10);
}
"""
        with tempfile.TemporaryDirectory() as tmp:
            exe = Path(tmp) / "guard"
            subprocess.run(
                [
                    "g++",
                    "-std=c++17",
                    "-Wall",
                    "-Wextra",
                    "-Werror",
                    "-I",
                    str(pix.HERE),
                    "-I",
                    str(pix.FILTER.parent),
                    "-x",
                    "c++",
                    "-",
                    "-o",
                    str(exe),
                ],
                input=code.encode(),
                check=True,
            )
            subprocess.run([str(exe)], check=True)

    def test_spatial_outage_and_dynamic_clearance(self):
        from simulation.carmaker import pix_resilience as rs

        np = self.np
        q = np.zeros((4, 26))
        logs = np.array(
            [
                [i, 0, 0.07, 0, flag, station]
                for i, (flag, station) in enumerate([(0, 1199), (1, 1200), (1, 1559), (0, 1560)])
            ],
            float,
        )
        e = rs.pose_errors(q, logs, 2, True)
        self.assertEqual(e["loss_intervals"], [[1, 3]])
        self.assertAlmostEqual(e["pose_p95_m"], 0.07)
        for j, z in ((0, 0), (1, np.nan), (4, 0), (5, 1560)):
            bad = logs.copy()
            bad[1, j] = z
            with self.assertRaises(ValueError):
                rs.pose_errors(q, bad, 2, True)
        k = np.zeros(24)
        speed = k + 12
        margin = self.course.tracking_buffer
        self.assertTrue((margin(k, speed) > margin(k, speed * 0.5)).all())
        self.assertTrue((margin(k + 0.05, speed) > margin(k, speed)).all())
        with self.assertRaises(ValueError):
            margin(k, speed * 2)

    def test_replay_rejects_delivered_gnss_during_outage(self):
        from simulation.carmaker import pix_localization as pl

        x = self.np.zeros((1, 1100, 9))
        x[:, ::5, 7] = 1
        delivered = [[0, 0, [0, 0, 0] if i % 5 == 0 else None, None] for i in range(1100)]
        row = dict(
            batch=0,
            ndt_std=0.05,
            noise=[0.12, 0.24, 0.48],
            smoothing=1,
            counts=[220, 0],
            outputs=self.np.zeros((1100, 3, 3)).tolist(),
            delivered=delivered,
        )
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "fast.jsonl"
            path.write_text(json.dumps(row))
            self.assertEqual(len(pl.ros_results(path.parent, "fast", x)), 3)
            delivered[5][3] = [0, 0]
            path.write_text(json.dumps(row))
            with self.assertRaisesRegex(ValueError, "cadence"):
                pl.ros_results(path.parent, "fast", x)

    def test_hybrid_rejects_lateral_displacement_while_longitudinal_changes(self):
        import shutil
        import subprocess

        if not shutil.which("g++"):
            self.skipTest("g++ needed")
        params = dict(
            telemetry=True,
            innovation=True,
            spatial=True,
            selection=[0.06, 0.1, 0.0],
            consistency=True,
            response=[0, 0.1, 0, 0.4, -0.006],
            slow=[0, 0.23, 0, 0.4, -0.01],
            slip=[[0.4, -0.006, 0, 0, 0], [0.4, -0.01, 0, 0, 0]],
        )
        with self.assertRaises(ValueError):
            model.performance_header(**params, displaced=0.24)
        code = (
            model.performance_header(**params)
            + r"""
#include "pix_observer.h"
#include <cassert>
int main() {
    pix::Observer o;
    auto scan=[&](int t,double x,double y){
        o.update(t,{t,o.odo,{},{{x,y,0},true}},true);
        o.deadline(t);
    };
    scan(0,0,0);
    scan(5,.4285,-.0149);
    scan(10,-.0989,-.0150);
    assert(!o.stop && o.accepted==10);
    for(int i=11;i<=26;++i) scan(i,-.0989,-.265);
    assert(o.stop && o.accepted==10 && o.reject==16);
    scan(27,0.,0.);
    assert(o.stop && o.accepted==10);
}
"""
        )
        with tempfile.TemporaryDirectory() as tmp:
            exe = Path(tmp) / "integrity"
            subprocess.run(
                [
                    "g++",
                    "-std=c++17",
                    "-Wall",
                    "-Wextra",
                    "-Werror",
                    "-I",
                    str(pix.HERE),
                    "-I",
                    str(pix.FILTER.parent),
                    "-x",
                    "c++",
                    "-",
                    "-o",
                    str(exe),
                ],
                input=code.encode(),
                check=True,
            )
            subprocess.run([str(exe)], check=True)

    def test_bias_summary_preserves_no_stop_errors_and_cannot_be_passed_by_braking(self):
        from simulation.carmaker import pix_localization as pl

        def scores(path, challenge=False, audit=False):
            windows, scenarios = (
                (pl.AUDIT_WINDOWS, pl.AUDIT_SCENARIOS)
                if audit
                else (
                    (pl.CHECK_WINDOWS, pl.CHECK_SCENARIOS)
                    if challenge
                    else (pl.STRESS_WINDOWS, pl.STRESS_SCENARIOS)
                )
            )
            cases = [
                dict(
                    window=i,
                    scenario=s[0],
                    cross_p95_m=0.09,
                    stopped=s[0] == "bias_25",
                    passed=s[0] not in ("bias_25", "ramp_25"),
                )
                for i in range(len(windows))
                for s in scenarios
            ]
            return {
                key: cases
                for key in (
                    "ekf_0.05_0.48",
                    *pl.FINALISTS.values(),
                    "hybrid",
                    "previous",
                    "guarded",
                    "corrected",
                )
            }

        with (
            tempfile.TemporaryDirectory() as tmp,
            patch.object(pl, "stress_results", side_effect=scores),
        ):
            out = Path(tmp)
            groups = [out / str(i) for i in range(3)]
            for p in groups:
                p.mkdir()
                (p / "stress.json").write_text("{}")
            r = pl.bias_comparison(out, *groups)
            self.assertFalse(r["passed"])
            self.assertEqual(r["checks"][2]["counts"]["hybrid"], dict(passed=0, stopped=3))
            self.assertEqual(r["checks"][-1]["counts"]["hybrid"], dict(passed=0, stopped=0))
            self.assertIsNone(r["checks"][2]["counts"]["ekf_0.05_0.48"]["stopped"])

    def test_response_fit_and_model_selection(self):
        from simulation.carmaker import pix_performance as perf

        np = self.np
        q = np.zeros((5000, 26))
        t = q[:, 0] = 0.02 * np.arange(len(q))
        v = q[:, 5] = 10 + 2 * np.sin(0.4 * t)
        k = 0.05 * np.sin(1.6 * t)
        q[:, 6] = k * v
        q[:, 9] = (1 + 0.00025 * v * v) * k + (0.13 + 0.003 * v) * np.gradient(k, 0.02)
        yaw = q[:, 4] = np.cumsum(q[:, 6]) * 0.02
        beta = (0.4 - 0.006 * v * v) * k
        q[:, 1] = np.cumsum(v * np.cos(yaw + beta)) * 0.02
        q[:, 2] = np.cumsum(v * np.sin(yaw + beta)) * 0.02
        before = perf.identify(q)
        self.assertAlmostEqual(before["response"][1], 0.13, delta=0.01)
        q[3200:, 9] += 1
        after = perf.identify(q)
        self.assertEqual(before["response"], after["response"])
        self.assertGreater(after["inverse_per_m"][1], 0.8)
        with self.assertRaises(ValueError):
            model.performance_header([float("nan")] * 5)
        with self.assertRaises(ValueError):
            model.performance_header(slow=before["response"])
        for v in model.COMPLIANCE.values():
            self.assertNotEqual(model.vehicle(v), model.vehicle(model.Variant()))
            self.assertNotEqual(model.tire(v), model.tire(model.Variant()))

    def test_clock_jump_recovery_requires_two_anchors(self):
        from simulation.carmaker.pix_registration import clock_candidates

        stamps = self.np.arange(40) * 0.1
        stamps[8:30] += 0.918
        stamps.sort()
        slots = clock_candidates(stamps)
        self.assertEqual(len(slots), 40)
        for cycle, i, shift in slots:
            self.assertAlmostEqual(cycle * 0.1, stamps[i] + shift)
        with self.assertRaises(ValueError):
            clock_candidates(stamps[:-11])
        with self.assertRaises(ValueError):
            clock_candidates(self.np.zeros(40))

    def test_performance_only_runs_from_explicit_sealed_track(self):
        from simulation.carmaker import pix_performance as perf
        from simulation.carmaker import pix_surface

        with (
            tempfile.TemporaryDirectory() as tmp,
            patch.object(pix, "SOCKET") as socket,
            patch.object(pix_surface, "reconstruct") as rebuild,
            patch.object(pix, "trial") as trial,
            patch.object(pix, "ARCHIVE", Path(tmp)),
        ):
            socket.is_socket.return_value = False
            with self.assertRaises(Invalid):
                pix.experiment("performance")
            socket.is_socket.return_value = True
            with self.assertRaisesRegex(ValueError, "missing TM99"):
                pix.experiment("performance")
            root = Path(tmp) / perf.TRACK
            root.mkdir()
            (root / "SHA256SUMS").write_text("wrong")
            with self.assertRaisesRegex(ValueError, "seal"):
                pix.experiment("performance")
            trial.assert_not_called()
            rebuild.assert_not_called()
            with patch.object(perf, "campaign", return_value={"passed": True}) as drive:
                self.assertTrue(pix.experiment("performance")["passed"])
                drive.assert_called_once_with()

    def test_performance_comparison_requires_both_arms_and_fault_exits(self):
        from simulation.carmaker import pix_performance as perf

        data = {
            k: dict(response=[0.0003, 0.15, 0.005, 0.34, -0.008]) for k in ("nominal", "combined")
        }
        cases = perf.cases(data)
        self.assertEqual(len(cases), 21)
        for old, new in zip(cases[1:18:2], cases[:18:2]):
            for field in ("variant", "mode", "second", "protected"):
                self.assertEqual(old[field], new[field])
            self.assertEqual(old["tuning"]["bias"], new["tuning"]["bias"])
            self.assertNotIn("response", old["tuning"])
            self.assertTrue(new["tuning"]["innovation"])
        plan = dict(
            cases=cases,
            training=data,
            limits=dict(time_gain=0.01, p95_regression_m=0.04, held_min_m=0.2),
        )
        rows = [
            dict(
                c,
                passed=True,
                finished=c["mode"] <= 6,
                full_s=900 if c["candidate"] else 920,
                gate_interval_s=810 if c["candidate"] else 830,
                lateral_p95_m=0.2,
                trace_sha256="repeat",
            )
            for c in cases
        ]
        checks = [dict(key=c["key"], stricter_m=0.3) for c in cases]

        def passed():
            return perf.compare(plan, rows, checks)["candidate_passed"]

        self.assertTrue(passed())
        self.assertFalse(perf.compare(plan, rows[:-1], checks)["candidate_passed"])
        for i, field, bad in [
            (0, "lateral_p95_m", 0.25),
            (1, "passed", False),
            (0, "gate_interval_s", 840),
            (0, "full_s", 919),
            (-1, "passed", False),
            (-3, "trace_sha256", "different"),
        ]:
            original = rows[i][field]
            rows[i][field] = bad
            self.assertFalse(passed(), field)
            rows[i][field] = original
        checks[0]["stricter_m"] = 0.19
        self.assertFalse(passed())
        rows[0]["second"] = True
        with self.assertRaisesRegex(ValueError, "scenario"):
            passed()
        cases[0]["protected"] = False
        with self.assertRaisesRegex(ValueError, "paired methods"):
            passed()

    def test_performance_packet_supplement_cannot_replace_missing_primary(self):
        from simulation.carmaker.pix_resilience import packets

        np = self.np
        a = np.arange(3000.0)[:, None]
        u = np.zeros((935, 16))
        u[:, 0] = 2 * np.arange(935)
        u[:, 1] = np.arange(935)
        extra = u[:3].copy()
        extra[:, 0] += 1
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp) / "input.csv"
            np.savetxt(p, u, delimiter=",", header="fields")
            plain = packets(a, p)
            extended = packets(a, p, extra)
            self.assertEqual(len(extended.splitlines()), 938)
            self.assertEqual(plain, packets(a, p))
            self.assertEqual([int(v.split()[0]) for v in extended.splitlines()[:6]], list(range(6)))
            extra[0, 7] = 2
            with self.assertRaisesRegex(ValueError, "supplementary"):
                packets(a, p, extra)
            np.savetxt(p, u[3:], delimiter=",", header="fields")
            with self.assertRaisesRegex(ValueError, "invalid observations"):
                packets(a, p, u[:3])

    def test_adaptive_yaw_estimator_and_stale_stop(self):
        import shutil
        import subprocess

        if not shutil.which("g++"):
            self.skipTest("g++ required for closed-loop estimator")
        header = model.performance_header(
            [0.0, 0.10, 0.0, 0.4, -0.006], True, True, [0.0, 0.23, 0.0, 0.4, -0.010]
        )
        cpp = (
            header
            + r"""
#include <cassert>
#include "pix_observer.h"
using namespace pix;
int main() {
    Response fast,slow;
    double prev=0;
    for(int i=0;i<2200;i++){
        const double k=.04*std::sin(i*.065), dk=(k-prev)/.02;
        fast.observe(10.,10.*k,prev+.10*dk);
        slow.observe(10.,10.*k,prev+.23*dk);
        prev=k;
    }
    assert(fast.weight<.01 && slow.weight>.95);
    slow.observe(NAN,0.,0.);
    assert(!slow.valid);
    Observer o;
    o.update(0,Packet{0,{},{Pose{},true},{Pose{},true}},true);
    for(int i=1;i<=120;i++){
        o.update(i,Packet{i,{},{Pose{0.,.18,0.},true},{Pose{},true}},true);
        o.deadline(i);
    }
    assert(std::abs(o.pose.y)<.07 && !o.stop);
    o.update(121,Packet{121,{},{Pose{1.,0.,0.},true},{Pose{2.,0.,0.},true}},true);
    assert(o.accepted==120 && o.reject==2);
    o.update(135,Packet{123,{},{Pose{},true},{Pose{},true}},true);
    o.deadline(135);
    assert(o.late==1 && !o.stop);
    o.deadline(136);
    o.update(137,Packet{137,{},{Pose{},true},{Pose{},true}},true);
    assert(o.stop && o.first_stop==136 && o.accepted==120);
}
"""
        )
        with tempfile.TemporaryDirectory() as d:
            binary = Path(d) / "adapt"
            subprocess.run(
                [
                    "g++",
                    "-std=c++17",
                    "-Wall",
                    "-Wextra",
                    "-Werror",
                    "-I",
                    str(pix.HERE),
                    "-I",
                    str(pix.FILTER.parent),
                    "-x",
                    "c++",
                    "-",
                    "-o",
                    str(binary),
                ],
                input=cpp.encode(),
                check=True,
            )
            subprocess.run([str(binary)], cwd=d, check=True)

    def test_bank_sign_and_crest_reduce_available_cornering(self):
        np = self.np
        k = 0.06
        s = np.linspace(0, 140, 281)
        xy = np.c_[np.sin(k * s), 1 - np.cos(k * s)] / k
        a = np.zeros((len(s), 4))
        a[:, 1:3] = xy
        with patch.object(self.course, "rough_limit", return_value=np.full(len(s), 15.0)):

            def speed(bank):
                return self.course.envelope(a, xy, bank=np.full(len(s), bank))[len(s) // 2, 2]

            self.assertLess(speed(0.04), speed(0))
            self.assertGreater(speed(-0.04), speed(0))
            with self.assertRaises(ValueError):
                speed(float("nan"))
        self.assertLess(self.course.apparent_limit(k, 0, 0, -0.004, 10), 1)
        with (
            patch.object(self.course, "rough_limit", return_value=np.full(len(s), 15.0)),
            self.assertRaisesRegex(ValueError, "IQP seed"),
        ):
            self.course.racing_line(a, self.np.ones((len(a), 8)) * 5, seed=xy)

    def test_asset_digest(self):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "input"
            path.write_bytes(b"wrong route")
            with self.assertRaises(ValueError):
                self.course.checked(path, "0" * 64)

    def test_course_and_rejected_raw_alignment(self):
        c = self.course
        if not c.CSV.exists() or not (c.ROUTE / "course.csv").exists():
            self.skipTest("local TM99 assets unavailable")
        a, e, stats, match, refs = c.references()
        self.assertFalse(stats["raw_eligible"])
        self.assertGreater(stats["raw_margin_failures"], 0)
        self.assertGreater(stats["unsupported"], 0)
        self.assertLess(stats["gates_s_m"][0], stats["gates_s_m"][1])
        self.assertGreater(stats["adapted_min_margin_m"], 0.2)
        self.np.testing.assert_array_equal(refs["ours"][:, :2], refs["thu_speed"][:, :2])
        self.np.testing.assert_array_equal(refs["thu_geometry"][:, :2], refs["thu_adapted"][:, :2])
        for r in refs.values():
            self.assertTrue(self.np.all(self.np.isfinite(r)))
            self.assertLessEqual(r[:, 2].max(), 15)
            self.assertEqual(r[-1, 2], 0)
        # Hold the spatial path constant. The candidate cannot increase any
        # reference speed, including a point upstream of a tightening curve.
        adaptive = c.adaptive(a, a[:, 8])
        self.assertTrue(self.np.all(adaptive[:, 2] <= refs["ours"][:, 2] + 1e-7))
        self.assertTrue(self.np.any(adaptive[:, 2] < refs["ours"][:, 2] - 0.2))
        self.np.testing.assert_array_equal(adaptive[:, :2], a[:, 1:3])
        _, _, b = c.inputs()
        with self.assertRaises(ValueError):
            c.align(a, e, b[::-1])

    def test_two_levels_same_xy(self):
        np = self.np
        road = np.array(
            [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [20.0, 20.0, 3.0], [1.0, 0.0, 7.0], [0.0, 0.0, 7.0]]
        )
        points = np.array([[0.25, 0.0, 7.1], [0.25, 0.0, 0.1]])
        np.testing.assert_allclose(self.score.project(points, road), [3.75, 0.25])

    def test_missing_frame_and_wrong_profile(self):
        with tempfile.TemporaryDirectory() as d:
            run = Path(d)
            info = {"variant": "nominal", "inputs": {"reference": "frozen"}}
            for f in ["Vehicle", "Tire", "spec.h"]:
                (run / f).write_bytes(b"asset")
                info["inputs"][f] = self.score.hashlib.sha256(b"asset").hexdigest()
            (run / "inputs.json").write_text(json.dumps(info))

            def write(t):
                (run / "states.txt").write_text(
                    "PACKAGE autoracer-pix.abcdefgh\nTRIAL trial-01234567\n"
                    + "".join("S " + str(v) + " 0" * 25 + "\n" for v in t)
                    + "DONE\n"
                )

            write([0, 0.02, 0.04])
            self.assertEqual(len(self.score.load(run, "nominal", "frozen")), 3)
            with self.assertRaises(ValueError):
                self.score.load(run, "nominal", "other")
            path = run / "states.txt"
            path.write_bytes(path.read_bytes().replace(b"DONE", b"ABORT"))
            with self.assertRaises(ValueError):
                self.score.load(run, "nominal", "frozen")
            self.assertEqual(len(self.score.load(run, "nominal", "frozen", allow_abort=True)), 3)
            write([0, 0.04])
            with self.assertRaises(ValueError):
                self.score.load(run, "nominal", "frozen")

    def test_whole_run_not_last_position_only(self):
        np = self.np
        a = np.zeros((21, 10))
        a[:, 0] = a[:, 1] = np.arange(21)
        ref = np.zeros((21, 4))
        ref[:, 0] = a[:, 1]
        ref[:, 2] = 2.0
        e = np.zeros((21, 8))
        e[:, 6:] = 2.0
        q = np.zeros((601, 26))
        q[:, 0] = np.arange(601) * 0.02
        q[:, 1] = np.minimum(q[:, 0] * 2, 20.0)
        q[:, 5] = np.where(q[:, 0] < 10.0, 2.0, 0.0)
        q[:, 23] = 2.0

        def evaluate():
            return self.score.evaluate(a, e, [1.0, 19.0], ref, q)[0]

        self.assertTrue(evaluate()["passed"])
        self.assertAlmostEqual(evaluate()["full_s"], 12.0)
        self.assertAlmostEqual(evaluate()["gate_interval_s"], 9.0)
        q[100:, 24] = 0.001
        self.assertFalse(evaluate()["checks"]["contact"])
        q[100:, 24] = 0
        q[99, 2] = 1.3
        self.assertFalse(evaluate()["checks"]["margin"])
        q[99, 2] = 0
        q[200, 1] = 19.0
        self.assertFalse(evaluate()["finished"])
        self.assertIsNone(evaluate()["gate_interval_s"])
        self.assertIsNone(evaluate()["full_s"])

    def test_iterative_curvature_keeps_pinned_cross_sections(self):
        np, c = self.np, self.course
        s = np.arange(0.0, 120, 0.5)
        a = np.c_[s, s, 0.50 * np.sin(s * 0.35), np.zeros_like(s)]
        e = np.full((len(s), 8), 3.0)
        edges = np.full((len(s), 2), 3.0)
        seed = a[:, 1:3].copy()
        with patch.object(c, "rough_limit", return_value=np.full(len(s), c.CAP)):
            xy = c.racing_line(a, e, corridor=edges, seed=seed)
            np.testing.assert_array_equal(xy[:15], seed[:15])
            np.testing.assert_array_equal(xy[-15:], seed[-15:])
            self.assertLess(np.linalg.norm(c.geometry(xy)[2]), np.linalg.norm(c.geometry(seed)[2]))
            self.assertLessEqual(np.linalg.norm(xy - seed, axis=1).max(), 0.67)
            invalid = seed.copy()
            invalid[80, 1] += 2
            with self.assertRaisesRegex(ValueError, "outside corridor"):
                c.racing_line(a, e, corridor=edges, seed=invalid)

    def test_qp_and_velocity_constraints(self):
        c, np = self.course, self.np
        if not c.CSV.exists() or not (c.ROUTE / model.ROAD).exists():
            self.skipTest("local TM99 assets unavailable")
        a, e, _ = c.inputs()
        xy = c.racing_line(a, e)
        ref = c.envelope(a, xy, lateral=4.1)
        ds, _, k = c.geometry(xy)
        offset = xy - a[:, 1:3]
        self.assertGreater(np.linalg.norm(offset, axis=1).max(), 0.4)
        np.testing.assert_allclose(offset[c.rough_limit(a) < c.CAP], 0.0, atol=1e-8)
        self.assertTrue(np.all(ref[:, 2] ** 2 * abs(k) <= 4.1 + 1e-7))
        self.assertLessEqual(ref[:, 2].max(), 15.0)
        self.assertEqual(ref[:, 2].min(), 0.0)
        self.assertGreater(ref[1:-1, 2].min(), 0.0)
        ax = np.diff(ref[:, 2] ** 2) / np.diff(ds) / 2.0
        self.assertLessEqual(ax.max(), 1.850001)
        self.assertGreaterEqual(ax.min(), -2.600001)
        bad = e.copy()
        bad[340, 7] = 1.4
        with self.assertRaises(ValueError):
            c.racing_line(a, bad)

    def test_spatial_learning_sign_and_training_boundary(self):
        c, np = self.course, self.np
        a = np.zeros((100, 10))
        a[:, 0] = a[:, 1] = np.arange(len(a)) * 0.5
        ref = np.column_stack([a[:, 1:3], np.full(len(a), 7.0), np.zeros(len(a))])
        q = np.zeros((100, 26))
        q[:, 1] = a[:, 1]
        q[:, 2] = 0.1
        out = c.learned_correction(a, ref, q)
        np.testing.assert_equal(out[:, :4], ref)
        self.assertTrue((out[:, 4] < 0.0).all())
        self.assertLessEqual(abs(out[:, 4]).max(), 0.009)
        with self.assertRaises(ValueError):
            c.learned_correction(a, ref, q[:50])
        with self.assertRaises(ValueError):
            c.steering_map(q)
        with self.assertRaises(ValueError):
            self.score.audit_training(
                None, {"training": {"run": "drift-aaaaaaaa"}}, ["drift predict drift-aaaaaaaa"], a
            )

    def test_weak_direction_keeps_prior(self):
        from simulation.carmaker.pix_registration import cKDTree, match

        np = self.np
        x = np.linspace(-10.0, 10.0, 51)
        road = np.column_stack([x, np.zeros((len(x), 2))])
        normals = np.tile([0.0, 1.0], (len(x), 1))
        tree = cKDTree(road)
        prior = np.array([0.25, 0.18, 0.0])
        scan = road[:, :2]
        pose = match(tree, normals, scan, prior, 0.0, method="weighted")
        self.assertAlmostEqual(pose[0], prior[0])
        self.assertLess(abs(pose[1]), 0.005)
        np.testing.assert_equal(
            match(tree, normals, scan[:3], prior, 0.0, method="weighted"), prior
        )
        with self.assertRaises(ValueError):
            match(tree, normals, scan, prior, 0.0, method="truth")

    def test_frozen_comparison_rejects_mixed_learning_payload(self):
        from simulation.carmaker.pix_report import paired_summary

        keys = ("predict", "learn", "interp", "interp_learn")
        plan = dict(
            profiles={k: k for k in keys},
            road="same",
            alignment={"gates_s_m": [1, 99]},
            source={
                k: "same"
                for k in (
                    "pix_driver.cpp",
                    "pix_vehicle.py",
                    "pix_plant.py",
                    "pix_course.py",
                    "native.py",
                )
            },
        )

        def rows(variants):
            return dict(
                scorer={"x": "a"},
                results=[
                    dict(
                        profile=key,
                        variant=v,
                        surface="native" if key in ("predict", "learn") else "section",
                        time_goal=True,
                        passed=key.startswith("interp"),
                        training=v == "nominal" and key == "predict",
                        full_s=903.0,
                        finished=True,
                        min_margin_m=0.33,
                        peak_heading_deg=5.0,
                        lateral_p95_m=0.2,
                        unloaded_s=0.0,
                    )
                    for key in keys
                    for v in variants
                ],
            )

        studies = {
            "methods": (plan, rows(["nominal", "combined"])),
            "holdout": (
                dict(plan, profiles=plan["profiles"].copy()),
                rows(["wet", "loaded", "drift"]),
            ),
        }
        doc = paired_summary(studies)
        self.assertIn("仅诊断 5/5", doc)
        self.assertIn("0/5", doc)
        studies["holdout"][0]["profiles"]["learn"] = "changed"
        with self.assertRaises(ValueError):
            paired_summary(studies)

    def test_holdout_outside_baseline_and_map_required(self):
        self.assertFalse(set(model.HOLDOUT) & set(model.VARIANTS))
        with patch.object(pix, "SOCKET") as sock, patch.object(pix.subprocess, "run") as remote:
            sock.is_socket.return_value = True
            for opts in (
                {"controller": "map"},
                {"lut": [1.0] * 20},
                {"controller": "map", "lut": [1.0] * 19},
                {"controller": "unknown"},
            ):
                with self.assertRaises(Invalid):
                    pix.trial("nominal", **opts)
            remote.assert_not_called()

    def test_tm99_quarantine_brackets_catchup(self):
        from simulation.carmaker.pix_cloud import invalid_intervals

        t = self.np.arange(1500, dtype=float) * 0.1
        self.assertFalse(invalid_intervals(t).any())
        t[300:330] += 0.07
        bad = invalid_intervals(t)
        self.assertTrue(bad[300:330].all())
        self.assertFalse(bad[290] or bad[340])
        with self.assertRaises(ValueError):
            invalid_intervals(t[280:380])

    def test_tm99_registration_observability_and_times(self):
        from simulation.carmaker.pix_cloud import corrected
        from simulation.carmaker.pix_fusion import register

        np = self.np
        t = np.arange(400) * 0.01
        pos = np.c_[t, t * 0, t * 0]
        vel = np.zeros_like(pos)
        vel[:, 0] = 1
        fixed = t < 2
        raw = pos.copy()
        raw[~fixed] += 1
        self.assertTrue(np.allclose(corrected(t, raw, vel, fixed)[0], pos))
        t[120] = t[119]
        with self.assertRaises(ValueError):
            corrected(t, raw, vel, fixed)
        # Along-plane displacement is unobservable. Keep its prior while recovering height.
        plane = np.c_[np.random.default_rng(82).normal(size=(600, 2)), np.zeros(600)]
        delta, n, _, _ = register(plane, plane + [0.5, 0, 0.1])
        self.assertGreater(n, 60)
        self.assertTrue(np.allclose(delta, [0, 0, -0.1], atol=0.005))
        self.assertEqual(register(plane[:5], plane)[1], 0)

    def test_tm99_cell_holdout_and_binary_size(self):
        from simulation.carmaker.pix_surface import smooth
        from simulation.carmaker.pix_validation import cloud, measure

        np = self.np
        self.assertTrue(np.allclose(smooth(np.arange(200) * 0.16, 8), np.arange(200) * 0.16))
        pts = np.array([[0, 0, 24.9, 2], [1, 0, 25.1, 3], [0, 0, 27.1, 4]], "<f4")
        header = (
            b"FIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\n"
            b"POINTS 3\nDATA binary\n"
        )
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "cloud.pcd"
            path.write_bytes(header + pts.tobytes())
            axis = np.array([[0, 0, 25.01]])
            d, c, n = measure(cloud(path), axis, axis)
            self.assertAlmostEqual(d[0], 0.11, places=5)
            self.assertAlmostEqual(c[0], 0.11, places=5)
            self.assertEqual(n[0], 2)
            path.write_bytes(header + pts[:-1].tobytes())
            with self.assertRaises(ValueError):
                cloud(path)

    def test_tm99_body_against_asymmetric_ribbon(self):
        np = self.np
        axis = np.c_[np.arange(100), np.zeros((100, 2))]
        q = np.zeros((1, 5))
        q[0, 1] = 50
        self.assertAlmostEqual(self.score.physical_margin(q, axis), 1.75 - model.WIDTH / 2)
        q[0, 2] = -1
        self.assertLess(self.score.physical_margin(q, axis), 0)
        q[0, 2] = 4.4
        self.assertLess(self.score.physical_margin(q, axis), 0.2)

    def test_tm99_no_joint_road_for_modified_contact_or_bench(self):
        with patch.object(pix, "SOCKET") as sock, patch.object(pix.subprocess, "run") as remote:
            sock.is_socket.return_value = True
            with self.assertRaises(Invalid):
                pix.trial("nominal", joint=b"road")
            with self.assertRaises(Invalid):
                pix.trial("nominal", b"ref", surface="section", joint=b"road", research=True)
            remote.assert_not_called()

    def test_rebuild_pairs_and_no_cross_use_of_contact_models(self):
        import gzip
        from contextlib import redirect_stderr
        from io import StringIO

        from simulation.carmaker import pix_scene, pix_surface

        np = self.np
        cases = [
            (v, k)
            for v in ("nominal", "combined", "wet", "loaded", "drift", "nominal")
            for k in ("original", "joint")
        ]
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / pix_surface.ROAD).write_bytes(b"joint road")
            with (
                patch.object(pix, "ARCHIVE", root),
                patch.object(pix, "SOCKET") as sock,
                patch.object(pix_surface, "reconstruct", return_value=root) as build,
                patch.object(
                    self.course, "references", return_value=(None, None, {}, np.zeros((3, 8)), {})
                ),
                patch.object(self.course, "racing_line"),
                patch.object(self.course, "envelope", return_value=self.course.decode(straight_route())),
                patch.object(pix, "trial", return_value=root) as run,
                patch.object(
                    self.score,
                    "review",
                    return_value=dict(results=[], passed=False, by_road={}, candidate_passed=False),
                ),
                patch.object(pix_scene, "replay", return_value=root / "viewer") as replay,
                redirect_stderr(StringIO()),
            ):
                sock.is_socket.return_value = False
                with self.assertRaises(Invalid):
                    pix.experiment("rebuild")
                build.assert_not_called()
                sock.is_socket.return_value = True
                pix.experiment("rebuild")
                build.assert_called_once_with(root)
                replay.assert_called_once()
                self.assertEqual(len(run.call_args_list), len(cases))
                for call, (variant, key) in zip(run.call_args_list, cases):
                    self.assertEqual(call.args[0], variant)
                    self.assertEqual(call.args[1], run.call_args_list[0].args[1])
                    self.assertTrue(call.args[3] and call.kwargs["research"])
                    self.assertEqual(call.kwargs["stress"], variant == "drift")
                    self.assertEqual(call.kwargs["controller"], "lqt")
                    self.assertEqual(call.kwargs["surface"], "native")
                    payload = call.kwargs["joint"]
                    if key == "joint":
                        self.assertEqual(gzip.decompress(payload), b"joint road")
                    else:
                        self.assertIsNone(payload)

    def test_effective_extrinsics_require_agreement_on_held_out_blocks(self):
        from simulation.carmaker.pix_calibration import estimate

        np = self.np
        a = np.zeros((200, 39))
        a[:, 0] = np.arange(200)
        a[:, 7:9] = [0.015, 0.5]
        a[:, 15:24] = np.eye(3).ravel()
        a[:, 24:33] = np.diag([-1.0, -1.0, 1.0]).ravel()
        a[:, 1:3] = [0.2, -0.12]
        a[:, 4:6] = [-0.02, 0.012]
        fit = estimate(a)
        np.testing.assert_allclose(fit["arm_m"], [-0.1, 0.06], atol=1e-5)
        np.testing.assert_allclose(fit["angles_deg"], np.degrees([0.01, -0.006]), atol=1e-5)
        # A fold with the opposite sign must veto the global calibration.
        a[:20, 4:6] *= -1
        a[100:120, 4:6] *= -1
        with self.assertRaises(ValueError):
            estimate(a)
        a[:, 8] = 0.001
        with self.assertRaises(ValueError):
            estimate(a)

    def test_local_volume_corruption_range_and_no_plane_support(self):
        from simulation.carmaker.pix_registration import (
            LocalMap,
            build_tiles,
            observed_pose,
            recover_support,
        )

        np = self.np
        grid = np.mgrid[-4:4:0.3, -4:4:0.3].reshape(2, -1).T
        xyz = np.c_[grid, np.zeros(len(grid))]
        pts = np.vstack([xyz, xyz + [102, 0, 0]])
        header = (
            b"FIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\n"
            + f"POINTS {len(pts)}\nDATA binary\n".encode()
        )
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            path = root / "test.pcd"
            path.write_bytes(header + np.c_[pts, np.ones(len(pts))].astype("<f4").tobytes())
            build_tiles(root, path)
            local = LocalMap(root)
            tile = local.get(np.zeros(3))
            self.assertLess(tile[0].data[:, 0].max(), 5)
            self.assertIs(local.get(np.ones(3)), tile)
            self.assertIsNone(observed_pose(tile, xyz, np.zeros(3))[0])
            self.assertIsNone(observed_pose(tile, xyz[:60], np.zeros(3))[0])
            self.assertIsNone(recover_support(tile, xyz, np.zeros(3), np.random.default_rng(63))[0])
            self.assertIsNone(local.get(np.array([0.0, 0.0, 80.0])))
            self.assertGreater(local.get(np.array([100.0, 0, 0]))[0].data[:, 0].min(), 95.0)
            meta = json.loads((root / "tiles.json").read_bytes())
            meta["index"][0][1] += 1
            (root / "tiles.json").write_text(json.dumps(meta))
            with self.assertRaisesRegex(ValueError, "invalid tile index"):
                LocalMap(root)
            with (root / "tiles.xyz").open("ab") as f:
                f.write(b"truncated")
            with self.assertRaisesRegex(ValueError, "changed tile file"):
                LocalMap(root)

    def test_replay_isolation_malformed_and_time_order(self):
        from simulation.carmaker.pix_resilience import packets

        np = self.np
        with patch.object(pix, "SOCKET") as sock, patch.object(pix.subprocess, "run") as remote:
            sock.is_socket.return_value = True
            for opts in [
                {},
                {"joint": b"road", "controller": "lqt", "stress": True},
                {"joint": b"road"},
            ]:
                with self.assertRaises(Invalid):
                    pix.trial("nominal", b"ref", research=True, replay=(1, True, b"trace"), **opts)
            remote.assert_not_called()
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "a.csv"
            a = np.arange(21305)[:, None] * 0.5
            u = np.zeros((935, 16))
            u[:, 1] = np.arange(935)
            u[:, 0] = np.linspace(a[-1, 0], 0, len(u))
            np.savetxt(path, u, delimiter=",", header="example")
            lines = packets(a, path).splitlines()
            self.assertEqual(lines[0].split()[0], b"0")
            self.assertEqual(lines[-1].split()[0], b"21304")
            u[2, 1] = 1
            np.savetxt(path, u, delimiter=",", header="example")
            with self.assertRaisesRegex(ValueError, "invalid observations"):
                packets(a, path)

    def test_observer_rejects_stale_jumps_and_holds_stop(self):
        import shutil
        import subprocess

        if not shutil.which("g++"):
            self.skipTest("g++ required for simulator filter")
        code = r"""
#include <cassert>
#include "pix_observer.h"
using namespace pix;
int main(){
    Observer s;
    Packet first{0,{},{{0,0,0},true},{{1,0,0},true}};
    s.update(0,first,true);
    assert(!s.started);
    for(int i=1;i<=15;++i)s.deadline(i);
    assert(s.stop);
    Observer o;
    for(int i=0;i<5;i++)o.advance(10.,0.);
    Packet delayed{0,{},{{0,0,0},true},{}};
    o.update(5,delayed,true);
    assert(o.started && std::abs(o.pose.x-1.)<1e-6);
    o.update(6,delayed,true);
    o.update(6,Packet{7,{},{{1.,0,0},true},{}},true);
    o.update(10,Packet{1,{},{{1.,0,0},true},{}},true);
    assert(o.late==3 && o.accepted==0);
    o.update(11,Packet{11,o.odo,{{NAN,0,0},true},{{4,0,0},true}},true);
    assert(o.reject==2 && o.accepted==0);
    o.update(12,Packet{12,o.odo,{},{{1.,.1,0},true}},true);
    assert(o.accepted==12 && o.pose.y>0);
    o.deadline(27);
    assert(!o.stop);
    o.deadline(28);
    o.update(29,Packet{29,o.odo,{{1.,0,0},true},{}},true);
    assert(o.stop && o.first_stop==28 && o.accepted==12);
    Observer raw;
    raw.update(5,delayed,false);
    assert(raw.pose.x==0.);
}
"""
        with tempfile.TemporaryDirectory() as folder:
            binary = Path(folder) / "observer"
            subprocess.run(
                [
                    "g++",
                    "-std=c++17",
                    "-Wall",
                    "-Wextra",
                    "-Werror",
                    "-I",
                    str(pix.HERE),
                    "-I",
                    str(pix.FILTER.parent),
                    "-x",
                    "c++",
                    "-",
                    "-o",
                    str(binary),
                ],
                input=code.encode(),
                check=True,
            )
            subprocess.run([str(binary)], cwd=folder, check=True)

    def test_only_verified_robust_runs_count_as_a_candidate(self):
        from simulation.carmaker import pix_resilience as pack
        from simulation.carmaker import pix_surface

        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            with (
                patch.object(pix, "SOCKET") as sock,
                patch.object(pix_surface, "reconstruct", return_value=root) as assets,
                patch.object(pack, "campaign", return_value={"passed": True}) as simulate,
            ):
                sock.is_socket.return_value = False
                with self.assertRaises(Invalid):
                    pix.experiment("robust")
                assets.assert_not_called()
                sock.is_socket.return_value = True
                self.assertTrue(pix.experiment("robust")["passed"])
                assets.assert_called_once_with(pix.ARCHIVE, refine=True)
                simulate.assert_called_once_with(root)
            cases = pack.scenarios()
            results = [dict(c, trace_sha256="one", passed=True) for c in cases]
            plan = dict(cases=cases)
            self.assertEqual((len(results), sum(c["mode"] > 6 for c in cases)), (17, 2))
            self.assertTrue(pack.summarize(root, plan, results)["candidate_passed"])
            self.assertFalse(pack.summarize(root, plan, results[:-1])["candidate_passed"])
            results[0]["trace_sha256"] = "changed"
            self.assertFalse(pack.summarize(root, plan, results)["candidate_passed"])
            results[0]["trace_sha256"] = "one"
            next(c for c in results if c["mode"] == 8)["passed"] = False
            self.assertFalse(pack.summarize(root, plan, results)["candidate_passed"])

    def test_dual_pass_limits_with_transient_and_no_data(self):
        from simulation.carmaker import pix_edges as edges

        np = self.np
        up = np.zeros((80, 320, 10), np.float32)
        up[:, :, 0] = 20
        up[:, :, 2] = 20

        def wall(p, cols):
            p[:, cols, 2] = 0
            p[:, cols, 3] = 20
            p[:, cols, 5] = 20

        wall(up, slice(0, 60))
        wall(up, slice(200, None))
        down = up.copy()
        wall(up, slice(145, 152))
        # A one-pass obstruction on the pavement should not shrink the road.
        with patch.object(
            edges, "grid", side_effect=lambda root, key, held: up if key == "uphill" else down
        ):
            a, b = edges.evidence(None)
            self.assertTrue(np.allclose(a, [4.0, 3.0], atol=0.11))
            self.assertTrue(np.allclose(a, b))
        a[10:23, 0] = b[10:23, 0] = np.nan
        y, status = edges.consolidate(a[:, 0], b[:, 0])
        self.assertEqual(status[13], -1)
        self.assertEqual(status[24], 3)
        self.assertTrue(np.isfinite(y).all())
        with self.assertRaises(ValueError):
            edges.consolidate(a[:, 0] * np.nan, b[:, 0] * np.nan)
        self.assertTrue(np.isnan(edges.detect(np.zeros_like(up), 1)).all())
        self.assertEqual(edges.stripe_score(down).max(), 0.0)

    def test_variable_road_uses_four_corners_and_no_fixed_width_substitution(self):
        from simulation.carmaker import pix_edges, pix_scene

        np = self.np
        axis = np.c_[np.arange(100.0), np.zeros((100, 2))]
        lines = []
        for tag, owner, offset in [
            ("LateralCenterLineOffset", 0, 0.0),
            ("LaneSection.0.LaneL.0.Width", 42677, 4.0),
            ("LaneSection.0.LaneR.0.Width", 42689, 2.0),
        ]:
            lines.append("Link.0." + tag + ".Points:")
            for j in range(4):
                lines.append(
                    f"\t{j + 1} {owner} {j * 20 if j < 3 else 0} {int(j == 3)} {offset} 0 0 0 4"
                )
        widths = pix_edges.decode(lines, axis[:, 0])
        self.assertTrue(np.allclose(widths, [4, 2]))
        lines[-2] = lines[-2].replace("2.0 0 0 0 4", "2.0 1 0 0 4")
        with self.assertRaisesRegex(ValueError, "discontinuous"):
            pix_edges.decode(lines, axis[:, 0])
        q = np.zeros((1, 5))
        q[0, 1] = 50
        self.assertGreater(self.score.physical_margin(q, axis, widths), 1)
        widths[51, 1] = 0.91
        self.assertLess(self.score.physical_margin(q, axis, widths), 0.4)
        vertices, colour = pix_scene.pavement(
            axis,
            np.gradient(axis[:, :2], axis=0),
            np.zeros(len(axis)),
            widths,
            np.full_like(widths, 3),
            np.full(len(axis), np.nan),
        )
        self.assertEqual(vertices[:, 1].min(), -2)
        self.assertEqual(vertices[:, 1].max(), 4)
        self.assertFalse(np.any(np.all(colour == [246, 186, 84], axis=1)))

    def test_boundary_campaign_keeps_observer_and_rejects_changed_arm(self):
        from simulation.carmaker import pix_edges, pix_surface
        from simulation.carmaker import pix_resilience as pack

        cases = pack.scenarios(True)
        self.assertTrue(all(c["protected"] for c in cases))
        for a, b in zip(cases[:14:2], cases[1:14:2]):
            self.assertEqual((a["variant"], a["mode"]), (b["variant"], b["mode"]))
            self.assertTrue(a["candidate"] and not b["candidate"])
            self.assertNotEqual(a["profile"], b["profile"])
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            with (
                patch.object(pix, "SOCKET") as sock,
                patch.object(pix_surface, "reconstruct", return_value=root),
                patch.object(pix_edges, "prepare", return_value=root / "geometry") as build,
                patch.object(pack, "campaign") as drive,
            ):
                sock.is_socket.return_value = False
                with self.assertRaises(Invalid):
                    pix.experiment("boundaries")
                build.assert_not_called()
                sock.is_socket.return_value = True
                pix.experiment("boundaries")
                drive.assert_called_once_with(root, boundaries=root / "geometry")
            results = [dict(c, trace_sha256="same", passed=True) for c in cases]
            plan = dict(cases=cases, variable=True)
            self.assertTrue(pack.summarize(root, plan, results)["candidate_passed"])
            cases[1]["protected"] = False
            self.assertFalse(pack.summarize(root, plan, results)["candidate_passed"])
