"""Synthetic producer fixtures. The project thresholds are never replaced outside this test."""

from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from autoracer.common import canonical, digest, Invalid
from autoracer.tm99 import (
    capture,
    CHECKS,
    clearance,
    dashboard,
    EVALUATOR,
    fingerprints,
    history,
    MODIFIERS,
    ndt_trace,
    stale_witness,
    summarize,
    TEST,
    trace,
)


class Reports(unittest.TestCase):
    def test_stale_witness_rejects_non_faults(self):
        witness = dict(
            now_sec=4,
            receipt_age_sec=2.05,
            receipt_timeout_sec=2,
            source_age_sec=2.14,
            source_timeout_sec=2.1,
            timer_overrun_count=0,
            rejected_future=0,
            rejected_out_of_order=0,
            extra="private",
        )
        marker = b"stale-input witness: reason=NDT_POSE_STALE "
        self.log.write_bytes(marker + canonical(witness))
        self.assertNotIn("extra", stale_witness(self.log))
        self.log.write_bytes(marker + canonical(dict(witness, receipt_age_sec=0.1, source_age_sec=0.1)))
        with self.assertRaises(Invalid):
            stale_witness(self.log)

    def test_sampled_ndt_timing(self):
        def sample(t, age):
            return (
                canonical(
                    dict(
                        schema_version=7,
                        sim_stamp=t,
                        progress_s_m=8230,
                        raw_ndt=dict(age_sec=age, stamp=t - age),
                        ndt_quality=dict(iteration_num=dict(stamp=t - 0.1, value=20)),
                    )
                )
                + b"\n"
            )

        self.log.write_bytes(sample(6, 0.1) + sample(7, 1.1))
        r = ndt_trace(self.log)
        self.assertAlmostEqual(r["peak"]["age_s"], 1.1)
        self.assertEqual(r["windows_25m"]["8230"]["samples"], 2)
        self.assertIsNone(r["windows_25m"]["all"]["median_ms"])

        def missing(t):
            return (
                canonical(
                    dict(schema_version=7, sim_stamp=t, progress_s_m=8230, raw_ndt=None, ndt_quality={})
                )
                + b"\n"
            )

        self.log.write_bytes(missing(5) + missing(5.1) + missing(5.5) + sample(5.6, 0.05))
        r = ndt_trace(self.log)
        self.assertEqual(
            (r["missing_samples"], r["gap_count"], r["longest_missing"]["count"]), (3, 2, 2)
        )
        self.log.write_bytes(sample(7, 1) + sample(7, 2))
        with self.assertRaises(Invalid):
            ndt_trace(self.log)

    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.session = self.root / "session-20261216T123456123456Z"
        self.path = self.session / "results/20261216_123456"
        self.path.mkdir(parents=True)
        self.log = self.session / "SimOutput/simulator/Log/test.log"
        self.log.parent.mkdir(parents=True)
        self.log.write_text(
            "SIM_END 0s 0m\nSIM_START " + TEST + "\n"
            "Vehicle progress: sim_time=12.0 road_s=9.0 lateral_t=0.2 distance=10.5 "
            "speed=1.2 on_road=1 roadeval_ok=1 link_s=7.0\nSIM_END 12s\n"
        )
        source = dict(
            evaluator_sha256=EVALUATOR, course_manifest_sha256="1" * 64, road_extents_sha256="2" * 64
        )
        assets = {
            TEST: "3" * 64,
            "run_tm99_plan5.sh": "4" * 64,
            "manifest.json": "1" * 64,
            "road_extents.csv": "2" * 64,
            "evaluate_tm99_race_contract.py": EVALUATOR,
            "race_runtime_probe.py": "5" * 64,
            "tm99_pose_covariance_modifier_example": next(iter(MODIFIERS)),
        }
        self.manifest = "".join(f"{v}  /mock/{k}\n" for k, v in assets.items())
        (self.path / "run_contract_sha256.txt").write_text(self.manifest)
        self.doc = dict(
            schema_version=6,
            result="PASS",
            course_length_m=10638.878804273,
            progress_s_m=10638.1,
            runtime_manager=dict(state="FINISHED", reason="STOP_CONFIRMED"),
            course_tracking=dict(
                cross_track_abs_max_m=0.4, cross_track_abs_p95_m=0.2, heading_error_abs_max_deg=2
            ),
            steady_speed_error_mps=dict(max=0.2),
            p95_abs_heading_error_deg=1,
            localization=dict(xy_error_m=dict(max=0.7, p95=0.3)),
            fault_reasons=[],
            max_speed_mps=9,
            min_physical_road_margin_m=0.4,
            sim_to_wall_ratio=1,
            final_control_apply_age_sec=dict(p95=0.004),
            control_mode=4,
            gear=22,
            route_state=6,
            operation_mode=dict(control_enabled=False),
            configured_speed_limit_mps=10,
            extrema=dict(min_physical_road_margin=dict(progress_s_m=2300)),
        )
        source["race_report_sha256"] = digest(canonical(self.doc))
        self.report = self.path / "race_runtime_report.json"
        self.report.write_bytes(canonical(self.doc))
        self.contract = dict(
            schema_version=1,
            contract="tm99_low_speed_closed_loop_v4",
            status="PASS",
            route_scope="full_tm99_downhill",
            source=source,
            observed=dict(progress_s_m=10638.1),
            configured_speed_limit_mps=10,
            checks={k: True for k in CHECKS},
            thresholds=dict(
                steady_speed_error_max_mps=1,
                heading_error_p95_deg=3,
                course_tracking_heading_error_max_deg=8,
                minimum_physical_road_margin_m=0.2,
            ),
        )
        self.check = self.path / "race_contract_report.json"
        mock = patch("autoracer.tm99.THRESHOLDS", digest(canonical(self.contract["thresholds"])))
        mock.start()
        self.addCleanup(mock.stop)

    def test_capture_and_history(self):
        self.check.write_bytes(canonical(self.contract))
        self.assertEqual(summarize(self.path)["checked"], 37)
        self.assertEqual(trace(self.log)["samples"], [[12.0, 10.5, 1.2, 1, 1]])
        (self.session / "OuterSkin.obj").write_bytes(b"example")
        data = capture(self.session)
        self.assertTrue(data["diagnostic_only"])
        self.assertFalse(data["robustness_verified"])
        folder = self.root / "dashboard"
        folder.mkdir()
        p = folder / (self.session.name + ".json")
        p.write_bytes(canonical(data))
        (folder / "history.json").write_bytes(canonical(history(self.session)))
        item = dashboard(folder)["runs"][0]
        self.assertTrue(item["proxy"])
        self.assertEqual(item["nearby"]["min_physical_road_margin"], [1, 1])
        self.assertNotIn(b"/mock/", canonical(item))
        p.write_bytes(canonical(dict(data, progress_m=1)))
        with self.assertRaises(Invalid):
            dashboard(folder)

    def test_managed_report_bound_to_ticket_and_configuration(self):
        from autoracer.plan5 import ASSETS_SHA, BUNDLE, ROAD_SHA
        from autoracer.simulation import archive

        self.check.write_bytes(canonical(self.contract))
        data = capture(self.session)
        data.pop("snapshot_sha256")
        data.update(fixed_assets_sha256=ASSETS_SHA, road_extents_sha256=ROAD_SHA)
        data["proxy_sha256"] = "39a3b280d88bebfc72ad8b513ca29119f0ca84ca28de049be66399c7f4e3d0d1"
        data["snapshot_sha256"] = digest(canonical(data))
        config = dict(vehicle="hooke2-pandar40", route="tm99-downhill", localization="fusion",
                      profile="cap10", scope="full")
        job = dict(ticket="a"*32, launcher=BUNDLE, config=config, session=self.session.name,
                   report=data, confirmed=True, limit_mps=10, exit=0, runtime="PASS", contract="PASS",
                   status="passed", started=1, finished=10)
        folder = self.root / "dashboard"
        for change in (dict(limit_mps=15), dict(confirmed=False), dict(session="../bad"),
                       dict(report=dict(data, progress_m=0)), dict(config=dict(config, localization="ndt-only"))):
            with self.assertRaises(Invalid):
                archive(dict(job, **change), folder)
        self.assertFalse(folder.exists())
        archive(job, folder)
        archive(job, folder)
        self.assertEqual(dashboard(folder)["runs"][0]["managed"]["ticket"], job["ticket"])
        with self.assertRaises(Invalid):
            archive(dict(job, ticket="b"*32), folder)

    def test_clearance_both_sides(self):
        raw = b"index,s,left_road_extent,right_road_extent\n0,0,1,2\n1,2,2,1\n"
        e = dict(
            course_segment_index=0,
            course_segment_ratio=0.5,
            cross_track_m=-0.75,
            heading_error_deg=0,
            progress_s_m=1,
            physical_road_margin_m=-0.1505,
        )
        self.assertEqual(clearance(e, raw)["side"], "right")
        self.assertEqual(clearance(dict(e, cross_track_m=0.75), raw)["side"], "left")
        with self.assertRaises(Invalid):
            clearance(dict(e, physical_road_margin_m=0.1505), raw)

    def test_pair_only_after_binding_assets(self):
        self.check.write_bytes(canonical(self.contract))
        (self.session / "OuterSkin.obj").write_bytes(b"same")
        a = capture(self.session)
        b = dict(a, session="session-20261216T123456123457Z", variant="ndt-control")
        folder = self.root / "dashboard"
        folder.mkdir()

        def write(row):
            raw = {k: v for k, v in row.items() if k != "snapshot_sha256"}
            (folder / (raw["session"] + ".json")).write_bytes(
                canonical(dict(raw, snapshot_sha256=digest(canonical(raw))))
            )

        write(a)
        write(b)
        self.assertEqual(dashboard(folder)["runs"][0]["paired_session"], a["session"])
        for change in (
            dict(stopped=False),
            dict(proxy_sha256="a" * 64),
            dict(fixed_assets_sha256="b" * 64),
            dict(checked=0),
        ):
            write(dict(b, **change))
            self.assertTrue(all("paired_session" not in run for run in dashboard(folder)["runs"]))

    def test_partial(self):
        self.report.write_bytes(canonical(dict(self.doc, result="INCOMPLETE", runtime_manager=None)))
        result = summarize(self.path)
        self.assertEqual(result["contract"], "absent")
        self.assertFalse(result["stopped"])
        self.assertFalse(result["execution_authorized"])

    def test_missing_checks_and_drift(self):
        self.check.write_bytes(canonical(dict(self.contract, checks=dict(complete=True))))
        with self.assertRaises(Invalid):
            summarize(self.path)
        self.check.write_bytes(canonical(self.contract))
        self.report.write_bytes(canonical(dict(self.doc, gear=1)))
        with self.assertRaises(Invalid):
            summarize(self.path)
        with self.assertRaises(Invalid):
            history(self.session)
        self.contract["source"]["race_report_sha256"] = digest(self.report.read_bytes())
        self.check.write_bytes(canonical(self.contract))
        with self.assertRaises(Invalid):
            summarize(self.path)

    def test_failure(self):
        self.contract["checks"]["physical_road_margin"] = False
        self.check.write_bytes(canonical(dict(self.contract, status="FAIL")))
        with self.assertRaises(Invalid):
            summarize(self.path)
        self.report.write_bytes(canonical(dict(self.doc, min_physical_road_margin_m=0.15)))
        self.contract["source"]["race_report_sha256"] = digest(self.report.read_bytes())
        self.check.write_bytes(canonical(dict(self.contract, status="FAIL")))
        self.assertEqual(summarize(self.path)["failed_checks"], ["physical_road_margin"])
        with self.assertRaises(Invalid):
            fingerprints((self.manifest + "0" * 64 + "  /mock/manifest.json\n").encode())
        with self.assertRaises(Invalid):
            trace_file = self.log.read_text()
            self.log.write_text(trace_file + trace_file)
            trace(self.log)
