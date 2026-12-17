"""Offline contracts, including the paths that must never produce a pass."""

from copy import deepcopy
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Event
import unittest

from autoracer.campaign import ARTIFACTS, CASES, METRICS, evaluate, plan_hash, select_profile
from autoracer.common import Invalid, canonical, checkpoint, digest
from autoracer.compose import preview
from autoracer.pipeline import pose_source, trajectory_source, Snapshot, PLANNERS, CONTROLLERS
from autoracer.research import exercise
from autoracer.studio import Experiments, compare, config, resolve


def fixtures():
    plan = dict(
        schema=1,
        track="TM99",
        scope="section",
        synthetic=True,
        threshold_source="synthetic_test_only",
        completion_rate=1,
        artifacts={k: digest(k.encode()) for k in ARTIFACTS},
        limits={k: 1 for k in METRICS},
        tolerances={k: 0 for k in METRICS},
        cases=[
            dict(
                id=k,
                kind=k,
                testrun_sha256=digest(k.encode()),
                seeds=[5],
                expected="controlled_exit" if k == "localization_delay" else "finish",
            )
            for k in sorted(CASES)
        ],
    )
    rows = [
        dict(
            plan_sha256=plan_hash(plan),
            case=c["id"],
            seed=5,
            side=v,
            attempt=1,
            evidence_sha256=digest((v + c["id"]).encode()),
            outcome=c["expected"],
            stopped=True,
            boundary_violation=False,
            unauthorized=False,
            metrics={k: 1 for k in METRICS},
        )
        for c in plan["cases"]
        for v in ("baseline", "candidate")
    ]
    return plan, rows


class Campaign(unittest.TestCase):
    def test_paired(self):
        p, r = fixtures()
        out = evaluate(p, r)
        self.assertEqual(out["planned"], 10)
        self.assertTrue(out["metrics_met"])
        self.assertFalse(out["execution_authorized"] or out["evidence_verified"])
        self.assertFalse(evaluate(p, r[:-1])["metrics_met"])
        r.append(dict(r[0], attempt=2, evidence_sha256="1" * 64))
        r[0]["outcome"] = "fault"
        out = evaluate(p, r)
        self.assertEqual(out["recorded"], 11)
        self.assertFalse(out["metrics_met"])
        self.assertEqual(sum(v["ok"] for v in out["rates"]), 9)

    def test_invalid_plan_or_evidence(self):
        p, r = fixtures()
        with self.assertRaises(Invalid):
            plan_hash(dict(p, cases=p["cases"][:-1]))
        with self.assertRaises(Invalid):
            evaluate(dict(p, scope="full"), r)
        with self.assertRaises(Invalid):
            evaluate(p, r + r[:1])
        r[0]["metrics"]["gpu_pct"] = float("nan")
        with self.assertRaises(Invalid):
            evaluate(p, r)

    def test_units_and_retries(self):
        p, r = fixtures()
        with self.assertRaises(Invalid):
            evaluate(p, r + [dict(r[0], attempt=3, evidence_sha256="f" * 64)])
        for key, value in (
            ("gpu_pct", 101),
            ("saturation_fraction", 1.1),
            ("dropped_frames", 0.5),
            ("deadline_misses", True),
        ):
            with self.subTest(key=key), self.assertRaises(Invalid):
                evaluate(p, [dict(r[0], metrics=dict(r[0]["metrics"], **{key: value}))] + r[1:])
        with self.assertRaises(Invalid):
            plan_hash(dict(p, schema=True))

    def test_hard_and_relative(self):
        p, r = fixtures()
        for change in (
            dict(stopped=False),
            dict(unauthorized=True),
            dict(boundary_violation=True),
            dict(outcome="controlled_exit"),
        ):
            self.assertFalse(evaluate(p, [dict(r[0], **change)] + r[1:])["metrics_met"])
        r[0]["metrics"]["cpu_pct"] = 0.5
        self.assertIn([r[0]["case"], 5, "relative", "cpu_pct"], evaluate(p, r)["issues"])
        r[1]["metrics"]["min_clearance_m"] = -0.1
        self.assertIn("min_clearance_m", evaluate(p, r)["attempts"][1]["failures"])

    def test_grid(self):
        plan = dict(search=["a"], holdout=["b"], budget=3, min_gain_s=1, approved_mps=2)

        def profile(name, a, b):
            return dict(
                id=name,
                maximum_mps=2,
                runs={
                    k: dict(satisfies_constraints=True, readback_mps=2, time_s=t)
                    for k, t in zip("ab", (a, b))
                },
            )

        grid = [profile("base", 10, 10), profile("fast", 8, 9), profile("leak", 9, 1)]
        out = select_profile(plan, grid)
        self.assertTrue(out["review_candidate"])
        self.assertEqual(out["candidate"], "fast")
        self.assertFalse(out["auto_apply"])
        grid[1]["runs"]["b"]["readback_mps"] = 1
        self.assertFalse(select_profile(plan, grid)["review_candidate"])
        with self.assertRaises(Invalid):
            select_profile(dict(plan, holdout=["a"]), grid)
        with self.assertRaises(Invalid):
            select_profile(dict(plan, approved_mps=1), grid)


class Contracts(unittest.TestCase):
    def test_sources(self):
        for mode in ("ndt_only", "ndt_gnss_init", "ndt_gnss_fusion"):
            self.assertEqual(
                pose_source(mode, True, True, True), "ndt+gnss" if mode == "ndt_gnss_fusion" else "ndt"
            )
            self.assertEqual(pose_source(mode, True, True, False), "ndt")
            self.assertIsNone(pose_source(mode, True, False, True))
            self.assertIsNone(pose_source(mode, False, True, True))
        for mode in ("off", "shadow", "enabled"):
            self.assertEqual(
                trajectory_source(mode, True, True, False),
                "candidate" if mode == "enabled" else "reference",
            )
            self.assertIsNone(trajectory_source(mode, False, True, False))
        self.assertIsNone(trajectory_source("enabled", True, True, True))
        self.assertIsNone(trajectory_source("enabled", True, False, False))

    def test_matrix(self):
        from autoracer.pipeline import Evidence, matrix, resolve_frame

        out = matrix(config())
        self.assertEqual(len(out["combinations"]), 9)
        self.assertTrue(all(len(row["expired"]) == 7 for row in out["combinations"]))
        self.assertFalse(Evidence(1, 11, 13).usable(10))
        self.assertIsNone(resolve_frame(config(), 10, {})["trajectory"])
        doc = config()
        doc["request"].update(profile="custom", maximum_mps=4.5)
        self.assertEqual(resolve(doc["request"])["status"], "conflict")
        doc["request"]["vehicle"] = "hooke-01"
        self.assertEqual(resolve(doc["request"])["status"], "match")

    def test_swaps(self):
        snap = Snapshot((1, 2), 3, 4)
        self.assertEqual([f(snap) for f in PLANNERS.values()], [1, 2])
        self.assertEqual([f(snap, 1) for f in CONTROLLERS.values()], [3, 4])

    def test_probes_and_preview(self):
        self.assertEqual(exercise(), exercise())
        self.assertEqual(set(exercise()["probes"]), {"e2e", "vla", "wm", "rua"})
        self.assertTrue(all(v["rejected"] for v in exercise()["probes"].values()))
        self.assertEqual(resolve(config()["request"]), preview(config()))

    def test_research_clock(self):
        from autoracer.research import Sample, run
        from autoracer.trajectory import Observation

        data = dict(state=Sample(5, Observation(6, 7, 0, 0, 0, 1, 0)), actions=Sample(1, (0, 0, 0)))
        with self.assertRaises(Invalid):
            run("wm", data, 8)
        with self.assertRaises(Invalid):
            run("rua", dict(tool=Sample(0, "list_summary_fields")), True)

    def test_jobs(self):
        with TemporaryDirectory() as folder:
            root = Path(folder)
            j = Experiments(root, root)
            try:
                with self.assertRaises(Invalid):
                    Experiments(root, root)
                job = j.submit("a" * 32, "research", "")
                self.assertEqual(job, j.submit("a" * 32, "research", ""))
                j.pool.submit(lambda: None).result(5)
                self.assertEqual(j.get(job)["status"], "done")
                self.assertNotIn(b"a" * 32, canonical(j.get(job)))
                self.assertEqual(len(j.list()), 1)
                self.assertEqual(
                    [event[0] for event in j.get(job)["history"]], ["queued", "running", "done"]
                )
                with self.assertRaises(Invalid):
                    j.submit("a" * 32, "research", "", job)
                with self.assertRaises(Invalid):
                    j.submit("b" * 32, "audit", "../secret")
                entered, go, observed = Event(), Event(), Event()

                def slow(row):
                    entered.set()
                    go.wait(4)
                    try:
                        checkpoint()
                    except Invalid:
                        observed.set()
                        raise

                j.compute = slow
                other = j.submit("b" * 32, "research", "", job)
                self.assertTrue(entered.wait(5))
                j.cancel(other)
                go.set()
                j.pool.submit(lambda: None).result(5)
                self.assertTrue(observed.is_set())
                self.assertEqual(j.get(other)["status"], "cancelled")
                self.assertNotIn("result", j.get(other))
                with self.assertRaises(Invalid):
                    compare(j.get(job), j.get(other))
                j._update(dict(j.get(other), status="running"))
            finally:
                j.close()
            j = Experiments(root, root)
            try:
                self.assertEqual(j.get(other)["status"], "interrupted")
                self.assertEqual(j.get(job)["status"], "done")
            finally:
                j.close()

    def test_comparison(self):
        f = dict(evaluated=3, excluded={}, reference="odom", horizon_s=1, mean_endpoint_error_m=2)
        a = dict(
            status="done",
            episode="one",
            revision="A",
            action="straight",
            result=dict(
                manifest="A",
                stream_sha256="B",
                profile_sha256="C",
                dbs={},
                metric={},
                trajectories=dict(straight=f),
            ),
        )
        b = deepcopy(a)
        b["action"] = "replay"
        b["result"]["trajectories"]["turn"] = dict(f, mean_endpoint_error_m=1)
        self.assertEqual(compare(a, b)["delta_m"], -1)
        self.assertEqual(compare(a, b), compare(b, a))
        with self.assertRaises(Invalid):
            compare(a, a)
        b["result"]["metric"] = {"revision": 2}
        with self.assertRaises(Invalid):
            compare(a, b)
