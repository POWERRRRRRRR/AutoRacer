"""Independent research registration, execution, removal and negative contracts."""

from dataclasses import replace
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from autoracer import research
from autoracer.common import Invalid, digest
from autoracer.research import Adapter, BUILTINS, Sample, Session, exercise, registry, run, score_forecast
from autoracer.trajectory import Observation, predict, straight


NOW = 1_000_000_000
STATE = Observation(NOW, NOW, 0, 0, 0, 1, 0)


def frame(family):
    channels = dict(front=(0, 1, 2, 3), state=STATE, actions=(0, 0, 0),
                    calibration="synthetic-camera-v1", instruction="inspect_route",
                    instruction_version="intent-v1", tool="list_summary_fields")
    return {key: Sample(NOW, channels[key]) for key in research.ROLES[family][0]}


class Research(unittest.TestCase):
    def test_each_adapter_is_optional_and_cannot_change_existing_results(self):
        before = predict(straight, STATE, NOW, research.AGE_NS)
        reference = exercise()["probes"]
        for entry in BUILTINS:
            with self.subTest(name=entry.name):
                alone = registry(entry)
                without = registry(*(e for e in BUILTINS if e != entry))
                data = frame(entry.name)
                first = run(entry.name, data, NOW, adapters=alone)
                self.assertEqual(first, run(entry.name, data, NOW))
                self.assertEqual(first, run(entry.name, data, NOW, adapters=alone))
                self.assertFalse(first["execution_authorized"])
                self.assertEqual(exercise(entry.name)["probes"], {entry.name: reference[entry.name]})
                with self.assertRaises(Invalid):
                    run(entry.name, data, NOW, adapters=without)
                with self.assertRaises(Invalid):
                    registry(entry, entry)
                self.assertEqual(before, predict(straight, STATE, NOW, research.AGE_NS))

    def test_declared_channels_and_clock(self):
        for key, channel, value in [
            ("e2e", "front", (0, 1, 2, 256)),
            ("e2e", "calibration", None),
            ("vla", "instruction", "grant_execution"),
            ("vla", "instruction_version", "unknown"),
            ("wm", "actions", (0, 0, float("nan"))),
            ("wm", "state", replace(STATE, sample_ns=NOW - research.AGE_NS - 1)),
            ("wm", "state", replace(STATE, sample_ns=float(NOW))),
            ("rua", "tool", "apply_profile"),
        ]:
            with self.subTest(channel=channel), self.assertRaises(Invalid):
                run(key, dict(frame(key), **{channel: Sample(NOW, value)}), NOW)
        for entry in BUILTINS:
            key = entry.name
            data = frame(key)
            channel = next(iter(data))
            value = data[channel].value
            for stamp in (NOW + 1, NOW - research.AGE_NS - 1, False):
                with self.subTest(key=key, stamp=stamp), self.assertRaises(Invalid):
                    run(key, dict(data, **{channel: Sample(stamp, value)}), NOW)
            with self.assertRaises(Invalid):
                run(key, dict(data, future_labels=Sample(NOW, (1, 2, 3))), NOW)
            del data[channel]
            with self.assertRaises(Invalid):
                run(key, data, NOW)

    def test_reset_and_future_labels_are_evaluation_only(self):
        data = frame("wm")
        session = Session("wm")
        report = session.step(data, NOW)
        for t in (NOW, NOW - 1, True):
            with self.assertRaises(Invalid):
                session.step(data, t)
        with self.assertRaises(Invalid):
            session.step({}, NOW+1)
        session.reset()
        self.assertEqual(report, session.step(data, NOW))
        labels = [Sample(NOW + i * 100_000_000, i) for i in (1, 2, 3)]
        self.assertEqual(score_forecast(report, labels)["absolute_error_mps"], [0, 1, 2])
        with self.assertRaises(Invalid):
            score_forecast(report, labels[::-1])
        with self.assertRaises(Invalid):
            score_forecast(dict(report, digest="0" * 64), labels)
        self.assertEqual(report, run("wm", data, NOW))

    def test_trajectory_cannot_grant_authority_or_skip_points(self):
        import autoracer.research_probes as probes
        data = frame("e2e")
        output = run("e2e", data, NOW)["result"]
        candidate = output["candidate"]
        for field, bad in (("execution_authorized", True), ("valid_until_ns", NOW),
                           ("frame", "other"), ("points", []), ("points", candidate["points"][::-1])):
            with self.subTest(field=field), patch.object(probes, "e2e", return_value=dict(
                    output, candidate=dict(candidate, **{field: bad}))), self.assertRaises(Invalid):
                run("e2e", data, NOW)


class Extension(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.package = Path(temp.name)
        self.path = self.package / "research_alternative.py"
        probe = "research_probes.py"
        (self.package / probe).write_bytes((research.PACKAGE / probe).read_bytes())
        replacements = patch.object(research, "PACKAGE", self.package)
        replacements.start()
        self.addCleanup(replacements.stop)

    def extension(self, body, timeout=1000):
        self.path.write_text("def infer(data, now):\n    " + body + "\n")
        return Adapter("alternative", "rua", "test-1", digest(self.path.read_bytes()), timeout)

    def test_external_registration_is_pinned_lazy_and_removable(self):
        entry = self.extension('return dict(kind="intent", tool=data["tool"])')
        original = registry(*BUILTINS)
        selected = registry(*BUILTINS, entry)
        data = frame("rua")
        before = run("rua", data, NOW, adapters=original)
        with self.assertRaises(Invalid):
            registry(replace(entry, name="../outside"))
        with self.assertRaises(Invalid):
            registry(replace(entry, name="rua"))
        report = run("alternative", data, NOW, adapters=selected)
        self.assertEqual(report["contract"]["source_sha256"], entry.sha256)
        self.assertEqual(report["result"], before["result"])
        self.assertEqual(report["contract"]["runtime"], "isolated-python")
        result = exercise(entry.name, adapters=selected)
        self.assertEqual(result["probes"][entry.name]["contract"]["family"], "rua")
        self.path.write_text("raise AssertionError()")
        with self.assertRaisesRegex(Invalid, "source changed"):
            run("alternative", data, NOW, adapters=selected)
        missing = self.extension("import nonexistent_dependency")
        with self.assertRaisesRegex(Invalid, "isolated research adapter failed"):
            run("alternative", data, NOW, adapters=registry(missing))
        self.path.unlink()
        with patch("subprocess.run", side_effect=AssertionError("unexpected process")):
            self.assertEqual(before, run("rua", data, NOW, adapters=selected))
            self.assertEqual(before, run("rua", data, NOW, adapters=original))
            with self.assertRaisesRegex(Invalid, "unknown adapter"):
                run("alternative", data, NOW, adapters=original)

    def test_worker_cannot_read_host_inputs_or_return_commands(self):
        marker = self.package / "private"
        marker.write_text("private")
        for body, reason in [
            (f"open({str(marker)!r}).read()", "adapter failed"),
            ("open('/report', 'w')", "adapter failed"),
            ("import sys; sys.audit('subprocess.Popen')", "adapter failed"),
            ("return dict(kind='intent', tool='apply_profile')", "unapproved output"),
            ("return dict(kind='intent', tool=data['tool'], command=1)", "unapproved output"),
            ("return dict(kind='command', velocity_mps=1)", "wrong research result"),
            ("while True: pass", "deadline exceeded"),
        ]:
            entry = self.extension(body, timeout=150 if body.startswith("while") else 1000)
            with self.subTest(body=body), self.assertRaisesRegex(Invalid, reason):
                run(entry.name, frame("rua"), NOW, adapters=registry(entry))
        self.assertEqual(marker.read_text(), "private")


class PredictionTuning(unittest.TestCase):
    @staticmethod
    def scene(name, measured_gain):
        from autoracer.bag import Event
        from autoracer.turn import turn
        from autoracer.replay import stream_hash

        events = []
        for i in range(31):
            t = i * 100_000_000
            pose = turn(replace(STATE, yaw_rate=measured_gain), i / 10)
            for kind, value in (("state", True), ("gate", 1), ("odom", (*pose, 1, 1)), ("speed", 1)):
                events.append(Event(t, t, kind, value))
        meta = dict(map=name, episode=name, manifest=name, course=name, databases={"db": name},
                    events=stream_hash(events))
        return meta, events, [0, events[-1].sample]

    def test_search_choice_cannot_see_holdout_or_apply_parameters(self):
        from autoracer.tuning import tune
        search = self.scene("search", .75)
        reports = []
        for gain, eligible in ((.76, True), (1.0, False)):
            held = self.scene("held", gain)
            with patch("autoracer.tuning._recording", side_effect=[search, held]):
                report = tune("a", holdout="b")
            self.assertEqual(report["candidate"]["gain"], .75)
            self.assertEqual(report["rollback"], report["baseline"])
            self.assertEqual(report["review_candidate"], eligible)
            self.assertFalse(report["execution_authorized"] or report["auto_apply"])
            reports.append(report)
        self.assertEqual(reports[0]["search"], reports[1]["search"])
        self.assertNotEqual(reports[0]["protocol_sha256"], reports[1]["protocol_sha256"])

    def test_contamination_budget_and_ignored_setting(self):
        from autoracer.tuning import _separate, tune
        first = self.scene("a", .75)
        second = self.scene("b", .8)
        for key in first[0]:
            with self.subTest(key=key), self.assertRaises(Invalid):
                _separate(first[0], dict(second[0], **{key: first[0][key]}))
        with patch("autoracer.tuning._recording", return_value=first):
            with patch("autoracer.tuning.BUDGET", 4), self.assertRaisesRegex(Invalid, "budget"):
                tune("a")
            with patch("autoracer.tuning.turn", return_value=(0, 0, 0)), self.assertRaisesRegex(Invalid, "readback"):
                tune("a")

    def test_open_fault_and_reused_episode_cannot_be_independent(self):
        from autoracer.source import ROOT
        from autoracer.tuning import tune
        from tests.verify import CASES

        paths = [ROOT / "data" / "episodes" / name for name, *_ in CASES]
        for held in paths:
            with self.subTest(episode=held.name), self.assertRaises(Invalid):
                tune(paths[0], holdout=held)
