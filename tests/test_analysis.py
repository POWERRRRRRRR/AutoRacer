"""T02–T06. Test negative inputs without writing any data into an episode."""
import math
import unittest
from pathlib import Path

from autoracer.bag import Event, decode
from autoracer.common import Invalid, local, parse
from autoracer.episode import classify
from autoracer.replay import Replay, align, stream_hash
from autoracer.trajectory import Observation, predict, straight


class AuditTests(unittest.TestCase):
    def test_state_independence(self):
        d = dict(kind="fixed_route_episode", schema_version=1, status="CLOSED",
                 recording=dict(status="COMPLETE"), run_outcome="runtime_fault")
        self.assertEqual(classify(d)["use"], "diagnostics_only")
        d["run_outcome"] = "finished"
        self.assertEqual(classify(d)["use"], "check_window")
        d["status"] = "OPEN"
        self.assertEqual(classify(d)["use"], "no_complete_window")

    def test_bad_manifest_safe_diagnostics(self):
        for raw, reason in [
            (b'{"secret":"PRIVATE"', "invalid JSON"),
            (b'{"kind":"fixed_route_episode","schema_version":10}', "unsupported"),
            (b'{"kind":"fixed_route_episode","schema_version":1}', "missing recording"),
            (b'{"kind":"fixed_route_episode","schema_version":1,"recording":{}}', "missing status"),
            (b'{"kind":"PRIVATE"}', "unknown kind"),
        ]:
            with self.assertRaisesRegex(Invalid, reason) as exc:
                classify(parse(raw))
            self.assertNotIn("PRIVATE", str(exc.exception))

    def test_local_paths_only(self):
        for path in ("/dev/null","../unknown","session/../../other"):
            with self.assertRaises(Invalid):
                local(Path.cwd(), path)

    def test_hash_rejection(self):
        from autoracer.episode import _verify
        with self.assertRaisesRegex(Invalid, "hash mismatch"):
            _verify(Path(__file__).resolve().parents[1]/"autoracer", [{"path":"preview.json","sha256":"0"*64}], "path", "")

    def test_cli_error_redaction(self):
        from unittest.mock import patch
        from contextlib import redirect_stderr
        from io import StringIO
        from autoracer.__main__ import main
        err = StringIO()
        with patch("autoracer.episode.audit", side_effect=KeyError("PRIVATE")), redirect_stderr(err):
            self.assertEqual(main(["audit", "path"]), 2)
        self.assertNotIn("PRIVATE", err.getvalue())

    def test_reject_other_cdr(self):
        with self.assertRaises(Invalid):
            decode("gate", 10, bytes(80))


class AnalysisTests(unittest.TestCase):
    def test_late_and_reset(self):
        events = [Event(1,2,"gate",2), Event(3,4,"speed",2), Event(1,7,"gate",10)]
        r = Replay(events)
        self.assertEqual(r.advance(4), events[:2])
        r.reset()
        self.assertEqual(stream_hash(r.drain(4)), stream_hash(events))
        with self.assertRaises(Invalid):
            Replay(events[::-1])

    def test_mae(self):
        for speeds, expected in [((2,2),0), ((1,5),2)]:
            items = [Event(1,1,"state",True),Event(2,2,"gate",2),
                     Event(3,3,"speed",speeds[0]), Event(4,4,"speed",speeds[1])]
            result, _ = align(items, 3, 4)
            self.assertEqual(result["value"], expected)
            self.assertEqual(result["valid"], 2)

    def test_exclusions_and_no_pairs(self):
        events = [Event(0,0,"speed",0),Event(1,1,"state",True),Event(1,1,"speed",0),
                  Event(2,2,"gate",2),Event(5,5,"state",True),Event(6,6,"speed",1),
                  Event(7,7,"speed",-1)]
        result, _ = align(events, 0, 7, age=3)
        self.assertIsNone(result["value"])
        self.assertEqual(result["feedback"], 4)
        self.assertEqual(result["excluded"], {"inactive_or_stale_state":1,"stale_request":1,
                                             "no_valid_request":1,"invalid_or_direction_conflict":1})

    def test_invisible_request(self):
        items = [Event(0,0,"state",True), Event(1,1,"gate",4),
                 Event(2,4,"gate",8), Event(3,5,"speed",4)]
        result, _ = align(items, 0, 5)
        self.assertEqual(result["value"], 0)

    def test_straight_only(self):
        obs = Observation(1, 2, 0, 0, 0, 1, 0)
        self.assertEqual(predict(straight, obs, 2, 3)["points"][-1], (1,1,0,0,1))

    def test_both_models(self):
        from autoracer.turn import turn
        for rate in (0, math.pi/2, -math.pi/2):
            obs = Observation(1, 2, 0, 0, 0, 1, rate)
            a,b = [predict(f,obs,2,3)["points"] for f in (straight,turn)]
            self.assertEqual(a[-1], (1,1,0,0,1))
            if not rate:
                self.assertEqual(a,b)
            else:
                self.assertAlmostEqual(b[-1][1], 2/math.pi)
                self.assertAlmostEqual(b[-1][2], 1/rate)
                self.assertAlmostEqual(b[-1][3], rate)
        for method in (straight,turn):
            for missing, now in ((None,2),(obs,1),(obs,10)):
                with self.assertRaises(Invalid):
                    predict(method, missing, now, 3)
