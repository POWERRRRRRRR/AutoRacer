"""Exercise persistent experiments without HTTP, a live service or a user database."""

from contextlib import closing
from pathlib import Path
import subprocess
import sys
import tempfile
from threading import Event
import unittest
from unittest.mock import patch

from autoracer.common import Invalid, canonical, checkpoint, parse
from autoracer.queue import Experiments, compare, export
from autoracer.source import ROOT
from tests.verify import CASES


class OfflineJobs(unittest.TestCase):
    def setUp(self):
        home = tempfile.TemporaryDirectory()
        self.addCleanup(home.cleanup)
        self.home = Path(home.name)
        self.env = dict(PATH="/usr/bin:/bin", HOME=home.name, LANG="C.UTF-8")
        self.state = self.home / ".local/state/autoracer/local-jobs"

    def cli(self, *args, code=0, root=ROOT):
        proc = subprocess.run(["./AutoRacer", "jobs", "--local", *args], cwd=root, env=self.env,
                              capture_output=True, stdin=subprocess.DEVNULL, timeout=45)
        self.assertEqual(proc.returncode, code, proc.stderr)
        return parse(proc.stdout or proc.stderr)

    def test_without_web_duplicate_retry_and_private_state(self):
        from tests.test_headless import product_copy, remove_studio

        with product_copy() as root:
            remove_studio(root)
            plan = self.cli("preview", "research", root=root)
            self.cli("submit", "research", "--expect", "0" * 64, root=root, code=2)
            command = ("submit", "research", "--ticket", "b"*32, "--expect", plan["request_sha256"])
            first = self.cli(*command, root=root)
            self.assertEqual(first, self.cli(*command, root=root))
            self.assertEqual(first["status"], "done")
            self.assertEqual(first["request_sha256"], plan["request_sha256"])
            self.assertEqual(len(self.cli("list", root=root)), 1)
            retry = self.cli("retry", first["id"], "--ticket", "c"*32, root=root)
            self.assertNotEqual(first["id"], retry["id"])
            self.assertEqual(retry["parent"], first["id"])
            row = self.cli("get", first["id"], root=root)
            self.assertEqual(self.cli("export", first["id"], root=root), export(row))
            self.assertNotIn("result", export(row))
            row.update(ticket="PRIVATE", error="PRIVATE")
            row["result"]["secret"] = "PRIVATE"
            self.assertNotIn(b"PRIVATE", canonical(export(row)))
        self.assertEqual(self.state.stat().st_mode & 0o777, 0o700)
        self.assertTrue(all(p.stat().st_mode & 0o777 == 0o600 for p in self.state.iterdir()))

    def test_real_replay_matches_queue_preview_and_comparison(self):
        episode = CASES[0][0]
        with closing(Experiments(ROOT, self.home / "studio")) as other:
            for action in ("straight", "replay"):
                plan = self.cli("preview", action, episode)
                self.assertEqual(plan, other.handle("job-plan", dict(action=action, episode=episode)))
                result = self.cli("submit", action, episode, "--expect", plan["request_sha256"])
                self.assertEqual(result["status"], "done")
        b, a = self.cli("list")
        value = self.cli("compare", a["id"], b["id"])
        self.assertEqual(value["samples"], 953)
        self.assertAlmostEqual(value["delta_m"], .37319200583500206 - .40303949435449105)
        self.assertEqual(self.cli("export", b["id"])["metrics"]["turn_evaluated"], 953)
        one, two = (self.cli("get", item["id"]) for item in (a, b))
        with self.assertRaises(Invalid):
            compare(one, dict(two, revision="different"))
        self.cli("submit", "replay", CASES[2][0], code=2)
        self.assertEqual(len(self.cli("list")), 2)

    def test_cross_process_cancellation_wins_over_late_result(self):
        entered, finish, stopped = Event(), Event(), Event()

        def slow(row):
            entered.set()
            finish.wait(10)
            try:
                checkpoint()
            except Invalid:
                stopped.set()
            return dict(late=True)

        with closing(Experiments(ROOT, self.state, local_mode=True)) as owner:
            owner.compute = slow
            key = owner.submit("d"*32, "research", "")
            try:
                self.assertTrue(entered.wait(5))
                self.assertEqual(self.cli("get", key)["status"], "running")
                self.cli("export", key, code=2)
                self.assertEqual(self.cli("cancel", key)["status"], "cancelled")
            finally:
                finish.set()
        self.assertTrue(stopped.is_set())
        row = self.cli("get", key)
        self.assertNotIn("result", row)
        self.assertEqual([state for state, _ in row["history"]], ["queued", "running", "cancelled"])
        with self.assertRaises(Invalid):
            compare(row, row)

    def test_lost_owner_marks_interrupted_and_never_resubmits(self):
        proc = subprocess.run([sys.executable, "-B", "-S", "-c", """
import os,sys
from pathlib import Path
from autoracer.queue import Experiments
queue = Experiments(Path.cwd(), Path(sys.argv[1]), local_mode=True)
queue.compute = lambda row: os._exit(42)
queue.submit("e"*32, "research", "")
queue.close()
""", str(self.state)], cwd=ROOT, env=self.env, timeout=10)
        self.assertEqual(proc.returncode, 42)
        [item] = self.cli("list")
        self.assertEqual(item["status"], "interrupted")
        same = self.cli("submit", "research", "--ticket", "e"*32, code=1)
        self.assertEqual(item["id"], same["id"])
        self.assertEqual(len(self.cli("list")), 1)

    def test_reject_shared_or_linked_local_state(self):
        self.state.mkdir(parents=True)
        self.state.chmod(0o755)
        self.cli("list", code=2)
        self.state.chmod(0o700)
        marker = self.home / "private"
        marker.write_text("PRIVATE")
        (self.state / "experiments.sqlite3").symlink_to(marker)
        self.cli("list", code=2)
        self.assertEqual(marker.read_text(), "PRIVATE")

    def test_http_client_remains_explicitly_selectable(self):
        import argparse
        from autoracer import jobs

        parser = argparse.ArgumentParser()
        jobs.register(parser.add_subparsers())
        args = parser.parse_args(["jobs", "--port", "8765", "submit", "research", "--ticket", "a"*32])
        with patch.object(jobs, "request", return_value=dict(id="b"*32)) as request:
            self.assertEqual(jobs.dispatch(args), dict(ticket="a"*32, id="b"*32))
            request.assert_called_once_with("submit", dict(ticket="a"*32, action="research", episode="",
                                                          parent=None), 8765)
