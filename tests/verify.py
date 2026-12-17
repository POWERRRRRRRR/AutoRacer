"""T07: real-data acceptance and optional-strategy removal, with no site packages."""

import contextlib
import io
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import time
import unittest

from autoracer.common import canonical, digest, file_hash, require

ROOT = Path(__file__).resolve().parents[1]
CASES = [
    (
        "20261015T171652+0800-e3x7uuq3",
        "e2370c738f14346083c3ac372bba22b6906bb34924ac0335f63b71ece813e7fb",
        "CLOSED",
        "COMPLETE",
        "finished",
        "check_window",
    ),
    (
        "20261210T172807+0800-h6ym7jz9",
        "da049ac464a7559306559dd242eac274ce21ace44c7e53cf5a0ec25eb0e8d510",
        "CLOSED",
        "COMPLETE",
        "runtime_fault",
        "diagnostics_only",
    ),
    (
        "20261210T174314+0800-uowak2gb",
        "9a5d472439127702754a4516ba3a4d9c6aa9dd172037b8206f9ded41cfcd49da",
        "OPEN",
        "NOT_STARTED",
        "not_started",
        "no_complete_window",
    ),
]


def run_suite():
    suite = unittest.defaultTestLoader.discover(str(ROOT / "tests"))
    result = unittest.TextTestRunner(verbosity=1).run(suite)
    require(result.wasSuccessful() and not result.skipped, "offline suite failed")
    return result.testsRun


def worker():
    """Executed once per variant in an isolated interpreter, not the parent process."""
    from autoracer.__main__ import main

    base = Path(sys.argv[2]).resolve()
    selected = sys.argv[3]
    tracked = {}
    opens = set()

    def guard(event, args):
        if event == "open" and not isinstance(args[0], int):
            path = Path(os.fsdecode(args[0])).resolve()
            require(
                not args[2] & (os.O_WRONLY | os.O_RDWR | os.O_CREAT | os.O_TRUNC | os.O_APPEND),
                "unexpected write",
            )
            require(not path.is_relative_to("/dev"), "device access")
            if any(path.is_relative_to(base / leaf) for leaf in ("data", "maps", "courses")):
                if path not in opens:
                    opens.add(path)
                    tracked[path] = file_hash(path)
        if event.startswith(
            (
                "socket.",
                "subprocess.",
                "os.system",
                "os.remove",
                "os.rename",
                "os.mkdir",
                "os.rmdir",
                "os.chmod",
            )
        ):
            raise RuntimeError("unexpected side effect")

    sys.addaudithook(guard)
    episodes = base / "data/episodes"

    def cli(*args, code=0):
        out, err = io.StringIO(), io.StringIO()
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
            actual = main([str(v) for v in args])
        require(actual == code, "unexpected CLI status for " + args[0])
        raw = out.getvalue() + err.getvalue()
        require(
            not any(
                k in raw.lower()
                for k in ("password", "credentials", "ntrip", "secret", "authorization:")
            ),
            "private field",
        )
        return json.loads(raw)

    report = {}
    start = time.monotonic()
    preview = cli("preview", ROOT / "autoracer/preview.json")
    report["preview"] = preview["sha256"]
    report["audit"] = []
    for i, (name, sha, *expected) in enumerate(CASES):
        path = episodes / name
        row = cli("audit", path)
        require(row["manifest_sha256"] == sha, "sample changed")
        require(
            [row[k] for k in ("session", "recording", "outcome", "use")] == expected, "classification"
        )
        require(row["verified_files"] == (7 if i < 2 else None), "seal")
        require(row["requested_without_messages"] == (0, 10, None)[i], "observed coverage")
        if i:
            cli("replay", path, code=2)
        assets = cli("assets", path, base, code=int(i == 0))
        require(assets["current_matches_snapshot"] == bool(i), "unexpected current course binding")
        require(
            assets["verified_tiles"] == (7 if i else 61) and assets["geometry"]["nominal_feasible"],
            "asset verification",
        )
        report["audit"].append(dict(summary=row, assets=assets))
    extra = ["--straight-only"] if selected == "straight" else []
    begin = time.monotonic()
    report["replay"] = replay = cli("replay", episodes / CASES[0][0], *extra)
    report["replay_s"] = round(time.monotonic() - begin, 4)
    require(
        replay["metric"]["valid"] == 1079
        and replay["metric"]["feedback"] == 1131
        and math.isclose(replay["metric"]["value"], 0.30892303654021197, abs_tol=1e-10),
        "MAE regression",
    )
    require(
        sum(replay["counts"].values()) == 11524
        and replay["stream_sha256"]
        == "77cd1f8e79095a3df8803e2fb511a6d8d856fa8a51f4afbd560f77ae57b175cc",
        "stream drift",
    )
    expected_methods = {"straight", "turn"} if selected == "both" else {"straight"}
    require(set(replay["trajectories"]) == expected_methods, "missing method")
    for name, trajectory in replay["trajectories"].items():
        require(trajectory["predictions"] == 973 and trajectory["evaluated"] == 953, "window drift")
        expected = {"straight": 0.40303949435449105, "turn": 0.37319200583500206}
        require(
            math.isclose(trajectory["mean_endpoint_error_m"], expected[name], abs_tol=1e-9),
            "trajectory regression",
        )
    require(("autoracer.turn" in sys.modules) == (selected == "both"), "optional module isolation")
    require("autoracer.research" not in sys.modules, "model dependency leaked into replay")
    report["modules"] = sorted(k for k in sys.modules if k.startswith("autoracer."))
    if selected == "both":
        episode = episodes / CASES[0][0]
        chain = cli("chain", episode)
        other = cli("chain", episode, "--planner", "lookahead")
        control = cli("chain", episode, "--controller", "persistence")
        require(
            all(
                x["paired"] == 1626
                and x["counts"] == chain["counts"]
                and x["execution_authorized"] is False
                for x in (chain, other, control)
            ),
            "traditional alignment coverage",
        )
        require(
            chain["comparison_gate_mae_mps"] == other["comparison_gate_mae_mps"]
            and chain["target_controller_mae_mps"] == control["target_controller_mae_mps"]
            and other["target_controller_mae_mps"] != chain["target_controller_mae_mps"]
            and control["comparison_gate_mae_mps"] != chain["comparison_gate_mae_mps"]
            and math.isclose(chain["comparison_gate_mae_mps"], 0.04060120552750751),
            "unexpected cross effect",
        )
        cross = cli("variants", episode)
        reviewed = cli("run", "--config", ROOT / "missions/replay.json")
        require(reviewed["result"] == cross and reviewed["status"] == "completed"
                and reviewed["execution_authorized"] is False, "replay task and CLI disagree")
        rows = {(r["planner"], r["controller"]): r for r in cross["variants"]}
        require(len(rows) == 4 and cross["paired"] == chain["paired"] and cross["excluded"] == chain["excluded"],
                "different comparison windows")
        for planner, expected in (("first", chain), ("lookahead", other)):
            for controller, output in (("recorded", chain), ("persistence", control)):
                row = rows[planner, controller]
                require(row["target_controller_mae_mps"] == expected["target_controller_mae_mps"]
                        and row["comparison_gate_mae_mps"] == output["comparison_gate_mae_mps"],
                        "unexpected role interference")
        report["variants"] = cross
        tuning = cli("tune", episode)
        require(
            tuning["candidate"]["samples"] == 353
            and tuning["candidate"]["gain"] == 0.75
            and math.isclose(tuning["candidate"]["mae_m"], 0.2160987794717695)
            and not tuning["auto_apply"],
            "tuning drift",
        )
        report["chain"], report["tuning"], report["research"] = chain, tuning, cli("research")
        require(replay == cli("replay", episode), "research changed replay")
    require(all(file_hash(p) == h for p, h in tracked.items()), "raw inputs changed")
    report["inputs_sha256"] = digest(
        canonical({str(k.relative_to(base)): v for k, v in tracked.items()})
    )
    report["checked_files"] = len(tracked)
    report["seconds"] = round(time.monotonic() - start, 4)
    require(
        sys.flags.no_site
        and sys.dont_write_bytecode
        and all(
            k.split(".")[0] in sys.stdlib_module_names | {"autoracer", "__main__", "tests"}
            for k in sys.modules
        ),
        "external dependency",
    )
    print(json.dumps(report))


def isolated(folder, workspace, selection):
    result = subprocess.run(
        [
            sys.executable,
            "-I",
            "-B",
            "-S",
            "-c",
            "import sys;sys.path.insert(0,sys.argv[1]);from tests.verify import worker;worker()",
            str(folder),
            str(workspace.resolve()),
            selection,
        ],
        cwd=folder,
        capture_output=True,
        text=True,
        check=False,
    )
    if result.returncode:
        raise RuntimeError("isolated check failed: " + result.stderr.splitlines()[-1])
    return json.loads(result.stdout)


def verify(workspace):
    tests = run_suite()
    # Use a private copy so the negative test never touches a sealed manifest.
    from autoracer.episode import audit, MANIFEST
    from autoracer.source import capture
    from autoracer.common import Invalid, parse
    with tempfile.TemporaryDirectory() as tmp:
        name = CASES[2][0]
        copy = Path(tmp) / name
        shutil.copytree(workspace / "data/episodes" / name, copy, copy_function=shutil.copyfile, symlinks=True)
        require(not any(p.is_symlink() for p in copy.rglob("*")), "linked test input")
        manifest = copy / MANIFEST
        metadata = parse(manifest.read_bytes())
        identity = capture(ROOT, copy / "manifests")
        metadata["product"] = dict(identity, head=None, status="no_commit", dirty_entry_count=None)
        manifest.write_bytes(canonical(metadata))
        check = audit(copy)
        require(check["dirty"] and check["product_source_sha256"] == identity["source_sha256"],
                "uncommitted source identity lost")
        (copy / identity["source_index"]).write_bytes(b"{}")
        try:
            audit(copy)
        except Invalid as error:
            require(str(error) == "source identity mismatch", "wrong identity rejection")
        else:
            raise AssertionError("modified source index accepted")
    from tests.delivery import CODE, PLATFORM

    files = [ROOT / name for name in CODE]
    source = {str(p.relative_to(ROOT)): file_hash(p) for p in files}
    with tempfile.TemporaryDirectory(prefix="autoracer-", dir="/tmp") as tmp:
        folder = Path(tmp)
        (folder / "autoracer").mkdir()
        (folder / "tests").mkdir()
        for rel in PLATFORM:
            if rel not in ("autoracer/turn.py", "autoracer/research.py", "autoracer/research_probes.py", "autoracer/tuning.py"):
                shutil.copyfile(ROOT / rel, folder / rel)
        before = isolated(folder, workspace, "straight")
        both = isolated(ROOT, workspace, "both")
        after = isolated(folder, workspace, "removed")
    expected = dict(both["replay"])
    expected["trajectories"] = dict(straight=expected["trajectories"]["straight"])
    require(before["replay"] == expected == after["replay"], "removal changed original results")
    require(
        before["inputs_sha256"] == both["inputs_sha256"] == after["inputs_sha256"],
        "baseline inputs changed",
    )
    require(set(both["modules"]) - set(before["modules"]) == {"autoracer.turn"}, "unexpected import")
    require(all(file_hash(ROOT / p) == h for p, h in source.items()), "source changed")
    print(
        json.dumps(
            dict(
                tests=tests,
                source_sha256=digest(canonical(source)),
                full=both,
                isolated_s=[before["replay_s"], after["replay_s"]],
                removal="identical",
                dependencies="stdlib",
            ),
            indent=2,
            sort_keys=True,
        )
    )


if __name__ == "__main__":
    verify(Path(sys.argv[1]) if len(sys.argv) > 1 else ROOT)
