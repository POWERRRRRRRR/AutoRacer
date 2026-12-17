"""M4.1. Remove the optional web files in a private copy and exercise the real CLI."""

from contextlib import contextmanager
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest

from autoracer import source
from autoracer.common import parse, require


@contextmanager
def product_copy():
    with tempfile.TemporaryDirectory(prefix="autoracer-headless-") as tmp:
        root = Path(tmp)
        for name in source.index(source.ROOT):
            target = root / name
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy(source.ROOT / name, target)
        yield root


def remove_studio(root):
    for ext in ("py", "html", "js", "css"):
        (root / "autoracer" / ("studio." + ext)).unlink()


def command(root, *args):
    return subprocess.check_output(
        ["./AutoRacer", *args], cwd=root, stdin=subprocess.DEVNULL, timeout=90,
        env={"PATH": "/usr/bin:/bin", "HOME": str(root), "LANG": "C.UTF-8"},
    )


def rejected(root, *args):
    result = subprocess.run(["./AutoRacer", *args], cwd=root, stdin=subprocess.DEVNULL,
                            capture_output=True, timeout=60,
                            env={"PATH": "/usr/bin:/bin", "HOME": str(root), "LANG": "C.UTF-8"})
    require(result.returncode == 2 and not result.stdout, f"expected clean rejection: {args}")
    return result.stderr


class Headless(unittest.TestCase):
    def test_vehicle_profile_options_and_offline_speed_boundary(self):
        plan_help = command(source.ROOT, "plan", "--help")
        run_help = command(source.ROOT, "run", "--help")
        self.assertIn(b"--profile", plan_help)
        self.assertIn(b"--profile", run_help)
        self.assertIn(b"--speed-limit-mps", plan_help)
        self.assertNotIn(b"--speed-limit-mps", run_help)
        profile = ("--profile", "wangu_asphalt_20260907")
        numeric = ("--speed-limit-mps", "0.5")
        for operation in (("plan",), ("run", "--dry-run")):
            rejected(source.ROOT, *operation, "rc-indoor-v2", *profile)
            rejected(source.ROOT, *operation, "--config", "missions/rc-indoor-v2.json", *profile)
            rejected(source.ROOT, *operation, "rc-indoor-v2", *numeric)
            rejected(source.ROOT, *operation, "--config", "missions/rc-indoor-v2.json", *numeric)
            rejected(source.ROOT, *operation, "rc_indoor01_run02_lio_loop_v2", "--vehicle", "rc",
                     "--localization", "ndt_only", *profile, *numeric)
        error = parse(rejected(source.ROOT, "run", "rc_indoor01_run02_lio_loop_v2", "--vehicle", "rc",
                               "--localization", "ndt_only", *numeric))
        self.assertIn("仅供离线研究", error["error"])

    def test_removal_preserves_execution_identity_and_offline_experiments(self):
        with product_copy() as root:
            full = source.index(root)
            execution = source.execution_index(root)
            reference = parse(command(root, "research"))
            remove_studio(root)
            self.assertNotEqual(full, source.index(root))
            self.assertEqual(set(source.index(root)) - set(execution), source.RESEARCH_FILES)
            self.assertEqual(execution, source.execution_index(root))
            self.assertIn(b"research", command(root, "jobs", "submit", "--help"))
            self.assertEqual(parse(command(root, "research")), reference)
            direct = subprocess.check_output([
                sys.executable, "-I", "-B", "-S", "-c",
                "import json,sys,pathlib; sys.path.insert(0,'.'); "
                "from autoracer.experiments import run_action; "
                "print(json.dumps(run_action(pathlib.Path.cwd(),'research',None)))",
            ], cwd=root, timeout=30)
            self.assertEqual(parse(direct), reference)
            for name in source.RESEARCH_FILES:
                (root / name).unlink()
            self.assertEqual(execution, source.index(root))
            self.assertEqual(execution, source.execution_index(root))
            self.assertFalse(parse(command(root, "system"))["execution_authorized"])
            optional = root / "autoracer/research_alternative.py"
            optional.write_text("raise RuntimeError('must not import unsolicited adapters')")
            self.assertIn("autoracer/research_alternative.py", source.index(root))
            self.assertEqual(execution, source.execution_index(root))
            optional.unlink()
            with (root / "autoracer/experiments.py").open("a") as stream:
                stream.write("\n# changed dispatch\n")
            self.assertNotEqual(execution, source.execution_index(root))

    def test_only_declared_examples_enter_product_sources(self):
        with product_copy() as root:
            (root / "missions/private.json").write_text("{}")
            entries = {p for p in source.index(root) if p.startswith("missions/")}
            self.assertEqual(entries, {"missions/rc-campus.json", "missions/tm99.json", "missions/replay.json",
                                       "missions/rc-indoor-v2.json", "missions/rc-indoor-v2-1.json"})


def verify_rc():
    """Run only inside the RC/full isolation checks, which include real maps and PyYAML."""
    mid = "rc_campus_long_route_v1"
    args = ("plan", mid, "--vehicle", "rc", "--localization", "ndt_gnss_fusion", "--avoidance", "off")
    with product_copy() as root:
        asset = source.ROOT / "maps" / mid
        require(not asset.is_symlink() and not any(p.is_symlink() for p in asset.rglob("*")),
                "external map link")
        shutil.copytree(asset, root / "maps" / mid)
        before = parse(command(root, *args))
        configured = ("--config", "missions/rc-campus.json")
        sim = parse(command(root, "plan", "--config", "missions/tm99.json"))
        remove_studio(root)
        after = parse(command(root, "plan", *configured))
        confirmed = parse(command(root, "run", *configured, "--dry-run", "--expect", before["plan_sha256"]))
        require(before == after and before["plan_sha256"] and before["execution_authorized"] is False,
                "web removal changed the RC plan")
        require(confirmed["status"] == "verified" and confirmed["plan_sha256"] == before["plan_sha256"],
                "RC consumer failed without Studio")
        denied = rejected(root, "run", *configured, "--expect", before["plan_sha256"])
        require(parse(denied) == {"error": "现场操作需要本机交互终端"},
                "non-interactive run must fail with a single JSON diagnostic")
        require(sim == parse(command(root, "plan", "--config", "missions/tm99.json")),
                "web removal changed the simulation plan")
        tasks = command(root, "tasks").decode().splitlines()
        require([row.split()[0] for row in tasks] == [Path(k).stem for k in source.MISSION_EXAMPLES],
                "incomplete task selector")
        for name in ("rc-indoor-v2", "rc-indoor-v2-1"):
            request = parse((root / "missions" / (name + ".json")).read_bytes())
            mid = request["map"]
            shutil.copytree(source.ROOT / "maps" / mid, root / "maps" / mid)
            base = (mid, "--vehicle", "rc", "--localization", "ndt_only", "--avoidance", "enabled")
            require(request.get("profile") == "wangu_asphalt_20260907" and "speed_limit_mps" not in request,
                    "indoor example must select a vehicle profile")
            args = (*base, "--profile", request["profile"])
            legacy = (*base, "--speed-limit-mps", "0.5")
            plan = parse(command(root, "plan", name))
            with tempfile.TemporaryDirectory() as folder:
                path = Path(folder) / "mine.json"
                explicit = parse(command(root, "plan", *args, "--save", str(path)))
                require(explicit == plan == parse(command(root, "plan", "--config", str(path)))
                        == parse(command(root, "plan", *legacy))
                        and parse(path.read_bytes()) == plan["request"], "plan changed after save/reload")
            require(plan["planned_peak_mps"] == plan["envelope"]["max_speed_mps"] == 0.5
                    and plan["trajectory_source"] == "rc_obstacle_avoidance"
                    and plan["published_policy"]["stops_after_one_lap"] is False
                    and {"rviz_initial_pose", "zedx_depth"} <= set(plan["dependencies"]),
                    "indoor task lost a required consumer")
            for selection in ((name,), args, legacy):
                result = parse(command(root, "run", *selection, "--dry-run", "--expect", plan["plan_sha256"]))
                require(result["status"] == "verified" and result["plan_sha256"] == plan["plan_sha256"]
                        and not result["execution_authorized"], "unsafe or inconsistent rehearsal")
        for bad in (("plan", "indoor"), ("plan", name, "--speed-limit-mps", "0.4"),
                    ("plan", *legacy[:-1], "0.501"), ("plan", *legacy[:-1], "0.3339"),
                    ("plan", *base, "--profile", "unregistered"),
                    ("run", *base, "--profile", "cap10", "--dry-run"),
                    ("plan", *args, "--speed-limit-mps", "0.5"),
                    ("run", "--config", "missions/rc-indoor-v2-1.json", "--profile", request["profile"], "--dry-run"),
                    ("run", name, "--dry-run", "--expect", before["plan_sha256"])):
            rejected(root, *bad)
        reviewed = ("run", name, "--dry-run", "--expect", plan["plan_sha256"])
        with (root / "scripts/stage_plan5.py").open("a") as stream:
            stream.write("\n# unrelated simulation deployment\n")
        require(parse(command(root, *reviewed))["plan_sha256"] == plan["plan_sha256"],
                "unrelated deployment tool invalidated the reviewed RC task")
        selected = root / "src/platform/rc/autoracer_rc_adapter/autoracer_rc_adapter/avoidance.py"
        with selected.open("a") as stream:
            stream.write("\n# changed selected algorithm\n")
        require(parse(command(root, "plan", name))["plan_sha256"] != plan["plan_sha256"],
                "selected algorithm missing from the reviewed RC task")
        rejected(root, *reviewed)
        selected.unlink()
        rejected(root, "plan", name)
    print("Both indoor plans identical across named tasks, profiles, offline limits, save/reload and rehearsal")
    print("RC plan identical without Studio")
