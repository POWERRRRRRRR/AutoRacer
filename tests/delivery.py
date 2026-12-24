"""Build and exercise a private, deterministic source snapshot. Never deploy."""

import argparse
from io import BytesIO
import json
import os
import shutil
from pathlib import Path
import subprocess
import sys
import tempfile
from zipfile import ZipFile, ZipInfo

from autoracer import plan5
from autoracer.source import implementation_files
from autoracer.common import canonical, digest, local, require

ROOT = Path(__file__).resolve().parents[1]
MODULES = (
    "__init__ __main__ assets bag campaign common compose console console_tools terminal episode experiments field integration jobs lifecycle mission operations rc rc_runtime "
    "pipeline plan5 queue replay research research_probes routes simulation source studio tm99 trajectory tuning turn vehicles"
).split()
TESTS = "__init__ delivery test_analysis test_console test_console_tools test_delivery test_field test_handoff test_headless test_jobs test_lifecycle test_mission test_operations test_platform test_preview test_repository test_research test_tm99 rc_fixture ros_isolation verify verify_chain verify_console verify_localization verify_ros".split()
PLATFORM = sorted(
    ["autoracer/" + s + ".py" for s in MODULES]
    + ["tests/" + s + ".py" for s in TESTS]
    + ["autoracer/" + s for s in ("preview.json", "studio.html", "studio.js", "studio.css")]
)


CODE = sorted(PLATFORM + implementation_files())
FILES = sorted(CODE + ["README.md", "ARCHITECTURE.md", "ROADMAP.md", "AGENTS.md", ".gitignore"])


def check_profile(files):
    present = set(files)
    required = {
        "AutoRacer",
        "autoracer/plan5.py",
        "autoracer/common.py",
        "autoracer/simulation.py",
        "autoracer/mission.py",
        "src/core/autoracer_bringup/launch/race.launch.py",
        "src/core/autoracer_planning/autoracer_planning/local_trajectory_planner.py",
        "src/core/autoracer_planning/autoracer_planning/fixed_course_publisher.py",
        "src/core/autoracer_safety/autoracer_safety/race_runtime_manager.py",
        "src/core/autoracer_safety/autoracer_safety/race_contract.py",
        "src/core/autoracer_safety/launch/race_safety.launch.py",
        "src/platform/rc/autoracer_rc_bringup/launch/race.launch.py",
        "src/platform/hooke2/autoracer_hooke2_bringup/launch/race.launch.py",
        "src/core/autoracer_localization/autoracer_localization/initialization.py",
        "src/core/autoracer_planning/autoracer_planning/course_geometry.py",
        "src/core/autoracer_planning/autoracer_planning/speed_constraints.py",
        "src/core/autoracer_planning/autoracer_planning/fixed_course.py",
        "src/core/autoracer_control/launch/race_control.launch.py",
        "src/core/autoracer_localization/launch/localization.launch.py",
    }
    require(required <= present, "incomplete standard driving modules")
    experimental = set(plan5.PIX_FILES) | {
        "src/core/autoracer_control/test/test_tracking.cpp",
        "src/core/autoracer_localization/test/test_online.py",
        "src/core/autoracer_planning/test/test_racing.py",
    }
    require(experimental <= present if plan5.PIX_EXPERIMENT else not experimental & present,
            "inconsistent PIX experiment sources")


def snapshot():
    check_profile(FILES)
    data = BytesIO()
    with ZipFile(data, "w") as z:
        for name in FILES:
            item = ZipInfo(name, date_time=(1980, 1, 1, 0, 0, 0))
            item.create_system = 3
            item.external_attr = (0o100755 if local(ROOT, name).stat().st_mode & 0o100 else 0o100644) << 16
            z.writestr(item, local(ROOT, name).read_bytes())
    return data.getvalue()


def restore(data, expected, target):
    require(digest(data) == expected, "archive hash changed")
    require(not target.exists(), "restore requires a fresh directory")
    with ZipFile(BytesIO(data)) as z:
        require(z.namelist() == FILES, "unexpected archive contents")
        target.mkdir(mode=0o700)
        for name in FILES:
            dest = target / name
            dest.parent.mkdir(parents=True, exist_ok=True)
            with dest.open("xb") as f:
                f.write(z.read(name))
            dest.chmod((z.getinfo(name).external_attr >> 16) & 0o755)


def blockers(candidate, verified, prior, approval):
    result = []
    if not candidate or candidate != verified:
        result.append("untested_or_changed_candidate")
    if not prior:
        result.append("previous_approved_version_missing")
    if not approval or candidate != approval:
        result.append("approval_missing_or_different")
    return result


def build(workspace, output):
    data = snapshot()
    sha = digest(data)
    require(data == snapshot(), "nonreproducible input")
    # Keep the restored tree, copied episodes and scratch databases together
    # on the output volume. The system partition may be much smaller.
    output.mkdir(mode=0o700, parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix=".autoracer-check-", dir=output.resolve()) as tmp:
        path = Path(tmp) / "candidate"
        restore(data, sha, path)
        # Only declared data can cross into the fresh tree. It gets no sibling checkout.
        from tests.verify import CASES

        for name, *_ in CASES:
            src = workspace / "data/episodes" / name
            require(src.is_dir() and not src.is_symlink(), "missing episode")
            require(not any(p.is_symlink() for p in src.rglob("*")), "external episode link")
            shutil.copytree(src, path / "data/episodes" / name)
        for mid in (path / "courses").iterdir():
            src = workspace / "maps" / mid.name
            require(src.is_dir() and not src.is_symlink(), "missing local map")
            require(not any(p.is_symlink() for p in src.rglob("*")), "external map link")
            shutil.copytree(src, path / "maps" / mid.name)
        result = subprocess.run(
            [
                sys.executable,
                "-I",
                "-B",
                "-S",
                "-c",
                "import runpy,sys;sys.path.insert(0,'.');runpy.run_module('tests.verify',run_name='__main__')",
                str(path),
            ],
            cwd=path,
            env=dict(os.environ, TMPDIR=tmp),
            stdout=subprocess.PIPE,
            check=True,
        )
        evidence = json.loads(result.stdout)
        require(
            evidence["source_sha256"]
            == digest(canonical({name: digest(local(ROOT, name).read_bytes()) for name in CODE})),
            "tested source changed",
        )
        require(data == snapshot(), "inputs changed during verification")
    artifact = output / ("AutoRacer-source-" + sha[:16] + ".zip")
    if not artifact.exists():
        with open(artifact, "xb", opener=lambda path, flags: os.open(path, flags, 0o600)) as f:
            f.write(data)
    require(not artifact.is_symlink() and artifact.read_bytes() == data, "output collision")
    return dict(
        path=str(artifact),
        sha256=sha,
        files=len(FILES),
        tests=evidence["tests"],
        source_sha256=evidence["source_sha256"],
        inputs_sha256=evidence["full"]["inputs_sha256"],
        release_blockers=blockers(sha, sha, None, None),
        release_authorized=False,
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("workspace", type=Path, nargs="?", default=ROOT)
    parser.add_argument("--output", type=Path, default=ROOT / "dist")
    args = parser.parse_args()
    print(json.dumps(build(args.workspace, args.output), indent=2))
