"""Stage a private diagnostic overlay on B1. The product package is always built locally."""
from pathlib import Path
import hashlib
import io
import os
import shutil
import subprocess
import sys
import tempfile
import zipfile


# Runtime-only inputs from the last measured installation. Do not import its product sources.
DONOR = "8cbee6388d5ad199b6108d23141f3b483acfee194766a5905fc34c97c7d183d9"


def inventory(manifest):
    return {name: sha for sha, name in (line.split("  ", 1) for line in manifest.decode().splitlines())}


def unpack(payload, folder, identity):
    with zipfile.ZipFile(io.BytesIO(payload)) as z:
        ledger = z.read("source.sha256")
        if hashlib.sha256(ledger).hexdigest() != identity:
            raise ValueError("wrong deployment identity")
        expected = inventory(ledger)
        expected["source.sha256"] = identity
        if sorted(z.namelist()) != sorted(expected):
            raise ValueError("unexpected deployment file")
        for name, sha in expected.items():
            dest = folder / name
            if not dest.is_relative_to(folder) or dest.resolve() != dest or ".." in dest.parts:
                raise ValueError("unexpected path")
            data = z.read(name)
            if hashlib.sha256(data).hexdigest() != sha:
                raise ValueError("deployment file changed")
            dest.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
            with dest.open("xb") as f:
                f.write(data)
            dest.chmod(0o700 if (z.getinfo(name).external_attr >> 16) & 0o111 else 0o600)
    return inventory(ledger)


def install(base, dest, identity, verify, lock, runtime):
    """Called only by the pinned simulation operator, never by a remote HTTP request."""
    if os.uname().nodename != "b1-4090" or os.getuid() != 1019 or base.resolve() != base:
        raise ValueError("wrong simulation host")
    os.umask(0o077)
    donor = base / ("release-" + DONOR[:16])
    with (base / "managed/mutex").open("a") as mutex, (base / "managed/worker").open("a") as worker, \
            (base / "experiment.lock").open("a") as experiment:
        if not all(lock(f) for f in (mutex, worker, experiment)):
            raise ValueError("simulation busy")
        if dest.exists() or dest.is_symlink():
            if not verify(dest, identity, runtime=True):
                raise ValueError("existing deployment differs")
            return "verified"
        if not verify(donor, DONOR, runtime=True):
            raise ValueError("unverified external installation")
        old = inventory((donor / "source.sha256").read_bytes())
        with tempfile.TemporaryDirectory(prefix=".stage-", dir=base) as tmp:
            temp = Path(tmp)
            new = unpack(sys.stdin.buffer.read(32 * 1024 * 1024), temp, identity)
            changes = {p for p in old.keys() | new.keys() if old.get(p) != new.get(p)}
            if changes - {"product/scripts/ros_env.sh",
                          "product/src/platform/hooke2/autoracer_hooke2_bringup/launch/race.launch.py",
                          "product/src/core/autoracer_safety/autoracer_safety/race_runtime_manager.py"}:
                raise ValueError("rebuild or requalify binary dependencies first")
            for name in runtime:
                origin, target = donor / name, temp / name
                if origin.resolve() != origin:
                    raise ValueError("unexpected external installation")
                if name == "project/Data":
                    # Never overwrite the installed scripts from the new source archive.
                    def skip(folder, names):
                        return [f for f in names if str((Path(folder) / f).relative_to(donor)) in old]
                    shutil.copytree(origin, target, symlinks=True, dirs_exist_ok=True, ignore=skip)
                else:
                    if target.exists():
                        raise ValueError("ambiguous runtime source")
                    subprocess.run(["cp", "-a", "--reflink=auto", "--", origin, target], check=True)
            if not verify(temp, identity, runtime=True) or dest.exists():
                raise ValueError("deployment verification failed")
            temp.rename(dest)
    return "staged"


def stage(expected):
    import shlex
    from autoracer import plan5
    from autoracer.common import require
    from autoracer.simulation import SOCKET
    from scripts.pack_plan5 import pack
    require(expected == plan5.BUNDLE and SOCKET.is_socket(), "需要与本机一致的部署摘要及专用仿真连接")
    with tempfile.TemporaryDirectory() as tmp:
        folder = Path(tmp) / "overlay"
        require(pack(folder) == expected, "部署输入已变更")
        data = io.BytesIO()
        with zipfile.ZipFile(data, "w", zipfile.ZIP_DEFLATED) as z:
            for path in sorted(folder.rglob("*")):
                if path.is_file():
                    z.write(path, str(path.relative_to(folder)))
    code = (Path(plan5.__file__).read_text() + "\n" + Path(__file__).read_text()
            + "\nprint(install(BASE, RELEASE, BUNDLE, verified, lock, RUNTIME))\n")
    try:
        result = subprocess.run(["ssh", "-F", "/dev/null", "-S", str(SOCKET), "-o", "ProxyCommand=false",
                                 "-o", "BatchMode=yes", "b1", "python3 -B -S -c " + shlex.quote(code)],
                                input=data.getvalue(), timeout=300, capture_output=True)
    except subprocess.TimeoutExpired:
        raise ValueError("deployment timeout") from None
    require(result.returncode == 0 and result.stdout.strip() in (b"verified", b"staged"),
            "部署未确认，请核查连接、任务占用、运行依赖与来源摘要")
    return dict(launcher=expected, status=result.stdout.decode().strip(), execution_authorized=False)
