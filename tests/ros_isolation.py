"""Common guard and process cleanup for device-free ROS namespace tests."""

from contextlib import contextmanager
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]


def require_isolation():
    mounts = {
        line.split()[4]: line.split(" - ")[1].split()[0]
        for line in Path("/proc/self/mountinfo").read_text().splitlines()
    }
    if not (
        Path("/proc/1/comm").read_text().strip() == "bwrap"
        and os.statvfs(ROOT).f_flag & os.ST_RDONLY
        and all(mounts.get(path) == "tmpfs" for path in ("/dev", "/home", "/run", "/tmp"))
        and {
            line.split(":")[0].strip()
            for line in Path("/proc/net/dev").read_text().splitlines()[2:]
        }
        == {"lo"}
        and {p.name for p in Path("/dev").iterdir()}
        <= set("core fd full null ptmx pts random shm stderr stdin stdout tty urandom zero".split())
        and os.getenv("ROS_LOCALHOST_ONLY") == "1"
        and os.getenv("ROS_DOMAIN_ID") == "101"
    ):
        raise SystemExit("ROS probe requires an isolated namespace")


@contextmanager
def process_group(role, cmd):
    with tempfile.TemporaryFile() as log:
        process = subprocess.Popen(
            cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True
        )
        try:
            yield
            if process.poll() is not None:
                raise RuntimeError(f"{role} launch exited early")
        except BaseException:
            log.seek(0)
            print(log.read().decode(errors="replace")[-1800:], file=sys.stderr)
            raise
        finally:
            for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
                try:
                    os.killpg(process.pid, sig)
                except ProcessLookupError:
                    break
                try:
                    process.wait(timeout=4)
                except subprocess.TimeoutExpired:
                    continue
