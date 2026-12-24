"""B1 single-use, isolated CarMaker runner. Only the pinned road is read from the reference release."""

import fcntl
import hashlib
import gzip
import sys
import os
from pathlib import Path
import re
import runpy
import subprocess
import tempfile

base = Path(__file__).resolve().parent
runtime = Path("/srv/zjs-dev/runtime")
if (
    base.parent != runtime
    or not re.fullmatch(r"autoracer-pix\.[a-z0-9_]{8}", base.name)
    or os.getuid() != 1019
    or os.uname().nodename != "b1-4090"
    or base.stat().st_uid != os.getuid()
    or base.stat().st_mode & 0o077
):
    raise SystemExit("Unexpected trial directory or host")
os.umask(0o077)
native = runpy.run_path(str(base / "native.py"))
spec = runpy.run_path(str(base / "pix_vehicle.py"))
root = Path(tempfile.mkdtemp(dir=base, prefix="trial-"))
print("TRIAL", root.name, flush=True)
project = root / "project"
data = project / "Data"
for folder in ("home", "tmp", "project/src", "project/SimOutput", "project/tempfiles", "project/Movie"):
    (root / folder).mkdir(parents=True)
for folder in ("Config", "Vehicle", "Tire", "TestRun", "Road", "Brake", "Maneuver"):
    (data / folder).mkdir(parents=True)
name = spec["VEHICLE"]
for f in ("Vehicle", "Tire"):
    (data / f / name).write_bytes((base / f).read_bytes())
(data / "Config/SimParameters").write_text(
    "#INFOFILE1.1 (UTF-8) - Do not remove this line!\nFileIdent = CarMaker-SimParameters 3\n"
)
(data / "Config/OutputQuantities").write_text("""#INFOFILE1.1 - Do not remove this line!
FileIdent = CarMaker-OutputQuantities 1
DStore.Format = erg
DStore.dt.fast = 0.001
DStore.dt.normal = 0.01
DStore.dt.slow = 0.1
DStore.Quantities.fast:
DStore.Quantities.normal:
    Car.v
    Car.YawRate
DStore.Quantities.slow:
""")
live = b"#define PIX_SENSOR_LOOP 1\n" in (base / "spec.h").read_bytes()
if live and ((base / "observations").exists() or not (base / "joint.gz").is_file()):
    raise SystemExit("sensor simulation needs joint road and no replay")
args = {}
limit = 18
bench = b"constexpr bool bench_only=true;\n" in (base / "spec.h").read_bytes()
if bench == (base / "reference.csv").is_file() or (base / "reference").exists():
    raise SystemExit("Expected TM99 CSV only for a road trial")
if not bench:
    road = spec["ROAD"]
    raw = (runtime / "autoracer-20261216/release-b450b1ad5fd98106/project/Data/Road" / road).read_bytes()
    if hashlib.sha256(raw).hexdigest() != spec["ROAD_HASH"]:
        raise SystemExit("TM99 road mismatch")
    if (base / "joint.gz").exists():
        if b"TireCPMod.Kind" in (base / "Tire").read_bytes():
            raise SystemExit("Joint surface requires native contact")
        raw = gzip.decompress((base / "joint.gz").read_bytes())
        if (not raw.startswith(b"#INFOFILE1.1") or raw.count(b"Route.0.ID = 85374\n") != 1
                or b"CrossSectionSurface.OuterLeftLinear.Points:" not in raw
                or any(v in raw for v in (b".Bump.", b"GeoObject", b"TerrainFName"))):
            raise SystemExit("Bad joint road")
        road = "TM99_joint.rd5"
    if b"TireCPMod.Kind = PIXSection 1" in (base / "Tire").read_bytes():
        lines = raw.decode().splitlines()
        start = lines.index("Link.0.Seg.0.Curve.Points:") + 1
        elev = lines.index("Link.0.ElevationProfile.Height.Points:") + 1
        with (project / "sections").open("w") as out:
            for i in range(42663):
                row, height = lines[start + i].split(), lines[elev + i].split()
                if abs(float(row[-1]) - float(height[2])) > 1e-6:
                    raise ValueError("road height mismatch")
                print(row[2], row[3], height[4], file=out)
    (data / "Road" / road).write_bytes(raw)
    print("ROAD", road, hashlib.sha256((data / "Road" / road).read_bytes()).hexdigest(), file=sys.stderr)
    (project / "reference.csv").write_bytes((base / "reference.csv").read_bytes())
    if (base / "observations").is_file():
        (project / "observations").write_bytes((base / "observations").read_bytes())
    args = dict(road=road, route=85374, start=0)
    # At 10 km/h even the ideal 10.64 km run lasts over an hour.
    limit = 6000 if live else 2300
(data / "TestRun/PIX").write_text(native["test_run"](name, "Hooke vehicle diagnostic", limit, **args))
cmd, env = native["prepare"](root, overrides=["-DUser_Register=IPG_User_Register"])
lock = (runtime / "autoracer-20261216/experiment.lock").open("rb")
fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
cmd += [
    "--chdir",
    str(project),
    "--",
    str(project / "src/CarMaker.linux64"),
    "-v",
    "-screen",
    "-taccel",
    "100",
    "-tstop",
    str(limit - 1),
    "PIX",
]
with (
    (root / "cm.log").open("w") as log,
    subprocess.Popen(
        ["/usr/bin/timeout", "--kill-after=3s", "14400s" if live else "320s", *cmd],
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        errors="replace",
    ) as proc,
):
    end = errors = False
    footprint = {}
    last = 0.0
    if live:
        print("READY", flush=True)
    else:
        print("TRACE.gz", flush=True)
        trace = gzip.GzipFile(fileobj=sys.stdout.buffer, mode="wb", compresslevel=1, mtime=0)
    for line in proc.stdout:
        if line.startswith("S "):
            last = float(line.split(" ", 2)[1])
            if live:
                print(line,end="",flush=True)
            else:
                trace.write(line.encode())
        elif live and line.startswith("FRAME "):
            print(line,end="",flush=True)
        else:
            log.write(line)
            if line.startswith(("ERROR", "SIM_ABORT")):
                print(line, end="", file=sys.stderr)
                errors = True
            if line.startswith("FOOTPRINT "):
                _, wheel, count, dz, slope = line.split()
                footprint[int(wheel)] = int(count)
                print(line, end="", file=sys.stderr)
            if line.startswith(("HEIGHT ", "CONTACT ", "OBS ", "RESP ", "EST ")):
                print(line, end="", file=sys.stderr)
            if line.startswith("SIM_END"):
                end = True
    if not live:
        trace.close()
    if b"TireCPMod.Kind" in (base / "Tire").read_bytes():
        errors |= set(footprint) != set(range(4)) or min(footprint.values()) < last * 1000 - 1
    if proc.wait() or not end or errors:
        raise SystemExit("CarMaker failed, see trial cm.log")
print("DONE")
