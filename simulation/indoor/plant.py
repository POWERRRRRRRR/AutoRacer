"""Isolated B1-4090 RC simulator. No physical vehicle, ROS, or actuators."""

import runpy
import fcntl
import hashlib
import os
import pwd
import re
import stat
import subprocess as sp
import tempfile
from pathlib import Path

R = Path(__file__).resolve().parent


def need(ok, why):
    if not ok:
        raise SystemExit(why)


def check():
    need(
        os.uname().nodename == "b1-4090"
        and os.getuid() == 1019
        and pwd.getpwuid(os.getuid()).pw_name == "zjs",
        "Unexpected machine or user",
    )
    need(
        R.parent == Path("/srv/zjs-dev/runtime")
        and re.fullmatch(r"autoracer-rc\.[a-zA-Z0-9_]{8}", R.name)
        and R.stat().st_uid == os.getuid()
        and stat.S_IMODE(R.stat().st_mode) == 0o700,
        "Expected isolated owner-only project",
    )


check()
os.umask(0o077)
historical = (R / "historical").exists()
if historical:
    need((R / "historical").read_bytes() == b"rc-field-4.3", "Bad simulation scope")
hold = (R / "standstill").exists()
if hold:
    need(historical and (R / "standstill").read_bytes() == b"position", "Bad servo trial")
runtime = Path("/srv/zjs-dev/runtime")
ipg = Path("/opt/ipg").resolve()
need(
    ipg == Path("/srv/zjs-dev/apps/ipg/releases/20261113T0848Z/runtime/opt/ipg"),
    "Unverified IPG installation",
)
cm = "/opt/ipg/carmaker/linux64-15.1"
support = runtime / "carmaker-recovery-20261113"
root = Path(tempfile.mkdtemp(prefix="trial-", dir=R))
print("TRIAL", root.name, flush=True)
project = root / "project"
data = project / "Data"
for d in ("Config", "Vehicle", "Tire", "TestRun", "Road", "Brake", "Maneuver"):
    (data / d).mkdir(parents=True, exist_ok=True)
for d in ("SimOutput", "tempfiles", "src", "Movie"):
    (project / d).mkdir(exist_ok=True)
for d in ("home", "tmp"):
    (root / d).mkdir()
config = data / "Config"
assets = R


def asset(name, h):
    f = assets / name
    need(
        f.is_file() and not f.is_symlink() and hashlib.sha256(f.read_bytes()).hexdigest() == h,
        "Missing or mismatched " + name,
    )
    return f.read_text()


car = asset("Vehicle", "0da63ef6beebb0c008e04d6a0711fc540e19702e4588ddef818b1c7afbc915e9")
tire = asset("Tire", "2dd72d6765bee4e99b3703291bebd49ed19e0a123751c0821e9f7d0064348327")
name = "AutoracerRC_GhostRabbit"
car = re.sub(r"(?m)^Sensor\..*(?:\n[ \t]+.*)*", "", car)
car = car.replace(
    "Movie.Skin.FName = 3D/Vehicles/AutoracerRC_GhostRabbit_Proxy.obj", "Movie.Skin.FName ="
)
(data / "Vehicle" / name).write_text(car + "\nSensor.N = 0\nSensor.Param.N = 0\n")
(data / "Tire" / name).write_text(
    tire.replace("../../../Data/Tire/Examples/", cm + "/Data/Tire/Examples/")
)
(config / "SimParameters").write_text(
    "#INFOFILE1.1 (UTF-8) - Do not remove this line!\nFileIdent = CarMaker-SimParameters 3\n"
)
(config / "OutputQuantities").write_text("""#INFOFILE1.1 - Do not remove this line!
FileIdent = CarMaker-OutputQuantities 1
DStore.Format = erg
DStore.dt.fast = 0.001
DStore.dt.normal = 0.01
DStore.dt.slow = 0.1
DStore.Quantities.fast:
DStore.Quantities.normal:
    Car.Fr1.tx
    Car.Fr1.ty
    Car.Fr1.rz
    Car.v
    Car.vx
    Car.YawRate
    Car.Distance
    Driver.Gas
    Driver.Brake
    Driver.Steer.Ang
    Car.SteerAngleFL
    Car.SteerAngleFR
DStore.Quantities.slow:
""")
native = runpy.run_path(str(R / "native.py"))
tr = native["test_run"](name, "RC low speed identification on a level floor", 1560 if historical else 150)
(data / "TestRun" / "RC").write_text(tr)
prepare = native["prepare"]
cmd, env = prepare(
    root,
    defines=(["-DHISTORICAL_RC_TRIAL"] if historical else [])
    + (["-DRC_STANDSTILL_SERVO_TEST"] if hold else []),
    extra=["rc_vehicle_kinematics.cpp"],
)
src = project / "src"
lock = (runtime / "autoracer-20261216/experiment.lock").open("rb")
fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
cmd += [
    "--chdir",
    str(project),
    "--",
    str(src / "CarMaker.linux64"),
    "-v",
    "-screen",
    "-taccel",
    "50",
    "-tstop",
    "1540" if historical else "130",
    "RC",
]
with (
    (root / "cm.log").open("w") as log,
    sp.Popen(
        ["/usr/bin/timeout", "--kill-after=3s", "1750s" if historical else "160s", *cmd],
        env=env,
        stdout=sp.PIPE,
        stderr=sp.STDOUT,
        text=True,
        errors="replace",
    ) as proc,
):
    end = False
    errors = False
    for row in proc.stdout:
        log.write(row)
        if row.startswith("STATE "):
            print(row.rstrip(), flush=True)
        if row.startswith(("ERROR", "SIM_ABORT")):
            errors = True
        if row.startswith("SIM_END"):
            end = True
    need(proc.wait() == 0 and end and not errors, "CarMaker failed")
print("DONE", flush=True)
