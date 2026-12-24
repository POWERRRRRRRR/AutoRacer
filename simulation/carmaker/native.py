"""Build a temporary CarMaker 15.1 application inside the B1 sandbox."""

import atexit
import stat
import subprocess as sp
from pathlib import Path


def prepare(root, *, defines=(), overrides=(), extra=()):
    R = root.parent
    runtime = R.parent
    ipg = Path("/opt/ipg").resolve()
    if ipg != Path("/srv/zjs-dev/apps/ipg/releases/20261113T0848Z/runtime/opt/ipg"):
        raise SystemExit("Unverified IPG installation")
    cm = "/opt/ipg/carmaker/linux64-15.1"
    support = runtime / "carmaker-recovery-20261113"

    def need(ok, why):
        if not ok:
            raise SystemExit(why)

    cmd = [
        "/usr/bin/bwrap",
        "--die-with-parent",
        "--unshare-pid",
        "--unshare-ipc",
        "--ro-bind",
        "/",
        "/",
        "--dev",
        "/dev",
        "--proc",
        "/proc",
        "--tmpfs",
        "/tmp",
        "--tmpfs",
        "/home",
        "--tmpfs",
        "/mnt",
        "--tmpfs",
        "/opt",
        "--ro-bind",
        str(ipg),
        "/opt/ipg",
        "--bind",
        str(root),
        str(root),
        "--bind",
        str(support / "var-tmp"),
        "/var/tmp",
    ]
    for n in ("Licenses.dat", "IPGLock.cfg"):
        f = support / "private/ipg/etc" / n
        need(
            not f.is_symlink() and f.stat().st_uid == 1019 and stat.S_IMODE(f.stat().st_mode) == 0o600,
            "License file permissions",
        )
        cmd += ["--ro-bind", str(f), "/opt/ipg/etc/" + n]
    env = {
        "HOME": str(root / "home"),
        "IPGHOME": "/opt/ipg",
        "USER": "zjs",
        "PATH": "/usr/bin:/bin",
        "LANG": "C.UTF-8",
        "LD_LIBRARY_PATH": "/opt/ipg/migration/bridge-libs",
    }
    src = root / "project/src"
    base = Path(cm) / "Templates/Car/src"

    @atexit.register
    def remove_build():
        for file in ("User.o", "CarMaker.linux64"):
            (src / file).unlink(missing_ok=True)

    sources = ["CM_Main", "CM_Vehicle", "IO", "app_tmp", "User"]
    flags = [
        "/usr/bin/g++",
        "-std=c++17",
        "-m64",
        "-fPIC",
        "-O2",
        "-DNDEBUG",
        *defines,
        "-DLINUX",
        "-DLINUX64",
        "-D_GNU_SOURCE",
        "-D_FILE_OFFSET_BITS=64",
        "-DCM_NUMVER=150100",
        "-DMYMODELS",
        "-I" + cm + "/include",
        "-I" + str(base),
    ]

    def build(args):
        b = sp.run(
            cmd + ["--chdir", str(src), "--"] + args,
            cwd=src,
            env=env,
            stdout=sp.PIPE,
            stderr=sp.STDOUT,
            timeout=30,
            check=False,
        )
        if b.returncode:
            (root / "build.log").write_bytes(b.stdout)
            raise SystemExit("Native CarMaker build failed")

    build(
        flags
        + [
            *overrides,
            "-DUser_VehicleControl_Calc=IPG_VehicleControl_Calc",
            "-c",
            str(base / "User.cpp"),
        ]
    )
    build(
        flags
        + [str(base / (obj + ".cpp")) for obj in sources[:-1]]
        + [
            "-I" + str(R),
            str(R / "driver.cpp"),
            *(str(R / n) for n in extra),
            "User.o",
            "-o",
            "CarMaker.linux64",
            "-L" + cm + "/lib",
            "-Wl,--start-group",
            "-lcar",
            "-lcarmaker",
            "-lipgdriver",
            "-lipgroad",
            "-lipgtire",
            "-luriparser",
            "-l:libusb-1.0.so.0",
            "-lz",
            "-Wl,--end-group",
            "-ldl",
            "-lpthread",
            "-lm",
            "-lrt",
            "-rdynamic",
        ]
    )

    return cmd, env


def test_run(
    name,
    description,
    limit,
    road="Examples/Synthetic/TestTrack/DrivingDynamicsArea_mu1.rd5",
    route=12,
    start=7499,
):
    return f"""#INFOFILE1.1 (UTF-8) - Do not remove this line!
FileIdent = CarMaker-TestRun 15
FileCreator = AutoRacer
FileClass.Update = 15.0
FileClass.Edition = pro
Description:
    {description}
Vehicle = {name}
Trailer =
Tire.0 =
Tire.1 =
Tire.2 =
Tire.3 =
Road.FName = {road}
Vehicle.DriverTemplate.FName = Car_Normal
Vehicle.Routing.Type = Route
Vehicle.Routing.ObjId = {route}
Vehicle.StartPos.Type = Route
Vehicle.StartPos.ObjId = {route}
Vehicle.StartPos = {start} 0
Vehicle.StartPos.Orientation.Type = Relative
Vehicle.StartPos.Orientation = 0
DrivMan.nMan = 1
DrivMan.Man.Start.Velocity = 0
DrivMan.Man.Start.GearNo = 0
DrivMan.Man.Start.SteerAng = 0
DrivMan.Man.Start.LaneOffset = 0
DrivMan.Man.Start.OperatorActive = 1
DrivMan.Man.Start.OperatorState = drive
DrivMan.VhclOperator.Kind = IPGOperator 1
DrivMan.Man.0.nLongSteps = 1
DrivMan.Man.0.nLatSteps = 1
DrivMan.Man.0.CombinedSteps = 1
DrivMan.Man.0.MaxExec = 1
DrivMan.Man.0.ConsiderDomain = own
DrivMan.Man.0.Transition.Interrupt = end
DrivMan.Man.0.Transition.EndCond = end
DrivMan.Man.0.Transition.SimultanStart = end
DrivMan.Man.0.LongStep.0.TimeLimit = {limit}
DrivMan.Man.0.LongStep.0.Dyn = Manual
DrivMan.Man.0.LongStep.0.Clutch = 1 0 0.2 abs
DrivMan.Man.0.LongStep.0.Gas = 0 0 0.2 abs
DrivMan.Man.0.LongStep.0.Brake = 0 0 0.2 abs
DrivMan.Man.0.LatStep.0.TimeLimit = {limit}
DrivMan.Man.0.LatStep.0.Dyn = Step 0 0 1 abs 1
DrivMan.Man.0.LatStep.0.SteerMode = Angle
DrivMan.SpeedUnit = kmh
Traffic.N = 0
Env.Kind = Generic
Env.Temp.Offset_sRoad.On = 0
Env.Temp.Offset_Time.On = 0
Env.Temp.Offset_Elev = 0
RandomSeed = 12345
"""
