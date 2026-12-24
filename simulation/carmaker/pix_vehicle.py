"""Simulation only. Public Hooke geometry and motor limits, provisional tire, brake and inertia."""

from dataclasses import dataclass

# Reference point is the middle of the wheelbase. Symmetric overhang is assumed.
LENGTH, WIDTH, HEIGHT = 2.510, 1.700, 0.646
BASE, TRACK, RADIUS = 1.90, 1.465, 0.323
ELECTRIC = (180.0, 3800.0, 126.0, 3000.0)  # peak Nm/W, continuous Nm/W, per wheel
VEHICLE = "AutoRacer_PIX_Hooke_Experimental"
ROAD = "TM99_Downhill_Full_0000_10666_ExistingDataCrossfoldDeleteRouteRegroupV3.rd5"
ROAD_HASH = "d77dec5979a35b430a5742e814952d4ec2f8aed84fd06d34ec37fc94c6f001d0"


@dataclass(frozen=True)
class Variant:
    mass: float = 450.0
    cg: float = 0.36
    grip: float = 1.0
    stiffness: float = 1.0
    steer_tau: float = 0.075
    brake_tau: float = 0.10
    brake_gain: float = 1.0
    rear_share: float = 0.30
    drive_tau: float = 0.08
    travel: float = 0.095
    spring_npm: int = 18000
    damper_push: int = 1200
    damper_pull: int = 1600
    tire_npm: int = 150000


VARIANTS = {
    "nominal": Variant(),
    "travel": Variant(travel=0.135),
    "symmetric": Variant(rear_share=0.5),
    "light": Variant(mass=420),
    "payload": Variant(mass=550),
    "high_cg": Variant(cg=0.48),
    "low_grip": Variant(grip=0.70),
    "soft": Variant(stiffness=0.75),
    "steer_lag": Variant(steer_tau=0.15),
    "brake_lag": Variant(brake_tau=0.20),
    "fade": Variant(brake_gain=0.75),
    "drive_lag": Variant(drive_tau=0.20),
    "front": Variant(rear_share=0.0),
    "combined": Variant(
        mass=550,
        cg=0.48,
        grip=0.70,
        stiffness=0.75,
        steer_tau=0.15,
        brake_tau=0.20,
        brake_gain=0.75,
        drive_tau=0.20,
    ),
}


def header(v):
    return f"""constexpr double wheelbase={BASE}, track={TRACK}, radius={RADIUS}, origin={LENGTH / 2};
constexpr double vehicle_mass={v.mass}, front_tau={v.steer_tau}, brake_tau={v.brake_tau};
constexpr double rear_share={v.rear_share}, drive_tau={v.drive_tau};
constexpr double peak_nm={ELECTRIC[0]}, peak_w={ELECTRIC[1]}, rated_nm={ELECTRIC[2]}, rated_w={ELECTRIC[3]};
"""


def tire(v):
    return f"""#INFOFILE1 - Do not remove this line!
FileIdent = CarMaker-Tire-MF52 2
FileCreator = AutoRacer
Description:
    Hooke geometry with generic MF52 example, uncalibrated
AdamsPropertyFile = /opt/ipg/carmaker/linux64-15.1/Data/Tire/Examples/TirePropertyFile/MF_205_60R15_V91.tir
Model.USE_MODE = 14
Dim.UNLOADED_RADIUS = {RADIUS}
Dim.WIDTH = 0.225
Dim.RIM_RADIUS = 0.1905
Dim.RIM_WIDTH = 0.17
Dim.ASPECT_RATIO = 0.59
Vertical.VERTICAL_STIFFNESS = {v.tire_npm}
Vertical.VERTICAL_DAMPING = 600
Vertical.FNOMIN = 1200
Range.Consider = 1
Range.FZMIN = 10
Range.FZMAX = 5500
Scale.LMUX = {v.grip}
Scale.LMUY = {v.grip}
Scale.LKY = {v.stiffness}
Side = left
FLoadMax = 5500
"""


def vehicle(v):
    # Fixed unsprung mass per corner, rectangular approximation for the sprung body.
    sprung = v.mass - 4 * (8 + 18)
    center = LENGTH / 2
    z = (v.cg * v.mass - (v.mass - sprung) * RADIUS) / sprung
    ix, iy, iz = (
        sprung * (x * x + y * y) / 12 for x, y in ((WIDTH, HEIGHT), (LENGTH, HEIGHT), (LENGTH, WIDTH))
    )
    txt = f"""#INFOFILE1.1 (UTF-8) - Do not remove this line!
FileIdent = CarMaker-Car 15
FileCreator = AutoRacer
FileClass.Edition = pro
RefPointInputSystem = 0 0 0
Description:
    PIX Hooke experimental BEV. Uncalibrated. Isolated simulation only.
Eng.Kind = Rigid
Eng.Joint.pos = 0 0 0
Eng.Orientation = 0 0 0
Hitch.System = Ball
Hitch.pos = 0 0 0.32
Virtual.PoA = {center} 0 {v.cg}
VehicleModel = Vhcl_2Axle
nAxle = 2
VehicleModel.Kind = RigidBody
VehicleModel.Mode = BodyA
Body.mass = {sprung}
Body.I = {ix} {iy} {iz} 0 0 0
Body.pos = {center} 0 {z}
Flex.JointFr1Fr1B.pos = {center} 0 {z}
Movie.Skin.FName =
Vehicle.OuterSkin = 0 {WIDTH / 2} 0 {LENGTH} {-WIDTH / 2} {HEIGHT}
Aero.Kind = Coeff6x1 1
Aero.Marker.pos = {LENGTH} 0 {v.cg}
Aero.pos = {center} 0 {v.cg}
Aero.Ax = {WIDTH * HEIGHT}
Aero.lReference = {BASE}
Aero.Crosswind.Kind = Step
Aero.Coeff:
    -180 -0.5 0 0 0 0 0
    -90 0 -1 0 0 0 0
    0 0.5 0 0 0 0 0
    90 0 1 0 0 0 0
    180 -0.5 0 0 0 0 0
"""
    for i, k in enumerate(("fl", "fr", "rl", "rr")):
        pos = f"{center + (BASE / 2 if i < 2 else -BASE / 2)} {(-1) ** i * TRACK / 2} {RADIUS}"
        txt += f"""Jack.{k}.pos = {pos}
WheelCarrier.{k}.mass = 8
WheelCarrier.{k}.pos = {pos}
WheelCarrier.{k}.I = 0.10 0.10 0.10 0 0 0
Wheel.{k}.mass = 18
Wheel.{k}.I = 0.66 1.2 0.66
Wheel.{k}.pos = {pos}
Tire.{i} = {VEHICLE}
SuspControl.{i}.Kind =
"""
    for axle in "FR":
        txt += suspension("Susp" + axle, v)
    return (
        txt
        + f"""SuspControl.Spring.CtrlNo = 0
SuspControl.Buffer.CtrlNo = 0
SuspControl.Damper.CtrlNo = 0
SuspControl.Stabi.CtrlNo = 0
SuspControl.FrcSystem.CtrlNo = 0
Susp.FrcSystem.Kind =
Susp.SpringSystem.Kind =
Susp.DamperSystem.Kind =
Susp.BufferSystem.Kind =
Susp.StabiSystem.Kind =
Steering.Kind = PIX4WS 1
Steering.SInputKind = Angle
Steering.PrefByDriver = Angle
Steering.Rack2StWhl = 100
AxleR.TwinTiresOn = 0
Brake.Kind = Hyd 1
Brake.Torque.Amplify = {" ".join(str(0.30 * v.brake_gain) for _ in range(4))}
Brake.Control.Kind = HydBasic 1
Brake.Control.Mode = NoRegeneration
Brake.System.FName = HydESP_DemoParam
PowerTrain.Kind = PIXHub 1
PowerTrain.PTKind = BEV
PowerTrain.Control.StartEngineWithSST = 0
PowerTrain.Control.Velocity_max = 60
PowerTrain.Gearbox.0.GBKind = NoGearbox
PowerTrain.DL.iDiff_mean = 1
Sensor.N = 0
Sensor.Param.N = 0
"""
    )


def suspension(a, v):
    # Linearized wheel travel. q is in m, 6 rad/m, independent tie rods.
    return f"""{a}.Spring.Kind = Hookean 1
{a}.Spring.Amplify = 1
{a}.Spring.l0 = 0.0975
{a}.Spring:
    -0.1 {-v.spring_npm / 10:g}
    0 0
    1 {v.spring_npm}
{a}.Parasitic.Stiffness.Kind =
{a}.Parasitic.Friction.Kind =
{a}.Damper.Kind = Newtonian 1
{a}.Damp_Push.Amplify = 1
{a}.Damp_Push:
    0 0
    1 {v.damper_push}
{a}.Damp_Pull.Amplify = 1
{a}.Damp_Pull:
    0 0
    1 {v.damper_pull}
{a}.Damper.TopMnt.Kind =
{a}.Buffer.Kind = Hookean 1
{a}.Buf_Push.tz0 = 0.070
{a}.Buf_Push.Amplify = 1
{a}.Buf_Push:
    0 0
    0.03 6000
{a}.Buf_Pull.tz0 = {-v.travel}
{a}.Buf_Pull.Amplify = 1
{a}.Buf_Pull:
    0 0
    0.03 6000
{a}.Stabi.Kind = Hookean 1
{a}.Stabi.Amplify = 1
{a}.Stabi = 2500
{a}.Kin.N = 1
{a}.Com.N = 0
{a}.Kin.0.Kind = Linear2D 1
{a}.Kin.0.ValidSide = left+right
{a}.Kin.0.InputSide = left
{a}.Kin.0.L.tx = 0 0 0
{a}.Kin.0.L.ty = 0 0 0
{a}.Kin.0.L.tz = 0 1 0
{a}.Kin.0.L.rx = 0 0 0
{a}.Kin.0.L.ry = 0 0 0
{a}.Kin.0.L.rz = 0 0 {6 if a == "SuspF" else 0}
{a}.Kin.0.L.lSpring = 0 -1 0
{a}.Kin.0.L.lDamp = 0 -1 0
{a}.Kin.0.L.lBuf = 0 -1 0
{a}.Kin.0.L.lStabi = 0 1 0
{a}.WhlBearing.On = 0
"""


# Predeclared for research only. Never silently add cases to the existing sweep.
HOLDOUT = {
    "wet": Variant(mass=495, grip=0.82, steer_tau=0.12),
    "loaded": Variant(mass=525, cg=0.44, brake_gain=0.83, brake_tau=0.17, drive_tau=0.15),
    "drift": Variant(mass=470, grip=0.76, stiffness=0.86, steer_tau=0.13),
}

# Unmeasured wheel rates. Keep these sensitivity cases out of the prior sweep.
COMPLIANCE = {
    "compliant": Variant(spring_npm=14400, damper_push=960, damper_pull=1280, tire_npm=120000),
    "firm": Variant(spring_npm=22500, damper_push=1500, damper_pull=2000, tire_npm=180000),
}


def performance_header(
    response=None,
    innovation=False,
    bias=False,
    slow=None,
    *,
    telemetry=False,
    spatial=False,
    resilient=False,
    slip=None,
    selection=None,
    consistency=False,
    displaced=None,
):
    """Research-only selection, also reconstructed by the independent scorer."""
    text = ""
    if slow is not None and response is None:
        raise ValueError("missing nominal response")
    for vset, name, flag in [
        (response, "response_model", "PIX_IDENTIFIED"),
        (slow, "slow_model", "PIX_ADAPTIVE"),
    ]:
        if vset is None:
            continue
        bounds = ((-0.002, 0.003), (0.03, 0.3), (-0.001, 0.02), (-0.5, 1.0), (-0.03, 0.01))
        if len(vset) != len(bounds) or any(not lo <= v <= hi for v, (lo, hi) in zip(vset, bounds)):
            raise ValueError("invalid identified response")
        text += (
            f"#define {flag} 1\nconstexpr double {name}[5]={{"
            + ",".join(str(float(v)) for v in vset)
            + "};\n"
        )
    if innovation:
        text += "#define PIX_INNOVATION 1\n"
    if bias:
        text += "#define PIX_BIAS_TEST 1\n"
    if (spatial or resilient or slip is not None) and not telemetry:
        raise ValueError("reliability study requires pose telemetry")
    if resilient and not innovation:
        raise ValueError("single-source filter requires guarded innovations")
    if displaced is not None:
        if not consistency or selection is None or displaced not in (-0.25, 0.25):
            raise ValueError("invalid single-source fault")
        text += f"#define PIX_DISPLACED 1\nconstexpr double displaced={float(displaced)};\n"
    if consistency:
        if not resilient and (selection is None or len(selection) != 3 or selection[2] != 0):
            raise ValueError("motion check requires the resilient estimator or planar EKF")
        text += "#define PIX_CONSISTENCY 1\n"
    if selection is not None:
        if (
            not spatial
            or not telemetry
            or resilient
            or slip is None
            or len(selection) != 3
            or selection[0] not in (0.06, 0.10, 0.16)
            or selection[1] not in (0.012, 0.04, 0.10)
            or selection[2] not in (0, 5.99, 9.21, 25.0)
        ):
            raise ValueError("invalid synchronized Kalman comparison")
        text += (
            "#define PIX_SELECTION 1\nconstexpr double selection[3]={"
            + ",".join(str(float(x)) for x in selection)
            + "};\n"
        )
    if slip is not None:
        if slow is None or len(slip) != 2:
            raise ValueError("two adaptive sideslip models required")
        text += "#define PIX_SLIP 1\n"
        for label, values in zip(("nominal_slip", "slow_slip"), slip):
            if len(values) != 5 or any(
                not abs(x) <= b for x, b in zip(values, (1.0, 0.03, 1.0, 0.2, 0.03))
            ):
                raise ValueError("invalid sideslip model")
            text += f"constexpr double {label}[5]={{" + ",".join(str(float(x)) for x in values) + "};\n"
    for flag, enabled in (("TELEMETRY", telemetry), ("SPATIAL", spatial), ("RESILIENT", resilient)):
        if enabled:
            text += f"#define PIX_{flag} 1\n"
    return text
