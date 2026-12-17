"""Read the live vehicle geometry without Git, migration history, ROS or simulation."""
from dataclasses import dataclass
import math
import re
from typing import Callable

from .common import digest, identifier, local, number, require

RC_PROFILE = "src/platform/rc/autoracer_rc_bringup/config/rc/driving_profiles.yaml"
# Reviewed v4 byte sequence. Extract only the active limits, never interpret arbitrary YAML.
PROFILE_SHA = "32851b188f733f35902e37a8d7531928cb0564b7542df32dc618a366fbff383f"
HOOKE = "src/platform/hooke2"
PARAM = HOOKE + "/autoracer_hooke2_bringup/config/hooke2/"
QUALIFICATION_BLOCKERS = ("product_baseline_unapproved", "no_motion_authorization")


def rc_localization_services(mode):
    """Extra services owned by the RC task, in addition to lidar and IMU."""
    if mode == "ndt_only":
        return ("rviz_initial_pose",)
    require(mode in ("ndt_gnss_init", "ndt_gnss_fusion"), "未知定位方式")
    return ("gnss", "rtk")


def rc_perception_services(mode):
    require(mode in ("off", "shadow", "enabled"), "未知避障方式")
    return () if mode == "off" else ("zedx_depth", "indoor_perception")


def rc_model(raw):
    require(digest(raw) == PROFILE_SHA, "RC 性能文件有变动，需重新核对版本和字段")
    def field(name):
        values = re.findall(rb"(?m)^ *" + name + rb": +([.0-9A-Za-z_]+) *$", raw)
        require(len(values) == 1, "ambiguous RC profile")
        return values[0].decode()
    return dict(wheel_base_m=float(field(b"wheel_base_m")),
                max_steering_tire_angle_rad=float(field(b"max_steering_tire_angle_rad")),
                maximum_speed_mps=float(field(b"maximum_speed_mps")),
                profile=field(b"active_profile_id"), source=PROFILE_SHA)


def hooke_model(product):
    raw = local(product, PARAM + "vehicle_info.param.yaml").read_bytes()

    def positive(key):
        values = re.findall(rb"(?m)^ +" + key + rb": *([^ #\r\n]+) *$", raw)
        require(len(values) == 1 and re.fullmatch(rb"[0-9]+(?:\.[0-9]+)?", values[0]),
                "missing or ambiguous Hooke2 geometry")
        value = float(values[0])
        require(math.isfinite(value) and value > 0, "invalid Hooke2 geometry")
        return value

    angle = positive(b"max_steer_angle")
    require(angle < math.pi / 2, "invalid steering limit")
    return dict(wheel_base_m=positive(b"wheel_base"), max_steering_tire_angle_rad=angle,
                source=digest(raw))


@dataclass(frozen=True)
class VehicleSpec:
    """Offline data exposed to vehicle selection. It carries no device or execution rights."""
    label: str
    model: Callable
    install: str = ""
    packages: tuple[str, ...] = ()
    blocker: str = ""
    indoor_perception: bool = False
    # Only the adapter can advertise selectable IDs and their existing speed ceilings.
    profiles: Callable[[dict], dict[str, float]] | None = None

    def available_profiles(self, model, limit=None):
        profiles = self.profiles(model) if self.profiles else {}
        require(all(identifier(key) and number(speed) and speed > 0 for key, speed in profiles.items()),
                "底盘的性能配置声明无效")
        return {key: speed for key, speed in profiles.items() if limit is None or speed <= limit}


RC = VehicleSpec("RC", lambda root: rc_model(local(root, RC_PROFILE).read_bytes()),
                 ".workspace/rc/product/install", ("autoracer_rc_bringup", "autoracer_rc_adapter"), indoor_perception=True,
                 profiles=lambda model: {model["profile"]: model["maximum_speed_mps"]})
HOOKE2 = VehicleSpec("Hooke2", hooke_model, ".workspace/full/product/install",
                     ("autoracer_hooke2_bringup", "hooke2_interface", "can_driver"),
                     blocker="缺少实车配置和标定")


def vehicle_specs():
    """Derive the current menu from route-capable adapters, including after removal."""
    from .mission import ADAPTERS
    return {name: entry.spec for (env, name), entry in ADAPTERS.items()
            if env == "vehicle" and entry.spec is not None}


def route_models(product):
    models = {}
    for name, spec in vehicle_specs().items():
        model = spec.model(product)
        wheel, limit = model.get("wheel_base_m"), model.get("max_steering_tire_angle_rad")
        require(number(wheel) and wheel > 0 and number(limit) and 0 < limit < math.pi / 2,
                "车辆几何参数无效")
        models[name] = model
    return models
