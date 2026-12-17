"""Offline constant-motion examples. No episode, evaluator or actuator handles."""
from dataclasses import dataclass
from math import cos, sin

from .common import number, require

HORIZON_S = 1.0
STEP_S = 0.1


@dataclass(frozen=True)
class Observation:
    sample_ns: int
    visible_ns: int
    x: float
    y: float
    yaw: float
    speed: float
    yaw_rate: float


def straight(obs, dt):
    return (obs.x + obs.speed * dt * cos(obs.yaw),
            obs.y + obs.speed * dt * sin(obs.yaw), obs.yaw)


def predict(method, obs, now_ns, max_age_ns):
    require(isinstance(obs, Observation) and all(number(x) for x in vars(obs).values()),
            "missing or invalid observation")
    require(obs.sample_ns <= obs.visible_ns <= now_ns and now_ns - obs.sample_ns <= max_age_ns,
            "stale or unavailable observation")
    points = []
    for i in range(round(HORIZON_S / STEP_S) + 1):
        dt = round(i * STEP_S, 9)
        point = (dt, *method(obs, dt), obs.speed)
        require(len(point) == 5 and all(map(number, point)), "invalid candidate")
        points.append(point)
    return dict(source=method.__name__, frame="map", sample_ns=obs.sample_ns,
                generated_ns=now_ns, valid_until_ns=obs.sample_ns + int(HORIZON_S * 1_000_000_000),
                execution_authorized=False, points=points)
