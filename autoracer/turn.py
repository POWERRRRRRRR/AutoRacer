"""Optional constant-turn-rate example, in SI units."""
from math import cos, sin


def turn(obs, dt):
    half = obs.yaw_rate * dt / 2
    arc = obs.speed * dt * (sin(half) / half if half else 1.0)
    return (obs.x + arc * cos(obs.yaw + half),
            obs.y + arc * sin(obs.yaw + half), obs.yaw + 2 * half)
