"""Trusted deterministic examples. Same JSON input and result shapes as an external infer()."""

from .trajectory import Observation, predict, straight


def e2e(inputs, now_ns):
    candidate = predict(straight, Observation(**inputs["state"]), now_ns, 250_000_000)
    return dict(kind="trajectory", camera_mean=sum(inputs["front"]) / 4, candidate=candidate)


def vla(inputs, now_ns):
    return dict(kind="intent", intent=inputs["instruction"])


def wm(inputs, now_ns):
    speed = inputs["state"]["speed"]
    forecast = []
    for acceleration in inputs["actions"]:
        speed += acceleration * 0.1
        forecast.append(speed)
    return dict(kind="prediction", step_s=0.1, velocity_mps=forecast)


def rua(inputs, now_ns):
    # Only the host can answer this query, using its fixed summary schema.
    return dict(kind="intent", tool=inputs["tool"])
