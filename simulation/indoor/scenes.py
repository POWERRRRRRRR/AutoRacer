"""Scene definitions in route coordinates (station, left offset, length, width, height).

Only the sensor simulator and independent scorer consume these shapes. Distances
are adapted from the 30 indoor clips, never from their planned paths or poses.
"""

from math import cos, sin

MAPS = {
    "v2": "rc_indoor01_run02_lio_loop_v2",
    "v2_1": "rc_indoor01_run02_lio_loop_v2_1",
    "wangu": "rc_wangu_run02_loop_eval_v1_lio",
    "site2": "rc_site2_20261124_lio_v1",
}
TURN = ("crowd", "cone", "stand", "walk", "yield", "cones", "sidewalk", "latewalk", "wait", "approach")
SCENES = (
    TURN[:8]
    + (
        "alt1",
        "alt5",
        "duo2",
        "twice",
        "passage",
        "right3",
        "lateral",
        "open",
        "stopcross",
        "moving",
        "narrow",
        "wall",
        "center",
        "side",
        "blind",
        "side_dense",
        "trio",
        "delayed",
        "crossing",
        "clear",
    )
    + TURN[8:]
)
HOLD = {"center", "wall", "stand", "crowd", "stopcross", "moving", "blind", "narrow"}
BYPASS = {"side", "side_dense", "right3", "cone", "duo2", "twice", "trio", "alt1", "alt5"}


# Start time and duration relative to insertion. Continue recording a held
# vehicle through the motion without resetting its five-second failure.
WALKING = {
    "yield": (5.0, 0.73 / 0.25),
    "wait": (11.0, 0.73 / 0.5),
    "walk": (3.0, 5.8),
    "latewalk": (6.0, 5.8),
    "approach": (3.5, 12.0),
}


def observe_until(scene):
    return sum(WALKING[scene]) + 2.0 if scene in WALKING else 0.0


def layout(scene, t):
    """Seconds since insertion. Leave crossing actors at the road edge."""

    def ease(u):
        u = min(1.0, max(0.0, u))
        return u * u * (3 - 2 * u)

    def person(left, station=14.2):
        return (station, left, 0.3, 0.5, 1.75, "person")

    def cone(left, station=14.2):
        return (station, left, 0.30, 0.30, 0.70, "cone")

    def box(x, left, length=0.25, width=0.2, height=0.4):
        return (x, left, length, width, height, "box")

    if scene == "crowd":
        return [person(0.6 * i, 14.2 - 0.15 * (i % 2)) for i in range(-2, 3)]
    u = 0.0
    if scene in WALKING:
        start, duration = WALKING[scene]
        u = min(1.0, max(0.0, (t - start) / duration))
    if scene in ("yield", "wait"):
        return [
            person(sign * (offset + step * u), station)
            for sign in (-1, 1)
            for offset, step, station in ((0.99, 0.13, 14.05), (0.34, 0.73, 14.75))
        ]
    if scene in ("walk", "latewalk"):
        return [person(-1.18 + 2.36 * ease(u), 14.45)]
    return {
        "clear": [],
        "cone": [cone(-0.23)],
        "cones": [cone(-0.47, 13.25), cone(0.6, 15.35)],
        "stand": [person(0)],
        "sidewalk": [person(0.62)],
        "approach": [person(0.87, 16.7 - 5.8 * ease(u))],
        "side": [box(4, 0.33)],
        "side_dense": [box(4, 0.33)],
        "right3": [box(4, -0.47, 0.3)],
        "alt1": [box(3.8, -0.47), box(6.35, 0.43, 0.2, 0.15, 0.46)],
        "alt5": [box(3.55, 0.43, 0.2), box(6.15, -0.54, 0.2)],
        "duo2": [box(4, 0.38), box(6.2, 0.41, 0.2, 0.2, 0.5)],
        "twice": [box(4, -0.47, 0.3), box(6.3, -0.54)],
        "passage": [box(4, 0.46, 0.25, 0.15, 0.52), box(4, -0.62)],
        "narrow": [box(4, 0.41, 0.3, 0.15, 0.45), box(4, -0.42, 0.3, 0.2, 0.5)],
        "wall": [box(4, 0, 0.3, 4.0, 0.55)],
        "center": [box(4, 0, 0.3, 0.3)],
        "blind": [box(4, 0, 0.3, 0.3, 0.55), box(5.4, 0, 0.25, 0.25, 0.35)],
        "trio": [
            box(3.95, 0.38, 0.2),
            box(5.35, 0.43, 0.2, 0.15, 0.5),
            box(6.65, 0.43, 0.25, 0.15, 0.45),
        ],
        "open": [box(4, 0, 0.3, 0.3, 0.45)] if t < 4 else [],
        "delayed": [box(4, -0.47)] + ([box(6.65, 0.4)] if t >= 4.5 else []),
        "lateral": [box(4.4, 0.38 - 0.23 * t, 0.25, 0.2, 0.5)] if t < 4.4 else [],
        "stopcross": [box(3.75, max(-0.02, 0.43 - 0.22 * t), 0.3, 0.2, 0.42)],
        "crossing": [box(3.5, 0.43 - 0.3 * t, 0.25, 0.2, 0.55)] if t < 3.6 else [],
        "moving": [box(4.7 - min(1.2, t * 0.22), 0, 0.25, 0.25, 0.35)],
    }[scene]


def actors(route, scene, t):
    import numpy as np

    for s, left, length, width, height, shape in layout(scene, t):
        x, y, yaw = (np.interp(s, route[:, 0], route[:, k]) for k in (1, 2, 4))
        yield (x - sin(yaw) * left, y + cos(yaw) * left, yaw, length, width, height, shape)


def simulation_profile(root, route, output):
    """Resolve test-only speed/control parameters inside verify_chain's namespace.

    No field mission, approval, derived map contract or persistent profile is created.
    """
    from scripts.autoracer_rc_speed_profile import materialize_runtime_profile
    from scripts.lib.rc.arguments import (
        input_files,
        launch_values,
        verified_profile,
        verify_arguments,
    )
    from tests.verify_chain import require_isolation

    require_isolation()
    if route not in (MAPS["site2"], MAPS["wangu"]):
        raise ValueError("not an outdoor simulation route")
    files = input_files()
    materialize_runtime_profile(
        root / "courses" / route,
        output,
        files["profile_config"],
        files["controller"],
        files["gate"],
        files["vehicle"],
        files["vehicle_info"],
        files.get("measured_dynamics"),
        speed_limit_mps=0.5,
    )
    cfg, _ = verified_profile(output / "resolved_profile.json")
    values = launch_values(output, route, cfg, "ndt_only", "enabled")
    args = [f"{name}:={value}" for name, value in values.items()]
    verify_arguments(args, output, route, cfg)
    return {"arguments": args}
