"""Non-actuating composition and comparison against recorded Pilot outputs."""

from collections import Counter
from dataclasses import dataclass
from math import fsum
from pathlib import Path
import struct

from .bag import Event, NS, decode, open_bag, read_events
from .common import checkpoint, file_hash, local, number, require
from .episode import checked_document, MODES
from .replay import AGE_NS, eligible_session, latest

EXTRA = {
    "/planning/trajectory": ("plan", "autoware_planning_msgs/msg/Trajectory"),
    "/control/trajectory_follower/control_cmd": ("controller", "autoware_control_msgs/msg/Control"),
}


def pose_source(mode, initialized, ndt_fresh, gnss_fresh):
    require(mode in MODES, "localization mode")
    if not initialized or not ndt_fresh:
        return None
    return "ndt+gnss" if mode == "ndt_gnss_fusion" and gnss_fresh else "ndt"


def trajectory_source(mode, reference_ok, candidate_ok, timed_out):
    require(mode in ("off", "shadow", "enabled"), "avoidance mode")
    if not reference_ok:
        return None
    if mode == "enabled":
        return "candidate" if candidate_ok and not timed_out else None
    return "reference"


def _plan(t, data):
    require(
        data[:4] == b"\x00\x01\0\0" and data[12:20] == b"\x04\0\0\0map\0", "planning trajectory frame"
    )
    sec, ns = struct.unpack_from("<iI", data, 4)
    stamp = sec * NS + ns
    (n,) = struct.unpack_from("<I", data, 20)
    require(
        0 <= ns < NS and 0 < stamp <= t and n and len(data) == 28 + 88 * n, "trajectory time or layout"
    )
    # Padded sequence of TrajectoryPoint. Only the first two speed targets are used.
    values = tuple(struct.unpack_from("<f", data, 92 + 88 * i)[0] for i in range(min(n, 2)))
    require(all(map(number, values)), "non-finite reference")
    return Event(stamp, t, "plan", values)


def traditional_events(root, doc):
    events, _, hashes = read_events(root, doc)
    counts = Counter()
    for name, sha in hashes.items():
        with open_bag(root, name) as db:
            for topic, (kind, typ) in EXTRA.items():
                require(topic in doc["requested_topics"], "undeclared topic")
                ids = db.execute(
                    "SELECT id,type,serialization_format FROM topics WHERE name=?", (topic,)
                ).fetchall()
                for i, msg, encoding in ids:
                    require(msg == typ and encoding == "cdr", "Pilot output layout changed")
                    for t, b in db.execute(
                        "SELECT timestamp,data FROM messages WHERE topic_id=? ORDER BY timestamp,id",
                        (i,),
                    ):
                        if kind == "plan":
                            events.append(_plan(t, b))
                        else:
                            item = decode("gate", t, b)
                            events.append(Event(item.sample, t, kind, item.value))
                        counts[topic] += 1
        require(file_hash(local(root, name)) == sha, "bag changed")
    for topic in EXTRA:
        require(counts[topic] == doc["recording"]["topics"][topic]["count"] > 0, "Pilot counts")
    return sorted(events, key=lambda e: e.received)


@dataclass(frozen=True)
class Snapshot:
    targets: tuple
    controller: float
    speed: float


# Pure comparison functions. These values never leave the offline evaluator as commands.
def first(frame):
    return frame.targets[0]


def lookahead(frame):
    return frame.targets[-1]


def recorded(frame, target):
    return frame.controller


def persistence(frame, target):
    return frame.speed


PLANNERS = {"first": first, "lookahead": lookahead}
CONTROLLERS = {"recorded": recorded, "persistence": persistence}


def compare_chain(root, planner="first", controller="recorded"):
    require(planner in PLANNERS and controller in CONTROLLERS, "unsupported comparison")
    return _comparisons(root, [(planner, controller)])[0]


def variants(root):
    """Compare every role pair on exactly one read of the recorded window."""
    rows = _comparisons(root, [(p, c) for p in PLANNERS for c in CONTROLLERS])
    common = {k: rows[0][k] for k in ("episode", "use", "localization", "counts", "paired", "excluded",
                                      "maximum_gate_record_delay_ms", "interpretation", "execution_authorized")}
    return dict(**common, variants=[{k: v for k, v in row.items() if k not in common} for row in rows])


def _comparisons(root, pairs):
    root = Path(root)
    meta = eligible_session(root, diagnostics=True)
    obs = traditional_events(root, checked_document(root, meta))
    by_kind = {
        k: sorted((e for e in obs if e.kind == k), key=lambda e: e.sample)
        for k in ("plan", "controller", "state", "speed", "odom", "gate")
    }
    results = {pair: ([], []) for pair in pairs}
    delays = []
    reasons = Counter()
    for gate in by_kind["gate"]:
        checkpoint()
        t = gate.received
        state = latest(by_kind["state"], t)
        if not state or not state.value or t - state.sample > AGE_NS:
            reasons["not_active"] += 1
            continue
        frame = {key: latest(by_kind[key], t) for key in ("plan", "controller", "speed", "odom")}
        if any(not e or t - e.sample > AGE_NS for e in frame.values()) or t - gate.sample > AGE_NS:
            reasons["missing_or_stale"] += 1
            continue
        snap = Snapshot(frame["plan"].value, frame["controller"].value, frame["speed"].value)
        require(all(map(number, (snap.controller, snap.speed, gate.value))), "invalid speed")
        for (planner, controller), (errors, targets) in results.items():
            target = PLANNERS[planner](snap)
            output = CONTROLLERS[controller](snap, target)
            require(number(target) and number(output), "invalid role output")
            targets.append(abs(target - snap.controller))
            errors.append(abs(output - gate.value))
        delays.append((t - gate.sample) / 1e6)
    require(len(delays) + sum(reasons.values()) == len(by_kind["gate"]), "incomplete comparison")
    return [dict(
        episode=meta["episode"],
        use=meta["use"],
        localization=meta["localization"],
        planner=planner,
        controller=controller,
        counts={k: len(v) for k, v in by_kind.items()},
        paired=len(errors),
        excluded=dict(reasons),
        target_controller_mae_mps=fsum(targets) / len(targets) if targets else None,
        comparison_gate_mae_mps=fsum(errors) / len(errors) if errors else None,
        maximum_gate_record_delay_ms=max(delays, default=None),
        interpretation="recorder_time_alignment_only",
        execution_authorized=False,
    ) for (planner, controller), (errors, targets) in results.items()]


@dataclass(frozen=True)
class Evidence:
    """Offline freshness probe, with separate observation and availability times."""

    sampled_ns: int
    visible_ns: int
    valid_until_ns: int
    healthy: bool = True

    def usable(self, now_ns):
        return (
            self.healthy is True
            and all(
                type(v) is int for v in (self.sampled_ns, self.visible_ns, self.valid_until_ns, now_ns)
            )
            and 0 <= self.sampled_ns <= self.visible_ns <= now_ns <= self.valid_until_ns
        )


def resolve_frame(declaration, now_ns, inputs, trajectory_writers=1):
    """C03–C05. Test only the choice of evidence. Never synthesize a driving request."""
    from .compose import preview

    result = preview(declaration)
    require(result["status"] == "match", "unsupported declaration")
    q = result["selection"]
    loc, avoid = q["localization"], q["avoidance"]
    require(loc in MODES and type(now_ns) is int and now_ns >= 0, "unsupported mode or time")
    require(all(isinstance(v, Evidence) for v in inputs.values()), "malformed observation")
    used = []

    def valid(name):
        used.append(name)
        return name in inputs and inputs[name].usable(now_ns)

    initialized = valid("manual_pose" if loc == "ndt_only" else "gnss_init")
    pose = pose_source(loc, initialized, valid("ndt"), loc == "ndt_gnss_fusion" and valid("gnss"))
    state = valid("imu") and valid("speed")
    reference = valid("reference") and pose is not None and state
    candidate = avoid != "off" and valid("obstacles") and valid("candidate")
    timed_out = avoid != "off" and not valid("avoidance_deadline")
    source = trajectory_source(avoid, reference, candidate, timed_out)
    if type(trajectory_writers) is not int or trajectory_writers != 1:
        source = None
        reason = "ambiguous_source"
    elif not pose:
        reason = "localization"
    elif not state:
        reason = "vehicle_state"
    elif not reference:
        reason = "reference"
    elif source is None:
        reason = "avoidance"
    else:
        reason = None
    return dict(
        sha256=result["sha256"],
        pose=pose,
        trajectory=source,
        excluded=reason,
        observed=used,
        synthetic=True,
        execution_authorized=False,
    )


def matrix(declaration):
    """Nine combinations on one declared synthetic vehicle and route, with independent faults."""
    now = 10
    good = Evidence(2, 4, 12)
    stale = Evidence(0, 1, 9)
    values = {
        name: good
        for name in (
            "manual_pose",
            "gnss_init",
            "gnss",
            "ndt",
            "speed",
            "imu",
            "reference",
            "obstacles",
            "candidate",
            "avoidance_deadline",
        )
    }
    records = []
    for loc in MODES:
        for avoid in ("off", "shadow", "enabled"):
            requested = dict(declaration["request"], localization=loc, avoidance=avoid)
            setup = dict(declaration, request=requested)
            nominal = resolve_frame(setup, now, values)
            reference = "candidate" if avoid == "enabled" else "reference"
            require(
                nominal["trajectory"] == reference
                and nominal["pose"] == ("ndt+gnss" if loc == "ndt_gnss_fusion" else "ndt"),
                "source mismatch",
            )
            if loc == "ndt_only":
                require(not {"gnss", "gnss_init"}.intersection(nominal["observed"]), "GNSS dependency")
            if avoid == "off":
                require("candidate" not in nominal["observed"], "unexpected candidate")
            outcomes = {}
            for key in (
                "gnss",
                "ndt",
                "reference",
                "speed",
                "obstacles",
                "candidate",
                "avoidance_deadline",
            ):
                row = resolve_frame(setup, now, dict(values, **{key: stale}))
                withdraw = key in ("ndt", "reference", "speed") or (
                    avoid == "enabled" and key in ("candidate", "obstacles", "avoidance_deadline")
                )
                require(row["trajectory"] == (None if withdraw else reference), "withdrawal mismatch")
                if key == "gnss":
                    require(row["pose"] == "ndt", "invalid fusion fallback")
                outcomes[key] = row["excluded"] or "retained"
            duplicate = resolve_frame(setup, now, values, 2)
            require(duplicate["trajectory"] is None, "two effective sources")
            records.append(
                dict(
                    localization=loc,
                    avoidance=avoid,
                    nominal=nominal,
                    expired=outcomes,
                    duplicate=duplicate["excluded"],
                )
            )
    return dict(combinations=records, synthetic=True, execution_authorized=False)
