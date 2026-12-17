"""T04–T06. Recorder-clock visibility, offline alignment and independent scoring."""
import hashlib
from bisect import bisect_left, bisect_right, insort_right
from collections import Counter
from math import dist, fsum
from importlib.util import find_spec
from pathlib import Path

from .bag import read_events
from .common import canonical, checkpoint, number, require
from .episode import audit, checked_document
from .trajectory import HORIZON_S, Observation, predict, straight

# Analysis convention for this firmware family, not a controller setting.
AGE_NS = 250_000_000
SIGNED_ESC = "d31c6046234caa785f5ed5aa391b7fe0b16fb9c9"


class Replay:
    """Virtual clock. Changing rate affects scheduling only, never event time."""
    def __init__(self, events):
        require(events and all(a.received <= b.received for a,b in zip(events, events[1:])),
                "empty or unsorted stream")
        self.events = events
        self.reset()

    def reset(self):
        self.position = 0
        self.now_ns = self.events[0].received - 1

    def advance(self, elapsed_ns, rate=1):
        require(type(rate) is int and rate > 0 and type(elapsed_ns) is int and elapsed_ns >= 0,
                "invalid virtual clock")
        self.now_ns += elapsed_ns * rate
        start = self.position
        while self.position < len(self.events) and self.events[self.position].received <= self.now_ns:
            self.position += 1
        return self.events[start:self.position]

    def drain(self, rate):
        while self.position < len(self.events):
            yield from self.advance(50_000_000, rate)


def stream_hash(events):
    h = hashlib.sha256()
    for e in events:
        h.update(canonical((e.sample, e.received, e.kind, e.value)) + b"\n")
    return h.hexdigest()


def latest(stream, t):
    """Most recent sample already visible at t, never a future or late arrival."""
    i = bisect_right(stream, t, key=lambda e: e.sample)
    for k in range(i-1, -1, -1):
        if stream[k].received <= t:
            return stream[k]
    return None


def align(events, start, stop, age=AGE_NS):
    require(start <= stop and age > 0, "window")
    history = {k: [] for k in ("gate", "state", "odom")}
    excluded, errors, observations = Counter(), [], []
    total = 0
    for e in events:
        if e.kind in history:
            insort_right(history[e.kind], e, key=lambda v: v.sample)
            continue
        if e.kind != "speed" or not start <= e.sample <= stop:
            continue
        total += 1
        t = e.sample
        state = latest(history["state"], t)
        cmd = latest(history["gate"], t)
        if state is None or t - state.sample > age or not state.value:
            excluded["inactive_or_stale_state"] += 1
        elif not number(e.value) or e.value < 0:
            # The selected historical window explicitly requires forward gear.
            excluded["invalid_or_direction_conflict"] += 1
        elif cmd is None or not number(cmd.value):
            excluded["no_valid_request"] += 1
        elif t - cmd.sample > age:
            excluded["stale_request"] += 1
        else:
            errors.append(abs(e.value - cmd.value))
        if state and state.value and t - state.sample <= age:
            pose = latest(history["odom"], t)
            if pose and t - pose.sample <= age and all(map(number, pose.value)):
                observations.append((t, Observation(pose.sample, pose.received, *pose.value)))
    require(len(errors) + sum(excluded.values()) == total, "unaccounted feedback")
    return dict(metric="speed_tracking_mae", unit="m/s", age_ns=age, window_ns=[start, stop],
                valid=len(errors), feedback=total, excluded=dict(excluded),
                value=fsum(errors)/len(errors) if errors else None,
                reason=None if errors else "no_valid_pairs"), observations


def evaluate(events, observations, methods, stop):
    # Reference is localization, not ground truth. Only this evaluator reads labels.
    labels = sorted((e for e in events if e.kind == "odom"), key=lambda e: e.sample)
    results = {}
    for method in methods:
        h = hashlib.sha256()
        errors = []
        for t, obs in observations:
            checkpoint()
            candidate = predict(method, obs, t, AGE_NS)
            h.update(canonical(candidate) + b"\n")
            end = candidate["valid_until_ns"]
            i = bisect_left(labels, end, key=lambda e: e.sample)
            if not 0 < i < len(labels) or end > stop:
                continue
            a, b = labels[i-1], labels[i]
            if b.sample > stop or not 0 < b.sample-a.sample <= 100_000_000:
                continue
            ratio = (end-a.sample)/(b.sample-a.sample)
            xy = [x+(y-x)*ratio for x,y in zip(a.value[:2],b.value[:2])]
            errors.append(dist(candidate["points"][-1][1:3], xy))
        results[method.__name__] = dict(predictions=len(observations), sha256=h.hexdigest(),
                                        reference="localization_estimate", horizon_s=HORIZON_S,
                                        evaluated=len(errors), excluded=len(observations)-len(errors),
                                        mean_endpoint_error_m=fsum(errors)/len(errors) if errors else None)
    return results


def eligible_session(root, *, diagnostics=False):
    """The same recording and firmware requirements apply at review and consumption."""
    summary = audit(root)
    if diagnostics:
        require(summary["use"] in ("check_window", "diagnostics_only"), "no sealed run")
    else:
        require(summary["use"] == "check_window", "session not eligible for normal scoring")
    require(summary["firmware_declared"] == SIGNED_ESC, "unreviewed velocity semantics")
    return summary


def analyze(root, include_turn=True):
    root = Path(root)
    summary = eligible_session(root)
    doc = checked_document(root, summary)
    events, counts, hashes = read_events(root, doc)
    active = [e for e in events if e.kind == "state" and e.value]
    require(len(active) >= 2, "no active window")
    start, stop = active[0].received, active[-1].sample
    clock = Replay(events)
    window = list(clock.drain(1))
    fingerprint = stream_hash(window)
    for rate in (4, 1):
        clock.reset()
        require(stream_hash(clock.drain(rate)) == fingerprint, "replay changed")
    metric, observations = align(window, start, stop)
    methods = [straight]
    if include_turn and find_spec("autoracer.turn") is not None:
        from .turn import turn
        methods.append(turn)
    return dict(episode=summary["episode"], manifest=summary["manifest_sha256"],
                firmware_declared=summary["firmware_declared"], source_dirty=summary["dirty"],
                profile_sha256=summary["resolved_sha256"],
                types={key: doc["recording"]["topics"][key]["type"] for key in counts},
                dbs=hashes, counts=counts, stream_sha256=fingerprint,
                clock="recorder_receive_ns", rates=[1,4,1], metric=metric,
                trajectories=evaluate(window, observations, methods, stop),
                execution_authorized=False)
