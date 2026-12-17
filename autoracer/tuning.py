"""Read-only yaw-rate prediction search on frozen replay inputs. No vehicle parameters."""

from dataclasses import replace
from math import isclose
from pathlib import Path

from .bag import read_events
from .common import canonical, digest, file_hash, local, number, require
from .episode import checked_document
from .replay import align, eligible_session, evaluate, stream_hash
from .trajectory import HORIZON_S, STEP_S
from .turn import turn

GRID = (0.0, 0.5, 0.75, 1.0, 1.25)
BASELINE = 1.0
BUDGET = 5


def _recording(path):
    path = Path(path)
    require(not path.is_symlink(), "linked tuning input")
    summary = eligible_session(path)
    doc = checked_document(path, summary)
    events, _, hashes = read_events(path, doc)
    states = [e for e in events if e.kind == "state" and e.value]
    require(len(states) >= 2 and states[0].received < states[-1].sample, "no usable window")
    course = f'manifests/config_snapshot/courses/{summary["map_id"]}/manifest.json'
    identity = dict(episode=summary["episode"], map=summary["map_id"], manifest=summary["manifest_sha256"],
                    course=next(i["sha256"] for i in doc["inputs"] if i["snapshot"] == course),
                    databases=hashes, events=stream_hash(events))
    return identity, events, [states[0].received, states[-1].sample]


def _separate(first, second):
    require(all(first[k] != second[k] for k in ("episode", "map", "manifest", "course", "events"))
            and set(first["databases"].values()).isdisjoint(second["databases"].values()),
            "holdout must be a separate recording and scene")


def _partition(events, bounds):
    lo, hi = bounds
    data = [e for e in events if lo <= e.sample <= e.received <= hi]
    _, observations = align(data, lo, hi)
    require(observations, "empty partition")
    return data, observations, hi


def _score(partition, gain):
    require(number(gain) and gain in GRID, "parameter outside search grid")
    data, observations, hi = partition
    checked = 0

    def candidate(obs, dt):
        nonlocal checked
        point = turn(replace(obs, yaw_rate=gain * obs.yaw_rate), dt)
        # Check the actual output yaw at each predicted time, including unchanged baseline runs.
        require(isclose(point[2], obs.yaw + dt * gain * obs.yaw_rate, rel_tol=0, abs_tol=1e-10),
                "predictor gain readback mismatch")
        checked += 1
        return point

    metrics = evaluate(data, observations, [candidate], hi)["candidate"]
    require(checked == len(observations) * (1 + round(HORIZON_S / STEP_S)), "missing predictor output")
    require(metrics["evaluated"] > 0 and number(metrics["mean_endpoint_error_m"]), "no held reference")
    return dict(gain=gain, samples=metrics["evaluated"], excluded=metrics["excluded"], checked_points=checked,
                mae_m=metrics["mean_endpoint_error_m"], predictions_sha256=metrics["sha256"])


def tune(root, *, holdout=None):
    search_id, events, search_window = _recording(root)
    if holdout is None:
        held_id, held_events = search_id, events
        start, end = search_window
        split = start + (end - start) * 2 // 3
        search_window, held_window = [start, split], [split + 1, end]
    else:
        held_id, held_events, held_window = _recording(holdout)
        _separate(search_id, held_id)
    require(1 < len(GRID) <= BUDGET and BASELINE in GRID and len(set(GRID)) == len(GRID)
            and all(number(g) and 0 <= g <= 1.25 for g in GRID), "invalid search bounds or budget")
    protocol = dict(
        parameter="prediction_yaw_rate_gain", grid=GRID, budget=BUDGET, baseline=BASELINE,
        metric="1s_endpoint_error_m", criterion="strict_gain_on_both_splits", reference="localization_estimate",
        search=search_window, holdout=held_window, source=search_id["databases"],
        search_recording=search_id, holdout_recording=held_id,
        code={f: file_hash(local(Path(__file__).parent, f + ".py"))
              for f in ("tuning", "replay", "trajectory", "turn", "bag", "episode", "lifecycle")},
    )
    frozen = digest(canonical(protocol))
    train = _partition(events, search_window)
    scores = [_score(train, k) for k in GRID]
    require(len({s["samples"] for s in scores}) == 1, "different search sets")
    best = min(scores, key=lambda s: (s["mae_m"], abs(s["gain"] - BASELINE)))
    # Freeze the sole contender before reading any holdout scores. Never try a runner-up.
    held = _partition(held_events, held_window)
    old, new = _score(held, BASELINE), _score(held, best["gain"])
    require(old["samples"] == new["samples"], "different evaluation sets")
    rollback = _score(held, BASELINE)
    require(rollback == old and digest(canonical(protocol)) == frozen, "baseline or protocol changed")
    gain = old["mae_m"] - new["mae_m"]
    if best["gain"] == BASELINE:
        reason = "no_search_improvement"
    elif gain <= 0:
        reason = "no_holdout_improvement"
    elif holdout is None:
        reason = "single_episode_no_independent_scene"
    else:
        reason = "offline_prediction_review_only"
    return dict(
        episode=search_id["episode"], protocol=protocol, protocol_sha256=frozen, search=scores,
        baseline=old, candidate=new, rollback=rollback, improvement_m=gain,
        search_stream_sha256=stream_hash(train[0]), holdout_stream_sha256=stream_hash(held[0]),
        exploratory=holdout is None, review_candidate=reason == "offline_prediction_review_only",
        reason=reason, auto_apply=False, execution_authorized=False,
    )
