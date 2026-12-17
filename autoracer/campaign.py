"""M5/M8. Freeze a plan, ingest paired CarMaker exports, retain every attempt."""

from collections import defaultdict
import math
import re

from .common import canonical, digest, identifier, number, require

CASES = {"nominal", "initial_pose", "gnss_degraded", "localization_delay", "vehicle_response"}
MAXIMUM = (
    "max_error_m",
    "p95_error_m",
    "saturation_fraction",
    "p95_latency_ms",
    "deadline_misses",
    "cpu_pct",
    "gpu_pct",
    "memory_mb",
    "temperature_c",
    "dropped_frames",
)
MINIMUM = ("min_clearance_m",)
METRICS = MAXIMUM + MINIMUM
ARTIFACTS = {"project", "vehicle", "sensors", "map", "course", "bridge", "baseline", "candidate"}


def sha(value):
    return isinstance(value, str) and re.fullmatch("[a-f0-9]{64}", value)


def plan_hash(plan):
    require(
        type(plan["schema"]) is int and plan["schema"] == 1 and plan["track"] == "TM99",
        "plan schema or track",
    )
    require(plan["scope"] in ("full", "section"), "scope")
    require(
        set(plan["artifacts"]) == ARTIFACTS and all(sha(v) for v in plan["artifacts"].values()),
        "missing project fingerprint",
    )
    require(identifier(plan["threshold_source"]) and type(plan["synthetic"]) is bool, "plan provenance")
    require(set(plan["limits"]) == set(plan["tolerances"]) == set(METRICS), "metric budget missing")
    for k in METRICS:
        require(all(number(m[k]) and m[k] >= 0 for m in (plan["limits"], plan["tolerances"])), "budget")
    require(
        plan["limits"]["saturation_fraction"] <= 1
        and plan["limits"]["gpu_pct"] <= 100
        and plan["limits"]["p95_error_m"] <= plan["limits"]["max_error_m"],
        "inconsistent limits",
    )
    require(number(plan["completion_rate"]) and 0 < plan["completion_rate"] <= 1, "completion target")
    scenarios = plan["cases"]
    require(
        isinstance(scenarios, list) and {s["kind"] for s in scenarios} == CASES,
        "incomplete scenario matrix",
    )
    require(len({s["id"] for s in scenarios}) == len(scenarios), "duplicate scenario")
    for case in scenarios:
        require(
            identifier(case["id"])
            and sha(case["testrun_sha256"])
            and case["expected"] in ("finish", "controlled_exit"),
            "case identity",
        )
        require(case["kind"] != "nominal" or case["expected"] == "finish", "nominal outcome")
        seeds = case["seeds"]
        require(
            type(seeds) is list
            and seeds
            and all(type(v) is int and v >= 0 for v in seeds)
            and len(set(seeds)) == len(seeds),
            "missing or duplicate seed",
        )
    return digest(canonical(plan))


def evaluate(plan, attempts):
    frozen = plan_hash(plan)
    expected = {
        (case["id"], seed, side): case
        for case in plan["cases"]
        for seed in case["seeds"]
        for side in ("baseline", "candidate")
    }
    seen, evidence, issues, runs = {}, set(), [], []
    completion = defaultdict(list)
    for row in attempts:
        key = (row["case"], row["seed"], row["side"])
        require(
            row["plan_sha256"] == frozen and key in expected and type(row["seed"]) is int,
            "unplanned attempt",
        )
        attempt = row["attempt"]
        require(
            type(attempt) is int
            and attempt >= 1
            and sha(row["evidence_sha256"])
            and row["evidence_sha256"] not in evidence,
            "attempt identity",
        )
        evidence.add(row["evidence_sha256"])
        require((key, attempt) not in seen, "duplicate attempt")
        seen[key, attempt] = row
        case = expected[key]
        failures = []
        outcome = row["outcome"]
        require(
            outcome in ("finish", "controlled_exit", "not_started", "fault", "interrupted"), "outcome"
        )
        if outcome in ("not_started", "fault", "interrupted"):
            failures.append(outcome)
        else:
            if outcome != case["expected"]:
                failures.append("outcome")
            if (
                row["stopped"] is not True
                or row["boundary_violation"] is not False
                or row["unauthorized"] is not False
            ):
                failures.append("hard_constraint")
            m = row["metrics"]
            require(set(m) == set(METRICS) and all(number(m[k]) for k in METRICS), "missing telemetry")
            require(
                all(m[k] >= 0 for k in MAXIMUM)
                and m["saturation_fraction"] <= 1
                and m["gpu_pct"] <= 100
                and all(type(m[k]) is int for k in ("deadline_misses", "dropped_frames"))
                and m["p95_error_m"] <= m["max_error_m"],
                "invalid telemetry",
            )
            failures.extend(k for k in MAXIMUM if m[k] > plan["limits"][k])
            failures.extend(k for k in MINIMUM if m[k] < plan["limits"][k])
        if attempt == 1:
            completion[(case["kind"], key[2], case["expected"])].append(outcome == case["expected"])
        if failures:
            issues.append([*key, attempt, failures])
        runs.append(
            dict(
                case=key[0],
                seed=key[1],
                side=key[2],
                attempt=attempt,
                outcome=outcome,
                failures=failures,
                sha256=row["evidence_sha256"],
            )
        )
    missing = [k for k in expected if (k, 1) not in seen]
    require(all(n == 1 or (k, n - 1) in seen for k, n in seen), "retry without prior attempt")
    for cid, seed, side in expected:
        if side != "baseline":
            continue
        a, b = [seen.get(((cid, seed, v), 1)) for v in ("baseline", "candidate")]
        if not a or not b or any(x["outcome"] not in ("finish", "controlled_exit") for x in (a, b)):
            continue
        for k in METRICS:
            delta = b["metrics"][k] - a["metrics"][k]
            if (delta if k in MAXIMUM else -delta) > plan["tolerances"][k]:
                issues.append([cid, seed, "relative", k])
    rates = []
    for kind in sorted(CASES):
        for side in ("baseline", "candidate"):
            for expected_state in ("finish", "controlled_exit"):
                n = sum(
                    len(s["seeds"])
                    for s in plan["cases"]
                    if s["kind"] == kind and s["expected"] == expected_state
                )
                if n:
                    ok = sum(completion[kind, side, expected_state])
                    rates.append(dict(kind=kind, side=side, expected=expected_state, ok=ok, total=n))
                    if ok / n < (plan["completion_rate"] if expected_state == "finish" else 1):
                        issues.append([kind, side, "rate"])
    return dict(
        scope=plan["scope"],
        synthetic=plan["synthetic"],
        plan_sha256=frozen,
        planned=len(expected),
        recorded=len(runs),
        missing=missing,
        attempts=runs,
        rates=rates,
        issues=issues,
        metrics_met=not (missing or issues),
        evidence_verified=False,
        execution_authorized=False,
    )


def select_profile(protocol, candidates):
    """Offline grid selection. Only the training score chooses a contender."""
    train, held = protocol["search"], protocol["holdout"]
    require(
        type(train) is list
        and type(held) is list
        and train
        and held
        and not set(train) & set(held)
        and len(set(train + held)) == len(train + held),
        "contaminated split",
    )
    require(all(identifier(x) for x in train + held), "scenario")
    require(
        1 < len(candidates) <= protocol["budget"] and type(protocol["budget"]) is int, "search budget"
    )
    require(
        number(protocol["min_gain_s"])
        and protocol["min_gain_s"] >= 0
        and number(protocol["approved_mps"])
        and protocol["approved_mps"] > 0,
        "profile bounds",
    )
    ids = [c["id"] for c in candidates]
    require(len(set(ids)) == len(ids) and all(identifier(k) for k in ids), "candidate ID")

    def score(c, split):
        require(
            number(c["maximum_mps"]) and 0 < c["maximum_mps"] <= protocol["approved_mps"],
            "profile outside approved range",
        )
        values = []
        for name in split:
            run = c["runs"][name]
            if (
                run["satisfies_constraints"] is not True
                or not number(run["readback_mps"])
                or run["readback_mps"] != c["maximum_mps"]
            ):
                return None
            require(number(run["time_s"]) and run["time_s"] > 0, "invalid trial duration")
            values.append(run["time_s"])
        return math.fsum(values) / len(values)

    scores = {c["id"]: score(c, train) for c in candidates}
    base = candidates[0]
    require(scores[base["id"]] is not None, "baseline failed")
    chosen = min((c for c in candidates if scores[c["id"]] is not None), key=lambda c: scores[c["id"]])
    a, b = score(base, held), score(chosen, held)
    gain = a - b if a is not None and b is not None else None
    eligible = chosen != base and gain is not None and gain > 0 and gain >= protocol["min_gain_s"]
    return dict(
        candidate=chosen["id"],
        search_s=scores,
        holdout_gain_s=gain,
        review_candidate=eligible,
        rollback=base["id"],
        auto_apply=False,
        execution_authorized=False,
        input_sha256=digest(canonical([protocol, candidates])),
    )
