#!/usr/bin/env python3

import argparse
import hashlib
import json
from pathlib import Path


ALLOWED_PREFIXES = (
    "DrivMan.Man.0.nLongSteps",
    "DrivMan.Man.0.nLatSteps",
    "DrivMan.Man.0.LongStep.",
    "DrivMan.Man.0.LatStep.",
    "Driver.Mode",
    "Driver.Long.Active",
    "Driver.Long.TractionControl",
    "Driver.Lat.Active",
)

DEFAULT_CONTROL_TIME_LIMIT_SEC = 3600
CONTROL_TIME_LIMIT_KEYS = (
    "DrivMan.Man.0.LongStep.0.TimeLimit",
    "DrivMan.Man.0.LatStep.0.TimeLimit",
)


CONTROL_VALUES = {
    "DrivMan.Man.0.nLongSteps": "2",
    "DrivMan.Man.0.nLatSteps": "2",
    "DrivMan.Man.0.LongStep.0.Info": "ROS race stack owns all actuators",
    "DrivMan.Man.0.LongStep.0.EndCond": "PlanViz.RouteState == 6 && Car.v <= 0.1",
    "DrivMan.Man.0.LongStep.0.TimeLimit": "3600",
    "DrivMan.Man.0.LongStep.0.Dyn": "Manual",
    "DrivMan.Man.0.LongStep.0.Clutch": "1 0 0.2 abs",
    "DrivMan.Man.0.LongStep.0.Gas": "0 0 0.2 abs",
    "DrivMan.Man.0.LongStep.0.Brake": "0 0 0.2 abs",
    "DrivMan.Man.0.LongStep.0.BrakePark": "0 0 0.2 abs",
    "DrivMan.Man.0.LongStep.1.Info": "Arrival dwell",
    "DrivMan.Man.0.LongStep.1.TimeLimit": "5",
    "DrivMan.Man.0.LongStep.1.Dyn": "Manual",
    "DrivMan.Man.0.LongStep.1.Clutch": "1 0 0.2 abs",
    "DrivMan.Man.0.LongStep.1.Gas": "0 0 0.2 abs",
    "DrivMan.Man.0.LongStep.1.Brake": "1 0 0.2 abs",
    "DrivMan.Man.0.LongStep.1.BrakePark": "1 0 0.2 abs",
    "DrivMan.Man.0.LatStep.0.Info": "ROS race stack owns steering",
    "DrivMan.Man.0.LatStep.0.EndCond": "PlanViz.RouteState == 6 && Car.v <= 0.1",
    "DrivMan.Man.0.LatStep.0.TimeLimit": "3600",
    "DrivMan.Man.0.LatStep.0.Dyn": "Step 0.0 0.0 1.0 abs 1",
    "DrivMan.Man.0.LatStep.0.SteerMode": "Angle",
    "DrivMan.Man.0.LatStep.1.Info": "Arrival dwell",
    "DrivMan.Man.0.LatStep.1.TimeLimit": "5",
    "DrivMan.Man.0.LatStep.1.Dyn": "Step 0.0 0.0 1.0 abs 1",
    "DrivMan.Man.0.LatStep.1.SteerMode": "Angle",
    "Driver.Mode": "none",
    "Driver.Long.Active": "0",
    "Driver.Long.TractionControl": "0",
    "Driver.Lat.Active": "0",
}


def control_values(control_time_limit_sec=DEFAULT_CONTROL_TIME_LIMIT_SEC):
    if not isinstance(control_time_limit_sec, int) or control_time_limit_sec <= 0:
        raise ValueError("control time limit must be a positive integer")
    values = CONTROL_VALUES.copy()
    for key in CONTROL_TIME_LIMIT_KEYS:
        values[key] = str(control_time_limit_sec)
    return values


IDENTITY_KEYS = (
    "Vehicle",
    "Road.FName",
    "Vehicle.Routing.Type",
    "Vehicle.Routing.ObjId",
    "Vehicle.StartPos.Type",
    "Vehicle.StartPos.ObjId",
    "Vehicle.StartPos",
    "Vehicle.StartPos.Orientation.Type",
    "Vehicle.StartPos.Orientation",
)


def _sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _key(line):
    if "=" not in line:
        return ""
    return line.split("=", 1)[0].strip()


def _allowed(line):
    key = _key(line)
    return any(key.startswith(prefix) for prefix in ALLOWED_PREFIXES)


def _normalized(lines):
    normalized = []
    in_description = False
    for line in lines:
        if line == "Description:":
            in_description = True
            continue
        if in_description and line.startswith("Vehicle ="):
            in_description = False
        if in_description or _allowed(line):
            continue
        normalized.append(line)
    return normalized


def _values(lines):
    result = {}
    for line in lines:
        key = _key(line)
        if key:
            result[key] = line.split("=", 1)[1].strip()
    return result


def validate(
    source,
    derived,
    control_time_limit_sec=DEFAULT_CONTROL_TIME_LIMIT_SEC,
):
    expected_control_values = control_values(control_time_limit_sec)
    source_lines = source.read_text(encoding="utf-8").splitlines()
    derived_lines = derived.read_text(encoding="utf-8").splitlines()
    if _normalized(source_lines) != _normalized(derived_lines):
        raise ValueError("race TestRun changes fields outside the approved control block")

    source_values = _values(source_lines)
    derived_values = _values(derived_lines)
    changed = sorted(
        key
        for key in source_values.keys() | derived_values.keys()
        if source_values.get(key) != derived_values.get(key)
    )
    unexpected = [
        key for key in changed if not any(key.startswith(prefix) for prefix in ALLOWED_PREFIXES)
    ]
    if unexpected:
        raise ValueError(f"unexpected changed keys: {unexpected}")

    identity = {}
    for key in IDENTITY_KEYS:
        expected = source_values.get(key)
        actual = derived_values.get(key)
        if actual != expected:
            raise ValueError(f"{key}: expected {expected!r}, got {actual!r}")
        identity[key] = actual

    derived_control_keys = {key for key in derived_values if _allowed(f"{key}=")}
    if derived_control_keys != set(expected_control_values):
        missing = sorted(set(expected_control_values) - derived_control_keys)
        extra = sorted(derived_control_keys - set(expected_control_values))
        raise ValueError(
            f"race control block is not canonical: missing={missing}, extra={extra}"
        )
    for key, expected in expected_control_values.items():
        actual = derived_values.get(key)
        if actual != expected:
            raise ValueError(f"{key}: expected {expected!r}, got {actual!r}")

    return {
        "schema_version": 1,
        "status": "PASS",
        "source": {"path": str(source), "sha256": _sha256(source)},
        "derived": {"path": str(derived), "sha256": _sha256(derived)},
        "allowed_change_prefixes": list(ALLOWED_PREFIXES),
        "changed_keys": changed,
        "source_identity": identity,
        "canonical_control_keys": sorted(expected_control_values),
        "control_time_limit_sec": control_time_limit_sec,
        "unchanged_normalized_lines": len(_normalized(source_lines)),
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--source", type=Path, required=True)
    parser.add_argument("--derived", type=Path, required=True)
    parser.add_argument(
        "--control-time-limit-sec",
        type=int,
        default=DEFAULT_CONTROL_TIME_LIMIT_SEC,
    )
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    result = validate(args.source, args.derived, args.control_time_limit_sec)
    payload = json.dumps(result, indent=2, sort_keys=True) + "\n"
    if args.output:
        args.output.write_text(payload, encoding="utf-8")
    print(payload, end="")


if __name__ == "__main__":
    main()
