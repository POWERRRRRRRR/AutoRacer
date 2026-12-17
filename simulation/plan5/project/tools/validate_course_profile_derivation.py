#!/usr/bin/env python3

import argparse
import csv
import hashlib
import json
from pathlib import Path


GEOMETRY_FIELDS = (
    "s",
    "x",
    "y",
    "z",
    "yaw",
    "curvature",
    "left_offset",
    "right_offset",
)


def _sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def validate(source, derived, lateral_limit, *, allow_speed_increase=False):
    with source.open(encoding="ascii", newline="") as stream:
        source_rows = list(csv.DictReader(stream))
    with derived.open(encoding="ascii", newline="") as stream:
        derived_rows = list(csv.DictReader(stream))
    if len(source_rows) != len(derived_rows):
        raise ValueError("course profile row count changed")

    reduced = 0
    increased = 0
    maximum_lateral_accel = 0.0
    for index, (left, right) in enumerate(zip(source_rows, derived_rows)):
        if any(left[field] != right[field] for field in GEOMETRY_FIELDS):
            raise ValueError(f"geometry changed at row {index}")
        source_speed = float(left["target_velocity"])
        derived_speed = float(right["target_velocity"])
        if derived_speed > source_speed + 1.0e-9 and not allow_speed_increase:
            raise ValueError(f"derived speed increased at row {index}")
        if derived_speed > source_speed + 1.0e-6:
            increased += 1
        if derived_speed < source_speed - 1.0e-6:
            reduced += 1
        maximum_lateral_accel = max(
            maximum_lateral_accel,
            derived_speed * derived_speed * abs(float(right["curvature"])),
        )
    if allow_speed_increase:
        if reduced + increased == 0:
            raise ValueError("derived profile did not change any target speed")
    elif reduced == 0:
        raise ValueError("derived profile did not reduce any target speed")
    if maximum_lateral_accel > lateral_limit + 1.0e-6:
        raise ValueError("derived profile exceeds lateral acceleration limit")
    if float(derived_rows[-1]["target_velocity"]) != 0.0:
        raise ValueError("derived profile lost terminal stop")

    return {
        "schema_version": 1,
        "status": "PASS",
        "source": {"path": str(source), "sha256": _sha256(source)},
        "derived": {"path": str(derived), "sha256": _sha256(derived)},
        "geometry_fields_byte_equal": True,
        "row_count": len(derived_rows),
        "speed_reduced_row_count": reduced,
        "speed_increased_row_count": increased,
        "speed_increase_allowed": allow_speed_increase,
        "max_lateral_accel_mps2": maximum_lateral_accel,
        "configured_lateral_limit_mps2": lateral_limit,
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--source", type=Path, required=True)
    parser.add_argument("--derived", type=Path, required=True)
    parser.add_argument("--lateral-limit", type=float, required=True)
    parser.add_argument("--allow-speed-increase", action="store_true")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    result = validate(
        args.source,
        args.derived,
        args.lateral_limit,
        allow_speed_increase=args.allow_speed_increase,
    )
    payload = json.dumps(result, indent=2, sort_keys=True) + "\n"
    if args.output:
        args.output.write_text(payload, encoding="utf-8")
    print(payload, end="")


if __name__ == "__main__":
    main()
