#!/usr/bin/env python3

import argparse
import json
from pathlib import Path

from validate_race_testrun import (
    DEFAULT_CONTROL_TIME_LIMIT_SEC,
    _allowed,
    _key,
    control_values,
    validate,
)


GROUP_PREFIXES = {
    "drivman": "DrivMan.Man.0.",
    "driver_mode": "Driver.Mode",
    "driver_long": "Driver.Long.",
    "driver_lat": "Driver.Lat.",
}


def _group(key):
    if not _allowed(f"{key}="):
        return None
    for name, prefix in GROUP_PREFIXES.items():
        if key.startswith(prefix):
            return name
    return None


def _canonical_lines(group, expected_control_values):
    prefix = GROUP_PREFIXES[group]
    return [
        f"{key} = {value}"
        for key, value in expected_control_values.items()
        if key.startswith(prefix)
    ]


def derive(
    source,
    output,
    control_time_limit_sec=DEFAULT_CONTROL_TIME_LIMIT_SEC,
):
    if output.exists():
        raise FileExistsError(f"refusing to replace existing TestRun: {output}")

    expected_control_values = control_values(control_time_limit_sec)
    source_lines = source.read_text(encoding="utf-8").splitlines()
    derived_lines = []
    inserted_groups = set()

    for line in source_lines:
        group = _group(_key(line))
        if group is None:
            derived_lines.append(line)
            continue
        if group not in inserted_groups:
            derived_lines.extend(_canonical_lines(group, expected_control_values))
            inserted_groups.add(group)

    missing_groups = sorted(set(GROUP_PREFIXES) - inserted_groups)
    if missing_groups:
        raise ValueError(f"source TestRun lacks control groups: {missing_groups}")

    temporary = output.with_name(f".{output.name}.tmp")
    if temporary.exists():
        raise FileExistsError(f"temporary output already exists: {temporary}")
    temporary.write_text("\n".join(derived_lines) + "\n", encoding="utf-8")
    try:
        validate(source, temporary, control_time_limit_sec)
        temporary.replace(output)
    except Exception:
        temporary.unlink(missing_ok=True)
        raise
    return validate(source, output, control_time_limit_sec)


def main():
    parser = argparse.ArgumentParser(
        description="Derive a fail-closed race TestRun by changing control ownership only"
    )
    parser.add_argument("--source", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument(
        "--control-time-limit-sec",
        type=int,
        default=DEFAULT_CONTROL_TIME_LIMIT_SEC,
    )
    parser.add_argument("--manifest", type=Path)
    args = parser.parse_args()

    result = derive(args.source, args.output, args.control_time_limit_sec)
    payload = json.dumps(result, indent=2, sort_keys=True) + "\n"
    if args.manifest:
        if args.manifest.exists():
            raise FileExistsError(
                f"refusing to replace existing manifest: {args.manifest}"
            )
        args.manifest.write_text(payload, encoding="utf-8")
    print(payload, end="")


if __name__ == "__main__":
    main()
