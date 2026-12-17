#!/usr/bin/env python3

import argparse
import hashlib
import json
from pathlib import Path


IDENTITY_KEYS = (
    "Road.FName",
    "Vehicle.Routing.ObjId",
    "Vehicle.StartPos.ObjId",
    "Vehicle.StartPos",
    "DrivMan.Man.0.LatStep.0.Dyn",
    "DrivMan.Man.0.LatStep.1.Dyn",
)


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _key(line: str) -> str:
    return line.split("=", 1)[0].strip() if "=" in line else ""


def _values(lines: list[str]) -> dict[str, str]:
    values = {}
    for line in lines:
        key = _key(line)
        if key:
            values[key] = line.split("=", 1)[1].strip()
    return values


def derive(
    source: Path,
    output: Path,
    road: str,
    route_id: int,
    start_s_m: float,
    lateral_offset_m: float,
    scene_label: str,
) -> dict:
    if output.exists():
        raise FileExistsError(f"refusing to replace existing TestRun: {output}")
    if not road.endswith(".rd5"):
        raise ValueError("road must name an RD5 file")
    if route_id <= 0:
        raise ValueError("route-id must be positive")
    if abs(lateral_offset_m) > 0.5:
        raise ValueError("collection offset must remain within +/-0.5 m")

    source_lines = source.read_text(encoding="utf-8").splitlines()
    source_values = _values(source_lines)
    required = {
        "Vehicle": "AutoracerCollection_UrbanSensorCar",
        "Traffic.N": "0",
        "Driver.Course.LapDriving": "0",
        "DrivMan.Man.0.LongStep.0.TimeLimit": "6",
        "DrivMan.Man.0.LongStep.1.Dyn": "Driver 1 0",
    }
    mismatches = {
        key: {"expected": expected, "actual": source_values.get(key)}
        for key, expected in required.items()
        if source_values.get(key) != expected
    }
    if mismatches:
        raise ValueError(f"source collection contract mismatch: {mismatches}")

    replacements = {
        "Road.FName": road,
        "Vehicle.Routing.ObjId": str(route_id),
        "Vehicle.StartPos.ObjId": str(route_id),
        "Vehicle.StartPos": f"{start_s_m:.2f} {lateral_offset_m:g}",
        "DrivMan.Man.0.LatStep.0.Dyn": f"Driver {lateral_offset_m:g}",
        "DrivMan.Man.0.LatStep.1.Dyn": f"Driver {lateral_offset_m:g}",
    }
    derived = []
    in_description = False
    replacement_counts = {key: 0 for key in replacements}
    for line in source_lines:
        if line == "Description:":
            derived.append(line)
            in_description = True
            continue
        if in_description and line.startswith("Vehicle ="):
            role = "construction" if lateral_offset_m == 0.0 else "independent monitor"
            derived.append(
                f"\tAutoracer {role} collection on {scene_label}; "
                f"route {route_id}; lateral offset {lateral_offset_m:+.2f} m."
            )
            in_description = False
        if in_description:
            continue
        key = _key(line)
        if key in replacements:
            derived.append(f"{key} = {replacements[key]}")
            replacement_counts[key] += 1
        else:
            derived.append(line)

    if replacement_counts != {key: 1 for key in replacements}:
        raise ValueError(f"non-unique TestRun keys: {replacement_counts}")

    temporary = output.with_name(f".{output.name}.tmp")
    temporary.write_text("\n".join(derived) + "\n", encoding="utf-8")
    try:
        output_values = _values(derived)
        for key, expected in replacements.items():
            if output_values.get(key) != expected:
                raise ValueError(f"{key}: expected {expected!r}, got {output_values.get(key)!r}")
        for key, expected in required.items():
            if output_values.get(key) != expected:
                raise ValueError(f"frozen {key} changed")
        temporary.replace(output)
    except Exception:
        temporary.unlink(missing_ok=True)
        raise

    return {
        "schema_version": 1,
        "status": "PASS",
        "source": {"path": str(source), "sha256": _sha256(source)},
        "output": {"path": str(output), "sha256": _sha256(output)},
        "scene_label": scene_label,
        "changed_fields": replacements,
        "frozen_fields": required,
        "identity_keys": list(IDENTITY_KEYS),
    }


def derive_start_variant(
    source: Path,
    output: Path,
    start_s_m: float,
    scene_label: str,
) -> dict:
    """Derive a race TestRun variant by changing only its route start coordinate."""
    if output.exists():
        raise FileExistsError(f"refusing to replace existing TestRun: {output}")
    source_lines = source.read_text(encoding="utf-8").splitlines()
    source_values = _values(source_lines)
    required = {
        "Vehicle.StartPos.Type": "Route",
        "Vehicle.StartPos.ObjId": source_values.get("Vehicle.Routing.ObjId"),
        "DrivMan.Man.0.LongStep.0.Dyn": "Manual",
        "DrivMan.Man.0.LongStep.0.TimeLimit": "3600",
        "Traffic.N": "0",
        "Driver.Course.LapDriving": "0",
    }
    mismatches = {
        key: {"expected": expected, "actual": source_values.get(key)}
        for key, expected in required.items()
        if expected is None or source_values.get(key) != expected
    }
    if mismatches:
        raise ValueError(f"source race contract mismatch: {mismatches}")

    replacement = f"{start_s_m:.2f} 0"
    derived = []
    replacement_count = 0
    for line in source_lines:
        if _key(line) == "Vehicle.StartPos":
            derived.append(f"Vehicle.StartPos = {replacement}")
            replacement_count += 1
        else:
            derived.append(line)
    if replacement_count != 1:
        raise ValueError(f"non-unique Vehicle.StartPos: {replacement_count}")

    temporary = output.with_name(f".{output.name}.tmp")
    temporary.write_text("\n".join(derived) + "\n", encoding="utf-8")
    try:
        output_values = _values(derived)
        if output_values.get("Vehicle.StartPos") != replacement:
            raise ValueError("failed to set the requested start coordinate")
        for key, expected in required.items():
            if output_values.get(key) != expected:
                raise ValueError(f"frozen {key} changed")
        temporary.replace(output)
    except Exception:
        temporary.unlink(missing_ok=True)
        raise

    return {
        "schema_version": 1,
        "status": "PASS",
        "variant": "race_start_only",
        "source": {"path": str(source), "sha256": _sha256(source)},
        "output": {"path": str(output), "sha256": _sha256(output)},
        "scene_label": scene_label,
        "changed_fields": {"Vehicle.StartPos": replacement},
        "frozen_fields": required,
    }


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Derive a fail-closed cross-scene collection TestRun"
    )
    parser.add_argument("--source", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--road", required=True)
    parser.add_argument("--route-id", type=int, required=True)
    parser.add_argument("--start-s-m", type=float, default=0.0)
    parser.add_argument("--lateral-offset-m", type=float, default=0.0)
    parser.add_argument("--scene-label", required=True)
    parser.add_argument("--manifest", type=Path)
    parser.add_argument(
        "--start-only",
        action="store_true",
        help="derive a race TestRun by changing only Vehicle.StartPos",
    )
    args = parser.parse_args()
    if args.start_only:
        result = derive_start_variant(
            args.source,
            args.output,
            args.start_s_m,
            args.scene_label,
        )
    else:
        result = derive(
            args.source,
            args.output,
            args.road,
            args.route_id,
            args.start_s_m,
            args.lateral_offset_m,
            args.scene_label,
        )
    payload = json.dumps(result, indent=2, sort_keys=True) + "\n"
    if args.manifest:
        if args.manifest.exists():
            raise FileExistsError(f"refusing to replace manifest: {args.manifest}")
        args.manifest.write_text(payload, encoding="utf-8")
    print(payload, end="")


if __name__ == "__main__":
    main()
