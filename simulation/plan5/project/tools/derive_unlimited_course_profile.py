#!/usr/bin/env python3

import argparse
import csv
from dataclasses import replace
import json
import math
from pathlib import Path
import shutil

from autoracer_planning.fixed_course import (
    CourseBuildConfig,
    _accelerations,
    _velocity_profile,
    load_course_csv,
    sha256_file,
    write_course_csv,
)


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


def _copy_preserved_assets(source, temporary, assets):
    copied = {}
    for name, contract in assets.items():
        if name == "course.csv":
            continue
        source_path = source / name
        if not source_path.is_file():
            raise FileNotFoundError(f"manifest-bound source asset is missing: {source_path}")
        actual_hash = sha256_file(source_path)
        expected_hash = contract.get("sha256")
        if expected_hash is not None and actual_hash != expected_hash:
            raise ValueError(
                f"manifest hash mismatch for {source_path}: "
                f"{actual_hash} != {expected_hash}"
            )
        destination = temporary / name
        destination.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(source_path, destination)
        copied[name] = actual_hash
    return copied


def _rows(path):
    with path.open(encoding="ascii", newline="") as stream:
        return list(csv.DictReader(stream))


def derive(
    source,
    output,
    ceiling,
    lateral_accel,
    acceleration,
    deceleration,
    version,
    max_course_yaw_rate_radps=0.0,
):
    if output.exists():
        raise FileExistsError(f"refusing to replace existing asset: {output}")
    if min(ceiling, lateral_accel, acceleration, deceleration) <= 0.0:
        raise ValueError("all profile limits must be positive")
    if max_course_yaw_rate_radps < 0.0:
        raise ValueError("maximum course yaw rate must be non-negative")

    source_course = source / "course.csv"
    source_extents = source / "road_extents.csv"
    source_manifest_path = source / "manifest.json"
    source_manifest = json.loads(source_manifest_path.read_text(encoding="utf-8"))
    samples = load_course_csv(source_course)
    points = [(sample.x, sample.y, sample.z) for sample in samples]
    config = CourseBuildConfig(
        max_speed_mps=ceiling,
        max_lateral_accel_mps2=lateral_accel,
        max_course_yaw_rate_radps=max_course_yaw_rate_radps,
        max_accel_mps2=acceleration,
        max_decel_mps2=-deceleration,
    )
    velocities = _velocity_profile(
        points, [sample.curvature for sample in samples], config
    )
    accelerations = _accelerations(points, velocities)
    derived = [
        replace(
            sample,
            target_velocity=velocities[index],
            target_acceleration=accelerations[index],
        )
        for index, sample in enumerate(samples)
    ]

    temporary = output.with_name(f".{output.name}.tmp")
    if temporary.exists():
        raise FileExistsError(f"temporary output already exists: {temporary}")
    temporary.mkdir(parents=True)
    write_course_csv(temporary / "course.csv", derived)
    preserved_assets = _copy_preserved_assets(
        source, temporary, source_manifest.get("assets", {})
    )
    if not (temporary / "road_extents.csv").is_file():
        raise ValueError("source manifest does not bind road_extents.csv")

    source_rows = _rows(source_course)
    derived_rows = _rows(temporary / "course.csv")
    geometry_equal = all(
        left[field] == right[field]
        for left, right in zip(source_rows, derived_rows)
        for field in GEOMETRY_FIELDS
    )
    if len(source_rows) != len(derived_rows) or not geometry_equal:
        raise ValueError("speed reprofiling changed course geometry")

    lateral_values = [
        velocity * velocity * abs(sample.curvature)
        for velocity, sample in zip(velocities, samples)
    ]
    yaw_rate_values = [
        velocity * abs(sample.curvature)
        for velocity, sample in zip(velocities, samples)
    ]
    ceiling_binding_rows = sum(
        math.isclose(velocity, ceiling, rel_tol=0.0, abs_tol=1.0e-6)
        for velocity in velocities
    )
    ideal_time_sec = sum(
        2.0 * (derived[index + 1].s - derived[index].s)
        / (velocities[index] + velocities[index + 1])
        for index in range(len(derived) - 1)
        if velocities[index] + velocities[index + 1] > 1.0e-9
    )

    manifest = source_manifest
    manifest["version"] = version
    profile_mode = (
        "trackability_limited"
        if max_course_yaw_rate_radps > 0.0
        else "non_binding_ceiling"
    )
    manifest["speed_profile"] = {
        "mode": profile_mode,
        "non_binding_ceiling_mps": ceiling,
        "ceiling_binding_rows": ceiling_binding_rows,
        "derived_peak_speed_mps": max(velocities),
        "max_lateral_accel_mps2": lateral_accel,
        "max_course_yaw_rate_radps": max_course_yaw_rate_radps,
        "max_accel_mps2": acceleration,
        "max_decel_mps2": -deceleration,
    }
    manifest["source"]["speed_profile_source"] = {
        "version": json.loads(source_manifest_path.read_text(encoding="utf-8"))[
            "version"
        ],
        "course_sha256": sha256_file(source_course),
    }
    manifest["assets"]["course.csv"] = {
        "sha256": sha256_file(temporary / "course.csv"),
        "rows": len(derived),
    }
    manifest["assets"]["road_extents.csv"] = {
        "sha256": sha256_file(temporary / "road_extents.csv"),
        "rows": len(derived),
    }
    checks = manifest["validation"]["checks"]
    checks["speed_bounded"] = max(velocities) <= ceiling + 1.0e-6
    checks["lateral_accel_bounded"] = max(lateral_values) <= lateral_accel + 1.0e-5
    if max_course_yaw_rate_radps > 0.0:
        checks["course_yaw_rate_bounded"] = (
            max(yaw_rate_values) <= max_course_yaw_rate_radps + 1.0e-6
        )
    checks["longitudinal_accel_bounded"] = (
        max(accelerations) <= acceleration + 1.0e-5
        and min(accelerations) >= -deceleration - 1.0e-5
    )
    metrics = manifest["validation"]["metrics"]
    metrics["target_speed_max_mps"] = max(velocities)
    metrics["target_acceleration_max_mps2"] = max(accelerations)
    metrics["target_acceleration_min_mps2"] = min(accelerations)
    metrics["lateral_accel_max_mps2"] = max(lateral_values)
    metrics["course_yaw_rate_max_radps"] = max(yaw_rate_values)
    manifest["validation"]["status"] = (
        "PASS" if geometry_equal and all(checks.values()) else "FAIL"
    )
    if manifest["validation"]["status"] != "PASS" or (
        max_course_yaw_rate_radps <= 0.0 and ceiling_binding_rows != 0
    ):
        raise ValueError("profile validation failed or non-binding ceiling is binding")

    evidence = {
        "schema_version": 2,
        "status": "PASS",
        "source": {
            "path": str(source_course),
            "sha256": sha256_file(source_course),
        },
        "derived": {
            "path": str(output / "course.csv"),
            "sha256": sha256_file(temporary / "course.csv"),
        },
        "geometry_fields_byte_equal": geometry_equal,
        "row_count": len(derived),
        "mode": profile_mode,
        "non_binding_ceiling_mps": ceiling,
        "ceiling_binding_rows": ceiling_binding_rows,
        "derived_peak_speed_mps": max(velocities),
        "max_lateral_accel_mps2": max(lateral_values),
        "max_course_yaw_rate_radps": max_course_yaw_rate_radps,
        "derived_course_yaw_rate_max_radps": max(yaw_rate_values),
        "max_accel_mps2": max(accelerations),
        "max_decel_mps2": min(accelerations),
        "ideal_profile_time_sec": ideal_time_sec,
        "preserved_assets": preserved_assets,
    }
    (temporary / "profile_derivation.json").write_text(
        json.dumps(evidence, indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )
    manifest["assets"]["profile_derivation.json"] = {
        "sha256": sha256_file(temporary / "profile_derivation.json")
    }
    (temporary / "manifest.json").write_text(
        json.dumps(manifest, indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )
    temporary.replace(output)
    return evidence


def main():
    parser = argparse.ArgumentParser(
        description="Derive a course profile without an effective top-speed cap"
    )
    parser.add_argument("--source", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--version", required=True)
    parser.add_argument("--non-binding-ceiling-mps", type=float, default=100.0)
    parser.add_argument("--max-lateral-accel-mps2", type=float, default=0.75)
    parser.add_argument("--max-course-yaw-rate-radps", type=float, default=0.0)
    parser.add_argument("--max-accel-mps2", type=float, default=0.8)
    parser.add_argument("--max-decel-mps2", type=float, default=1.5)
    args = parser.parse_args()
    evidence = derive(
        args.source,
        args.output,
        args.non_binding_ceiling_mps,
        args.max_lateral_accel_mps2,
        args.max_accel_mps2,
        args.max_decel_mps2,
        args.version,
        args.max_course_yaw_rate_radps,
    )
    print(json.dumps(evidence, indent=2, sort_keys=True))


if __name__ == "__main__":
    main()
