#!/usr/bin/env python3
"""Build a hash-bound TM99 fixed course from validated CarMaker road evidence."""

from __future__ import annotations

import argparse
import csv
from dataclasses import replace
import hashlib
import json
import math
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
from typing import Any

import yaml


WORKSPACE = Path(__file__).resolve().parents[2]
PLANNING_SOURCE = (
    WORKSPACE / "autoracer_hooke/src/core/autoracer_planning"
)
sys.path.insert(0, str(PLANNING_SOURCE))

from autoracer_planning.fixed_course import (  # noqa: E402
    CourseBuildConfig,
    build_asset,
    load_course_asset,
    sha256_file,
    validate_course_map_contract,
)


ROUTE_LENGTH_M = 749.9901858428722
MAP_ID = "tm99_uphill_official_axes_corrected_propagated_20260716"
LONGITUDINAL_ENDPOINT_MARGIN_M = 0.2
HOLDOUT_ENDPOINT_TOLERANCE_M = 1.0
DEFAULT_VEHICLE_INFO = (
    WORKSPACE / "SimProject_TianmenRace/Data/Config/AutoracerRaceVehicleInfo.param.yaml"
)


def _read_rows(path: Path) -> list[dict[str, str]]:
    with path.open("r", encoding="utf-8", newline="") as stream:
        return list(csv.DictReader(stream))


def _write_csv(path: Path, fieldnames: tuple[str, ...], rows: list[dict[str, Any]]) -> None:
    with path.open("w", encoding="ascii", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def _reported_path_matches(value: Any, expected: Path) -> bool:
    if not isinstance(value, str) or not value:
        return False
    return Path(value).expanduser().resolve() == expected.resolve()


def _point_distance(
    first: tuple[float, float, float], second: tuple[float, float, float]
) -> tuple[float, float]:
    dx = first[0] - second[0]
    dy = first[1] - second[1]
    dz = first[2] - second[2]
    xy = math.hypot(dx, dy)
    return xy, math.sqrt(dx * dx + dy * dy + dz * dz)


def load_carmaker_vehicle_longitudinal_contract(
    source_testrun: Path,
    vehicle_info_path: Path = DEFAULT_VEHICLE_INFO,
) -> dict[str, Any]:
    """Bind CarMaker skin and planner base_link to one longitudinal contract."""
    testrun_text = source_testrun.read_text(encoding="utf-8")
    vehicle_matches = re.findall(r"^Vehicle\s*=\s*(\S+)\s*$", testrun_text, re.MULTILINE)
    if len(vehicle_matches) != 1:
        raise ValueError(
            f"expected one Vehicle assignment in {source_testrun}, "
            f"found {len(vehicle_matches)}"
        )
    vehicle_path = WORKSPACE / "SimProject_TianmenRace/Data/Vehicle" / vehicle_matches[0]
    if not vehicle_path.is_file():
        raise FileNotFoundError(f"CarMaker vehicle file does not exist: {vehicle_path}")

    vehicle_text = vehicle_path.read_text(encoding="utf-8")
    skin_matches = re.findall(
        r"^Vehicle\.OuterSkin\s*=\s*(.+?)\s*$", vehicle_text, re.MULTILINE
    )
    if len(skin_matches) != 1:
        raise ValueError(
            f"expected one Vehicle.OuterSkin assignment in {vehicle_path}, "
            f"found {len(skin_matches)}"
        )
    values = [float(value) for value in skin_matches[0].split()]
    if len(values) != 6 or not all(math.isfinite(value) for value in values):
        raise ValueError(f"invalid Vehicle.OuterSkin in {vehicle_path}")
    x_min = min(values[0], values[3])
    x_max = max(values[0], values[3])
    if x_max <= 0.0:
        raise ValueError(f"vehicle has no positive longitudinal extent: {vehicle_path}")

    vehicle_info = yaml.safe_load(vehicle_info_path.read_text(encoding="utf-8"))
    parameters = vehicle_info.get("/**", {}).get("ros__parameters", {})
    try:
        wheel_base_m = float(parameters["wheel_base"])
        front_overhang_m = float(parameters["front_overhang"])
        rear_overhang_m = float(parameters["rear_overhang"])
    except (KeyError, TypeError, ValueError) as error:
        raise ValueError(f"invalid vehicle geometry in {vehicle_info_path}") from error
    dimensions = (wheel_base_m, front_overhang_m, rear_overhang_m)
    if not all(math.isfinite(value) and value >= 0.0 for value in dimensions):
        raise ValueError(f"invalid vehicle geometry in {vehicle_info_path}")
    outer_skin_length_m = x_max - x_min
    configured_length_m = wheel_base_m + front_overhang_m + rear_overhang_m
    if not math.isclose(outer_skin_length_m, configured_length_m, abs_tol=1e-6):
        raise ValueError(
            "CarMaker outer skin and planner vehicle geometry disagree: "
            f"{outer_skin_length_m:.6f} m != {configured_length_m:.6f} m"
        )
    base_link_forward_extent_m = wheel_base_m + front_overhang_m
    return {
        "vehicle_name": vehicle_matches[0],
        "vehicle_file": str(vehicle_path.resolve()),
        "vehicle_file_sha256": _sha256(vehicle_path),
        "vehicle_info_file": str(vehicle_info_path.resolve()),
        "vehicle_info_file_sha256": _sha256(vehicle_info_path),
        "outer_skin_m": values,
        "outer_skin_length_m": outer_skin_length_m,
        "wheel_base_m": wheel_base_m,
        "front_overhang_m": front_overhang_m,
        "rear_overhang_m": rear_overhang_m,
        "carmaker_reference_to_base_link_m": rear_overhang_m,
        "vehicle_forward_extent_m": base_link_forward_extent_m,
        "vehicle_rear_extent_m": rear_overhang_m,
        "frame_id": "base_link",
    }


def prepare_inputs(
    road_samples: Path,
    holdout_vehicle_state: Path,
    road_geometry_report: Path,
    physical_route_report: Path | None,
    output_dir: Path,
    *,
    centerline_source_kind: str = "rd5_samples",
    centerline_source_report: Path | None = None,
    holdout_route_progress: Path | None = None,
    physical_drivability_report: Path | None = None,
    route_length_m: float = ROUTE_LENGTH_M,
    endpoint_inset_m: float = 0.0,
    end_endpoint_inset_m: float | None = None,
    longitudinal_endpoint_contract: dict[str, Any] | None = None,
) -> dict[str, Any]:
    if output_dir.exists():
        raise FileExistsError(f"refusing to replace prepared inputs: {output_dir}")
    if route_length_m <= 0.0:
        raise ValueError("route length must be positive")
    if end_endpoint_inset_m is None:
        end_endpoint_inset_m = endpoint_inset_m
    if (
        endpoint_inset_m < 0.0
        or end_endpoint_inset_m < 0.0
        or endpoint_inset_m + end_endpoint_inset_m >= route_length_m
    ):
        raise ValueError("endpoint insets must leave a positive route interval")
    if longitudinal_endpoint_contract is not None:
        forward_extent_m = float(
            longitudinal_endpoint_contract["vehicle_forward_extent_m"]
        )
        minimum_margin_m = float(longitudinal_endpoint_contract["minimum_margin_m"])
        if end_endpoint_inset_m + 1e-9 < forward_extent_m + minimum_margin_m:
            raise ValueError(
                "end endpoint inset does not contain the vehicle forward extent "
                "and longitudinal margin"
            )

    if centerline_source_kind not in {
        "rd5_samples",
        "validated_source_trajectory",
    }:
        raise ValueError(f"unsupported centreline source kind: {centerline_source_kind}")

    road_report = json.loads(road_geometry_report.read_text(encoding="utf-8"))
    if road_report.get("status") != "PASS":
        raise ValueError("road geometry report is not PASS")

    road_rows = _read_rows(road_samples)
    evidence_inputs: dict[str, Any] = {}
    if centerline_source_kind == "rd5_samples":
        if physical_route_report is None:
            raise ValueError("physical route report is required for RD5 samples")
        physical_report = json.loads(
            physical_route_report.read_text(encoding="utf-8")
        )
        if physical_report.get("status") != "PASS":
            raise ValueError("physical route report is not PASS")
        physical_inputs = physical_report.get("inputs", {})
        if physical_inputs.get("road_samples_csv_sha256") != _sha256(road_samples):
            raise ValueError(
                "physical route report does not bind the requested road samples"
            )
        if physical_inputs.get("pose_csv_sha256") != _sha256(
            holdout_vehicle_state
        ):
            raise ValueError(
                "physical route report does not bind the holdout trajectory"
            )
        required_road = {"fraction", "rd5_x", "rd5_y", "rd5_z"}
        if not road_rows or not required_road.issubset(road_rows[0]):
            raise ValueError("road samples do not have the expected RD5 schema")
        road_with_progress = [
            (float(row["fraction"]) * route_length_m, row) for row in road_rows
        ]
        coordinate_fields = ("rd5_x", "rd5_y", "rd5_z")
        build_role = (
            "CarMaker RD5 centreline sampled through IPGRoad; the RD5 was "
            "generated from the independent real downhill trajectory and "
            "road-surface PCD"
        )
        holdout_role = (
            "CarMaker dynamic traversal of the same RD5; checks drivability and "
            "coordinate consistency, not an independent road survey"
        )
        holdout_progress_semantics = (
            "normalised cumulative XY distance used only to select the complete "
            "dynamic traversal; holdout XYZ coordinates are not changed"
        )
        evidence_inputs["physical_route_report"] = {
            "path": str(physical_route_report.resolve()),
            "sha256": _sha256(physical_route_report),
        }
    else:
        if centerline_source_report is None:
            raise ValueError(
                "centreline source report is required for a validated source trajectory"
            )
        if holdout_route_progress is None or physical_drivability_report is None:
            raise ValueError(
                "holdout route progress and physical drivability report are required"
            )
        source_report = json.loads(
            centerline_source_report.read_text(encoding="utf-8")
        )
        if source_report.get("status") != "PASS":
            raise ValueError("centreline source report is not PASS")
        source_output = source_report.get("output", {})
        if not _reported_path_matches(source_output.get("trajectory"), road_samples):
            raise ValueError("centreline source report names a different trajectory")
        if source_output.get("trajectory_sha256") != _sha256(road_samples):
            raise ValueError("centreline source report does not bind the trajectory")
        if not _reported_path_matches(
            road_report.get("inputs", {}).get("trajectory"), road_samples
        ):
            raise ValueError("road geometry report names a different trajectory")

        physical_report = json.loads(
            physical_drivability_report.read_text(encoding="utf-8")
        )
        if physical_report.get("physical_drivability_status") != "PASS":
            raise ValueError("physical drivability report is not PASS")
        physical_inputs = physical_report.get("inputs", {})
        if not _reported_path_matches(
            physical_inputs.get("run_dir"), holdout_vehicle_state.parent
        ):
            raise ValueError("physical drivability report names a different run")
        if physical_inputs.get("vehicle_state_csv_sha256") != _sha256(
            holdout_vehicle_state
        ):
            raise ValueError(
                "physical drivability report does not bind the holdout trajectory"
            )
        if physical_inputs.get("route_progress_csv_sha256") != _sha256(
            holdout_route_progress
        ):
            raise ValueError(
                "physical drivability report does not bind holdout route progress"
            )

        required_road = {
            "source_progress_m",
            "x_enu_m",
            "y_enu_m",
            "z_enu_m",
        }
        if not road_rows or not required_road.issubset(road_rows[0]):
            raise ValueError(
                "road samples do not have the validated source trajectory schema"
            )
        road_with_progress = [
            (float(row["source_progress_m"]), row) for row in road_rows
        ]
        if any(
            current[0] <= previous[0]
            for previous, current in zip(road_with_progress, road_with_progress[1:])
        ):
            raise ValueError("source trajectory progress must be strictly increasing")
        if not math.isclose(
            road_with_progress[-1][0], route_length_m, abs_tol=0.05
        ):
            raise ValueError(
                "route length does not match the validated source trajectory: "
                f"{route_length_m:.6f} m != {road_with_progress[-1][0]:.6f} m"
            )
        coordinate_fields = ("x_enu_m", "y_enu_m", "z_enu_m")
        build_role = (
            "Dense road-surface trajectory independently extracted from the real "
            "downhill PCD and then independently reproduced by the CarMaker RD5"
        )
        holdout_role = (
            "Full dynamic CarMaker traversal whose RoadEval evidence proves the "
            "same RD5 is continuously driveable"
        )
        holdout_progress_semantics = (
            "authoritative CarMaker distance is linearly normalised only as a "
            "time-cutoff coordinate; holdout XYZ coordinates are not changed"
        )
        evidence_inputs.update(
            {
                "centerline_source_report": {
                    "path": str(centerline_source_report.resolve()),
                    "sha256": _sha256(centerline_source_report),
                },
                "holdout_route_progress": {
                    "path": str(holdout_route_progress.resolve()),
                    "sha256": _sha256(holdout_route_progress),
                },
                "physical_drivability_report": {
                    "path": str(physical_drivability_report.resolve()),
                    "sha256": _sha256(physical_drivability_report),
                },
            }
        )
    road_start_m = endpoint_inset_m
    road_end_m = route_length_m - end_endpoint_inset_m
    selected_road = [
        (progress, row)
        for progress, row in road_with_progress
        if road_start_m - 1e-9 <= progress <= road_end_m + 1e-9
    ]
    if len(selected_road) < 2:
        raise ValueError("endpoint inset leaves fewer than two road samples")
    selected_start_m = selected_road[0][0]
    selected_end_m = selected_road[-1][0]
    effective_route_length_m = selected_end_m - selected_start_m
    if effective_route_length_m <= 0.0:
        raise ValueError("selected road interval has no length")

    build_vehicle_rows = []
    build_progress_rows = []
    for source_progress, row in selected_road:
        stamp = source_progress - selected_start_m
        x_field, y_field, z_field = coordinate_fields
        build_vehicle_rows.append(
            {
                "stamp": f"{stamp:.9f}",
                "x": row[x_field],
                "y": row[y_field],
                "z": row[z_field],
                "roll": "0",
                "pitch": "0",
                "yaw": "0",
            }
        )
        build_progress_rows.append(
            {
                "sim_time": f"{stamp:.9f}",
                "road_s": f"{stamp:.9f}",
                "lateral_t": "0",
                "distance": f"{stamp:.9f}",
                "speed": "1",
                "on_road": "1",
                "roadeval_ok": "1",
                "link_s": f"{stamp:.9f}",
                "link_t": "0",
            }
        )

    holdout_rows = _read_rows(holdout_vehicle_state)
    required_holdout = {"stamp", "x", "y", "z"}
    if len(holdout_rows) < 2 or not required_holdout.issubset(holdout_rows[0]):
        raise ValueError("holdout vehicle state does not have the expected schema")
    full_holdout_distances = []
    full_distance = 0.0
    previous = None
    for row in holdout_rows:
        point = (float(row["x"]), float(row["y"]))
        if previous is not None:
            full_distance += math.hypot(
                point[0] - previous[0], point[1] - previous[1]
            )
        previous = point
        full_holdout_distances.append(full_distance)
    endpoint_alignment = None
    if centerline_source_kind == "rd5_samples":
        if full_distance < route_length_m:
            raise ValueError(
                f"holdout path ends at {full_distance:.3f} m before "
                f"{route_length_m:.3f} m"
            )
        normalised_full_progress = [
            travelled / full_distance * route_length_m
            for travelled in full_holdout_distances
        ]
        selected_holdout = [
            row
            for row, progress in zip(holdout_rows, normalised_full_progress)
            if selected_start_m - 1e-9 <= progress <= selected_end_m + 1e-9
        ]
        if len(selected_holdout) < 2:
            raise ValueError("endpoint inset leaves fewer than two holdout samples")
        holdout_distances = []
        holdout_distance = 0.0
        previous = None
        for row in selected_holdout:
            point = (float(row["x"]), float(row["y"]))
            if previous is not None:
                holdout_distance += math.hypot(
                    point[0] - previous[0], point[1] - previous[1]
                )
            previous = point
            holdout_distances.append(holdout_distance)
        if holdout_distance <= 0.0:
            raise ValueError("selected holdout interval has no length")

        # Dynamic steering makes the driven path slightly longer than the centreline.
        # Progress selects the same complete physical interval; XYZ is not modified.
        holdout_progress_rows = []
        prepared_holdout_rows = []
        for row, travelled in zip(selected_holdout, holdout_distances):
            progress = travelled / holdout_distance * effective_route_length_m
            prepared_holdout_rows.append(
                {
                    name: row.get(name, "0")
                    for name in (
                        "stamp",
                        "x",
                        "y",
                        "z",
                        "roll",
                        "pitch",
                        "yaw",
                    )
                }
            )
            holdout_progress_rows.append(
                {
                    "sim_time": row["stamp"],
                    "road_s": f"{progress:.9f}",
                    "lateral_t": "0",
                    "distance": f"{progress:.9f}",
                    "speed": "0",
                    "on_road": "1",
                    "roadeval_ok": "1",
                    "link_s": f"{progress:.9f}",
                    "link_t": "0",
                }
            )
    else:
        selected_holdout = holdout_rows
        holdout_distance = full_distance
        if holdout_distance <= 0.0:
            raise ValueError("holdout path has no XY length")
        x_field, y_field, z_field = coordinate_fields
        source_start = tuple(
            float(selected_road[0][1][field]) for field in (x_field, y_field, z_field)
        )
        source_end = tuple(
            float(selected_road[-1][1][field]) for field in (x_field, y_field, z_field)
        )
        holdout_start = tuple(
            float(selected_holdout[0][field]) for field in ("x", "y", "z")
        )
        holdout_end = tuple(
            float(selected_holdout[-1][field]) for field in ("x", "y", "z")
        )
        start_xy, start_3d = _point_distance(source_start, holdout_start)
        end_xy, end_3d = _point_distance(source_end, holdout_end)
        endpoint_alignment = {
            "tolerance_m": HOLDOUT_ENDPOINT_TOLERANCE_M,
            "start_xy_m": start_xy,
            "start_3d_m": start_3d,
            "end_xy_m": end_xy,
            "end_3d_m": end_3d,
        }
        if max(start_3d, end_3d) > HOLDOUT_ENDPOINT_TOLERANCE_M:
            raise ValueError(
                "validated centreline interval and physical holdout endpoints do "
                "not describe the same traversal"
            )

        progress_rows = _read_rows(holdout_route_progress)
        required_progress = {"sim_time", "distance"}
        if len(progress_rows) < 2 or not required_progress.issubset(progress_rows[0]):
            raise ValueError("holdout route progress does not have the expected schema")
        progress_times = [float(row["sim_time"]) for row in progress_rows]
        progress_distances = [float(row["distance"]) for row in progress_rows]
        if any(
            current <= previous
            for previous, current in zip(progress_times, progress_times[1:])
        ):
            raise ValueError("holdout route-progress time must be strictly increasing")
        if any(
            current + 1e-9 < previous
            for previous, current in zip(
                progress_distances, progress_distances[1:]
            )
        ):
            raise ValueError("holdout route-progress distance must be monotonic")
        progress_span = progress_distances[-1] - progress_distances[0]
        if progress_span <= 0.0:
            raise ValueError("holdout route progress has no distance span")
        state_start_time = float(selected_holdout[0]["stamp"])
        state_end_time = float(selected_holdout[-1]["stamp"])
        if progress_times[0] < state_start_time - 1e-6:
            raise ValueError("holdout route progress begins before vehicle state")
        if progress_times[-1] > state_end_time + 1e-6:
            raise ValueError("holdout route progress ends after vehicle state")

        prepared_holdout_rows = [
            {
                name: row.get(name, "0")
                for name in ("stamp", "x", "y", "z", "roll", "pitch", "yaw")
            }
            for row in selected_holdout
        ]
        holdout_progress_rows = []
        for row, actual_distance in zip(progress_rows, progress_distances):
            progress = (
                (actual_distance - progress_distances[0])
                / progress_span
                * effective_route_length_m
            )
            holdout_progress_rows.append(
                {
                    "sim_time": row["sim_time"],
                    "road_s": f"{progress:.9f}",
                    "lateral_t": row.get("lateral_t", "0"),
                    "distance": f"{progress:.9f}",
                    "speed": row.get("speed", "0"),
                    "on_road": row.get("on_road", "1"),
                    "roadeval_ok": row.get("roadeval_ok", "1"),
                    "link_s": f"{progress:.9f}",
                    "link_t": row.get("link_t", "0"),
                }
            )

    temporary = output_dir.with_name(f".{output_dir.name}.tmp-{os.getpid()}")
    if temporary.exists():
        raise FileExistsError(f"temporary input directory already exists: {temporary}")
    temporary.mkdir(parents=True)
    vehicle_fields = ("stamp", "x", "y", "z", "roll", "pitch", "yaw")
    progress_fields = (
        "sim_time",
        "road_s",
        "lateral_t",
        "distance",
        "speed",
        "on_road",
        "roadeval_ok",
        "link_s",
        "link_t",
    )
    _write_csv(temporary / "build_vehicle_state.csv", vehicle_fields, build_vehicle_rows)
    _write_csv(temporary / "build_route_progress.csv", progress_fields, build_progress_rows)
    _write_csv(
        temporary / "holdout_vehicle_state.csv",
        vehicle_fields,
        prepared_holdout_rows,
    )
    _write_csv(
        temporary / "holdout_route_progress.csv",
        progress_fields,
        holdout_progress_rows,
    )
    provenance = {
        "format_version": 2,
        "status": "PASS",
        "centerline_source_kind": centerline_source_kind,
        "route_length_m": route_length_m,
        "endpoint_inset_m": endpoint_inset_m,
        "requested_endpoint_insets_m": {
            "start": endpoint_inset_m,
            "end": end_endpoint_inset_m,
        },
        "selected_endpoint_insets_m": {
            "start": selected_start_m,
            "end": route_length_m - selected_end_m,
        },
        "longitudinal_endpoint_contract": longitudinal_endpoint_contract,
        "selected_source_interval_m": [selected_start_m, selected_end_m],
        "effective_route_length_m": effective_route_length_m,
        "build_role": build_role,
        "holdout_role": holdout_role,
        "holdout_progress_semantics": holdout_progress_semantics,
        "holdout_endpoint_alignment": endpoint_alignment,
        "inputs": {
            "road_samples": {
                "path": str(road_samples.resolve()),
                "sha256": _sha256(road_samples),
            },
            "holdout_vehicle_state": {
                "path": str(holdout_vehicle_state.resolve()),
                "sha256": _sha256(holdout_vehicle_state),
            },
            "road_geometry_report": {
                "path": str(road_geometry_report.resolve()),
                "sha256": _sha256(road_geometry_report),
            },
            **evidence_inputs,
        },
        "prepared": {
            "build_rows": len(build_vehicle_rows),
            "holdout_rows": len(prepared_holdout_rows),
            "holdout_progress_rows": len(holdout_progress_rows),
            "full_holdout_path_length_m": full_distance,
            "selected_holdout_path_length_m": holdout_distance,
        },
    }
    (temporary / "provenance.json").write_text(
        json.dumps(provenance, indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )
    temporary.replace(output_dir)
    return provenance


def build_tm99_course(args: argparse.Namespace) -> dict[str, Any]:
    if args.longitudinal_endpoint_margin_m < 0.0:
        raise ValueError("longitudinal endpoint margin must be non-negative")
    source_testrun = args.source_testrun.resolve()
    vehicle_contract = load_carmaker_vehicle_longitudinal_contract(
        source_testrun, args.vehicle_info.resolve()
    )
    vehicle_contract["minimum_margin_m"] = args.longitudinal_endpoint_margin_m
    road_file = args.road_file.resolve()
    if args.centerline_source_kind == "validated_source_trajectory":
        road_report = json.loads(
            args.road_geometry_report.read_text(encoding="utf-8")
        )
        if not _reported_path_matches(
            road_report.get("inputs", {}).get("rd5"), road_file
        ):
            raise ValueError("road geometry report names a different CarMaker road")
    minimum_end_inset_m = (
        vehicle_contract["vehicle_forward_extent_m"]
        + vehicle_contract["minimum_margin_m"]
    )
    configured_end_inset_m = (
        args.endpoint_inset_m
        if args.end_endpoint_inset_m is None
        else args.end_endpoint_inset_m
    )
    requested_end_inset_m = max(configured_end_inset_m, minimum_end_inset_m)
    provenance = prepare_inputs(
        args.road_samples.resolve(),
        args.holdout_vehicle_state.resolve(),
        args.road_geometry_report.resolve(),
        (
            args.physical_route_report.resolve()
            if args.physical_route_report is not None
            else None
        ),
        args.prepared_inputs.resolve(),
        centerline_source_kind=args.centerline_source_kind,
        centerline_source_report=(
            args.centerline_source_report.resolve()
            if args.centerline_source_report is not None
            else None
        ),
        holdout_route_progress=(
            args.holdout_route_progress.resolve()
            if args.holdout_route_progress is not None
            else None
        ),
        physical_drivability_report=(
            args.physical_drivability_report.resolve()
            if args.physical_drivability_report is not None
            else None
        ),
        route_length_m=args.route_length_m,
        endpoint_inset_m=args.endpoint_inset_m,
        end_endpoint_inset_m=requested_end_inset_m,
        longitudinal_endpoint_contract=vehicle_contract,
    )
    prepared = args.prepared_inputs.resolve()
    map_path = args.map_path.resolve()
    preview = args.preview.resolve()
    output = args.output.resolve()
    extents = prepared / "road_extents.csv"

    config = CourseBuildConfig(
        route_id=args.course_route_id,
        map_id=MAP_ID,
        version=args.version,
        carmaker_route_length_m=provenance["effective_route_length_m"],
        left_offset_m=1.5,
        right_offset_m=1.5,
        road_edge_margin_m=0.2,
        vehicle_width_m=1.801,
        minimum_footprint_margin_m=0.2,
        require_roadeval_boundaries=False,
        max_speed_mps=5.0,
        max_lateral_accel_mps2=1.5,
        max_accel_mps2=0.8,
        max_decel_mps2=-1.5,
        holdout_alignment_method=(
            "local_path_projection"
            if args.centerline_source_kind == "validated_source_trajectory"
            else "normalized_arc_length"
        ),
    )
    build_asset(
        prepared / "build_vehicle_state.csv",
        prepared / "build_route_progress.csv",
        prepared / "holdout_vehicle_state.csv",
        prepared / "holdout_route_progress.csv",
        source_testrun,
        map_path,
        preview,
        config,
    )

    road_eval = subprocess.run(
        [
            "/bin/bash",
            str(args.roadeval_script.resolve()),
            str(road_file),
            str(preview / "course.csv"),
            str(extents),
        ],
        cwd=str(WORKSPACE),
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        check=False,
    )
    (prepared / "roadeval_preview_output.txt").write_text(
        road_eval.stdout, encoding="utf-8"
    )
    if road_eval.returncode != 0:
        raise RuntimeError(
            f"RoadEval validation failed with exit {road_eval.returncode}:\n"
            f"{road_eval.stdout}"
        )

    manifest = build_asset(
        prepared / "build_vehicle_state.csv",
        prepared / "build_route_progress.csv",
        prepared / "holdout_vehicle_state.csv",
        prepared / "holdout_route_progress.csv",
        source_testrun,
        map_path,
        output,
        replace(config, require_roadeval_boundaries=True),
        road_file,
        extents,
    )
    course_provenance = output / "input_provenance.json"
    shutil.copyfile(prepared / "provenance.json", course_provenance)
    manifest["source"]["tm99_input_provenance_sha256"] = sha256_file(
        course_provenance
    )
    manifest["assets"][course_provenance.name] = {
        "sha256": sha256_file(course_provenance)
    }
    if args.centerline_source_kind == "validated_source_trajectory":
        manifest["validation"]["proof_scope"] = (
            "The dense centreline is bound to the downhill-PCD road-surface "
            "extraction, independently reproduced by the RD5, and checked against "
            "a complete physical CarMaker traversal. This proves full-route "
            "drivability and coordinate consistency, not surveyed curb polygons."
        )
    else:
        manifest["validation"]["proof_scope"] = (
            "The centreline is bound to the real-downhill-derived RD5 and the "
            "holdout is a dynamic traversal of that RD5. This proves prototype "
            "drivability and coordinate consistency, not surveyed road boundaries."
        )
    selected_end_inset_m = provenance["selected_endpoint_insets_m"]["end"]
    longitudinal_margin_m = (
        selected_end_inset_m - vehicle_contract["vehicle_forward_extent_m"]
    )
    longitudinal_check = (
        longitudinal_margin_m + 1e-9 >= vehicle_contract["minimum_margin_m"]
    )
    manifest["geometry"].update(
        {
            "route_start_inset_m": provenance["selected_endpoint_insets_m"]["start"],
            "route_end_inset_m": selected_end_inset_m,
            "vehicle_forward_extent_m": vehicle_contract["vehicle_forward_extent_m"],
            "longitudinal_endpoint_margin_m": longitudinal_margin_m,
            "longitudinal_endpoint_semantics": (
                "the complete CarMaker Vehicle.OuterSkin remains inside the finite "
                "road at the fixed-course endpoint"
            ),
        }
    )
    manifest["validation"]["checks"][
        "longitudinal_endpoint_footprint_margin"
    ] = longitudinal_check
    manifest["validation"]["metrics"][
        "longitudinal_endpoint_footprint_margin_m"
    ] = longitudinal_margin_m
    if not longitudinal_check:
        manifest["validation"]["status"] = "FAIL"
    manifest["limitations"].append(
        "The 3.5 m lane width is provisional; the functional corridor is conservatively capped at 3.0 m."
    )
    if args.centerline_source_kind == "rd5_samples":
        manifest["limitations"].append(
            "The dynamic holdout uses the same RD5 and is not an independent real-world road survey."
        )
    else:
        manifest["limitations"].append(
            "The centreline originates from the independent downhill PCD; it is not a surveyed lane marking or curb polygon."
        )
    (output / "manifest.json").write_text(
        json.dumps(manifest, indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )
    loaded, _ = load_course_asset(output)
    validate_course_map_contract(loaded, map_path)
    return {
        "status": "PASS",
        "course": str(output),
        "map": str(map_path),
        "road": str(road_file),
        "prepared_inputs": str(prepared),
        "input_provenance": provenance,
        "validation": manifest["validation"],
        "road_eval_output": road_eval.stdout,
    }


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--road-samples", type=Path, required=True)
    parser.add_argument("--holdout-vehicle-state", type=Path, required=True)
    parser.add_argument("--road-geometry-report", type=Path, required=True)
    parser.add_argument("--physical-route-report", type=Path)
    parser.add_argument(
        "--centerline-source-kind",
        choices=("rd5_samples", "validated_source_trajectory"),
        default="rd5_samples",
    )
    parser.add_argument("--centerline-source-report", type=Path)
    parser.add_argument("--holdout-route-progress", type=Path)
    parser.add_argument("--physical-drivability-report", type=Path)
    parser.add_argument("--source-testrun", type=Path, required=True)
    parser.add_argument("--road-file", type=Path, required=True)
    parser.add_argument("--map-path", type=Path, required=True)
    parser.add_argument(
        "--vehicle-info",
        type=Path,
        default=DEFAULT_VEHICLE_INFO,
        help="planner base_link vehicle geometry bound against CarMaker OuterSkin",
    )
    parser.add_argument("--prepared-inputs", type=Path, required=True)
    parser.add_argument("--preview", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument(
        "--roadeval-script",
        type=Path,
        default=WORKSPACE / "SimProject_TianmenRace/tools/validate_fixed_course_roadeval.sh",
    )
    parser.add_argument("--route-length-m", type=float, default=ROUTE_LENGTH_M)
    parser.add_argument("--endpoint-inset-m", type=float, default=1.0)
    parser.add_argument(
        "--end-endpoint-inset-m",
        type=float,
        help=(
            "explicit centreline end cap; defaults to the larger of the start "
            "inset and the complete-vehicle longitudinal safety requirement"
        ),
    )
    parser.add_argument(
        "--longitudinal-endpoint-margin-m",
        type=float,
        default=LONGITUDINAL_ENDPOINT_MARGIN_M,
        help=(
            "minimum road remaining beyond the actual CarMaker vehicle forward "
            "outer skin at the fixed-course endpoint"
        ),
    )
    parser.add_argument(
        "--version", default="tm99_downhill_0750_1500_v84_official_uphill_v1"
    )
    parser.add_argument(
        "--course-route-id", default="tm99_downhill_0750_1500"
    )
    parser.add_argument("--report", type=Path, required=True)
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    result = build_tm99_course(args)
    args.report.parent.mkdir(parents=True, exist_ok=True)
    args.report.write_text(
        json.dumps(result, indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )
    print(json.dumps(result["validation"], indent=2, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
