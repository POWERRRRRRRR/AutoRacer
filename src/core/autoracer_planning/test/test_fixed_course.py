import csv
from dataclasses import replace
import json
import math
from pathlib import Path

import pytest

from autoracer_planning.fixed_course import (
    CourseBuildConfig,
    CourseSample,
    RoadExtentSample,
    _accelerations,
    apply_road_extents,
    build_asset,
    center_course_in_road_corridor,
    curvature_speed_envelope,
    holdout_errors,
    load_course_asset,
    load_course_csv,
    load_progress_states,
    sha256_file,
    validate_course_map_contract,
    write_course_csv,
)


def test_curvature_speed_envelope_uses_spatial_vehicle_window():
    envelope = curvature_speed_envelope(
        [0.01, -0.20, 0.0, 0.15, 0.01],
        [0.0, 0.5, 1.0, 1.5, 2.0],
        1.0,
    )

    assert envelope == pytest.approx([0.20, 0.20, 0.20, 0.15, 0.15])


def test_acceleration_is_assigned_to_outgoing_segment_at_speed_valley():
    points = [(0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (2.0, 0.0, 0.0)]

    accelerations = _accelerations(points, [2.0, 1.0, 2.0])

    assert accelerations == pytest.approx([-1.5, 1.5, 0.0])


def _course_sample(s, x, y):
    return CourseSample(
        s=s,
        x=x,
        y=y,
        z=0.0,
        yaw=0.0,
        curvature=0.0,
        left_offset=1.0,
        right_offset=1.0,
        target_velocity=1.0,
        target_acceleration=0.0,
    )


def _write_fixed_route_asset(path: Path) -> dict:
    path.mkdir()
    samples = [
        replace(_course_sample(0.0, 0.0, 0.0), target_velocity=0.5),
        replace(_course_sample(1.0, 1.0, 0.0), target_velocity=0.0),
    ]
    course_path = path / "course.csv"
    write_course_csv(course_path, samples)
    manifest = {
        "schema_version": 2,
        "map_id": "test_map",
        "map": {"id": "test_map"},
        "frame_id": "map",
        "speed_profile": {"max_speed_mps": 1.0},
        "validation": {
            "status": "PASS",
            "runtime_contract": "fixed_route_v1",
            "checks": {
                "finite": True,
                "s_strictly_increasing": True,
                "positive_offsets": True,
                "speed_bounded": True,
                "terminal_stop": True,
            },
        },
        "assets": {
            "course.csv": {
                "rows": len(samples),
                "sha256": sha256_file(course_path),
            }
        },
    }
    (path / "manifest.json").write_text(json.dumps(manifest), encoding="ascii")
    return manifest


def test_fixed_route_runtime_contract_is_explicit_and_fail_closed(tmp_path):
    asset_path = tmp_path / "fixed_route"
    manifest = _write_fixed_route_asset(asset_path)

    loaded_manifest, samples = load_course_asset(asset_path)
    assert loaded_manifest["validation"]["runtime_contract"] == "fixed_route_v1"
    assert samples[-1].target_velocity == 0.0

    manifest["validation"]["runtime_contract"] = "unknown_v1"
    (asset_path / "manifest.json").write_text(
        json.dumps(manifest), encoding="ascii"
    )
    with pytest.raises(ValueError, match="unknown course runtime contract"):
        load_course_asset(asset_path)

    manifest["validation"]["runtime_contract"] = "fixed_route_v1"
    samples[-1] = replace(samples[-1], target_velocity=0.5)
    write_course_csv(asset_path / "course.csv", samples)
    manifest["assets"]["course.csv"]["sha256"] = sha256_file(
        asset_path / "course.csv"
    )
    (asset_path / "manifest.json").write_text(
        json.dumps(manifest), encoding="ascii"
    )
    with pytest.raises(ValueError, match="terminate at zero velocity"):
        load_course_asset(asset_path)


def test_local_holdout_projection_removes_only_longitudinal_phase_error():
    points = [
        (
            index * 0.5,
            0.5 * math.sin(2.0 * math.pi * index * 0.5 / 5.0)
            if index * 0.5 <= 50.0
            else 0.0,
        )
        for index in range(201)
    ]
    distances = [0.0]
    for previous, current in zip(points, points[1:]):
        distances.append(
            distances[-1]
            + math.hypot(current[0] - previous[0], current[1] - previous[1])
        )
    course = [
        _course_sample(distance, point[0], point[1])
        for distance, point in zip(distances, points)
    ]
    holdout = [(index * 0.5, 0.0, 0.0) for index in range(201)]

    normalized = holdout_errors(course, holdout)
    projected = holdout_errors(
        course,
        holdout,
        alignment_method="local_path_projection",
        projection_window_m=10.0,
        projection_sample_interval_m=0.25,
    )

    assert max(normalized) > 1.0
    assert max(projected) <= 0.5 + 1e-9


def test_road_extents_create_conservative_functional_boundaries():
    samples = [
        CourseSample(
            s=float(index),
            x=float(index),
            y=0.0,
            z=0.0,
            yaw=0.0,
            curvature=0.0,
            left_offset=1.8,
            right_offset=1.8,
            target_velocity=1.0,
            target_acceleration=0.0,
        )
        for index in range(2)
    ]
    extents = [
        RoadExtentSample(
            index, float(index), float(index), 0.0, 0.0, True, 1.4, 1.65
        )
        for index in range(2)
    ]

    with pytest.raises(ValueError, match="vehicle width"):
        apply_road_extents(samples, extents, CourseBuildConfig())
    bounded, metrics = apply_road_extents(samples, extents, CourseBuildConfig(vehicle_width_m=1.801))

    assert bounded[0].left_offset == pytest.approx(1.2)
    assert bounded[0].right_offset == pytest.approx(1.45)
    assert metrics["road_eval_minimum_outward_clearance_m"] == pytest.approx(0.2)
    assert metrics["vehicle_footprint_minimum_margin_m"] == pytest.approx(0.2995)


def test_road_corridor_centering_moves_away_from_narrow_edge_without_inventing_width():
    samples = [_course_sample(float(index), float(index), 0.0) for index in range(5)]
    extents = [
        RoadExtentSample(
            index=index,
            s=float(index),
            x=float(index),
            y=0.0,
            yaw=0.0,
            center_on_road=True,
            left_road_extent=3.0,
            right_road_extent=1.4,
        )
        for index in range(5)
    ]
    config = replace(
        CourseBuildConfig(vehicle_width_m=1.801),
        road_corridor_centering_max_shift_m=0.2,
        road_corridor_centering_smoothing_radius=0,
        road_corridor_centering_max_step_m=0.2,
    )

    centered, centered_extents, metrics = center_course_in_road_corridor(
        samples, extents, config
    )

    assert [sample.x for sample in centered] == pytest.approx(range(5))
    assert [sample.y for sample in centered] == pytest.approx([0.2] * 5)
    assert [extent.left_road_extent for extent in centered_extents] == pytest.approx(
        [2.8] * 5
    )
    assert [extent.right_road_extent for extent in centered_extents] == pytest.approx(
        [1.6] * 5
    )
    assert metrics["road_corridor_centering_max_abs_shift_m"] == pytest.approx(0.2)


def test_road_corridor_centering_is_byte_semantics_noop_when_disabled():
    samples = [_course_sample(float(index), float(index), 0.0) for index in range(2)]
    extents = [
        RoadExtentSample(index, float(index), float(index), 0.0, 0.0, True, 3.0, 1.4)
        for index in range(2)
    ]

    centered, centered_extents, metrics = center_course_in_road_corridor(
        samples, extents, CourseBuildConfig()
    )

    assert centered == samples
    assert centered_extents == extents
    assert metrics["road_corridor_centering_enabled"] == 0.0


def _write_vehicle_state(path: Path, lateral_offset: float):
    with path.open("w", encoding="ascii", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(("stamp", "x", "y", "z", "roll", "pitch", "yaw"))
        for index in range(121):
            x = index * 0.1
            writer.writerow((index * 0.1, x, lateral_offset, 0.3, 0.0, 0.0, 0.0))


def _write_progress(path: Path):
    with path.open("w", encoding="ascii", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(
            (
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
        )
        for index in range(13):
            writer.writerow((index, index, 0.0, index, 1.0, 1, 1, index, 0.0))


def test_recording_and_archive_progress_have_one_clock(tmp_path):
    path = tmp_path / "progress.csv"
    _write_progress(path)
    archived = load_progress_states(path)
    rows = path.read_text().replace("sim_time", "stamp").replace("roadeval_ok", "boundary_ok")
    path.write_text(rows)
    assert load_progress_states(path) == archived
    for header in ("stamp,sim_time", "sim_time", "stamp,stamp"):
        path.write_text(rows.replace("stamp", header))
        with pytest.raises(ValueError, match="route progress"):
            load_progress_states(path)


def test_build_asset_uses_continuous_gt_and_independent_holdout(tmp_path):
    build_dir = tmp_path / "build"
    holdout_dir = tmp_path / "holdout"
    build_dir.mkdir()
    holdout_dir.mkdir()
    build_vehicle = build_dir / "vehicle_state.csv"
    build_progress = build_dir / "route_progress.csv"
    holdout_vehicle = holdout_dir / "vehicle_state.csv"
    holdout_progress = holdout_dir / "route_progress.csv"
    _write_vehicle_state(build_vehicle, 0.0)
    _write_progress(build_progress)
    _write_vehicle_state(holdout_vehicle, 0.1)
    _write_progress(holdout_progress)
    testrun = tmp_path / "TestRun"
    testrun.write_text("route 271\n", encoding="ascii")
    map_path = tmp_path / "test_map"
    map_path.mkdir()
    for filename in (
        "input_contract.json",
        "pointcloud_map_metadata.yaml",
        "map_projector_info.yaml",
    ):
        (map_path / filename).write_text(filename + "\n", encoding="ascii")
    tile = map_path / "pointcloud_map_x0_y0.pcd"
    tile.write_bytes(b"pcd\n")
    release = {
        "status": "PASS",
        "tiled_map": {
            "tile_count": 1,
            "metadata": {
                "path": "pointcloud_map_metadata.yaml",
                "size_bytes": (map_path / "pointcloud_map_metadata.yaml").stat().st_size,
                "sha256": sha256_file(map_path / "pointcloud_map_metadata.yaml"),
            },
            "tiles": [
                {
                    "path": tile.name,
                    "size_bytes": tile.stat().st_size,
                    "sha256": sha256_file(tile),
                }
            ],
        },
    }
    (map_path / "release_manifest.json").write_text(
        json.dumps(release), encoding="ascii"
    )
    config = CourseBuildConfig(
        map_id="test_map",
        route_id="test_route",
        route_length_m=10.0,
        vehicle_width_m=1.801,
        sample_interval_m=0.5,
        max_smoothing_offset_m=0.01,
        holdout_p95_limit_m=0.2,
        holdout_max_limit_m=0.2,
        require_road_boundaries=False,
    )
    preview = tmp_path / "course_preview"
    for bad in (
        replace(config, route_id=""),
        replace(config, route_length_m=0),
        replace(config, route_length_m=math.nan),
        replace(config, vehicle_width_m=0),
        replace(config, vehicle_width_m=math.nan),
        replace(config, boundary_contract="unsupported"),
        replace(config, require_road_boundaries=True),
    ):
        with pytest.raises(ValueError):
            build_asset(build_vehicle, build_progress, holdout_vehicle, holdout_progress,
                        testrun, map_path, preview, bad)
        assert not preview.exists()
    build_asset(
        build_vehicle,
        build_progress,
        holdout_vehicle,
        holdout_progress,
        testrun,
        map_path,
        preview,
        config,
    )
    preview_manifest, preview_samples = load_course_asset(preview)
    assert preview_manifest["validation"]["runtime_contract"] == "fixed_route_v1"
    assert "road_extents.csv" not in preview_manifest["assets"]
    assert "road_eval_evidence" not in preview_manifest["geometry"]
    assert preview_manifest["geometry"]["route_length_m"] == 10.0
    assert "carmaker_route_length_m" not in preview_manifest["geometry"]
    assert (
        "road_eval_functional_corridor"
        not in preview_manifest["validation"]["checks"]
    )
    road_file = tmp_path / "road.rd5"
    road_file.write_text("synthetic road\n", encoding="ascii")
    road_extents = tmp_path / "road_extents.csv"
    with road_extents.open("w", encoding="ascii", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(
            (
                "index",
                "s",
                "x",
                "y",
                "yaw",
                "center_on_road",
                "left_road_extent",
                "right_road_extent",
            )
        )
        for index, sample in enumerate(preview_samples):
            writer.writerow(
                (index, sample.s, sample.x, sample.y, sample.yaw, 1, 2.0, 2.0)
            )

    output = tmp_path / "course"
    manifest = build_asset(
        build_vehicle,
        build_progress,
        holdout_vehicle,
        holdout_progress,
        testrun,
        map_path,
        output,
        replace(config, require_road_boundaries=True),
        road_file,
        road_extents,
    )
    loaded_manifest, samples = load_course_asset(output)

    assert manifest["validation"]["status"] == "PASS"
    assert loaded_manifest["validation"]["runtime_contract"] == "fixed_route_v1"
    assert loaded_manifest["geometry"]["frame_contract"] == "coordinates in the localization map"
    assert loaded_manifest["validation"]["checks"]["road_eval_functional_corridor"] is True
    validate_course_map_contract(loaded_manifest, map_path)
    assert loaded_manifest["assets"]["course.csv"]["rows"] == len(samples)
    assert abs(samples[-1].s - 10.0) < 1e-6
    assert samples[-1].target_velocity == 0.0
    assert abs(samples[-1].yaw) < 1e-9
    assert manifest["validation"]["metrics"]["holdout_xy_p95_m"] < 0.11

    legacy_output = tmp_path / "previous_format"
    legacy = replace(config, require_road_boundaries=True,
                     boundary_contract="carmaker_road_eval_v1",
                     frame_contract="recorded frame", road_evidence="verified source")
    build_asset(build_vehicle, build_progress, holdout_vehicle, holdout_progress,
                testrun, map_path, legacy_output, legacy, road_file, road_extents)
    legacy_manifest, legacy_samples = load_course_asset(legacy_output)
    assert legacy_samples == samples
    assert legacy_manifest["geometry"]["carmaker_route_length_m"] == 10.0
    assert legacy_manifest["geometry"]["frame_contract"] == "recorded frame"
    assert legacy_manifest["geometry"]["road_eval_evidence"] == "verified source"
    assert legacy_manifest["validation"]["runtime_contract"] == "carmaker_road_eval_v1"
    manifest_file = legacy_output / "manifest.json"
    legacy_manifest["validation"].pop("runtime_contract")
    manifest_file.write_text(json.dumps(legacy_manifest), encoding="ascii")
    assert load_course_asset(legacy_output)[1] == samples

    # A missing discriminator must never skip legacy corridor checks. The
    # same obligation applies to a new route that declares measured extents.
    for root, record in ((legacy_output, legacy_manifest), (output, manifest)):
        path = root / "manifest.json"
        record["validation"]["checks"]["road_eval_functional_corridor"] = False
        path.write_text(json.dumps(record), encoding="ascii")
        with pytest.raises(ValueError, match="validated road corridor"):
            load_course_asset(root)
        record["validation"]["checks"]["road_eval_functional_corridor"] = True
        record["assets"].pop("road_extents.csv")
        path.write_text(json.dumps(record), encoding="ascii")
        with pytest.raises(ValueError, match="validated road corridor"):
            load_course_asset(root)

    (map_path / "input_contract.json").write_text("changed\n", encoding="ascii")
    with pytest.raises(ValueError, match="input_contract.json"):
        validate_course_map_contract(loaded_manifest, map_path)

    (map_path / "input_contract.json").write_text(
        "input_contract.json\n", encoding="ascii"
    )
    tile.write_bytes(b"tampered\n")
    with pytest.raises(ValueError, match="pointcloud tile"):
        validate_course_map_contract(loaded_manifest, map_path)
