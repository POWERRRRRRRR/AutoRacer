#!/usr/bin/env python3

import argparse
import json
import math
from dataclasses import replace
from pathlib import Path
import subprocess
import sys


WORKSPACE = Path(__file__).resolve().parents[2]
PLANNING_SOURCE = WORKSPACE / "autoracer_hooke/src/core/autoracer_planning"
sys.path.insert(0, str(PLANNING_SOURCE))

from autoracer_planning.fixed_course import (  # noqa: E402
    CourseBuildConfig,
    apply_road_extents,
    build_asset,
    cumulative_distances,
    cutoff_time_for_distance,
    extract_continuous_path,
    holdout_errors,
    load_course_asset,
    load_progress_states,
    load_road_extents,
    load_vehicle_states,
    sha256_file,
    validate_course,
    validate_course_map_contract,
    write_course_csv,
    write_road_extents,
)


def make_config(
    route_id: int,
    map_id: str,
    version: str,
    course_distance_m: float,
    left_offset_m: float = 1.8,
    right_offset_m: float = 1.8,
    road_edge_margin_m: float = 0.2,
    startup_trim_distance_m: float = 0.5,
    max_lateral_accel_mps2: float = 0.75,
    road_corridor_centering_max_shift_m: float = 0.0,
):
    if (
        route_id <= 0
        or course_distance_m <= 0.0
        or left_offset_m <= 0.0
        or right_offset_m <= 0.0
        or road_edge_margin_m <= 0.0
        or startup_trim_distance_m < 0.0
        or max_lateral_accel_mps2 <= 0.0
        or road_corridor_centering_max_shift_m < 0.0
        or not map_id
    ):
        raise ValueError("route, map and course distance must be valid")
    return CourseBuildConfig(
        route_id=str(route_id),
        map_id=map_id,
        version=version,
        carmaker_route_length_m=course_distance_m,
        sample_interval_m=0.5,
        startup_trim_distance_m=startup_trim_distance_m,
        smoothing_radius=2,
        max_smoothing_offset_m=0.05,
        left_offset_m=left_offset_m,
        right_offset_m=right_offset_m,
        road_edge_margin_m=road_edge_margin_m,
        vehicle_width_m=1.801,
        minimum_footprint_margin_m=0.2,
        road_corridor_centering_max_shift_m=road_corridor_centering_max_shift_m,
        road_corridor_centering_smoothing_radius=20,
        road_corridor_centering_max_step_m=0.0125,
        require_roadeval_boundaries=False,
        max_speed_mps=8.3,
        max_lateral_accel_mps2=max_lateral_accel_mps2,
        max_accel_mps2=0.8,
        max_decel_mps2=-1.5,
        holdout_p95_limit_m=0.75,
        holdout_max_limit_m=1.0,
        holdout_alignment_method="local_path_projection",
        holdout_projection_window_m=10.0,
        holdout_projection_sample_interval_m=0.25,
    )


def evaluate_extent_extraction(
    road_eval_report: dict, config: CourseBuildConfig, extents_exist: bool
) -> tuple[float, float, bool]:
    left_extent_m = float(
        road_eval_report.get("minimum_left_road_extent_m", -math.inf)
    )
    right_extent_m = float(
        road_eval_report.get("minimum_right_road_extent_m", -math.inf)
    )
    physical_margin_m = min(left_extent_m, right_extent_m) - 0.5 * config.vehicle_width_m
    required_physical_margin_m = (
        config.minimum_footprint_margin_m + config.road_edge_margin_m
    )
    # With centering disabled, the preview is the final geometry and must
    # already satisfy the full physical margin.  With centering enabled, this
    # gate only establishes that RoadEval returned usable bounds and that the
    # configured bounded shift could repair each deficient side.  The exact
    # per-row joint feasibility is enforced by center_course_in_road_corridor,
    # and the serialized result is evaluated by RoadEval again before publish.
    recoverable_margin_m = (
        physical_margin_m + config.road_corridor_centering_max_shift_m
    )
    safe = (
        int(road_eval_report.get("failed_center_points", 1)) == 0
        and math.isfinite(left_extent_m)
        and math.isfinite(right_extent_m)
        and left_extent_m > 0.0
        and right_extent_m > 0.0
        and recoverable_margin_m >= required_physical_margin_m - 1e-6
        and extents_exist
    )
    return physical_margin_m, required_physical_margin_m, safe


def materialize_profile_derivation(course_dir: Path, manifest: dict, config: CourseBuildConfig):
    course_path = course_dir / "course.csv"
    profile_path = course_dir / "profile_derivation.json"
    manifest_path = course_dir / "manifest.json"
    if profile_path.exists():
        raise FileExistsError(f"profile derivation already exists: {profile_path}")
    metrics = manifest["validation"]["metrics"]
    payload = {
        "schema_version": 2,
        "status": "PASS",
        "mode": "construction_trajectory_curvature_profile",
        "source": manifest["source"],
        "derived": {"path": "course.csv", "sha256": sha256_file(course_path)},
        "row_count": manifest["assets"]["course.csv"]["rows"],
        "geometry_generated_once": True,
        "max_speed_mps": config.max_speed_mps,
        "max_lateral_accel_mps2": metrics["lateral_accel_max_mps2"],
        "max_accel_mps2": metrics["target_acceleration_max_mps2"],
        "max_decel_mps2": metrics["target_acceleration_min_mps2"],
        "terminal_stop": manifest["validation"]["checks"]["terminal_stop"],
    }
    profile_path.write_text(
        json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )
    manifest["assets"]["profile_derivation.json"] = {
        "sha256": sha256_file(profile_path)
    }
    manifest_path.write_text(
        json.dumps(manifest, indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )
    return payload


def run_roadeval(
    roadeval_script: Path,
    road_file: Path,
    course_path: Path,
    extents_path: Path,
    log_path: Path,
) -> tuple[subprocess.CompletedProcess[str], dict]:
    """Run the authoritative CarMaker road query and preserve its full output."""
    result = subprocess.run(
        [
            "/bin/bash",
            str(roadeval_script.resolve()),
            str(road_file.resolve()),
            str(course_path.resolve()),
            str(extents_path.resolve()),
        ],
        cwd=str(WORKSPACE),
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        check=False,
    )
    log_path.parent.mkdir(parents=True, exist_ok=True)
    log_path.write_text(result.stdout, encoding="utf-8")
    try:
        report = json.loads(result.stdout)
    except json.JSONDecodeError as error:
        raise RuntimeError(f"RoadEval emitted invalid JSON:\n{result.stdout}") from error
    return result, report


def rebind_final_roadeval(
    course_dir: Path,
    final_extents_path: Path,
    preview_extents_path: Path,
    build_route_progress: Path,
    holdout_vehicle_state: Path,
    holdout_route_progress: Path,
    config: CourseBuildConfig,
) -> dict:
    """Bind functional offsets and validation to the *moved* course geometry.

    The first RoadEval pass is allowed to fail only because it still sees the
    provisional functional offsets.  Its measured extents are nevertheless
    authoritative for the final serialized x/y/yaw.  This function applies
    those extents, recomputes the independent checks, and updates all hashes.
    """
    manifest, samples = load_course_asset(course_dir)
    extents = load_road_extents(final_extents_path)
    samples, road_metrics = apply_road_extents(samples, extents, config)

    build_progress = load_progress_states(build_route_progress)
    holdout_progress = load_progress_states(holdout_route_progress)
    holdout_states = load_vehicle_states(holdout_vehicle_state)
    build_cutoff = cutoff_time_for_distance(
        build_progress, config.carmaker_route_length_m
    )
    holdout_cutoff = cutoff_time_for_distance(
        holdout_progress, config.carmaker_route_length_m
    )
    holdout_start = cutoff_time_for_distance(
        holdout_progress, config.startup_trim_distance_m
    )
    holdout_path = extract_continuous_path(
        holdout_states,
        holdout_cutoff,
        config.min_raw_point_distance_m,
        holdout_start,
    )
    errors = holdout_errors(
        samples,
        holdout_path,
        alignment_method=config.holdout_alignment_method,
        projection_window_m=config.holdout_projection_window_m,
        projection_sample_interval_m=config.holdout_projection_sample_interval_m,
    )
    validation = validate_course(
        samples,
        errors,
        build_progress,
        build_cutoff,
        config,
        road_metrics,
    )
    # Preserve construction/centering diagnostics that are not recomputed by
    # validate_course, while making the exact final RoadEval metrics dominant.
    merged_metrics = dict(manifest["validation"]["metrics"])
    merged_metrics.update(validation["metrics"])
    merged_metrics["holdout_raw_path_length_m"] = cumulative_distances(
        holdout_path
    )[-1]
    validation["metrics"] = merged_metrics
    if validation["status"] != "PASS":
        raise ValueError(
            f"final RoadEval-bound course validation failed: {validation['checks']}"
        )

    course_path = course_dir / "course.csv"
    asset_extents_path = course_dir / "road_extents.csv"
    write_course_csv(course_path, samples)
    write_road_extents(asset_extents_path, extents)
    source = manifest["source"]
    source["road_extents_preview_sha256"] = sha256_file(preview_extents_path)
    source["road_extents_sha256"] = sha256_file(final_extents_path)
    source["road_extents_semantics"] = (
        "authoritative RoadEval of the final serialized, laterally centered course"
    )
    manifest["validation"] = validation
    manifest["assets"]["course.csv"] = {
        "sha256": sha256_file(course_path),
        "rows": len(samples),
    }
    manifest["assets"]["road_extents.csv"] = {
        "sha256": sha256_file(asset_extents_path),
        "rows": len(extents),
    }
    manifest_path = course_dir / "manifest.json"
    temporary_manifest = manifest_path.with_suffix(".json.tmp")
    temporary_manifest.write_text(
        json.dumps(manifest, indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )
    temporary_manifest.replace(manifest_path)
    return manifest


def build(args):
    map_path = args.map_path.resolve()
    config = make_config(
        args.route_id,
        map_path.name,
        args.version,
        args.course_distance_m,
        args.left_offset_m,
        args.right_offset_m,
        args.road_edge_margin_m,
        args.startup_trim_distance_m,
        args.max_lateral_accel_mps2,
        args.road_corridor_centering_max_shift_m,
    )
    preview = args.preview.resolve()
    output = args.output.resolve()
    road_extents = args.road_extents.resolve()
    centered = config.road_corridor_centering_max_shift_m > 0.0
    final_road_extents = (
        args.final_road_extents.resolve()
        if args.final_road_extents is not None
        else road_extents.with_name(f"{road_extents.stem}_final{road_extents.suffix}")
    )
    final_roadeval_log = (
        args.final_roadeval_log.resolve()
        if args.final_roadeval_log is not None
        else args.roadeval_log.resolve().with_name(
            f"{args.roadeval_log.stem}_final{args.roadeval_log.suffix}"
        )
    )
    provisional_output = (
        output.with_name(f".{output.name}.final-roadeval-provisional")
        if centered
        else output
    )
    must_be_new = [preview, output, road_extents, provisional_output]
    if centered:
        must_be_new.append(final_road_extents)
    if any(path.exists() for path in must_be_new):
        raise FileExistsError(
            "preview, output, provisional output and RoadEval extents must be new paths"
        )

    preview_manifest = build_asset(
        args.build_vehicle_state.resolve(),
        args.build_route_progress.resolve(),
        args.holdout_vehicle_state.resolve(),
        args.holdout_route_progress.resolve(),
        args.source_testrun.resolve(),
        map_path,
        preview,
        config,
    )
    road_eval, road_eval_report = run_roadeval(
        args.roadeval_script,
        args.road_file,
        preview / "course.csv",
        road_extents,
        args.roadeval_log,
    )
    physical_margin_m, required_physical_margin_m, extent_extraction_safe = (
        evaluate_extent_extraction(
            road_eval_report, config, road_extents.is_file()
        )
    )
    if road_eval.returncode != 0 and not extent_extraction_safe:
        raise RuntimeError(
            f"RoadEval failed with exit {road_eval.returncode}:\n{road_eval.stdout}"
        )

    manifest = build_asset(
        args.build_vehicle_state.resolve(),
        args.build_route_progress.resolve(),
        args.holdout_vehicle_state.resolve(),
        args.holdout_route_progress.resolve(),
        args.source_testrun.resolve(),
        map_path,
        provisional_output,
        replace(config, require_roadeval_boundaries=True),
        args.road_file.resolve(),
        road_extents,
    )
    final_road_eval_report = None
    if centered:
        # Re-measure the actual shifted x/y/yaw.  A non-zero first return is
        # admissible only when the geometry itself is safe and the failure is
        # solely due to provisional functional offsets.
        final_first, final_first_report = run_roadeval(
            args.roadeval_script,
            args.road_file,
            provisional_output / "course.csv",
            final_road_extents,
            final_roadeval_log.with_name(
                f"{final_roadeval_log.stem}_before_rebind{final_roadeval_log.suffix}"
            ),
        )
        final_physical, final_required, final_extent_safe = evaluate_extent_extraction(
            final_first_report, config, final_road_extents.is_file()
        )
        if final_first.returncode != 0 and not final_extent_safe:
            raise RuntimeError(
                "RoadEval rejected the final centered geometry before functional "
                f"offset rebinding (exit {final_first.returncode}):\n{final_first.stdout}"
            )
        manifest = rebind_final_roadeval(
            provisional_output,
            final_road_extents,
            road_extents,
            args.build_route_progress.resolve(),
            args.holdout_vehicle_state.resolve(),
            args.holdout_route_progress.resolve(),
            replace(config, require_roadeval_boundaries=True),
        )
        final_verify, final_road_eval_report = run_roadeval(
            args.roadeval_script,
            args.road_file,
            provisional_output / "course.csv",
            final_road_extents,
            final_roadeval_log,
        )
        if final_verify.returncode != 0 or final_road_eval_report.get("status") != "PASS":
            raise RuntimeError(
                "RoadEval rejected the rebound final centered course "
                f"(exit {final_verify.returncode}):\n{final_verify.stdout}"
            )
        # The verifier rewrites the same deterministic extents file.  Bind its
        # final bytes into the candidate before publishing the directory.
        manifest = rebind_final_roadeval(
            provisional_output,
            final_road_extents,
            road_extents,
            args.build_route_progress.resolve(),
            args.holdout_vehicle_state.resolve(),
            args.holdout_route_progress.resolve(),
            replace(config, require_roadeval_boundaries=True),
        )
        manifest["validation"]["final_roadeval"] = {
            **final_road_eval_report,
            "exit_code": final_verify.returncode,
            "pre_rebind_exit_code": final_first.returncode,
            "pre_rebind_extent_extraction_safe": final_extent_safe,
            "pre_rebind_physical_vehicle_margin_m": final_physical,
            "required_physical_margin_m": final_required,
        }
        (provisional_output / "manifest.json").write_text(
            json.dumps(manifest, indent=2, sort_keys=True) + "\n", encoding="utf-8"
        )
        provisional_output.replace(output)
    profile_derivation = materialize_profile_derivation(output, manifest, config)
    loaded, _ = load_course_asset(output)
    validate_course_map_contract(loaded, map_path)
    report = {
        "schema_version": 1,
        "status": "PASS",
        "scene": args.scene_label,
        "map": str(map_path),
        "course": str(output),
        "preview_validation": preview_manifest["validation"],
        "validation": manifest["validation"],
        "route_id": args.route_id,
        "course_distance_m": args.course_distance_m,
        "left_offset_m": config.left_offset_m,
        "right_offset_m": config.right_offset_m,
        "road_edge_margin_m": config.road_edge_margin_m,
        "startup_trim_distance_m": config.startup_trim_distance_m,
        "road_corridor_centering_max_shift_m": (
            config.road_corridor_centering_max_shift_m
        ),
        "road_eval_preview": {
            **road_eval_report,
            "exit_code": road_eval.returncode,
            "extent_extraction_safe": extent_extraction_safe,
            "physical_vehicle_margin_m": physical_margin_m,
            "required_physical_margin_m": required_physical_margin_m,
        },
        "road_eval_final": final_road_eval_report,
        "profile_derivation": profile_derivation,
        "frozen_profile": {
            "max_speed_mps": config.max_speed_mps,
            "max_lateral_accel_mps2": config.max_lateral_accel_mps2,
            "max_accel_mps2": config.max_accel_mps2,
            "max_decel_mps2": config.max_decel_mps2,
        },
    }
    args.report.parent.mkdir(parents=True, exist_ok=True)
    args.report.write_text(
        json.dumps(report, indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )
    return report


def main():
    parser = argparse.ArgumentParser(
        description="Build a hash-bound fixed course for a qualified cross-scene map"
    )
    parser.add_argument("--scene-label", required=True)
    parser.add_argument("--route-id", type=int, required=True)
    parser.add_argument("--course-distance-m", type=float, required=True)
    parser.add_argument("--left-offset-m", type=float, default=1.8)
    parser.add_argument("--right-offset-m", type=float, default=1.8)
    parser.add_argument("--road-edge-margin-m", type=float, default=0.2)
    parser.add_argument(
        "--startup-trim-distance-m",
        type=float,
        default=0.5,
        help=(
            "Discard the stationary sensor-warmup prefix using measured route "
            "progress before deriving the first course tangent"
        ),
    )
    parser.add_argument(
        "--max-lateral-accel-mps2",
        type=float,
        default=0.75,
        help=(
            "Curvature speed-envelope limit; geometry, longitudinal limits "
            "and the controller remain unchanged"
        ),
    )
    parser.add_argument(
        "--road-corridor-centering-max-shift-m",
        type=float,
        default=0.0,
        help=(
            "Opt-in maximum lateral shift toward the measured RoadEval corridor "
            "center; zero preserves the construction trajectory"
        ),
    )
    parser.add_argument("--version", required=True)
    parser.add_argument("--build-vehicle-state", type=Path, required=True)
    parser.add_argument("--build-route-progress", type=Path, required=True)
    parser.add_argument("--holdout-vehicle-state", type=Path, required=True)
    parser.add_argument("--holdout-route-progress", type=Path, required=True)
    parser.add_argument("--source-testrun", type=Path, required=True)
    parser.add_argument("--road-file", type=Path, required=True)
    parser.add_argument("--map-path", type=Path, required=True)
    parser.add_argument("--preview", type=Path, required=True)
    parser.add_argument("--road-extents", type=Path, required=True)
    parser.add_argument(
        "--final-road-extents",
        type=Path,
        help=(
            "RoadEval extents measured on the final centered course; required only "
            "for explicit path control, otherwise derived from --road-extents"
        ),
    )
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--report", type=Path, required=True)
    parser.add_argument("--roadeval-log", type=Path, required=True)
    parser.add_argument("--final-roadeval-log", type=Path)
    parser.add_argument(
        "--roadeval-script",
        type=Path,
        default=WORKSPACE / "SimProject_TianmenRace/tools/validate_fixed_course_roadeval.sh",
    )
    result = build(parser.parse_args())
    print(json.dumps(result["validation"], indent=2, sort_keys=True))


if __name__ == "__main__":
    main()
