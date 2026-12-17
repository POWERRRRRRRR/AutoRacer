#!/usr/bin/env python3

import math
import statistics
from bisect import bisect_left
from collections import Counter, defaultdict, deque


def diagnostic_level_uint8(value):
    """Normalize ROS DiagnosticStatus.level without accepting malformed data."""
    if isinstance(value, (bytes, bytearray)):
        if len(value) != 1:
            raise ValueError("DiagnosticStatus.level must contain exactly one byte")
        return int(value[0])
    level = int(value)
    if level < 0 or level > 255:
        raise ValueError("DiagnosticStatus.level is outside uint8 range")
    return level


def decompose_planar_error(dx, dy, reference_yaw_rad):
    """Resolve a map-frame position error into reference along/lateral axes."""
    cos_yaw = math.cos(reference_yaw_rad)
    sin_yaw = math.sin(reference_yaw_rad)
    return {
        "longitudinal_error_m": cos_yaw * dx + sin_yaw * dy,
        "lateral_error_m": -sin_yaw * dx + cos_yaw * dy,
    }


def matched_stream_coverage(input_stamps, output_stamps, tolerance_sec=0.005):
    """Score output coverage after the first output using one-to-one stamp matches.

    Inputs before the first output belong to startup/initialization and are reported
    separately instead of being mislabeled as runtime localization dropouts.
    """
    inputs = sorted(float(stamp) for stamp in input_stamps)
    outputs = sorted(float(stamp) for stamp in output_stamps)
    if not outputs:
        return {
            "active_start_policy": "first_output_stamp",
            "active_start_stamp_sec": None,
            "startup_input_count": len(inputs),
            "active_input_count": 0,
            "matched_input_count": 0,
            "unmatched_input_count": 0,
            "unmatched_output_count": 0,
            "matched_output_ratio_to_active_input": None,
            "longest_unmatched_input_run": None,
        }

    active_start = outputs[0]
    startup_inputs = [stamp for stamp in inputs if stamp < active_start - tolerance_sec]
    active_inputs = [stamp for stamp in inputs if stamp >= active_start - tolerance_sec]
    matched_flags = [False] * len(active_inputs)
    matched_outputs = [False] * len(outputs)

    output_index = 0
    for input_index, input_stamp in enumerate(active_inputs):
        while (
            output_index < len(outputs)
            and outputs[output_index] < input_stamp - tolerance_sec
        ):
            output_index += 1
        candidates = []
        for candidate in (output_index - 1, output_index, output_index + 1):
            if (
                0 <= candidate < len(outputs)
                and not matched_outputs[candidate]
                and abs(outputs[candidate] - input_stamp) <= tolerance_sec
            ):
                candidates.append(candidate)
        if not candidates:
            continue
        best = min(candidates, key=lambda index: abs(outputs[index] - input_stamp))
        matched_flags[input_index] = True
        matched_outputs[best] = True
        output_index = best + 1

    unmatched_runs = []
    current = None
    for stamp, matched in zip(active_inputs, matched_flags):
        if matched:
            if current is not None:
                unmatched_runs.append(current)
                current = None
            continue
        if current is None:
            current = {
                "start_stamp_sec": stamp,
                "end_stamp_sec": stamp,
                "duration_sec": 0.0,
                "input_count": 1,
            }
        else:
            current["end_stamp_sec"] = stamp
            current["duration_sec"] = stamp - current["start_stamp_sec"]
            current["input_count"] += 1
    if current is not None:
        unmatched_runs.append(current)

    longest_run = max(
        unmatched_runs,
        key=lambda run: (run["input_count"], run["duration_sec"]),
        default=None,
    )
    matched_count = sum(matched_flags)
    return {
        "active_start_policy": "first_output_stamp",
        "active_start_stamp_sec": active_start,
        "startup_input_count": len(startup_inputs),
        "active_input_count": len(active_inputs),
        "matched_input_count": matched_count,
        "unmatched_input_count": len(active_inputs) - matched_count,
        "unmatched_output_count": len(outputs) - sum(matched_outputs),
        "matched_output_ratio_to_active_input": (
            matched_count / len(active_inputs) if active_inputs else None
        ),
        "longest_unmatched_input_run": longest_run,
    }


def covariance_stream_summary(records, timing_summary):
    """Summarize the measurement covariance actually carried by one pose stream."""
    if not records:
        return {
            "message_count": 0,
            "frame_ids": [],
            "xy_stddev_mean_m": None,
            "xy_stddev_min_m": None,
            "xy_stddev_max_m": None,
            "z_stddev_mean_m": None,
            "yaw_stddev_mean_deg": None,
            "timing": timing_summary([]),
        }
    xy_stddev = [
        0.5
        * (
            math.sqrt(record["covariance_diagonal"][0])
            + math.sqrt(record["covariance_diagonal"][1])
        )
        for record in records
    ]
    z_stddev = [
        math.sqrt(record["covariance_diagonal"][2]) for record in records
    ]
    yaw_stddev_deg = [
        math.degrees(math.sqrt(record["covariance_diagonal"][5]))
        for record in records
    ]
    return {
        "message_count": len(records),
        "frame_ids": sorted({record["frame_id"] for record in records}),
        "xy_stddev_mean_m": statistics.fmean(xy_stddev),
        "xy_stddev_min_m": min(xy_stddev),
        "xy_stddev_max_m": max(xy_stddev),
        "z_stddev_mean_m": statistics.fmean(z_stddev),
        "yaw_stddev_mean_deg": statistics.fmean(yaw_stddev_deg),
        "timing": timing_summary([record["stamp_sec"] for record in records]),
    }


def gnss_quality_forwarding_summary(
    status_records, gnss_records, forwarding, tolerance_sec=0.05
):
    """Audit receiver solution quality for every GNSS pose and XY update.

    This is deliberately post-run accounting.  It matches the receiver-status
    stream to the GNSS pose stream by the original sensor timestamp and then
    attributes the modifier's already-classified XY outputs to that status.
    Nothing from this function is fed back into the modifier or EKF.
    """
    statuses = sorted(status_records, key=lambda record: record["stamp_sec"])
    status_stamps = [float(record["stamp_sec"]) for record in statuses]
    forwarded_stamps = Counter(
        float(stamp)
        for stamp in forwarding.get("gnss_forwarded_source_stamps", [])
    )
    input_by_quality = Counter()
    forwarded_by_quality = Counter()
    rejected_by_quality = Counter()
    unmatched_pose_count = 0
    matched_pose_count = 0
    maximum_abs_delta_sec = None
    status_fusion_used_by_quality = Counter()

    for gnss in sorted(gnss_records, key=lambda record: record["stamp_sec"]):
        stamp = float(gnss["stamp_sec"])
        insert_at = bisect_left(status_stamps, stamp)
        candidates = [
            index
            for index in (insert_at - 1, insert_at)
            if 0 <= index < len(statuses)
        ]
        if not candidates:
            quality = "MISSING_STATUS"
            unmatched_pose_count += 1
        else:
            best = min(
                candidates,
                key=lambda index: abs(status_stamps[index] - stamp),
            )
            delta = abs(status_stamps[best] - stamp)
            if delta > tolerance_sec:
                quality = "STALE_STATUS"
                unmatched_pose_count += 1
            else:
                quality = str(statuses[best]["gnss1_status"])
                matched_pose_count += 1
                maximum_abs_delta_sec = (
                    delta
                    if maximum_abs_delta_sec is None
                    else max(maximum_abs_delta_sec, delta)
                )
                if int(statuses[best].get("fusion_gnss1", 0)) != 0:
                    status_fusion_used_by_quality[quality] += 1
        input_by_quality[quality] += 1
        if forwarded_stamps[stamp] > 0:
            forwarded_stamps[stamp] -= 1
            forwarded_by_quality[quality] += 1
        else:
            rejected_by_quality[quality] += 1

    return {
        "contract": (
            "nearest source-time receiver status within the frozen tolerance; "
            "diagnostic-only and never estimator feedback"
        ),
        "tolerance_sec": float(tolerance_sec),
        "status_message_count": len(statuses),
        "gnss_pose_count": len(gnss_records),
        "matched_pose_count": matched_pose_count,
        "unmatched_pose_count": unmatched_pose_count,
        "maximum_abs_status_pose_delta_sec": maximum_abs_delta_sec,
        "input_by_quality": dict(sorted(input_by_quality.items())),
        "forwarded_xy_by_quality": dict(sorted(forwarded_by_quality.items())),
        "rejected_xy_by_quality": dict(sorted(rejected_by_quality.items())),
        "status_fusion_used_by_quality": dict(
            sorted(status_fusion_used_by_quality.items())
        ),
        "unattributed_forwarded_xy_count": sum(forwarded_stamps.values()),
    }


def modifier_forwarding_summary(raw_ndt, gnss, output):
    """Classify NDT full-pose and GNSS position-only modifier outputs.

    NDT must remain byte-for-byte identical.  In the standard position-only
    path, however, orientation is deliberately replaced by the latest NDT
    orientation and yaw covariance becomes an unobserved sentinel.  GNSS
    identity is therefore its timestamp/frame plus exact x/y and 2x2 R block.
    """

    def position_key(record):
        return record.get("position_measurement_key", record["key"])

    def position_identity_key(record):
        return record.get("position_identity_key")

    def height_identity_key(record):
        return record.get("height_identity_key")

    def heading_identity_key(record):
        return record.get("heading_identity_key")

    def classify_heading_forwarding(gnss_records, output_records):
        """Audit GNSS x/y/yaw observations independently of z/roll/pitch.

        The modifier implements H=[x,y,yaw] on the stock pose input by
        replacing z and disabling z/roll/pitch covariance.  Consequently a
        valid heading update is not a full PoseWithCovariance byte match.  A
        heading is credited only when source identity is exact, yaw remains an
        observed finite axis, its variance is not deflated, and one source is
        consumed at most once.
        """
        by_identity = defaultdict(deque)
        for index, record in enumerate(gnss_records):
            identity = heading_identity_key(record)
            if identity is not None:
                by_identity[tuple(identity)].append(index)

        consumed = set()
        forwarded_stamps = []
        output_variances = []
        source_variances = []
        for forwarded in output_records:
            identity = heading_identity_key(forwarded)
            if identity is None:
                continue
            output_variance = forwarded.get("yaw_variance")
            if output_variance is None:
                continue
            output_variance = float(output_variance)
            # The product configuration uses 1e6 for an unobserved yaw.  Keep
            # a wide semantic boundary here so verifier behavior is not tied
            # to one exact sentinel value.
            if (
                not math.isfinite(output_variance)
                or output_variance <= 0.0
                or output_variance >= 100000.0
            ):
                continue
            for candidate_index in tuple(by_identity[tuple(identity)]):
                if candidate_index in consumed:
                    continue
                source_variance = gnss_records[candidate_index].get("yaw_variance")
                if source_variance is None:
                    continue
                source_variance = float(source_variance)
                if not math.isfinite(source_variance) or source_variance <= 0.0:
                    continue
                tolerance = 1.0e-12 * max(
                    1.0, abs(source_variance), abs(output_variance)
                )
                if output_variance + tolerance < source_variance:
                    continue
                consumed.add(candidate_index)
                forwarded_stamps.append(
                    float(gnss_records[candidate_index]["stamp_sec"])
                )
                output_variances.append(output_variance)
                source_variances.append(source_variance)
                break
        return {
            "count": len(forwarded_stamps),
            "source_stamps": forwarded_stamps,
            "output_yaw_variance_min_rad2": (
                min(output_variances) if output_variances else None
            ),
            "output_yaw_variance_max_rad2": (
                max(output_variances) if output_variances else None
            ),
            "source_yaw_variance_min_rad2": (
                min(source_variances) if source_variances else None
            ),
            "source_yaw_variance_max_rad2": (
                max(source_variances) if source_variances else None
            ),
        }

    def is_height_only_output(record):
        diagonal = record.get("covariance_diagonal")
        return bool(
            diagonal
            and len(diagonal) >= 6
            and math.isfinite(float(diagonal[0]))
            and math.isfinite(float(diagonal[1]))
            and math.isfinite(float(diagonal[2]))
            and float(diagonal[0]) >= 100000.0
            and float(diagonal[1]) >= 100000.0
            and 0.0 < float(diagonal[2]) <= 3.24
        )

    def height_covariance_inflation_scale(source, forwarded):
        source_variance = source.get("height_variance")
        forwarded_variance = forwarded.get("height_variance")
        if source_variance is None or forwarded_variance is None:
            return None
        source_variance = float(source_variance)
        forwarded_variance = float(forwarded_variance)
        if (
            not math.isfinite(source_variance)
            or not math.isfinite(forwarded_variance)
            or source_variance <= 0.0
            or forwarded_variance <= 0.0
        ):
            return None
        scale = forwarded_variance / source_variance
        return scale if scale >= 1.0 - 1.0e-9 else None

    def covariance_inflation_scale(source, forwarded):
        """Return a common >=1 planar covariance scale, otherwise None.

        This deliberately accepts only a scalar inflation of the complete 2x2
        GNSS covariance.  Position, timestamp and frame identity are checked by
        the caller.  Deflation, anisotropic rewriting and creating a non-zero
        cross term from a zero source term remain unknown outputs.
        """
        source_covariance = source.get("xy_covariance_2x2")
        forwarded_covariance = forwarded.get("xy_covariance_2x2")
        if source_covariance is None or forwarded_covariance is None:
            return None
        if len(source_covariance) != 4 or len(forwarded_covariance) != 4:
            return None
        values = [*source_covariance, *forwarded_covariance]
        if not all(math.isfinite(float(value)) for value in values):
            return None
        if (
            float(source_covariance[0]) <= 0.0
            or float(source_covariance[3]) <= 0.0
            or float(forwarded_covariance[0]) <= 0.0
            or float(forwarded_covariance[3]) <= 0.0
        ):
            return None

        ratios = []
        for source_value, forwarded_value in zip(
            source_covariance, forwarded_covariance
        ):
            source_value = float(source_value)
            forwarded_value = float(forwarded_value)
            tolerance = 1.0e-12 * max(1.0, abs(source_value), abs(forwarded_value))
            if abs(source_value) <= tolerance:
                if abs(forwarded_value) > tolerance:
                    return None
                continue
            ratios.append(forwarded_value / source_value)
        if not ratios:
            return None
        scale = statistics.fmean(ratios)
        if not math.isfinite(scale) or scale < 1.0 - 1.0e-9:
            return None
        if any(
            not math.isclose(ratio, scale, rel_tol=1.0e-9, abs_tol=1.0e-12)
            for ratio in ratios
        ):
            return None
        return max(1.0, scale)

    def classify_outputs(ndt_records, gnss_records, output_records):
        ndt_remaining = Counter(record["key"] for record in ndt_records)
        gnss_by_measurement = defaultdict(deque)
        gnss_by_identity = defaultdict(deque)
        gnss_by_height_identity = defaultdict(deque)
        for index, record in enumerate(gnss_records):
            gnss_by_measurement[position_key(record)].append(index)
            identity = position_identity_key(record)
            if identity is not None:
                gnss_by_identity[tuple(identity)].append(index)
            height_identity = height_identity_key(record)
            if height_identity is not None:
                gnss_by_height_identity[tuple(height_identity)].append(index)
        consumed_gnss_xy = set()
        consumed_gnss_height = set()

        def consume_unmatched(indices, consumed):
            while indices and indices[0] in consumed:
                indices.popleft()
            if not indices:
                return None
            index = indices.popleft()
            consumed.add(index)
            return index

        ndt_count = 0
        gnss_position_count = 0
        gnss_scaled_position_count = 0
        gnss_covariance_scales = []
        gnss_forwarded_source_stamps = []
        gnss_height_count = 0
        gnss_height_covariance_scales = []
        gnss_height_forwarded_source_stamps = []
        unmatched_count = 0
        for record in output_records:
            full_key = record["key"]
            measurement_key = position_key(record)
            if ndt_remaining[full_key] > 0:
                ndt_remaining[full_key] -= 1
                ndt_count += 1
            else:
                if is_height_only_output(record):
                    identity = height_identity_key(record)
                    candidates = (
                        gnss_by_height_identity[tuple(identity)]
                        if identity is not None
                        else deque()
                    )
                    height_index = None
                    height_scale = None
                    for candidate_index in tuple(candidates):
                        if candidate_index in consumed_gnss_height:
                            continue
                        candidate_scale = height_covariance_inflation_scale(
                            gnss_records[candidate_index], record
                        )
                        if candidate_scale is not None:
                            height_index = candidate_index
                            height_scale = candidate_scale
                            break
                    if height_index is None:
                        unmatched_count += 1
                        continue
                    consumed_gnss_height.add(height_index)
                    gnss_height_count += 1
                    gnss_height_covariance_scales.append(height_scale)
                    gnss_height_forwarded_source_stamps.append(
                        float(gnss_records[height_index]["stamp_sec"])
                    )
                    continue
                exact_index = consume_unmatched(
                    gnss_by_measurement[measurement_key], consumed_gnss_xy
                )
                if exact_index is not None:
                    gnss_position_count += 1
                    gnss_forwarded_source_stamps.append(
                        float(gnss_records[exact_index]["stamp_sec"])
                    )
                    continue
                identity = position_identity_key(record)
                candidates = (
                    gnss_by_identity[tuple(identity)]
                    if identity is not None
                    else deque()
                )
                scaled_index = None
                scaled_value = None
                for candidate_index in tuple(candidates):
                    if candidate_index in consumed_gnss_xy:
                        continue
                    candidate_scale = covariance_inflation_scale(
                        gnss_records[candidate_index], record
                    )
                    if candidate_scale is not None:
                        scaled_index = candidate_index
                        scaled_value = candidate_scale
                        break
                if scaled_index is None:
                    unmatched_count += 1
                    continue
                consumed_gnss_xy.add(scaled_index)
                gnss_scaled_position_count += 1
                gnss_covariance_scales.append(scaled_value)
                gnss_forwarded_source_stamps.append(
                    float(gnss_records[scaled_index]["stamp_sec"])
                )
        return {
            "ndt": ndt_count,
            "gnss_exact_position": gnss_position_count,
            "gnss_scaled_position": gnss_scaled_position_count,
            "gnss_covariance_scales": gnss_covariance_scales,
            "gnss_forwarded_source_stamps": gnss_forwarded_source_stamps,
            "gnss_height": gnss_height_count,
            "gnss_height_covariance_scales": gnss_height_covariance_scales,
            "gnss_height_forwarded_source_stamps": (
                gnss_height_forwarded_source_stamps
            ),
            "unmatched": unmatched_count,
        }

    def outage_forwarding_attribution(
        ndt_records, classified_outputs, source_stamp_key
    ):
        """Count forwarded GNSS measurements inside a real NDT source-time gap.

        A scalar covariance increase is not sufficient evidence of holdover:
        the ordinary robust gate also inflates covariance.  This attribution
        instead proves that a forwarded GNSS source timestamp lies inside the
        observed NDT interval and farther than the configured freshness bound
        from every raw NDT timestamp.
        """
        freshness_sec = 0.35
        ndt_stamps = sorted(float(record["stamp_sec"]) for record in ndt_records)
        forwarded_stamps = classified_outputs[source_stamp_key]
        if len(ndt_stamps) < 2:
            return {
                "freshness_threshold_sec": freshness_sec,
                "count": 0,
                "first_stamp_sec": None,
                "last_stamp_sec": None,
                "maximum_nearest_ndt_delta_sec": None,
            }

        attributed = []
        for stamp in forwarded_stamps:
            if stamp <= ndt_stamps[0] or stamp >= ndt_stamps[-1]:
                continue
            index = bisect_left(ndt_stamps, stamp)
            nearest_delta = min(
                abs(stamp - ndt_stamps[index - 1]),
                abs(ndt_stamps[index] - stamp),
            )
            if nearest_delta > freshness_sec:
                attributed.append((stamp, nearest_delta))
        return {
            "freshness_threshold_sec": freshness_sec,
            "count": len(attributed),
            "first_stamp_sec": attributed[0][0] if attributed else None,
            "last_stamp_sec": attributed[-1][0] if attributed else None,
            "maximum_nearest_ndt_delta_sec": (
                max(delta for _, delta in attributed) if attributed else None
            ),
        }

    ndt_population = Counter(record["key"] for record in raw_ndt)
    gnss_population = Counter(record["key"] for record in gnss)
    output_population = Counter(record["key"] for record in output)
    classified = classify_outputs(
        raw_ndt, gnss, output
    )
    heading_classified = classify_heading_forwarding(gnss, output)
    ndt_matched = classified["ndt"]
    gnss_position_matched = classified["gnss_exact_position"]
    gnss_scaled_position_matched = classified["gnss_scaled_position"]
    gnss_height_matched = classified["gnss_height"]
    unmatched = classified["unmatched"]
    gnss_matched = sum(
        min(count, output_population[key]) for key, count in gnss_population.items()
    )
    ambiguous = sum(
        min(ndt_population[key], gnss_population[key], output_population[key])
        for key in ndt_population.keys() & gnss_population.keys()
    )
    legacy_full_pose_matched_union = sum(
        min(count, ndt_population[key] + gnss_population[key])
        for key, count in output_population.items()
    )
    first_ndt_stamp = (
        min(float(record["stamp_sec"]) for record in raw_ndt)
        if raw_ndt
        else None
    )
    last_output_stamp = (
        max(float(record["stamp_sec"]) for record in output)
        if output
        else None
    )
    active_gnss = (
        [
            record
            for record in gnss
            if float(record["stamp_sec"]) >= first_ndt_stamp - 0.005
            and (
                last_output_stamp is None
                or float(record["stamp_sec"]) <= last_output_stamp + 0.005
            )
        ]
        if first_ndt_stamp is not None
        else []
    )
    active_gnss_population = Counter(record["key"] for record in active_gnss)
    active_gnss_matched = sum(
        min(count, output_population[key])
        for key, count in active_gnss_population.items()
    )
    active_classified = classify_outputs(
        raw_ndt, active_gnss, output
    )
    active_heading_classified = classify_heading_forwarding(active_gnss, output)
    active_gnss_position_matched = active_classified["gnss_exact_position"]
    active_gnss_scaled_position_matched = active_classified[
        "gnss_scaled_position"
    ]
    outage_attribution = outage_forwarding_attribution(
        raw_ndt, active_classified, "gnss_forwarded_source_stamps"
    )
    height_outage_attribution = outage_forwarding_attribution(
        raw_ndt, active_classified, "gnss_height_forwarded_source_stamps"
    )
    startup_gnss = [
        record
        for record in gnss
        if first_ndt_stamp is None
        or float(record["stamp_sec"]) < first_ndt_stamp - 0.005
    ]
    startup_gnss_population = Counter(
        record["key"] for record in startup_gnss
    )
    terminal_gnss = [
        record
        for record in gnss
        if last_output_stamp is not None
        and float(record["stamp_sec"]) > last_output_stamp + 0.005
    ]
    startup_gnss_forwarded = sum(
        min(count, output_population[key])
        for key, count in startup_gnss_population.items()
    )
    startup_classified = classify_outputs(
        raw_ndt, startup_gnss, output
    )
    startup_gnss_position_forwarded = startup_classified[
        "gnss_exact_position"
    ]
    startup_gnss_scaled_position_forwarded = startup_classified[
        "gnss_scaled_position"
    ]
    covariance_scales = classified["gnss_covariance_scales"]
    return {
        "raw_ndt_count": len(raw_ndt),
        "gnss_input_count": len(gnss),
        "output_count": len(output),
        "output_exactly_matching_raw_ndt": ndt_matched,
        "output_exactly_matching_gnss": gnss_matched,
        "output_matching_gnss_position_measurement": gnss_position_matched,
        "output_matching_gnss_scaled_position_measurement": (
            gnss_scaled_position_matched
        ),
        "output_matching_gnss_position_total": (
            gnss_position_matched + gnss_scaled_position_matched
        ),
        # Source-time identities are exposed for diagnostic attribution only.
        # Keeping classification in this single function avoids a second,
        # subtly different GNSS-output matcher in the runtime probe.
        "gnss_forwarded_source_stamps": classified[
            "gnss_forwarded_source_stamps"
        ],
        "output_matching_gnss_height_total": gnss_height_matched,
        "height_only_forward_count": gnss_height_matched,
        "gnss_xy_forward_count": (
            gnss_position_matched + gnss_scaled_position_matched
        ),
        "output_matching_gnss_position_heading_total": heading_classified["count"],
        "gnss_position_heading_forward_count": heading_classified["count"],
        "gnss_yaw_forward_count": heading_classified["count"],
        "gnss_full_pose_exact_forward_count": gnss_matched,
        "gnss_heading_forwarded_source_stamps": heading_classified[
            "source_stamps"
        ],
        "gnss_heading_output_yaw_variance_min_rad2": heading_classified[
            "output_yaw_variance_min_rad2"
        ],
        "gnss_heading_output_yaw_variance_max_rad2": heading_classified[
            "output_yaw_variance_max_rad2"
        ],
        "gnss_heading_source_yaw_variance_min_rad2": heading_classified[
            "source_yaw_variance_min_rad2"
        ],
        "gnss_heading_source_yaw_variance_max_rad2": heading_classified[
            "source_yaw_variance_max_rad2"
        ],
        "gnss_scaled_covariance_factor_min": (
            min(covariance_scales) if covariance_scales else None
        ),
        "gnss_scaled_covariance_factor_max": (
            max(covariance_scales) if covariance_scales else None
        ),
        "ambiguous_identical_input_count": ambiguous,
        "unmatched_output_count": unmatched,
        "unmatched_output_count_full_pose_legacy": (
            len(output) - legacy_full_pose_matched_union
        ),
        "raw_ndt_exact_forward_fraction": (
            ndt_matched / len(raw_ndt) if raw_ndt else None
        ),
        "gnss_exact_forward_fraction": (
            gnss_matched / len(gnss) if gnss else None
        ),
        "gnss_position_measurement_forward_fraction": (
            gnss_position_matched / len(gnss) if gnss else None
        ),
        "gnss_position_total_forward_fraction": (
            (gnss_position_matched + gnss_scaled_position_matched) / len(gnss)
            if gnss
            else None
        ),
        "active_gnss_count_after_first_ndt": len(active_gnss),
        "active_gnss_exact_forward_count": active_gnss_matched,
        "active_gnss_exact_forward_fraction": (
            active_gnss_matched / len(active_gnss) if active_gnss else None
        ),
        "active_gnss_position_forward_count": (
            active_gnss_position_matched
        ),
        "active_gnss_scaled_position_forward_count": (
            active_gnss_scaled_position_matched
        ),
        "active_gnss_position_total_forward_count": (
            active_gnss_position_matched
            + active_gnss_scaled_position_matched
        ),
        "active_gnss_position_heading_forward_count": (
            active_heading_classified["count"]
        ),
        "active_gnss_height_total_forward_count": active_classified[
            "gnss_height"
        ],
        "active_gnss_position_forward_fraction": (
            active_gnss_position_matched / len(active_gnss)
            if active_gnss
            else None
        ),
        "active_gnss_position_total_forward_fraction": (
            (
                active_gnss_position_matched
                + active_gnss_scaled_position_matched
            )
            / len(active_gnss)
            if active_gnss
            else None
        ),
        "gnss_position_forwarded_during_ndt_source_outage": outage_attribution,
        "gnss_xy_forwarded_during_ndt_source_outage": outage_attribution,
        "gnss_height_forwarded_during_ndt_source_outage": (
            height_outage_attribution
        ),
        "terminal_gnss_outside_common_capture_window_count": len(terminal_gnss),
        "gnss_forwarded_before_first_ndt_count": startup_gnss_forwarded,
        "gnss_position_forwarded_before_first_ndt_count": (
            startup_gnss_position_forwarded
        ),
        "gnss_scaled_position_forwarded_before_first_ndt_count": (
            startup_gnss_scaled_position_forwarded
        ),
        "ndt_pose_and_covariance_unchanged": (
            bool(raw_ndt) and ndt_matched == len(raw_ndt)
        ),
    }


def clock_stall_completion(
    *,
    first_positive_clock,
    current_clock,
    last_clock_change_wall,
    current_wall,
    stall_timeout_sec,
    minimum_sim_elapsed_sec,
):
    """Finish a complete finite TestRun without waiting for a wall timeout."""
    if (
        stall_timeout_sec <= 0.0
        or first_positive_clock is None
        or current_clock is None
        or last_clock_change_wall is None
    ):
        return False
    return (
        current_clock - first_positive_clock >= minimum_sim_elapsed_sec
        and current_wall - last_clock_change_wall >= stall_timeout_sec
    )


def modifier_forwarding_stable_window(
    raw_ndt, gnss, output, capture_end_stamp_sec
):
    """Score exact forwarding outside the asynchronous terminal boundary."""
    filtered_raw_ndt = [
        record
        for record in raw_ndt
        if float(record["stamp_sec"]) <= capture_end_stamp_sec
    ]
    filtered_gnss = [
        record
        for record in gnss
        if float(record["stamp_sec"]) <= capture_end_stamp_sec
    ]
    filtered_output = [
        record
        for record in output
        if float(record["stamp_sec"]) <= capture_end_stamp_sec
    ]
    return {
        "capture_end_stamp_sec": capture_end_stamp_sec,
        "terminal_guard_sec": 0.25,
        "excluded_terminal_counts": {
            "raw_ndt": len(raw_ndt) - len(filtered_raw_ndt),
            "gnss": len(gnss) - len(filtered_gnss),
            "output": len(output) - len(filtered_output),
        },
        **modifier_forwarding_summary(
            filtered_raw_ndt, filtered_gnss, filtered_output
        ),
    }
