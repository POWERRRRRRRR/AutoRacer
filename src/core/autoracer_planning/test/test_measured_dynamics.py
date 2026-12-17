import hashlib
import json

import pytest

from autoracer_planning.measured_dynamics import MeasuredDynamics


def document():
    rows = []
    for i, (accel, brake, turn) in enumerate(((2, 1.5, 1.2), (0.7, 0.6, 0.8), (0.25, 0.3, 0.4))):
        v = i + 0.5
        rows.append(dict(speed_min_mps=i, speed_max_mps=i+1, complete=True, points=[
            [v, accel, 0], [v, -brake, 0],
            [v, accel*0.4, turn*v*v], [v, -brake*0.5, turn*v*v],
            [v, accel*0.3, -turn*v*v*0.6], [v, -brake*0.4, -turn*v*v*0.6],
        ]))
    return dict(schema_version=2, kind="measured_ggv", status="USABLE_WITHIN_COVERAGE",
                planning_fraction=0.8, planning_max_speed_mps=3, speed_bins=rows)


def test_forward_backward_obeys_all_crossed_speed_bands_and_combined_load():
    envelope = MeasuredDynamics.from_document(document())
    for curvature in (0, 0.2, -0.15):
        distances = [0.2]*100
        result = envelope.constrain([0]+[3]*99+[0], distances, [curvature]*101, 5, 5)
        assert result[0] == result[-1] == 0
        assert max(result) > 1
        for a, b, ds in zip(result, result[1:], distances):
            ax = (b*b-a*a)/(2*ds)
            limit = envelope.longitudinal_limit(min(a,b), max(a,b), curvature, ax >= 0, 5)
            assert abs(ax) <= limit+1e-8


def test_gap_caps_coverage_and_cannot_be_bridged():
    data = document()
    data["speed_bins"][1]["complete"] = False
    data["planning_max_speed_mps"] = 1
    envelope = MeasuredDynamics.from_document(data)
    assert envelope.max_speed == 1
    with pytest.raises(ValueError, match="coverage"):
        envelope.longitudinal_limit(0.5, 1.1, 0, True, 5)


def test_low_speed_turning_is_not_a_global_lateral_acceleration_limit():
    envelope = MeasuredDynamics.from_document(document())
    assert envelope.curvature_speed(0.3, 3) >= 2
    assert envelope.curvature_speed(0.7, 3) == 1  # higher-speed curvature is unknown
    assert envelope.curvature_speed(-0.3, 3) < envelope.curvature_speed(0.3, 3)
    assert envelope.longitudinal_limit(1.1, 1.5, 0.3, True, 5) < envelope.longitudinal_limit(1.1, 1.5, 0, True, 5)


def test_course_binds_optional_file_and_detects_missing_or_changed_content(tmp_path):
    assert MeasuredDynamics.from_course(tmp_path) is None
    path = tmp_path / "vehicle_capabilities.json"
    path.write_text(json.dumps(document()))
    with pytest.raises(ValueError, match="manifest"):
        MeasuredDynamics.from_course(tmp_path)
    (tmp_path / "manifest.json").write_text(json.dumps({"assets": {path.name: {
        "sha256": hashlib.sha256(path.read_bytes()).hexdigest()}}}))
    assert MeasuredDynamics.from_course(tmp_path).max_speed == 3
    path.write_text("{}")
    with pytest.raises(ValueError, match="changed"):
        MeasuredDynamics.from_course(tmp_path)
    path.unlink()
    with pytest.raises(ValueError, match="missing"):
        MeasuredDynamics.from_course(tmp_path)


@pytest.mark.parametrize("value", [float("nan"), float("inf"), True, None, "2"])
def test_invalid_observations_fail_closed(value):
    data = document()
    data["speed_bins"][0]["points"][0][1] = value
    with pytest.raises(ValueError):
        MeasuredDynamics.from_document(data)


def test_four_axis_maxima_do_not_count_as_measured_combined_load():
    data = document()
    data["speed_bins"][0]["points"] = [[0.5, 1, 0], [0.5, -1, 0], [0.5, 0, 1], [0.5, 0, -1]]*2
    with pytest.raises(ValueError, match="combined"):
        MeasuredDynamics.from_document(data)


def test_turning_braking_bound_accounts_for_combined_load():
    envelope = MeasuredDynamics.from_document(document())
    straight = envelope.braking_bound((0.0,), 5)
    turning = envelope.braking_bound((0.0, 0.3), 5)
    assert 0 < turning < straight
