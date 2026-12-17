"""Published and derived RC route checks shared by preparation and offline diagnostics."""
import json
import math

import yaml

from autoracer.common import file_hash as digest
from scripts.lib.rc.arguments import verified_profile
from autoracer_planning.fixed_course import load_course_asset, validate_course_map_contract
from autoracer_rc_adapter.map_coordinates import validate_map_coordinates


def heading(projector, contract, g90):
    if projector == "Local":
        return "N/A"
    config = yaml.safe_load(g90.read_text())
    runtime = float(config["/g90/g90_nmea_adapter"]["ros__parameters"]["heading_mount_offset_deg"])
    expected = float(contract["projector"]["heading"]["mount_offset_deg"])
    if not math.isfinite(expected) or not math.isfinite(runtime):
        raise ValueError("地图或 G90 运行航向补偿不是有限值")
    if abs(expected - runtime) > 1.0e-6:
        raise ValueError("地图航向补偿与 G90 运行参数不一致")
    return f"{expected:.6f}"


def inspect_pair(folder, course, g90, derived=None):
    mid = folder.name
    if (mid in ("", ".", "..") or (derived is None and course.parent.name != mid) or course.name != "course.csv"
            or any(c in str(path) for path in (folder, course) for c in "\n\r\t")):
        raise ValueError("地图和路线必须同名且路径可唯一解析")
    for root in (folder, course.parent):
        if root.is_symlink() or root.parent.is_symlink() or any(p.is_symlink() for p in root.iterdir()):
            raise ValueError("正式地图与路线不允许符号链接")

    contract = json.loads((folder / "input_contract.json").read_text())
    release = json.loads((folder / "release_manifest.json").read_text())
    manifest, samples = load_course_asset(course.parent)
    for doc in (contract, release):
        if doc["map_id"] != mid or doc["publication_status"] != "PUBLISHED":
            raise ValueError("资产未发布或地图 ID 不一致")
    if manifest["map_id"] != mid:
        raise ValueError("路线地图 ID 不一致")
    if derived is None:
        publication, speed_status = "PUBLISHED", "USER_APPROVED_LOW_SPEED_VALIDATION"
    else:
        publication, speed_status = "SESSION_DERIVED", "ACTIVE_APPROVED_PRODUCT_PROFILE"
        source, profile, generated_hash = derived
        inspect_pair(folder, source, g90)
        derivation = manifest["runtime_derivation"]
        resolved, outputs = verified_profile(course.parent.parent / "resolved_profile.json")
        if (course.parent.name != "course" or course.resolve() != course
                or outputs["course/course.csv"] != generated_hash
                or resolved["profile_config_sha256"] != derivation["profile_config_sha256"]
                or resolved["profile_id"] != derivation["profile_id"]
                or derivation["schema_version"] != 3
                or digest(source) != derivation["source_course_sha256"]
                or digest(source.parent / "manifest.json") != derivation["source_manifest_sha256"]
                or digest(profile) != derivation["profile_config_sha256"]
                or derivation["profile_id"] != manifest["speed_profile"]["runtime_profile"]
                or manifest["approval"]["decision"] != speed_status):
            raise ValueError("派生路线与正式路线、运行方案或生成摘要不一致")
    if (manifest["publication_status"] != publication or manifest["schema_version"] != 2 or manifest["map"]["id"] != mid
            or release["status"] != "PASS" or manifest["validation"]["status"] != "PASS"
            or manifest["speed_profile"]["status"] != speed_status):
        raise ValueError("地图或路线未通过校验，或速度未获批")
    projector = validate_map_coordinates(folder)
    offset = heading(projector, contract, g90)
    validate_course_map_contract(manifest, folder)
    if len(samples) < 2 or int(manifest["validation"]["metrics"]["point_count"]) != len(samples):
        raise ValueError("路线点数不足或与清单不一致")
    speed = max(abs(sample.target_velocity) for sample in samples)
    length = float(samples[-1].s)
    declared = float(manifest["speed_profile"]["max_speed_mps"]), float(manifest["geometry"]["course_length_m"])
    if not all(math.isfinite(x) and x > 0 for x in (speed, length, *declared)):
        raise ValueError("路线速度或长度无效")
    if speed > declared[0] + 1e-6:
        raise ValueError("路线速度超过批准上限")
    return "\t".join((projector, offset, f"{speed:.6f}", str(len(samples)), f"{length:.6f}"))
