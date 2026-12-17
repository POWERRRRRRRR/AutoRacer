"""Materialize a single RC request in a new, private session directory. No equipment access."""
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[3]
if __name__ == "__main__":
    sys.path[:0] = [str(ROOT), str(ROOT / "src/platform/rc/autoracer_rc_adapter")]

from autoracer.common import Invalid, canonical, file_hash, identifier, parse, require
from autoracer.routes import MODES, inspect_route, requested_speed
from scripts.lib.rc.arguments import G90, input_files, launch_values, verified_profile, verify_arguments

def checked_route(mid):
    route = inspect_route(ROOT, mid)
    require(not route["map_mismatches"], "地图与路线摘要不一致")
    require(route["models"]["rc"]["feasible"], "路线要求超过底盘转角上限")
    return route


def prepare(request, output):
    fields = {"vehicle", "map", "localization", "avoidance"}
    require(isinstance(request, dict) and request.keys() in (fields, fields | {"speed_limit_mps"})
            and request["vehicle"] == "rc" and identifier(request["map"]) and request["localization"] in MODES
            and request["avoidance"] in ("off", "shadow", "enabled"), "RC 任务字段或选择无效")
    require(output.is_absolute() and output == output.resolve() and not output.exists()
            and str(output).isprintable() and ":=" not in str(output), "本次输出目录无效")
    from scripts.autoracer_rc_speed_profile import materialize_runtime_profile
    from scripts.lib.rc.assets import inspect_pair

    mid, mode, avoidance = request["map"], request["localization"], request["avoidance"]
    route = checked_route(mid)
    require(mode in route["map_modes"], "地图不支持所选定位模式")
    limit = requested_speed(request, route["models"]["rc"]["maximum_speed_mps"])
    folder, course = ROOT / "maps" / mid, ROOT / "courses" / mid
    files = input_files()
    g90_hash = file_hash(G90)
    approved = inspect_pair(folder, course / "course.csv", G90).split("\t")
    if avoidance != "off":
        try:
            from autoracer_rc_adapter.indoor_contract import IndoorAssets
            IndoorAssets(folder, course)
        except (ImportError, LookupError, OSError, TypeError, ValueError, AttributeError):
            raise Invalid("缺少或无效的 indoor_perception.json、栅格或标定") from None

    summary = materialize_runtime_profile(
        course, output, files["profile_config"], files["controller"], files["gate"],
        files["vehicle"], files["vehicle_info"], files.get("measured_dynamics"), speed_limit_mps=limit)
    binding = course / "course.csv", files["profile_config"], summary["generated_course_sha256"]
    derived = inspect_pair(folder, output / "course/course.csv", G90, binding).split("\t")
    profile, outputs = verified_profile(output / "resolved_profile.json")
    require(derived[:2] == approved[:2] and derived[3:] == approved[3:] and file_hash(G90) == g90_hash
            and summary["source_course_sha256"] == route["course_sha256"]
            and profile["profile_config_sha256"] == route["models"]["rc"]["source"]
            and limit == summary["requested_max_speed_mps"] == profile["consumers"]["planning"]["maximum_speed_mps"]
            and derived[2] == f'{summary["actual_max_speed_mps"]:.6f}', "物化结果与原始运行方案不一致")
    values = launch_values(output, mid, profile, mode, avoidance)
    arguments = [f"{name}:={value}" for name, value in values.items()]
    actual = dict(
        profile=profile["profile_id"], profile_sha256=profile["profile_config_sha256"],
        source_sha256=summary["source_course_sha256"], planned_peak_mps=float(derived[2]),
        localization=mode, avoidance=avoidance, outputs=outputs, checks=profile["checks"],
        envelope={k: float(v) for k, v in values.items() if k.endswith(("_mps", "_mps2", "_radps", "_sec", "_m"))},
        launch_sha256=verify_arguments(arguments, output, mid, profile))
    return dict(actual=actual, arguments=arguments)


if __name__ == "__main__":
    try:
        require(len(sys.argv) == 2, "缺少本次输出目录")
        raw = sys.stdin.buffer.read(4097)
        require(len(raw) <= 4096, "RC 任务过长")
        if sys.argv[1] == "--project-limits":
            from scripts.autoracer_rc_speed_profile import project_limits
            spec = parse(raw)
            fields = {"map", "limits"}
            require(isinstance(spec, dict) and set(spec) in (fields, fields | {"speed_limit_mps"})
                    and identifier(spec["map"]), "无效路线")
            route = checked_route(spec["map"])
            limit = requested_speed(spec, route["models"]["rc"]["maximum_speed_mps"])
            files = input_files()
            result = project_limits(ROOT / "courses" / spec["map"], files["profile_config"],
                                    files.get("measured_dynamics"), spec["limits"], speed_limit_mps=limit)
        else:
            result = prepare(parse(raw), Path(sys.argv[1]))
        sys.stdout.buffer.write(canonical(result) + b"\n")
    except Invalid as exc:
        sys.exit("[FAIL] " + str(exc))
    except Exception:
        sys.exit("[FAIL] 本仓依赖、资产或运行参数无效")
