"""Resolve user choices once, then hand a bound plan to a registered environment.

Requests are data. They cannot select a Python import, process, device path or grant authority.
Only the local operator console supplies the interactive vehicle connection callback.
"""
from dataclasses import dataclass
from pathlib import Path
from typing import Callable
import uuid

from . import plan5
from .common import canonical, digest, file_hash, local, number, parse, require
from .source import ROOT, MISSION_EXAMPLES, execution_index
from .vehicles import HOOKE2, RC, VehicleSpec


@dataclass(frozen=True)
class Adapter:
    environment: str
    vehicle: str | None
    prepare: Callable
    consume: Callable
    spec: VehicleSpec | None = None


def registry(*entries):
    table = {}
    for entry in entries:
        key = (entry.environment, entry.vehicle)
        require(key not in table, "任务存在多个执行来源")
        if entry.spec is not None:
            require(entry.environment == "vehicle" and isinstance(entry.vehicle, str) and entry.vehicle
                    and isinstance(entry.spec, VehicleSpec) and entry.spec.label and callable(entry.spec.model),
                    "车辆选项声明无效")
        table[key] = entry
    return table


def load(path):
    path = Path(path)
    require(path.is_file() and not path.is_symlink() and path.stat().st_size <= 8192, "任务文件无效")
    return parse(path.read_bytes())


def templates():
    return {Path(name).stem: name for name in MISSION_EXAMPLES}


def named(name):
    files = templates()
    require(isinstance(name, str) and name in files,
            "需要准确的任务名。可选 " + "、".join(files))
    return load(local(ROOT, files[name]))


def save(plan, target):
    """Persist the normalized request only. Never export authorization or derived files."""
    validate(plan)
    path = Path(target).expanduser().absolute()
    require(path.suffix == ".json" and not path.is_relative_to(ROOT)
            and not path.resolve().is_relative_to(ROOT), "请在本仓以外保存个人 JSON 任务")
    try:
        with path.open("xb") as stream:
            stream.write(canonical(plan["request"]) + b"\n")
    except OSError:
        require(False, "文件已存在或不可写")
    return path


def _vehicle(root, request):
    from .routes import driving_plan
    fields = {"map", "vehicle", "localization", "avoidance"}
    require(fields <= request.keys() <= fields | {"profile", "speed_limit_mps"},
            "只接受地图、底盘、定位、避障、性能配置和离线限速")
    selection = {k: v for k, v in request.items() if k != "profile"}
    profile = request.get("profile")
    return vehicle_plan(root, selection, driving_plan(root, selection, profile=profile), profile)


def vehicle_plan(root, selection, actual, profile=None):
    from .vehicles import RC_PROFILE, rc_localization_services, rc_perception_services
    require(profile is None or profile == actual["profile"], "请求的性能配置与生效配置不同")
    limit = actual["envelope"]["max_speed_mps"]
    require(selection.get("speed_limit_mps", limit) == limit, "实际限速与请求不一致")
    normalized = dict(selection, environment="vehicle", profile=actual["profile"], speed_limit_mps=limit)
    avoid = selection["avoidance"]
    dependencies = ["lidar", "imu", "chassis", *rc_localization_services(selection["localization"]),
                    *rc_perception_services(avoid)]
    implementation = execution_index(root, course=selection["map"], services=dependencies)
    return seal(normalized, dict(**actual, product_source_sha256=digest(canonical(implementation)),
                                  dependencies=dependencies,
                                  trajectory_source=("rc_obstacle_avoidance" if avoid == "enabled"
                                                     else "local_trajectory_planner")),
                {"map": f"courses/{selection['map']}/manifest.json", "profile": str(RC_PROFILE),
                 "parameters": "resolved_profile.json"})


def _carmaker(root, config):
    require(plan5.valid(config), "仿真配置无效")
    speed, accel = plan5.PROFILES[config["profile"]]
    return seal(dict(environment="carmaker", **config),
                dict(config=config, launcher=plan5.BUNDLE, fixed_assets_sha256=plan5.ASSETS_SHA,
                     limit_mps=speed, acceleration_mps2=accel),
                {"profile": "plan5.PROFILES", "launcher": "plan5.BUNDLE"})


def _replay(root, selection, *, episode_path=None):
    from .experiments import EPISODE, REPLAYS
    from .replay import eligible_session
    action = selection.get("action")
    allowed = {"episode", "action"}
    if action == "chain":
        from .pipeline import CONTROLLERS, PLANNERS
        selection = dict({"planner": "first", "controller": "recorded"}, **selection)
        allowed.update(("planner", "controller"))
        require(selection["planner"] in PLANNERS and selection["controller"] in CONTROLLERS,
                "未知规划或控制策略")
    require(set(selection) == allowed and EPISODE.fullmatch(selection["episode"])
            and action in REPLAYS, "回放任务无效")
    path = episode_path if episode_path is not None else root / "data/episodes" / selection["episode"]
    require(path.name == selection["episode"] and not path.is_symlink(), "回放目录与会话不符")
    if episode_path is None:
        local(root, "data/episodes/" + path.name + "/manifests/session_manifest.json")
    diagnostic = action in ("chain", "variants")
    meta = eligible_session(path, diagnostics=diagnostic)
    # The offline reader also runs in an isolated installation without vehicle sources.
    modules = ["mission", "experiments", "common", "episode", "lifecycle", "replay", "trajectory", "bag"]
    if diagnostic:
        modules.append("pipeline")
    if action == "replay" and Path(__file__).with_name("turn.py").is_file():
        modules.append("turn")
    sources = {name: file_hash(local(ROOT, f"autoracer/{name}.py")) for name in modules}
    return seal(dict(environment="replay", **selection),
                dict(manifest_sha256=meta["manifest_sha256"], use=meta["use"],
                     product_source_sha256=digest(canonical(sources))),
                {"episode": "manifests/session_manifest.json", "action": "experiments.REPLAYS"})


def seal(request, values, sources):
    result = dict(values, request=request, sources=sources, execution_authorized=False)
    return dict(result, plan_sha256=digest(canonical(result)))


def _drive(root, plan, *, operator=None, verbose=False):
    from .rc import drive
    require(operator is not None, "车辆任务只能从本机交互终端连接")
    return drive(plan, operator, verbose)


def _simulate(root, plan, *, manager=None, ticket=None):
    if manager is None:
        from .simulation import Manager
        manager = Manager()
    return manager.handle("start", dict(ticket=uuid.uuid4().hex if ticket is None else ticket,
                                        config=plan["config"]))


def _analyze(root, plan, *, episode_path=None):
    item = plan["request"]
    path = episode_path if episode_path is not None else root / "data/episodes" / item["episode"]
    if item["action"] == "variants":
        from .pipeline import variants
        data = variants(path)
    elif item["action"] == "chain":
        from .pipeline import compare_chain
        data = compare_chain(path, item["planner"], item["controller"])
    else:
        from .replay import analyze
        data = analyze(path, item["action"] == "replay")
    require(resolve(item, root, episode_path=episode_path) == plan, "回放期间输入或代码发生变化")
    valid = data["paired"] if "paired" in data else data["metric"]["valid"]
    return dict(plan_sha256=plan["plan_sha256"], request=item, result=data, execution_authorized=False,
                status="completed" if valid else "no_valid_samples")


# Only product code can register an implementation. No discovery from paths in a request.
ADAPTERS = registry(Adapter("vehicle", "rc", _vehicle, _drive, RC),
                    Adapter("vehicle", "hooke2", _vehicle, _drive, HOOKE2),
                    Adapter("carmaker", plan5.CHOICES["vehicle"][0], _carmaker, _simulate),
                    Adapter("replay", None, _replay, _analyze))


def adapter(request):
    require(isinstance(request, dict) and all(
                number(v) if k == "speed_limit_mps" and request.get("environment") == "vehicle"
                else isinstance(v, str) and v for k, v in request.items()),
            "任务必须是字段明确的对象")
    key = request.get("environment"), request.get("vehicle")
    require(key in ADAPTERS, "缺少或不支持的运行环境与车型")
    return ADAPTERS[key]


def resolve(request, root=ROOT, *, episode_path=None):
    entry = adapter(request)
    payload = {k: v for k, v in request.items() if k != "environment"}
    if episode_path is not None:
        require(entry.environment == "replay", "只有历史回放可指定会话目录")
        return entry.prepare(Path(root).resolve(), payload, episode_path=Path(episode_path))
    return entry.prepare(Path(root).resolve(), payload)


def validate(plan):
    require(isinstance(plan, dict) and plan.get("execution_authorized") is False,
            "任务计划不具备授权能力")
    payload = {k: v for k, v in plan.items() if k != "plan_sha256"}
    require(plan.get("plan_sha256") == digest(canonical(payload)), "计划摘要不一致")
    return adapter(plan["request"])


def execute(plan, *, dry_run=False, **context):
    """Re-resolve from current inputs. The vehicle consumer additionally reads back its own files."""
    entry = validate(plan)
    current = resolve(plan["request"], episode_path=context.get("episode_path"))
    require(current == plan, "计划或依赖已变化，请重新复核")
    if dry_run:
        if entry.consume is _drive and entry.vehicle == "rc":
            from .rc import rehearse
            rehearse(current)
        elif entry.consume is _simulate:
            from .simulation import verify_local
            verify_local()
        summary = {k: current[k] for k in ("dependencies", "trajectory_source", "planned_peak_mps",
                                         "published_policy", "launch_sha256") if k in current}
        return dict(plan_sha256=current["plan_sha256"], request=current["request"],
                    status="verified", execution_authorized=False, **summary)
    if "operator" in context:
        require(entry.environment == "vehicle" and entry.vehicle == "rc" and entry.consume is _drive,
                "该适配器未接入现场执行")
    return entry.consume(ROOT, current, **context)
