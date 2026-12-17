"""Local terminal views of the platform's mission, maintenance and experiment APIs."""
import json
import os
from pathlib import Path
import sys
import termios

from .common import Invalid, require
from .console_tools import experiments, named_task, simulation_results, simulator, status, tm99_plan
from .mission import execute, load, named, resolve, save, templates
from .operations import AVOIDANCE, LOCALIZATION, RC_MAINTENANCE, ROOT, field_options
from .routes import catalog
from .terminal import Back, cells, document, interactive, menu, pad, page, pause, screen, shortcut
from .vehicles import vehicle_specs


# Presentation only. Unlabelled extensions retain their declared identifiers.
MAP_NAMES = {
    "rc_indoor01_run02_lio_loop_v2": "室内 v2",
    "rc_indoor01_run02_lio_loop_v2_1": "室内 v2_1",
    "rc_campus_long_route_v1": "校园长线 v1",
    "rc_site2_20261124_lio_v1": "场地 2 v1",
    "rc_wangu_run02_loop_eval_v1_lio": "万谷环线 v1",
}
CHOICES = {"localization": LOCALIZATION, "avoidance": AVOIDANCE}
EXPLANATIONS = {
    "localization": {
        "ndt_only": "在 RViz 标出车位和车头方向",
        "ndt_gnss_init": "RTK 确定起点，之后用 NDT 定位",
        "ndt_gnss_fusion": "行驶中持续融合 RTK 和 NDT",
    },
    "avoidance": {
        "off": "按原路线行驶，不使用避障功能",
        "shadow": "记录避障结果，仍按原路线行驶",
        "enabled": "根据障碍物调整行驶路线",
    },
}
FIELDS = {"vehicle": "底盘", "map": "地图", "localization": "定位", "avoidance": "避障", "profile": "性能配置"}


def choose(title, options, *, intro=(), note="", initial=None):
    rows = [(shortcut(i), key, label) for i, (key, label) in enumerate(options, 1)]
    return menu(title, rows, intro=intro, note=note, initial=initial)


def report(data):
    text = json.dumps(data, ensure_ascii=False, indent=2, sort_keys=True)
    if interactive():
        document(text)
    else:
        print(text)


def _map(mid):
    return MAP_NAMES.get(mid, mid)


def _context(item):
    labels = []
    if "vehicle" in item:
        labels.append(vehicle_specs()[item["vehicle"]].label)
    if "map" in item:
        labels.append(_map(item["map"]))
    for key, names in CHOICES.items():
        if key in item:
            labels.append(("避障" if key == "avoidance" else "") + names[item[key]])
    return "  ·  ".join(labels)


def _map_choices(vehicle):
    result = []
    for mid in catalog(ROOT):
        try:
            opts = field_options(ROOT, vehicle, mid)
            if opts["blockers"]:
                reason = "不可用  " + opts["blockers"][0]
            elif "enabled" in opts["avoidance"]:
                reason = "可启用避障  ·  " + LOCALIZATION[opts["localization"][0]]
            else:
                reason = "不支持避障  ·  " + str(len(opts["localization"])) + " 种定位"
        except (Invalid, OSError, LookupError, ValueError):
            reason = "不可用  地图或参数校验失败"
        result.append((mid, pad(_map(mid), 14) + "  " + reason))
    return result


def _select_field(item, key, note):
    title = "选择" + FIELDS[key]
    order = list(FIELDS)
    before = {k: item[k] for k in order[:order.index(key)] if k in item}
    context = _context(before)
    intro = [context] if context else []
    if key == "vehicle":
        choices = [(k, spec.label + ("  ·  暂不能行驶，" + spec.blocker if spec.blocker else ""))
                   for k, spec in vehicle_specs().items()]
    elif key == "map":
        choices = _map_choices(item["vehicle"])
    elif key == "profile":
        options = field_options(ROOT, item["vehicle"], item["map"])
        require(not options["blockers"], " / ".join(options["blockers"]))
        profiles = options["profile"]
        choices = [(name, f"{name}    限速 {speed:g} m/s") for name, speed in profiles.items()]
        current = item.get("profile")
        if current and current not in profiles:
            intro.append("原性能配置不可用，请重新选择或返回。")
        elif len(choices) == 1:
            intro.append("此底盘和地图只有 1 套可用的性能配置，已自动选中。")
        if current in profiles and item.get("speed_limit_mps", profiles[current]) < profiles[current]:
            intro.append(f'此任务保留离线限速 {item["speed_limit_mps"]:g} m/s，仅可检查。')
    else:
        options = field_options(ROOT, item["vehicle"], item["map"])
        width = max(cells(name) for name in CHOICES[key].values())
        choices = [(k, pad(CHOICES[key][k], width) + "    " + EXPLANATIONS[key][k]) for k in options[key]]
        if item.get(key) and item[key] not in options[key]:
            intro.append(f'原{FIELDS[key]}方式不可用，请重新选择或返回。')
        if key == "avoidance" and options["avoidance_note"]:
            intro.append("这张地图" + options["avoidance_note"] + "，只能关闭避障。")
        elif key == "localization" and len(choices) == 1:
            intro.append("此地图只支持 NDT 手动初始化。连接后自动打开 RViz。"
                         if choices[0][0] == "ndt_only" else "这张地图只支持下方方式。")
    return choose(title, choices, intro=intro, note=note, initial=item.get(key))


def _configure(item, key):
    """Edit a copy and remember actual decisions. Undo skips auto-filled fields."""
    history = []
    note = ""
    while True:
        value = None
        try:
            value = _select_field(item, key, note)
            candidate = dict(item, **{key: value})
            if key == "vehicle" and value != item.get(key):
                candidate.pop("profile", None)
                candidate.pop("speed_limit_mps", None)
            if "map" not in candidate:
                next_key = "map"
            else:
                opts = field_options(ROOT, candidate["vehicle"], candidate["map"])
                require(not opts["blockers"], " / ".join(opts["blockers"]))
                next_key = None
                for field in ("localization", "avoidance", "profile"):
                    if field == "profile" and field not in opts:
                        continue
                    available = tuple(opts[field])
                    require(available, "没有可用的" + FIELDS[field])
                    if field not in candidate and len(available) == 1:
                        candidate[field] = available[0]
                    if candidate.get(field) not in available:
                        next_key = field
                        break
                if next_key is None:
                    page("正在核对方案", [_context(candidate)])
                    return resolve(candidate)
            history.append((item, key))
            item, key, note = candidate, next_key, ""
        except Back:
            if not history:
                raise
            item, key = history.pop()
            note = ""
        except Invalid as exc:
            if value is None:
                raise
            note = str(exc)


def field_plan(vehicle=None):
    if vehicle is not None:
        return _configure(dict(environment="vehicle", vehicle=vehicle), "map")
    return _configure(dict(environment="vehicle"), "vehicle")


def edit_vehicle(plan, action):
    from .rc import active_profile
    item = plan["request"].copy()
    # A normalized ceiling follows the selected profile. A lower offline bound
    # belongs to its saved request and must survive edits and reloads.
    if item["vehicle"] == "rc" and active_profile(plan):
        item.pop("speed_limit_mps")
    return _configure(item, action)


def supervised(vehicle, command, verbose=False):
    from .rc import maintenance
    maintenance(vehicle, command, confirm, verbose)


def studio_server():
    try:
        from .studio import serve
    except ModuleNotFoundError as exc:
        if exc.name != "autoracer.studio":
            raise
        raise Invalid("未安装可选网页组件") from None
    return serve


def maintenance(verbose=False):
    vehicle = choose("设备维护 · 不包含驾驶任务", [("rc", "RC"), ("hooke2", "Hooke2")])
    if vehicle == "hooke2":
        supervised(vehicle, "feedback", verbose)
        return
    command = choose("检查和采集 · 需现场批准", [(cmd, name) for name, cmd in RC_MAINTENANCE])
    supervised(vehicle, command, verbose)


def _requirements(plan):
    dependencies = plan.get("dependencies", ())
    labels = [name for key, name in (("lidar", "LiDAR"), ("imu", "IMU"), ("gnss", "GNSS"), ("rtk", "RTK"),
                                    ("zedx_depth", "ZED X 深度相机"), ("indoor_perception", "障碍物检测"))
              if key in dependencies]
    return "、".join(labels)


def _guidance(plan):
    needed = plan.get("dependencies", ())
    if "rviz_initial_pose" in needed:
        return "连接后自动打开 RViz。请标出车位和车头方向。"
    if "gnss" in needed:
        return "连接后由 RTK 自动确定起点，无需标车位。"
    return ""


def _limits(plan):
    bounds = plan["envelope"]
    return (f'限速 {bounds["max_speed_mps"]:g} m/s    '
            f'纵向加速度 {bounds["max_decel_mps2"]:g} 至 {bounds["max_accel_mps2"]:g} m/s²')


def vehicle_summary(plan, *, redraw=False):
    """Show what is connecting, with the independent start and cancellation keys."""
    req = plan["request"]
    page("正在连接实车", [_context(req), "性能配置  " + req["profile"], _limits(plan),
                      "", "随任务启动  " + _requirements(plan), _guidance(plan),
                      "", "连接不会发起行驶。请保持手动模式和静止。",
                      "显示「准备完成 (READY)」后，按 S 才会请求开始行驶。",
                      "准备时按 Q 取消，启动后按 Q 请求停车。"], redraw=redraw)


def _operator_input():
    require(sys.stdin.isatty() and sys.stdout.isatty(), "现场操作需要本机交互终端")
    fd = sys.stdin.fileno()
    require(os.fstat(fd).st_rdev == os.fstat(sys.stdout.fileno()).st_rdev,
            "输入和显示必须使用同一交互终端")
    return fd


def confirm(vehicle, rehearsal=False):
    """Device maintenance has its own explicit confirmation."""
    fd = _operator_input()
    action = "生成演练命令" if rehearsal else "执行设备操作"
    if not rehearsal:
        print("  设备维护需要现场批准。")
    # ANSI support only affects rendering. Discard queued keys on text terminals
    # too, and read from the terminal itself instead of a prefetched input buffer.
    try:
        termios.tcflush(fd, termios.TCIFLUSH)
        print(f"  输入 {vehicle} 并回车{action}，其他输入取消 > ", end="", flush=True)
        answer = os.read(fd, 4096)
        return answer == (vehicle + "\n").encode("ascii")
    except (KeyboardInterrupt, EOFError):
        print()
        return False
    except (termios.error, OSError):
        raise Invalid("终端不可用，已取消现场操作") from None


def run_vehicle(plan, *, redraw=False):
    """F or an explicit interactive run already selected connection, never motion."""
    def connect(vehicle, rehearsal):
        require(not rehearsal and vehicle == plan["request"]["vehicle"], "连接目标与车辆任务不一致")
        _operator_input()
        vehicle_summary(plan, redraw=redraw)
        return True
    return execute(plan, operator=connect)


def _vehicle_rows(plan):
    from .rc import active_profile
    item = plan["request"]
    rc = item["vehicle"] == "rc"
    rows = [
        ("1", "vehicle", "底盘      " + vehicle_specs()[item["vehicle"]].label),
        ("2", "map", "地图      " + _map(item["map"])),
        ("3", "localization", "定位      " + LOCALIZATION[item["localization"]]),
        ("4", "avoidance", "避障      " + AVOIDANCE[item["avoidance"]]),
    ]
    if "profile" in item:
        rows.append(("5", "profile", "性能配置  " + item["profile"]))
    rows.append(("v", "verify", "检查方案      核对路线与参数，不连接实车"))
    rows.extend([("w", "save", "保存任务"), ("d", "details", "查看配置详情")])
    if rc and active_profile(plan):
        rows.append(("f", "run", "连接实车      只连接和准备，不发起行驶"))
    return rows


def _library():
    return Path.home() / ".local/share/autoracer/missions"


def _save_task(plan):
    error = ""
    while True:
        page("保存任务", ["输入名称即可保存到个人任务列表，例如  室内慢速",
                          "也可输入完整路径，例如 ~/indoor.json。回车取消。", error])
        target = input("  保存到 > ").strip()
        if not target:
            raise Back
        try:
            path = Path(target).expanduser()
            if "/" not in target:
                require(target.isprintable() and not target.startswith("."), "请输入可见的任务名")
                path = _library() / (target if target.endswith(".json") else target + ".json")
                path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
            return save(plan, path)
        except Invalid as exc:
            error = str(exc)
        except (OSError, ValueError, RuntimeError):
            error = "无法保存，请检查路径和权限。"


def _details(plan):
    item = plan["request"]
    lines = [_context(item), "地图编号  " + item["map"]]
    if "envelope" in plan:
        policy = plan["published_policy"]
        bounds = plan["envelope"]
        lines += ["性能配置  " + plan["profile"], _limits(plan),
                  f'起步速度 {bounds["departure_speed_mps"]:g} m/s    横向加速度上限 {bounds["max_lateral_accel_mps2"]:g} m/s²',
                  "路线策略  " + (policy.get("runtime_profile") or "未声明"),
                  "轨迹来源  " + plan["trajectory_source"],
                  f'轨迹峰值  {plan["planned_peak_mps"]:g} m/s',
                  "感知要求  " + _requirements(plan),
                  "限速是配置上限，尚未验证实车速度与避障效果。"]
    lines.append("计划摘要  " + plan["plan_sha256"][:12])
    if choose("配置详情", [("json", "查看完整参数（JSON）")], intro=lines) == "json":
        report(plan)
        if not interactive():
            pause()


def _vehicle_result(result):
    from .lifecycle import preparation_only
    if result.get("status") == "cancelled" and not result.get("episode"):
        return "已取消，未访问设备。"
    if result.get("status") == "rehearsed":
        return "已检查启动参数，未连接实车。"
    label = {"cancelled": "已取消", "completed": "已完成"}.get(result.get("status"), "未完成")
    events = result.get("events", ())
    if result.get("outcome") == "preparation_failed":
        label = "准备失败"
    stopped = "已确认停稳" if result.get("stop_confirmed") else "停稳未确认"
    if preparation_only(result):
        stopped = "未请求行驶"
    cleanup = "清理完成" if result.get("cleanup_complete") else "清理未确认"
    lines = [f"{label}  ·  {stopped}  ·  {cleanup}", "记录编号  " + result.get("episode", "无记录")]
    if result.get("recording") == "NOT_STARTED" and "recorder_started" in events:
        lines.append("录制未启动，详见 manifests/session_manifest.json")
    elif result.get("recording") == "INCOMPLETE":
        lines.append("录制不完整，请查看本次记录的 session/recorder.log")
    page("实车任务结果", lines, redraw=False)
    pause()
    return label + "  ·  " + stopped


def vehicle_workspace(plan):
    """A cancelled action keeps the current plan. Rehearsal belongs to one digest."""
    verified = None
    notice = ""
    while True:
        rows = _vehicle_rows(plan)
        allowed = any(key == "run" for _, key, _ in rows)
        badge = "检查通过" if verified == plan["plan_sha256"] else "未检查"
        intro = []
        if not allowed:
            badge += "  ·  仅可检查"
            intro = ["此任务仅可离线检查，不能连接实车。" if plan["request"]["vehicle"] == "rc"
                     else "该底盘目前不能连接实车。"]
        elif guidance := _guidance(plan):
            intro = [guidance, "随任务启动  " + _requirements(plan)]
        if "envelope" in plan:
            intro.append(_limits(plan))
        try:
            action = menu("车辆任务", rows, badge=badge, intro=intro, fresh_input=allowed,
                          groups={"vehicle": "当前设置", "verify": "任务操作"}, initial="verify", note=notice)
        except (Back, KeyboardInterrupt):
            return
        notice = ""
        try:
            if action == "verify":
                verified = None
                page("正在检查方案", [_context(plan["request"]), "核对路线、性能配置与启动参数，未连接实车。"])
                result = execute(plan, dry_run=True)
                require(result.get("status") == "verified" and result.get("plan_sha256") == plan["plan_sha256"],
                        "检查结果与当前方案不一致，请重新检查。")
                verified = result["plan_sha256"]
                notice = ("方案已检查，未连接实车。按 F 连接。" if allowed
                          else "方案已检查，未连接实车。")
            elif action == "run":
                require(allowed, "当前方案不能连接实车")
                result = run_vehicle(plan, redraw=True)
                notice = _vehicle_result(result)
                if result.get("episode"):
                    verified = None
            elif action == "save":
                path = _save_task(plan)
                notice = "已保存  " + (path.stem + "  ·  首页 O 可打开" if path.parent == _library() else str(path))
            elif action == "details":
                _details(plan)
            else:
                updated = edit_vehicle(plan, action)
                if updated != plan:
                    plan, verified = updated, None
                    notice = "已更新" + FIELDS[action] + "，按 V 重新检查。"
        except (Back, KeyboardInterrupt):
            notice = "已取消，保留原任务。"
        except Invalid as exc:
            if action == "run":
                verified = None
            notice = str(exc)
        except OSError:
            notice = "无法访问本地输入，请检查文件和权限。"


def task_labels():
    """Read template data only, even without maps, ROS or recordings."""
    labels = {}
    for name in templates():
        req = named(name)
        if req["environment"] == "vehicle":
            profile = req.get("profile", "底盘默认配置")
            labels[name] = (f'{req["vehicle"].upper()} · {req["map"]} · '
                            f'{LOCALIZATION[req["localization"]]} · 避障{AVOIDANCE[req["avoidance"]]} · {profile}')
        elif req["environment"] == "carmaker":
            labels[name] = f'CarMaker · {req["route"]} · {req["profile"]} · {req["scope"]}'
        else:
            labels[name] = f'历史回放 · {req["episode"]} · {req["action"]}'
    return labels


def _home_label(req):
    if req["environment"] == "vehicle":
        spec = vehicle_specs()[req["vehicle"]]
        profiles = spec.available_profiles(spec.model(ROOT)) if spec.profiles else {}
        speed = req.get("speed_limit_mps", profiles.get(req.get("profile")))
        limit = f"{speed:g} m/s" if speed is not None else "待核对"
        return (pad(req["vehicle"].upper(), 4) + pad(_map(req["map"]), 14)
                + pad(LOCALIZATION[req["localization"]], 18) + "避障" + AVOIDANCE[req["avoidance"]] + "  " + limit)
    if req["environment"] == "carmaker":
        from .plan5 import PROFILES
        limit = PROFILES[req["profile"]][0]
        scope = "60 秒" if req["scope"] == "smoke" else "全程"
        return f"仿真  天门山下坡  ·  CarMaker  ·  {limit:g} m/s  {scope}"
    from .experiments import ACTIONS
    return f'回放   {ACTIONS[req["action"]]}   ·   {req["episode"][:8]}'


def _home(notice):
    rows, groups = [], {}
    for i, name in enumerate(templates(), 1):
        try:
            req = named(name)
            label = _home_label(req)
        except (Invalid, OSError, ValueError, LookupError, TypeError):
            label = name + "  ·  模板不可用"
        if not rows:
            groups[name] = "常用任务"
        rows.append((str(i), name, label))
    groups.update(new="我的任务", sim="其他操作")
    rows.extend([("n", "new", "新建车辆任务"), ("o", "open", "打开已保存的任务"),
                 ("s", "sim", "管理 CarMaker 仿真"), ("l", "lab", "回放与研究"),
                 ("i", "status", "查看安装状态"), ("t", "tools", "检查设备或采集数据")])
    return menu("任务中心", rows, groups=groups, note=notice or "选择任务只查看设置，不连接实车或启动仿真。",
                home=True)


def _open_task():
    files = sorted((p for p in _library().glob("*.json") if p.is_file() and not p.is_symlink()),
                   key=lambda p: p.stat().st_mtime_ns, reverse=True)
    if files:
        rows = [(path, path.stem) for path in files] + [("browse", "输入其他文件路径")]
        choice = choose("打开任务", rows, intro=["按最近保存时间排列，加载后重新核对当前输入。"])
        if choice != "browse":
            return load(choice)
    page("打开任务", ["输入已保存的 JSON 路径，例如 ~/indoor.json。直接回车取消。"])
    target = input("  打开文件 > ").strip()
    if not target:
        raise Back
    try:
        path = Path(target).expanduser()
    except RuntimeError:
        raise Invalid("无法展开路径，请检查个人目录或使用绝对路径") from None
    return load(path)


@screen()
def console():
    notice = ""
    while True:
        try:
            action = _home(notice)
        except (Back, KeyboardInterrupt, EOFError):
            return 0
        notice = ""
        try:
            if action in templates() or action == "open":
                request = _open_task() if action == "open" else named(action)
                page("正在核对方案", ["只读取本机输入。"])
                plan = resolve(request)
                if plan["request"]["environment"] == "vehicle":
                    vehicle_workspace(plan)
                else:
                    named_task(plan)
            elif action == "new":
                vehicle_workspace(field_plan())
            elif action == "sim":
                simulator()
            elif action == "lab":
                experiments()
            elif action == "status":
                status()
            elif action == "tools":
                maintenance()
        except (Back, KeyboardInterrupt):
            continue
        except EOFError:
            return 0
        except Invalid as exc:
            notice = str(exc)
        except (OSError, ValueError, LookupError, TypeError):
            notice = "无法读取任务，请检查文件路径和内容。"
