"""Secondary terminal views. Execution and persistence remain in the task adapters."""
import uuid

from . import mission, operations, plan5
from .common import require
from .experiments import ACTIONS, EPISODE, REPLAYS
from .source import ROOT


def _details(title, data):
    from . import console as ui
    ui.page(title)
    ui.report(data)
    if not ui.interactive():
        ui.pause()


def _result(title, lines, data):
    from . import console as ui
    if ui.choose(title, [("done", "返回"), ("details", "查看完整结果（JSON）")], intro=lines) == "details":
        _details(title, data)


def status():
    state = operations.system_state()
    lines = []
    for vehicle in state["vehicles"].values():
        missing = vehicle["missing_packages"]
        install = "缺少 " + "、".join(missing) if missing else "所需软件包已安装"
        lines.append(f'{vehicle["label"]}  ·  {install}')
    lines.extend([f'本机地图与路线  {len(state["maps"])} 组',
                  f'源码  {state["source_sha256"][:12]}    仿真包  {state["simulation"]["bundle"][:12]}',
                  "只检查本机安装。未核验设备、现场许可或远端部署。"])
    _result("安装与版本", lines, state)


def tm99_plan(mode, profile, scope):
    return operations.simulation_plan(dict(vehicle=plan5.CHOICES["vehicle"][0], route=plan5.CHOICES["route"][0],
                                           localization=mode, profile=profile, scope=scope))


def _simulation_label(config):
    mode = "融合定位" if config["localization"] == "fusion" else "NDT 对照"
    scope = "60 秒短测" if config["scope"] == "smoke" else "全程"
    return f'{mode}  ·  {config["profile"]}  ·  {scope}'


def simulation_results():
    from . import console as ui
    results = operations.coverage(ROOT / "dist/tm99")
    reports = results["reports"]
    lines = [f'部署 {results["launcher"][:12]}  ·  未完成稳健性验收']
    if not reports:
        lines.append("本机暂无当前部署的报告。请按任务编号取回结果。")
    outcomes = dict(smoke="短测", incomplete="证据不完整", passed="本次通过", rejected="本次未通过")
    if len(reports) > 1 and ui.interactive():
        options = [(i, f'{row["session"]}  ·  {_simulation_label(row["config"])}')
                   for i, row in enumerate(reports)]
        reports = [reports[ui.choose("选择已取回的报告", options, intro=lines)]]
    for row in reports:
        score = ("无完整全程评分" if row["passed_checks"] is None
                 else f'全程判据通过 {row["passed_checks"]}/{row["total"]}')
        lines.extend([f'会话  {row["session"]}', _simulation_label(row["config"]),
                      f'{outcomes[row["outcome"]]}  ·  {score}' + ("  ·  替代车身，仅供诊断" if row["proxy_body"] else ""),
                      f'路线 {row["progress_m"]:.3f} / {row["course_m"]:.3f} m  ·  故障 {row["faults"]} 次  ·  '
                      + ("已确认停稳" if row["stopped"] else "未确认停稳")])
        for key, label, unit in (
                ("physical_margin_m", "最小道路余量", "m"), ("speed_peak_mps", "车速峰值", "m/s"),
                ("steady_speed_max_mps", "最大稳态速度误差", "m/s"),
                ("tracking_heading_max_deg", "跟踪航向误差峰值", "°")):
            value = row["measured"].get(key)
            if value is None:
                continue
            line = f"{label} {value:.3f} {unit}"
            if key in row["limits"]:
                line += f' · 要求 {"≥" if key == "physical_margin_m" else "≤"} {row["limits"][key]:g} {unit}'
                if row["headroom"][key] < 0:
                    line += " · 未通过"
            lines.append(line)
        position = row["extrema_m"].get("min_physical_road_margin")
        if position is not None:
            lines.append(f"最小余量位置 {position:.3f} m")
        if row["failed_checks"]:
            checks = dict(physical_road_margin="道路余量", speed_bounded="车速峰值",
                          steady_speed_error_max="稳态误差", course_tracking_heading_error_max="跟踪航向")
            lines.append("未通过项  " + "、".join(checks.get(k, k) for k in row["failed_checks"]))
    if reports and ui.interactive():
        return _result("天门山 · 本机诊断报告", lines, reports[0])
    ui.page("天门山 · 本机诊断报告", lines)
    ui.pause()


def _simulation_result(job):
    states = dict(idle="暂无任务", starting="正在启动", running="运行中", collecting="正在收集结果",
                  stopping="正在停止", interrupted="已中断", cancelled="已取消", timeout="已超时",
                  failed="执行失败", sampled="短测已采样", passed="本次通过", rejected="本次未通过",
                  unconfirmed="未确认")
    lines = ["远端状态  " + states.get(job["status"], "未知")]
    if "ticket" in job:
        lines.append("任务编号  " + job["ticket"])
    if "config" in job:
        lines.append(_simulation_label(job["config"]))
    if "progress_m" in job:
        lines.append(f'路线进度  {job["progress_m"]:.1f} m')
    elif job.get("latest"):
        seconds, distance, speed = job["latest"]
        lines.append(f"最近采样  {seconds:.1f} s  ·  行驶 {distance:.1f} m  ·  {speed:.2f} m/s")
    if job["status"] in plan5.ACTIVE:
        lines.append("退出终端不会停止仿真。请记下任务编号。")
        lines.append("断线后按原编号取回结果，避免重复启动。")
    if job.get("snapshot"):
        lines.append("已同步本机报告。单次结果不能证明稳健性。")
    _result("CarMaker · 天门山", lines, job)


def simulator():
    from . import console as ui
    op = ui.choose("CarMaker · 天门山下坡", [
        ("start", "设置仿真、检查方案或启动仿真"), ("report", "查看本机诊断报告"),
        ("status", "查询远端状态并同步结果"), ("fetch", "按任务编号取回远端结果"),
        ("stop", "按任务编号请求停止远端仿真")],
        intro=["检查方案和查看本机报告都无需联网。",
               "启动、查询、取回和停止仿真需要连接服务器 B1。"])
    if op == "report":
        return simulation_results()
    if op == "start":
        mode = ui.choose("选择定位方式", [("fusion", "融合定位"), ("ndt-only", "NDT 对照")])
        profile = ui.choose("选择性能配置", [
            (key, f"{key}  ·  规划限速 {v:g} m/s  ·  加速度上限 {a:g} m/s²")
            for key, (v, a) in plan5.PROFILES.items()],
            intro=["实际车速可能超出规划限速，请查看运行报告。"])
        scope = ui.choose("选择测试范围", [("smoke", "60 秒短测"), ("full", "全程")])
        return named_task(tm99_plan(mode, profile, scope))
    item = {}
    if op in ("stop", "fetch"):
        ticket = input("输入 B1 远端任务编号，回车取消 > ").strip()
        if not ticket:
            return
        require(plan5.TICKET.fullmatch(ticket), "任务编号需为 32 位小写十六进制")
        if op == "stop" and ui.choose("确认停止远端仿真", [("back", "取消"), ("stop", "请求停止")],
                                      intro=["B1 任务  " + ticket]) != "stop":
            return
        item["ticket"] = ticket
    from .simulation import Manager
    _simulation_result(Manager().handle(op, item))


def named_task(plan):
    """Use one reviewed plan for either offline verification or explicit execution."""
    from . import console as ui
    mission.validate(plan)
    req = plan["request"]
    env = req["environment"]
    require(env in ("carmaker", "replay"), "此入口仅支持仿真和回放")
    if env == "carmaker":
        title, action = "CarMaker · 天门山下坡", "在服务器 B1 上启动仿真"
        lines = ["Hooke2 · Pandar40", _simulation_label(req),
                 f'规划限速 {plan["limit_mps"]:g} m/s  ·  加速度上限 {plan["acceleration_mps2"]:g} m/s²',
                 "只检查本机仿真包。启动仿真需要连接 B1 和有效许可。"]
    else:
        title, action = "历史回放", "在本机开始回放"
        lines = [ACTIONS[req["action"]], "会话  " + req["episode"], "只读历史记录，不访问设备。"]
        if plan["use"] == "diagnostics_only":
            lines.append("该会话仅供诊断。")
    lines.append("计划摘要  " + plan["plan_sha256"][:12])
    while True:
        choice = ui.choose(title, [("verify", "检查方案"), ("run", action), ("details", "查看完整计划（JSON）")],
                           intro=lines)
        if choice == "details":
            _details(title, plan)
        elif choice == "verify":
            result = mission.execute(plan, dry_run=True)
            next_step = ("未启动仿真。启动时还需输入 SIM 确认。" if env == "carmaker"
                         else "尚未回放。选择在本机开始回放后可查看结果。")
            ui.page("检查通过", [next_step, "计划摘要  " + result["plan_sha256"][:12]])
            ui.pause()
        elif choice == "run":
            if env == "carmaker":
                if input("输入 SIM 在服务器 B1 上启动仿真，其他输入取消 > ").strip() == "SIM":
                    _simulation_result(mission.execute(plan))
            else:
                result = mission.execute(plan)
                _experiment_result(req["action"], result["result"], result)
            return


def _measure(value, unit):
    return "无有效样本" if value is None else f"{value:.3f} {unit}"


def _experiment_result(action, data, details=None):
    lines = ["会话  " + data["episode"]] if data.get("episode") else []
    if action in ("chain", "variants"):
        lines.append(f'配对 {data["paired"]} 条  ·  排除 {sum(data["excluded"].values())} 条')
        lines.append("平均绝对差  ·  规划目标与控制记录  /  对照输出与门控记录")
        labels = dict(first="首点", lookahead="前视点", recorded="控制记录", persistence="沿用车速")
        for row in data.get("variants", [data]):
            roles = " + ".join(labels.get(row[key], row[key]) for key in ("planner", "controller"))
            errors = [_measure(row[key], "m/s") for key in ("target_controller_mae_mps", "comparison_gate_mae_mps")]
            lines.append(f'{roles}  ·  {errors[0]}  /  {errors[1]}')
        lines.append("仅比较记录时刻的信号，无法推断改变控制后的轨迹。")
        if not data["paired"]:
            lines.append("没有可配对的数据，请选择其他会话。")
    elif action in ("straight", "replay"):
        metric = data["metric"]
        lines.append(f'有效反馈 {metric["valid"]}/{metric["feedback"]}  ·  速度平均绝对误差 '
                     + _measure(metric["value"], "m/s"))
        for key, row in data["trajectories"].items():
            label = {"straight": "直行", "turn": "转弯"}.get(key, key)
            lines.append(f'{label}  ·  {row["evaluated"]} 条  ·  相对定位估计的平均终点误差 '
                         + _measure(row["mean_endpoint_error_m"], "m"))
    elif action == "research":
        lines.extend(["合成输入自检通过，未训练模型。", "已检查  " + "、".join(data["probes"])])
    elif action == "audit":
        lines.extend([f'会话 {data["session"]}  ·  录制 {data["recording"]}  ·  运行 {data["outcome"]}',
                      "已核对封存文件" if data["verified_files"] else "缺少完整封存证据"])
    elif action == "assets":
        lines.extend([f'地图 {data["map_id"]}  ·  已核验 {data["verified_tiles"]} 个分块',
                      "路线与快照一致" if data["current_matches_snapshot"] else "当前资产与快照不一致"])
    elif action == "readiness":
        for key, label in (("rc", "RC"), ("hooke2", "Hooke2")):
            row = data[key]
            lines.append(f'{label}  ·  所需转角 {row["required_rad"]:.3f} / 上限 {row["limit_rad"]:.3f} rad'
                         f'  ·  {len(row["blockers"])} 项待解决')
        lines.append("仅核对历史路线，不授予实车权限。")
    elif action == "tune":
        lines.extend([f'预测误差改善量 {data["improvement_m"]:+.3f} m',
                      "同一会话内探索，未修改车辆参数。" if data["exploratory"] else "仅供离线评审。"])
    if data.get("use") == "diagnostics_only":
        lines.append("该会话仅供诊断，不能用于评分。")
    _result(ACTIONS[action], lines, details if details is not None else data)


def experiments():
    from . import console as ui
    from .experiments import run_action

    action = ui.choose("选择离线实验", ACTIONS.items(), intro=["只使用历史记录或合成输入，不连接车辆。"])
    path = None
    if action != "research":
        folder = ROOT / "data/episodes"
        paths = sorted((p for p in folder.iterdir() if EPISODE.fullmatch(p.name)
                        and not p.is_symlink() and (p / "manifests/session_manifest.json").is_file()),
                       reverse=True) if folder.is_dir() else []
        require(paths, "本机没有可用的会话。请检查 data/episodes 目录。")
        path = folder / ui.choose("选择会话", [(p.name, p.name) for p in paths],
                                  intro=[ACTIONS[action], "最近的会话排在前面。"])
    target = ui.choose("选择结果保存方式", [("direct", "只在终端查看，不保存"), ("local", "在本机计算并保存"),
                                          ("studio", "提交到已启动的本机网页实验台")], intro=[ACTIONS[action]])
    if target == "direct":
        if action in REPLAYS:
            return named_task(mission.resolve(dict(environment="replay", episode=path.name, action=action)))
        return _experiment_result(action, run_action(ROOT, action, path))

    from .jobs import local_request, request
    submit = local_request if target == "local" else request
    item = dict(action=action, episode=path.name if path else "")
    plan = submit("job-plan", item)
    where = "本机实验记录" if target == "local" else "本机网页实验台"
    lines = [ACTIONS[action] + "  ·  " + where, "请求摘要  " + plan["request_sha256"][:12]]
    if path:
        lines.insert(1, "会话  " + path.name)
    while True:
        decision = ui.choose("确认保存", [("submit", "开始实验并保存结果"), ("details", "查看完整请求（JSON）")], intro=lines)
        if decision == "submit":
            break
        _details("实验请求", plan)
    result = submit("submit", dict(item, ticket=uuid.uuid4().hex, expect=plan["request_sha256"]))
    states = dict(done="已完成", queued="排队中", running="执行中", failed="失败", cancelled="已取消",
                  interrupted="已中断")
    prefix = "--local " if target == "local" else ""
    _result(where, [ACTIONS[action] + "  ·  " + states.get(result.get("status"), "已提交"),
                    "实验编号  " + result["id"], "可用这条命令查看记录",
                    f'./AutoRacer jobs {prefix}get {result["id"]}'], result)
