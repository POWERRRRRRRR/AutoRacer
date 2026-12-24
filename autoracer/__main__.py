"""AutoRacer command line. No raw exception, profile, or log contents on stdout."""

import argparse
import csv
import json
from pathlib import Path
import sqlite3
import struct
import sys

from .common import Invalid, local, parse
from .compose import preview


class Parser(argparse.ArgumentParser):
    def error(self, message):
        self.exit(2, "Invalid arguments. See python3 -m autoracer --help\n")


def main(argv=None):
    parser = Parser(prog="autoracer", description="AutoRacer · 任务解析、离线复核与执行")
    argv = sys.argv[1:] if argv is None else argv
    if argv[:1] == ["sim"] and argv[1:2] and argv[1] in ("pix", "indoor", "stage"):
        from .simulation import run_external
        try:
            return run_external(argv[1:])
        except (Invalid, OSError, ValueError) as error:
            print(json.dumps({"error": str(error)}, ensure_ascii=False), file=sys.stderr)
            return 2
    if not argv:
        argv = ["menu"]
    commands = parser.add_subparsers(dest="command", required=True)
    from . import jobs
    jobs.register(commands)
    verify = commands.add_parser("verify", help="隔离复验、构建后测试或空目录恢复")
    verify.add_argument("suite", nargs="?", default="offline", choices=("offline", "rc", "full", "delivery"))
    commands.add_parser("export-runtime", help="导出可离线安装的版本化产品包").add_argument("output", type=Path)
    commands.add_parser("menu", help="AutoRacer 统一终端")
    commands.add_parser("variants", help="同窗交叉对照规划与控制").add_argument("episode", type=Path)
    commands.add_parser("system", help="本仓版本、环境和实际可选项").add_argument(
        "--check", action="store_true", help="核查全部路线和当前部署的仿真报告")
    commands.add_parser("tasks", help="查看命名任务")
    commands.add_parser("maintenance", help="设备检查与采集").add_argument("-v", "--verbose", action="store_true")
    commands.add_parser("preview", help="check a synthetic JSON configuration").add_argument(
        "file", type=Path
    )
    commands.add_parser("audit", help="verify one historical episode").add_argument("episode", type=Path)
    assets = commands.add_parser("assets", help="compare recorded and current assets")
    assets.add_argument("episode", type=Path)
    assets.add_argument("product", type=Path, nargs="?", default=Path(__file__).resolve().parents[1])
    replay = commands.add_parser("replay", help="replay approved data streams offline")
    replay.add_argument("episode", type=Path)
    replay.add_argument("--straight-only", action="store_true")
    commands.add_parser("matrix", help="check nine synthetic localization and avoidance combinations")
    commands.add_parser("research", help="exercise isolated research contracts").add_argument("--adapter")
    commands.add_parser("baseline", help="audit imported source and model provenance").add_argument(
        "product", type=Path, nargs="?", default=Path(__file__).resolve().parents[1]
    )
    chain = commands.add_parser("chain", help="align recorded planner, controller and gate")
    chain.add_argument("episode", type=Path)
    chain.add_argument("--planner", choices=["first", "lookahead"], default="first")
    chain.add_argument("--controller", choices=["recorded", "persistence"], default="recorded")
    ready = commands.add_parser("readiness", help="compare vehicle constraints without execution")
    ready.add_argument("episode", type=Path)
    ready.add_argument("product", type=Path, nargs="?", default=Path(__file__).resolve().parents[1])
    fitting = commands.add_parser("tune", help="fit and hold out a yaw-rate predictor")
    fitting.add_argument("episode", type=Path)
    fitting.add_argument("--holdout", type=Path, help="独立留出会话目录")
    commands.add_parser("profiles", help="rank a fixed search and holdout grid").add_argument(
        "file", type=Path
    )
    snap = commands.add_parser("tm99-snapshot", help="summarize one server session")
    snap.add_argument("folder", type=Path)
    snap.add_argument("--road", type=Path, help="recompute margin from the matching road_extents.csv")
    commands.add_parser("tm99-history", help="check archived v4 report pairs").add_argument(
        "folder", type=Path
    )
    report = commands.add_parser("tm99", help="check a Plan 5 results directory")
    report.add_argument("folder", type=Path)
    report.add_argument("--road", type=Path, help="recompute margin from the matching road_extents.csv")
    campaign = commands.add_parser("campaign", help="fingerprint a TM99 plan or evaluate paired results")
    campaign.add_argument("plan", type=Path)
    campaign.add_argument("attempts", nargs="?", type=Path)
    from .routes import MODES
    plan_cmd = commands.add_parser("plan", help="按任务名、任务文件或车辆选择预览")
    run = commands.add_parser("run", help="执行任务。车辆任务直接连接实车，行驶须另按 S",
                              description="车辆任务会直接连接实车。仅检查方案请加 --dry-run。")
    for sub in (plan_cmd, run):
        sub.add_argument("task", nargs="?", help="已登记任务名，或配合 --vehicle 指定地图 ID")
        sub.add_argument("--config", type=Path, help="任务 JSON 文件")
        sub.add_argument("--vehicle")
        sub.add_argument("--localization", choices=MODES)
        sub.add_argument("--avoidance", choices=("off", "shadow", "enabled"))
        performance = sub.add_mutually_exclusive_group()
        performance.add_argument("--profile", metavar="ID", help="选择车辆已有的性能配置 ID")
        performance.add_argument("--speed-limit-mps", type=float,
                                 help="仅供离线研究，按数值收紧车辆限速" if sub is plan_cmd else argparse.SUPPRESS)
    plan_cmd.add_argument("--save", type=Path, help="将已复核请求另存为个人 JSON 文件")
    commands.add_parser("session", help="按会话编号核查 RC 运行和清理证据").add_argument("episode")
    study = commands.add_parser("performance", help="离线比较更低的 RC 限速，不修改现场参数")
    study.add_argument("--config", type=Path, required=True)
    study.add_argument("--limits-mps", nargs="+", type=float, required=True)
    run.add_argument("--dry-run", action="store_true", help="复核当前计划，无设备、网络或启动动作")
    run.add_argument("--ticket", help="仿真重试时复用的 32 位小写十六进制任务号")
    run.add_argument("--expect", help="只接受与预览一致的计划 SHA-256")
    routes = commands.add_parser("routes", help="list local map/course pairs or screen both chassis")
    routes.add_argument("map", nargs="?")
    routes.add_argument("--workspace", type=Path, default=Path(__file__).resolve().parents[1])
    login = commands.add_parser("connect", help="open the private B1 OpenSSH session")
    login.add_argument("target", help="user@host")
    login.add_argument("--port", type=int, default=50065)
    sim = commands.add_parser("sim", help="CarMaker · 4090 隔离仿真")
    actions = sim.add_subparsers(dest="operation", required=True)
    bind = actions.add_parser("bind", help="绑定独立的 AutoRacerSim 安装")
    bind.add_argument("release", type=Path)
    bind.add_argument("--expect", required=True)
    actions.add_parser("status")
    actions.add_parser("report", help="离线读取当前部署的天门山诊断结果")
    for operation in ("stop", "fetch"):
        actions.add_parser(operation).add_argument("ticket")
    launch = actions.add_parser("start")
    sim_preview = actions.add_parser("plan")
    sim_preview.add_argument("localization", choices=("fusion", "ndt-only"))
    launch.add_argument("localization", choices=("fusion", "ndt-only"))
    from .plan5 import PROFILES
    for sub in (launch, sim_preview):
        sub.add_argument("--profile", choices=tuple(PROFILES), required=True)
        sub.add_argument("--scope", choices=("smoke", "full"), default="smoke")
    desk = commands.add_parser("studio", help="loopback-only experiment console")
    desk.add_argument("--workspace", type=Path, default=Path(__file__).resolve().parents[1])
    desk.add_argument("--simulation", action="store_true", help="enable B1 Plan 5 diagnostics on port 8766")
    desk.add_argument("--state", type=Path)
    desk.add_argument("--port", type=int)
    args = parser.parse_args(argv)
    try:
        ok = True
        if args.command == "menu":
            from .console import console
            return console()
        if args.command == "maintenance":
            from .console import Back, maintenance
            try:
                maintenance(args.verbose)
            except Back:
                pass
            return 0
        if args.command == "tasks":
            from .console import task_labels
            for name, label in task_labels().items():
                print(f"{name:<17} {label}")
            return 0
        if args.command == "verify":
            import subprocess
            command = ([sys.executable, "-B", "-S", "-m", "tests.delivery"] if args.suite == "delivery"
                       else ["bash", "tests/verify_isolation.sh"] +
                       ([] if args.suite == "offline" else ["--" + args.suite]))
            return subprocess.call(command, cwd=Path(__file__).resolve().parents[1])
        if args.command == "jobs":
            out = jobs.dispatch(args)
            if args.local and args.op in ("submit", "retry"):
                ok = out.get("status") == "done"
        elif args.command == "session":
            from .lifecycle import session
            from .source import ROOT
            out = session(ROOT, args.episode)
            ok = out["status"] == "completed"
        elif args.command == "system":
            from .operations import inventory, system_state
            out = inventory() if args.check else system_state()
        elif args.command == "studio":
            from .console import studio_server
            serve = studio_server()

            home = Path.home() / ".local/state/autoracer"
            state = args.state or (home / "sim" if args.simulation else home)
            port = args.port if args.port is not None else (8766 if args.simulation else 8765)
            serve(args.workspace, state, port, simulation=args.simulation)
            return 0
        elif args.command == "performance":
            from .mission import load, resolve
            from .rc import projections
            out = projections(resolve(load(args.config)), args.limits_mps)
        elif args.command in ("plan", "run"):
            from .mission import execute, load, named, resolve, save, templates
            from .common import require
            require(args.command != "run" or args.dry_run or args.speed_limit_mps is None,
                    "数字限速仅供离线研究，运行车辆任务请使用 --profile")
            overrides = any(x is not None for x in (args.vehicle, args.localization, args.avoidance,
                                                      args.profile, args.speed_limit_mps))
            if args.config is not None:
                require(not overrides and args.task is None, "任务文件不允许叠加命令行覆盖")
                request = load(args.config)
            elif not overrides:
                request = named(args.task)
            else:
                require(all((args.task, args.vehicle, args.localization)) and args.task not in templates(),
                        "自选任务请指定地图 ID、底盘和定位。命名任务不接受临时覆盖")
                request = dict(environment="vehicle", map=args.task, vehicle=args.vehicle,
                               localization=args.localization, avoidance=args.avoidance or "off")
                if args.profile is not None:
                    request["profile"] = args.profile
                if args.speed_limit_mps is not None:
                    request["speed_limit_mps"] = args.speed_limit_mps
            out = resolve(request)
            if args.command == "plan" and args.save:
                save(out, args.save)
            if args.command == "run":
                require(args.expect is None or args.expect == out["plan_sha256"], "与预览的方案不一致")
                context = {}
                if args.ticket is not None:
                    from .plan5 import TICKET
                    require(out["request"]["environment"] == "carmaker" and TICKET.fullmatch(args.ticket),
                            "任务号仅适用于仿真，需 32 位小写十六进制")
                    context["ticket"] = args.ticket
                if out["request"]["environment"] == "vehicle" and not args.dry_run:
                    from .console import run_vehicle
                    out = run_vehicle(out)
                else:
                    out = execute(out, dry_run=args.dry_run, **context)
                if out.get("status") in ("cancelled", "failed", "legacy", "unsealed", "unverified",
                                        "timeout", "unconfirmed", "interrupted", "rejected", "no_valid_samples"):
                    ok = False
        elif args.command == "routes":
            from .routes import catalog, inspect_route

            product = args.workspace
            out = inspect_route(product, args.map) if args.map else catalog(product)
            if args.map:
                out["shape"].pop("points")
        elif args.command == "export-runtime":
            from tests.delivery import snapshot
            from .common import digest
            data = snapshot()
            with args.output.open("xb") as file:
                file.write(data)
            from .plan5 import PROFILE
            out = dict(artifact=str(args.output.resolve()), sha256=digest(data), profile=PROFILE)
        elif args.command == "connect":
            from .simulation import connect

            return connect(args.target, args.port)
        elif args.command == "sim":
            from .mission import execute
            from .simulation import Manager

            item = {}
            if args.operation == "bind":
                from .simulation import bind
                out = bind(args.release, args.expect)
            elif args.operation == "report":
                from .operations import ROOT, coverage
                out = coverage(ROOT / "dist/tm99")
            elif args.operation in ("start", "plan"):
                from .console import tm99_plan
                out = tm99_plan(args.localization, args.profile, args.scope)
                if args.operation == "start":
                    out = execute(out)
            elif args.operation in ("stop", "fetch"):
                item = dict(ticket=args.ticket)
            if args.operation not in ("plan", "start", "bind", "report"):
                out = Manager().handle(args.operation, item)
        elif args.command == "matrix":
            from .pipeline import matrix

            out = matrix(parse(Path(__file__).with_name("preview.json").read_bytes()))
        elif args.command == "research":
            from .research import exercise

            out = exercise(args.adapter)
        elif args.command == "baseline":
            from .integration import provenance

            out = provenance(args.product)
            ok = not out["blockers"]
        elif args.command == "readiness":
            from .integration import readiness

            out = readiness(args.product, args.episode)
            ok = not (out["rc"]["blockers"] or out["hooke2"]["blockers"])
        elif args.command in ("variants", "chain", "replay"):
            from .experiments import run_action
            options = dict(planner=args.planner, controller=args.controller) if args.command == "chain" else {}
            action = "straight" if args.command == "replay" and args.straight_only else args.command
            out = run_action(None, action, args.episode, **options)
            ok = (out["paired"] if "paired" in out else out["metric"]["valid"]) > 0
        elif args.command == "tune":
            from .tuning import tune

            out = tune(args.episode, holdout=args.holdout)
        elif args.command == "profiles":
            from .campaign import select_profile

            doc = parse(local(args.file.parent, args.file.name).read_bytes())
            out = select_profile(doc["protocol"], doc["candidates"])
        elif args.command == "tm99-snapshot":
            from .tm99 import capture

            out = capture(args.folder, args.road)
        elif args.command == "tm99-history":
            from .tm99 import history

            out = history(args.folder)
        elif args.command == "tm99":
            from .tm99 import summarize

            out = summarize(args.folder, args.road)
            ok = out["contract"] == "PASS"
        elif args.command == "campaign":
            from .campaign import evaluate, plan_hash

            plan = parse(local(args.plan.parent, args.plan.name).read_bytes())
            if args.attempts:
                out = evaluate(plan, parse(local(args.attempts.parent, args.attempts.name).read_bytes()))
                ok = out["metrics_met"]
            else:
                out = dict(plan_sha256=plan_hash(plan), execution_authorized=False)
        elif args.command == "preview":
            out = preview(parse(local(args.file.parent, args.file.name).read_bytes()))
            ok = out["status"] == "match"
        elif args.command == "audit":
            from .episode import audit

            out = audit(args.episode)
            ok = True  # classification succeeded, regardless of driving outcome
        elif args.command == "assets":
            from .assets import inspect_assets

            out = inspect_assets(args.episode, args.product)
            ok = (
                out["current_matches_snapshot"]
                and out["geometry"]["nominal_feasible"]
                and "conflict" not in out["readbacks"].values()
            )
        else:
            raise Invalid("未知命令")
        payload = json.dumps(out, ensure_ascii=False, sort_keys=True, indent=2, allow_nan=False)
    except (KeyboardInterrupt, EOFError):
        return 130
    except Invalid as e:
        print(json.dumps({"error": str(e)}, ensure_ascii=False), file=sys.stderr)
        return 2
    except (
        OSError,
        TypeError,
        ValueError,
        LookupError,
        AttributeError,
        ArithmeticError,
        RecursionError,
        sqlite3.Error,
        struct.error,
        csv.Error,
    ):
        print('{"error":"missing, malformed or unsupported input"}', file=sys.stderr)
        return 2
    print(payload)
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
