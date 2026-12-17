"""Offline experiment history or an explicit connection to an existing local Studio."""
from uuid import uuid4

from .common import canonical, Invalid, parse, require


def request(op, data=None, port=8766):
    require(op in ("jobs", "job-plan", "submit", "retry", "job", "cancel", "compare", "export")
            and port in (8765, 8766),
            "未知实验接口")
    from http.client import HTTPConnection, HTTPException

    host = f"127.0.0.1:{port}"
    conn = HTTPConnection("127.0.0.1", port, timeout=20)
    try:
        body = None if data is None else canonical(data)
        conn.request("GET" if body is None else "POST", "/" + op, body,
                     {"Origin": "http://" + host, "Content-Type": "application/json"})
        response = conn.getresponse()
        value = parse(response.read(8 * 1024 * 1024))
        require(response.status == 200, "请求被拒绝，请核对任务、会话和版本")
        return value
    except (HTTPException, OSError):
        raise Invalid("实验台不可用，请核对端口或使用 ./AutoRacer studio --simulation") from None
    finally:
        conn.close()


def register(commands):
    from .experiments import ACTIONS
    group = commands.add_parser("jobs", help="本地保存与复查离线实验，或访问已启动的实验台")
    endpoint = group.add_mutually_exclusive_group()
    endpoint.add_argument("--local", action="store_true", help="独立本地历史，前台计算，无需启动网页服务")
    endpoint.add_argument("--port", type=int, choices=(8765, 8766), default=8766)
    actions = group.add_subparsers(dest="op", required=True)
    actions.add_parser("list")
    for name in ("preview", "submit"):
        command = actions.add_parser(name)
        command.add_argument("action", choices=tuple(ACTIONS))
        command.add_argument("episode", nargs="?", default="")
        command.add_argument("--parent")
        if name == "submit":
            command.add_argument("--ticket", help="32 位小写十六进制，同一请求重试时复用")
            command.add_argument("--expect", help="复核 preview 输出的 request_sha256")
    retry = actions.add_parser("retry")
    retry.add_argument("id")
    retry.add_argument("--ticket")
    for name in ("get", "cancel", "export"):
        actions.add_parser(name).add_argument("id")
    compare = actions.add_parser("compare")
    compare.add_argument("a")
    compare.add_argument("b")


def local_request(op, item=None):
    import sys
    import time
    from contextlib import closing
    from pathlib import Path
    from .queue import ACTIVE, Experiments, summary
    from .source import ROOT

    state = Path.home() / ".local/state/autoracer/local-jobs"
    with closing(Experiments(ROOT, state, local_mode=True)) as jobs:
        if op == "jobs":
            return jobs.list()
        result = jobs.handle(op, item)
        if op not in ("submit", "retry"):
            return result
        key = result["id"]
        if sys.stderr.isatty():
            print(f"实验 {key} · 另一个终端可用 ./AutoRacer jobs --local get {key} 查看", file=sys.stderr)
        try:
            row = jobs.get(key)
            while row["status"] in ACTIVE and not jobs.owner.closed:
                time.sleep(.05)
                row = jobs.get(key)
        except KeyboardInterrupt:
            jobs.cancel(key)
            raise
        return dict(summary(row), request_sha256=row["request_sha256"], execution_authorized=False)


def dispatch(args):
    op = {"list": "jobs", "get": "job", "preview": "job-plan"}.get(args.op, args.op)
    if op == "jobs":
        data = None
    elif op in ("job-plan", "submit"):
        require((args.action == "research") == (not args.episode), "研究自检不带会话，其他实验须指定会话 ID")
        data = dict(action=args.action, episode=args.episode, parent=args.parent)
        if op == "submit" and args.expect is not None:
            data["expect"] = args.expect
    elif op == "compare":
        data = dict(a=args.a, b=args.b)
    else:
        data = dict(id=args.id)
    if op in ("submit", "retry"):
        data["ticket"] = args.ticket or uuid4().hex
    result = local_request(op, data) if args.local else request(op, data, args.port)
    if op in ("submit", "retry"):
        result["ticket"] = data["ticket"]
    return result
