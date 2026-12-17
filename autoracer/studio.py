"""Local-only experiment console. No client-supplied filesystem paths or commands."""

from http.server import HTTPServer, BaseHTTPRequestHandler
from pathlib import Path
import sqlite3

from .common import Invalid, canonical, parse, require
from .compose import preview
from .experiments import ACTIONS
from .queue import Experiments, compare, export, revision, summary

HERE = Path(__file__).resolve().parent


def config():
    return parse((HERE / "preview.json").read_bytes())


def resolve(selection):
    doc = config()
    selection = dict(selection)
    if selection.get("profile") == "custom":
        doc["profiles"].append(dict(id="custom", version=1, maximum_mps=selection.pop("maximum_mps")))
    doc["request"] = selection
    return preview(doc)


def serve(workspace, state, port, simulation=False):
    if simulation:
        from .simulation import Manager

        manager = Manager(monitor=True)

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def reply(self, content, kind="application/json", status=200):
            body = canonical(content) if kind == "application/json" else content
            self.send_response(status)
            self.send_header("Content-Type", kind + "; charset=utf-8")
            self.send_header(
                "Content-Security-Policy",
                "default-src 'self'; frame-ancestors 'none'; object-src 'none'",
            )
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.headers.get("Host") != address:
                return self.reply({}, status=403)
            if self.path in ("/", "/studio.css", "/studio.js"):
                name, kind = {
                    "/": ("studio.html", "text/html"),
                    "/studio.css": ("studio.css", "text/css"),
                    "/studio.js": ("studio.js", "application/javascript"),
                }[self.path]
                return self.reply((HERE / name).read_bytes(), kind)
            if self.path == "/simulations":
                from .tm99 import dashboard

                try:
                    from .simulation import attempts

                    folder = HERE.parent / "dist/tm99"
                    from .operations import coverage
                    archive = dashboard(folder)
                    return self.reply(dict(**archive, attempts=attempts(folder / "attempts"),
                                           deployment=coverage(folder, archive["runs"])))
                except (
                    Invalid,
                    LookupError,
                    ValueError,
                    TypeError,
                    AttributeError,
                    ArithmeticError,
                    OSError,
                ):
                    return self.reply(dict(error="仿真摘要校验失败"), status=400)
            if self.path == "/routes":
                from .routes import catalog

                return self.reply(catalog(jobs.root))
            if self.path == "/system":
                from .operations import system_state
                try:
                    return self.reply(system_state(jobs.root))
                except (ValueError, KeyError, OSError, TypeError):
                    return self.reply(dict(error="本仓安装或源码清单无效"), status=400)
            if self.path == "/context":
                from .plan5 import PROFILES

                return self.reply(dict(config=config(), episodes=jobs.episodes(), simulation=simulation,
                                       sim_profiles=PROFILES, actions=ACTIONS))
            if self.path == "/jobs":
                return self.reply(jobs.list())
            return self.reply({}, status=404)

        def do_POST(self):
            if (
                self.headers.get("Host") != address
                or self.headers.get("Origin") != "http://" + address
                or self.headers.get("Content-Type") != "application/json"
            ):
                return self.reply({}, status=403)
            try:
                size = int(self.headers.get("Content-Length", "0"))
                require(0 < size <= 8192, "request size")
                item = parse(self.rfile.read(size))
                if self.path == "/plan":
                    from .operations import review
                    result = review(jobs.root, item)
                elif self.path == "/sim/plan":
                    from .operations import simulation_plan
                    result = simulation_plan(item)
                elif self.path == "/route":
                    from .routes import inspect_route

                    from .operations import route_options
                    result = inspect_route(jobs.root, item["map"])
                    result["options"] = {key: route_options(result, key, item["map"], jobs.root)
                                         for key in result["models"]}
                elif simulation and self.path in ("/sim/status", "/sim/start", "/sim/stop", "/sim/fetch", "/sim/route"):
                    if self.path == "/sim/start":
                        from .mission import execute
                        from .operations import simulation_plan
                        from .plan5 import TICKET
                        require(set(item) == {"config", "ticket", "plan_sha256"}
                                and TICKET.fullmatch(item["ticket"]), "无效的仿真请求")
                        plan = simulation_plan(item["config"])
                        require(plan["plan_sha256"] == item["plan_sha256"], "仿真方案已变更，请重新预览")
                        result = execute(plan, manager=manager, ticket=item["ticket"])
                    else:
                        result = manager.handle(self.path[5:], item)
                elif self.path == "/preview":
                    result = resolve(item)
                elif self.path in ("/job-plan", "/submit", "/retry", "/job", "/cancel", "/compare", "/export"):
                    result = jobs.handle(self.path[1:], item)
                else:
                    return self.reply({}, status=404)
            except Invalid as exc:
                return self.reply(dict(error=str(exc)), status=400)
            except (LookupError, TypeError, ValueError, AttributeError, OSError, sqlite3.Error):
                return self.reply(dict(error="invalid request"), status=400)
            self.reply(result)

    require(0 <= port <= 65535, "port")
    with HTTPServer(("127.0.0.1", port), Handler) as server:
        address = f"127.0.0.1:{server.server_port}"
        jobs = Experiments(workspace, state)
        print("http://" + address, flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            jobs.close()
