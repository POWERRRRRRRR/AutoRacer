"""Local gateway. HTTP callers can select known Plan 5 options, never an SSH destination."""
from pathlib import Path
import re
import subprocess
from tempfile import TemporaryDirectory
from threading import Lock, Thread
import time

from . import plan5
from .common import Invalid, canonical, digest, local, parse, require
from .tm99 import dashboard

HOME = Path.home() / ".local/state/autoracer"
SOCKET = HOME / "b1.sock"
HOSTS = HOME / "b1.hosts"
ARCHIVE = Path(__file__).resolve().parent.parent / "dist/tm99"
ERRORS = {
    "busy": "4090 正在运行其他仿真",
    "stale": "任务已结束或编号已变化，请刷新",
    "baseline": "4090 主机或 Plan 5 启动文件版本不符",
    "ticket": "没有找到指定的仿真",
    "config": "不支持该仿真配置",
}
MESSAGE = "4090 连接不可用。请在终端连接后刷新状态，远端任务可能仍在运行。"


def connect(target, port):
    require(re.fullmatch(r"[a-zA-Z0-9_.]+@[a-zA-Z0-9][a-zA-Z0-9.-]*", target)
            and 0 < port <= 65535, "invalid SSH destination")
    HOME.mkdir(mode=0o700, parents=True, exist_ok=True)
    require(not SOCKET.exists(), "SSH session already exists")
    return subprocess.call([
        "ssh", "-fNM", "-S", str(SOCKET), "-o", "ControlPersist=8h",
        "-o", "ServerAliveInterval=30", "-o", f"UserKnownHostsFile={HOSTS}",
        "-p", str(port), target,
    ])


def verify_local():
    from scripts.pack_plan5 import pack
    with TemporaryDirectory(prefix="autoracer-version-") as tmp:
        require(pack(Path(tmp) / "bundle") == plan5.BUNDLE,
                "本地源码与仿真部署版本不同，请重新构建并验证部署")


def request(op, ticket="", config=None):
    require(op in ("status", "start", "stop", "fetch", "route"), "unknown operation")
    require(isinstance(ticket, str) and (plan5.TICKET.fullmatch(ticket) if op not in ("status", "route")
                                         else ticket == ""), "invalid ticket")
    require(plan5.valid(config) if op == "start" else config is None, "invalid simulation")
    if op == "start":
        # Refuse to run an earlier deployment when local product sources changed.
        verify_local()
    require(SOCKET.is_socket(), MESSAGE)
    # An absent master must never fall back to password prompts or another host.
    code = Path(plan5.__file__).read_bytes()
    # Transport a JSON request, keeping all argument values outside the Python syntax.
    payload = canonical([op, ticket, config]).hex()
    call = f"\nprint(json.dumps(dispatch(*json.loads(bytes.fromhex('{payload}'))), allow_nan=False))\n"
    # An SSH timeout does not tell us whether the remote process accepted a start.
    # Retry reads only. Preserve the original handle for explicit reconciliation.
    failure = MESSAGE + (f" 用 ./AutoRacer sim fetch {ticket} 核对。" if ticket else "")
    for attempt in range(2):
        try:
            result = subprocess.run(
                ["ssh", "-F", "/dev/null", "-S", str(SOCKET), "-o", "ProxyCommand=false",
                 "-o", "BatchMode=yes", "b1", "python3 -B -S -"],
                input=code + call.encode(), timeout=15, capture_output=True,
            )
            if result.returncode == 0:
                break
        except (OSError, subprocess.TimeoutExpired):
            pass
        if attempt or op not in ("status", "fetch", "route"):
            raise Invalid(failure)
    require(len(result.stdout) < 2_000_000, failure)
    data = parse(result.stdout)
    if "error" in data:
        raise Invalid(ERRORS.get(data["error"], MESSAGE))
    if op not in ("status", "route"):
        require(ticket == data.get("ticket"), "wrong simulation ticket")
    if op == "start":
        require(config == data.get("config") and data.get("launcher") == plan5.BUNDLE,
                "wrong simulation configuration or deployment")
    return data


def archive(job, folder):
    """Validate before publishing. Keep the producer digest separate from run metadata."""
    report = job["report"]
    config = job["config"]
    session = job["session"]
    require(plan5.valid(config) and plan5.TICKET.fullmatch(job["ticket"])
            and plan5.SESSION.fullmatch(session) and report["session"] == session
            and report["fixed_assets_sha256"] == plan5.REPORT_ASSETS.get(job["launcher"])
            and report["road_extents_sha256"] == plan5.ROAD_SHA
            and job["launcher"] in plan5.REPORT_ASSETS and job["confirmed"] is True
            and job["limit_mps"] == plan5.LIMITS[config["profile"]]
            and report["contract"] == job["contract"] and report["runtime"] == job["runtime"]
            and report["variant"] == ("fusion" if config["localization"] == "fusion" else "ndt-control")
            and report["proxy_sha256"] == "39a3b280d88bebfc72ad8b513ca29119f0ca84ca28de049be66399c7f4e3d0d1",
            "仿真回读与任务不一致")
    body = dict(report)
    producer = body.pop("snapshot_sha256")
    require(producer == digest(canonical(body)), "仿真报告摘要不符")
    body["managed"] = dict(producer=producer, **{k: job[k] for k in
                            ("ticket", "config", "limit_mps", "launcher", "exit", "status", "started", "finished")})
    body["snapshot_sha256"] = digest(canonical(body))
    name = session + ".json"
    folder.mkdir(parents=True, exist_ok=True, mode=0o700)
    target = folder / name
    payload = canonical(body)
    if target.exists():
        require(not target.is_symlink() and target.read_bytes() == payload, "仿真快照冲突")
        return
    with TemporaryDirectory(dir=folder) as temp:
        pending = Path(temp) / name
        pending.write_bytes(payload)
        pending.chmod(0o600)
        dashboard(temp)
        try:
            target.hardlink_to(pending)
        except FileExistsError:
            require(not target.is_symlink() and target.read_bytes() == pending.read_bytes(),
                    "并发归档内容冲突")


def remember(job, folder):
    """Record terminal attempts including cancellations that have no report."""
    require(plan5.TICKET.fullmatch(job["ticket"]) and plan5.valid(job["config"]), "invalid attempt")
    folder.mkdir(mode=0o700, parents=True, exist_ok=True)
    require(not folder.is_symlink(), "invalid attempts folder")
    target = folder / (job["ticket"] + ".json")
    record = {k: job[k] for k in ("ticket", "session", "status", "started", "finished",
              "config", "exit", "snapshot", "event", "contract", "progress_m", "confirmed") if k in job}
    data = canonical(dict(record=record, sha256=digest(canonical(record))))
    if target.exists() and isinstance(record.get("event"), dict):
        # Older collectors did not recognize some timeout reasons. Keep their
        # immutable record and attach only the newly decoded clock witness.
        prior = dict(record, event=None)
        base_hash = digest(canonical(prior))
        if local(folder, target.name).read_bytes() == canonical(dict(record=prior, sha256=base_hash)):
            folder = folder / "timing"
            folder.mkdir(mode=0o700, exist_ok=True)
            require(not folder.is_symlink(), "invalid evidence folder")
            target = folder / target.name
            detail = dict(attempt_sha256=base_hash, event=record["event"])
            data = canonical(dict(record=detail, sha256=digest(canonical(detail))))
    if target.exists():
        require(local(folder, target.name).read_bytes() == data, "任务记录冲突")
        return
    with TemporaryDirectory(dir=folder) as tmp:
        pending = Path(tmp) / "record"
        pending.write_bytes(data)
        pending.chmod(0o600)
        try:
            target.hardlink_to(pending)
        except FileExistsError:
            require(not target.is_symlink() and target.read_bytes() == pending.read_bytes(),
                    "并发归档内容冲突")


def attempts(folder):
    entries = []
    require(not folder.is_symlink(), "invalid attempts folder")
    for path in folder.glob("*.json"):
        data = parse(local(folder, path.name).read_bytes())
        row = data["record"]
        require(path.stem == row["ticket"] and plan5.TICKET.fullmatch(path.stem)
                and data["sha256"] == digest(canonical(row)), "invalid attempt")
        detail = folder / "timing" / path.name
        if detail.exists():
            evidence = parse(local(folder, "timing/" + path.name).read_bytes())
            item = evidence["record"]
            require(evidence["sha256"] == digest(canonical(item)) and row.get("event") is None
                    and item["attempt_sha256"] == data["sha256"], "timing evidence mismatch")
            row["event"] = item["event"]
        entries.append(row)
    return sorted(entries, key=lambda r: r["started"], reverse=True)


class Manager:
    def __init__(self, folder=ARCHIVE, monitor=False):
        self.folder = folder
        self.lock = Lock()
        self.monitor = monitor
        self.watching = set()

    def _watch(self, ticket):
        # Collect even if the tab closes. A reconnect explicitly reconciles lost status.
        try:
            while True:
                time.sleep(5)
                if self.handle("fetch", {"ticket": ticket})["status"] not in plan5.ACTIVE:
                    return
        except (Invalid, OSError, LookupError, ValueError):
            return
        finally:
            with self.lock:
                self.watching.discard(ticket)

    def handle(self, op, item):
        keys = {"start": {"ticket", "config"}, "stop": {"ticket"}, "status": set(), "route": set(),
                "fetch": {"ticket"}}
        require(op in keys and isinstance(item, dict) and item.keys() == keys[op], "invalid command")
        with self.lock:
            job = request(op, **item)
            if job.get("snapshot"):
                archive(job, self.folder)
                job.pop("report")
            if "ticket" in job:
                ticket = job["ticket"]
                if job["status"] not in plan5.ACTIVE:
                    remember(job, self.folder / "attempts")
                elif self.monitor and op != "fetch" and ticket not in self.watching:
                    self.watching.add(ticket)
                    Thread(target=self._watch, args=(ticket,), daemon=True).start()
            return job
