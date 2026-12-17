"""Read-only research experiments. Requests select a registered name, never a module or path."""

from dataclasses import asdict, dataclass
from math import dist
from pathlib import Path
import re
from time import monotonic_ns
from types import MappingProxyType

from .common import Invalid, canonical, digest, identifier, local, number, parse, require
from .trajectory import Observation


@dataclass(frozen=True)
class Sample:
    visible_ns: int
    value: object


@dataclass(frozen=True)
class Adapter:
    """Product-side registration. An extension is a sibling research_<name>.py with infer(data, now_ns)."""
    name: str
    family: str
    version: str
    sha256: str
    timeout_ms: int = 1000


# The host owns each role's capabilities. Registering code cannot add a channel or an output type.
ROLES = {
    "e2e": (("front", "calibration", "state"), "trajectory"),
    "vla": (("front", "calibration", "state", "instruction", "instruction_version"), "intent"),
    "wm": (("state", "actions"), "prediction"),
    "rua": (("tool",), "intent"),
}
AGE_NS = 250_000_000
PACKAGE = Path(__file__).resolve().parent
BUILTINS = tuple(Adapter(k, k, "fixture-1", "") for k in ROLES)


def _trusted(entry):
    return any(entry is probe for probe in BUILTINS)


def registry(*entries):
    """No imports, file reads or process starts for unselected adapters."""
    result = {}
    for entry in entries:
        require(type(entry) is Adapter and isinstance(entry.name, str)
                and re.fullmatch("[a-z][a-z0-9_]{0,39}", entry.name)
                and entry.name not in result and entry.family in ROLES and identifier(entry.version)
                and type(entry.timeout_ms) is int and 1 <= entry.timeout_ms <= 5000,
                "invalid or duplicate research adapter")
        if not _trusted(entry):
            require(entry.name not in (*ROLES, "probes") and isinstance(entry.sha256, str)
                    and re.fullmatch("[0-9a-f]{64}", entry.sha256), "unbound research source")
        result[entry.name] = entry
    return MappingProxyType(result)


ADAPTERS = registry(*BUILTINS)


def _payload(channels, streams, now):
    require(type(streams) is dict and streams.keys() == set(channels), "missing or undeclared channel")
    values = {}
    for key in channels:
        sample = streams[key]
        require(type(sample) is Sample and type(sample.visible_ns) is int
                and max(0, now - AGE_NS) <= sample.visible_ns <= now, "stale or future input")
        value = sample.value
        if key == "state":
            require(type(value) is Observation and type(value.sample_ns) is type(value.visible_ns) is int
                    and max(0, now - AGE_NS) <= value.sample_ns <= value.visible_ns <= sample.visible_ns
                    and all(number(x) for x in vars(value).values()), "inconsistent state time or value")
            value = asdict(value)
        elif key == "front":
            require(type(value) is tuple and len(value) == 4
                    and all(type(v) is int and 0 <= v <= 255 for v in value), "front image")
        elif key == "actions":
            require(type(value) is tuple and len(value) == 3 and all(map(number, value)), "action sequence")
        elif key == "tool":
            require(value == "list_summary_fields", "unapproved tool")
        elif key == "instruction":
            require(value in ("inspect_route", "explain_gap"), "unsupported intent")
        elif key == "instruction_version":
            require(value == "intent-v1", "unknown instruction version")
        elif key == "calibration":
            require(value == "synthetic-camera-v1", "camera calibration")
        else:
            raise Invalid("unknown channel")
        values[key] = value
    return parse(canonical(values))


# The four pure product probes run without any site package. Additional, explicitly reviewed
# sources receive one frame per isolated interpreter. No host home, product tree, devices,
# ROS environment, network, writable mounts or inherited terminal are present.
_WORKER = """
import json, resource, runpy, sys
for key, limit in [(resource.RLIMIT_AS, 128 << 20), (resource.RLIMIT_FSIZE, 65536),
                   (resource.RLIMIT_NPROC, 0), (resource.RLIMIT_CPU, 5)]:
    resource.setrlimit(key, (limit, limit))
def guard(event, args):
    if event.startswith(('socket.', 'subprocess.', 'os.fork', 'os.exec', 'os.spawn', 'os.system')):
        raise PermissionError()
sys.addaudithook(guard)
data, now = json.load(sys.stdin)
result = runpy.run_path('/extension.py')['infer'](data, now)
json.dump(result, sys.stdout, allow_nan=False)
"""


def _isolated(source, payload, now, timeout_ms):
    import subprocess
    import sys
    from tempfile import TemporaryFile

    python = Path("/usr/bin/python3")
    lib = "/lib/" + sys.implementation._multiarch
    stdlib = "/usr/lib/" + python.resolve().name
    try:
        with TemporaryFile() as code, TemporaryFile() as output:
            code.write(source)
            code.seek(0)
            args = ["/usr/bin/bwrap", "--unshare-all", "--die-with-parent", "--new-session", "--clearenv",
                    "--ro-bind", lib, lib, "--ro-bind", stdlib, stdlib, "--ro-bind", python, python]
            for loader in ("/lib/ld-linux-aarch64.so.1", "/lib64/ld-linux-x86-64.so.2"):
                args.extend(("--ro-bind-try", loader, loader))
            args.extend(("--ro-bind-data", str(code.fileno()), "/extension.py", "--remount-ro", "/",
                         python, "-I", "-B", "-S", "-c", _WORKER))
            result = subprocess.run(args, env={}, input=canonical([payload, now]), pass_fds=(code.fileno(),),
                                    stdout=output, stderr=subprocess.DEVNULL, timeout=timeout_ms / 1000)
            require(result.returncode == 0, "isolated research adapter failed")
            output.seek(0)
            raw = output.read(65537)
            require(0 < len(raw) <= 65536, "invalid research result size")
            return parse(raw)
    except subprocess.TimeoutExpired:
        raise Invalid("research deadline exceeded") from None
    except OSError:
        raise Invalid("isolated research runtime unavailable") from None


def _trajectory(candidate, state, now):
    require(type(candidate) is dict and set(candidate) == {
        "source", "frame", "sample_ns", "generated_ns", "valid_until_ns", "execution_authorized", "points"
    } and identifier(candidate["source"]) and candidate["frame"] == "map"
        and candidate["execution_authorized"] is False
        and all(type(candidate[key]) is int for key in ("sample_ns", "generated_ns", "valid_until_ns"))
        and candidate["sample_ns"] == state["sample_ns"] and candidate["generated_ns"] == now
        and candidate["valid_until_ns"] == state["sample_ns"] + 1_000_000_000,
        "invalid trajectory metadata")
    points = candidate["points"]
    require(type(points) is list and len(points) == 11, "empty or incomplete trajectory")
    for i, point in enumerate(points):
        require(type(point) is list and len(point) == 5 and all(map(number, point))
                and point[0] == i / 10, "invalid trajectory point")
        if i == 0:
            require(point[1:] == [state[x] for x in ("x", "y", "yaw", "speed")], "trajectory origin")
        else:
            previous = points[i-1]
            require(dist(previous[1:3], point[1:3]) <= max(abs(previous[4]), abs(point[4])) * .1 + 1e-8,
                    "trajectory distance exceeds reported speed")


def _checked(family, output, payload, now):
    require(type(output) is dict and output.get("kind") == ROLES[family][1], "wrong research result type")
    if family == "e2e":
        require(set(output) == {"kind", "camera_mean", "candidate"}
                and output["camera_mean"] == sum(payload["front"]) / 4, "invalid trajectory result")
        _trajectory(output["candidate"], payload["state"], now)
    elif family == "wm":
        speeds = output.get("velocity_mps")
        require(set(output) == {"kind", "step_s", "velocity_mps"} and output["step_s"] == .1
                and type(speeds) is list and len(speeds) == 3 and all(map(number, speeds)),
                "invalid prediction")
    elif family == "vla":
        require(output == dict(kind="intent", intent=payload["instruction"]), "unsupported output intent")
    else:
        require(output == dict(kind="intent", tool="list_summary_fields"), "unapproved output tool")
        output = dict(output, read_only=True, fields=["episode", "recording", "outcome"])
    return output


class Session:
    """One frozen implementation, a strictly increasing replay clock, no cached outputs."""
    def __init__(self, adapter, *, adapters=ADAPTERS):
        require(type(adapter) is str and adapter in adapters, "unknown adapter")
        self.entry = entry = adapters[adapter]
        require(registry(entry).get(adapter) is entry, "invalid registration")
        name = "probes" if _trusted(entry) else adapter
        path = local(PACKAGE, f"research_{name}.py")
        require(path.stat().st_size <= 65536, "research source too large")
        self.source = path.read_bytes()
        self.sha256 = digest(self.source)
        require(_trusted(entry) or self.sha256 == entry.sha256, "research source changed")
        self.reset()

    def reset(self):
        self.last_ns = -1

    def step(self, streams, now):
        require(type(now) is int and now > self.last_ns, "invalid or repeated research clock")
        self.last_ns = now
        entry = self.entry
        channels, kind = ROLES[entry.family]
        payload = _payload(channels, streams, now)
        reference = canonical(payload)
        start = monotonic_ns()
        if _trusted(entry):
            from . import research_probes
            output = parse(canonical(getattr(research_probes, entry.family)(payload, now)))
        else:
            output = _isolated(self.source, payload, now, entry.timeout_ms)
        require(monotonic_ns() - start <= entry.timeout_ms * 1_000_000, "research deadline exceeded")
        output = _checked(entry.family, output, parse(reference), now)
        contract = dict(family=entry.family, required=list(channels), optional=[], output=kind,
                        history_ns=AGE_NS, preprocessing="fixture-v1", version=entry.version,
                        source_sha256=self.sha256, timeout_ms=entry.timeout_ms, stochastic=False,
                        runtime="builtin" if _trusted(entry) else "isolated-python", on_failure="reject")
        frame = dict(now_ns=now, channels={k: streams[k].visible_ns for k in channels},
                     data_sha256=digest(reference))
        return dict(adapter=entry.name, version=entry.version, synthetic=True, contract=contract,
                    frame=frame, result=output, digest=digest(canonical(output)), execution_authorized=False)


def run(adapter, streams, now, *, adapters=ADAPTERS):
    return Session(adapter, adapters=adapters).step(streams, now)


def score_forecast(report, reference):
    """Only this evaluator sees the three labels, at 100 ms intervals after the decision."""
    require(report["contract"]["family"] == "wm" and report["execution_authorized"] is False
            and report["digest"] == digest(canonical(report["result"])), "invalid forecast")
    now = report["frame"]["now_ns"]
    output = _checked("wm", report["result"], {}, now)
    require(len(reference) == 3 and all(type(sample) is Sample and number(sample.value)
            and type(sample.visible_ns) is int and sample.visible_ns == now + i * 100_000_000
            for i, sample in enumerate(reference, 1)), "invalid future labels")
    errors = [abs(v - label.value) for v, label in zip(output["velocity_mps"], reference)]
    require(all(map(number, errors)), "invalid prediction error")
    return dict(prediction_sha256=report["digest"], absolute_error_mps=errors, execution_authorized=False)


def exercise(name=None, *, adapters=ADAPTERS):
    now = 1_000_000_000
    data = dict(front=(32, 40, 90, 80), calibration="synthetic-camera-v1",
                state=Observation(now, now, 0, 0, 0, 1, 0), instruction="inspect_route",
                instruction_version="intent-v1", actions=(0.1, 0, -0.1), tool="list_summary_fields")
    results = {}
    for key in adapters if name is None else (name,):
        session = Session(key, adapters=adapters)
        family = session.entry.family
        items = {k: Sample(now, data[k]) for k in ROLES[family][0]}
        baseline = session.step(items, now)
        session.reset()
        require(baseline == session.step(items, now), "nonrepeatable adapter")
        if family == "e2e":
            del items["front"]
        elif family == "vla":
            items["instruction"] = Sample(now, "grant_execution")
        elif family == "wm":
            items["state"] = Sample(now + 1, data["state"])
        else:
            items["tool"] = Sample(now, "change_settings")
        try:
            run(key, items, now, adapters=adapters)
        except Invalid as exc:
            results[key] = dict(kind=baseline["result"]["kind"], sha256=baseline["digest"],
                                rejected=str(exc), contract=baseline["contract"], frame=baseline["frame"])
        else:
            raise Invalid("negative example accepted")
    return dict(probes=results, synthetic=True, execution_authorized=False)
