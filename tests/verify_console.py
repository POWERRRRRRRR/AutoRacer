"""Exercise the installed operator workflow in verify rc/full's device-free namespace."""
import fcntl
import os
from pathlib import Path
import re
import select
import struct
import subprocess
import tempfile
import termios
import time
import unicodedata

from autoracer.common import canonical, parse, require
from autoracer.mission import named, resolve
from autoracer.source import ROOT


FRAME = b"\x1b[H\x1b[2J"
CSI = re.compile(r"\x1b\[[0-?]*[ -/]*[@-~]")
HOME = ("任务中心", "v2", "v2_1")
VEHICLE = ("车辆任务", "RC", "NDT 手动初始化", "避障", "启用")
PENDING, VERIFIED = "未检查", "检查通过"
SIMULATED = "模拟连接，未访问设备"
PROFILE = "wangu_asphalt_20260907"


def operator_text(view):
    require(not re.search(r"离线预演|现场准备|待预演|预演通过|限速对照|输入限速|比较不同限速|生成配置|[0-9a-f]{12}", view),
            "ambiguous action or internal digest on the main operator screen")
    require(not any(text in view for text in ("输入 rc", "仅限已获现场批准的操作者", "确认连接实车", "确认后才连接")),
            "obsolete connection prompt")
    require("…" not in view, "operator text clipped")


def columns(line):
    return sum(2 if unicodedata.east_asian_width(ch) in ("W", "F") else 1
               for ch in line.expandtabs() if not unicodedata.combining(ch))


def choices(view):
    rows = re.findall(r"(?m)^[ ›]*([A-Z0-9]) +(.+)$", view)
    require(len(rows) == len(dict(rows)), "duplicate shortcuts on one page")
    return dict(rows)


class Console:
    """Each input waits for its own response. Older frames cannot satisfy a check."""

    def __init__(self, width, height, folder, *, term="xterm-256color", args=(), simulate=False):
        self.width, self.height = width, height
        self.folder = folder
        self.term, self.args = term, args
        self.simulate = simulate
        self.actions = 0
        self.cursor_hidden = self.alternate = False

    def __enter__(self):
        self.master, self.slave = os.openpty()
        size = struct.pack("HHHH", self.height, self.width, 0, 0)
        fcntl.ioctl(self.slave, termios.TIOCSWINSZ, size)
        self.initial = termios.tcgetattr(self.slave)
        command = ["./AutoRacer"]
        if self.simulate:
            command = ["/usr/bin/python3", "-B", "-S", "-c",
                       "from tests.verify_console import simulated_console; simulated_console()"]
        try:
            self.child = subprocess.Popen(
                [*command, *self.args], cwd=ROOT, stdin=self.slave, stdout=self.slave, stderr=self.slave,
                start_new_session=True, env=dict(PATH="/usr/bin:/bin", LANG="C.UTF-8", TERM=self.term,
                                                HOME=str(self.folder), PYTHONDONTWRITEBYTECODE="1"))
        except BaseException:
            os.close(self.master)
            os.close(self.slave)
            raise
        return self

    def __exit__(self, *exc):
        try:
            if self.child.poll() is None:
                self.child.kill()
                self.child.wait(timeout=5)
        finally:
            os.close(self.master)
            os.close(self.slave)

    def _display(self, raw):
        text = raw.decode(errors="replace")
        for mode, state in re.findall(r"\x1b\[\?(25|1049)([hl])", text):
            if mode == "25":
                self.cursor_hidden = state == "l"
            else:
                self.alternate = state == "h"
        require("Traceback " not in text and "\x00" not in text, "unexpected terminal output")
        return CSI.sub("", text.rsplit(FRAME.decode(), 1)[-1]).replace("\r", "")

    def step(self, key, *expected, page=True):
        if key is not None:
            require(key.strip().lower() not in {"rc", "sim", "s"}, "execution confirmation forbidden")
            require(self.simulate or key.strip().lower() not in {"f", "run"}, "hardware connection forbidden")
            os.write(self.master, key.encode())
            self.actions += 1
        data = bytearray()
        until = time.monotonic() + 25
        while self.child.poll() is None:
            if not select.select([self.master], [], [], max(0, until - time.monotonic()))[0]:
                break
            data.extend(os.read(self.master, 65536))
            require(len(data) < 1_000_000 and time.monotonic() < until, "unbounded terminal output")
            if page and FRAME not in data:
                continue
            view = self._display(data)
            if not all(word in view for word in expected):
                continue
            if select.select([self.master], [], [], 0.015)[0]:
                continue
            require("\ufffd" not in view, "broken UTF-8 in operator screen")
            if page:
                lines = view.split("\n")
                require(len(lines) <= self.height and all(columns(line) <= self.width for line in lines),
                        f"operator page overflows {self.width}x{self.height} at step {self.actions}")
                require(not re.search(r'[0-9a-fA-F]{64}|\{\s*"\w+"\s*:', view), "raw JSON or hash on screen")
            return view
        raise AssertionError(f"{self.width}x{self.height} step {self.actions}: expected {expected!r}")

    def home(self, key="0"):
        view = self.step(key, *HOME)
        operator_text(view)
        rows = choices(view)
        for number, version in (("1", "v1"), ("2", "v2"), ("3", "v2_1")):
            row = rows[number]
            mode = "RTK 与 NDT 融合" if number == "1" else "NDT 手动初始化"
            require(all(s in row for s in ("RC", version, mode, "避障")),
                    f"missing or clipped RC task on {self.width}x{self.height} home row {number}")
            if number != "1":
                require("避障启用" in row and "0.5 m/s" in row, "indoor task lost avoidance or speed units")
        require("v2_1" not in rows["2"], "indoor map versions are indistinguishable")

    def vehicle(self, key, version, status=PENDING, speed="0.5", *messages):
        view = self.step(key, *VEHICLE, version, status, speed + " m/s", *messages)
        operator_text(view)
        require((PENDING in view) != (VERIFIED in view), "ambiguous rehearsal status")
        require(version == "v2_1" or "v2_1" not in view, "wrong indoor route")
        rows = choices(view)
        for token, label in (("1", "底盘"), ("2", "地图"), ("3", "定位"), ("4", "避障"),
                             ("5", "性能配置"), ("V", "检查方案"), ("W", "保存"), ("D", "配置详情")):
            require(label in rows.get(token, ""), f"shortcut {token} missing or reassigned")
        require("NDT 手动初始化" in rows["3"] and "启用" in rows["4"], "incorrect strategy labels")
        require("不连接实车" in rows["V"], "check must explain the device boundary")
        require(PROFILE in rows["5"] and "C" not in rows and "限速 " + speed + " m/s" in view
                and "纵向加速度 -1 至 2 m/s²" in view, "profile selection or read-only limits missing")
        if speed == "0.5":
            require("连接实车" in rows.get("F", "") and "不发起行驶" in rows["F"]
                    and all(s in view for s in ("自动打开 RViz", "LiDAR", "IMU", "ZED X")),
                    "missing automatic setup or explicit field action")
        else:
            require("仅可检查" in view and "F" not in rows and "自动打开" not in view,
                    "unapproved speed exposes a field action")
        return view

    def details(self, expected):
        self.step("d", "配置详情", expected["plan_sha256"][:12], "NDT", "轨迹来源", PROFILE,
                  "起步速度 0.3 m/s", "横向加速度上限 1 m/s²", "indoor_ndt_only_0.5mps")
        self.vehicle("0", "v2_1", VERIFIED)

    def profiles(self, *messages):
        view = self.step("5", "选择性能配置", "已自动选中", PROFILE, "限速 0.5 m/s", *messages)
        operator_text(view)
        require(list(choices(view)) == ["1"] and PROFILE in choices(view)["1"], "unexpected vehicle profiles")

    def connection(self, key="f", *, page=True):
        require(self.simulate, "connection tests require a simulated runtime")
        view = self.step(key, "正在连接实车", "NDT 手动初始化", "自动打开 RViz", "车头方向",
                         "ZED X", "不会发起行驶", "READY", "按 S", "按 Q", PROFILE, "限速 0.5 m/s",
                         SIMULATED, page=page)
        operator_text(view)
        require(view.count(SIMULATED) == 1, "a single action must connect exactly once")

    def quit(self, *, cancel=False):
        os.write(self.master, b"q" if cancel or self.term != "dumb" else b"q\r")
        require(self.child.wait(timeout=5) == (1 if cancel else 0), "unexpected console exit code")
        raw = bytearray()
        while select.select([self.master], [], [], 0)[0]:
            raw.extend(os.read(self.master, 65536))
        output = self._display(raw)
        require(termios.tcgetattr(self.slave) == self.initial and not (self.cursor_hidden or self.alternate),
                "terminal modes, cursor or alternate screen not restored")
        return output


def save(ui, target, request):
    path = Path(target)
    if not path.is_absolute():
        path = ui.folder / ".local/share/autoracer/missions" / (target + ".json")
    ui.step("w", "保存到", page=False)
    ui.vehicle(str(target) + "\r", "v2_1", VERIFIED, "0.5", "已保存")
    saved = parse(path.read_bytes())
    require(saved == request, "saved indoor selection differs from the named mission")
    return path


def common_tasks(ui, expected):
    ui.home(None)
    for key, version in (("2", "v2"), ("3", "v2_1")):
        start = ui.actions
        ui.vehicle(key, version)
        ui.vehicle("v", version, VERIFIED, "0.5", "未连接实车")
        require(ui.actions - start <= 2, "named rehearsal exceeded two actions")
        if key == "2":
            ui.home()
    ui.details(expected)
    path = save(ui, ui.folder / "named.json", expected["request"])
    ui.profiles()
    ui.vehicle("0", "v2_1", VERIFIED, "0.5", "已取消")
    ui.step("2", "选择地图")
    ui.step("1", "选择避障", "原避障方式不可用")
    ui.step("0", "选择地图")
    ui.vehicle("0", "v2_1", VERIFIED, "0.5", "已取消")
    ui.profiles()
    ui.vehicle("1", "v2_1", VERIFIED)
    ui.home()
    ui.step("o", "打开文件", page=False)
    ui.vehicle(str(path) + "\r", "v2_1")
    ui.home()
    # A saved offline ceiling must never be upgraded by reselection, edits or saving.
    legacy = dict(expected["request"], speed_limit_mps=.367)
    path = ui.folder / "offline.json"
    path.write_bytes(canonical(legacy))
    ui.step("o", "打开文件", page=False)
    ui.vehicle(str(path) + "\r", "v2_1", PENDING, "0.367")
    ui.profiles("保留离线限速 0.367 m/s")
    ui.vehicle("1", "v2_1", PENDING, "0.367")
    ui.vehicle("v", "v2_1", VERIFIED, "0.367")
    ui.step("4", "选择避障")
    view = ui.step("1", "车辆任务", "关闭", "限速 0.367 m/s", PENDING, "仅可检查")
    require("F" not in choices(view), "edit promoted offline limit")
    ui.step("w", "保存到", page=False)
    saved = ui.folder / "edited.json"
    ui.step(str(saved) + "\r", "已保存", "仅可检查")
    require(parse(saved.read_bytes()) == dict(legacy, avoidance="off"), "offline bound changed on save")
    ui.home()
    ui.quit()


def custom_task(ui, expected):
    ui.home(None)
    ui.home("\x1b[B")
    ui.vehicle("\r", "v2")
    ui.home()
    start = ui.actions
    ui.vehicle("3", "v2_1")
    ui.profiles()
    ui.vehicle("1", "v2_1")
    ui.vehicle("v", "v2_1", VERIFIED)
    require(ui.actions - start <= 4, "explicit profile selection and check exceeded four actions")
    ui.home()
    start = ui.actions
    ui.step("n\r", "选择底盘", "RC", "Hooke2")
    operator_text(ui.step("1", "选择地图", "室内 v2_1", "可启用避障", "NDT 手动初始化", "不支持避障", "不可用"))
    operator_text(ui.step("3", "选择避障", "启用", "观察", "仍按原路线行驶"))
    ui.vehicle("3", "v2_1")
    ui.vehicle("v", "v2_1", VERIFIED, "0.5", "未连接实车")
    require(ui.actions - start <= 5, "custom rehearsal exceeded five actions")
    ui.details(expected)
    save(ui, "室内避障", expected["request"])
    ui.home()
    ui.step("o", "打开任务", "室内避障")
    ui.vehicle("1", "v2_1")
    operator_text(ui.step("3", "选择定位", "自动打开 RViz", "只支持 NDT 手动初始化"))
    ui.vehicle("0", "v2_1")
    ui.home()
    campus = ui.step("1", "车辆任务", "RTK 与 NDT 融合", "GNSS", "无需标车位")
    operator_text(campus)
    require("自动打开" not in campus and "深度相机" not in campus, "unused tools announced on campus")
    operator_text(ui.step("3", "选择定位", "RTK 初始化 + NDT", "NDT 手动初始化", "RTK 与 NDT 融合"))
    ui.step("0", "车辆任务", "RTK 与 NDT 融合")
    ui.home()
    ui.step("n", "选择底盘", "Hooke2")
    operator_text(ui.step("2", "选择地图", "转角需", "上限", "rad"))
    operator_text(ui.step("3", "选择地图", "转角需", "缺少实车配置和标定"))
    ui.step("0", "选择底盘")
    ui.home()
    ui.quit()


def isolated():
    require(os.environ.get("HOME") == "/tmp" and os.statvfs(ROOT).f_flag & os.ST_RDONLY,
            "run via the isolated rc/full verifier")


def simulated_console():
    """Use the installed dispatch and lease, replacing only device preparation and motion."""
    from unittest.mock import patch
    from autoracer import rc_runtime
    from autoracer.__main__ import main as dispatch

    require(os.statvfs(ROOT).f_flag & os.ST_RDONLY, "simulated connection requires a read-only workspace")

    def connect(plan, lease, verbose):
        io = rc_runtime.RuntimeIO(plan, Path("/tmp"), lease, verbose)
        with rc_runtime.operator_terminal(io):
            io.show("preparing", SIMULATED)
            require(io.key(12) == "q", "expected a fresh cancellation")
        return dict(status="cancelled", execution_authorized=False)

    with patch.object(rc_runtime, "run", connect):
        raise SystemExit(dispatch())


def connections():
    with tempfile.TemporaryDirectory(dir="/tmp", prefix="ui-") as tmp:
        for width, height in ((80, 24), (64, 20)):
            with Console(width, height, Path(tmp), simulate=True) as ui:
                ui.home(None)
                ui.step("3", "正在核对方案")
                ui.vehicle("f", "v2_1")  # queued during resolution, not a fresh selection
                ui.step("\r", "正在检查方案")
                ui.vehicle("f", "v2_1", VERIFIED)  # also ignore keys sent mid-check
                start = ui.actions
                ui.connection("F" if width == 80 else "f")
                require(ui.actions - start == 1, "F required a second input")
                ui.vehicle("q", "v2_1", VERIFIED, "0.5", "已取消")
                ui.home()
                ui.quit()
        with Console(80, 24, Path(tmp), term="dumb") as ui:
            ui.step(None, "任务中心", "避障启用", "选择 >", page=False)
            ui.step("rc-indoor-v2-1\r", "车辆任务", "选择 >", page=False)
            ui.step("verify\r", VERIFIED, "选择 >", *VEHICLE, "自动打开 RViz", PROFILE, "限速 0.5 m/s", page=False)
            ui.step("0\r", "任务中心", "选择 >", page=False)
            ui.quit()
        with Console(80, 24, Path(tmp), term="dumb", simulate=True) as ui:
            ui.step(None, "任务中心", "选择 >", page=False)
            ui.step("rc-indoor-v2-1\rf\rrun\r", "车辆任务", "选择 >", page=False)
            view = ui.step("verify\r", VERIFIED, "选择 >", *VEHICLE, "自动打开 RViz", PROFILE,
                           "限速 0.5 m/s", page=False)
            require(SIMULATED not in view, "queued text started a connection")
            ui.connection("f\r", page=False)
            ui.step("q", "已取消", "选择 >", page=False)
            ui.step("0\r", "任务中心", "选择 >", page=False)
            ui.quit()
        with Console(80, 24, Path(tmp), term="dumb", args=("run", "rc-indoor-v2-1"), simulate=True) as ui:
            ui.connection(None, page=False)
            require('"cancelled"' in ui.quit(cancel=True), "cancellation missing from CLI result")
    print("Fresh F, text mode, direct run and Q passed with a simulated runtime", flush=True)


def main():
    isolated()
    expected = resolve(named("rc-indoor-v2-1"))
    for width, height, scenario in ((80, 24, common_tasks), (64, 20, custom_task)):
        start = time.monotonic()
        with tempfile.TemporaryDirectory(dir="/tmp", prefix="ui-") as tmp:
            with Console(width, height, Path(tmp)) as ui:
                scenario(ui, expected)
        print(f"Operator PTY {width}x{height} passed in {time.monotonic() - start:.1f}s", flush=True)
    connections()


if __name__ == "__main__":
    main()
