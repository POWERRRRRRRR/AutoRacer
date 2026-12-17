"""UI contracts independent of a ROS installation. Real PTY flows live in verify_console."""
from contextlib import contextmanager, redirect_stdout
from io import StringIO
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from autoracer import console as ui, mission, rc, terminal, vehicles
from autoracer.common import Invalid


@contextmanager
def text_input(keys):
    with patch("sys.stdin", StringIO(keys)), redirect_stdout(StringIO()) as output:
        yield output


def fixture():
    request = dict(mission.named("rc-indoor-v2-1"), speed_limit_mps=.5)
    return mission.seal(request, dict(dependencies=["rviz_initial_pose"], planned_peak_mps=.5,
                                      profile=request["profile"], profile_sha256=vehicles.PROFILE_SHA,
                                      envelope=dict(max_speed_mps=.5, departure_speed_mps=.3,
                                                    max_decel_mps2=-1, max_accel_mps2=2)), {})


class Terminal(unittest.TestCase):
    def test_zero_sized_pty_uses_normal_text_width(self):
        with patch.object(terminal.shutil, "get_terminal_size", return_value=(0, 0)):
            self.assertEqual(terminal.size(), (77, 24))

    def test_text_selection_accepts_task_identifiers_and_shortcuts_without_ansi(self):
        with text_input("\nnot-a-task\nrc-indoor-v2-1\n3\nq\n") as output:
            self.assertEqual(ui._home(""), "rc-indoor-v2-1")
            self.assertEqual(ui._home(""), "rc-indoor-v2-1")
            self.assertRaises(ui.Back, ui._home, "")
        self.assertNotIn("\x1b", output.getvalue())
        self.assertIn("选项无效", output.getvalue())

    def test_external_labels_cannot_inject_terminal_controls(self):
        label = "\x1b[2J\n室内\t\r"
        for width in (8, 11, 14, 61):
            rendered = terminal.pad(label, width)
            self.assertTrue(rendered.isprintable())
            self.assertEqual(terminal.cells(rendered), width)
        self.assertEqual(terminal.cells("A室内e\u0301"), 6)

    def test_large_choice_list_keeps_cursor_visible_and_shortcuts_unique(self):
        with patch.object(terminal, "interactive", return_value=True), patch.dict(os.environ, NO_COLOR="1"):
            rows = [(terminal.shortcut(i), i, f"session-{i:02}") for i in range(1, 55)]
            keys = {row[0] for row in rows}
            self.assertEqual(len(keys), len(rows))
            self.assertFalse({"q", "0"} & keys)
            for cursor in (0, 9, 17, len(rows)-1):
                view = terminal.frame("测试", rows, cursor, width=61, height=20)
                self.assertLess(len(view), 20)
                self.assertTrue(all(terminal.cells(row) <= 61 for row in view))
                self.assertIn(rows[cursor][2], next(row for row in view if "›" in row))

    def test_empty_catalog_cannot_loop_or_start(self):
        with text_input("1\n"), patch.object(ui, "catalog", return_value=[]), patch.object(ui, "execute") as run:
            with self.assertRaisesRegex(Invalid, "没有可用"):
                ui.field_plan()
            run.assert_not_called()

    def test_new_task_undo_skips_forced_localization(self):
        opts = dict(localization=["ndt_only"], avoidance=["off", "shadow", "enabled"],
                    blockers=[], avoidance_note="", profile={"only": .5})
        with text_input("1\n3\n0\n2\n3\n") as output, patch.object(ui, "catalog", return_value=["a", "b", "c"]), \
                patch.object(ui, "field_options", return_value=opts), patch.object(ui, "resolve", side_effect=lambda s: s):
            self.assertEqual(ui.field_plan(), dict(environment="vehicle", vehicle="rc", map="b",
                                                   localization="ndt_only", avoidance="enabled", profile="only"))
        self.assertEqual(output.getvalue().count("选择地图"), 2)
        self.assertNotIn("选择定位", output.getvalue())
        self.assertNotIn("选择性能配置", output.getvalue())

    def test_unusable_route_explains_reason_without_losing_vehicle(self):
        opts = dict(localization=[], avoidance=[], blockers=["超过转角上限"], avoidance_note="")
        with text_input("1\n1\n0\n0\n") as out, patch.object(ui, "catalog", return_value=["a"]), \
                patch.object(ui, "field_options", return_value=opts), patch.object(ui, "resolve") as resolve:
            self.assertRaises(ui.Back, ui.field_plan)
            resolve.assert_not_called()
        self.assertIn("不可用  超过转角上限", out.getvalue())
        self.assertEqual(out.getvalue().count("选择底盘"), 2)

    def test_invalid_or_cancelled_edits_do_not_change_plan(self):
        plan = fixture()
        opts = dict(blockers=[], profile={plan["profile"]: .5})
        with text_input("0.4\ncap10\n0\n") as out, patch.object(ui, "field_options", return_value=opts), \
                patch.object(ui, "resolve") as resolve:
            self.assertRaises(ui.Back, ui.edit_vehicle, plan, "profile")
            resolve.assert_not_called()
        self.assertEqual(out.getvalue().count("选项无效"), 2)
        self.assertEqual(plan, fixture())

    def test_equal_speed_does_not_grant_access_to_another_profile(self):
        plan = fixture()
        self.assertTrue(rc.active_profile(plan))
        self.assertFalse(rc.active_profile(dict(plan, profile="another")))
        self.assertFalse(rc.active_profile(dict(plan, profile_sha256="0" * 64)))
        self.assertFalse(rc.active_profile(dict(plan, request=dict(plan["request"], profile="another"))))

    def test_profile_selection_uses_registered_ids_and_route_limit(self):
        model = dict(feasible=True)
        spec = vehicles.VehicleSpec("测试底盘", lambda root: model,
                                    profiles=lambda model: {"a": .5, "b": .5, "fast": .6})
        route = dict(models={"fixture": model}, map_mismatches=[], map_modes=["ndt_only"],
                     published_policy={"speed_upper_bound_mps": .5})
        entry = mission.Adapter("vehicle", "fixture",
                                lambda root, item: mission.seal(dict(environment="vehicle", **item), {}, {}),
                                None, spec)
        with patch.dict(mission.ADAPTERS, mission.registry(entry)), patch.object(ui, "catalog", return_value=["m"]), \
                patch("autoracer.operations.inspect_route", return_value=route):
            with text_input("1\nfast\n2\n") as out:
                plan = ui.field_plan("fixture")
            self.assertIn("选择性能配置", out.getvalue())
            self.assertIn("选项无效", out.getvalue())
            self.assertEqual(plan["request"]["profile"], "b")
            self.assertNotIn("speed_limit_mps", plan["request"])
            with text_input("v\n5\na\n0\n") as out:
                ui.vehicle_workspace(plan)
            last = out.getvalue().rsplit("车辆任务", 1)[1]
            self.assertIn("已更新性能配置", last)
            self.assertIn("未检查", last)
            self.assertNotRegex(last, r"\bF\s+连接实车")
            route["published_policy"]["speed_upper_bound_mps"] = .4
            with text_input("1\n0\n") as out:
                self.assertRaises(ui.Back, ui.field_plan, "fixture")
            self.assertIn("没有适用于此路线的性能配置", out.getvalue())

    def test_failed_rehearsal_clears_old_status(self):
        plan = fixture()
        with text_input("v\nv\n0\n") as out, patch.object(ui, "execute", side_effect=[
                dict(status="verified", plan_sha256=plan["plan_sha256"]), Invalid("输入变化")]) as run:
            ui.vehicle_workspace(plan)
        self.assertTrue(all(c.kwargs == {"dry_run": True} for c in run.call_args_list))
        self.assertIn("检查通过", out.getvalue())
        last = out.getvalue().rsplit("车辆任务", 1)[1]
        self.assertIn("未检查", last)
        self.assertIn("输入变化", last)

    def test_no_ambient_launch_from_text_or_disabled_field_keys(self):
        with text_input("\nwrong\nf\nrun\n0\n"), patch("autoracer.rc.active_profile", return_value=False), \
                patch.object(ui, "run_vehicle") as live, patch.object(ui, "execute") as run:
            ui.vehicle_workspace(fixture())
            live.assert_not_called()
            run.assert_not_called()

    def test_short_name_saves_requests_only_and_never_overwrites(self):
        plan = fixture()
        with TemporaryDirectory() as home, patch.dict(os.environ, HOME=home):
            with text_input("我的路线\n"):
                path = ui._save_task(plan)
            self.assertEqual(path, Path(home) / ".local/share/autoracer/missions/我的路线.json")
            before = path.read_bytes()
            with text_input("我的路线\n\n") as out:
                self.assertRaises(ui.Back, ui._save_task, plan)
                self.assertIn("已存在", out.getvalue())
            self.assertEqual(path.read_bytes(), before)
            (path.parent / "alias.json").symlink_to(path)
            with text_input("1\n") as out:
                self.assertEqual(ui._open_task(), plan["request"])
                self.assertNotIn("alias", out.getvalue())

    def test_unknown_home_path_does_not_end_session(self):
        with TemporaryDirectory() as home, patch.dict(os.environ, HOME=home), \
                text_input("o\n~nonexistent_test_728121/file.json\nq\n") as out:
            self.assertEqual(ui.console(), 0)
            self.assertIn("无法展开路径", out.getvalue())
            self.assertEqual(out.getvalue().count("任务中心"), 2)

    def test_preparation_failure_is_distinct_from_unconfirmed_stop_after_a_start_request(self):
        report = dict(status="failed", outcome="preparation_failed", recording="NOT_STARTED",
                      stop_confirmed=False, cleanup_complete=True, episode="example",
                      events=["preparing", "recorder_started", "operation_failed",
                              "recorder_reaped", "cleanup_complete"])
        with text_input("") as out:
            self.assertEqual(ui._vehicle_result(report), "准备失败  ·  未请求行驶")
        self.assertIn("清理完成", out.getvalue())
        self.assertIn("录制未启动，详见 manifests/session_manifest.json", out.getvalue())
        for events in ([], ["preparing"], ["preparing", "s_requested", "cleanup_complete"],
                       ["preparing", "stop_requested", "cleanup_complete"],
                       ["preparing", "runtime_fault", "cleanup_complete"],
                       ["preparing", "unknown_event", "cleanup_complete"],
                       ["preparing", "start_service_requested", "start_rejected", "cleanup_complete"]):
            with self.subTest(events=events), text_input(""):
                self.assertIn("停稳未确认", ui._vehicle_result(dict(report, events=events)))
        with text_input(""):
            self.assertIn("已确认停稳", ui._vehicle_result(dict(report, status="completed", outcome="finished",
                                                            recording="COMPLETE", stop_confirmed=True)))

    def test_confirmation_rejects_different_input_and_output_terminals(self):
        a, b = os.openpty()
        c, d = os.openpty()
        with os.fdopen(a, "rb"), os.fdopen(c, "rb"), os.fdopen(b, "r") as stdin, os.fdopen(d, "w") as stdout, \
                patch("sys.stdin", stdin), patch("sys.stdout", stdout), patch("builtins.input") as ask:
            with self.assertRaisesRegex(Invalid, "同一交互终端"):
                ui.confirm("rc")
            with patch.object(ui, "execute", side_effect=lambda plan, operator: operator("rc", False)), \
                    self.assertRaisesRegex(Invalid, "同一交互终端"):
                ui.run_vehicle(fixture())
            ask.assert_not_called()

    def test_connect_is_one_explicit_action_and_does_not_prompt_for_name(self):
        plan = fixture()
        with text_input("f\n0\n") as out, patch.object(ui, "run_vehicle", return_value={"status": "cancelled"}) as run:
            ui.vehicle_workspace(plan)
        run.assert_called_once_with(plan, redraw=True)
        self.assertIn("已取消", out.getvalue())
        with patch.object(ui, "execute", side_effect=lambda plan, operator: operator("rc", False)), \
                patch.object(ui, "_operator_input") as terminal_check, patch.object(ui, "confirm") as confirm, \
                patch("builtins.input", side_effect=AssertionError("unexpected input")), redirect_stdout(StringIO()) as out:
            self.assertTrue(ui.run_vehicle(plan))
            self.assertIn("正在连接实车", out.getvalue())
            self.assertNotIn("输入 rc", out.getvalue())
            terminal_check.assert_called_once_with()
            confirm.assert_not_called()
