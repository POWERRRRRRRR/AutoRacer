"""Terminal-only secondary workflows. No remote services, devices or user databases."""
from contextlib import ExitStack
from unittest import TestCase
from unittest.mock import patch

from autoracer import console as ui, console_tools as tools, mission, operations, plan5
from autoracer.common import Invalid
from autoracer.terminal import cells


class ConsoleTools(TestCase):
    def setUp(self):
        stack = ExitStack()
        self.addCleanup(stack.close)
        self.pick = stack.enter_context(patch.object(ui, "choose"))
        self.report = stack.enter_context(patch.object(ui, "report"))
        self.page = stack.enter_context(patch.object(ui, "page"))
        self.pause = stack.enter_context(patch.object(ui, "pause"))
        self.remote = stack.enter_context(patch("autoracer.simulation.Manager.handle",
                                              side_effect=AssertionError("unexpected remote action")))

    def lines(self):
        return "\n".join(self.pick.call_args.kwargs["intro"])

    def test_status_summarizes_software_only(self):
        state = dict(vehicles={"rc": dict(label="RC", missing_packages=[]),
                               "hooke2": dict(label="Hooke2", missing_packages=["driver"])},
                     maps=["a", "b"], source_sha256="1" * 64, simulation=dict(bundle="2" * 64))
        with patch.object(operations, "system_state", return_value=state):
            self.pick.side_effect = ["done", "details"]
            tools.status()
            self.report.assert_not_called()
            for text in ("RC", "已安装", "Hooke2", "缺少 driver", "2 组", "未核验设备"):
                self.assertIn(text, self.lines())
            tools.status()
            self.report.assert_called_once_with(state)
            self.pause.assert_called_once()

    def test_named_task_cannot_start_a_vehicle(self):
        plan = mission.seal(dict(environment="vehicle", vehicle="rc"), {}, {})
        with patch.object(mission, "execute") as run, self.assertRaises(Invalid):
            tools.named_task(plan)
        self.pick.assert_not_called()
        run.assert_not_called()

    def test_named_simulation_details_and_preview_are_offline(self):
        plan = mission.resolve(mission.named("tm99"))
        self.pick.side_effect = ["details", "verify", ui.Back]
        with patch("autoracer.simulation.verify_local") as verify, self.assertRaises(ui.Back):
            tools.named_task(plan)
        self.report.assert_called_once_with(plan)
        verify.assert_called_once()
        self.assertIn("B1", self.lines())
        self.assertIn("检查通过", str(self.page.call_args_list))
        self.assertIn("检查方案", str(self.pick.call_args.args[1]))
        self.assertIn("未启动仿真", str(self.page.call_args_list))
        self.assertIn("Hooke2 · Pandar40", self.lines())
        self.assertIn("cap10", self.lines())

    def test_simulation_options_show_real_units_and_distinguish_every_profile(self):
        for mode in plan5.CHOICES["localization"]:
            for scope in plan5.CHOICES["scope"]:
                labels = set()
                for profile, (speed, acceleration) in plan5.PROFILES.items():
                    plan = tools.tm99_plan(mode, profile, scope)
                    self.pick.side_effect = [ui.Back]
                    with self.assertRaises(ui.Back):
                        tools.named_task(plan)
                    label = self.lines()
                    self.assertIn(f"规划限速 {speed:g} m/s", label)
                    self.assertIn(f"加速度上限 {acceleration:g} m/s²", label)
                    self.assertIn("融合定位" if mode == "fusion" else "NDT 对照", label)
                    self.assertIn("60 秒短测" if scope == "smoke" else "全程", label)
                    self.assertIn(profile, label)
                    self.assertLessEqual(max(map(cells, label.splitlines())), 61)
                    labels.add(label)
                self.assertEqual(len(labels), len(plan5.PROFILES))

    def test_empty_report_offers_a_local_next_step_without_querying_the_server(self):
        with patch.object(operations, "coverage", return_value=dict(launcher="1" * 64, reports=[])):
            tools.simulation_results()
        self.assertIn("按任务编号取回结果", str(self.page.call_args))
        self.remote.assert_not_called()

    def test_report_keeps_failures_in_details_and_identifies_substitute_body(self):
        row = dict(config=mission.named("tm99"), session="example", outcome="smoke", passed_checks=None,
                   proxy_body=True, progress_m=15., course_m=100., faults=1, stopped=False, measured={},
                   extrema_m={"min_physical_road_margin": 13.5}, failed_checks=["trajectory_gap"])
        self.pick.side_effect = [1, "details"]
        coverage = dict(launcher="1" * 64, reports=[dict(row, session="first"), row])
        with (patch.object(operations, "coverage", return_value=coverage),
              patch.object(ui, "interactive", return_value=True)):
            tools.simulation_results()
        for term in ("无完整全程评分", "替代车身", "未确认停稳", "最小余量位置 13.500 m", "未通过项"):
            self.assertIn(term, self.lines())
        self.assertIn("trajectory_gap", self.lines())
        self.report.assert_called_once_with(row)
        self.remote.assert_not_called()

    def test_custom_simulation_start_requires_exact_confirmation(self):
        for answer in ("", "sim", "yes"):
            self.pick.side_effect = ["start", "fusion", "cap10", "smoke", "run"]
            with patch("builtins.input", return_value=answer):
                ui.simulator()
        self.remote.assert_not_called()
        self.report.assert_not_called()

    def test_named_simulation_launches_once_and_shows_the_ticket(self):
        plan = mission.resolve(mission.named("tm99"))
        self.remote.side_effect = None
        self.remote.return_value = dict(status="starting", ticket="a" * 32, config=plan["config"])
        self.pick.side_effect = ["run", "done"]
        with patch("builtins.input", return_value="SIM"):
            tools.named_task(plan)
        self.remote.assert_called_once()
        op, item = self.remote.call_args.args
        self.assertEqual(op, "start")
        self.assertEqual(item["config"], plan["config"])
        self.assertRegex(item["ticket"], plan5.TICKET)
        self.assertIn("a" * 32, self.lines())
        self.assertIn("不会停止", self.lines())
        self.report.assert_not_called()

    def test_simulation_control_requires_matching_operation_and_ticket(self):
        ticket = "a" * 32
        for op in ("stop", "fetch"):
            self.pick.side_effect = [op]
            with patch("builtins.input", return_value="wrong"), self.assertRaises(Invalid):
                tools.simulator()
        self.pick.side_effect = ["stop", "back"]
        with patch("builtins.input", return_value=ticket):
            tools.simulator()
        self.remote.assert_not_called()
        self.remote.side_effect = None
        self.remote.return_value = dict(status="stopping", ticket=ticket)
        for op, args in (("stop", ["stop"]), ("fetch", []), ("status", [])):
            self.pick.side_effect = [op, *args, "done"]
            with patch("builtins.input", return_value=ticket):
                tools.simulator()
            self.remote.assert_called_once_with(op, {} if op == "status" else dict(ticket=ticket))
            self.remote.reset_mock()
        self.report.assert_not_called()

    def test_named_replay_requires_a_choice_and_does_not_invent_samples(self):
        plan = mission.seal(mission.named("replay"), dict(use="diagnostics_only"), {})
        self.pick.side_effect = [ui.Back]
        with patch.object(mission, "execute") as run, self.assertRaises(ui.Back):
            tools.named_task(plan)
        run.assert_not_called()
        row = dict(planner="first", controller="recorded", target_controller_mae_mps=None,
                   comparison_gate_mae_mps=None)
        data = dict(episode=plan["request"]["episode"], paired=0, excluded={"missing": 3}, variants=[row])
        self.pick.side_effect = ["verify", "run", "done"]
        with patch.object(mission, "execute", side_effect=[dict(status="verified", plan_sha256=plan["plan_sha256"]),
                                                          dict(status="no_valid_samples", result=data)]) as run:
            tools.named_task(plan)
        self.assertEqual(run.call_count, 2)
        self.assertEqual(run.call_args_list[0].kwargs, dict(dry_run=True))
        self.assertEqual(run.call_args.args, (plan,))
        self.assertIn("无有效样本", self.lines())
        self.assertIn("排除 3 条", self.lines())
        self.assertNotIn("0.000 m/s", self.lines())
        self.report.assert_not_called()

    def test_direct_experiment_does_not_use_a_queue(self):
        self.pick.side_effect = ["research", "direct", "done"]
        with patch("autoracer.jobs.local_request") as local, patch("autoracer.jobs.request") as web:
            tools.experiments()
        local.assert_not_called()
        web.assert_not_called()
        self.assertIn("合成输入自检通过", self.lines())
        self.assertIn("未训练模型", self.lines())
        for name in ("vla", "e2e", "wm", "rua"):
            self.assertIn(name, self.lines())
        self.report.assert_not_called()

    def test_experiment_summaries_keep_restrictions_and_explain_missing_data(self):
        self.pick.return_value = "done"
        tools._experiment_result("audit", dict(session="CLOSED", recording="COMPLETE", outcome="runtime_fault",
                                                use="diagnostics_only", verified_files=4))
        for text in ("runtime_fault", "录制 COMPLETE", "不能用于评分"):
            self.assertIn(text, self.lines())
        tools._experiment_result("assets", dict(current_matches_snapshot=False, map_id="route", verified_tiles=4))
        self.assertIn("当前资产与快照不一致", self.lines())
        tools._experiment_result("readiness", dict(rc=dict(required_rad=.2, limit_rad=.4, blockers=[]),
                                                    hooke2=dict(required_rad=.9, limit_rad=.4, blockers=["x"])))
        for text in ("RC  ·  所需转角 0.200", "Hooke2  ·  所需转角 0.900", "不授予实车权限", "上限 0.400 rad"):
            self.assertIn(text, self.lines())
        tools._experiment_result("replay", dict(metric=dict(valid=0, feedback=1, value=None),
                                              trajectories=dict(turn=dict(evaluated=0, mean_endpoint_error_m=None))))
        self.assertEqual(self.lines().count("无有效样本"), 2)
        self.assertIn("速度平均绝对误差", self.lines())
        self.assertIn("相对定位估计的平均终点误差", self.lines())
        for value, change in ((-.12, "-0.120 m"), (.12, "+0.120 m"), (0, "+0.000 m")):
            tools._experiment_result("tune", dict(improvement_m=value, exploratory=True))
            self.assertIn(change, self.lines())
            self.assertIn("未修改车辆参数", self.lines())
        self.remote.assert_not_called()

    def test_saving_requires_confirmation_and_reviewed_digest_on_each_endpoint(self):
        for target, endpoint in (("local", "local_request"), ("studio", "request")):
            expected = "b" * 64
            plan = dict(request_sha256=expected)
            with patch("autoracer.jobs." + endpoint, return_value=plan) as submit:
                self.pick.side_effect = ["research", target, ui.Back]
                with self.assertRaises(ui.Back):
                    tools.experiments()
                submit.assert_called_once_with("job-plan", dict(action="research", episode=""))
                submit.reset_mock()
                submit.side_effect = [plan, dict(id="c" * 32)]
                self.pick.side_effect = ["research", target, "submit", "done"]
                tools.experiments()
                self.assertEqual(submit.call_count, 2)
                op, item = submit.call_args.args
                self.assertEqual(op, "submit")
                self.assertEqual(item["expect"], expected)
                self.assertRegex(item["ticket"], plan5.TICKET)
                self.assertIn("c" * 32, self.lines())
            self.report.assert_not_called()


class TextMenu(TestCase):
    def test_secondary_views_are_readable_without_remote_access_or_raw_json(self):
        from io import StringIO

        # Select actual text-mode shortcuts and a named replay; no GUI or server.
        transcript = StringIO("tm99\n2\nno\nreplay\n1\n2\n1\nlab\n9\n1\n1\nq\n")
        output = StringIO()
        with (patch("sys.stdin", transcript), patch("sys.stdout", output),
              patch("autoracer.simulation.Manager.handle", side_effect=AssertionError("unexpected remote action")),
              patch.object(ui, "report", side_effect=AssertionError("details were not requested"))):
            self.assertEqual(ui.console(), 0)
        text = output.getvalue()
        for label in ("输入 SIM", "检查通过", "规划与控制交叉对照", "配对 1626 条", "排除 1337 条",
                      "规划目标与控制记录", "对照输出与门控记录", "合成输入自检通过", "cap10",
                      "首点 + 控制记录", "前视点 + 沿用车速", "研究接口自检"):
            self.assertIn(label, text)
        self.assertNotIn("无法读取任务", text)
