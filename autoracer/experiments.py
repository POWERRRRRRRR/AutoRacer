"""Offline experiments shared by the terminal and optional Studio worker."""

import re

from .common import require


ACTIONS = dict(audit="会话审计", assets="资产核验", chain="传统链对照", variants="规划与控制交叉对照", readiness="换车检查",
               replay="双策略回放", straight="仅直行回放", tune="预测参数搜索", research="研究接口自检")
EPISODE = re.compile(r"\d{8}T\d{6}[+-]\d{4}-[a-z0-9_]+", re.ASCII)
REPLAYS = ("straight", "replay", "chain", "variants")


def run_action(product, action, path, *, expect=None, **options):
    require(action in ACTIONS, "未知实验")
    if action in REPLAYS:
        from .mission import execute, resolve
        request = dict(environment="replay", episode=path.name, action=action, **options)
        plan = resolve(request, episode_path=path)
        require(expect is None or expect == plan["plan_sha256"], "回放计划已变化")
        return execute(plan, episode_path=path)["result"]
    require(not options and expect is None, "未知实验参数")
    if action == "research":
        from .research import exercise
        return exercise()
    if action == "audit":
        from .episode import audit

        return audit(path)
    if action == "assets":
        from .assets import inspect_assets

        return inspect_assets(path, product)
    if action == "readiness":
        from .integration import readiness

        return readiness(product, path)
    if action == "tune":
        from .tuning import tune

        return tune(path)
    raise ValueError("missing experiment implementation")
