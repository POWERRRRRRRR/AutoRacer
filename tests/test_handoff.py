"""C12: exercise the dependency table used by the next session."""

from graphlib import TopologicalSorter
from pathlib import Path
import re
import unittest

ROOT = Path(__file__).resolve().parents[1]


def tasks():
    roadmap = (ROOT / "ROADMAP.md").read_text()
    graph = {t: set() for t in re.findall(r"^### (T\d+)　", roadmap, re.M)}
    for key, field in re.findall(r"^\| (T\d+) [^|]+\| ([^|]+)\|", roadmap, re.M):
        needs = set()
        for a, b in re.findall(r"T(\d+)(?:–T(\d+))?", field):
            needs.update(f"T{n:02d}" for n in range(int(a), int(b or a) + 1))
        graph[key] = needs
    return graph


class HandoffTests(unittest.TestCase):
    def test_resume(self):
        graph = tasks()
        self.assertEqual(set(TopologicalSorter(graph).static_order()), {f"T0{i}" for i in range(8)})

        def next_task(done, blocked=()):
            return min(
                t for t, deps in graph.items() if t not in done and t not in blocked and deps <= done
            )

        self.assertEqual(next_task({"T00"}), "T01")
        self.assertEqual(next_task({"T00", "T01", "T02"}, {"T03"}), "T04")
        changed = {"T04"}
        for key in TopologicalSorter(graph).static_order():
            if changed & graph[key]:
                changed.add(key)
        self.assertEqual(changed, {"T04", "T05", "T06", "T07"})
        self.assertEqual(next_task(set(graph) - changed), "T04")

    def test_milestones(self):
        doc = (ROOT / "ROADMAP.md").read_text()
        section = doc.split('<a id="milestones"></a>')[1].split('<a id="requirements"></a>')[0]
        graph = {}
        for name, field in re.findall(r"^\| (M\d+) [^|]+\| ([^|]+)\|", section, re.M):
            graph[name] = set()
            for a, b in re.findall(r"M(\d+)(?:–M(\d+))?", field.split("，")[0]):
                graph[name].update(f"M{i}" for i in range(int(a), int(b or a) + 1))
        self.assertEqual(set(graph), {f"M{i}" for i in range(12)})
        self.assertEqual(set(TopologicalSorter(graph).static_order()), set(graph))
        # When sync is blocked, model probes remain independent. Vehicle checks require M5.
        done = {"M0", "M1", "M2", "M3"}
        self.assertEqual({k for k, v in graph.items() if k not in done and v <= done}, {"M4", "M9"})
        self.assertEqual(graph["M6"], {"M5"})
        self.assertEqual(graph["M7"], {"M5"})
        self.assertEqual(graph["M11"], {"M6", "M7", "M8", "M9", "M10"})

    def test_links(self):
        for file in ("README.md", "ROADMAP.md", "ARCHITECTURE.md", "AGENTS.md"):
            for link in re.findall(r"\]\(([^)]+)\)", (ROOT / file).read_text()):
                if "://" not in link:
                    name, _, anchor = link.partition("#")
                    target = ROOT / (name or file)
                    if name.endswith("/"):
                        self.assertTrue(target.is_dir() and not anchor, link)
                        continue
                    text = target.read_text()
                    if anchor:
                        self.assertEqual(text.count(f'id="{anchor}"'), 1, link)
