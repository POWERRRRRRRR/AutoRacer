"""T00, T03. Fixtures are synthetic. No drivers or installed vehicle modules."""
from copy import deepcopy
from pathlib import Path
import unittest

from autoracer.common import Invalid, parse
from autoracer.compose import preview


def example():
    return parse((Path(__file__).resolve().parents[1]/"autoracer/preview.json").read_bytes())


class PreviewTests(unittest.TestCase):
    def test_order_and_provenance(self):
        d = example()
        original = deepcopy(d)
        base = preview(d)
        self.assertEqual(base["status"], "match")
        self.assertFalse(base["execution_authorized"])
        self.assertIn("rc-01", base["sources"])
        self.assertNotIn("obstacles", base["inputs"])
        self.assertNotIn("local", base["order"])
        self.assertEqual(d, original)
        d["request"] = dict(reversed(d["request"].items()))
        self.assertEqual(preview(d), base)
        d["vehicles"][0]["firmware"] = "different"
        self.assertNotEqual(preview(d)["sha256"], base["sha256"])

    def test_third_vehicle_without_adapter_change(self):
        d = example()
        base = preview(d)
        d["vehicles"].append(dict(d["vehicles"][0], id="test", model="Test", calibration="new"))
        self.assertEqual(base, preview(d))
        results = [preview(dict(d, request=dict(d["request"], vehicle=v["id"]))) for v in d["vehicles"]]
        self.assertEqual([r["model"] for r in results], ["RC", "Hooke2", "Test"])
        self.assertEqual(len({r["sha256"] for r in results}), 3)
        self.assertTrue(all("geometry" in r["recheck"] for r in results))

    def test_map_modes(self):
        for mode in ("ndt_only", "ndt_gnss_init", "ndt_gnss_fusion"):
            d = example()
            d["request"]["localization"] = mode
            self.assertEqual(preview(d)["status"], "match")
            d["request"].update(map="hall", course="hall-loop")
            if mode == "ndt_only":
                d["vehicles"][0]["sensors"].remove("gnss")
                result = preview(d)
                self.assertEqual(result["status"], "match")
                self.assertNotIn("gnss", result["inputs"])
            else:
                self.assertIn("map.frame", preview(d)["reason"])
                self.assertEqual(d["request"]["localization"], mode)

    def test_avoidance_and_six_rejections(self):
        base = example()
        base["request"]["avoidance"] = "shadow"
        self.assertEqual(preview(base)["trajectory"], "reference")
        base["request"]["avoidance"] = "enabled"
        self.assertEqual(preview(base)["trajectory"], "candidate")
        for mutation, diagnostic in [
            (lambda d: d["vehicles"][0]["sensors"].remove("obstacles"), "avoidance.needs"),
            (lambda d: d["modules"][4].update(output="reference"), "multiple writers"),
            (lambda d: d["modules"][3]["needs"].append("candidate"), "cycle"),
            (lambda d: d["modules"].append(d["modules"][0]), "duplicate"),
            (lambda d: d.update(schema=2), "unsupported"),
            (lambda d: d["profiles"][0].update(maximum_mps=5), "approved_mps"),
        ]:
            with self.subTest(diagnostic=diagnostic):
                d = deepcopy(base)
                mutation(d)
                result = preview(d)
                self.assertEqual(result["status"], "conflict")
                self.assertFalse(result["execution_authorized"])
                self.assertIn(diagnostic, result["reason"])

    def test_unknown_and_overrides(self):
        d = example()
        del d["vehicles"][0]["calibration"]
        result = preview(d)
        self.assertEqual(result["status"], "unknown")
        self.assertFalse(result["comparison_allowed"])
        self.assertFalse(result["execution_authorized"])
        d["request"]["environment"] = "real"
        self.assertEqual(preview(d)["status"], "conflict")

    def test_assets_and_profiles(self):
        d = example()
        low = preview(d)
        d["request"]["profile"] = "high"
        high = preview(d)
        self.assertEqual(low["order"], high["order"])
        self.assertEqual((low["maximum_mps"], high["maximum_mps"]), (3,4))
        for patch in ({"direction":"reverse"}, {"status":"revoked"}, {"map":"hall"}):
            d = example()
            d["courses"][0].update(patch)
            self.assertEqual(preview(d)["status"], "conflict")

    def test_duplicate_key(self):
        with self.assertRaises(Invalid):
            parse('{"version":1,"version":2}')
