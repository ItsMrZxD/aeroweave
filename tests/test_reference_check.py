"""Unit test of defense_metrics.reference_check, the C8 regression guard (review 2, docs/review-2-response.md C8)."""
import pathlib, sys, unittest
ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "python"))
from aeroweave.defense_metrics import reference_check

class ReferenceCheck(unittest.TestCase):
    def test_within_bounds(self):
        summaries = {"leak_rate": {"mean": 0.0}, "mota_intruder": {"mean": 0.9}}
        bounds = {"leak_rate": {"max": 0.2}, "mota_intruder": {"min": 0.6}}
        r = reference_check(summaries, bounds)
        self.assertTrue(r["leak_rate"]["ok"])
        self.assertTrue(r["mota_intruder"]["ok"])

    def test_max_violation(self):
        r = reference_check({"leak_rate": {"mean": 0.5}}, {"leak_rate": {"max": 0.2}})
        self.assertFalse(r["leak_rate"]["ok"])
        self.assertEqual(r["leak_rate"]["mean"], 0.5)
        self.assertEqual(r["leak_rate"]["max"], 0.2)

    def test_min_violation(self):
        r = reference_check({"tagged_rate": {"mean": 0.4}}, {"tagged_rate": {"min": 0.6}})
        self.assertFalse(r["tagged_rate"]["ok"])

    def test_min_satisfied(self):
        r = reference_check({"tagged_rate": {"mean": 0.7}}, {"tagged_rate": {"min": 0.6}})
        self.assertTrue(r["tagged_rate"]["ok"])

    def test_missing_metric_is_not_ok(self):
        r = reference_check({}, {"leak_rate": {"max": 0.2}})
        self.assertFalse(r["leak_rate"]["ok"])
        self.assertIsNone(r["leak_rate"]["mean"])

    def test_none_mean_is_not_ok(self):
        r = reference_check({"leak_rate": {"mean": None}}, {"leak_rate": {"max": 0.2}})
        self.assertFalse(r["leak_rate"]["ok"])

    def test_only_bounded_metrics_returned(self):
        r = reference_check({"leak_rate": {"mean": 0.0}, "mota": {"mean": 0.3}},
                            {"leak_rate": {"max": 0.2}})
        self.assertEqual(set(r), {"leak_rate"})

if __name__ == "__main__":
    unittest.main()