"""The experiment statistics against numbers worked out by hand. No DLL."""

import math
import pathlib
import sys
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "python"))

from aeroweave.stats import (mcnemar_exact, mean_summary, newcombe_paired,
                             paired_rate, paired_summary, rate_summary, t_value,
                             wilson)


class TestT(unittest.TestCase):
    def test_table(self):
        for df, value in ((1, 12.706), (2, 4.303), (7, 2.365), (29, 2.045), (30, 2.042),
                          (40, 2.021), (60, 2.000), (120, 1.980)):
            self.assertEqual(t_value(df), value, df)

    def test_between_and_beyond(self):
        self.assertAlmostEqual(t_value(35), (2.042 + 2.021) / 2)
        self.assertAlmostEqual(t_value(50), (2.021 + 2.000) / 2)
        self.assertAlmostEqual(t_value(90), 1.990)
        self.assertEqual(t_value(121), 1.96)
        self.assertEqual(t_value(10000), 1.96)
        with self.assertRaises(ValueError):
            t_value(0)


class TestMean(unittest.TestCase):
    def test_eight_values(self):
        # Mean 5; squared differences add up to 32, so s^2 = 32/7 and
        # s / sqrt(8) = sqrt(4/7); t(7) = 2.365.
        s = mean_summary([2, 4, 4, 4, 5, 5, 7, 9])
        half = 2.365 * math.sqrt(4 / 7)
        self.assertEqual((s["mean"], s["min"], s["max"], s["n"]), (5.0, 2, 9, 8))
        self.assertAlmostEqual(s["std"], math.sqrt(32 / 7))
        self.assertAlmostEqual(s["ci_low"], 5 - half)
        self.assertAlmostEqual(s["ci_high"], 5 + half)
        self.assertAlmostEqual(s["ci_high"], 6.787772, places=5)

    def test_nulls_are_skipped(self):
        s = mean_summary([None, 1, 2, None, 3])
        self.assertEqual((s["mean"], s["std"], s["n"]), (2.0, 1.0, 3))
        self.assertAlmostEqual(s["ci_high"] - s["mean"], 4.303 / math.sqrt(3))

    def test_one_value_and_none(self):
        self.assertEqual(mean_summary([4.5]),
                         {"mean": 4.5, "std": None, "ci_low": None, "ci_high": None,
                          "min": 4.5, "max": 4.5, "n": 1})
        self.assertEqual(mean_summary([None]),
                         {"mean": None, "std": None, "ci_low": None, "ci_high": None,
                          "min": None, "max": None, "n": 0})


class TestRates(unittest.TestCase):
    def test_wilson_8_of_10(self):
        # z^2 = 3.8416: centre (0.8 + 0.19208) / 1.38416, half width
        # 1.96 sqrt(0.016 + 0.009604) / 1.38416.
        low, high = wilson(8, 10)
        self.assertAlmostEqual(low, 0.490162, places=4)
        self.assertAlmostEqual(high, 0.943318, places=4)

    def test_ends(self):
        # 0 of n: upper end z^2 / (n + z^2).
        self.assertEqual(wilson(0, 10)[0], 0.0)
        self.assertAlmostEqual(wilson(0, 10)[1], 3.8416 / 13.8416)
        self.assertAlmostEqual(wilson(10, 10)[0], 10 / 13.8416)
        self.assertEqual(wilson(10, 10)[1], 1.0)
        self.assertEqual(wilson(0, 0), (None, None))

    def test_summary(self):
        s = rate_summary([True, None, False, True, True])
        self.assertEqual((s["rate"], s["n"]), (0.75, 4))
        self.assertEqual((s["ci_low"], s["ci_high"]), wilson(3, 4))
        self.assertEqual(rate_summary([]),
                         {"rate": None, "ci_low": None, "ci_high": None, "n": 0})


class TestPaired(unittest.TestCase):
    def test_only_shared_seeds(self):
        # Differences 1, 2, 3 (seeds 4 and 5 have no partner): 2 +- 4.303/sqrt(3).
        d = paired_summary({1: 5, 2: 7, 3: 9, 4: 1}, {1: 4, 2: 5, 3: 6, 5: 100})
        self.assertEqual((d["mean"], d["n"], d["significant"]), (2.0, 3, False))
        self.assertAlmostEqual(d["ci_low"], 2 - 4.303 / math.sqrt(3))
        self.assertAlmostEqual(d["ci_high"], 2 + 4.303 / math.sqrt(3))

    def test_pairing_removes_the_shared_noise(self):
        # Both vary a lot between seeds, but their difference hardly does.
        a = {1: 110, 2: 211, 3: 312}
        b = {1: 100, 2: 200, 3: 300}
        d = paired_summary(a, b)
        self.assertEqual((d["mean"], d["significant"]), (11.0, True))
        self.assertTrue(paired_summary(b, a)["significant"])
        self.assertLess(paired_summary(b, a)["ci_high"], 0)

    def test_equal_and_short(self):
        self.assertFalse(paired_summary({1: 2, 2: 3}, {1: 2, 2: 3})["significant"])
        one = paired_summary({1: 5}, {1: 1})
        self.assertEqual((one["mean"], one["ci_low"], one["significant"]),
                         (4.0, None, False))
        nothing = paired_summary({1: None}, {1: 1})
        self.assertEqual((nothing["mean"], nothing["n"]), (None, 0))


class TestPairedRate(unittest.TestCase):
    """Bounded [0,1] rate differences (review 2, docs/review-2-response.md C1)."""

    def test_mcnemar_values(self):
        self.assertEqual(mcnemar_exact(0, 0), 1.0)
        self.assertAlmostEqual(mcnemar_exact(9, 0), 2 / 2 ** 9)   # 0.00390625
        self.assertAlmostEqual(mcnemar_exact(10, 0), 2 / 2 ** 10)
        self.assertEqual(mcnemar_exact(5, 5), 1.0)                # symmetric, capped

    def test_newcombe_within_range(self):
        for counts in ((9, 0, 0, 1), (10, 0, 0, 0), (0, 0, 0, 10), (2, 3, 4, 1)):
            low, high = newcombe_paired(*counts)
            self.assertGreaterEqual(low, -1.0)
            self.assertLessEqual(high, 1.0)
        self.assertEqual(newcombe_paired(0, 0, 0, 0), (None, None))

    def test_blind_spot_pattern_is_bounded(self):
        # Nine of ten seeds leak before, none after: the exact PLAN-proof shape. The
        # old Student-t path gave [+0.67, +1.13]; the bounded path must stay in range.
        before = {s: (1.0 if s < 209 else 0.0) for s in range(200, 210)}
        after = {s: 0.0 for s in range(200, 210)}
        r = paired_rate(before, after)
        self.assertEqual(r["n"], 10)
        self.assertAlmostEqual(r["mean"], 0.9)
        self.assertGreaterEqual(r["ci_low"], -1.0)
        self.assertLessEqual(r["ci_high"], 1.0)
        self.assertGreater(r["ci_low"], 0.0)
        self.assertTrue(r["significant"])
        self.assertAlmostEqual(r["p_mcnemar"], 2 / 2 ** 9)

    def test_fractional_rate_has_no_mcnemar(self):
        # Multi-intruder leak rates are not 0/1, so there is no 2x2 McNemar table,
        # but the bootstrap interval is still clipped to [-1, 1].
        before = {1: 0.5, 2: 1.0, 3: 0.5, 4: 0.0}
        after = {1: 0.0, 2: 0.5, 3: 0.0, 4: 0.0}
        r = paired_rate(before, after)
        self.assertIsNone(r["p_mcnemar"])
        self.assertGreaterEqual(r["ci_low"], -1.0)
        self.assertLessEqual(r["ci_high"], 1.0)

    def test_no_change(self):
        same = {1: 1.0, 2: 0.0, 3: 1.0}
        r = paired_rate(same, same)
        self.assertEqual(r["mean"], 0.0)
        self.assertFalse(r["significant"])
        self.assertEqual(r["p_mcnemar"], 1.0)


if __name__ == "__main__":
    unittest.main()
