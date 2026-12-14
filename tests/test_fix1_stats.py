"""Review fix round 1, part C (docs/m5-spec.md section 9): corrections, bootstrap
and signed-rank intervals, rules on bounds, the seed planner, the pairing check
and the new experiment keys. No DLL."""

import json
import math
import pathlib
import sys
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "python"))

from aeroweave import experiment, report
from aeroweave.stats import (benjamini_hochberg, binomial_tail, bootstrap_interval,
                             holm, mean_summary, paired_summary, pearson,
                             rate_summary, seeds_needed, skewness, t_tail, t_test,
                             wilcoxon, wilson)


class Lists(unittest.TestCase):
    def close(self, got, expected, places=7):
        self.assertEqual(len(got), len(expected))
        for a, b in zip(got, expected):
            if b is None:
                self.assertIsNone(a)
            else:
                self.assertAlmostEqual(a, b, places)


class TestCorrections(Lists):
    P = [0.01, 0.04, 0.03, 0.005]

    def test_holm(self):
        # Sorted: 4 x .005 = .02, 3 x .01 = .03, 2 x .03 = .06, 1 x .04 raised to .06.
        self.close(holm(self.P), [0.03, 0.06, 0.06, 0.02])
        self.close(holm([0.9, 0.5]), [1.0, 1.0])

    def test_benjamini_hochberg(self):
        # Sorted: .005 x 4/1 = .02, .01 x 4/2 = .02, .03 x 4/3 = .04, .04 x 4/4 = .04.
        self.close(benjamini_hochberg(self.P), [0.02, 0.04, 0.04, 0.02])
        # A larger p-value pulls a smaller one's q down.
        self.close(benjamini_hochberg([0.04, 0.041]), [0.041, 0.041])

    def test_none_is_not_a_comparison(self):
        for correct in (holm, benjamini_hochberg):
            self.close(correct([None, 0.02, None, 0.5]), [None, 0.04, None, 0.5])
            self.assertEqual(correct([]), [])
            self.assertEqual(correct([None]), [None])


class TestPValues(unittest.TestCase):
    def test_student_t(self):
        # The table's own points have 5% outside.
        for t, df in ((12.706, 1), (2.571, 5), (2.045, 29), (1.980, 120)):
            self.assertAlmostEqual(2 * t_tail(t, df), 0.05, 3)
        # df 1 is the Cauchy distribution, df 2 has 1/2 - t / (2 sqrt(2 + t^2)).
        self.assertAlmostEqual(t_tail(1.0, 1), 0.25)
        self.assertAlmostEqual(t_tail(2.0, 2), 0.5 - 1 / math.sqrt(6))
        self.assertAlmostEqual(t_tail(-1.0, 1), 0.75)
        self.assertEqual(t_tail(0.0, 7), 0.5)
        self.assertEqual(t_tail(math.inf, 7), 0.0)

    def test_t_test(self):
        # 1, 2, 3: mean 2, s 1, t = 2 sqrt(3) on 2 degrees of freedom.
        summary = mean_summary([1, 2, 3])
        t = 2 * math.sqrt(3)
        tail = 0.5 - t / (2 * math.sqrt(2 + t * t))
        self.assertAlmostEqual(t_test(summary), 2 * tail)
        self.assertAlmostEqual(t_test(summary, 0, 1), tail)
        self.assertAlmostEqual(t_test(summary, 0, -1), 1 - tail)
        self.assertEqual(t_test(summary, 2.0), 1.0)

    def test_t_test_without_spread(self):
        same = mean_summary([5, 5, 5])
        self.assertEqual((t_test(same, 4), t_test(same, 5)), (0.0, 1.0))
        self.assertEqual((t_test(same, 4, 1), t_test(same, 4, -1)), (0.0, 1.0))
        self.assertEqual(t_test(same, 5, 1), 1.0)
        self.assertIsNone(t_test(mean_summary([5])))
        self.assertIsNone(t_test(mean_summary([])))

    def test_binomial(self):
        self.assertAlmostEqual(binomial_tail(9, 10, 0.5), 11 / 1024)
        self.assertAlmostEqual(binomial_tail(73, 73, 0.95), 0.95 ** 73)
        self.assertEqual(binomial_tail(0, 10, 0.2), 1.0)
        self.assertEqual(binomial_tail(1, 10, 0.0), 0.0)
        self.assertEqual(binomial_tail(10, 10, 1.0), 1.0)
        self.assertEqual(binomial_tail(11, 10, 0.5), 0.0)
        self.assertAlmostEqual(binomial_tail(1, 5000, 0.001), 1 - 0.999 ** 5000)


class TestWilcoxon(unittest.TestCase):
    def test_all_one_way(self):
        # Only one of the 2^n sign patterns is as extreme, on each side.
        self.assertAlmostEqual(wilcoxon([1, 2, 3, 4, 5]), 2 / 32)
        self.assertAlmostEqual(wilcoxon([-1, -2, -3, -4, -5]), 2 / 32)

    def test_published_values(self):
        # n = 10, rank sum of the smaller side 8: two-sided p = 50 / 1024.
        self.assertAlmostEqual(wilcoxon([1, 2, 3, 4, 5, 6, 7, -8, 9, 10]), 0.048828125)
        # The same, side 9 (ranks 1 and 8): 66 / 1024.
        self.assertAlmostEqual(wilcoxon([-1, 2, 3, 4, 5, 6, 7, -8, 9, 10]), 0.064453125)

    def test_ties_and_zeros(self):
        self.assertAlmostEqual(wilcoxon([2, 2, 2]), 0.25)
        self.assertEqual(wilcoxon([1, 1, -1]), 1.0)
        # Ranks 1.5, 1.5, 3, all positive.
        self.assertAlmostEqual(wilcoxon([1, 1, 4]), 0.25)
        self.assertAlmostEqual(wilcoxon([0, 1, 0, 2, 3, 4, 5, None]), 2 / 32)
        self.assertEqual(wilcoxon([0, 0]), 1.0)
        self.assertIsNone(wilcoxon([]))
        self.assertIsNone(wilcoxon([None]))

    def test_exact_up_to_25_then_normal(self):
        self.assertAlmostEqual(wilcoxon(list(range(1, 26))) * 2 ** 25, 2.0)
        # n = 26: W+ = 351, mean 175.5, variance 26 * 27 * 53 / 24.
        z = (175.5 - 0.5) / math.sqrt(26 * 27 * 53 / 24)
        self.assertAlmostEqual(wilcoxon(list(range(1, 27))), math.erfc(z / math.sqrt(2)))
        # All tied: the variance loses (26^3 - 26) / 48.
        variance = 26 * 27 * 53 / 24 - (26 ** 3 - 26) / 48
        z = (175.5 - 0.5) / math.sqrt(variance)
        self.assertAlmostEqual(wilcoxon([3] * 26), math.erfc(z / math.sqrt(2)))


class TestShape(unittest.TestCase):
    def test_skewness(self):
        # m2 = 16, m3 = 96: g1 = 1.5, times sqrt(5 * 4) / 3.
        self.assertAlmostEqual(skewness([0, 0, 0, 0, 10]), 1.5 * math.sqrt(20) / 3)
        self.assertAlmostEqual(skewness([1, 2, None, 3]), 0.0)
        self.assertIsNone(skewness([2, 2, 2]))
        self.assertIsNone(skewness([1, 2]))

    def test_bootstrap_is_deterministic(self):
        values = [math.sqrt(i) ** 3 for i in range(40)] + [None]
        first = bootstrap_interval(values, "seed")
        self.assertEqual(first, bootstrap_interval(values, "seed"))
        self.assertNotEqual(first, bootstrap_interval(values, "another"))
        mean = sum(values[:-1]) / 40
        self.assertTrue(0 < first[0] < mean < first[1] < values[-2], first)

    def test_bootstrap_ends(self):
        self.assertEqual(bootstrap_interval([4, 4, 4], 1), (4.0, 4.0))
        self.assertEqual(bootstrap_interval([4], 1), (None, None))
        self.assertEqual(bootstrap_interval([None, None], 1), (None, None))

    def test_bootstrap_near_the_t_interval_for_even_data(self):
        values = list(range(100))
        low, high = bootstrap_interval(values, 7)
        summary = mean_summary(values)
        self.assertAlmostEqual(low, summary["ci_low"], delta=1.5)
        self.assertAlmostEqual(high, summary["ci_high"], delta=1.5)


class TestPairing(unittest.TestCase):
    def test_correlation(self):
        self.assertAlmostEqual(pearson([1, 2, 3], [10, 20, 30]), 1.0)
        self.assertAlmostEqual(pearson([1, 2, 3], [3, 2, 1]), -1.0)
        # Means 2 and 2: products 1, 0, 0 over sqrt(2 * 2).
        self.assertAlmostEqual(pearson([1, 2, 3], [1, 3, 2]), 0.5)
        self.assertIsNone(pearson([1, 2], [1, 2]))
        self.assertIsNone(pearson([1, 1, 1], [1, 2, 3]))

    def test_in_the_paired_summary(self):
        a = {1: 1, 2: 2, 3: 3, 4: None, 5: 9}
        b = {1: 1, 2: 3, 3: 2, 4: 7, 6: 1}
        d = paired_summary(a, b)
        self.assertAlmostEqual(d["r"], 0.5)           # seeds 1, 2 and 3 only
        self.assertEqual(d["n"], 3)
        self.assertEqual(d["p"], 1.0)                 # differences 0, -1, 1
        self.assertEqual(d["p_wilcoxon"], 1.0)


class TestSeedPlanner(unittest.TestCase):
    def test_zero_failures(self):
        self.assertEqual(seeds_needed(0.95), 73)
        self.assertLess(wilson(72, 72)[0], 0.95)
        self.assertGreaterEqual(wilson(73, 73)[0], 0.95)
        self.assertEqual(seeds_needed(0.5), 4)        # n / (n + 3.8416)
        self.assertEqual(seeds_needed(0.0), 1)

    def test_with_failures(self):
        n = seeds_needed(0.9, assumed_rate=0.95)
        self.assertGreaterEqual(wilson(0.95 * n, n)[0], 0.9)
        self.assertLess(wilson(0.95 * (n - 1), n - 1)[0], 0.9)

    def test_never(self):
        self.assertIsNone(seeds_needed(1.0))
        self.assertIsNone(seeds_needed(0.95, assumed_rate=0.95))
        self.assertIsNone(seeds_needed(0.95, assumed_rate=0.5))

    def test_confidence(self):
        # One-sided 95% needs fewer seeds than the default interval.
        self.assertEqual(seeds_needed(0.95, conf=0.90), 52)
        for bad in ({"conf": 1}, {"assumed_rate": 1.5}):
            with self.assertRaises(ValueError):
                seeds_needed(0.9, **bad)


def rule(metric="success", op=">=", value=0.95, stat="rate", **more):
    return {"metric": metric, "stat": stat, "op": op, "value": value, **more}


class TestRules(unittest.TestCase):
    def check(self, summary, seeds=None, **kw):
        return experiment.check_rule(rule(**kw), {"success": summary}, seeds)

    def test_thirty_of_thirty_is_not_95_percent(self):
        result = self.check(rate_summary([True] * 30), 30)
        self.assertEqual((result["value"], result["bound"], result["pass"]),
                         (1.0, "lower", False))
        self.assertAlmostEqual(result["compared"], 30 / 33.8416)
        self.assertEqual((result["cannot_pass"], result["seeds_needed"]), (True, 73))
        self.assertAlmostEqual(result["p"], 0.95 ** 30)

    def test_enough_seeds(self):
        result = self.check(rate_summary([True] * 73), 73)
        self.assertTrue(result["pass"])
        self.assertNotIn("cannot_pass", result)
        # Enough seeds, one failure: fails, but it could have passed.
        result = self.check(rate_summary([True] * 72 + [False]), 73)
        self.assertFalse(result["pass"])
        self.assertNotIn("cannot_pass", result)

    def test_point_keeps_the_old_way(self):
        result = self.check(rate_summary([True] * 30), 30, bound="point")
        self.assertEqual((result["bound"], result["compared"], result["pass"],
                          result["p"]), ("point", 1.0, True, None))
        self.assertNotIn("cannot_pass", result)

    def test_upper_bound(self):
        summary = rate_summary([False] * 30)
        result = self.check(summary, 30, op="<=", value=0.2)
        self.assertEqual((result["bound"], result["compared"], result["pass"]),
                         ("upper", summary["ci_high"], True))
        self.assertAlmostEqual(result["p"], 0.8 ** 30)
        result = self.check(summary, 30, op="<=", value=0.05)
        self.assertEqual((result["pass"], result["cannot_pass"], result["seeds_needed"]),
                         (False, True, 73))
        result = self.check(summary, 30, op="<", value=0.05)
        self.assertEqual(result["seeds_needed"], 73)

    def test_never_passable(self):
        for op, value in ((">=", 1.0), (">", 1.0), ("<=", 0.0), ("<", 0.0)):
            result = self.check(rate_summary([True] * 5), 5, op=op, value=value)
            self.assertEqual((result["cannot_pass"], result["seeds_needed"]),
                             (True, None), (op, value))

    def test_the_stated_number_is_the_fewest(self):
        for op, value in ((">=", 0.5), (">", 0.9), (">=", 0.99), ("<=", 0.1)):
            result = self.check(rate_summary([True]), 1, op=op, value=value)
            n = result["seeds_needed"]
            self.assertNotIn("cannot_pass", self.check(
                rate_summary([True] * n), n, op=op, value=value))
            self.assertTrue(self.check(rate_summary([True] * (n - 1)), n - 1, op=op,
                                       value=value)["cannot_pass"])

    def test_ci_stat_is_flagged_too(self):
        result = self.check(rate_summary([True] * 30), 30, stat="ci_low")
        self.assertEqual((result["bound"], result["seeds_needed"]), ("point", 73))

    def test_means(self):
        metrics = {"gap": mean_summary([4, 5, 6])}
        low, high = metrics["gap"]["ci_low"], metrics["gap"]["ci_high"]

        def check(op, value, stat="mean"):
            return experiment.check_rule(rule("gap", op, value, stat), metrics)

        self.assertEqual((check(">=", 2.5)["compared"], check(">=", 2.5)["pass"]),
                         (low, True))
        self.assertEqual((check(">=", 3.0)["value"], check(">=", 3.0)["pass"]),
                         (5.0, False))
        self.assertEqual((check("<=", 6.0)["compared"], check("<=", 6.0)["pass"]),
                         (high, False))
        self.assertLess(check(">=", 2.5)["p"], 0.025)
        self.assertGreater(check(">=", 3.0)["p"], 0.025)
        for stat in ("min", "max"):
            self.assertEqual(check(">=", 4, stat)["bound"], "point")
        self.assertEqual(check("==", 5)["bound"], "point")
        self.assertNotIn("cannot_pass", check(">=", 100))

    def test_one_value_has_no_bound(self):
        result = experiment.check_rule(rule("gap", ">=", 0, "mean"),
                                       {"gap": mean_summary([4])})
        self.assertEqual((result["value"], result["compared"], result["pass"]),
                         (4.0, None, False))

    def test_a_stat_the_metric_does_not_have(self):
        # No value, no pass: not even if the mean's interval would satisfy it.
        result = experiment.check_rule(rule("gap", ">", -100, "rate"),
                                       {"gap": mean_summary([4, 5, 6])})
        self.assertEqual((result["value"], result["compared"], result["pass"],
                          result["p"]), (None, None, False, None))

    def test_skewed_metrics_use_the_bootstrap(self):
        summary = {**mean_summary([4, 5, 6]), "ci_method": "bootstrap",
                   "boot_ci_low": 4.4, "boot_ci_high": 5.6}
        result = experiment.check_rule(rule("gap", ">=", 4.2, "mean"), {"gap": summary})
        self.assertEqual((result["compared"], result["pass"]), (4.4, True))
        result = experiment.check_rule(rule("gap", "<=", 5.5, "mean"), {"gap": summary})
        self.assertEqual((result["compared"], result["pass"]), (5.6, False))


def results(seeds=range(1, 31), wall=1.0):
    """results.jsonl lines of controllers a and b: b flies 2 m further than a
    (paired well), and its gap has nothing to do with a's."""
    lines = []
    for controller, extra in (("a", 0.0), ("b", 2.0)):
        for seed in seeds:
            scatter = (seed * 7) % 13 if controller == "a" else (seed * 5) % 11
            lines.append({
                "scenario": "s", "variant": "base", "controller": controller,
                "seed": seed, "verdict": "pass", "error": None, "run": None,
                "metrics": {
                    "success": True, "steps": 10,
                    "path_length_mean": seed + extra + (0.01 if seed % 2 else 0),
                    "min_separation": float(scatter),
                    "collisions": 1 if seed == 1 else 0,
                    "drones_lost": seed % 3,
                    "wall_time_s": wall * scatter},
                "failures": [], "normal_windows": []})
    return lines


def definition(**changes):
    return {"name": "x", "seeds": list(range(1, 31)), "rules": [
        rule(), rule("min_separation", ">=", 0.0, "mean"),
        rule("collisions", "<=", 1.0, "mean")],
        "controllers": [{"name": "a"}, {"name": "b"}], **changes}


class TestSummary(unittest.TestCase):
    def test_ci_method(self):
        metrics = experiment.summarise(definition(), results())["groups"][0]["metrics"]
        for name in ("path_length_mean", "min_separation", "collisions"):
            self.assertEqual(metrics[name]["ci_method"], "bootstrap", name)
            self.assertLessEqual(metrics[name]["boot_ci_low"], metrics[name]["mean"])
            self.assertGreaterEqual(metrics[name]["boot_ci_high"], metrics[name]["mean"])
        self.assertGreater(skewness([1] + [0] * 29), 1)
        self.assertEqual(metrics["drones_lost"]["ci_method"], "t")
        self.assertNotIn("boot_ci_low", metrics["drones_lost"])
        self.assertNotIn("ci_method", metrics["success"])

    def test_repeats_and_ignores_the_wall_clock(self):
        fast = experiment.summarise(definition(), results(wall=1.0))
        slow = experiment.summarise(definition(), results(wall=3.5))
        self.assertEqual(fast, experiment.summarise(definition(), results(wall=1.0)))
        for part in fast["groups"] + fast["paired"] + slow["groups"] + slow["paired"]:
            del part["metrics"]["wall_time_s"]
        self.assertEqual(fast, slow)

    def test_exploratory_corrects_everything(self):
        summary = experiment.summarise(definition(), results())
        self.assertEqual((summary["purpose"], summary["primary"]), ("exploratory", []))
        paired = summary["paired"][0]["metrics"]
        self.assertIsNone(paired["wall_time_s"]["p_holm"])
        self.assertIsNone(paired["wall_time_s"]["q_bh"])
        tested = [d for name, d in paired.items() if name != "wall_time_s"]
        self.assertEqual([d["p_holm"] for d in tested], holm([d["p"] for d in tested]))
        self.assertEqual([d["q_bh"] for d in tested],
                         benjamini_hochberg([d["p"] for d in tested]))
        self.assertTrue(all(d["exploratory"] for d in paired.values()))
        self.assertGreater(paired["path_length_mean"]["r"], 0.99)
        self.assertLess(paired["min_separation"]["r"], 0.3)
        rules = [r for g in summary["groups"] for r in g["rules"]]
        self.assertEqual([r["p_holm"] for r in rules], holm([r["p"] for r in rules]))
        self.assertNotIn("q_bh", rules[0])

    def test_confirmatory_corrects_the_primary_ones_with_holm(self):
        made = definition(purpose="confirmatory",
                          primary=["path_length_mean", "success"])
        summary = experiment.summarise(made, results())
        paired = summary["paired"][0]["metrics"]
        first = paired["path_length_mean"]
        self.assertEqual((first["exploratory"], first["p_holm"], first["q_bh"]),
                         (False, first["p"], None))          # a family of one
        others = [d for name, d in paired.items()
                  if name not in ("path_length_mean", "wall_time_s")]
        self.assertTrue(all(d["exploratory"] and d["p_holm"] is None for d in others))
        self.assertEqual([d["q_bh"] for d in others],
                         benjamini_hochberg([d["p"] for d in others]))
        rules = [r for g in summary["groups"] for r in g["rules"]]
        primary = [r for r in rules if r["rule"]["metric"] == "success"]
        self.assertEqual([r["p_holm"] for r in primary],
                         holm([r["p"] for r in primary]))
        self.assertTrue(all(r["p_holm"] is None and r["exploratory"]
                            for r in rules if r["rule"]["metric"] != "success"))


class TestReport(unittest.TestCase):
    def text(self, **changes):
        made = definition(**changes)
        lines = results()
        summary = experiment.summarise(made, lines)
        shown = {"start_time": "now", "workers": 1, "python": "3", "git_commit": None,
                 "engine": {"name": "fake", "version": "0"}, "scenarios": [{}],
                 "variants": [{}], "benchmark": None, "cheat": False,
                 "compute_budget_ms": None, "budget_mode": "log", **made}
        return report.text(shown, lines, summary,
                           experiment.thoroughness([], lines))

    def test_exploratory(self):
        text = self.text()
        self.assertIn("- Purpose: exploratory", text)
        self.assertIn("| p | p (Holm) | q (BH) | Wilcoxon p | r (seeds) | "
                      "significant after correction |", text)
        self.assertIn("pairing weak; trajectories diverge", text)
        self.assertIn("Holm over", text)
        self.assertIn("(boot ", text)
        self.assertIn("| judged on | p | p (Holm) | result |", text)
        self.assertIn("cannot pass with 30 seeds; needs ≥ 73", text)
        self.assertIn("2 cannot pass with this many seeds", text)
        self.assertIn("lower bound 0.886", text)

    def test_confirmatory(self):
        text = self.text(purpose="confirmatory", primary=["path_length_mean", "success",
                                                          "no_such"])
        self.assertIn("- Purpose: confirmatory (primary metrics: path_length_mean, "
                      "success, no_such)", text)
        self.assertIn("### Primary metrics (confirmatory)", text)
        self.assertIn("### Other metrics (exploratory)", text)
        self.assertIn("Primary metrics no run has (a typo?): no_such.", text)
        self.assertIn("Primary metrics that are rates (success)", text)
        self.assertIn("(exploratory) |", text)

    def test_point_rule_says_so(self):
        text = self.text(rules=[rule(bound="point")])
        self.assertIn("| value 1.000 | - | - | pass |", text)
        self.assertIn("2 of 2 passed.", text)

    def test_timeouts_are_warned_about(self):
        line = {"scenario": "s", "variant": "base", "controller": "a", "seed": 1,
                "verdict": "error", "error": "timeout after 5 s", "metrics": {}}
        found = report.warnings({"cheat": False, "compute_budget_ms": None}, [line])
        self.assertIn("1 runs hit the run timeout", found[0])

    def test_replay_wording(self):
        lines = results()
        lines[0]["failures"] = [{
            "t": 1.0, "drone": 0, "event": "collision", "primary": "gps_error",
            "factors": ["gps_error"], "counterfactual": {
                "baseline_reproduced": True, "p_base": 1.0,
                "tests": [{"name": "perfect_gps", "effect": 1.0}],
                "proven": ["perfect_gps"], "verdict": "caused_by: perfect_gps"}}]
        made = definition(counterfactual=True)
        summary = experiment.summarise(made, lines)
        shown = {"start_time": "now", "workers": 1, "python": "3", "git_commit": None,
                 "engine": {"name": "fake", "version": "0"}, "scenarios": [{}],
                 "variants": [{}], "benchmark": None, "cheat": False,
                 "compute_budget_ms": None, "budget_mode": "log", **made}
        text = report.text(shown, lines, summary, experiment.thoroughness([], lines))
        self.assertIn("## Intervention effects (replay)", text)
        self.assertIn("| intervention effect: perfect_gps | 1 |", text)
        self.assertIn("| First flagged factor | failures | share [95% CI] |", text)
        for old in ("Proven causes", "proven in", "primary cause", "caused_by"):
            self.assertNotIn(old, text)


class TestDefinition(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.temp = pathlib.Path(temp.name)
        (self.temp / "s.json").write_text(json.dumps({"name": "s"}), encoding="utf-8")
        (self.temp / "c.py").write_text("class C:\n    pass\n", encoding="utf-8")

    def load(self, **changes):
        return experiment.load_definition({
            "format": 1, "name": "d", "scenarios": [str(self.temp / "s.json")],
            "controllers": [{"name": "c", "file": str(self.temp / "c.py"),
                             "class": "C"}], "seeds": [1], **changes})

    def test_defaults(self):
        loaded = self.load()
        self.assertEqual((loaded["purpose"], loaded["primary"],
                          loaded["run_timeout_s"]), ("exploratory", [], 600))
        self.assertNotIn("cf_replicas", loaded)
        self.assertNotIn("cf_horizons", loaded)
        (job,) = experiment.make_jobs(loaded)
        self.assertEqual(job["run_timeout_s"], 600)
        self.assertNotIn("cf_replicas", job)
        self.assertNotIn("cf_horizons", job)

    def test_given(self):
        loaded = self.load(purpose="confirmatory", primary=["collisions"],
                           run_timeout_s=None, cf_replicas=12, cf_horizons=[1, 3.0],
                           rules=[rule(bound="point"), rule(bound="interval")])
        self.assertEqual(loaded["primary"], ["collisions"])
        (job,) = experiment.make_jobs(loaded)
        self.assertEqual((job["run_timeout_s"], job["cf_replicas"], job["cf_horizons"]),
                         (None, 12, [1, 3.0]))

    def test_mistakes(self):
        for changes, said in (
                ({"purpose": "maybe"}, "purpose"),
                ({"purpose": "confirmatory"}, "primary"),
                ({"purpose": "confirmatory", "primary": []}, "primary"),
                ({"purpose": "confirmatory", "primary": "success"}, "primary"),
                ({"purpose": "confirmatory", "primary": ["a", "a"]}, "primary"),
                ({"primary": ["success"]}, "primary"),
                ({"run_timeout_s": 0}, "run_timeout_s"),
                ({"run_timeout_s": "60"}, "run_timeout_s"),
                ({"run_timeout_s": True}, "run_timeout_s"),
                ({"cf_replicas": 0}, "cf_replicas"),
                ({"cf_replicas": 2.5}, "cf_replicas"),
                ({"cf_replicas": None}, "cf_replicas"),
                ({"cf_horizons": []}, "cf_horizons"),
                ({"cf_horizons": 3.0}, "cf_horizons"),
                ({"cf_horizons": [0]}, "cf_horizons"),
                ({"cf_horizons": [1, 1.0]}, "cf_horizons"),
                ({"cf_horizons": ["3"]}, "cf_horizons"),
                ({"rules": [rule(bound="upper")]}, "bound"),
                ({"rules": [rule(bonud="point")]}, "bonud")):
            with self.assertRaisesRegex(experiment.ExperimentError, said, msg=changes):
                self.load(**changes)

    def test_what_run_gets(self):
        seen = []

        def spy(*args, **kw):
            seen.append({k: kw[k] for k in ("timeout_s", "cf_replicas", "cf_horizons")
                         if k in kw})
            raise RuntimeError("enough")

        original, experiment.run = experiment.run, spy
        self.addCleanup(setattr, experiment, "run", original)
        for changes in ({}, {"run_timeout_s": 2.5, "cf_replicas": 4,
                             "cf_horizons": [2.0]}):
            (job,) = experiment.make_jobs(self.load(**changes))
            line = experiment.run_job(job, str(self.temp / "runs"))
            self.assertEqual(line["verdict"], "error")
        self.assertEqual(seen, [{"timeout_s": 600},
                                {"timeout_s": 2.5, "cf_replicas": 4,
                                 "cf_horizons": [2.0]}])


if __name__ == "__main__":
    unittest.main()
