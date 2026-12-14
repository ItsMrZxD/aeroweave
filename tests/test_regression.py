"""Statistical regression gating (docs/p5-spec.md, P5d)."""

import json
import math
import pathlib
import sys
import tempfile
import time
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "python"))
sys.path.insert(0, str(ROOT / "examples"))

from aeroweave import (Command, Outcome, Profile, ScenarioError, calibrate, gate, judge,
                       load_specs, regress, run)
from aeroweave.regression import UNPAIRED_OFFSET, outcomes_of
from aeroweave.stats import fisher_greater, newcombe_paired
from couriers import BlindCourier, Courier

SCENARIO = ROOT / "scenarios" / "assurance" / "no-fly-round.json"
PROFILE = ROOT / "profiles" / "regression-round.json"
SPECS = load_specs(ROOT / "specs" / "regression.json")
NO_FLY = load_specs(ROOT / "specs" / "no-fly.json")
# The dropout that sends drone 1 of BlindCourier into the zone (test_falsify.py).
DROPOUT = {"format": 1, "faults": [
    {"fault": "gps_dropout", "drone": 1, "at": 6.0, "duration": 4.8}]}


def small_profile(**changes):
    data = {"format": 1, "name": "small", "scenarios": {"round": str(SCENARIO)},
            "faults": {"dropout": DROPOUT}, "seed": 100}
    data.update(changes)
    return Profile.from_dict(data)


class ClockCourier(Courier):
    """Speed depends on the PC's clock: stochastic (D2)."""

    def step(self, obs):
        command = super().step(obs)
        scale = 1.0 - 0.2 * ((time.perf_counter_ns() // 100 % 1000) / 1000.0)
        return Command.velocity(command.a * scale, command.b * scale)


def table(n, fails=(), rho=5.0, strata=("s",), spec="x"):
    """{case: {spec: Outcome}} of n cases per stratum; those in fails fail."""
    return {(s, i): {spec: Outcome((s, i) in fails, -1.0 if (s, i) in fails else rho)}
            for s in strata for i in range(n)}


def fetcher(rule, spec="x", asked=None):
    """A gate() fetcher: rule(stratum, seed) -> (failed, robustness)."""
    def fetch(cases):
        if asked is not None:
            asked.extend(cases)
        return {c: {spec: Outcome(*rule(*c))} for c in cases}
    return fetch


def fine(stratum, seed):
    return False, 5.0 + (seed % 7) / 10


def rows(result, test, group="all"):
    return next(r for r in result["harm"] if r["test"] == test and r["group"] == group)


class JudgeTests(unittest.TestCase):
    def test_mcnemar_on_the_pairs_that_differ(self):
        a = table(40, fails={("s", 0)})
        b = table(40, fails={("s", i) for i in range(1, 11)})
        result = judge(a, b, {"x": 1.0}, alpha=0.05)
        row = rows(result, "rate")
        self.assertEqual((row["only_a"], row["only_b"]), (1, 10))
        self.assertAlmostEqual(row["p"], 2 * (1 + 11) / 2 ** 11)
        self.assertTrue(result["regression"])
        self.assertFalse(result["non_inferior"])
        # The other way round is an improvement: no harm, whatever McNemar says.
        better = judge(b, a, {"x": 1.0}, alpha=0.05)
        self.assertEqual(rows(better, "rate")["p"], 1.0)
        self.assertFalse(better["regression"])

    def test_no_difference_is_not_yet_no_regression(self):
        same = table(5)
        result = judge(same, same, {"x": 1.0}, alpha=0.05, rate_margin=0.05)
        self.assertFalse(result["regression"])
        self.assertFalse(result["non_inferior"])          # 5 cases bound nothing
        self.assertGreater(result["rest"][0]["rate_upper"], 0.05)
        many = table(120)
        self.assertTrue(judge(many, many, {"x": 1.0}, alpha=0.05)["non_inferior"])

    def test_the_non_inferiority_margin(self):
        a = table(120)
        b = table(120, fails={("s", i) for i in range(3)})       # 2.5 % more
        for margin, ok in ((0.02, False), (0.1, True)):
            result = judge(a, b, {"x": 100.0}, alpha=0.05, rate_margin=margin)
            self.assertEqual(result["rest"][0]["rate_ok"], ok)
        upper = newcombe_paired(0, 3, 0, 117, z=1.6448536269514722)[1]
        self.assertAlmostEqual(result["rest"][0]["rate_upper"], upper)

    def test_the_robustness_margin(self):
        a = {("s", i): {"x": Outcome(False, 5.0 + i % 3)} for i in range(30)}
        b = {k: {"x": Outcome(False, v["x"].robustness - 1.0 - (k[1] % 2) / 10)}
             for k, v in a.items()}                     # loses about 1.05, never fails
        within = judge(a, b, {"x": 2.0}, alpha=0.05, rate_margin=0.2)
        self.assertFalse(within["regression"])
        self.assertTrue(within["non_inferior"])
        beyond = judge(a, b, {"x": 0.5}, alpha=0.05, rate_margin=0.2)
        self.assertTrue(beyond["regression"])
        self.assertLessEqual(rows(beyond, "slack")["p_adjusted"], 0.05)
        self.assertEqual(rows(beyond, "rate")["p"], 1.0)
        self.assertFalse(beyond["non_inferior"])
        # Unpaired, the spread between the cases hides more.
        self.assertGreater(rows(judge(a, b, {"x": 0.5}, alpha=0.05, paired=False),
                                "slack")["p"], rows(beyond, "slack")["p"])

    def test_no_slack_no_loss_allowed(self):
        a = table(60, rho=0.0)
        self.assertTrue(judge(a, a, {"x": 0.0}, alpha=0.05, rate_margin=0.1)
                        ["rest"][0]["slack_ok"])
        b = {**a, ("s", 3): {"x": Outcome(False, -0.001)}}
        self.assertFalse(judge(a, b, {"x": 0.0}, alpha=0.05)["rest"][0]["slack_ok"])

    def test_an_error_is_worse_than_the_margin(self):
        a = table(30)
        b = {k: {"x": Outcome(True, None, True)} for k in a}
        result = judge(a, b, {"x": 1.0}, alpha=0.05)
        self.assertTrue(result["regression"])
        self.assertAlmostEqual(rows(result, "slack")["effect"], -6.0)

    def test_holm_and_bh_over_specs_and_strata(self):
        strata = ("calm", "windy")
        a = table(30, strata=strata)
        b = table(30, strata=strata, fails={("windy", i) for i in range(7)})
        for case in a:
            a[case]["y"] = b[case]["y"] = Outcome(False, 1.0)
        results = {c: judge(a, b, {"x": 1.0, "y": 0.2}, alpha=0.05, correction=c)
                   for c in ("holm", "bh")}
        self.assertEqual(len(results["holm"]["harm"]), 2 * 3 * 2)
        for name, result in results.items():
            row = rows(result, "rate", "windy")
            self.assertAlmostEqual(row["p"], 2 / 2 ** 7)
            self.assertGreater(row["p_adjusted"], row["p"], name)
        for holm, bh in zip(results["holm"]["harm"], results["bh"]["harm"]):
            self.assertGreaterEqual(holm["p_adjusted"], bh["p_adjusted"])
        self.assertEqual(rows(results["holm"], "rate", "calm")["p"], 1.0)
        pooled = judge(a, b, {"x": 1.0}, alpha=0.05, by_stratum=False)
        self.assertEqual({r["group"] for r in pooled["harm"]}, {"all"})

    def test_unpaired_uses_fisher(self):
        a, b = table(20), table(20, fails={("s", i) for i in range(6)})
        row = rows(judge(a, b, {"x": 1.0}, alpha=0.05, paired=False), "rate")
        self.assertNotIn("only_b", row)
        self.assertAlmostEqual(row["p"], 2 * fisher_greater(6, 20, 0, 20))
        self.assertAlmostEqual(fisher_greater(6, 20, 0, 20),
                               math.comb(20, 6) / math.comb(40, 6))
        self.assertEqual(fisher_greater(0, 5, 3, 5), 1.0)

    def test_paired_needs_the_same_cases(self):
        with self.assertRaises(ValueError):
            judge(table(5), table(6), {"x": 1.0}, alpha=0.05)

    def test_calibration_is_a_share_of_the_slack(self):
        base = {("s", i): {"no-fly": Outcome(False, r), "on-time": Outcome(False, 0.0)}
                for i, r in enumerate((2.0, 4.0, 9.0))}
        self.assertEqual(calibrate(base, SPECS, 0.25), {"no-fly": 1.0, "on-time": 0.0})


class GateTests(unittest.TestCase):
    OPTIONS = {"margins": {"x": 1.0}, "looks": (20, 40, 80), "rate_margin": 0.1}

    def test_stops_early_and_confirms(self):
        asked = []

        def worse(s, seed):
            return (True, -1.0) if seed % 2 else (False, 5.0)

        d = gate(fetcher(fine, asked=asked), fetcher(worse), ["s"], **self.OPTIONS)
        self.assertEqual((d.verdict, d.n, len(d.looks)), ("regression", 20, 1))
        self.assertAlmostEqual(d.looks[0]["alpha"], 0.05 / 4)
        self.assertIsNotNone(d.held_out)
        # Held-out seeds come after everything the sequential part could have used.
        self.assertEqual([seed for _, seed in asked],
                         [*range(20), *range(80, 160)])
        self.assertEqual(len(asked), len(set(asked)))

    def test_looks_spend_at_most_alpha(self):
        def slight(s, seed):
            return (True, -1.0) if seed % 40 == 0 else fine(s, seed)

        d = gate(fetcher(fine), fetcher(slight), ["s"], **self.OPTIONS)
        self.assertEqual([look["n"] for look in d.looks], [20, 40, 80][:len(d.looks)])
        self.assertLessEqual(sum(look["alpha"] for look in d.looks), 0.05 + 1e-12)

    def test_the_same_system_is_no_regression(self):
        d = gate(fetcher(fine), fetcher(fine), ["s", "t"], **self.OPTIONS)
        self.assertEqual(d.verdict, "no-regression")

    def test_held_out_seeds_can_overrule(self):
        def only_at_first(s, seed):
            return (True, -1.0) if seed < 80 and seed % 2 else fine(s, seed)

        d = gate(fetcher(fine), fetcher(only_at_first), ["s"], **self.OPTIONS)
        self.assertEqual(d.verdict, "inconclusive")
        self.assertIn("not confirmed", d.reason)
        d = gate(fetcher(fine), fetcher(only_at_first), ["s"], held_out=0, **self.OPTIONS)
        self.assertEqual((d.verdict, d.held_out), ("regression", None))

    def test_too_few_cases_are_inconclusive(self):
        d = gate(fetcher(fine), fetcher(fine), ["s"], {"x": 1.0}, looks=(4, 8),
                 rate_margin=0.05)
        self.assertEqual((d.verdict, d.n, d.held_out), ("inconclusive", 8, None))

    def test_unpaired_gives_b_its_own_seeds(self):
        asked = []
        gate(fetcher(fine), fetcher(fine, asked=asked), ["s"], paired=False,
             **self.OPTIONS)
        self.assertTrue(all(seed >= UNPAIRED_OFFSET for _, seed in asked))

    def test_bad_arguments(self):
        for bad in ({"looks": (8, 4)}, {"looks": ()}, {"alpha": 0}, {"rate_margin": 1},
                    {"correction": "none"}):
            with self.assertRaises(ValueError, msg=bad):
                gate(fetcher(fine), fetcher(fine), ["s"], {"x": 1.0}, **bad)


class ProfileTests(unittest.TestCase):
    def test_hash_is_of_the_content(self):
        profile = Profile.load(PROFILE)
        self.assertEqual(list(profile.strata), ["calm", "dropout", "gusts"])
        self.assertEqual(profile.hash, Profile.load(PROFILE).hash)
        base = small_profile()
        self.assertEqual(base.hash, small_profile(name="other").hash)
        self.assertNotEqual(base.hash, small_profile(seed=101).hash)
        self.assertNotEqual(base.hash, small_profile(faults={"dropout": None}).hash)

    def test_cross_product_and_the_applied_schedule(self):
        profile = small_profile(faults={"none": None, "dropout": DROPOUT})
        self.assertEqual(list(profile.strata), ["round/none", "round/dropout"])
        self.assertNotIn("faults", profile.scenario("round/none", 3))
        self.assertEqual(len(profile.scenario("round/dropout", 3)["faults"]), 1)

    def test_bad_profiles(self):
        for bad in ({"format": 2}, {"format": 1, "scenarios": {}},
                    {"format": 1, "scenarios": {"r": str(SCENARIO)}, "nope": 1},
                    {"format": 1, "scenarios": {"r": str(SCENARIO)},
                     "strata": [{"name": "a", "scenario": "r", "faults": "gone"}]}):
            with self.assertRaises(ScenarioError, msg=bad):
                Profile.from_dict(bad)


class EndToEndTests(unittest.TestCase):
    OPTIONS = {"looks": (10, 20), "calibration": 5, "rate_margin": 0.25}

    def test_the_same_controller_is_no_regression(self):
        report = regress(small_profile(), Courier, Courier, NO_FLY, **self.OPTIONS)
        self.assertEqual(report.verdict, "no-regression", report.reason)
        self.assertEqual((report.paired, report.determinism, report.differential),
                         (True, {"a": "D0", "b": "D0"}, ()))
        self.assertEqual(report.profile_sha256, small_profile().hash)
        json.dumps(report.to_dict(), allow_nan=False)

    def test_a_regression_and_its_differential_set(self):
        def once():
            return regress(small_profile(), Courier, BlindCourier, NO_FLY,
                           metrics=lambda path: {"frames": len(
                               (path / "frames.jsonl").read_bytes().splitlines())},
                           **self.OPTIONS)

        report = once()
        self.assertEqual(report.verdict, "regression", report.reason)
        self.assertEqual(report.to_dict(), once().to_dict())     # per seed set
        self.assertEqual(report.metrics["frames"]["n"], 30)      # 10 and 20 held out
        self.assertEqual(report.flights, 5 + 2 * 30)
        seeds = {c.seed for c in report.differential}
        self.assertGreaterEqual(len(seeds), 10)
        self.assertGreaterEqual(min(seeds), 105)                 # not a calibration seed
        values = [c.robustness_b for c in report.differential]
        self.assertEqual(values, sorted(values))
        case = report.differential[0]
        self.assertTrue(case.robustness_b < 0 <= case.robustness_a)
        with tempfile.TemporaryDirectory() as runs:         # it is what falsify takes
            for controller, failed in ((Courier, False), (BlindCourier, True)):
                result = run(case.scenario, controller, case.seed, runs_dir=runs)
                self.assertEqual(outcomes_of(result, NO_FLY)["no-fly"].failed, failed)

    def test_a_stochastic_system_falls_back_to_unpaired(self):
        options = {**self.OPTIONS, "margins": {"no-fly": 3.0}}
        report = regress(small_profile(), Courier, ClockCourier, NO_FLY, **options)
        self.assertEqual(report.determinism, {"a": "D0", "b": "D2"})
        self.assertFalse(report.paired)
        self.assertEqual(report.differential, ())
        self.assertNotIn("only_b", report.looks[0]["harm"][0])
        with self.assertRaisesRegex(ValueError, "not licensed"):
            regress(small_profile(), Courier, ClockCourier, NO_FLY, paired=True,
                    **options)

    def test_a_controller_error_fails_every_spec(self):
        class Broken(Courier):
            def step(self, obs):
                raise RuntimeError("no")

        with tempfile.TemporaryDirectory() as runs:
            result = run(SCENARIO, Broken, 0, runs_dir=runs)
            self.assertEqual(outcomes_of(result, NO_FLY),
                             {"no-fly": Outcome(True, None, True)})

    def test_unknown_margin(self):
        with self.assertRaisesRegex(ValueError, "no spec"):
            regress(small_profile(), Courier, Courier, NO_FLY, margins={"gone": 1.0})


if __name__ == "__main__":
    unittest.main()
