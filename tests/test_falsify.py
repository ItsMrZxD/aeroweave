"""Falsification search and minimal counter-example (docs/p5-spec.md, P5c)."""

import contextlib
import io
import json
import pathlib
import sys
import tempfile
import time
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "python"))
sys.path.insert(0, str(ROOT / "examples"))

from aeroweave import (CEngine, Command, Score, Trace, check_specs, ddmin,
                       freeze_faults, load_scenario, load_specs, minimise, run,
                       score_run, to_3d, violation_rate)
from aeroweave.falsify import D2_REPEATS, _without, badness_of, size_of
from aeroweave.search import SearchError, load_definition, run_search
from couriers import BlindCourier, Courier

SCENARIO = ROOT / "scenarios" / "assurance" / "no-fly-round.json"
SEARCH = ROOT / "searches" / "falsify-no-fly.json"
SPEC = load_specs(ROOT / "specs" / "no-fly.json")[0]
DROPOUT = {"fault": "gps_dropout", "drone": 1, "at": 6.0, "duration": 4.8}
DECOY = {"fault": "motor_weak", "drone": 2, "at": 3.0, "duration": 2.0, "strength": 0.6}


def violating(**changes):
    """The round with the dropout that sends drone 1 into the zone, and clutter."""
    scenario = load_scenario(SCENARIO)
    scenario["faults"] = [dict(DROPOUT), dict(DECOY)]
    scenario.update(changes)
    return scenario


class ClockCourier(BlindCourier):
    """Speed depends on the PC's clock: stochastic (D2), but still violating."""

    def step(self, obs):
        command = super().step(obs)
        scale = 1.0 - 0.01 * ((time.perf_counter_ns() % 1000) / 1000.0)
        return Command.velocity(command.a * scale, command.b * scale)


class PartTests(unittest.TestCase):
    def test_ddmin_is_one_minimal(self):
        for needed in ({3}, {0, 7}, {1, 4, 6}, set(range(8))):
            self.assertEqual(set(ddmin(range(8), lambda keep: needed <= set(keep))),
                             needed)
        self.assertEqual(ddmin(range(8), lambda keep: True), [])
        # Not monotone: two of them, or none of 0, 1: still 1-minimal.
        kept = ddmin(range(6), lambda keep: len(set(keep) & {0, 1}) == 2)
        self.assertEqual(kept, [0, 1])

    def test_badness_falls_with_robustness(self):
        values = [badness_of(Score("fail" if r < 0 else "pass", r, None), 2.0)
                  for r in (-1e9, -5.0, -0.1, 0.0, 0.1, 5.0, 1e9)]
        self.assertEqual(values, sorted(values, reverse=True))
        self.assertTrue(all(v > 1 for v in values[:3]) and all(v <= 1 for v in values[3:]))
        # Below zero but not settled is not a violation.
        self.assertEqual(badness_of(Score("pass", -3.0, None), 2.0), 1.0)

    def test_an_unsettled_verdict_is_a_pass(self):
        spec = load_specs([{"id": "late", "requirement": "R", "stl": {
            "op": "eventually", "interval": [0, 60],
            "arg": {"op": ">=", "signal": "waypoints_reached", "value": 9}}}])[0]
        with tempfile.TemporaryDirectory() as runs:
            score = score_run(run(SCENARIO, Courier, 0, runs_dir=runs), spec)
        self.assertLess(score.robustness, 0)
        self.assertEqual((score.verdict, score.violates), ("pass", False))

    def test_removing_a_drone_takes_what_was_its(self):
        scenario = violating()
        small = _without(scenario, "drones", [0, 2, 3])
        self.assertEqual([d["id"] for d in small["drones"]], [1])
        self.assertEqual(small["faults"], [DROPOUT])
        self.assertEqual({w["drone"] for w in small["mission"]["waypoints"]}, {1})
        self.assertEqual(len(scenario["drones"]), 4)        # not changed
        bare = _without(_without(small, "wind", ["steady", "gust_strength"]),
                        "obstacles", [0])
        self.assertNotIn("wind", bare)
        self.assertNotIn("obstacles", bare)
        self.assertEqual(size_of(bare), {"drones": 1, "faults": 1, "noise": 3,
                                         "zones": 1, "waypoints": 2})

    def test_freezing_random_faults(self):
        scenario = violating(faults=[
            {"fault": "gps_noise", "drone": 0, "chance_per_s": 0.5, "duration": 1.0},
            {"fault": "compass_drift", "drone": "any", "at": 2.0},
            {"fault": "motor_weak", "drone": "all", "at": 3.0}])
        events = [{"t": 2.0, "type": "fault", "drone": 3, "fault": "compass_drift"},
                  {"t": 4.04, "type": "fault", "drone": 0, "fault": "gps_noise"}]
        faults = freeze_faults(scenario, events)["faults"]
        self.assertEqual(faults[0], {"fault": "gps_noise", "drone": 0, "at": 4.04,
                                     "duration": 1.0})
        self.assertEqual(faults[1], {"fault": "compass_drift", "drone": 3, "at": 2.0})
        self.assertEqual([f["drone"] for f in faults[2:]], [0, 1, 2, 3])
        # Two random terms of one fault cannot be told apart: kept.
        twins = violating(faults=[{"fault": "gps_noise", "drone": "any", "at": 1.0},
                                  {"fault": "gps_noise", "drone": "any", "at": 2.0}])
        self.assertEqual(freeze_faults(twins, events)["faults"], twins["faults"])


class MinimiseTests(unittest.TestCase):
    def test_a_minimal_byte_identical_reproducer(self):
        with tempfile.TemporaryDirectory() as out:
            small = minimise(violating(), SPEC, BlindCourier, 1, reference=Courier,
                             out=out)
            self.assertEqual((small.after["drones"], small.after["faults"],
                              small.level, small.byte_identical), (1, 1, "D0", True))
            self.assertNotIn("noise", small.after)
            self.assertLess(small.elements[1], small.elements[0])
            self.assertGreater(small.reduction, 0.5)
            self.assertLess(small.robustness, 0)
            self.assertLess(small.time_limit[1], small.time_limit[0])
            saved = load_scenario(small.path / "scenario.json")
            again = run(saved, BlindCourier, 1, runs_dir=out, name="again")
            for name in ("frames.jsonl", "events.jsonl"):
                self.assertEqual((again.path / name).read_bytes(),
                                 (small.path / name).read_bytes())
            self.assertFalse(check_specs([SPEC], Trace.from_run(again.path))[0].passed)
            margin = [json.loads(line) for line in
                      (small.path / "robustness.jsonl").read_text().splitlines()]
            self.assertGreater(margin[0]["rho"], 0)
            self.assertLess(min(m["rho"] for m in margin), 0)
            report = json.loads((small.path / "falsify.json").read_text())
            self.assertEqual(report["elements_after"], small.after)

            # 1-minimal: without any one element left, it no longer counts.
            for level in ("drones", "faults", "waypoints"):
                for k in range(small.after[level]):
                    key = saved["drones"][k]["id"] if level == "drones" else k
                    less = _without(saved, level, [key])
                    if not less["drones"]:
                        continue
                    result = run(less, BlindCourier, 1, runs_dir=out, name="less")
                    broken = score_run(result, SPEC).violates
                    fixed = run(less, Courier, 1, runs_dir=out, name="ref")
                    self.assertFalse(broken and not score_run(fixed, SPEC).violates,
                                     f"{level} {k} was not needed")

    def test_needs_a_violation(self):
        with tempfile.TemporaryDirectory() as out:
            with self.assertRaisesRegex(ValueError, "does not violate"):
                minimise(violating(), SPEC, Courier, 1, out=out)
            with self.assertRaisesRegex(ValueError, "reference violates"):
                minimise(violating(), SPEC, BlindCourier, 1, reference=BlindCourier,
                         out=out)

    def test_a_stochastic_system_gets_repeated_flights(self):
        with tempfile.TemporaryDirectory() as out:
            small = minimise(violating(), SPEC, ClockCourier, 1, out=out)
        self.assertEqual((small.level, small.byte_identical), ("D2", False))
        self.assertEqual(small.after["drones"], 1)
        self.assertEqual(D2_REPEATS % 2, 1)

    def test_on_3d(self):
        scenario = violating(faults=[dict(DROPOUT)])
        for controller, hits in ((BlindCourier, 2), (Courier, 0)):
            rate = violation_rate(to_3d(scenario), SPEC, controller, [1, 2],
                                  engine=CEngine())
            self.assertEqual((rate["violations"], rate["errors"]), (hits, 0))


class SearchTests(unittest.TestCase):
    def definition(self, **changes):
        definition = json.loads(SEARCH.read_text(encoding="utf-8"))
        definition.update(budget=16, population=8, confirm_seeds=4, confirm_top=2,
                          search_seed=5)
        definition.update(changes)
        return definition

    def test_the_search_judges_by_the_spec(self):
        with tempfile.TemporaryDirectory() as temp:
            outputs = []
            for workers in (1, 3):
                folder, summary = run_search(self.definition(), workers=workers,
                                             out=pathlib.Path(temp) / str(workers))
                outputs.append([(folder / name).read_bytes() for name in
                                ("evaluations.jsonl", "confirm.jsonl")])
            self.assertEqual(outputs[0], outputs[1])
            report = (folder / "report.md").read_text(encoding="utf-8")
            lines = [json.loads(l) for l in outputs[0][0].splitlines()]
        self.assertIn("Lowest robustness", report)
        self.assertIn("spec `no-fly`", report)
        for line in lines:
            for seed in line["seeds"]:
                self.assertEqual(seed["verdict"] == "fail", seed["robustness"] < 0)
        for method in ("ga", "random"):
            own = [l["robustness"] for l in lines if l["method"] == method]
            self.assertEqual(summary["totals"][method]["min_robustness"], min(own))
        self.assertTrue(all(s["seed"] >= 100000 for l in lines for s in l["seeds"]))

    def test_what_it_refuses(self):
        objective = self.definition()["objective"]
        for changes in ({"objective": {**objective, "spec": "none"}},
                        {"objective": {**objective, "scale": 0}},
                        {"objective": {**objective, "extra": 1}},
                        {"objective": {"specs": "no-such.json", "spec": "no-fly"}},
                        {"confirm": "equal"},
                        {"screen": "fixed", "screen_seeds": [1000]}):
            with self.assertRaises(SearchError, msg=changes):
                load_definition(self.definition(**changes))

    def test_shipped_searches_without_an_objective_are_as_before(self):
        definition = load_definition(ROOT / "searches" / "orca-crossing.json")
        self.assertNotIn("objective", definition)
        self.assertEqual(load_definition(SEARCH)["objective"]["spec"], "no-fly")

    def test_minimise_from_the_command_line(self):
        from aeroweave.search import main
        with tempfile.TemporaryDirectory() as temp:
            out = pathlib.Path(temp) / "s"
            path = pathlib.Path(temp) / "s.json"
            path.write_text(json.dumps(self.definition(search_seed=1, budget=24,
                                                       population=12, confirm_top=6)))
            said = io.StringIO()
            with contextlib.redirect_stdout(said), contextlib.redirect_stderr(said):
                self.assertEqual(main([str(path), "--out", str(out), "--minimise"]), 0)
            self.assertIn("minimal:", said.getvalue())
            done = json.loads((out / "falsify.json").read_text())
            self.assertLess(done["minimal"]["robustness"], 0)
            self.assertTrue((out / done["reproducer"] / "robustness.jsonl").is_file())


if __name__ == "__main__":
    unittest.main()
