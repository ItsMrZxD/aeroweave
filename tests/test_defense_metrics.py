"""Defense metrics + benchmark (docs/p4e-spec.md, P4e)."""

import json
import pathlib
import sys
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "python"))
sys.path.insert(0, str(ROOT / "examples"))

from aeroweave import StraightApproach, TeamDefender, TeamRunner
from aeroweave.defense_metrics import aggregate, compare, defense_metrics
from aeroweave.experiment import load_definition
from aeroweave.types import DRONE_ACTIVE

SINGLE = str(ROOT / "scenarios" / "benchmark" / "d01-single.json")
BENCH = str(ROOT / "scenarios" / "benchmark" / "defense-bench-1.json")


def _write(folder, name, lines):
    with open(folder / name, "w", encoding="utf-8", newline="\n") as f:
        for line in lines:
            f.write(json.dumps(line, separators=(",", ":")) + "\n")


def _toy_run(folder):
    """A hand-made two-step run: one defender (0), one intruder (1) tagged at t=1.
    One confirmed track sits on the intruder; the defender is never tracked."""
    folder = pathlib.Path(folder)
    (folder).mkdir(parents=True, exist_ok=True)
    with open(folder / "scenario.json", "w", encoding="utf-8", newline="\n") as f:
        json.dump({"drones": [{"id": 0, "team": "defender"},
                              {"id": 1, "team": "intruder"}]}, f)
    with open(folder / "metrics.json", "w", encoding="utf-8", newline="\n") as f:
        json.dump({"hooks": {"defense": {
            "intruders": [1], "got_through": [], "tagged": [1],
            "tags": [{"drone": 1, "by": 0, "t": 1.0, "distance": 1.5}],
            "breaches": []}}}, f)
    _write(folder, "detections.jsonl", [
        {"t": 0.0, "sensor": "r", "drone": 1, "bearing": 0.0, "elevation": 0.0,
         "range": 10.0, "false": False}])
    _write(folder, "tracks.jsonl", [
        {"t": 0.0, "tracks": [{"id": 1, "x": 10.0, "y": 0.0, "z": 0.0,
                               "engaged": True}]},
        {"t": 1.0, "tracks": [{"id": 1, "x": 10.0, "y": 0.0, "z": 0.0,
                               "engaged": True}]}])
    act = DRONE_ACTIVE
    _write(folder, "frames.jsonl", [
        {"t": 0.0, "truth": [[0, act, 0.0, 0.0, 0.0, 0, 0, 0, 0, 0, 1.0],
                             [1, act, 10.0, 0.0, 0.0, 0, 0, 0, 0, 0, 1.0]], "cmd": []},
        {"t": 1.0, "truth": [[0, act, 0.0, 0.0, 0.0, 0, 0, 0, 0, 0, 1.0],
                             [1, act, 10.0, 0.0, 0.0, 0, 0, 0, 0, 0, 1.0]], "cmd": []}])
    _write(folder, "events.jsonl", [
        {"t": 1.0, "type": "tag", "drone": 1, "other": 0, "value": 1.5}])


class DefenseMetricsTest(unittest.TestCase):

    def setUp(self):
        self._dir = tempfile.TemporaryDirectory()
        self.runs = self._dir.name
        self.addCleanup(self._dir.cleanup)

    def test_hand_made_run(self):
        folder = pathlib.Path(self.runs) / "toy"
        _toy_run(folder)
        m = defense_metrics(folder)
        self.assertEqual(m["intruders"], 1)
        self.assertEqual(m["leaked"], 0)
        self.assertEqual(m["leak_rate"], 0.0)
        self.assertFalse(m["any_leak"])
        self.assertEqual(m["tags"], 1)
        self.assertEqual(m["time_to_tag"], 1.0)
        self.assertEqual(m["time_to_first_detection"], 0.0)
        self.assertEqual(m["false_engaged"], 0)        # the track sits on the intruder
        # Two steps x two live drones = 4 gt; the lone track matches drone 1, so
        # drone 0 is missed twice: mota = 1 - 2/4 = 0.5.
        self.assertEqual(m["misses"], 2)
        self.assertEqual(m["ghosts"], 0)
        self.assertEqual(m["id_switches"], 0)
        self.assertAlmostEqual(m["mota"], 0.5)
        # The intruder (drone 1) is tracked every step; only the defender is missed,
        # so intruder-only MOTA is perfect even though all-drone MOTA is 0.5.
        self.assertAlmostEqual(m["mota_intruder"], 1.0)
        self.assertEqual(m["responders_per_tag"], 1.0)

    def test_real_single(self):
        d = TeamDefender()
        r = TeamRunner({"defender": d.factory,
                        "intruder": lambda: StraightApproach(speed=5.0)}).run(
            SINGLE, seed=1, hooks=[d], runs_dir=self.runs)
        m = defense_metrics(r.run.path)
        self.assertEqual(m["leak_rate"], 0.0)
        self.assertIsNotNone(m["time_to_tag"])
        self.assertGreater(m["mota"], 0.8)
        self.assertFalse(m["any_false_response"])

    def _scored(self, seeds):
        out = {}
        for s in seeds:
            d = TeamDefender()
            r = TeamRunner({"defender": d.factory,
                            "intruder": lambda: StraightApproach(speed=5.0)}).run(
                SINGLE, seed=s, hooks=[d], runs_dir=self.runs)
            out[s] = defense_metrics(r.run.path)
        return out

    def test_aggregate_cis(self):
        agg = aggregate(self._scored([1, 2, 3]))
        s = agg["mota"]
        self.assertLessEqual(s["ci_low"], s["mean"])
        self.assertLessEqual(s["mean"], s["ci_high"])
        self.assertEqual(agg["any_leak"]["rate"], 0.0)

    def test_compare_self(self):
        by = self._scored([1, 2, 3])
        c = compare(by, by)["time_to_tag"]
        self.assertFalse(c["significant"])
        self.assertAlmostEqual(c["mean"], 0.0)

    def test_compare_leak_rate_is_bounded(self):
        # The PLAN-proof pattern: nine of ten seeds leak before, none after. The
        # paired leak-rate difference must stay in [-1, 1] (the old Student-t path
        # reported an impossible upper bound above 1) and carry an exact McNemar p.
        before = {s: {"leak_rate": (1.0 if s < 209 else 0.0)} for s in range(200, 210)}
        after = {s: {"leak_rate": 0.0} for s in range(200, 210)}
        c = compare(before, after, metrics=("leak_rate",))["leak_rate"]
        self.assertGreaterEqual(c["ci_low"], -1.0)
        self.assertLessEqual(c["ci_high"], 1.0)
        self.assertGreater(c["ci_low"], 0.0)
        self.assertTrue(c["significant"])
        self.assertAlmostEqual(c["p_mcnemar"], 2 / 2 ** 9)   # only_a=9, only_b=0

    def test_determinism(self):
        d = TeamDefender()
        r = TeamRunner({"defender": d.factory,
                        "intruder": lambda: StraightApproach(speed=5.0)}).run(
            SINGLE, seed=7, hooks=[d], runs_dir=self.runs)
        self.assertEqual(defense_metrics(r.run.path), defense_metrics(r.run.path))

    def test_benchmark_loads(self):
        d = load_definition({"format": 1, "name": "defbench-test",
                             "scenarios": {"benchmark": BENCH},
                             "controllers": [{"name": "c", "file":
                                              "examples/go_to_waypoint.py",
                                              "class": "GoToWaypoint"}],
                             "record": "none"})
        self.assertEqual(len(d["scenarios"]), 6)


if __name__ == "__main__":
    unittest.main()
