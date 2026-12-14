"""Blind-spot search for the defender (docs/p4f-spec.md, P4f)."""

import copy
import pathlib
import sys
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "python"))
sys.path.insert(0, str(ROOT / "examples"))

from aeroweave import (StraightApproach, TeamDefender, TeamRunner, load_scenario,
                       validate_scenario)
from aeroweave.defense_metrics import defense_metrics
from aeroweave.defense_search import defense_search

BASE = str(ROOT / "scenarios" / "benchmark" / "d01-single.json")

KNOBS = [
    {"name": "miss", "type": "float", "path": "/sensors/0/miss_prob", "min": 0.0,
     "max": 0.95},
    {"name": "sensor_x", "type": "float", "path": "/sensors/0/x", "min": 35, "max": 90},
    {"name": "intruder_y", "type": "float", "path": "/drones/1/y", "min": 10, "max": 50},
]


def _intruder():
    return StraightApproach(speed=5.0)


def _leak(scenario, seeds, runs_dir):
    leaks = []
    for s in seeds:
        d = TeamDefender()
        r = TeamRunner({"defender": d.factory, "intruder": _intruder}).run(
            scenario, seed=s, hooks=[d], runs_dir=runs_dir)
        leaks.append(defense_metrics(r.run.path)["leak_rate"] or 0.0)
    return sum(leaks) / len(leaks)


class DefenseSearchTest(unittest.TestCase):

    def setUp(self):
        self._dir = tempfile.TemporaryDirectory()
        self.runs = self._dir.name
        self.addCleanup(self._dir.cleanup)

    def test_deterministic(self):
        kw = dict(search_seed=3, budget=5, screen_seeds=[101],
                  confirm_seeds=range(200, 202), runs_dir=self.runs)
        a = defense_search(BASE, KNOBS, TeamDefender, {"intruder": _intruder}, **kw)
        b = defense_search(BASE, KNOBS, TeamDefender, {"intruder": _intruder}, **kw)
        self.assertEqual(a.values, b.values)
        self.assertEqual(a.confirm_leak, b.confirm_leak)

    def test_known_bad_leaks_known_good_holds(self):
        base = load_scenario(BASE)
        # Known-bad: the sensor jammed (misses + false alarms) and displaced behind
        # the zone, the intruder off-axis, with wind -- the combination the search
        # finds. The defender cannot build a track in time and the intruder leaks.
        bad = copy.deepcopy(base)
        bad["sensors"][0].update({"miss_prob": 0.95, "false_alarm_rate": 2.0, "x": 88})
        bad["drones"][1]["y"] = 40
        bad["wind"] = {"steady": [2.0, 0.0]}
        self.assertGreater(_leak(bad, range(300, 305), self.runs), 0.5)
        # Known-good: the shipped scene -> no leak.
        self.assertEqual(_leak(base, range(300, 305), self.runs), 0.0)

    def test_finds_and_confirms_a_blind_spot(self):
        spot = defense_search(BASE, KNOBS, TeamDefender, {"intruder": _intruder},
                              search_seed=1, budget=12, screen_seeds=[101, 102],
                              confirm_seeds=range(200, 206), runs_dir=self.runs)
        self.assertGreater(spot.confirm_leak, 0.5)
        validate_scenario(spot.scenario)      # the found scenario is a valid scenario

    def test_save_writes_found(self):
        # Redirect the scenarios/found output to a temp dir so the shipped found
        # scenario is left untouched.
        import aeroweave.defense_search as ds
        with tempfile.TemporaryDirectory() as runs, \
                tempfile.TemporaryDirectory() as found:
            old = ds.FOUND
            ds.FOUND = pathlib.Path(found)
            self.addCleanup(lambda: setattr(ds, "FOUND", old))
            spot = defense_search(BASE, KNOBS, TeamDefender, {"intruder": _intruder},
                                  search_seed=1, budget=12, screen_seeds=[101, 102],
                                  confirm_seeds=range(200, 206), leak_threshold=0.5,
                                  runs_dir=runs, save=True)
            self.assertIsNotNone(spot.saved)
            validate_scenario(load_scenario(str(spot.saved)))


if __name__ == "__main__":
    unittest.main()
