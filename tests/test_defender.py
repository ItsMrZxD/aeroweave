"""The built-in defender (docs/p4d-spec.md, P4d)."""

import pathlib
import sys
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "python"))
sys.path.insert(0, str(ROOT / "examples"))

from aeroweave import (DefenderConfig, ScenarioError, ScriptedPath, StraightApproach,
                       TeamDefender, TeamRunner, load_scenario, validate_scenario)
from aeroweave.tracker import Track

import defend

SINGLE = str(ROOT / "scenarios" / "defense" / "single.json")
AMONG = str(ROOT / "scenarios" / "defense" / "among-traffic.json")
TWO = str(ROOT / "scenarios" / "defense" / "two-intruders.json")


def _intruder():
    return StraightApproach(speed=5.0)


def _traffic():
    return ScriptedPath(points=[(10, 50, 10.0)], speed=5.0)


def _eye(n):
    return [[1.0 if i == j else 0.0 for j in range(n)] for i in range(n)]


class DefenderTest(unittest.TestCase):

    def setUp(self):
        self._dir = tempfile.TemporaryDirectory()
        self.runs = self._dir.name
        self.addCleanup(self._dir.cleanup)

    def run_it(self, scenario, controllers, seed=0):
        d = TeamDefender()
        r = TeamRunner({"defender": d.factory, **controllers}).run(
            scenario, seed=seed, hooks=[d], runs_dir=self.runs)
        return d, r

    # --- proof 1: a single intruder is tagged before it breaches -----------------

    def test_single_zero_leakage(self):
        for seed in range(4):
            d, r = self.run_it(SINGLE, {"intruder": _intruder}, seed)
            self.assertEqual(r.got_through, (), f"intruder got through on seed {seed}")
            self.assertIn(1, r.tagged, f"intruder not tagged on seed {seed}")
            self.assertTrue(d.ever_assigned)

    # --- proof 2: the intruder is engaged, the passer-by is left alone -----------

    def test_among_traffic_tags_intruder(self):
        d, r = self.run_it(
            AMONG, {"intruder": _intruder, "traffic": _traffic})
        self.assertEqual(r.got_through, ())
        self.assertIn(1, r.tagged)        # the intruder
        self.assertNotIn(2, r.tagged)     # the traffic is never tagged

    def test_does_not_chase_traffic(self):
        """With only harmless traffic present, no responder is ever sent out."""
        scenario = load_scenario(AMONG)
        scenario["drones"] = [x for x in scenario["drones"]
                              if x.get("team") != "intruder"]
        for seed in range(5):
            d, r = self.run_it(scenario, {"traffic": _traffic}, seed)
            self.assertFalse(d.ever_assigned,
                             f"a responder chased the traffic on seed {seed}")

    # --- proof 3: two intruders, two responders, one each ------------------------

    def test_two_intruders_split(self):
        d, r = self.run_it(TWO, {"intruder": _intruder})
        self.assertEqual(r.got_through, ())
        self.assertEqual(set(r.tagged), {2, 3}, "both intruders should be tagged")
        self.assertEqual(len(set(r.tagged.values())), 2,
                         "a different responder should tag each intruder")
        self.assertFalse(d.double_assigned, "two responders took one track")

    # --- proof 4: a lost responder hands its target over -------------------------

    def test_handover_reassigns(self):
        d = TeamDefender()
        d.config = DefenderConfig()
        d.tall = True
        d.assignment = {}
        d.register(0, 12.0)
        d.register(1, 12.0)
        d.bodies[0].x, d.bodies[0].y, d.bodies[0].z = 50.0, 50.0, 8.0
        d.bodies[1].x, d.bodies[1].y, d.bodies[1].z = 50.0, 10.0, 8.0
        # A confirmed threat heading at the zone, in reach of both responders.
        track = Track(id=5, state=[30.0, 30.0, 8.0, 5.0, 0.0, 0.0], cov=_eye(6),
                      status="confirmed", hits=10, misses=0, age=20, last_t=1.0)
        d._assign([track])
        assigned = [i for i in (0, 1) if d.targets[i] is not None]
        self.assertEqual(len(assigned), 1, "exactly one responder should take it")
        first = assigned[0]
        d._drop(first)                                  # it is lost
        self.assertNotIn(first, d.bodies)
        self.assertIn(first, d.lost)
        d._assign([track])
        other = 1 - first
        self.assertIsNotNone(d.targets[other],
                             "the other responder should pick the track up")

    def test_on_lost_drops(self):
        d = TeamDefender()
        d.register(7, 10.0)
        body = d.factory()
        body.reset(7, {"drone_type": {"max_speed": 10.0}})
        body.on_lost("crash")
        self.assertNotIn(7, d.bodies)
        self.assertIn(7, d.lost)

    # --- proof 5: determinism ----------------------------------------------------

    def test_byte_identical(self):
        def files(seed, runs):
            d = TeamDefender()
            r = TeamRunner({"defender": d.factory, "intruder": _intruder}).run(
                SINGLE, seed=seed, hooks=[d], runs_dir=runs)
            return {name: (r.run.path / name).read_bytes()
                    for name in ("frames.jsonl", "events.jsonl", "detections.jsonl")}
        with tempfile.TemporaryDirectory() as a, tempfile.TemporaryDirectory() as b:
            self.assertEqual(files(3, a), files(3, b))

    # --- proof 6 (schema side) + the example -------------------------------------

    def test_defense_block_validates(self):
        scenario = load_scenario(SINGLE)
        scenario["defense"] = {
            "classify": {"approach_angle": 1.0, "min_closing": 0.5, "corridor": 5.0,
                         "engage_range": 60.0, "threat_persist": 10},
            "assign": {"stickiness": 0.8, "battery_floor": 0.2},
            "tracker": {"process_noise": 1.5, "n_confirm": 3, "measurement": "ekf"},
        }
        validate_scenario(scenario)        # no raise

    def test_defense_block_bad_value(self):
        scenario = load_scenario(SINGLE)
        scenario["defense"] = {"classify": {"corridor": -1.0}}
        with self.assertRaises(ScenarioError):
            validate_scenario(scenario)
        scenario["defense"] = {"tracker": {"measurement": "ukf"}}
        with self.assertRaises(ScenarioError):
            validate_scenario(scenario)

    def test_example_runs(self):
        d, r = defend.defend(SINGLE, {"intruder": _intruder}, runs_dir=self.runs)
        self.assertEqual(r.got_through, ())


if __name__ == "__main__":
    unittest.main()
