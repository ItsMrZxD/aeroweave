"""The static_obstacle factor (docs/m6-spec.md section 10): flying into an
obstacle or the world edge. Hand-built cases first, then the real engine (build
it first: build.ps1)."""

import math
import pathlib
import sys
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "python"))

from aeroweave import (DRONE_ACTIVE, HIT_DRONE, HIT_EDGE, HIT_OBSTACLE, OBS_POSITION,
                       CEngine, Command, DroneController, Obs, State, ToyEngine,
                       explain, run)
from aeroweave.blackbox import Step
from aeroweave.explain import CAUSES, PRIORITY, primary_cause

BOX = {"type": "rect", "x": 20, "y": 5, "w": 4, "h": 10}
FINDER = {"beams": 16, "max_range": 10, "noise": 0.05}


def scenario(range_finder=None, x=10, obstacles=(BOX,), **changes):
    sensors = {} if range_finder is None else {"range": range_finder}
    return {
        "format": 1, "name": "static", "world": {"width": 40, "height": 20},
        "control_hz": 10, "time_limit": 8,
        "drone_types": {"quad": {"max_speed": 5, "max_accel": 100, "sensors": sensors}},
        "drones": [{"id": 0, "type": "quad", "x": x, "y": 10}],
        "obstacles": list(obstacles), **changes,
    }


def flying(vx):
    class Straight(DroneController):
        def step(self, obs):
            return Command.velocity(vx, 0)

    return Straight


class TestHandBuilt(unittest.TestCase):
    """One step: the drone at (18, 10) heading east, then touching x = 19.7."""

    def check(self, ranges=(), what=HIT_OBSTACLE, finder=FINDER, sc=None, t=0.1):
        sc = sc or scenario(None if finder is None else {**finder, "beams": 1,
                                                         "fov": 0.1})
        before = State(0, DRONE_ACTIVE, 18.0, 10.0, 5.0, 0.0, 0.0, 1.0, 0.3)
        after = State(0, 1, 19.7, 10.0, 0.0, 0.0, 0.0, 1.0, 0.3)
        obs = Obs(0, OBS_POSITION, 18.0, 10.0, 5.0, 0.0, 0.0, 1.0, ranges=tuple(ranges))
        step = Step(0.0, {0: before}, {0: obs}, {}, {}, {}, {0: after}, [], {}, None,
                    False)
        scene = explain.Scene(sc, 0.1, 3.0)
        failure = explain.Failure(t, 0, "collision", what=what)
        return explain.check(failure, [step], scene)["static_obstacle"]

    def test_without_a_range_finder(self):
        found = self.check(finder=None)
        self.assertTrue(found.present)
        self.assertEqual(found.value, {"hit": "obstacle", "range_finder": False,
                                       "seen": None, "in_scenario": True})
        self.assertEqual(
            found.detail,
            "it flew into an obstacle it could have known about (no range finder; "
            'obstacle is in the scenario, which reset() gets as info["scenario"])')

    def test_a_reading_that_ends_on_the_object(self):
        self.assertIs(self.check([2.0]).value["seen"], True)

    def test_readings_that_do_not_count(self):
        # Short of it, beyond it, a dead beam.
        for reading in (1.0, 2.9, None):
            found = self.check([reading])
            self.assertIs(found.value["seen"], False, reading)
            self.assertIn("did not report it within 3 m", found.detail)

    def test_too_far_to_count(self):
        far = {"type": "rect", "x": 22, "y": 5, "w": 4, "h": 10}
        sc = scenario({**FINDER, "beams": 1, "fov": 0.1}, obstacles=(far,))
        self.assertIs(self.check([4.0], sc=sc).value["seen"], False)

    def test_too_long_ago_or_no_readings(self):
        self.assertIsNone(self.check([2.0], t=1.5).value["seen"])
        self.assertIsNone(self.check().value["seen"])

    def test_the_nearest_obstacle_is_the_one_hit(self):
        other = {"type": "polygon", "points": [[15, 9], [16, 9], [16, 11]]}
        sc = scenario({**FINDER, "beams": 1, "fov": 0.1}, obstacles=(other, BOX))
        self.assertIs(self.check([2.0], sc=sc).value["seen"], True)

    def test_an_obstacle_the_scenario_does_not_have(self):
        found = self.check(finder=None, sc=scenario(obstacles=()))
        self.assertIs(found.value["in_scenario"], False)
        self.assertNotIn("could have known", found.detail)

    def test_the_edge(self):
        found = self.check(finder=None, what=HIT_EDGE, sc=scenario(obstacles=()))
        self.assertEqual((found.value["hit"], found.value["in_scenario"]),
                         ("edge", True))
        self.assertIn("flew into the world edge", found.detail)

    def test_not_for_drones(self):
        self.assertFalse(self.check(what=HIT_DRONE).present)

    def test_ranking(self):
        self.assertEqual(PRIORITY[-1], "static_obstacle")
        self.assertEqual(CAUSES[-2:], ("static_obstacle", "unexplained"))
        for other in PRIORITY[:-1]:
            self.assertEqual(primary_cause({other, "static_obstacle"}), other)
        self.assertEqual(primary_cause({"wind", "static_obstacle"}), "static_obstacle")


class TestRealEngine(unittest.TestCase):
    def crash(self, sc, vx=5, engine=CEngine, **kw):
        result = run(sc, flying(vx), 1, engine=engine(), record=False, **kw)
        (failure,) = result.failures
        factors = {f["name"]: f for f in failure["factors"]}
        return failure, factors["static_obstacle"]

    def test_into_a_box_without_a_range_finder(self):
        failure, found = self.crash(scenario())
        self.assertEqual(failure["primary"], "static_obstacle")
        self.assertEqual(found["value"], {"hit": "obstacle", "range_finder": False,
                                          "seen": None, "in_scenario": True})
        self.assertIn("hit an obstacle", failure["summary"])
        self.assertIn("no range finder", failure["summary"])

    def test_into_a_box_with_a_range_finder(self):
        failure, found = self.crash(scenario(FINDER))
        self.assertEqual(failure["primary"], "static_obstacle")
        self.assertEqual(found["value"], {"hit": "obstacle", "range_finder": True,
                                          "seen": True, "in_scenario": True})
        self.assertIn("its range finder reported it", failure["summary"])

    def test_a_range_finder_that_reports_nothing(self):
        _failure, found = self.crash(scenario({**FINDER, "p_max": 1.0}))
        self.assertIs(found["value"]["seen"], False)

    def test_beams_turn_with_the_drone(self):
        # One narrow forward beam; this drone comes from the right, heading west.
        sc = scenario({**FINDER, "beams": 1, "fov": 0.1}, x=34)
        _failure, found = self.crash(sc, vx=-5)
        self.assertIs(found["value"]["seen"], True)

    def test_into_a_polygon(self):
        wedge = {"type": "polygon", "points": [[20, 5], [24, 10], [20, 15]]}
        _failure, found = self.crash(scenario(FINDER, obstacles=(wedge,)))
        self.assertIs(found["value"]["seen"], True)

    def test_into_the_world_edge(self):
        failure, found = self.crash(scenario(FINDER, obstacles=()), vx=-5)
        self.assertEqual(failure["primary"], "static_obstacle")
        self.assertEqual((found["value"]["hit"], found["value"]["seen"]), ("edge", True))

    def test_a_fault_still_takes_the_blame(self):
        sc = scenario(faults=[{"at": 0.0, "drone": 0, "fault": "compass_drift",
                               "duration": 8, "strength": 0.01}])
        failure, found = self.crash(sc)
        self.assertTrue(found["present"])
        self.assertEqual(failure["primary"], "fault_active")

    def test_an_engine_without_range_finders(self):
        failure, found = self.crash(scenario(FINDER), engine=ToyEngine)
        self.assertEqual(failure["primary"], "static_obstacle")
        self.assertEqual((found["value"]["range_finder"], found["value"]["seen"]),
                         (True, None))


if __name__ == "__main__":
    unittest.main()
