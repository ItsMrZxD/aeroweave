"""ORCA's static obstacles (docs/review-fix-2-spec.md, part D). Geometry by hand
first, then runs: the C++ ones need the engine (build.ps1) and skip without it."""

import hashlib
import math
import pathlib
import random
import shutil
import sys
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "python"))
sys.path.insert(0, str(ROOT / "examples"))
sys.path.insert(0, str(ROOT / "tests"))

from aeroweave import (HIT_OBSTACLE, OBS_POSITION, CEngine, EngineError, Obs, ToyEngine,
                       load_scenario, run)
from orca import (Orca, known_obstacles, linear_program3, obstacle_lines,
                  obstacle_polygon, solve_checked)
from orca_robust import OrcaRobust
from pinned import check_pinned_hash
from slow_tests import slow

SCENARIOS = ROOT / "scenarios"
# frames.jsonl of swarm-crossing, seed 1, flown by orca.py as it was before it knew
# about obstacles (commit 65d758e).
C_HASH = "0cafae598888229cec058ff10b5feef1cd9f540d5f205ca4aec2505fc95455a0"
C_ROBUST_HASH = "78fe9abf3fd71cbc17d84a0ef21cc43e7df2c5a80f8e3989ce8822dc8b49a4d4"
TOY_HASH = "60e2f5acdccb8a0daeb235fa9056329e094e597bb37ea07936d85e21d75806d9"
BOX = {"type": "rect", "x": 10, "y": 0, "w": 4, "h": 10}
# An L: one corner, (46, 30), turns inwards.
BENT = [[40, 24], [52, 24], [52, 50], [46, 50], [46, 30], [40, 30]]


def c_engine():
    try:
        return CEngine()
    except (EngineError, OSError) as e:
        raise unittest.SkipTest(f"no C++ engine: {e}")


def model_1(path):
    """The scenario pinned to engine model 1, once scenarios have that key."""
    sc = load_scenario(path)
    try:
        return load_scenario(dict(sc, model=1))
    except EngineError:
        return sc


def lines_at(shapes, position, velocity=(0.0, 0.0), radius=0.8, max_speed=4.0):
    return obstacle_lines(known_obstacles({"obstacles": shapes}), position, velocity,
                          radius, 2.0, max_speed)


def allows(lines, v):
    return all(dx * (py - v[1]) - dy * (px - v[0]) <= 1e-9 for px, py, dx, dy in lines)


class TestShapes(unittest.TestCase):
    def test_rect_is_counter_clockwise_and_convex(self):
        (box,) = known_obstacles({"obstacles": [BOX]})
        self.assertEqual([(v.x, v.y) for v in box],
                         [(10, 0), (14, 0), (14, 10), (10, 10)])
        self.assertTrue(all(v.convex for v in box))

    def test_polygon_order_is_fixed_up(self):
        for points in (BENT, BENT[::-1], BENT + BENT[:1]):
            polygon = obstacle_polygon(points)
            self.assertEqual(len(polygon), 6)
            area = sum(a.x * b.y - a.y * b.x
                       for a, b in zip(polygon, polygon[1:] + polygon[:1]))
            self.assertGreater(area, 0)
            self.assertEqual([(v.x, v.y) for v in polygon if not v.convex], [(46, 30)])

    def test_convex_and_non_convex_polygons_give_lines(self):
        triangle = {"type": "polygon", "points": [[10, 0], [14, 5], [10, 10]]}
        self.assertTrue(lines_at([triangle], (7, 5)))
        bent = {"type": "polygon", "points": BENT}
        for position in ((37, 27), (43, 35), (49, 21)):      # one in the notch
            lines = lines_at([bent], position)
            self.assertTrue(lines, position)
            self.assertTrue(allows(lines, (0.0, 0.0)), position)
        # In the notch, both arms of the L are ruled out.
        notch = lines_at([bent], (44, 32))
        self.assertFalse(allows(notch, (4.0, 0.0)))
        self.assertFalse(allows(notch, (0.0, -4.0)))
        self.assertTrue(allows(notch, (-4.0, 0.0)))


class TestLines(unittest.TestCase):
    def test_wall_ahead_limits_the_approach(self):
        # 3 m from the face with radius 0.8: at most 2.2 m in 2 s towards it.
        lines = lines_at([BOX], (7, 5), velocity=(1.0, 0.0))
        velocity, infeasible = solve_checked(lines, 4.0, (4.0, 0.0), len(lines))
        self.assertFalse(infeasible)
        self.assertAlmostEqual(velocity[0], 1.1)
        self.assertAlmostEqual(velocity[1], 0.0)

    def test_out_of_reach_or_behind_gives_nothing(self):
        self.assertEqual(lines_at([BOX], (-5, 5)), [])
        self.assertEqual(lines_at([], (7, 5)), [])

    def test_never_towards_an_obstacle_within_the_horizon(self):
        """Any velocity the lines allow keeps the disk clear for the whole horizon."""
        rng = random.Random(7)
        shapes = [BOX, {"type": "polygon", "points": BENT}]
        checked = 0
        while checked < 300:
            position = (rng.uniform(0, 60), rng.uniform(-8, 55))
            if _gap(shapes, position) <= 0.85:
                continue
            velocity = (rng.uniform(-4, 4), rng.uniform(-4, 4))
            lines = lines_at(shapes, position, velocity)
            if not lines:
                continue
            wanted = (rng.uniform(-4, 4), rng.uniform(-4, 4))
            chosen, infeasible = solve_checked(lines, 4.0, wanted, len(lines))
            self.assertFalse(infeasible, position)
            for k in range(41):
                t = 2.0 * k / 40
                later = (position[0] + chosen[0] * t, position[1] + chosen[1] * t)
                self.assertGreater(_gap(shapes, later), 0.8 - 1e-6,
                                   (position, velocity, wanted, chosen, t))
            checked += 1

    def test_obstacle_lines_are_never_relaxed(self):
        wall = (1.0, 0.0, 0.0, 1.0)             # vx <= 1
        # Two neighbours that ask for vx >= 2 and vx >= 3.
        others = [(2.0, 0.0, 0.0, -1.0), (3.0, 0.0, 0.0, -1.0)]
        velocity, infeasible = solve_checked([wall, *others], 4.0, (0.0, 0.0), 1)
        self.assertTrue(infeasible)
        self.assertAlmostEqual(velocity[0], 1.0)
        # Without the protection it would be relaxed like the others.
        relaxed = linear_program3([wall, *others], 1, 4.0, velocity)
        self.assertGreater(relaxed[0], 1.5)


def _gap(shapes, p):
    """Distance from p to the nearest shape, 0 inside one."""
    best = math.inf
    for polygon in known_obstacles({"obstacles": shapes}):
        inside = False
        for a, b in zip(polygon, polygon[1:] + polygon[:1]):
            ex, ey = b.x - a.x, b.y - a.y
            s = min(max(((p[0] - a.x) * ex + (p[1] - a.y) * ey) / (ex * ex + ey * ey),
                        0.0), 1.0)
            best = min(best, math.hypot(p[0] - a.x - s * ex, p[1] - a.y - s * ey))
            if (a.y > p[1]) != (b.y > p[1]) and p[0] < a.x + (p[1] - a.y) * ex / ey:
                inside = not inside
        if inside:
            return 0.0
    return best


class TestController(unittest.TestCase):
    def start(self, controller, shapes=(BOX,)):
        controller.reset(0, {"scenario": {"obstacles": list(shapes)}, "control_dt": 0.02,
                             "drone_type": {"radius": 0.3, "max_speed": 4},
                             "waypoints": []})
        return controller

    def obs(self, x, flags=OBS_POSITION):
        return Obs(0, flags, x, 5.0, 0.0, 0.0, 0.0, 1.0)

    def test_moves_away_from_a_near_wall(self):
        # 0.5 m from the face, closer than the radius with its margin: with no
        # wish to move it holds, and with a wish to go in it may not.
        for controller in (Orca(), OrcaRobust()):
            drone = self.start(controller)
            drone.waypoints = [(12.0, 5.0, 0.1)]
            command = drone.step(self.obs(9.5))
            self.assertLessEqual(command.a, 1e-9)
        # A neighbour-free drone that wants to go along the wall and out does so.
        drone = self.start(Orca())
        drone.waypoints = [(7.0, 8.0, 0.1)]
        command = drone.step(self.obs(9.5))
        self.assertLess(command.a, -1.0)

    def test_switched_off(self):
        for controller in (Orca(obstacles=False), OrcaRobust(obstacles=False)):
            drone = self.start(controller)
            drone.waypoints = [(12.0, 5.0, 0.1)]
            self.assertGreater(drone.step(self.obs(9.5)).a, 1.0)

    def test_robust_avoids_from_its_estimate_during_a_dropout(self):
        drone = self.start(OrcaRobust())
        drone.waypoints = [(12.0, 5.0, 0.1)]
        drone.step(self.obs(7.0))
        # The reading is stale and far off; the estimate is still 3 m from the wall.
        command = drone.step(self.obs(-50.0, flags=0))
        self.assertAlmostEqual(command.a, 1.1)


class Runs(unittest.TestCase):
    def setUp(self):
        self.temp = pathlib.Path(tempfile.mkdtemp(prefix="aw-orca-"))
        self.addCleanup(shutil.rmtree, self.temp, True)

    def frames_hash(self, controller, engine):
        result = run(model_1(SCENARIOS / "swarm-crossing.json"), controller, 1,
                     engine=engine, runs_dir=self.temp)
        return hashlib.sha256((result.path / "frames.jsonl").read_bytes()).hexdigest()


class TestUnchangedWithoutObstacles(Runs):
    def check(self, name, expected, controller, engine):
        check_pinned_hash(self, f"py/swarm-crossing/seed1/model1/{name}", expected,
                          self.frames_hash(controller, engine))

    def test_toy_engine(self):
        self.check("toy-orca", TOY_HASH, Orca, ToyEngine())

    def test_c_engine(self):
        self.check("orca", C_HASH, Orca, c_engine())

    def test_c_engine_robust(self):
        self.check("orca-robust", C_ROBUST_HASH, OrcaRobust, c_engine())


class TestFewerCrashes(Runs):
    def fly(self, path, controller):
        """(drones crashed into an obstacle, runs passed) over seeds 1-5."""
        crashed = passed = 0
        for seed in range(1, 6):
            result = run(model_1(path), controller, seed, engine=c_engine(), record=False)
            crashed += sum(d.hit == "obstacle" for d in result.drones.values())
            passed += result.verdict == "pass"
        return crashed, passed

    @slow
    def test_corridor(self):
        path = SCENARIOS / "benchmark" / "b06-corridor.json"
        for cls in (Orca, OrcaRobust):
            with self.subTest(cls.__name__):
                avoiding, _ = self.fly(path, cls)
                blind, _ = self.fly(path, lambda: cls(obstacles=False))
                self.assertLess(avoiding, blind)

    def test_slalom(self):
        # Its waypoints already lead round every obstacle, so flying blind does not
        # crash either: there is nothing to reduce, only nothing to break.
        path = SCENARIOS / "obstacle-slalom.json"
        for cls in (Orca, OrcaRobust):
            with self.subTest(cls.__name__):
                self.assertEqual(self.fly(path, cls), (0, 5))
                self.assertEqual(self.fly(path, lambda: cls(obstacles=False)), (0, 5))

    def test_blocked_leg_of_the_slalom_with_exact_sensors(self):
        # Without its first waypoint the straight line to the next one crosses an
        # obstacle: blind it crashes, avoiding it stops in front. Only with exact
        # sensors: with position noise the hovering drone creeps in and crashes,
        # because RVO2's obstacle lines never push away from a wall.
        sc = load_scenario(SCENARIOS / "obstacle-slalom.json")
        sc["mission"]["waypoints"] = sc["mission"]["waypoints"][1:2]
        for cls in (Orca, OrcaRobust):
            with self.subTest(cls.__name__):
                for controller, hit in ((cls, None),
                                        (lambda: cls(obstacles=False), "obstacle")):
                    result = run(model_1(sc), controller, 1, engine=c_engine(),
                                 record=False, cheat=True)
                    self.assertEqual(result.drones[0].hit, hit)


if __name__ == "__main__":
    unittest.main()
