"""OrcaPlanned (examples/orca_planned.py): paths round obstacles, the wall push, and
no change without obstacles. The runs need the engine (build.ps1) and skip without it.

The fixtures are swarm-crossing with one big obstacle in the middle and no wind. They
are not copies of the failure search finds: in all ten of those the steady wind
(3.6 to 8 m/s, against a top speed of 4) is what fails the run, also with the box taken
away, and no controller can fix that. Here the obstacle is what makes OrcaRobust fail.
"""

import hashlib
import math
import pathlib
import shutil
import sys
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "python"))
sys.path.insert(0, str(ROOT / "examples"))
sys.path.insert(0, str(ROOT / "tests"))

from aeroweave import CEngine, EngineError, ToyEngine, run
from orca import known_obstacles
from orca_planned import (OrcaPlanned, Planner, _segment_distance_sq, nearest_obstacle,
                          path_length)
from orca_robust import OrcaRobust
from slow_tests import slow

FIXTURES = ROOT / "tests" / "fixtures" / "orca_planned"
CLEARANCE = 1.5
# Opens to the west (the x = 20 side).
C_SHAPE = [[20, 10], [30, 10], [30, 30], [20, 30], [20, 27], [27, 27], [27, 13], [20, 13]]


def planner(shapes, clearance=CLEARANCE, world=(60, 40)):
    return Planner(known_obstacles({"obstacles": shapes}), clearance, world)


def keeps_clear(obstacles, route, clearance):
    """Every segment of the route stays `clearance` (less 3%) from every obstacle edge."""
    for p, q in zip(route, route[1:]):
        for polygon in obstacles:
            for i, a in enumerate(polygon):
                b = polygon[(i + 1) % len(polygon)]
                near = min(_segment_distance_sq(p[0], p[1], a.x, a.y, b.x, b.y),
                           _segment_distance_sq(q[0], q[1], a.x, a.y, b.x, b.y),
                           _segment_distance_sq(a.x, a.y, *p, *q),
                           _segment_distance_sq(b.x, b.y, *p, *q))
                if near < (clearance * 0.97) ** 2:
                    return False
    return True


class TestPlanner(unittest.TestCase):
    def test_no_obstacles_is_a_straight_line(self):
        self.assertEqual(Planner([], CLEARANCE).path((1, 2), (30, 5)), [(1, 2), (30, 5)])

    def test_around_a_box(self):
        plan = planner([{"type": "rect", "x": 18, "y": 15, "w": 4, "h": 10}])
        route = plan.path((5, 20), (40, 20))
        self.assertEqual((route[0], route[-1]), ((5, 20), (40, 20)))
        self.assertEqual(len(route), 4)                       # start, two corners, goal
        self.assertTrue(keeps_clear(plan.obstacles, route, CLEARANCE))
        self.assertLess(path_length(route), 35 + 8)           # no long detour
        # The box is symmetric, so either way round is right; it must be one.
        self.assertTrue(all(v[1] > 25 or v[1] < 15 for v in route[1:-1]))

    def test_visible_when_clear(self):
        plan = planner([{"type": "rect", "x": 18, "y": 15, "w": 4, "h": 10}])
        self.assertTrue(plan.visible((5, 5), (40, 5)))
        self.assertFalse(plan.visible((5, 20), (40, 20)))
        self.assertFalse(plan.visible((5, 20), (40, 24)))

    def test_around_a_concave_polygon(self):
        plan = planner([{"type": "polygon", "points": C_SHAPE}])
        # From inside the pocket: out of the west opening, round the top or bottom.
        route = plan.path((24, 20), (40, 20))
        self.assertIsNotNone(route)
        self.assertTrue(keeps_clear(plan.obstacles, route, CLEARANCE))
        self.assertTrue(any(v[0] < 20 for v in route))
        self.assertTrue(any(v[1] > 30 for v in route) or any(v[1] < 10 for v in route))
        # From behind the shape: round it.
        route = plan.path((10, 20), (45, 20))
        self.assertTrue(keeps_clear(plan.obstacles, route, CLEARANCE))
        self.assertGreater(len(route), 2)
        # Every vertex keeps the clearance from the whole shape (also the pocket's).
        for x, y in plan.nodes:
            self.assertGreaterEqual(min(math.sqrt(_segment_distance_sq(x, y, a.x, a.y, b.x, b.y))
                                        for a, b in plan.edges), CLEARANCE * 0.98)

    def test_no_way(self):
        plan = planner([{"type": "rect", "x": 20, "y": -5, "w": 2, "h": 50}])   # right across
        self.assertIsNone(plan.path((5, 20), (40, 20)))

    def test_start_inside_the_margin_can_leave(self):
        plan = planner([{"type": "rect", "x": 18, "y": 15, "w": 4, "h": 10}])
        self.assertEqual(plan.path((17.2, 20), (5, 20)), [(17.2, 20), (5, 20)])

    def test_segment_as_obstacle(self):
        plan = planner([{"type": "polygon", "points": [[20, 10], [20, 30]]}])
        route = plan.path((5, 20), (40, 20))
        self.assertGreater(len(route), 2)
        self.assertTrue(keeps_clear(plan.obstacles, route, CLEARANCE))

    def test_nearest_obstacle(self):
        obstacles = known_obstacles({"obstacles": [{"type": "rect", "x": 10, "y": 10,
                                                    "w": 4, "h": 4}]})
        dist, (ux, uy) = nearest_obstacle(obstacles, (8, 12))
        self.assertAlmostEqual(dist, 2.0)
        self.assertAlmostEqual(ux, -1.0)
        self.assertAlmostEqual(uy, 0.0)
        dist, (ux, uy) = nearest_obstacle(obstacles, (12, 12))      # inside
        self.assertEqual(dist, 0.0)
        self.assertAlmostEqual(math.hypot(ux, uy), 1.0)
        self.assertEqual(nearest_obstacle([], (0, 0)), (math.inf, (0.0, 0.0)))


class At:
    def __init__(self, x, y):
        self.x, self.y = x, y


class TestPreferredVelocity(unittest.TestCase):
    INFO = {"waypoints": [(40.0, 20.0, 1.5)], "control_dt": 0.02,
            "drone_type": {"max_speed": 4.0, "radius": 0.3},
            "scenario": {"world": {"width": 60, "height": 40},
                         "obstacles": [{"type": "rect", "x": 18, "y": 15, "w": 4, "h": 10}]}}

    def controller(self, **kwargs):
        c = OrcaPlanned(**kwargs)
        c.reset(0, self.INFO)
        return c

    def test_points_at_a_vertex_not_the_goal(self):
        vx, vy = self.controller().preferred(At(5, 20))
        self.assertGreater(vx, 0.0)
        self.assertNotAlmostEqual(vy, 0.0, places=2)
        self.assertAlmostEqual(math.hypot(vx, vy), 4.0)

    def test_wall_push(self):
        c = self.controller(planning=False)
        # 1.0 m west of the box, wanting to go east into it: pushed back by 2 * (1.3 - 1.0).
        vx, _ = c.preferred(At(17.0, 20))
        self.assertAlmostEqual(vx, 4.0 - 0.6)
        far, _ = c.preferred(At(5.0, 20))
        self.assertEqual(far, 4.0)                            # no push far away
        # Switched off: the plain straight-line velocity.
        self.assertEqual(self.controller(planning=False, pushing=False)
                         .preferred(At(17.0, 20)), (4.0, 0.0))


class Runs(unittest.TestCase):
    def setUp(self):
        self.temp = pathlib.Path(tempfile.mkdtemp(prefix="aw-planned-"))
        self.addCleanup(shutil.rmtree, self.temp, True)

    def engine(self):
        try:
            return CEngine()
        except (EngineError, OSError) as e:
            raise unittest.SkipTest(f"no C++ engine: {e}")


class TestNoObstacles(Runs):
    def frames_hash(self, controller, engine):
        result = run(ROOT / "scenarios" / "swarm-crossing.json", controller, 1,
                     engine=engine, runs_dir=self.temp)
        return hashlib.sha256((result.path / "frames.jsonl").read_bytes()).hexdigest()

    def test_same_frames_c_engine(self):
        engine = self.engine()
        self.assertEqual(self.frames_hash(OrcaPlanned, engine),
                         self.frames_hash(OrcaRobust, engine))

    def test_same_frames_toy_engine(self):
        self.assertEqual(self.frames_hash(OrcaPlanned, ToyEngine()),
                         self.frames_hash(OrcaRobust, ToyEngine()))


class TestFixtures(Runs):
    SEEDS = (1000, 1001, 1002)

    def passed(self, path, controller):
        engine = self.engine()
        return sum(run(path, controller, seed, engine=engine, record=False).verdict == "pass"
                   for seed in self.SEEDS)

    def check(self, name):
        path = FIXTURES / f"{name}.json"
        planned, robust = self.passed(path, OrcaPlanned), self.passed(path, OrcaRobust)
        self.assertGreater(planned, robust, f"{name}: planned {planned}, robust {robust}")

    @slow
    def test_box(self):
        self.check("box-6x6")

    @slow
    def test_wall(self):
        self.check("wall-1x12")

    @slow
    def test_concave(self):
        self.check("u-trap")


if __name__ == "__main__":
    unittest.main()
