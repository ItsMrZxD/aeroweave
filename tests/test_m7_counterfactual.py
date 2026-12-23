"""M7: counterfactual replay. Checkpoints, the tests and verdicts, experiment
aggregation (no DLL), then replays on the real engine (build it first:
build.ps1)."""

import functools
import inspect
import json
import math
import pathlib
import random
import statistics
import sys
import tempfile
import time
import unittest
from unittest import mock

ROOT = pathlib.Path(__file__).resolve().parents[1]
for folder in ("python", "examples", "tests"):
    sys.path.insert(0, str(ROOT / folder))

from aeroweave import (CMD_NONE, OVERRIDE_CODES, CEngine, Command, DroneController, EngineError,
                       FleetController, Neighbour, Obs, ToyEngine, experiment,
                       load_scenario, run)
from aeroweave.counterfactual import (ALL_PERFECT, HEADING_JITTER, HORIZONS, JITTER,
                                      REPLICAS, TEST_NAMES, Counterfactuals, Jitter,
                                      mcnemar_exact, newcombe_paired, paired_effect,
                                      proven_causes, qualifies, scenario_has, tests_for,
                                      verdict)
from consensus import AgreementTime, HeadingConsensus, consensus_scenario
from area_coverage import LloydCoverage
from fake_engine import FakeEngine
from fleet_ground import Flights, GroundAssigner
from flocking import Flocking
from formation import LEADER_SCENARIO, JustHKrishnaprasad, LeaderFollower
from go_to_waypoint import GoToWaypoint
from orca import Orca
from orca_robust import OrcaRobust
from rrt import Rrt
from slow_tests import slow
from stress_test import RadioOrca
from wall_follow import WallFollow

SCENARIOS = ROOT / "scenarios"
EAST = Command.velocity(1, 0)
EXACT = {"position_noise": 0, "velocity_noise": 0, "heading_noise": 0}


def named(name, patch=None):
    return experiment.merge_patch(load_scenario(SCENARIOS / f"{name}.json"), patch or {})


def world(drones, sensors=None, kind=None, **changes):
    """Drones at these places, exact sensors unless said otherwise, 50 Hz."""
    quad = {"max_speed": 5, "max_accel": 20, "sensors": {**EXACT, **(sensors or {})}}
    scenario = {
        "format": 1, "name": "m7", "world": {"width": 60, "height": 40},
        "time_limit": 12,
        "drone_types": {"quad": {**quad, **(kind or {})}},
        "drones": [{"id": i, "type": "quad", "x": x, "y": y}
                   for i, (x, y) in enumerate(drones)],
    }
    scenario.update(changes)
    return scenario


HEAD_ON = ((10, 20), (40, 20))


class East(DroneController):
    def step(self, obs):
        return EAST


class Closing(DroneController):
    """Drone 0 flies east at 3 m/s, the others west."""

    def step(self, obs):
        return Command.velocity(3 if obs.drone_id == 0 else -3, 0)


class Dodger(DroneController):
    """Closing, but it moves aside while it sees anyone near."""

    def step(self, obs):
        way = 1 if obs.drone_id == 0 else -1
        if any(math.hypot(n.dx, n.dy) < 8 for n in obs.neighbours):
            return Command.velocity(way * 2, way * -3)
        return Command.velocity(way * 3, 0)


class TalkingDodger(DroneController):
    """Like Dodger, but it learns of the other drone from its radio reports."""

    def reset(self, drone_id, info):
        self.way = 1 if drone_id == 0 else -1
        self.heard = None

    def step(self, obs):
        for message in obs.messages:
            self.heard = message.data
        report = [(-1, [obs.x, obs.y])]
        if self.heard and math.dist(self.heard, (obs.x, obs.y)) < 8:
            return Command.velocity(self.way * 2, self.way * -3, report)
        return Command.velocity(self.way * 3, 0, report)


class RangeStop(DroneController):
    """Flies east; stops when the beam ahead sees something near."""

    def step(self, obs):
        ahead = obs.ranges[0] if obs.ranges else None
        if ahead is not None and ahead < 4:
            return Command.velocity(0, 0)
        return Command.velocity(3, 0)


class Pilot(FleetController):
    """A ground station: east until x = 20, then stop."""

    def step(self, fleet_obs):
        return {i: Command.velocity(3 if o.x < 20 else 0, 0)
                for i, o in fleet_obs.items()}


class Crash(DroneController):
    """Raises once its own count of steps is up."""

    def reset(self, drone_id, info):
        self.count = 0

    def step(self, obs):
        self.count += 1
        if self.count > 260:
            raise RuntimeError("boom")
        return EAST


class Wobbly(DroneController):
    """GoToWaypoint with a random wobble from the global generator."""

    def reset(self, drone_id, info):
        self.base = GoToWaypoint()
        self.base.reset(drone_id, info)

    def step(self, obs):
        c = self.base.step(obs)
        return Command.velocity(c.a + random.uniform(-1, 1), c.b + random.uniform(-1, 1))


class Uncopyable(East):
    def reset(self, drone_id, info):
        self.lines = (line for line in ())          # generators cannot be copied


class TurnsUncopyable(DroneController):
    """Can be copied for a while."""

    def reset(self, drone_id, info):
        self.count = 0

    def step(self, obs):
        self.count += 1
        if self.count == 120:
            self.lines = (line for line in ())
        return Command.velocity(3 if obs.drone_id == 0 else -3, 0)


class Counting(DroneController):
    """Remembers the count of every copy that ever stepped."""

    seen = []

    def reset(self, drone_id, info):
        self.drone = drone_id
        self.history = []

    def step(self, obs):
        self.history.append(len(self.history))
        # A copy that carried on from the wrong state would show a gap.
        assert self.history == list(range(len(self.history)))
        return Command.velocity(3 if self.drone == 0 else -3, 0)


class InjectAt:
    def __init__(self, at, fault, drone):
        self.what = (at, fault, drone)
        self.done = False

    def before_step(self, t, view):
        at, fault, drone = self.what
        if not self.done and t >= at - 1e-9:
            self.done = True
            view.inject(fault, drone)


class KeepsView:
    """Injects through a view it kept from the first step."""

    def __init__(self, at):
        self.at = at
        self.view = None
        self.done = False

    def before_step(self, t, view):
        self.view = self.view or view

    def after_step(self, t, truth, events):
        if not self.done and t >= self.at:
            self.done = True
            self.view.inject("motor_weak", 0, strength=0.5)


def tests_of(failure):
    return {t["name"]: t for t in failure["counterfactual"]["tests"]}


class Flinch(DroneController):
    """Closing, but it moves aside for good once its own sideways velocity is not
    exactly what it should be. Exact sensors never say so: only jitter does."""

    def reset(self, drone_id, info):
        self.way = 1 if drone_id == 0 else -1
        self.aside = False

    def step(self, obs):
        self.aside = self.aside or abs(obs.vy) > 1e-4
        return Command.velocity(self.way * (2 if self.aside else 3),
                                self.way * -3 if self.aside else 0)


def effects(failure):
    return {name: t["effect"] for name, t in tests_of(failure).items()}


class Base(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.temp = pathlib.Path(temp.name)

    def fly(self, scenario, controller, seed=0, **kw):
        kw.setdefault("record", False)
        kw.setdefault("counterfactual", True)
        kw.setdefault("cf_replicas", 8)          # fewer than the default, for speed
        return run(scenario, controller, seed, **kw)

    def analysed(self, result):
        """The counterfactuals of a run: all there, all reproduced."""
        self.assertEqual(result.warnings, ())
        found = [f for f in result.failures[:5]]
        self.assertTrue(found, "the run was meant to fail")
        for f in found:
            self.assertTrue(f["counterfactual"]["baseline_reproduced"], f["summary"])
        return found


# --- no DLL ---------------------------------------------------------------------

class TestRules(unittest.TestCase):
    def test_verdict(self):
        self.assertEqual(verdict([], 1.0), "algorithm")
        self.assertEqual(verdict([], 0.5), "algorithm")
        self.assertEqual(verdict([], 0.375), "fragile")
        self.assertEqual(verdict([ALL_PERFECT], 1.0), "combination")
        self.assertEqual(verdict(["perfect_gps", ALL_PERFECT], 0.5),
                         "caused_by: perfect_gps")
        self.assertEqual(verdict(["perfect_gps", "no_wind"], 1.0),
                         "caused_by: perfect_gps, no_wind")

    def test_jitter(self):
        near = tuple(Neighbour(i, 1.0, 2.0, 3.0, 4.0, 0.5) for i in range(1, 4))
        obs = [Obs(0, 0xF, 10, 20, 1, 2, 0.5, 1, near), Obs(1, 0xF, 0, 0, 0, 0, 0, 1),
               Obs(2, 0, 0, 0, 0, 0, 0, 0)]
        one = Jitter(7, 0, 0)(5, obs)
        self.assertEqual(one, Jitter(7, 0, 0)(5, obs))
        for other in (Jitter(8, 0, 0)(5, obs), Jitter(7, 1, 0)(5, obs),
                      Jitter(7, 0, 1)(5, obs), Jitter(7, 0, 0)(6, obs)):
            self.assertNotEqual(one[0].x, other[0].x)
        self.assertEqual(one[2], obs[2])             # out of play: left alone
        self.assertEqual(one[0].neighbours[0].heading, 0.5)
        # Seeing fewer drones does not move anyone else's jitter.
        blind = [Obs(0, 0xF, 10, 20, 1, 2, 0.5, 1, near[2:]), obs[1]]
        two = Jitter(7, 0, 0)(5, blind)
        self.assertEqual(two[0].neighbours[0], one[0].neighbours[2])
        self.assertEqual(two[1], one[1])
        self.assertEqual((two[0].x, two[0].heading), (one[0].x, one[0].heading))
        # Model 3: how far above or below a neighbour is, and how fast that changes.
        high = [Obs(0, 0xF, 10, 20, 1, 2, 0.5, 1,
                    (Neighbour(1, 1.0, 2.0, 3.0, 4.0, 0.5, 3.0, -0.5),), z=7.0)]
        three = Jitter(7, 0, 0)(5, high)[0]
        self.assertEqual(three.neighbours[0][6:], (3.0, -0.5))
        self.assertEqual(three.z, 7.0)
        # The size of it.
        added = {"x": [], "vy": [], "heading": [], "dx": [], "dvy": []}
        for step in range(4000):
            o = Jitter(1, 0, 0)(step, obs[:1])[0]
            added["x"].append(o.x - 10)
            added["vy"].append(o.vy - 2)
            added["heading"].append(o.heading - 0.5)
            added["dx"].append(o.neighbours[1].dx - 1)
            added["dvy"].append(o.neighbours[1].dvy - 4)
        for name, values in added.items():
            sigma = HEADING_JITTER if name == "heading" else JITTER
            self.assertLess(abs(statistics.fmean(values)), 0.1 * sigma, name)
            self.assertAlmostEqual(statistics.pstdev(values) / sigma, 1.0, delta=0.05,
                                   msg=name)

    def test_scenario_has(self):
        self.assertEqual(scenario_has(world(HEAD_ON)), set())
        full = world(HEAD_ON, {"neighbour_range": 5, "range": {}},
                     {"radio": {"range": 3}}, ground={"x": 0, "y": 0, "range": 9},
                     faults=[{"at": 1, "drone": 0, "fault": "gps_noise"}],
                     wind={"steady": [0, 1]})
        self.assertEqual(scenario_has(full), {"neighbour_sensor", "range_finder", "radio",
                                              "ground_link", "faults", "wind"})
        still = world(HEAD_ON, wind={"steady": [0, 0]}, faults=[])
        self.assertEqual(scenario_has(still), set())
        self.assertEqual(scenario_has(world(HEAD_ON, wind={"gust_strength": 1})), {"wind"})

    def test_tests_for(self):
        few = dict(tests_for(set(), (3,)))
        self.assertEqual(list(few), ["perfect_gps", "perfect_velocity_heading",
                                     ALL_PERFECT])
        self.assertEqual(few["perfect_velocity_heading"],
                         (("perfect_velocity", 3), ("perfect_heading", 3)))
        has = {"neighbour_sensor", "range_finder", "radio", "ground_link", "faults",
               "wind", "downwash"}
        both = dict(tests_for(has, (7, 2)))
        self.assertEqual(tuple(both), TEST_NAMES)
        self.assertEqual(both["perfect_neighbours"],
                         (("perfect_neighbours", 2), ("perfect_neighbours", 7)))
        self.assertEqual(both["perfect_radio"], (("perfect_radio", -1),))
        self.assertEqual(both["no_faults"], (("no_faults", -1),))
        self.assertEqual(both["no_wind"], (("no_wind", 2), ("no_wind", 7)))
        self.assertEqual(set(both[ALL_PERFECT]),
                         {pair for name, pairs in both.items() if name != ALL_PERFECT
                          for pair in pairs})
        for _name, pairs in tests_for(has, (-1,)):       # a fleet controller
            self.assertEqual({drone for _kind, drone in pairs}, {-1})
        self.assertEqual({o for _n, pairs in tests_for(has, (0,)) for o, _d in pairs},
                         set(OVERRIDE_CODES) - {"perfect_altitude"})   # 3D only

    def test_proven_causes(self):
        def found(proven, p_base=1.0, reproduced=True):
            return {"counterfactual": {"baseline_reproduced": reproduced,
                                       "proven": proven,
                                       "verdict": verdict(proven, p_base)}}

        unsure = found([])
        unsure["counterfactual"]["verdict"] = "inconclusive"
        failures = [found(["perfect_gps", "no_wind", ALL_PERFECT]), found([]),
                    found([ALL_PERFECT]), found(["perfect_gps"]), found([], 0.0),
                    found([], reproduced=False), {}, unsure]
        self.assertEqual(proven_causes(failures), {
            "perfect_gps": 2, "no_wind": 1, "algorithm": 1, "combination": 1,
            "fragile": 1, "inconclusive": 1})

    def test_inconclusive(self):
        self.assertEqual(verdict([], 1.0, (-0.1, 0.1)), "inconclusive")
        self.assertEqual(verdict([], 1.0, (0.0, 0.3)), "inconclusive")
        self.assertEqual(verdict([], 1.0, (0.1, 0.4)), "algorithm")
        self.assertEqual(verdict([], 1.0, (-0.4, -0.1)), "algorithm")
        self.assertEqual(verdict([], 0.375, (-0.1, 0.1)), "fragile")
        self.assertEqual(verdict([ALL_PERFECT], 1.0, (0.6, 1.0)), "combination")
        self.assertEqual(verdict(["no_wind"], 1.0, (-0.1, 0.1)), "caused_by: no_wind")


class TestStatistics(unittest.TestCase):
    def assert_interval(self, counts, low, high):
        found = newcombe_paired(*counts)
        self.assertAlmostEqual(found[0], low, places=4, msg=counts)
        self.assertAlmostEqual(found[1], high, places=4, msg=counts)

    def test_newcombe(self):
        # Wilson for 30 of 30: [30 / (30 + 1.96^2), 1] = [0.886484, 1], so each
        # share can be off by d = 0.113516 on one side and 0 on the other.
        d = 1 - 30 / (30 + 1.96 ** 2)
        # Every pair differs: phi is 0 (a margin is empty).
        self.assert_interval((0, 30, 0, 0), 1 - math.sqrt(2) * d, 1.0)
        self.assert_interval((0, 0, 30, 0), -1.0, -1 + math.sqrt(2) * d)
        # No pair differs.
        self.assert_interval((30, 0, 0, 0), -d, d)
        self.assert_interval((0, 0, 0, 30), -d, d)
        # By hand: 20 pairs, 5 both, 10 only base, 0 only test, 5 neither.
        # p1 = 0.75, Wilson [0.531299, 0.888138]; p2 = 0.25 [0.111862, 0.468701].
        # ad - bc = 25, minus n/2 = 15; phi = 15 / sqrt(15*5*5*15) = 0.2.
        # reach = sqrt(2 * 0.218701^2 * 0.8) below, ditto with 0.138138 above.
        self.assert_interval((5, 10, 0, 5), 0.5 - 0.218701 * math.sqrt(1.6),
                             0.5 + 0.138138 * math.sqrt(1.6))
        # The example of Newcombe's paper.
        self.assert_interval((36, 12, 2, 0), 0.0569, 0.3404)
        self.assert_interval((36, 2, 12, 0), -0.3404, -0.0569)  # the other way round
        self.assertEqual(newcombe_paired(0, 0, 0, 0), (None, None))

    def test_mcnemar(self):
        for counts, p in (((0, 0), 1.0), ((3, 3), 1.0), ((5, 0), 2 / 32),
                          ((0, 5), 2 / 32), ((8, 1), 2 * 10 / 512),
                          ((30, 0), 2.0 ** -29)):
            self.assertAlmostEqual(mcnemar_exact(*counts), p, msg=counts)

    def test_paired_effect(self):
        base = [True] * 15 + [False] * 5
        test = [True] * 5 + [False] * 15
        found = paired_effect(base, test)
        self.assertEqual(found["effect"], 0.5)
        self.assertEqual((found["ci_low"], found["ci_high"]),
                         newcombe_paired(5, 10, 0, 5))
        self.assertEqual(found["p_exact"], 2.0 ** -9)
        self.assertTrue(qualifies(found))

    def test_what_qualifies(self):
        def effect(base, test, n):
            return paired_effect([True] * base + [False] * (n - base),
                                 [True] * test + [False] * (n - test))

        self.assertTrue(qualifies(effect(30, 0, 30)))
        # A large effect that one replica cannot show.
        one = effect(1, 0, 1)
        self.assertEqual(one["effect"], 1.0)
        self.assertLess(one["ci_low"], 0)
        self.assertFalse(qualifies(one))
        # A clear effect that is too small.
        small = effect(30, 18, 30)
        self.assertGreater(small["ci_low"], 0)
        self.assertFalse(qualifies(small))

    def test_default_replicas(self):
        self.assertEqual(REPLICAS, 30)
        self.assertEqual(HORIZONS, (1.0, 3.0, 6.0))
        self.assertEqual(
            inspect.signature(Counterfactuals).parameters["replicas"].default, 30)
        self.assertEqual(inspect.signature(run).parameters["cf_replicas"].default, 30)


class TestNotPossible(Base):
    def test_engines_without_overrides(self):
        for engine in (ToyEngine(), FakeEngine(crash={10: [(0, 1)]})):
            result = run(world(HEAD_ON), Closing, engine=engine, record=True,
                         runs_dir=self.temp, counterfactual=True)
            written = json.loads((result.path / "explanations.json").read_text())
            self.assertEqual(written["warnings"],
                             ["counterfactuals off: this engine has no overrides"])
            self.assertEqual(result.warnings, tuple(written["warnings"]))
            self.assertNotIn("proven_causes", result.metrics)
            self.assertTrue(result.failures)
            for f in result.failures:
                self.assertNotIn("counterfactual", f)

    def test_off_by_default(self):
        result = run(world(HEAD_ON), Closing, record=True, runs_dir=self.temp)
        written = json.loads((result.path / "explanations.json").read_text())
        self.assertNotIn("warnings", written)
        self.assertNotIn("proven_causes", result.metrics)
        self.assertNotIn("counterfactual", written["failures"][0])

    def test_bad_options(self):
        for options in ({"checkpoint_every": 0}, {"checkpoint_keep": 0},
                        {"checkpoint_keep": 1.5}, {"cf_lookback": -1},
                        {"cf_max_failures": -1}, {"cf_replicas": 0},
                        {"cf_replicas": 2.0}):
            with self.assertRaises(ValueError, msg=options):
                run(world(HEAD_ON), Closing, record=False, engine=FakeEngine(), **options)


# --- the real engine ------------------------------------------------------------

class TestOverride(unittest.TestCase):
    def test_names_and_codes(self):
        with CEngine().create(world(HEAD_ON)) as w:
            self.assertTrue(w.has_overrides)
            for name, code in OVERRIDE_CODES.items():
                w.override(name)
                w.override(code, 1, False)
            for bad in (("nothing",), (0,), (12,), ("no_wind", 7), ("no_wind", -2)):
                with self.assertRaises(EngineError, msg=bad):
                    w.override(*bad)
        with ToyEngine().create(world(HEAD_ON)) as w:
            self.assertFalse(w.has_overrides)
            with self.assertRaises(EngineError):
                w.override("no_wind")


class TestCheckpoints(Base):
    def test_cannot_copy(self):
        for controller, scenario in ((Uncopyable, world(HEAD_ON)),
                                     (TurnsUncopyable, world(HEAD_ON))):
            plain = self.fly(scenario, controller, counterfactual=False)
            result = self.fly(scenario, controller)
            self.assertEqual(len(result.warnings), 1)
            self.assertIn("cannot be deep-copied", result.warnings[0])
            self.assertNotIn("proven_causes", result.metrics)
            self.assertEqual(result.metrics["collisions"], plain.metrics["collisions"])
            for f in result.failures:
                self.assertNotIn("counterfactual", f)

    def test_replays_carry_on_from_copies(self):
        result = self.fly(world(HEAD_ON), Counting)
        self.analysed(result)                    # the assert in step() held

    @slow
    def test_the_run_is_not_changed(self):
        scenario = named("swarm-crossing",
                         {"drone_types": {"quad": {"sensors": {"neighbour_miss": 0.3}}}})
        a = run(scenario, Orca, 2, runs_dir=self.temp, name="a", record_obs=True,
                record_notes=True)
        b = run(scenario, Orca, 2, runs_dir=self.temp, name="b", record_obs=True,
                record_notes=True, counterfactual=True, cf_replicas=2)
        self.assertTrue(b.failures)
        for file in ("frames.jsonl", "events.jsonl"):
            self.assertEqual((a.path / file).read_bytes(), (b.path / file).read_bytes())
        blackbox = sorted(p.name for p in (a.path / "blackbox").iterdir())
        for name in blackbox:
            self.assertEqual((a.path / "blackbox" / name).read_bytes(),
                             (b.path / "blackbox" / name).read_bytes())
        written = json.loads((b.path / "explanations.json").read_text())
        self.assertIn("counterfactual", written["failures"][0])
        metrics = json.loads((b.path / "metrics.json").read_text())
        self.assertEqual(metrics["proven_causes"], b.metrics["proven_causes"])
        # The same again gives the same answers.
        again = self.fly(scenario, Orca, 2, cf_replicas=2)
        self.assertEqual([f["counterfactual"] for f in again.failures],
                         [f["counterfactual"] for f in b.failures])

    @slow
    def test_where_replays_start(self):
        # The collision is at about 5.1 s.
        scenario = world(HEAD_ON)
        starts = lambda **kw: self.analysed(self.fly(scenario, Closing, **kw))[0][
            "counterfactual"]["checkpoint_t"]
        self.assertAlmostEqual(starts(), 2.0)
        self.assertAlmostEqual(starts(cf_lookback=1.0), 4.0)
        self.assertAlmostEqual(starts(cf_lookback=1.5, checkpoint_every=0.5), 3.5)
        self.assertAlmostEqual(starts(cf_lookback=60), 0.0)      # the oldest there is
        self.assertAlmostEqual(starts(checkpoint_keep=2), 4.0)   # ditto
        self.assertAlmostEqual(starts(cf_lookback=0, checkpoint_every=0.02), 5.08,
                               delta=0.001)

    def test_old_checkpoints_are_kept_for_old_failures(self):
        # A collision at 5 s, and the run goes on far past the ring's reach.
        scenario = world(((10, 20), (40, 20), (5, 5)), time_limit=30)
        result = self.fly(scenario, Pairs, checkpoint_keep=4)
        found = self.analysed(result)
        self.assertGreater(result.metrics["sim_time"], 15)
        self.assertEqual([f["counterfactual"]["checkpoint_t"] for f in found[:2]],
                         [2.0, 2.0])

    def test_only_the_first_failures(self):
        scenario = world(((10, 10), (30, 10), (10, 30), (30, 30)))
        pairs = functools.partial(Pairs)
        result = self.fly(scenario, pairs, cf_max_failures=3)
        self.assertEqual(len(result.failures), 4)
        self.assertEqual(["counterfactual" in f for f in result.failures],
                         [True, True, True, False])
        none = self.fly(scenario, pairs, cf_max_failures=0)
        self.assertEqual(none.metrics["proven_causes"], {})

    @slow
    def test_global_random(self):
        random.seed(5)
        plain = self.fly(named("swarm-crossing"), Wobbly, counterfactual=False)
        after = random.random()
        random.seed(5)
        result = self.fly(named("swarm-crossing"), Wobbly, cf_replicas=2)
        self.assertEqual(random.random(), after)     # left as the run left it
        self.assertEqual(result.metrics["collisions"], plain.metrics["collisions"])
        # The runner warns about the global generator; replays still follow it.
        self.assertEqual(len(result.warnings), 1)
        self.assertIn("global random module", result.warnings[0])
        for f in result.failures[:5]:
            self.assertTrue(f["counterfactual"]["baseline_reproduced"], f["summary"])

    def test_budget_overruns_are_replayed_as_they_were(self):
        # The only commands that would avoid the crash come too late, every time.
        result = self.fly(world(HEAD_ON), SlowToDodge, compute_budget_ms=15,
                          budget_mode="skip", cf_replicas=1)
        self.assertGreater(result.metrics["budget_overruns"], 5)
        self.analysed(result)

    def test_state_outside_the_controller_is_found_out(self):
        Forgetful.steps = 0
        result = self.fly(world(HEAD_ON), Forgetful)
        found = result.failures[0]["counterfactual"]
        self.assertEqual((found["baseline_reproduced"], found["p_base"], found["tests"],
                          found["proven"], found["verdict"]),
                         (False, None, [], [], None))
        self.assertEqual(found["horizons"], [])
        self.assertEqual(result.metrics["proven_causes"], {})


class TestHorizons(Base):
    def test_present(self):
        # The collision is at about 5.1 s.
        for f in self.analysed(self.fly(world(HEAD_ON), Closing)):
            found = f["counterfactual"]
            horizons = found["horizons"]
            self.assertEqual([h["lookback"] for h in horizons], [1.0, 3.0, 6.0])
            for h, start in zip(horizons, (4.0, 2.0, 0.0)):    # 6 s: the oldest
                self.assertAlmostEqual(h["checkpoint_t"], start)
                self.assertEqual(h["p_base"], 1.0)
                # Only two single tests apply here, so every horizon runs all.
                self.assertEqual([set(t) for t in h["tests"]],
                                 [{"name", "effect"}] * len(found["tests"]))
                self.assertEqual(h["tests_run"], [t["name"] for t in found["tests"]])
            # The 3 s one is the main result.
            self.assertEqual(horizons[1]["tests"],
                             [{"name": t["name"], "effect": t["effect"]}
                              for t in found["tests"]])

    def test_the_ring_reaches_back_far_enough(self):
        # The main replay still has only the 2 newest to choose from.
        f = self.analysed(self.fly(world(HEAD_ON), Closing, checkpoint_keep=2,
                                   checkpoint_every=0.5))[0]["counterfactual"]
        self.assertAlmostEqual(f["checkpoint_t"], 4.5)
        self.assertEqual([h["checkpoint_t"] for h in f["horizons"]], [4.0, 2.0, 0.0])

    def test_how_early_matters(self):
        # Blind until the end: its eyes help from far enough back, not at the end.
        scenario = world(HEAD_ON, {"neighbour_range": 10, "neighbour_miss": 1.0})
        f = self.analysed(self.fly(scenario, Dodger, cf_horizons=[0.04, 3.0]))[0]
        late, early = ({t["name"]: t["effect"] for t in h["tests"]}
                       for h in f["counterfactual"]["horizons"])
        self.assertEqual(late["perfect_neighbours"], 0.0)
        self.assertEqual(early["perfect_neighbours"], 1.0)

    def test_the_other_horizons_run_fewer_tests(self):
        # Lost radio is the cause; of the tests with no effect the first one counts.
        scenario = world(HEAD_ON, kind={"radio": {"range": 50, "loss": 1.0}})
        every = ["perfect_gps", "perfect_velocity_heading", "perfect_radio", ALL_PERFECT]
        few = ["perfect_gps", "perfect_radio", ALL_PERFECT]
        for f in self.analysed(self.fly(scenario, TalkingDodger)):
            found = f["counterfactual"]
            self.assertEqual([t["name"] for t in found["tests"]], every)
            self.assertEqual([h["tests_run"] for h in found["horizons"]],
                             [few, every, few])
            for h in found["horizons"]:
                self.assertEqual([t["name"] for t in h["tests"]], h["tests_run"])
                self.assertEqual({t["replicas"] for t in found["tests"]}, {8})

    def test_no_horizon_at_the_lookback(self):
        scenario = world(HEAD_ON, kind={"radio": {"range": 50, "loss": 1.0}})
        f = self.analysed(self.fly(scenario, TalkingDodger, cf_horizons=[2.0]))[0]
        found = f["counterfactual"]
        self.assertEqual(len(found["tests"]), 4)
        self.assertEqual(found["horizons"][0]["tests_run"],
                         ["perfect_gps", "perfect_radio", ALL_PERFECT])

    def test_chosen_horizons(self):
        f = self.analysed(self.fly(world(HEAD_ON), Closing, cf_horizons=[2.0]))[0]
        self.assertEqual([h["lookback"] for h in f["counterfactual"]["horizons"]], [2.0])


class Stateful(DroneController):
    """Cannot be copied, but can say and take back what changes."""

    def reset(self, drone_id, info):
        self.way = 1 if drone_id == 0 else -1
        self.lines = (line for line in ())          # generators cannot be copied
        self.count = 0
        self.restored = 0

    def step(self, obs):
        self.count += 1
        return Command.velocity(self.way * 3, self.count * 1e-6)

    def get_state(self):
        return {"count": self.count}

    def set_state(self, state):
        self.restored += 1
        self.count = state["count"]


class Partial(Stateful):
    """Its get_state() forgets the count."""

    def get_state(self):
        return {}

    def set_state(self, state):
        self.restored += 1


class BadState(Stateful):
    def set_state(self, state):
        raise RuntimeError("no")


class StatefulFleet(FleetController):
    def reset(self, info):
        self.lines = (line for line in ())
        self.count = 0

    def step(self, fleet_obs):
        self.count += 1
        return {i: Command.velocity(-3 if i else 3, self.count * 1e-6)
                for i in fleet_obs}

    def get_state(self):
        return self.count

    def set_state(self, state):
        self.count = state


class SharedCount(DroneController):
    """Its commands come from a count on the class, which no copy takes along."""

    count = 0

    def step(self, obs):
        SharedCount.count += 1
        return Command.velocity(-3 if obs.drone_id else 3, SharedCount.count * 1e-6)


class Mourns(Stateful):
    """Raises when told that its drone is lost."""

    def on_lost(self, cause, t):
        raise RuntimeError("lost")


class TestState(Base):
    def test_get_and_set_state(self):
        made = []

        def factory():
            made.append(Stateful())
            return made[-1]

        result = self.fly(world(HEAD_ON), factory, cf_replicas=2)
        self.analysed(result)
        self.assertEqual(len(made), 2)
        for controller in made:
            self.assertGreater(controller.restored, 0)
            # Left as the run left it.
            self.assertEqual(controller.count, result.metrics["steps"])

    def test_a_fleet(self):
        controller = StatefulFleet()
        result = self.fly(world(HEAD_ON), controller, cf_replicas=2)
        self.analysed(result)
        self.assertEqual(controller.count, result.metrics["steps"])

    def test_round_trip_failure(self):
        for controller in (Partial, SharedCount):
            plain = self.fly(world(HEAD_ON), controller, counterfactual=False)
            result = self.fly(world(HEAD_ON), controller)
            self.assertEqual(len(result.warnings), 1, controller)
            self.assertIn("gives other commands", result.warnings[0])
            self.assertNotIn("proven_causes", result.metrics)
            self.assertEqual(result.metrics["collisions"], plain.metrics["collisions"])
            for f in result.failures:
                self.assertNotIn("counterfactual", f)

    def test_on_lost_is_replayed(self):
        result = self.fly(world(HEAD_ON), Mourns, cf_replicas=2)
        self.assertIn("controller_error", [f["event"] for f in result.failures])
        self.analysed(result)

    def test_set_state_fails(self):
        result = self.fly(world(HEAD_ON), BadState)
        self.assertEqual(len(result.warnings), 1)
        self.assertIn("set_state() of the controller failed", result.warnings[0])
        for f in result.failures:
            self.assertNotIn("counterfactual", f)


class SlowToDodge(DroneController):
    """Flies at the other drone. Every 25th step it takes long to say "aside"."""

    def reset(self, drone_id, info):
        self.way = 1 if drone_id == 0 else -1
        self.count = 0

    def step(self, obs):
        self.count += 1
        if self.count == 2:
            return Command.velocity(self.way * 3, 0)
        if self.count % 25 == 0:
            if obs.drone_id == 0:
                time.sleep(0.03)
            return Command.velocity(0, self.way * 3)
        return Command(CMD_NONE, 0.0, 0.0)


class Forgetful(DroneController):
    """Counts on the class, which no copy takes along: a replay sees it go on."""

    steps = 0

    def step(self, obs):
        Forgetful.steps += 1
        if Forgetful.steps > 600:        # only ever reached in a replay
            return Command.velocity(0, 0)
        return Command.velocity(3 if obs.drone_id == 0 else -3, 0)


class Pairs(DroneController):
    """Even drones fly east, odd ones west."""

    def step(self, obs):
        return Command.velocity(-3 if obs.drone_id % 2 else 3, 0)


class TestVerdicts(Base):
    def test_a_missed_neighbour_is_the_cause(self):
        scenario = world(HEAD_ON, {"neighbour_range": 10, "neighbour_miss": 1.0})
        result = self.fly(scenario, Dodger)
        for f in self.analysed(result):
            tests = tests_of(f)
            self.assertEqual(
                {name: t["prevented"] for name, t in tests.items()},
                {"perfect_neighbours": True, "perfect_gps": False,
                 "perfect_velocity_heading": False, ALL_PERFECT: True})
            self.assertFalse(tests["perfect_neighbours"]["new_failure"])
            self.assertEqual(f["counterfactual"]["p_base"], 1.0)
            self.assertEqual(effects(f), {
                "perfect_neighbours": 1.0, "perfect_gps": 0.0,
                "perfect_velocity_heading": 0.0, ALL_PERFECT: 1.0})
            self.assertEqual(
                {key: tests["perfect_neighbours"][key] for key in ("p_fail", "replicas")},
                {"p_fail": 0.0, "replicas": 8})
            seen = tests["perfect_neighbours"]
            self.assertEqual((seen["ci_high"], seen["p_exact"]), (1.0, 2.0 ** -7))
            self.assertGreater(seen["ci_low"], 0.5)
            useless = tests["perfect_gps"]
            self.assertLess(useless["ci_low"], 0)
            self.assertGreater(useless["ci_high"], 0)
            self.assertEqual(useless["p_exact"], 1.0)
            self.assertEqual(f["counterfactual"]["verdict"],
                             "caused_by: perfect_neighbours")
            self.assertEqual(f["counterfactual"]["proven"],
                             ["perfect_neighbours", ALL_PERFECT])
        self.assertEqual(result.metrics["proven_causes"], {"perfect_neighbours": 2})

    def test_a_source_that_does_nothing_has_no_effect(self):
        # The GPS is bad, but nobody looks at it.
        scenario = world(HEAD_ON, {"position_noise": 2.0, "neighbour_range": 10,
                                   "neighbour_miss": 1.0})
        result = self.fly(scenario, Dodger, cf_replicas=5)
        for f in self.analysed(result):
            self.assertEqual(effects(f)["perfect_gps"], 0.0)
            self.assertEqual(effects(f)["perfect_velocity_heading"], 0.0)
            self.assertEqual(f["counterfactual"]["proven"],
                             ["perfect_neighbours", ALL_PERFECT])
            self.assertEqual({t["replicas"] for t in tests_of(f).values()}, {5})

    def test_a_fragile_failure(self):
        result = self.fly(world(HEAD_ON), Flinch)
        for f in self.analysed(result):           # the exact replay does crash
            found = f["counterfactual"]
            self.assertLess(found["p_base"], 0.5)
            self.assertEqual((found["verdict"], found["proven"]), ("fragile", []))
        self.assertEqual(result.metrics["proven_causes"], {"fragile": 2})

    def test_every_condition_gets_the_same_jitter(self):
        flown = []
        replay = Counterfactuals._replay

        def spy(self_, checkpoint, overrides, end, jitter=None, **kw):
            flown.append((checkpoint.step, tuple(overrides), jitter and jitter.name))
            return replay(self_, checkpoint, overrides, end, jitter, **kw)

        with mock.patch.object(Counterfactuals, "_replay", spy):
            result = self.fly(world(HEAD_ON), Closing, seed=9, cf_replicas=3)
        self.assertEqual(len(self.analysed(result)), 2)
        jittered = {}
        for step, overrides, name in flown:
            if name:
                failure = name.split("/")[1]
                jittered.setdefault((failure, step, overrides), []).append(name)
        # Two failures, and for each the baseline and three tests, from the three
        # checkpoints of the horizons (the main one is among them).
        self.assertEqual(len(jittered), 24)
        for (failure, _step, _overrides), names in jittered.items():
            self.assertEqual(names, [f"9/{failure}/{n}" for n in range(3)])
        # Exact replays: the round trip, then once for the pair the baseline and
        # each test, and the baseline of the two other horizons.
        self.assertEqual(sum(name is None for _s, _o, name in flown), 7)

    def test_naive_crossing_is_inconclusive(self):
        # Head on, with the usual sensor noise: knowing more would not help.
        noisy = {"position_noise": 0.2, "velocity_noise": 0.1, "neighbour_range": 10,
                 "neighbour_miss": 0.2}
        scenario = world(HEAD_ON, noisy, mission={"waypoints": [
            {"drone": 0, "x": 40, "y": 20}, {"drone": 1, "x": 10, "y": 20}]})
        result = self.fly(scenario, GoToWaypoint)
        for f in self.analysed(result):
            self.assertEqual(f["counterfactual"]["verdict"], "inconclusive")
            self.assertFalse(tests_of(f)[ALL_PERFECT]["prevented"])
        self.assertEqual(result.metrics["proven_causes"], {"inconclusive": 2})

    @slow
    def test_radio(self):
        scenario = world(HEAD_ON, kind={"radio": {"range": 50, "loss": 1.0}})
        for f in self.analysed(self.fly(scenario, TalkingDodger)):
            self.assertEqual(f["counterfactual"]["verdict"], "caused_by: perfect_radio")

    def test_range_finder(self):
        scenario = world(((10, 20),), {"range": {"beams": 1, "fov": 0.1}},
                         obstacles=[{"type": "rect", "x": 25, "y": 15, "w": 2, "h": 10}],
                         faults=[{"at": 0, "drone": 0, "fault": "range_dead_beam",
                                  "beam": 0}])
        f = self.analysed(self.fly(scenario, RangeStop))[0]
        # Either repair of the beam will do: the sensor itself, or no faults.
        self.assertEqual(f["counterfactual"]["verdict"],
                         "caused_by: perfect_range, no_faults")

    def test_ground_link(self):
        # The station's "stop" never arrives after the first second.
        scenario = world(((10, 20),), time_limit=8,
                         ground={"x": 10, "y": 20, "range": 50},
                         obstacles=[{"type": "rect", "x": 24, "y": 15, "w": 2, "h": 10}],
                         faults=[{"at": 1, "drone": 0, "fault": "ground_link_loss"}])
        f = self.analysed(self.fly(scenario, Pilot()))[0]
        self.assertEqual(f["counterfactual"]["verdict"],
                         "caused_by: perfect_ground_link, no_faults")

    def test_wind(self):
        # Model 1 drifts in any wind; model 2 only in wind faster than the drone.
        for model, wind in ((1, 3), (2, 8)):
            with self.subTest(model=model):
                scenario = world(
                    ((10, 20),), model=model, wind={"steady": [0, wind]}, time_limit=30,
                    obstacles=[{"type": "rect", "x": 5, "y": 28, "w": 40, "h": 2}],
                    kind={"drag": 1.0})
                result = self.fly(scenario, East, cf_lookback=60)
                f = self.analysed(result)[0]
                self.assertEqual(f["counterfactual"]["verdict"], "caused_by: no_wind")

    def test_drone_failure(self):
        scenario = world(((10, 20),), time_limit=8,
                         faults=[{"at": 5, "drone": 0, "fault": "drone_failure"}])
        result = self.fly(scenario, East)
        f = self.analysed(result)[0]
        self.assertEqual((f["event"], f["counterfactual"]["verdict"]),
                         ("drone_lost", "caused_by: no_faults"))

    def test_fault_injected_by_a_hook(self):
        result = self.fly(world(((10, 20),), time_limit=8), East,
                          hooks=[InjectAt(5.0, "drone_failure", 0)])
        f = self.analysed(result)[0]
        self.assertEqual(f["counterfactual"]["verdict"], "caused_by: no_faults")

    def test_battery_is_inconclusive(self):
        scenario = world(((10, 20),), kind={"battery": {"hover_drain": 0.2}})
        f = self.analysed(self.fly(scenario, East))[0]
        self.assertEqual(f["counterfactual"]["verdict"], "inconclusive")

    def test_hooks_that_kept_the_view(self):
        result = self.fly(world(HEAD_ON), Closing, hooks=[KeepsView(2.0)],
                          cf_lookback=4)
        self.analysed(result)

    def test_a_new_failure(self):
        # With its eyes it dodges drone 1, straight into the wall of an obstacle.
        scenario = world(HEAD_ON, {"neighbour_range": 10, "neighbour_miss": 1.0},
                         obstacles=[{"type": "rect", "x": 15, "y": 17.5, "w": 12,
                                     "h": 0.5}])
        result = self.fly(scenario, Dodger)
        first = next(f for f in self.analysed(result)
                     if f["drone"] == 0 and f["other"] == 1)
        seen = tests_of(first)["perfect_neighbours"]
        self.assertEqual((seen["prevented"], seen["new_failure"]), (True, True))

    def test_controller_error(self):
        result = self.fly(world(((10, 20),)), Crash)
        f = self.analysed(result)[0]
        self.assertEqual((f["event"], f["counterfactual"]["verdict"]),
                         ("controller_error", "inconclusive"))
        early = self.fly(world(((10, 20),)), BrokenReset)      # before any checkpoint
        self.assertNotIn("counterfactual", early.failures[0])
        self.assertEqual(early.metrics["proven_causes"], {})


class BrokenReset(East):
    def reset(self, drone_id, info):
        raise RuntimeError("no")


class TestShippedControllers(Base):
    """Every shipped controller can be copied, and its crashes reproduce."""

    def check(self, scenario, controller, seeds=(1,), **kw):
        kw.setdefault("cf_replicas", 1)          # the exact replay is what matters
        kw.setdefault("cf_max_failures", 3)
        failures = 0
        for seed in seeds:
            result = self.fly(scenario, controller, seed, **kw)
            self.assertEqual(result.warnings, ())
            self.assertIn("proven_causes", result.metrics)
            for f in result.failures[:kw["cf_max_failures"]]:
                self.assertTrue(f["counterfactual"]["baseline_reproduced"],
                                f["summary"])
                for h in f["counterfactual"]["horizons"]:      # from every start
                    self.assertIsNotNone(h["p_base"], f["summary"])
                failures += 1
        return failures

    @slow
    def test_crashes_reproduce(self):
        # Sensors bad enough that each of them crashes.
        hard = {"drone_types": {"quad": {"sensors": {
            "neighbour_miss": 0.7, "position_noise": 1.5, "position_drift": 1.0}}},
            "wind": {"steady": [1, 1], "gust_strength": 1.0},
            "faults": [{"chance_per_s": 0.05, "drone": "all", "fault": "gps_dropout",
                        "duration": 2.0}]}
        crossing = named("swarm-crossing", hard)
        for controller in (Orca, GoToWaypoint):
            self.assertGreater(self.check(crossing, controller, (1, 2)), 0, controller)
        # The sturdier one needs worse sensors still.
        worse = experiment.merge_patch(
            crossing, {"drone_types": {"quad": {"sensors": {"neighbour_miss": 0.9}}}})
        self.assertGreater(self.check(worse, OrcaRobust, (1, 2)), 0)
        flock = named("flock-20", hard)
        flock["obstacles"] = [{"type": "rect", "x": 45, "y": 0, "w": 3, "h": 30}]
        self.assertGreater(self.check(flock, Flocking, (1, 2)), 0)

    @slow
    def test_radio_delays(self):
        scenario = named("swarm-crossing", {
            "drone_types": {"quad": {"radio": {"range": 20, "loss": 0.9, "delay": 0.3},
                                     "sensors": {"neighbour_miss": 0.3}}},
            "faults": [{"chance_per_s": 0.3, "drone": "all", "fault": "radio_delay",
                        "strength": 0.2, "duration": 1.0}]})
        self.assertGreater(self.check(scenario, RadioOrca), 0)

    def test_ground_fleet(self):
        self.check(named("ground-fleet"), GroundAssigner(), hooks=[Flights()])

    def test_the_others(self):
        blind = {"drone_types": {"quad": {"sensors": {"neighbour_miss": 0.5}}}}
        self.check(LEADER_SCENARIO, LeaderFollower)
        self.check(named("formation-turn-6"), JustHKrishnaprasad)
        self.check(consensus_scenario(), HeadingConsensus, hooks=[AgreementTime()])
        self.check(named("coverage-8", blind), LloydCoverage)
        self.check(named("range-maze"), WallFollow)
        self.check(named("rrt-forest"), Rrt)


class TestExperiment(Base):
    SCENARIO = world(HEAD_ON, {"neighbour_range": 10, "position_noise": 0.1},
                     mission={"waypoints": [{"drone": 0, "x": 40, "y": 20},
                                            {"drone": 1, "x": 10, "y": 20}]})
    DEFINITION = {
        "format": 1, "name": "cf", "scenarios": ["scenarios/swarm-crossing.json"],
        "variants": [{"name": "base"}, {"name": "blind", "patch": {
            "drone_types": {"quad": {"sensors": {"neighbour_miss": 1.0}}}}}],
        "controllers": [{"name": "orca", "file": "examples/orca.py", "class": "Orca"}],
        "seeds": [1, 2, 3], "record": "none", "counterfactual": True,
    }

    def test_aggregation(self):
        def failure(gps=None, p_base=1.0, reproduced=True):
            """gps: the effect of perfect_gps, and of all_perfect."""
            f = {"t": 1.0, "drone": 0, "event": "collision", "primary": "unexplained",
                 "factors": []}
            if gps is None:
                return f
            found = {"perfect_gps": gps, ALL_PERFECT: gps} if reproduced else {}
            proven = [name for name, effect in found.items() if effect >= 0.5]
            f["counterfactual"] = {
                "checkpoint_t": 0.0, "baseline_reproduced": reproduced,
                "p_base": p_base if reproduced else None,
                "tests": [{"name": name, "effect": effect}
                          for name, effect in found.items()],
                "proven": proven,
                "verdict": verdict(proven, p_base) if reproduced else None}
            return f

        lines = [{"failures": [failure(1.0), failure(0.0)]},
                 {"failures": [failure(0.5, 0.5), failure(),
                               failure(0, reproduced=False)]},
                 {"failures": []}]
        found = experiment.proven(lines)
        self.assertEqual((found["failures"], found["not_reproduced"],
                          found["not_replayed"]), (3, 1, 1))
        self.assertEqual(found["tests_run"], {"perfect_gps": 3, ALL_PERFECT: 3})
        self.assertAlmostEqual(found["p_base"]["mean"], 2.5 / 3)
        gps = found["tests"]["perfect_gps"]
        self.assertEqual(gps["proven"]["count"], 2)
        self.assertAlmostEqual(gps["proven"]["share"], 2 / 3)
        self.assertLess(gps["proven"]["ci_low"], 2 / 3)
        self.assertGreater(gps["proven"]["ci_high"], 2 / 3)
        # Effects 1, 0 and 0.5: mean 0.5, std 0.5, t(2) = 4.303.
        self.assertAlmostEqual(gps["effect"]["mean"], 0.5)
        self.assertAlmostEqual(gps["effect"]["ci_low"], 0.5 - 4.303 * 0.5 / math.sqrt(3))
        self.assertFalse(gps["significant"])
        self.assertTrue(experiment.proven(
            [{"failures": [failure(1.0), failure(1.0)]}])["tests"]["perfect_gps"][
                "significant"])
        self.assertFalse(experiment.proven(            # one case has no interval
            [{"failures": [failure(1.0)]}])["tests"]["perfect_gps"]["significant"])
        self.assertEqual(found["verdicts"],
                         {"caused_by: perfect_gps": 2, "algorithm": 1})
        self.assertEqual(experiment.proven([{"failures": []}])["tests"], {})

    def test_definition(self):
        self.assertTrue(experiment.load_definition(self.DEFINITION)["counterfactual"])
        plain = {k: v for k, v in self.DEFINITION.items() if k != "counterfactual"}
        loaded = experiment.load_definition(plain)
        self.assertIs(loaded["counterfactual"], False)
        self.assertIs(experiment.make_jobs(loaded)[0]["counterfactual"], False)
        with self.assertRaises(experiment.ExperimentError):
            experiment.load_definition({**plain, "counterfactual": 1})

    @slow
    def test_run(self):
        file = self.temp / "four.json"
        file.write_text(json.dumps(self.SCENARIO), encoding="utf-8")
        definition = {**self.DEFINITION, "scenarios": [str(file)]}
        folder, summary = experiment.run_experiment(definition, workers=2,
                                                    out=self.temp / "with")
        lines = [json.loads(line) for line in
                 (folder / "results.jsonl").read_text().splitlines()]
        replayed = [f["counterfactual"] for line in lines for f in line["failures"][:5]]
        self.assertTrue(replayed)
        self.assertTrue(all(c["baseline_reproduced"] for c in replayed))
        proven = [g["why"]["proven"] for g in summary["groups"]]
        self.assertEqual(sum(p["failures"] for p in proven), len(replayed))
        for p in proven:
            self.assertEqual(set(p["tests_run"]), set(p["tests"]))
            self.assertEqual(sum(p["verdicts"].values()), p["failures"])
        report = (folder / "report.md").read_text(encoding="utf-8")
        self.assertIn("## Intervention effects (replay)", report)
        self.assertIn("| perfect_neighbours |", report)
        self.assertIn("| replay tests | perfect_neighbours, perfect_gps", report)
        covered = json.loads((folder / "thoroughness.json").read_text())
        self.assertEqual(covered["replay_tests"]["covered"],
                         ["perfect_neighbours", "perfect_gps",
                          "perfect_velocity_heading", ALL_PERFECT])

        plain = {**definition, "counterfactual": False}
        folder, without = experiment.run_experiment(plain, workers=2,
                                                    out=self.temp / "without")
        self.assertNotIn("proven", without["groups"][0]["why"])
        self.assertNotIn("Intervention effects",
                         (folder / "report.md").read_text(encoding="utf-8"))
        self.assertNotIn("replay_tests",
                         json.loads((folder / "thoroughness.json").read_text()))
        # Asking why changes nothing about the runs themselves.
        for a, b in zip(summary["groups"], without["groups"]):
            for metric in ("collisions", "min_separation", "success"):
                self.assertEqual(a["metrics"][metric], b["metrics"][metric])


if __name__ == "__main__":
    unittest.main()
