"""The temporal-logic oracles (docs/p5-spec.md, P5a)."""

import json
import math
import pathlib
import random
import sys
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "python"))
sys.path.insert(0, str(ROOT / "examples"))

from aeroweave import (DRONE_ACTIVE, DRONE_CRASHED, Event, SignalUnavailable, Spec,
                       State, Trace, Zone, always, and_, check_spec, check_specs,
                       evaluate, eventually, implies, load_specs, not_, or_,
                       parse_formula, pred, until, zone_distance)
from aeroweave.tracker import Track

import oracle_proof

INF = math.inf
X = [5, 3, 1, 4, 6]
Y = [4, 3, 2, -1, 5]
Z = [-3, -2, 1, -4, 2]
HAND = Trace.from_signals([0, 1, 2, 3, 4], {"x": X, "y": Y, "z": Z})
AT_LEAST_2 = pred("x", ">=", 2)
LEFT, RIGHT = pred("y", ">=", 0), pred("z", ">=", 0)


def rho(formula, trace=HAND):
    sat, robust = evaluate(formula, trace)
    return robust


class OperatorTests(unittest.TestCase):
    def test_comparisons_and_the_threshold(self):
        self.assertEqual(rho(AT_LEAST_2), [3, 1, -1, 2, 4])
        self.assertEqual(rho(pred("x", "<=", 4)), [-1, 1, 3, 0, -2])
        self.assertEqual(evaluate(pred("x", ">=", 3), HAND)[0],
                         [True, True, False, True, True])
        self.assertEqual(evaluate(pred("x", ">", 3), HAND)[0],
                         [True, False, False, True, True])

    def test_boolean_operators(self):
        self.assertEqual(rho(not_(AT_LEAST_2)), [-3, -1, 1, -2, -4])
        self.assertEqual(rho(and_(LEFT, RIGHT)), [-3, -2, 1, -4, 2])
        self.assertEqual(rho(or_(LEFT, RIGHT)), [4, 3, 2, -1, 5])
        self.assertEqual(rho(implies(LEFT, RIGHT)), [-3, -2, 1, 1, 2])
        self.assertEqual(evaluate(implies(LEFT, RIGHT), HAND)[0],
                         [False, False, True, True, True])

    def test_always_and_eventually(self):
        self.assertEqual(rho(always(AT_LEAST_2)), [-1, -1, -1, 2, 4])
        self.assertEqual(rho(eventually(AT_LEAST_2)), [4, 4, 4, 4, 4])

    def test_bounded_time(self):
        self.assertEqual(rho(always(AT_LEAST_2, 0, 1)), [1, -1, -1, 2, 4])
        self.assertEqual(rho(always(AT_LEAST_2, 1, 2)), [-1, -1, 2, 4, INF])
        self.assertEqual(rho(eventually(AT_LEAST_2, 1, 2)), [1, 2, 4, 4, -INF])
        sat = evaluate(eventually(AT_LEAST_2, 1, 2), HAND)[0]
        self.assertEqual(sat, [True, True, True, True, False])

    def test_until(self):
        self.assertEqual(rho(until(LEFT, RIGHT)), [1, 1, 1, -1, 2])
        self.assertEqual(rho(until(LEFT, RIGHT, 0, 1)), [-2, 1, 1, -1, 2])
        self.assertEqual(rho(until(LEFT, RIGHT, 1, 2)), [1, 1, -1, -1, -INF])

    def test_against_a_plain_reading_of_the_definitions(self):
        """Random traces with uneven steps, every interval shape."""
        draw = random.Random(1)
        for _ in range(60):
            times, t = [], 0.0
            for _ in range(draw.randint(1, 12)):
                times.append(t)
                t += draw.choice((0.5, 1.0, 1.7))
            y = [draw.uniform(-1, 1) for _ in times]
            z = [draw.uniform(-1, 1) for _ in times]
            trace = Trace.from_signals(times, {"y": y, "z": z})
            a = draw.choice((0.0, 0.5, 2.0))
            b = draw.choice((None, a, a + 1.0, a + 4.0))

            def window(i):
                return [j for j, u in enumerate(times) if u >= times[i] + a - 1e-6
                        and (b is None or u <= times[i] + b + 1e-6)]

            indices = range(len(times))
            self.assertEqual(rho(always(LEFT, a, b), trace),
                             [min((y[j] for j in window(i)), default=INF)
                              for i in indices])
            self.assertEqual(rho(eventually(LEFT, a, b), trace),
                             [max((y[j] for j in window(i)), default=-INF)
                              for i in indices])
            want = [max((min(z[j], min(y[i:j], default=INF)) for j in window(i)),
                        default=-INF) for i in indices]
            sat, got = evaluate(until(LEFT, RIGHT, a, b), trace)
            self.assertEqual(got, want)
            self.assertEqual(sat, [v >= 0 for v in want])

    def test_violation_time(self):
        check = lambda f: check_spec(Spec("s", "R", f), HAND)
        self.assertEqual(check(always(AT_LEAST_2)).violation_time, 2)
        self.assertIsNone(check(always(AT_LEAST_2, 3, 4)).violation_time)
        self.assertEqual(check(eventually(pred("x", ">", 9), 0, 3)).violation_time, 3)
        both = and_(always(AT_LEAST_2), always(LEFT))
        self.assertEqual(check(both).violation_time, 2)
        result = check(always(AT_LEAST_2))
        self.assertEqual((result.robustness, result.margin), (-1, (3, 1, -1, 2, 4)))

    def test_complete_says_if_the_run_was_long_enough(self):
        check = lambda f: check_spec(Spec("s", "R", f), HAND).complete
        self.assertTrue(check(always(AT_LEAST_2)))
        self.assertTrue(check(always(AT_LEAST_2, 0, 4)))
        self.assertFalse(check(always(pred("x", ">=", 0), 0, 10)))
        self.assertTrue(check(always(AT_LEAST_2, 0, 10)))       # broken for good
        self.assertTrue(check(eventually(AT_LEAST_2, 0, 10)))   # seen
        self.assertFalse(check(eventually(pred("x", ">", 9), 0, 10)))


class SpecTests(unittest.TestCase):
    def test_json_round_trip(self):
        specs = load_specs(ROOT / "specs" / "flight-safety.json")
        self.assertEqual(load_specs([s.to_dict() for s in specs]), specs)
        self.assertEqual(len({s.requirement for s in specs}), len(specs))
        made = always(implies(pred("fault_active", ">=", 1),
                              eventually(pred("speed", "<=", 1, drones=0), 0, 2)))
        self.assertEqual(parse_formula(json.loads(json.dumps(made.to_dict()))), made)
        self.assertEqual(made.horizon, 2)

    def test_bad_specs_are_refused(self):
        good = {"op": "<", "signal": "x", "value": 1}
        for bad in ({"op": "sometimes", "arg": good}, {"op": "not"},
                    {"op": "always", "arg": good, "within": 2},
                    {"op": "always", "arg": good, "interval": [2, 1]},
                    {"op": "<", "signal": "x", "value": float("nan")}):
            with self.assertRaises(ValueError):
                parse_formula(bad)
        with self.assertRaises(ValueError):
            load_specs([{"id": "a", "requirement": "R", "stl": good}] * 2)
        with self.assertRaises(ValueError):
            load_specs([{"id": "a", "stl": good}])
        with self.assertRaises(ValueError):
            evaluate(pred("nothing", "<", 1), HAND)

    def test_result_is_strict_json(self):
        result = check_spec(Spec("s", "R", always(AT_LEAST_2, 9, 10)), HAND)
        self.assertEqual(result.to_dict()["robustness"], "inf")
        json.dumps(result.to_dict(), allow_nan=False)


class ZoneTests(unittest.TestCase):
    def test_distance_by_hand(self):
        box = Zone("b", "box", 0, 0, 0, 10, w=4, h=2)
        self.assertEqual(zone_distance(box, 7, 6), 5)
        self.assertEqual(zone_distance(box, 2, 1), -1)
        self.assertEqual(zone_distance(box, 2, 1, 13), 3)
        disc = Zone("d", "disc", 0, 0, 0, 10, r=2)
        self.assertEqual(zone_distance(disc, 0, 5, 14), 5)

    def test_the_sign_agrees_with_contains(self):
        draw = random.Random(2)
        zones = (Zone("b", "box", 1, 2, 1, 5, w=4, h=3),
                 Zone("d", "disc", 3, 3, 1, 5, r=2))
        for _ in range(2000):
            x, y, z = (draw.randint(-2, 8) for _ in range(3))
            for zone in zones:
                for height in (z, None):
                    self.assertEqual(zone_distance(zone, x, y, height) <= 0,
                                     zone.contains(x, y, height))


def _state(i, x, status=DRONE_ACTIVE, vx=0.0, heading=0.0, y=0.0, battery=1.0):
    return State(i, status, x, y, vx, 0.0, heading, 0.3, battery)


class SignalTests(unittest.TestCase):
    def test_separation_counts_the_sample_of_the_crash(self):
        samples = [(0.0, [_state(0, 0), _state(1, 5)]),
                   (1.0, [_state(0, 0, DRONE_CRASHED), _state(1, 0.5, DRONE_CRASHED)]),
                   (2.0, [_state(0, 0, DRONE_CRASHED), _state(1, 0.5, DRONE_CRASHED)])]
        trace = Trace.from_truth(samples)
        self.assertEqual(trace.signal("separation"), [5, 0.5, INF])

    def test_speed_turn_rate_and_selectors(self):
        samples = [(0.0, [_state(0, 0, vx=1, heading=3.0), _state(1, 9, vx=4)]),
                   (0.5, [_state(0, 0, vx=2, heading=-3.0), _state(1, 9, vx=0.1,
                                                                   heading=1.0)])]
        trace = Trace.from_truth(samples)
        self.assertEqual(trace.signal("speed"), [4, 2])
        self.assertEqual(trace.signal("speed", {"drones": [0]}), [1, 2])
        turned = (2 * math.pi - 6.0) / 0.5
        self.assertAlmostEqual(trace.signal("turn_rate", {"drones": 0})[1], turned)
        self.assertEqual(trace.signal("turn_rate")[1], 2.0)
        self.assertAlmostEqual(trace.signal("turn_rate", {"min_speed": 0.5})[1], turned)
        for typo in (7, "defender", []):
            with self.assertRaises(ValueError):
                trace.signal("speed", {"drones": typo})
        with self.assertRaises(ValueError):
            trace.signal("speed", {"drone": 0})
        with self.assertRaises(SignalUnavailable):
            trace.signal("altitude_margin", {"lo": 0, "hi": 1})
        with self.assertRaises(SignalUnavailable):
            trace.signal("track_gap")

    def test_recovery_after_a_fault(self):
        speeds = [3, 0, 0, 0, 1, 3, 0]
        samples = [(float(t), [_state(0, t, vx=v)]) for t, v in enumerate(speeds)]
        events = [Event(1.0, 2, 0, -1, 1.0),       # EV_FAULT gps_dropout
                  Event(2.0, 6, 0, -1, 1.0)]       # EV_FAULT_END
        trace = Trace.from_truth(samples, events=events)
        self.assertEqual([e["type"] for e in trace.events], ["fault", "fault_end"])
        self.assertEqual(trace.signal("fault_active"), [0, 1, 0, 0, 0, 0, 0])
        ok = pred("speed", ">=", 3)
        formula = always(pred("recovery_time", "<=", 1.5, ok=ok))
        self.assertEqual(trace.signal("recovery_time", formula.args[0].params),
                         [0, 0, 0, 1, 2, 0, 0])
        result = check_spec(Spec("r", "R", formula), trace)
        self.assertEqual((result.robustness, result.violation_time), (-0.5, 4.0))

    def test_track_continuity(self):
        track = lambda n, x: Track(n, [x, 0.0, 0.0, 0.0], [], "confirmed", 1, 0, 1, 0.0)
        samples = [(float(t), [_state(0, 10 * t)]) for t in range(6)]
        tracks = [(1.0, [track(1, 10)]), (2.0, []), (3.0, [track(2, 500)]),
                  (4.0, [track(2, 41)])]
        trace = Trace.from_truth(samples, tracks=tracks)
        self.assertEqual(trace.signal("track_gap"), [0, 0, 1, 2, 0, 1])
        self.assertEqual(trace.signal("id_switches"), [0, 0, 0, 0, 1, 1])
        self.assertEqual(trace.signal("track_error", {"cap": 99}),
                         [99, 0, 99, 99, 1, 9])


class RunTests(unittest.TestCase):
    """The proof's flight: two drones past a keep-out zone (oracle_proof.py)."""

    @classmethod
    def setUpClass(cls):
        folder = tempfile.TemporaryDirectory()
        cls.addClassCleanup(folder.cleanup)
        cls.runs = folder.name
        cls.good = oracle_proof.fly(0.0, 0, cls.runs)
        cls.results = {s: cls.judge(oracle_proof.fly(float(s), 0, cls.runs))
                       for s in (1, 3, 5)}
        cls.results[0] = cls.judge(cls.good)
        cls.bad = next(pathlib.Path(cls.runs).glob("severity-5"))

    @staticmethod
    def judge(path):
        specs = load_specs(ROOT / "specs" / "flight-safety.json")
        return {r.id: r for r in check_specs(specs, Trace.from_run(path))}

    def test_the_good_run_is_positive_on_every_spec(self):
        for r in self.results[0].values():
            with self.subTest(r.id):
                self.assertTrue(r.passed and r.complete)
                self.assertGreater(r.robustness, 0)
                self.assertIsNone(r.violation_time)

    def test_the_seeded_violation_is_found_at_its_step(self):
        results = self.results[5]
        expected = oracle_proof.by_hand(self.bad)
        self.assertEqual({n for n, r in results.items() if not r.passed}, set(expected))
        for name, t in expected.items():
            self.assertEqual(results[name].violation_time, t, name)
            self.assertLess(results[name].robustness, 0)

    def test_robustness_falls_as_severity_rises(self):
        for name in ("separation", "keep-out", "recovery"):
            values = [self.results[s][name].robustness for s in (0, 1, 3, 5)]
            self.assertEqual(values, sorted(values, reverse=True), name)
            self.assertEqual(len(set(values)), 4, name)

    def test_deterministic(self):
        self.assertEqual(self.judge(self.good), self.results[0])
        again = oracle_proof.fly(0.0, 0, self.runs)
        self.assertEqual(self.judge(again), self.results[0])

    def test_a_2d_run_folder_and_its_truth_read_the_same(self):
        world = oracle_proof.scenario()
        for key in ("model", "zones", "sensors", "faults"):
            del world[key]
        world["world"] = {"width": 60, "height": 40}
        for drone in world["drones"]:
            del drone["z"]
        del world["drone_types"]["quad"]["baro_noise"]
        seen = _Truth()
        result = oracle_proof.run(world, lambda: oracle_proof.Lane(0.0), 0,
                                  hooks=[seen], runs_dir=self.runs, name="flat")
        self.assertIsNone(result.error)
        recorded = Trace.from_run(result.path)
        live = Trace.from_truth(seen.samples, world)
        # The hook does not see the state before the first step.
        self.assertEqual(recorded.signal("turn_rate")[2:], live.signal("turn_rate")[1:])
        for name in ("separation", "speed", "battery"):
            self.assertEqual(recorded.signal(name)[1:], live.signal(name), name)


class _Truth:
    """A hook that keeps every step's true states."""

    def __init__(self):
        self.samples = []

    def after_step(self, t, truth, events):
        self.samples.append((t, list(truth)))


if __name__ == "__main__":
    unittest.main()
