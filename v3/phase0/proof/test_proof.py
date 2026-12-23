"""Tests of the fence shield, its certificate and its checker.

    python -m unittest discover -s v3/phase0/proof -v
"""

import copy
import json
import math
import random
import unittest
from fractions import Fraction as F

import attack
import broken
import checker
import conformance
import make_certificate
from shield import CERTIFICATE, Rule, Shield  # also sets sys.path
from aeroweave import OBS_POSITION, OBS_VELOCITY, Command, DroneController, Obs, run

CERT = json.loads(CERTIFICATE.read_text(encoding="utf-8"))
P = checker.load(CERT)
RULE = Rule(CERT)
FENCE = (0.0, 0.0, 30.0, 30.0)
BOTH = OBS_POSITION | OBS_VELOCITY


def obs(x=15.0, y=15.0, vx=0.0, vy=0.0, flags=BOTH):
    return Obs(0, flags, x, y, vx, vy, 0.0, 1.0)


def fixed(vx, vy):
    class Fixed(DroneController):
        def step(self, o):
            return Command.velocity(vx, vy)
    return Fixed


class Quadratic(unittest.TestCase):
    def worst(self, a2, a1, a0, lo, hi):
        return checker.worst_of_quadratic(F(a2), F(a1), F(a0), F(lo), F(hi))

    def test_vertex_inside(self):
        self.assertEqual(self.worst(-1, 2, 0, 0, 3), (1, 1))

    def test_vertex_outside_and_convex_and_linear_use_the_ends(self):
        self.assertEqual(self.worst(-1, 2, 0, 2, 3), (0, 2))
        self.assertEqual(self.worst(1, -2, 0, 0, 3), (3, 3))
        self.assertEqual(self.worst(0, 2, -1, 0, 3), (5, 3))

    def test_no_tolerance(self):
        tiny = F(1, 10 ** 40)
        value, at = self.worst(-1, 2, -1 + tiny, 0, 3)
        self.assertEqual((value, at), (tiny, 1))


class Certificate(unittest.TestCase):
    def test_accepted(self):
        self.assertFalse(any(checker.check(CERT).values()))

    def test_the_file_is_what_make_certificate_makes(self):
        self.assertEqual(make_certificate.make()[0], CERT)

    def test_every_damaged_one_is_rejected_for_its_lemma(self):
        rows = broken.run(CERT)
        self.assertGreaterEqual(len(rows), 8)
        for row in rows:
            self.assertTrue(row["ok"], row)

    def test_the_reserve_has_almost_nothing_to_spare(self):
        for name in ("alpha", "beta"):
            less = copy.deepcopy(CERT)
            less["numbers"][name] = str(P[name] * F(999, 1000))
            self.assertTrue(checker.check(less)["Lemma 3"], name)

    def test_wrong_keys_and_format(self):
        for damage in (lambda c: c.pop("numbers"), lambda c: c["numbers"].pop("b"),
                       lambda c: c.update(format="2"),
                       lambda c: c["numbers"].update(extra="1")):
            bad = copy.deepcopy(CERT)
            damage(bad)
            self.assertTrue(checker.check(bad)["Numbers"])

    def test_lemma_1_with_exact_arithmetic(self):
        rng = random.Random(1)
        top = P["B"] + P["eps"] / min(P["h"] / P["tau"], P["d"] * P["h"])
        for _ in range(2000):
            s = F(rng.randint(0, 100), 100)
            m1, m2 = s * P["h"] / P["tau"], (1 - s) * P["d"] * P["h"]
            v = rng.choice((top, -top))
            t, w = rng.choice((P["B"], -P["B"])), rng.choice((P["W"], -P["W"]))
            for error in (P["eps"], -P["eps"]):
                self.assertLessEqual(abs((1 - m1 - m2) * v + m1 * t + m2 * w + error), top)

    def test_lemmas_2_and_3_by_stepping_exactly(self):
        """The braking command through the tick rule, in fractions, with rounding
        pushing outwards: none of the checker's formulas are used."""
        rng = random.Random(2)
        h, tau, eps, b, Ev, B = (P[k] for k in ("h", "tau", "eps", "b", "Ev", "B"))
        n = int(P["n"])

        def reserve(v):
            return P["alpha"] * v * v + P["beta"] * v if v > 0 else 0

        starts = [B, -B, F(0), F(266, 1000), F(1, 100)]
        starts += [F(rng.randint(-5656, 5656), 1000) for _ in range(300)]
        for v0 in starts:
            for error in (Ev, -Ev, F(0)):
                vm = v0 + error
                t = max(-B, min(B, min(vm, max(vm - tau * b, -Ev))))
                v, x = v0, F(0)
                for _ in range(n):
                    v += (t - v) / tau * h + eps
                    x += v * h + eps
                    self.assertLessEqual(x, reserve(v0))
                self.assertLessEqual(x + reserve(v), reserve(v0), float(v0))


class Shielding(unittest.TestCase):
    def shield(self, inner, **kwargs):
        return Shield(inner, CERT, FENCE, **kwargs)

    def test_passes_a_command_cut_to_the_box_far_from_the_fence(self):
        shield = self.shield(fixed(100.0, -1.0))
        command = shield.step(obs())
        self.assertEqual((command.a, command.b), (RULE.B, -1.0))
        self.assertEqual(shield.braked, [False])

    def test_brakes_near_a_side_and_holds_the_other_axis(self):
        shield = self.shield(fixed(10.0, 10.0))
        command = shield.step(obs(x=29.0, vx=3.0, vy=1.5))
        self.assertEqual(command.a, 3.0 - RULE.tau * RULE.b)
        self.assertEqual(command.b, 1.5)
        self.assertEqual(shield.braked, [True])

    def test_mirrored_sides_and_axes(self):
        rng = random.Random(3)
        for _ in range(3000):
            x, y = rng.uniform(0, 30), rng.uniform(0, 30)
            vx, vy, tx, ty = (rng.uniform(-6, 6) for _ in range(4))
            base = self.shield(fixed(tx, ty)).step(obs(x, y, vx, vy))
            flip = self.shield(fixed(-tx, ty)).step(obs(30 - x, y, -vx, vy))
            swap = self.shield(fixed(ty, tx)).step(obs(y, x, vy, vx))
            # (30 - x is rounded; this seed never lands on a threshold itself.)
            self.assertEqual((flip.a, flip.b), (-base.a, base.b), (x, y, vx, vy))
            self.assertEqual((swap.a, swap.b), (base.b, base.a))

    def test_commands_that_are_not_usable_count_as_zero(self):
        class Raises(DroneController):
            def step(self, o):
                raise ZeroDivisionError

        class Nothing(DroneController):
            def step(self, o):
                return None

        class Turns(DroneController):
            def step(self, o):
                return Command.turn(3.0, 1.0)

        for inner, expected, count in ((fixed(math.nan, 2.0), (0.0, 2.0), 1),
                                       (fixed(math.inf, -math.inf), (0.0, 0.0), 2),
                                       (Raises, (0.0, 0.0), 1), (Nothing, (0.0, 0.0), 1),
                                       (Turns, (0.0, 0.0), 1)):
            shield = self.shield(inner)
            command = shield.step(obs())
            self.assertEqual((command.a, command.b), expected)
            self.assertEqual(shield.bad, count)

    def test_stale_or_broken_readings_stop_and_are_counted(self):
        shield = self.shield(fixed(5.0, 5.0))
        for reading in (obs(flags=OBS_VELOCITY), obs(flags=OBS_POSITION),
                        obs(x=math.nan)):
            command = shield.step(reading)
            self.assertEqual((command.a, command.b), (0.0, 0.0))
        self.assertEqual(shield.unfresh, 3)
        self.assertEqual(shield.braked, [True] * 3)

    def test_refuses_what_it_cannot_promise(self):
        with self.assertRaisesRegex(ValueError, "fence"):
            Shield(fixed(0, 0), CERT, (0, 0, 19, 30))
        weak = copy.deepcopy(CERT)
        weak["numbers"]["alpha"] = "1/10"
        with self.assertRaisesRegex(ValueError, "checker rejects"):
            Shield(fixed(0, 0), weak, FENCE)
        Shield(fixed(0, 0), weak, FENCE, verify=False)
        good = {"drone_type": {}, "scenario": {}, "control_dt": 0.02}
        self.shield(fixed(0, 0)).reset(0, good)
        for change in ({"drone_type": {"response_time": 0.3}}, {"control_dt": 0.04},
                       {"scenario": {"model": 3}},
                       {"scenario": {"wind": {"gust_strength": 0.5}}}):
            with self.assertRaisesRegex(ValueError, "assumptions"):
                self.shield(fixed(0, 0)).reset(0, dict(good, **change))

    def test_under_the_runner(self):
        # World edges one radius outside the fence: a touch is a collision.
        scenario = {"format": 1, "name": "fence", "time_limit": 15,
                    "world": {"width": 30.6, "height": 30.6},
                    "drone_types": {"quad": {}},
                    "drones": [{"id": 0, "type": "quad", "x": 15, "y": 15}],
                    "wind": {"steady": [1.4, 1.4]}}
        fence = (0.3, 0.3, 30.3, 30.3)
        # Noise well inside E and Ev is the user's promise: 0.05 m is 10 deviations.
        scenario["drone_types"]["quad"]["sensors"] = {"position_noise": 0.05,
                                                      "velocity_noise": 0.01}
        result = run(scenario, lambda: Shield(fixed(10.0, 7.0), CERT, fence),
                     record=False)
        self.assertEqual(result.metrics["collisions"], 0)
        bare = run(scenario, fixed(10.0, 7.0), record=False)
        self.assertGreater(bare.metrics["collisions"], 0)


class Campaigns(unittest.TestCase):
    def test_a_short_conformance_run(self):
        stats, failures, first = conformance.work((5, 4000, CERT))
        self.assertGreaterEqual(stats["world_ticks"], 4000)
        self.assertGreater(stats["braking"], 0)
        self.assertFalse(any(failures.values()), first)

    def test_a_few_hostile_flights(self):
        for seed, style in enumerate(attack.CONTROLLERS):
            combo = (style, attack.WINDS[seed], attack.ERRORS[seed % 5])
            flown = attack.work((seed, combo, CERT, 24.0))[2]
            self.assertFalse(flown["shield"]["crossed"], combo)
        self.assertTrue(attack.work((0, ("corner", "calm", "optimistic"), CERT, 24.0))
                        [2]["none"]["crossed"])


if __name__ == "__main__":
    unittest.main()
