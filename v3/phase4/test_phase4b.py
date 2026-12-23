"""Quick tests of stage B (under a minute): the certificate and its checker, the shield on
engine model 3, the engine checks and a few hostile flights at small size.

    python v3/phase4/test_phase4b.py
"""

import copy
import math
import sys
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

import attack3  # noqa: E402
import broken3  # noqa: E402
import checker3  # noqa: E402
import conformance3  # noqa: E402
import make_certificate3  # noqa: E402
import price3  # noqa: E402
import space  # noqa: E402
from shield3 import Rule, Shield, read_certificate  # noqa: E402
from aeroweave import Command, DroneController  # noqa: E402
from aeroweave.cengine import CEngine  # noqa: E402

CERTIFICATE = read_certificate()


class Zero(DroneController):
    def step(self, obs):
        return Command.velocity(0.0, 0.0)


def one_shield(width=64, **change):
    """A shield for one drone, its scenario and info."""
    rule = Rule(CERTIFICATE)
    scenario, info = price3.world_of(rule, width, width, [(width / 2, width / 2)])
    info = copy.deepcopy(info)
    for key, value in change.items():
        info["scenario" if key in ("model", "wind") else "drone_type"][key] = value
    shield = Shield(Zero, space.Book(space.Walls((0, 0, width, width))), CERTIFICATE)
    return shield, scenario, info


class Certificate(unittest.TestCase):
    def test_accepted_and_is_what_the_maker_makes(self):
        self.assertEqual({k: v for k, v in checker3.check(CERTIFICATE).items() if v}, {})
        self.assertIn("Theorem", checker3.theorem(CERTIFICATE))
        self.assertEqual(make_certificate3.make(), CERTIFICATE)

    def test_damaged_are_rejected(self):
        # The contraction cells take seconds each: one stands for them here,
        # broken3.py runs them all.
        cases = [c for c in broken3.CASES if c[2] != "Lemma B1"]
        cases.append(next(c for c in broken3.CASES if c[2] == "Lemma B1"))
        rows = broken3.run(CERTIFICATE, cases)
        self.assertGreaterEqual(len(rows), 20)
        self.assertEqual([r["name"] for r in rows if not r["ok"]], [])

    def test_nonsense_is_rejected(self):
        for nonsense in (None, {}, {"format": checker3.FORMAT, "numbers": 3}):
            self.assertTrue(checker3.check(nonsense)["Numbers"])


class Assumptions(unittest.TestCase):
    def test_reset_refuses_what_it_can_see(self):
        for change in ({"model": 2}, {"wind": {"gust_strength": 1}},
                       {"wind": {"steady_z": 0.5}}, {"response_time": 0.3},
                       {"tilt_tau": 0.2}, {"thrust_ratio": 1.5}):
            shield, _, info = one_shield(**change)
            with self.assertRaises(ValueError, msg=str(change)):
                shield.reset(0, info)

    def test_a_jumping_reading_raises_the_alarm(self):
        shield, scenario, info = one_shield()
        shield.reset(0, info)
        with CEngine().create(scenario) as world:
            for _ in range(3):
                world.step({0: shield.step(world.observations()[0])})
            obs = world.observations()[0]
            shield.step(copy.replace(obs, x=obs.x + 5.0) if hasattr(copy, "replace")
                        else type(obs)(**{**obs.__dict__, "x": obs.x + 5.0}))
        self.assertIsNotNone(shield.alarm)


class Flights(unittest.TestCase):
    def test_braking_before_a_wall(self):
        row = price3.first_braking(CERTIFICATE, "pessimistic", 1.0)
        self.assertLessEqual(row["first_braking"], price3.MARK)
        self.assertGreater(row["closest"], price3.RADIUS)
        self.assertIsNone(row["alarm"])

    def test_no_touch_with_the_shield_and_touch_without(self):
        for claim, index in ((1, 0), (2, 0)):
            s = attack3.setup(123 + claim, claim, index)
            s["steps"] = 300
            flown = attack3.hostile_flight(s, Shield, CERTIFICATE)
            self.assertEqual((flown["touched"], flown["alarms"]), (False, []), s)
            self.assertTrue(attack3.hostile_flight(s, None, CERTIFICATE)["touched"], s)

    def test_damaged_shields_are_caught(self):
        for name in ("plan taken without the test", "stopping distance forgotten"):
            row = attack3.caught((name, 13_000_000, 4, CERTIFICATE))
            self.assertEqual((row["caught"], row["real_touched"]), (True, False), name)


class Engine(unittest.TestCase):
    def assert_agrees(self, count):
        self.assertEqual({k: v for k, v in count.bad.items() if v}, {}, count.first)

    def test_tube(self):
        count = conformance3.Count()
        conformance3.tube(Rule(CERTIFICATE), 5, 12_000, count)
        self.assertGreater(count.stats["tube_ticks"], 10_000)
        self.assert_agrees(count)

    def test_holding_with_pulls(self):
        count = conformance3.Count()
        conformance3.holding(Rule(CERTIFICATE), CERTIFICATE, 7, 8 * 3000, count)
        self.assertGreater(count.stats["hold_ticks"], 10_000)
        self.assertGreater(count.stats["pulls"], 100)
        self.assert_agrees(count)


if __name__ == "__main__":
    unittest.main()
