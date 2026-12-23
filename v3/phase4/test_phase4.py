"""A quick version of every check of stage A.

    python v3/phase4/test_phase4.py
"""

import ast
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
import hunt
import make_certificate
import price
import space
from shield import CERTIFICATE, HERE, Rule, Shield  # also sets sys.path
from aeroweave import OBS_POSITION, OBS_VELOCITY, Command, DroneController, Obs

CERT = json.loads(CERTIFICATE.read_text(encoding="utf-8"))
P = checker.load(CERT)
RULE = Rule(CERT)
BOTH = OBS_POSITION | OBS_VELOCITY


def obs(x=15.0, y=15.0, vx=0.0, vy=0.0, flags=BOTH):
    return Obs(0, flags, x, y, vx, vy, 0.0, 1.0)


def fixed(vx, vy):
    class Fixed(DroneController):
        def step(self, o):
            return Command.velocity(vx, vy)
    return Fixed


def shield(inner=fixed(10.0, 0.0), book=None, **kwargs):
    return Shield(inner, book or space.Book(space.Walls((0, 0, 30, 30))), CERT, **kwargs)


class Certificate(unittest.TestCase):
    def test_accepted_and_reproduced(self):
        self.assertFalse(any(checker.check(CERT).values()))
        self.assertEqual(make_certificate.make(), CERT)

    def test_every_damaged_one_is_rejected_by_its_section(self):
        rows = broken.run(CERT)
        self.assertGreaterEqual(len(rows), 20)
        for row in rows:
            self.assertTrue(row["ok"], row)
        self.assertEqual({row["expected"] for row in rows}, set(checker.SECTIONS))

    def test_the_checker_stands_alone_and_is_short(self):
        source = (HERE / "checker.py").read_text(encoding="utf-8")
        names = set()
        for node in ast.walk(ast.parse(source)):
            if isinstance(node, ast.Import):
                names.update(alias.name for alias in node.names)
            if isinstance(node, ast.ImportFrom):
                names.add(node.module)
        self.assertEqual(names, {"json", "sys", "fractions"})
        self.assertLessEqual(len(source.splitlines()), 250)


class LemmasExactly(unittest.TestCase):
    """The rule stepped in fractions, along one axis, errors pushing outwards: none of
    the checker's conditions are used."""

    def test_speed_error_and_X(self):
        h, tau, eps = P["h"], P["tau"], P["eps"]
        rho, c, eta = 1 - h / tau, tau - h, P["D"] * h + eps
        u = X = F(0)
        for k in range(1, 201):
            u = rho * u + eta
            X = X + tau * eta + eps
            self.assertLessEqual(u, P["Z"])
            self.assertLessEqual(X, k * P["grow"])
        self.assertLessEqual(c * u, P["lag"])

    def test_holding_with_the_worst_reading(self):
        h, tau, eps, q, E = (P[k] for k in ("h", "tau", "eps", "q", "E"))
        rho, c, eta = 1 - h / tau, tau - h, P["D"] * h + eps
        x, v = P["R"] - c * (P["u"] + P["Z"]), P["u"] + P["Z"]      # Y = R, fastest
        for _ in range(150):
            t = -q * ((x - E))              # the reading says nearer than it is
            self.assertLessEqual(abs(t), P["u"])
            for _ in range(int(P["n"])):
                v = rho * v + (1 - rho) * t + eta
                x += v * h + eps
                v = v.limit_denominator(10 ** 30) + F(1, 10 ** 29)
                x = x.limit_denominator(10 ** 30) + F(1, 10 ** 29)
                self.assertLessEqual(x + c * v, P["R"])
                self.assertLessEqual(x, P["disc"])

    def test_the_formula_for_a_stop(self):
        rng = random.Random(1)
        for _ in range(500):
            speed, a = rng.uniform(0, RULE.S), rng.uniform(0, 7)
            x, y, vx, vy = 0.0, 0.0, speed * math.cos(a), speed * math.sin(a)
            ticks, sx, sy = RULE.stop(x, y, vx, vy)
            flown = 0
            while math.hypot(vx, vy) > RULE.hold_speed:
                x, y, vx, vy = RULE.nominal(x, y, vx, vy, *RULE.brake(vx, vy), RULE.n)
                flown += RULE.n
            self.assertTrue(flown <= ticks <= RULE.N, (speed, flown, ticks))
            self.assertLess(math.hypot(x + RULE.c * vx - sx, y + RULE.c * vy - sy), 1e-9)


class Geometry(unittest.TestCase):
    def test_segments(self):
        self.assertEqual(space.segments(0, 0, 2, 2, 0, 2, 2, 0)[0], 0.0)
        self.assertEqual(space.segments(0, 0, 1, 0, 3, 0, 4, 0)[0], 2.0)
        self.assertEqual(space.segments(0, 0, 1, 0, 0.5, 2, 0.5, 3)[0], 2.0)

    def test_walls(self):
        walls = space.Walls((0, 0, 10, 10), [[(4, 4), (6, 4), (6, 6), (4, 6)]])
        self.assertIsNone(walls.blocked((2, 2, 2, 2, 1.0), 0.3))
        self.assertEqual(walls.blocked((1, 2, 2, 2, 1.0), 0.3), (-1.0, 0.0))
        self.assertIsNotNone(walls.blocked((2, 5, 8, 5, 0.1), 0.3))     # through it
        self.assertIsNotNone(walls.blocked((5, 5, 5, 5, 0.1), 0.3))     # inside it
        self.assertEqual(walls.blocked((2, 5, 3, 5, 1.0), 0.3), (1.0, 0.0))
        with self.assertRaises(ValueError):
            space.Walls((0, 0, 9, 9), [[(1, 1), (5, 1), (2, 2), (1, 5)]])

    def test_book(self):
        book = space.Book(space.Walls((0, 0, 30, 30)))
        book.put(1, 0.5, [(10, 10, 10, 10, 1.0)])
        self.assertIsNone(book.blocked(2, 0.5, [(13.01, 10, 13.01, 10, 1.0)]))
        self.assertIsNotNone(book.blocked(2, 0.5, [(12.99, 10, 12.99, 10, 1.0)]))
        self.assertIsNone(book.blocked(1, 0.5, [(10, 10, 10, 10, 1.0)]))


class OneShield(unittest.TestCase):
    def test_commands_are_clean(self):
        rng = random.Random(2)
        limit = RULE.tau * RULE.motor
        for _ in range(5000):
            speed, a = rng.uniform(0, RULE.S), rng.uniform(0, 7)
            vx, vy = speed * math.cos(a), speed * math.sin(a)
            tx, ty = RULE.clean(rng.uniform(-30, 30), rng.uniform(-30, 30), vx, vy)
            self.assertLessEqual(math.hypot(tx, ty), RULE.S + 1e-12)
            keep = 1 - RULE.tau * RULE.d
            self.assertLessEqual(math.hypot(tx - keep * vx, ty - keep * vy), limit + 1e-12)

    def test_the_book_covers_the_step_being_flown(self):
        """What is in the book after a step still holds the place the step began."""
        book = space.Book(space.Walls((0, 0, 60, 60)))
        one = shield(book=book)
        one.step(obs(x=5.0))
        self.assertEqual(book.held[0][0], [RULE.disc_at(5.0, 15.0)])
        place = [5.0, 15.0]
        for _ in range(400):
            before = (one.plan.x, one.plan.y)
            moving = (one.plan.vx, one.plan.vy)
            one.step(obs(x=one.plan.x, y=one.plan.y, vx=moving[0], vy=moving[1]))
            covered = min(space.point_segment(*before, *c[:4])[0] - c[4]
                          for c in book.held[0][0])
            self.assertLess(covered, 0.0)
            place = before
        self.assertGreater(place[0], 40.0)

    def test_the_first_step_only_reserves(self):
        one = shield()
        command = one.step(obs())
        self.assertEqual((command.a, command.b, one.replaced), (0.0, 0.0, 0))
        self.assertNotEqual(one.step(obs()).a, 0.0)

    def test_what_is_not_usable_counts_as_zero(self):
        class Raises(DroneController):
            def step(self, o):
                raise ZeroDivisionError

        for inner, count in ((fixed(math.nan, 0.0), 1), (Raises, 1),
                             (fixed(math.inf, -math.inf), 2)):
            one = shield(inner)
            command = one.step(obs())
            self.assertEqual((command.a, command.b, one.bad), (0.0, 0.0, count))

    def test_alarms(self):
        for bad in (obs(flags=OBS_VELOCITY), obs(x=math.nan)):
            one = shield()
            one.step(obs())
            command = one.step(bad)
            self.assertEqual((command.a, command.b), (0.0, 0.0))
            self.assertIsNotNone(one.alarm)
        for jumped in (obs(x=20.0), obs(vx=3.0)):
            one = shield()
            one.step(obs())
            one.step(jumped)
            self.assertIsNotNone(one.alarm)
        one = shield()
        one.step(obs(x=0.5))
        self.assertEqual(one.alarm, "no room to start")

    def test_refuses_what_it_cannot_promise(self):
        weak = copy.deepcopy(CERT)
        weak["numbers"]["disc"] = "1/2"
        with self.assertRaisesRegex(ValueError, "checker rejects"):
            Shield(fixed(0, 0), space.Book(space.Walls((0, 0, 9, 9))), weak)
        exact = {"sensors": {"position_noise": 0}}
        good = {"drone_type": exact, "scenario": {}, "control_dt": 0.02}
        shield().reset(0, good)
        for change in ({"drone_type": {"response_time": 0.3, **exact}}, {"control_dt": 0.04},
                       {"scenario": {"model": 3}},
                       {"scenario": {"wind": {"gust_strength": 0.5}}}):
            with self.assertRaisesRegex(ValueError, "assumptions"):
                shield().reset(0, dict(good, **change))

    def test_refuses_what_the_scenario_shows(self):
        exact = {"sensors": {"position_noise": 0}}
        world = {"width": 30, "height": 30}
        box = {"type": "rect", "x": 10, "y": 10, "w": 2, "h": 3}
        fault = {"at": 1, "drone": "all", "fault": "motor_weak"}
        zone = {"shape": box, "wind": [0.0, 1.5]}

        def start(walls, kind=exact, **scenario):
            one = shield(book=space.Book(walls))
            one.reset(0, {"drone_type": kind, "scenario": {"world": world, **scenario},
                          "control_dt": 0.02})

        open_field = space.Walls((0, 0, 30, 30))
        start(open_field, wind={"steady": [0, 2.0]})
        start(open_field, faults=[dict(fault, fault="radio_loss")])
        start(space.walls_of({"world": world, "obstacles": [box]}), obstacles=[box])
        for words, walls, change in (
                ("no bound", open_field, {"kind": {}}),
                ("no bound", open_field, {"kind": {"sensors": {"position_noise": 0,
                                                               "position_drift": 0.1}}}),
                ("motor_weak", open_field, {"faults": [fault]}),
                ("wind of 12", open_field, {"wind": {"steady": [12, 0]}}),
                ("wind of 2.5", open_field, {"wind": {"steady": [2, 0], "zones": [zone]}}),
                ("1 obstacles", open_field, {"obstacles": [box]}),
                ("beyond the world", space.Walls((0, 0, 40, 30)), {})):
            with self.assertRaisesRegex(ValueError, words):
                start(walls, **change)

    def test_giving_up_is_said_aloud(self):
        one = shield()
        one.step(obs())
        with self.assertWarnsRegex(RuntimeWarning, "promises nothing"):
            one.step(obs(x=20.0))
        self.assertIn("shield_alarm", one._take_notes())


class Campaigns(unittest.TestCase):
    def test_conformance(self):
        stats, failures, first = conformance.work((5, 30000, CERT))
        self.assertGreaterEqual(stats["drone_ticks"], 30000)
        self.assertGreater(stats["holding"], 0)
        self.assertGreater(stats["braking"], 0)
        self.assertFalse(any(failures.values()), first)

    def test_hostile_flights(self):
        bare_touched = 0
        for claim, count in ((1, 7), (2, 5), (3, 1)):
            for k in range(count):
                s = attack.setup(100 * claim + k, claim, k)
                real = attack.hostile_flight(s, Shield, CERT)
                self.assertFalse(real["touched"], s)
                self.assertFalse(real["alarms"], s)
                bare_touched += attack.hostile_flight(s, None, CERT)["touched"]
        self.assertGreaterEqual(bare_touched, 11)

    def test_every_damaged_shield_is_caught(self):
        self.assertGreaterEqual(len(broken.SHIELDS), 6)
        for name in broken.SHIELDS:
            row = attack.caught((name, 1, 20, CERT))
            self.assertTrue(row["caught"], row)
            self.assertFalse(row["real_touched"], row)

    def test_price(self):
        self.assertLessEqual(price.first_braking(CERT, "exact")["new"]["first_braking"], 6.0)
        self.assertGreaterEqual(min(price.top_speeds(CERT).values()), 7.5)
        self.assertTrue(price.corridor(CERT, 5.0, "random", 1)["flew"])

    def test_search(self):
        found = hunt.island((7, 30, CERT, None, True))
        self.assertIsNone(found["found"])
        self.assertEqual((found["flights"], found["alarm_flights"]), (30, 0))


if __name__ == "__main__":
    unittest.main()
