"""Tests of Phase 3. Only practice seeds (90001 up) are flown.

    python -m unittest discover -s v3/phase3
"""

import json
import math
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace as Bag

sys.path.insert(0, str(Path(__file__).resolve().parent))

import page  # noqa: E402
import rules  # noqa: E402
import search  # noqa: E402
import traffic  # noqa: E402
from rules import KNOWN, Ruled, book_id, book_of  # noqa: E402

from aeroweave import Command  # noqa: E402


def near(dx, dy, dz, dvx=0.0, dvy=0.0, dvz=0.0, heading=0.0, other=1):
    return Bag(other_id=other, dx=dx, dy=dy, dz=dz, dvx=dvx, dvy=dvy, dvz=dvz, heading=heading)


class East:
    """A mind that flies east at 5 m/s."""

    def reset(self, drone_id, info):
        pass

    def step(self, obs):
        return Command.velocity(5.0, 0.0, 0.0)


def pilot(*names, obeys=True, ceiling=60.0, goal=(200.0, 100.0)):
    p = Ruled(lambda i: East(), tuple(KNOWN[n] for n in names), lambda i: obeys)
    p.reset(0, {"scenario": {"drones": [{"id": 0, "x": 0.0, "y": 100.0}],
                             "world": {"ceiling": ceiling}},
                "waypoints": [(*goal, 2.0)], "drone_type": {"max_speed": 5.0}})
    return p


def seen(*neighbours, altitude=20.0, y=100.0, x=50.0):
    return Bag(x=x, y=y, z=altitude, altitude=altitude, has_altitude=True, vx=5.0, vy=0.0, vz=0.0,
               heading=0.0, neighbours=neighbours)


# From ahead, a little higher and to the left; 1 s to the meeting.
AHEAD = near(10.0, 0.5, 1.0, dvx=-10.0, heading=math.pi)


class TestRules(unittest.TestCase):
    def does(self, name, *who, **k):
        c = pilot(name, **{a: k.pop(a) for a in ("obeys", "ceiling") if a in k}).step(seen(*who, **k))
        return round(c.a, 3), round(c.b, 3), round(c.c, 3)

    def test_every_rule_has_one_id_and_one_sentence(self):
        every = rules.all_rules()
        self.assertEqual(len({r.id for r in every}), len(every))
        self.assertEqual(len({rules.sentence(r) for r in every}), len(every))
        self.assertEqual(book_of(book_id(every[:4])), tuple(every[:4]))
        self.assertEqual(book_of("none"), ())

    def test_actions(self):
        self.assertEqual(self.does("2s-any-lower-descend", AHEAD), (5, 0, -2))
        self.assertEqual(self.does("2s-any-higher-climb", AHEAD), (5, 0, 0))    # it is lower
        self.assertEqual(self.does("2s-any-lower-slow", AHEAD), (2, 0, 0))
        self.assertEqual(self.does("2s-any-lower-stop", AHEAD), (0, 0, 0))
        right = self.does("2s-any-both-turn-right", AHEAD)
        self.assertLess(right[1], 0.0)
        self.assertAlmostEqual(math.hypot(*right[:2]), 5.0, 2)
        self.assertGreater(self.does("2s-any-both-turn-left", AHEAD)[1], 0.0)
        self.assertEqual(self.does("2s-any-both-shift-right", AHEAD), (5, -1.5, 0))

    def test_when(self):
        late = near(30.0, 0.5, 1.0, dvx=-10.0, heading=math.pi)                 # 3 s away
        self.assertEqual(self.does("2s-any-both-stop", late), (5, 0, 0))
        self.assertEqual(self.does("4s-any-both-stop", late), (0, 0, 0))
        self.assertEqual(self.does("2s-side-both-stop", AHEAD), (5, 0, 0))
        self.assertEqual(self.does("2s-head-on-both-stop", AHEAD), (0, 0, 0))
        behind = near(4.0, 0.0, 0.5, dvx=-3.0)                                  # slower, same way
        self.assertEqual(self.does("2s-overtaking-faster-stop", behind), (0, 0, 0))
        self.assertEqual(self.does("2s-overtaking-slower-stop", behind), (5, 0, 0))
        above = near(0.5, 0.0, 2.0)
        self.assertEqual(self.does("stack-lower-slow", above), (2, 0, 0))
        self.assertEqual(self.does("stack-higher-slow", above), (5, 0, 0))
        four = [near(8.0, k, 0.0, other=k) for k in range(1, 5)]
        self.assertEqual(self.does("crowd-both-slow", *four), (2, 0, 0))
        self.assertEqual(self.does("crowd-both-slow", *four[:3]), (5, 0, 0))

    def test_no_room(self):
        self.assertEqual(self.does("2s-any-lower-descend", AHEAD, altitude=1.5), (5, 0, 2))
        self.assertEqual(self.does("2s-any-lower-descend", AHEAD, altitude=1.5, ceiling=3.0), (2, 0, 0))
        below = near(10.0, 0.5, -1.0, dvx=-10.0, heading=math.pi)
        self.assertEqual(self.does("2s-any-higher-climb", below, altitude=10.5, ceiling=12.0), (5, 0, -2))

    def test_always(self):
        self.assertEqual(self.does("always-both-limit"), (3.5, 0, 0))
        self.assertEqual(self.does("always-both-shift-right"), (5, -1.5, 0))
        self.assertEqual(self.does("always-both-shift-right", y=98.5), (5, 0, 0))
        self.assertAlmostEqual(self.does("always-both-shift-right", y=98.5, x=199.0)[1], 1.5)
        self.assertEqual(self.does("always-both-bands", altitude=6.0), (5, 0, 0))   # east: 3 to 9 m
        self.assertEqual(self.does("always-both-bands", altitude=20.0), (5, 0, -2))

    def test_the_first_rule_that_applies_acts(self):
        c = pilot("2s-any-higher-climb", "2s-any-both-slow", "2s-any-both-stop").step(seen(AHEAD))
        self.assertEqual(c.a, 2.0)

    def test_some_ignore_everything(self):
        self.assertEqual(self.does("2s-any-both-stop", AHEAD, obeys=False), (5, 0, 0))


class TestTraffic(unittest.TestCase):
    def test_same_seed_same_flight_and_shared_traffic(self):
        one = traffic.fly("streets", 90001, 3)
        self.assertEqual(one, traffic.fly("streets", 90001, 3))
        ruled = traffic.fly("streets", 90001, 3, rules.PHASE0)
        for key in ("minds", "ignore", "faulty"):
            self.assertEqual(one[key], ruled[key])
        self.assertEqual((len(one["ignore"]), len(one["faulty"])), (2, 2))

    def test_starts_are_free(self):
        for place in (*traffic.DISCOVERY, *traffic.LOCKED):
            for seed in range(90001, 90021):
                for level in range(len(traffic.LADDER)):
                    scenario, minds, ignore, _ = traffic.make_world(place, seed, level)
                    self.assertEqual(len(minds), traffic.DRONES)
                    for o in scenario["obstacles"]:
                        if o["type"] != "rect":
                            continue
                        for d in (*scenario["drones"], *scenario["mission"]["waypoints"]):
                            inside = (o["x"] - 0.5 < d["x"] < o["x"] + o["w"] + 0.5
                                      and o["y"] - 0.5 < d["y"] < o["y"] + o["h"] + 0.5)
                            self.assertFalse(inside, (place, seed, level, d))
            for seed in traffic.EXAM_SEEDS.get(place, ()):  # only built, not flown
                for level in range(len(traffic.LADDER)):
                    traffic.make_world(place, seed, level)
            few = traffic.make_world(place, 90001, 0, 2)[2]
            self.assertLess(few, traffic.make_world(place, 90001, 0, 8)[2])

    def test_locks(self):
        for place, seed, book, final in (("corridor", 31001, (), False), ("roundabout", 5, (), False),
                                         ("corridor", 90001, rules.PHASE0, False),
                                         ("corridor", 90001, (), True)):
            with self.assertRaises(traffic.LockedAway):
                traffic.fly(place, seed, 3, book, final=final)
        self.assertNotIn("p", {m[0] for m in traffic.make_world("open", 1, 3)[1]})
        for place in traffic.LOCKED:
            traffic.fly(place, 90001, 0)            # it runs; nobody looks at how it went

    def test_a_place_has_its_own_seeds(self):
        self.assertFalse(set(traffic.EXAM_SEEDS["corridor"]) & set(traffic.EXAM_SEEDS["roundabout"]))
        first = sorted(search.FIRST.values())
        self.assertLess(first[-1] + 5000, 30001)


def made_up(fails, trip=10.0, n=40):
    """n flights with `fails` failures each, of which some belong to the locked minds."""
    fate = "c" * fails + "a" * (traffic.DRONES - fails)
    return [{"fate": fate, "times": [None if f == "c" else trip for f in fate],
             "minds": list("pdsos" * 3 + "s"), "ignore": [2, 3], "faulty": [0, 1]}] * n


class TestSearch(unittest.TestCase):
    def test_verdict(self):
        good = {"none": made_up(8), "rulebook": made_up(2), "random": made_up(3),
                "keep right": made_up(4), "phase 0 rule": made_up(3), "orca for all": made_up(1),
                "without x": made_up(3)}
        self.assertTrue(search.judge(good, "x+y")["passed"])
        for change, mark in (({"none": made_up(3)}, "a"), ({"keep right": made_up(2)}, "b"),
                             ({"random": made_up(1)}, "c"), ({"rulebook": made_up(2, 12.0)}, "d"),
                             ({"without x": made_up(1)}, "f")):
            verdict = search.judge({**good, **change}, "x+y")
            self.assertFalse(verdict["marks"][mark], mark)
            self.assertFalse(verdict["passed"])
        half = {**good, "rulebook": made_up(1, n=20) + made_up(9, n=20)}
        self.assertFalse(search.judge(half, "x+y")["marks"]["g"])

    def test_a_stopped_search_carries_on(self):
        with tempfile.TemporaryDirectory() as folder:
            store = Path(folder) / "f.jsonl"
            wanted = [("none", "low", s, 3, {}) for s in range(90001, 90004)]
            whole = search.Flights(1, store).fly("test", wanted)
            lines = store.read_text(encoding="utf-8").splitlines()
            store.write_text(lines[0] + "\n" + lines[1][:30], encoding="utf-8")
            again = search.Flights(1, store)
            self.assertEqual(len(again.done), 1)
            again.store = Path(folder) / "g.jsonl"
            self.assertEqual(again.fly("test", wanted), json.loads(json.dumps(whole)))

    def test_exam_needs_the_word_and_the_freeze(self):
        with self.assertRaises(search.Refused):
            search.exam(None, False)

    def test_random_books(self):
        books = search.random_books(50)
        self.assertEqual(books, search.random_books(50))
        self.assertEqual(len(set(books)), 50)
        self.assertEqual({b.count("+") + 1 for b in books}, {1, 2, 3, 4, 5})


class TestProvenSection(unittest.TestCase):
    def section(self, two, three, four=True):
        stage = {"limits": {"wind_m_s": 1.0, "position_m": 0.7072}, "engine_ticks": 5_000_000,
                 "hostile": {"flights": 3300, "touched": 0, "bare_touched": 3000},
                 "first_braking_m": 8.6}
        way = {"flights": 10, "touched": 1, "alarm_flights": 9, "median_first_alarm_s": 0.1}
        return " ".join(page.proven({
            "model2": {**stage, "proven": two}, "model3": {**stage, "proven": three},
            "model4": {"ways": {"watchman": way, "no watchman": way, "no shield": way},
                       "bodies": 4, "nominal_place_worst_m": 5.6} if four else None,
            "blocked": {"straight": [29, 40], "keeping right": [0, 40]}}, 3))

    def test_the_word_proven_needs_the_marks(self):
        for two, three in ((False, False), (True, False), (False, True), (True, True)):
            text = self.section(two, three)
            self.assertEqual("model 2: the method is proven, the program is tested." in text, two)
            self.assertEqual("model 3: the method is proven, the program is tested." in text, three)
            self.assertIn("model 4: tested, not proven.", text)
            self.assertIn("3 rules above are tested, not proven", text)
        text = self.section(False, False, four=False)
        self.assertEqual(text.count("proven"), 2)       # the heading, and "not proven"
        self.assertNotIn("model 4", text)

    def test_crowding_says_when_it_was_flown(self):
        level = lambda k, none, book: {"level": k, "starts": {"a": 5.0, "b": 2.5},  # noqa: E731
                                       "failed": {"none": none, "rulebook": book},
                                       "fewer": 1 - book / none}
        text = " ".join(page.crowding({"exam_level": 1, "drones": 6400,
                                       "levels": [level(0, 100, 50), level(1, 200, 50)]}))
        self.assertIn("50 % to 75 % fewer", text)
        self.assertIn("after the exam", text)

    def test_plain_text(self):
        text = self.section(True, True)
        self.assertNotIn("\u2014", text)
        self.assertNotIn("certifi", text.lower())
        self.assertIn("at most 0.70 m", text)          # rounded down
        self.assertIn("29 of 40", text)


if __name__ == "__main__":
    unittest.main()
