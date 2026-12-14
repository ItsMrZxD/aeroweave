"""Teams, protected zones and the team-aware runner (docs/p4-spec.md, P4a)."""

import json
import math
import pathlib
import sys
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "python"))
sys.path.insert(0, str(ROOT / "examples"))

from aeroweave import (DRONE_ACTIVE, EV_TAG, EV_ZONE_BREACH, CurvedApproach, Passerby,
                       ScenarioError, ScriptedPath, StraightApproach, TeamRunner,
                       Zone, load_scenario, roles_of, validate_scenario, zones_of)
from aeroweave.teams import capture_radius_of
from defense_hello import flights

HELLO = ROOT / "scenarios" / "defense" / "hello.json"


def hello():
    return load_scenario(HELLO)


def basic_runner(**more):
    controllers = {"defender": lambda: ScriptedPath([(50.0, 15.0, 5.0)]),
                   "intruder": StraightApproach, "traffic": Passerby}
    controllers.update(more)
    return TeamRunner(controllers)


class TestZones(unittest.TestCase):
    def test_disc(self):
        zone = Zone("a", "disc", 10, 20, 2, 8, r=5)
        self.assertTrue(zone.contains(10, 20, 5))
        self.assertTrue(zone.contains(15, 20, 5))        # the edge is inside
        self.assertFalse(zone.contains(15.01, 20, 5))
        self.assertFalse(zone.contains(14, 24, 5))       # inside the box around it only
        self.assertEqual(zone.centre, (10, 20, 5))

    def test_box(self):
        zone = Zone("b", "box", 10, 20, 0, 10, w=4, h=6)
        self.assertTrue(zone.contains(10, 20, 0))
        self.assertTrue(zone.contains(14, 26, 10))
        self.assertFalse(zone.contains(9.9, 23, 5))
        self.assertFalse(zone.contains(12, 26.1, 5))
        self.assertEqual(zone.centre, (12, 23, 5))

    def test_height_band(self):
        zone = Zone("c", "disc", 0, 0, 3, 9, r=5)
        self.assertFalse(zone.contains(0, 0, 2.9))
        self.assertFalse(zone.contains(0, 0, 9.1))
        self.assertTrue(zone.contains(0, 0, 3))
        self.assertTrue(zone.contains(0, 0))             # 2D: the ground plan only

    def test_of_a_scenario(self):
        scenario = hello()
        del scenario["zones"][0]["z1"]
        self.assertEqual(zones_of(scenario)[0].z1, 30)   # up to the ceiling
        self.assertEqual(roles_of(scenario), {0: "defender", 1: "intruder", 2: "traffic"})

    def test_capture_radius(self):
        scenario = hello()
        self.assertEqual(capture_radius_of(scenario, 0), 2.0)
        del scenario["capture_radius"]
        self.assertEqual(capture_radius_of(scenario, 0), 2.0)
        scenario["drone_types"]["quad"]["capture_radius"] = 3.5
        self.assertEqual(capture_radius_of(scenario, 0), 3.5)
        scenario["capture_radius"] = 1.25
        self.assertEqual(capture_radius_of(scenario, 0), 1.25)


class TestSchema(unittest.TestCase):
    def bad(self, change):
        scenario = hello()
        change(scenario)
        with self.assertRaises(ScenarioError):
            validate_scenario(scenario)

    def test_new_keys_are_accepted(self):
        validate_scenario(hello())
        scenario = hello()
        scenario["zones"].append({"id": 2, "shape": "box", "x": 1, "y": 1, "w": 2, "h": 2})
        validate_scenario(scenario)

    def test_bad_values(self):
        self.bad(lambda s: s["drones"][0].update(team="friend"))
        self.bad(lambda s: s["teams"].update(other={}))
        self.bad(lambda s: s["zones"][0].update(shape="ball"))
        self.bad(lambda s: s["zones"][0].pop("r"))
        self.bad(lambda s: s["zones"][0].pop("id"))
        self.bad(lambda s: s["zones"][0].update(w=3))
        self.bad(lambda s: s["zones"][0].update(z1=0))
        self.bad(lambda s: s["zones"].append(dict(s["zones"][0])))
        self.bad(lambda s: s.update(capture_radius=0))

    def test_old_scenarios_are_unaffected(self):
        paths = [*(ROOT / "scenarios").glob("*.json"),
                 *(ROOT / "scenarios" / "3d").glob("*.json")]
        self.assertTrue(paths)
        for path in paths:
            if path.name == "sawmill.json":              # needs a local world file
                continue
            scenario = load_scenario(path)
            self.assertEqual(zones_of(scenario), (), path.name)
            self.assertEqual(set(roles_of(scenario).values()) - {None}, set(), path.name)


class Recording(ScriptedPath):
    """Stays put and keeps what reset() was told."""

    seen = {}

    def build(self, drone_id, info):
        self.seen[drone_id] = info["scenario"]
        return [self.home]


class TestRoles(unittest.TestCase):
    def test_a_controller_per_role_and_per_drone(self):
        made = []

        def factory(label, cls):
            def make():
                made.append(label)
                return cls()
            return make

        scenario = hello()
        scenario["time_limit"] = 0.1
        TeamRunner({"defender": factory("defender", Recording),
                    "intruder": factory("intruder", StraightApproach),
                    "traffic": factory("traffic", Passerby),
                    2: factory("drone 2", Passerby)}).run(scenario, record=False)
        self.assertEqual(made, ["defender", "intruder", "drone 2"])

    def test_a_defender_is_not_told_who_else_flies(self):
        Recording.seen = {}
        scenario = hello()
        scenario["time_limit"] = 0.1
        basic_runner(defender=Recording, intruder=Recording).run(scenario, record=False)
        self.assertEqual([d["id"] for d in Recording.seen[0]["drones"]], [0])
        self.assertEqual(Recording.seen[0]["mission"]["waypoints"], [])
        self.assertEqual(len(Recording.seen[0]["zones"]), 1)
        self.assertEqual(len(Recording.seen[1]["drones"]), 3)

    def test_mistakes(self):
        with self.assertRaises(ValueError):
            TeamRunner({"attacker": StraightApproach})
        with self.assertRaises(ValueError):
            TeamRunner({"intruder": StraightApproach}).run(hello(), record=False)
        with self.assertRaises(ValueError):
            TeamRunner({9: Passerby}).run(hello(), record=False)
        scenario = hello()
        del scenario["drone_types"]["quad"]["battery"]
        with self.assertRaises(ScenarioError):
            basic_runner().run(scenario, record=False)


class TestOutcomes(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(cls.temp.cleanup)
        folder = pathlib.Path(cls.temp.name)
        cls.first = flights(HELLO, 0, folder / "a")
        cls.again = flights(HELLO, 0, folder / "b")

    def lines(self, result, name):
        text = (result.run.path / name).read_text(encoding="utf-8")
        return [json.loads(line) for line in text.splitlines()]

    def test_breach(self):
        result = self.first["idle"]
        self.assertEqual(result.got_through, (1,))
        self.assertEqual(result.tagged, {})
        self.assertEqual([(e.type, e.drone_id) for e in result.events],
                         [(EV_ZONE_BREACH, 1)])
        self.assertEqual(result.events[0].name, "zone_breach")
        self.assertEqual(result.run.metrics["hooks"]["defense"]["got_through"], [1])

    def test_tag(self):
        result = self.first["intercept"]
        self.assertEqual(result.got_through, ())
        self.assertEqual(result.tagged, {1: 0})
        event, = result.events
        self.assertEqual((event.type, event.drone_id, event.other_id), (EV_TAG, 1, 0))
        self.assertLessEqual(event.value, 2.0)
        self.assertEqual(result.run.metrics["collisions"], 0)

    def test_a_tagged_intruder_stops(self):
        result = self.first["intercept"]
        t = result.events[0].time
        after = [row for frame in self.lines(result, "frames.jsonl")
                 if frame["t"] > t + 0.05 for row in frame["truth"] if row[0] == 1]
        self.assertTrue(after)
        self.assertNotIn(DRONE_ACTIVE, {row[1] for row in after})
        self.assertEqual(len({tuple(row[2:5]) for row in after}), 1)

    def test_events_file(self):
        for result, kind in ((self.first["idle"], "zone_breach"),
                             (self.first["intercept"], "tag")):
            events = self.lines(result, "events.jsonl")
            self.assertEqual([e["type"] for e in events
                              if e["type"] in ("zone_breach", "tag")], [kind])
            times = [e["t"] for e in events]
            self.assertEqual(times, sorted(times))

    def test_same_seed_same_bytes(self):
        for name in ("idle", "intercept"):
            a, b = self.first[name], self.again[name]
            self.assertEqual(a.events, b.events)
            for file in ("frames.jsonl", "events.jsonl"):
                self.assertEqual((a.run.path / file).read_bytes(),
                                 (b.run.path / file).read_bytes(), f"{name} {file}")


class TestScripts(unittest.TestCase):
    def test_several_from_three_sides_one_after_another(self):
        scenario = hello()
        scenario["time_limit"] = 30
        scenario["drones"] = [
            {"id": 0, "type": "quad", "team": "defender", "x": 75, "y": 55, "z": 5.0},
            {"id": 1, "type": "quad", "team": "intruder", "x": 25, "y": 30, "z": 8.0},
            {"id": 2, "type": "quad", "team": "intruder", "x": 65, "y": 56, "z": 8.0},
            {"id": 3, "type": "quad", "team": "intruder", "x": 65, "y": 4, "z": 8.0}]
        del scenario["mission"]
        starts = {1: 0.0, 2: 4.0, 3: 8.0}
        result = TeamRunner({
            "defender": lambda: ScriptedPath([(75.0, 55.0, 5.0)]),
            "intruder": lambda: StraightApproach(start=starts),
            3: lambda: CurvedApproach(start=starts, bend=8.0),
        }).run(scenario, record=False)
        self.assertEqual(result.got_through, (1, 2, 3))
        times = {e.drone_id: e.time for e in result.events}
        # 1 flies 32 m to the edge, 2 and 3 only 18 m or so, but they set off later.
        for i in (2, 3):
            self.assertGreater(times[i], starts[i] + 3.0)
        self.assertLess(times[2], times[3])

    def test_box_zone(self):
        scenario = hello()
        scenario["zones"] = [{"id": "yard", "shape": "box", "x": 55, "y": 22,
                              "w": 16, "h": 16, "z1": 15}]
        result = basic_runner().run(scenario, record=False)
        self.assertEqual(result.got_through, (1,))

    def test_under_the_zone_is_not_in_it(self):
        scenario = hello()
        scenario["zones"][0].update(z0=20, z1=30)
        result = basic_runner(
            intruder=lambda: ScriptedPath([(65.0, 30.0, 8.0)])).run(scenario, record=False)
        self.assertEqual(result.events, ())

    def test_traffic_may_not_enter_a_zone(self):
        result = basic_runner(
            traffic=lambda: Passerby([(65.0, 30.0, 8.0)])).run(hello(), record=False)
        self.assertEqual(result.run.verdict, "error")
        self.assertIn("protected zone", result.run.error)

    def test_curve_bends(self):
        scenario = hello()
        controller = CurvedApproach(bend=10.0)
        controller.reset(1, {"scenario": scenario, "control_dt": 0.02})
        self.assertEqual(controller.path[-1], zones_of(scenario)[0].centre)
        widest = max(controller.path, key=lambda p: abs(p[1] - 30.0))
        self.assertTrue(math.isclose(widest[1] - 30.0, 5.0, abs_tol=0.2))


class TestKamikaze(unittest.TestCase):
    """intercept="kamikaze": the intercepting defender is spent too (P4/BYOA follow-up)."""

    def _run(self, mode):
        scenario = hello()
        if mode is not None:
            scenario["intercept"] = mode
        from defense_hello import INTERCEPT
        return TeamRunner({
            "defender": lambda: ScriptedPath([INTERCEPT], speed=8.0),
            "intruder": StraightApproach, "traffic": Passerby,
        }).run(scenario, 0, record=False)

    def test_capture_keeps_the_defender(self):
        result = self._run("capture")
        self.assertEqual(result.tagged, {1: 0})
        self.assertEqual(result.run.metrics["hooks"]["defense"]["spent_defenders"], [])
        self.assertNotEqual(result.run.verdict, "error")      # no on_lost crash

    def test_kamikaze_spends_the_defender(self):
        result = self._run("kamikaze")
        # Same tag, but now the defender that made it is spent too (both set down),
        # and the brain handles the loss without a controller error (the on_lost fix).
        self.assertEqual(result.tagged, {1: 0})
        self.assertEqual(result.run.metrics["hooks"]["defense"]["spent_defenders"], [0])
        self.assertNotEqual(result.run.verdict, "error")

    def test_default_is_capture(self):
        self.assertEqual(self._run(None).run.metrics["hooks"]["defense"]["spent_defenders"], [])


if __name__ == "__main__":
    unittest.main()
