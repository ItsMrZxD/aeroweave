"""M4: new observation fields, hooks, the ground link, metrics, coverage, the new
scenarios and examples (no DLL), then the real engine (build it first: build.ps1)."""

import ctypes
import hashlib
import json
import math
import pathlib
import sys
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
for folder in ("python", "examples", "tests"):
    sys.path.insert(0, str(ROOT / folder))

from aeroweave import (DRONE_ACTIVE, DRONE_LANDED, EV_DRONE_LOST, EV_FAULT, EV_FAULT_END,
                       FAULT_CODES, FAULT_NAMES, LOST_BATTERY, OBS_HEADING, OBS_POSITION,
                       CEngine, Command, DroneController, EngineError, Envelope, Event,
                       FleetController, Obs, State, ToyEngine, cengine, load_scenario,
                       run)
from aeroweave.metrics import Coverage, GroundLink, LinkOutcomes
from aeroweave.runner import _Radio
from consensus import AgreementTime, HeadingConsensus, consensus_scenario, spread
from area_coverage import LloydCoverage, cell_centre, disk
from fake_engine import FakeEngine
from fleet_ground import Flights, GroundAssigner
from flocking import Flocking
from go_to_waypoint import GoToWaypoint
from stress_test import RadioOrca, conditions, table
from wall_follow import WallFollow

SCENARIOS = ROOT / "scenarios"
NEW = ("windy-crossing", "faults-flock", "coverage-8", "ground-fleet", "range-maze")
EAST = Command.velocity(10, 0)


def scenario(drones=((10, 10), (10, 20)), kind=None, **changes):
    """Drones at these places, 10 Hz, 2 s."""
    base = {
        "format": 1, "name": "m4", "world": {"width": 100, "height": 100},
        "control_hz": 10, "time_limit": 2,
        "drone_types": {"quad": kind or {"max_speed": 10, "max_accel": 100}},
        "drones": [{"id": i, "type": "quad", "x": x, "y": y}
                   for i, (x, y) in enumerate(drones)],
    }
    base.update(changes)
    return base


GROUND = {"x": 0, "y": 0, "range": 150, "loss": 0.0, "delay": 0.1}


class East(DroneController):
    def step(self, obs):
        return EAST


class Base(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.runs = pathlib.Path(temp.name) / "runs"

    def run_it(self, sc, controller=East, engine=None, seed=0, **kw):
        return run(sc, controller, seed, engine=engine or FakeEngine(),
                   runs_dir=self.runs, **kw)

    @staticmethod
    def lines(result, filename):
        text = (result.path / filename).read_text(encoding="utf-8")
        return [json.loads(line) for line in text.splitlines()]


class TestTypes(unittest.TestCase):
    def test_obs_defaults_and_fresh(self):
        obs = Obs(0, OBS_POSITION | OBS_HEADING, 1, 2, 0, 0, 0, 1)
        self.assertEqual(obs.fresh, {"position", "heading"})
        self.assertEqual((obs.ranges, obs.age), ((), 0.0))
        self.assertEqual(Obs(0, 0xF, 1, 2, 0, 0, 0, 1).fresh,
                         {"position", "velocity", "heading", "battery"})

    def test_fault_names(self):
        self.assertEqual(sorted(FAULT_NAMES), list(range(1, 14)))
        self.assertEqual(FAULT_CODES["battery_drain"], 10)
        self.assertEqual((FAULT_CODES["gps_jump"], FAULT_CODES["range_burst"]), (11, 12))

    def test_event_names(self):
        self.assertEqual(Event(0, EV_FAULT_END, 0, -1, 1).name, "fault_end")

    def test_struct_sizes(self):
        # As in aeroweave.h on a 64-bit build.
        self.assertEqual(cengine.API_VERSION, 11)
        sizes = {cengine._Range: 24, cengine._Fault: 32, cengine._GroundObs: 64}
        for struct_type, size in sizes.items():
            self.assertEqual(ctypes.sizeof(struct_type), size, struct_type.__name__)


class TestRecording(Base):
    def test_battery_column_only_with_a_battery(self):
        plain = self.run_it(scenario())
        self.assertEqual(len(self.lines(plain, "frames.jsonl")[0]["truth"][0]), 7)
        self.assertEqual(plain.metrics["battery_min"], 1.0)
        kind = {"max_speed": 10, "battery": {"hover_drain": 0.6}}
        result = self.run_it(scenario(kind=kind))
        frames = self.lines(result, "frames.jsonl")
        self.assertEqual(frames[0]["truth"][0][7], 1.0)
        self.assertAlmostEqual(frames[1]["truth"][0][7], 0.94)
        m = result.metrics
        self.assertEqual(m["drones_lost_by"], {"crash": 0, "battery": 2, "failure": 0})
        self.assertEqual((m["battery_min"], m["drones_lost"]), (0.0, 2))
        lost = [e for e in self.lines(result, "events.jsonl") if e["type"] == "drone_lost"]
        self.assertEqual([(e["reason"], e["value"]) for e in lost],
                         [("battery", LOST_BATTERY)] * 2)
        self.assertEqual(frames[-1]["truth"][0][1], DRONE_LANDED)

    def test_record_ranges_is_what_the_controller_saw(self):
        kind = {"max_speed": 10, "sensors": {"range": {"beams": 3, "max_range": 9}}}
        seen = []

        class Look(East):
            def step(self, obs):
                seen.append(obs.ranges)
                return EAST

        sc = scenario(((10, 10),), kind=kind, time_limit=0.3)
        frames = self.lines(self.run_it(sc, Look, record_ranges=True), "frames.jsonl")
        self.assertEqual(seen[0], (9, None, 9))
        self.assertEqual(frames[0]["ranges"], [])
        self.assertEqual(frames[1]["ranges"], [[0, 9, -1, 9]])
        plain = self.lines(self.run_it(sc, Look), "frames.jsonl")
        self.assertNotIn("ranges", plain[1])

    def test_no_new_metrics_blocks_without_their_features(self):
        m = self.run_it(scenario()).metrics
        self.assertEqual((m["faults"], m["messages_lost"]), ({}, 0))
        for key in ("ground_link", "coverage", "coverage_time_90", "hooks"):
            self.assertNotIn(key, m)


class Injector:
    """Breaks drone 0 at 0.3 s, drone 1 for 0.2 s at 0.5 s."""

    def reset(self, info):
        self.info, self.times, self.events, self.done = info, [], [], set()

    def before_step(self, t, world_view):
        self.times.append(t)
        for when, fault, drone, duration in ((0.3, "drone_failure", 0, 0),
                                             (0.5, "gps_dropout", 1, 0.2)):
            if t >= when - 1e-9 and fault not in self.done:
                self.done.add(fault)
                world_view.inject(fault, drone, duration)

    def after_step(self, t, truth, events):
        self.events += events
        return {"last_time": t, "flying": sum(s.status == DRONE_ACTIVE for s in truth)}

    def metrics(self):
        return {"injected": len(self.done)}


class TestHooks(Base):
    def test_inject_from_a_hook(self):
        hook = Injector()
        result = self.run_it(scenario(), hooks=[hook], seed=5)
        self.assertEqual(hook.info["seed"], 5)
        self.assertEqual(list(hook.info["drones"]), [0, 1])
        self.assertEqual(len(hook.times), result.metrics["steps"])
        events = self.lines(result, "events.jsonl")
        self.assertEqual([(e["type"], e["drone"], e.get("fault"), e.get("reason"))
                          for e in events if e["type"] != "end"],
                         [("fault", 0, "drone_failure", None),
                          ("drone_lost", 0, None, "failure"),
                          ("fault", 1, "gps_dropout", None),
                          ("fault_end", 1, "gps_dropout", None)])
        m = result.metrics
        self.assertEqual(m["faults"], {"drone_failure": 1, "gps_dropout": 1})
        self.assertEqual(m["drones_lost_by"]["failure"], 1)
        self.assertEqual(m["hooks"], {"Injector": {"last_time": 2.0, "flying": 1,
                                                   "injected": 2}})
        self.assertEqual([e.type for e in hook.events if e.type == EV_FAULT],
                         [EV_FAULT, EV_FAULT])
        saved = json.loads((result.path / "metrics.json").read_text(encoding="utf-8"))
        self.assertEqual(saved, m)

    def test_hooks_with_few_methods_and_the_same_name(self):
        class Nothing:
            pass

        class Count:
            name = "count"

            def metrics(self):
                return {"n": 1}

        m = self.run_it(scenario(), hooks=[Count(), Count(), Nothing()]).metrics
        self.assertEqual(m["hooks"], {"count": {"n": 1}, "count_2": {"n": 1},
                                      "Nothing": {}})

    def test_bad_hook_return(self):
        class Wrong:
            def after_step(self, t, truth, events):
                return 5

        with self.assertRaisesRegex(TypeError, "must return a dict"):
            self.run_it(scenario(), hooks=[Wrong()])

    def test_toy_engine_has_no_faults(self):
        engine = ToyEngine()
        with self.assertRaisesRegex(EngineError, "no faults"):
            self.run_it(scenario(), engine=engine, hooks=[Injector()])


class Ground(FleetController):
    def reset(self, info):
        self.seen = []

    def step(self, fleet_obs):
        self.seen.append(fleet_obs)
        return {i: EAST for i in fleet_obs}


class TestGroundLink(Base):
    def test_fleet_uses_the_link(self):
        engine, fleet = FakeEngine(lag=2, deaf=[1]), Ground()
        result = self.run_it(scenario(((10, 10), (10, 20), (10, 30)), ground=GROUND),
                             fleet, engine)
        world = engine.worlds[0]
        self.assertEqual(world.ground_steps, result.metrics["steps"])
        # Nothing has arrived at first; drone 1 is never heard.
        self.assertEqual(fleet.seen[0], {})
        self.assertEqual(fleet.seen[1], {})
        self.assertEqual(list(fleet.seen[2]), [0, 2])
        first = fleet.seen[2][0]
        self.assertAlmostEqual(first.age, 0.2)
        self.assertEqual((first.x, first.neighbours, first.messages), (10.0, (), ()))
        link = result.metrics["ground_link"]
        # 21 senses, 3 drones. Drone 1 is out of range, known at once, each time;
        # the others' last two senses are still on their way when the run ends.
        self.assertAlmostEqual(link["downlink_delivery_rate"], 38 / 59)
        self.assertAlmostEqual(link["uplink_delivery_rate"], 1.0)
        self.assertEqual(link["uplink_sent"], 36)
        self.assertAlmostEqual(link["mean_obs_age"], 0.2)

    def test_drone_controllers_do_not(self):
        engine = FakeEngine()
        result = self.run_it(scenario(ground=GROUND), East, engine)
        self.assertEqual(engine.worlds[0].ground_steps, 0)
        self.assertNotIn("ground_link", result.metrics)

    def test_fleet_without_ground_does_not(self):
        engine, fleet = FakeEngine(), Ground()
        self.run_it(scenario(), fleet, engine)
        self.assertEqual(engine.worlds[0].ground_steps, 0)
        self.assertEqual(list(fleet.seen[0]), [0, 1])

    def test_toy_engine_ignores_the_link(self):
        fleet = Ground()
        result = self.run_it(scenario(ground=GROUND), fleet, ToyEngine())
        self.assertEqual(list(fleet.seen[0]), [0, 1])
        self.assertEqual(fleet.seen[0][0].age, 0.0)
        self.assertNotIn("ground_link", result.metrics)

    def test_refused_command_is_a_controller_error(self):
        class Stranger(FleetController):
            def step(self, fleet_obs):
                return {99: EAST}

        result = self.run_it(scenario(ground=GROUND), Stranger())
        self.assertEqual(result.verdict, "error")

    def test_link_counts_and_empty_run(self):
        link, outcomes = GroundLink(0.1, 0.0), LinkOutcomes()
        self.assertEqual(link.metrics(outcomes)["downlink_delivery_rate"], None)
        heard = Obs(0, 1, 0, 0, 0, 0, 0, 1)
        for step in range(5):
            arrived = [(heard, 0.1)] if step in (1, 3) else [(heard, -1.0)]
            link.look([0], arrived)
            link.sent({0: EAST, 1: Command(0)})
        m = link.metrics(outcomes)
        self.assertEqual((m["downlink_sent"], m["uplink_sent"]), (4, 5))
        self.assertAlmostEqual(m["mean_obs_age"], 0.1)
        self.assertIsNone(m["uplink_delivery_rate"])


class TestRadioDelays(Base):
    class World:
        """Delivers message 1 to drone 1 now and to drone 2 a step later."""

        def __init__(self):
            self.queue = [[Envelope(1, 0, 1)], [Envelope(1, 0, 2)]]

        def send(self, envelopes):
            pass

        def received(self):
            return self.queue.pop(0)

    def test_late_receivers_still_get_the_data(self):
        radio = _Radio(self.World(), keep_payloads=True)
        radio.send({0: Command.hold(messages=[(-1, "a"), (-1, "b")])}, {0: True})
        radio.collect()
        radio.collect()
        self.assertEqual(radio.inbox[2][0].data, "a")
        self.assertEqual((radio.sent, radio.delivered, radio.lost), (2, 2, 1))

    def test_unheard_messages_are_counted(self):
        sc = scenario(((10, 10),), time_limit=0.5)

        class Shout(DroneController):
            def step(self, obs):
                return Command.hold(messages=[(-1, 1)])

        m = self.run_it(sc, Shout).metrics
        self.assertEqual((m["messages_sent"], m["messages_lost"]), (5, 5))


class TestCoverage(Base):
    def test_two_cells(self):
        coverage = Coverage({"x": 0, "y": 0, "w": 4, "h": 2}, 2.0, sense_radius=1.0)
        self.assertEqual(coverage.total, 2)

        def at(x, status=DRONE_ACTIVE):
            return [State(0, status, x, 1.0, 0, 0, 0, 0.3, 1)]

        coverage.add(0.0, at(1.0))
        self.assertEqual((coverage.share, coverage.time_90), (0.5, None))
        coverage.add(1.0, at(3.0, status=DRONE_LANDED))       # a wreck sees nothing
        self.assertEqual(coverage.share, 0.5)
        coverage.add(2.0, at(3.0))
        coverage.add(3.0, at(3.0))
        self.assertEqual((coverage.share, coverage.time_90), (1.0, 2.0))

    def test_matches_brute_force(self):
        import random
        rng = random.Random(4)
        area = {"x": 3.5, "y": -2, "w": 21, "h": 13}
        coverage = Coverage(area, 1.7, sense_radius=3.1)
        places = [(rng.uniform(-5, 30), rng.uniform(-8, 15)) for _ in range(25)]
        for t, (x, y) in enumerate(places):
            coverage.add(t, [State(0, DRONE_ACTIVE, x, y, 0, 0, 0, 0.3, 1)])
        covered = sum(any(math.hypot(cx - x, cy - y) <= 3.1 for x, y in places)
                      for cx in coverage._xs for cy in coverage._ys)
        self.assertEqual(coverage.total, 13 * 8)
        self.assertAlmostEqual(coverage.share, covered / coverage.total)

    def test_in_a_run(self):
        mission = {"coverage": {"area": {"x": 9, "y": 9, "w": 6, "h": 2}, "cell": 2.0,
                                "sense_radius": 1.0}}
        sc = scenario(((10, 10),), mission=mission, time_limit=0.5)
        m = self.run_it(sc, record_every=5).metrics      # flies 1 m a step
        self.assertEqual(m["coverage"], 1.0)
        self.assertAlmostEqual(m["coverage_time_90"], 0.3)

    def test_default_radius_and_bad_input(self):
        sc = {"mission": {"coverage": {"area": {"x": 0, "y": 0, "w": 4, "h": 4},
                                       "cell": 2}}}
        self.assertEqual(Coverage.from_scenario(sc).sense_radius, 5.0)
        self.assertIsNone(Coverage.from_scenario({}))
        with self.assertRaisesRegex(ValueError, "coverage"):
            Coverage.from_scenario({"mission": {"coverage": {"cell": 2}}})


class TestScenarios(Base):
    def test_contents(self):
        def read(name):
            return load_scenario(SCENARIOS / f"{name}.json")

        windy = read("windy-crossing")
        self.assertIn("steady", windy["wind"])
        self.assertGreater(windy["drone_types"]["quad"]["sensors"]["position_drift"], 0)
        faults = read("faults-flock")
        self.assertEqual({f["fault"] for f in faults["faults"]},
                         {"gps_dropout", "radio_loss", "drone_failure"})
        self.assertIn("battery", faults["drone_types"]["quad"])
        cover = read("coverage-8")
        self.assertEqual(len(cover["drones"]), 8)
        self.assertEqual(cover["drone_types"]["quad"]["sensors"]["neighbour_range"], 15)
        self.assertEqual(cover["drone_types"]["quad"]["radio"]["range"], 25)
        self.assertTrue(cover["radio_zones"] and cover["mission"]["coverage"])
        ground = read("ground-fleet")
        self.assertEqual(len(ground["drones"]), 6)
        link = ground["ground"]
        far = [w for w in ground["mission"]["waypoints"]
               if math.hypot(w["x"] - link["x"], w["y"] - link["y"]) > link["range"]]
        self.assertEqual(len(far), 3)
        maze = read("range-maze")
        self.assertEqual(maze["drone_types"]["quad"]["sensors"]["range"]["beams"], 16)
        self.assertEqual((len(maze["drones"]), len(maze["mission"]["waypoints"])), (1, 2))

    def test_toy_engine_accepts_the_new_keys(self):
        for name in NEW:
            with ToyEngine().create(load_scenario(SCENARIOS / f"{name}.json")) as world:
                world.step({})
                self.assertEqual(world.ranges(), {}, name)


class TestExamples(Base):
    def test_coverage_on_toy(self):
        result = self.run_it(SCENARIOS / "coverage-8.json", LloydCoverage, ToyEngine(),
                             record_every=500)
        m = result.metrics
        self.assertEqual(m["collisions"], 0)
        self.assertGreater(m["coverage"], 0.9)
        self.assertIsNotNone(m["coverage_time_90"])

    def test_cell_centre(self):
        offsets = disk(2.0, 0.5)
        area = (0, 0, 100, 100)
        x, y = cell_centre(50, 50, [], area, offsets)
        self.assertAlmostEqual(x, 50)
        self.assertAlmostEqual(y, 50)
        # A neighbour to the right pushes the centre left; an edge pushes it inwards.
        self.assertLess(cell_centre(50, 50, [(1.0, 0.0)], area, offsets)[0], 49.6)
        self.assertGreater(cell_centre(0, 50, [], area, offsets)[0], 0.5)
        self.assertIsNone(cell_centre(-10, 50, [], area, offsets))

    def test_fleet_ground_on_toy(self):
        fleet = GroundAssigner()
        result = self.run_it(SCENARIOS / "ground-fleet.json", fleet, ToyEngine(),
                             record_every=500, hooks=[Flights()])
        self.assertEqual(result.verdict, "pass", result.metrics)
        careful = self.run_it(SCENARIOS / "ground-fleet.json", GroundAssigner(True),
                              ToyEngine(), record_every=500, hooks=[Flights()])
        furthest = careful.metrics["hooks"]["Flights"]["drones"]
        self.assertLess(max(d["furthest"] for d in furthest.values()), 63)

    def test_spread(self):
        self.assertAlmostEqual(spread([0.05, -0.05]), 0.1)
        self.assertAlmostEqual(spread([3.1, -3.1]), math.tau - 6.2)
        self.assertAlmostEqual(spread([0, math.pi / 2, math.pi]), math.pi)
        self.assertEqual(spread([1.0]), 0.0)

    def test_consensus_turns_towards_the_others(self):
        controller = HeadingConsensus()
        sc = consensus_scenario()
        controller.reset(0, {"drone_type": sc["drone_types"]["wing"], "control_dt": 0.02})
        from aeroweave import Message
        command = controller.step(Obs(0, 0xF, 0, 0, 0, 0, 0.0, 1,
                                      messages=(Message(1, 1, 1.0),)))
        self.assertAlmostEqual(command.b, 0.5)
        self.assertEqual(command.messages, ((-1, 0.0),))

    def test_wall_follow_steers_round_a_wall(self):
        controller = WallFollow()
        finder = {"beams": 16, "fov": math.tau, "max_range": 20}
        info = {"drone_type": {"radius": 0.3, "max_speed": 2,
                               "sensors": {"range": finder}},
                "waypoints": [(20.0, 5.0, 2.0)]}
        controller.reset(0, info)
        # A wall 1.5 m ahead (x = 1.5), the goal ahead and to the left.
        ranges = []
        for i in range(16):
            angle = -math.pi + (i + 0.5) * math.tau / 16
            ranges.append(min(20.0, 1.5 / math.cos(angle)) if math.cos(angle) > 0.3
                          else 20.0)
        command = controller.step(Obs(0, 0xF, 0.0, 0.0, 0, 0, 0.0, 1,
                                      ranges=tuple(ranges)))
        self.assertEqual(controller.side, 1)
        self.assertGreater(command.b, 0.5)
        self.assertLess(abs(command.a), command.b)
        # With nothing in the way it flies straight at the goal.
        controller.reset(0, info)
        command = controller.step(Obs(0, 0xF, 0.0, 0.0, 0, 0, 0.0, 1,
                                      ranges=(20.0,) * 15 + (None,)))
        self.assertAlmostEqual(math.atan2(command.b, command.a), math.atan2(5, 20))

    def test_stress_conditions(self):
        base = load_scenario(SCENARIOS / "swarm-crossing.json")
        found = conditions(base)
        self.assertNotIn("wind", base)                      # left as it was
        self.assertNotIn("neighbour_miss", base["drone_types"]["quad"]["sensors"])
        self.assertEqual([name for name, _c, _s in found][:6],
                         ["nothing", "wind", "GPS drift", "neighbour miss 30%",
                          "radio loss 70%", "all together"])
        results = [(name, c.__name__,
                    [self.run_it(sc, c, ToyEngine(), record_every=500).metrics])
                   for name, c, sc in found if c is RadioOrca]
        # Perfect radio: ORCA on reports alone still crosses.
        self.assertEqual(results[0][2][0]["collisions"], 0, table(results))
        self.assertIn("RadioOrca", table(results))


class Real(Base):
    """Needs the C++ engine with API version 4."""

    def setUp(self):
        super().setUp()
        self.engine = CEngine()

    def frames_hash(self, sc, controller, seed, **kw):
        result = self.run_it(sc, controller, seed=seed, engine=self.engine, **kw)
        return result, hashlib.sha256(
            (result.path / "frames.jsonl").read_bytes()).hexdigest()


class TestRealM4(Real):
    def test_faults_flock_repeats(self):
        sc = dict(load_scenario(SCENARIOS / "faults-flock.json"), time_limit=15)
        first, one = self.frames_hash(sc, Flocking, 3)
        second, two = self.frames_hash(sc, Flocking, 3)
        _third, other = self.frames_hash(sc, Flocking, 4)
        self.assertEqual(one, two)
        self.assertNotEqual(one, other)
        for filename in ("events.jsonl",):
            self.assertEqual((first.path / filename).read_bytes(),
                             (second.path / filename).read_bytes())
        m = first.metrics
        self.assertEqual(m["faults"]["drone_failure"], 1)
        self.assertEqual(m["faults"]["radio_loss"], 20)
        self.assertGreater(m["faults"]["gps_dropout"], 0)
        self.assertEqual(m["drones_lost_by"]["failure"], 1)
        self.assertLess(m["battery_min"], 1.0)
        events = self.lines(first, "events.jsonl")
        self.assertTrue(all("fault" in e for e in events
                            if e["type"] in ("fault", "fault_end")))
        self.assertEqual(len(self.lines(first, "frames.jsonl")[0]["truth"][0]), 8)

    def test_inject(self):
        with self.engine.create(scenario(), seed=1) as world:
            world.inject("gps_dropout", 0, duration=0.2)
            world.step({})
            first, second = world.observations()
            self.assertNotIn("position", first.fresh)
            self.assertIn("position", second.fresh)
            started = [e for e in world.events() if e.type == EV_FAULT]
            self.assertEqual([(e.drone_id, e.value) for e in started], [(0, 1.0)])
            for _ in range(5):
                world.step({})
            self.assertIn("position", world.observations()[0].fresh)
            self.assertIn(EV_FAULT_END, [e.type for e in world.events()])
            world.inject(FAULT_CODES["drone_failure"], 1)
            world.step({})
            self.assertIn((EV_DRONE_LOST, 1, 3.0),
                          [(e.type, e.drone_id, e.value) for e in world.events()])
            for bad in (("nonsense", 0), (99, 0), ("gps_noise", 7)):
                with self.assertRaises(EngineError) as caught:
                    world.inject(*bad)
                self.assertEqual(caught.exception.code, -1)

    def test_ranges(self):
        kind = {"sensors": {"range": {"beams": 4, "max_range": 30, "noise": 0}}}
        # Beams at -135, -45, 45 and 135 degrees from the heading (0).
        room = scenario(((10, 10),), kind=kind, world={"width": 20, "height": 20})
        with self.engine.create(room, cheat=True) as world:
            ranges = world.observations()[0].ranges
            self.assertEqual(len(ranges), 4)
            for got in ranges:
                self.assertAlmostEqual(got, 10 * math.sqrt(2), places=3)
            world.inject("range_dead_beam", 0, beam=2)
            world.step({})
            self.assertEqual([r is None for r in world.observations()[0].ranges],
                             [False, False, True, False])
        sc = scenario(((10, 10), (20, 10), (30, 10)), kind=kind)
        sc["drones"][0]["type"] = "blind"
        sc["drone_types"]["blind"] = {}
        with self.engine.create(sc) as world:
            self.assertEqual([len(o.ranges) for o in world.observations()], [0, 4, 4])
        many = scenario([(2 + 2 * (i % 20), 2 + 2 * (i // 20)) for i in range(100)],
                        kind={"sensors": {"range": {"beams": 16}}})
        with self.engine.create(many) as world:        # more than the first buffer
            self.assertEqual({len(o.ranges) for o in world.observations()}, {16})

    def test_ground_link(self):
        sc = scenario(((10, 10), (90, 90)), ground=dict(GROUND, range=50), time_limit=3)
        fleet = Ground()
        result = self.run_it(sc, fleet, self.engine)
        self.assertEqual(result.verdict, "pass", result.metrics)
        self.assertEqual(fleet.seen[0], {})
        self.assertEqual(list(fleet.seen[-1]), [0])       # drone 1 is out of range
        self.assertGreater(fleet.seen[-1][0].age, 0.0)
        self.assertLess(fleet.seen[-1][0].age, 0.35)
        frames = self.lines(result, "frames.jsonl")
        self.assertGreater(frames[-1]["truth"][0][2], 15)     # it obeyed
        self.assertEqual(frames[-1]["truth"][1][2], 90)       # it never heard
        link = result.metrics["ground_link"]
        self.assertAlmostEqual(link["downlink_delivery_rate"], 0.5, delta=0.05)
        self.assertGreater(link["mean_obs_age"], 0.05)
        with self.engine.create(scenario()) as world:
            with self.assertRaises(EngineError):
                world.step_ground({})

    def test_ground_link_loss_rate(self):
        sc = scenario(ground=dict(GROUND, loss=0.3), time_limit=60)

        class Hold(FleetController):
            def step(self, fleet_obs):
                return {i: Command.hold() for i in (0, 1)}

        link = self.run_it(sc, Hold(), self.engine, record_every=100).metrics["ground_link"]
        for key in ("uplink_delivery_rate", "downlink_delivery_rate"):
            self.assertAlmostEqual(link[key], 0.7, delta=0.05, msg=key)


class TestRealOldVerdicts(Real):
    """M1 and M3 examples still end the same way (test_m3 covers the others)."""

    def test_one_drone(self):
        result = self.run_it(SCENARIOS / "one-drone-waypoint.json", GoToWaypoint,
                             engine=self.engine)
        self.assertEqual((result.verdict, result.metrics["steps"]), ("pass", 635))
        self.assertEqual(len(self.lines(result, "frames.jsonl")[0]["truth"][0]), 7)

    def test_naive_crossing_still_crashes(self):
        result = self.run_it(SCENARIOS / "swarm-crossing.json", GoToWaypoint,
                             engine=self.engine, seed=1, record_every=50)
        m = result.metrics
        self.assertEqual((result.verdict, m["collisions"], m["drones_lost"]),
                         ("fail", 20, 20))
        self.assertEqual(m["drones_lost_by"], {"crash": 20, "battery": 0, "failure": 0})


class TestRealExamples(Real):
    def check(self, path, controller, **kw):
        result = self.run_it(path, controller, engine=self.engine, seed=1,
                             record_every=50, **kw)
        self.assertEqual(result.verdict, "pass", result.metrics)
        return result.metrics

    def test_consensus(self):
        m = self.check(consensus_scenario(), HeadingConsensus, hooks=[AgreementTime()])
        self.assertIsNotNone(m["hooks"]["AgreementTime"]["agreed_at"])

    def test_coverage(self):
        m = self.check(SCENARIOS / "coverage-8.json", LloydCoverage)
        self.assertGreater(m["coverage"], 0.85)

    def test_wall_follow(self):
        m = self.check(SCENARIOS / "range-maze.json", WallFollow)
        self.assertEqual(m["waypoints_reached"], 2)

    def test_careful_fleet_stays_in_reach(self):
        result = self.run_it(SCENARIOS / "ground-fleet.json", GroundAssigner(True),
                             engine=self.engine, seed=1, record_every=50,
                             hooks=[Flights()])
        drones = result.metrics["hooks"]["Flights"]["drones"]
        self.assertTrue(all(d["flying"] and d["furthest"] < 70 for d in drones.values()))


if __name__ == "__main__":
    unittest.main()
