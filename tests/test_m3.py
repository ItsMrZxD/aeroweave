"""M3: messages, radio plumbing, metrics, record_every, the toy engine, scenarios
and examples (no DLL), then the real engine (build it first: build.ps1)."""

import hashlib
import json
import math
import pathlib
import sys
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
for folder in ("python", "examples", "scenarios", "tests"):
    sys.path.insert(0, str(ROOT / folder))

import make_scenarios
from aeroweave import (CMD_TURN, DRONE_ACTIVE, DRONE_CRASHED, EV_COLLISION, EV_DRONE_LOST,
                       CEngine, Command, DroneController, EngineError, Envelope,
                       FleetController, Message, Neighbour, State, ToyEngine,
                       load_scenario, run)
from aeroweave.metrics import Separation
from fake_engine import FakeEngine
from flocking import Flocking
from formation import (DISTANCE, LEADER_SCENARIO, JustHKrishnaprasad, LeaderFollower)
from go_to_waypoint import GoToWaypoint
from orca import Orca, orca_line, solve
from speed import Idle, hundred

SCENARIOS = ROOT / "scenarios"


def scenario(drones=((10, 10), (20, 10)), **changes):
    """Drones at these places, 10 Hz, with neighbour sensor and radio."""
    base = {
        "format": 1, "name": "m3", "world": {"width": 100, "height": 100},
        "control_hz": 10, "time_limit": 2,
        "drone_types": {"quad": {"max_speed": 10, "max_accel": 100,
                                 "sensors": {"neighbour_range": 15},
                                 "radio": {"range": 15}}},
        "drones": [{"id": i, "type": "quad", "x": x, "y": y}
                   for i, (x, y) in enumerate(drones)],
    }
    base.update(changes)
    return base


class Still(DroneController):
    def step(self, obs):
        return Command.hold()


class Base(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.runs = pathlib.Path(temp.name) / "runs"

    def run_it(self, sc, controller, engine, seed=0, **kw):
        return run(sc, controller, seed, engine=engine, runs_dir=self.runs, **kw)

    @staticmethod
    def lines(result, filename):
        text = (result.path / filename).read_text(encoding="utf-8")
        return [json.loads(line) for line in text.splitlines()]


class TestMessages(unittest.TestCase):
    def test_no_messages_by_default(self):
        self.assertEqual(Command.velocity(1, 2).messages, ())
        self.assertEqual(Command.turn(1, 2).messages, ())
        self.assertEqual(Command.hold().messages, ())

    def test_turn(self):
        c = Command.turn(5, -0.5, messages=[(3, "hi")])
        self.assertEqual((c.kind, c.a, c.b, c.messages), (CMD_TURN, 5.0, -0.5, ((3, "hi"),)))

    def test_size_limit(self):
        # A string of n letters is n + 2 bytes of JSON.
        Command.velocity(0, 0, messages=[(-1, "x" * 254)])
        with self.assertRaisesRegex(ValueError, "257 bytes"):
            Command.velocity(0, 0, messages=[(-1, "x" * 255)])
        # Non-ASCII text counts as it is encoded.
        with self.assertRaises(ValueError):
            Command.turn(1, 0, messages=[(-1, "é" * 50)])

    def test_bad_messages(self):
        for bad in ([(-1, {1, 2})], [(-1, math.nan)], [(-2, 0)], [(1.0, 0)], [(True, 0)],
                    [5], [(1,)]):
            with self.assertRaises(ValueError, msg=bad):
                Command.velocity(0, 0, messages=bad)

    def test_data_is_copied(self):
        data = {"n": [1]}
        command = Command.hold(messages=[(-1, data)])
        data["n"].append(2)
        self.assertEqual(command.messages[0][1], {"n": [1]})


class Talker(DroneController):
    """Drone 0 broadcasts once, drone 1 sends to drone 2; everyone logs what arrives."""

    log = None

    def reset(self, drone_id, info):
        self.id, self.step_number = drone_id, 0

    def step(self, obs):
        self.step_number += 1
        for message in obs.messages:
            self.log.append((self.step_number, self.id, message))
        outgoing = []
        if self.step_number == 1 and self.id == 0:
            outgoing = [(-1, {"hello": [1, 2]})]
        if self.step_number == 2 and self.id == 1:
            outgoing = [(2, "only you"), (2, "and again")]
        return Command.hold(messages=outgoing)


class TestPlumbing(Base):
    def talk(self, engine):
        Talker.log = []
        places = ((10, 10), (20, 10), (20, 20))
        result = self.run_it(scenario(places, time_limit=0.5), Talker, engine)
        self.assertEqual(result.verdict, "pass", result.metrics)
        return result, Talker.log

    def check(self, engine):
        result, log = self.talk(engine)
        hello = Message(1, 0, {"hello": [1, 2]})
        self.assertEqual(log, [(2, 1, hello), (2, 2, hello),
                               (3, 2, Message(2, 1, "only you")),
                               (3, 2, Message(3, 1, "and again"))])
        # Each receiver has its own copy.
        self.assertIsNot(log[0][2].data, log[1][2].data)
        self.assertEqual(result.metrics["messages_sent"], 3)
        self.assertEqual(result.metrics["messages_delivered"], 4)

    def test_fake_engine(self):
        self.check(FakeEngine())

    def test_toy_engine(self):
        self.check(ToyEngine())

    def test_fleet_controller_sends_from_that_drone(self):
        class Fleet(FleetController):
            seen = []

            def step(self, fleet_obs):
                self.seen.append({i: o.messages for i, o in fleet_obs.items()})
                return {1: Command.hold(messages=[(0, 5)])}

        self.run_it(scenario(time_limit=0.2), Fleet(), FakeEngine())
        self.assertEqual(Fleet.seen[0], {0: (), 1: ()})
        self.assertEqual(Fleet.seen[1], {0: (Message(1, 1, 5),), 1: ()})

    def test_refused_message_is_a_controller_error(self):
        class Wrong(DroneController):
            def step(self, obs):
                return Command.hold(messages=[(99, "?")])

        result = self.run_it(scenario(), Wrong, ToyEngine())
        self.assertEqual((result.verdict, result.metrics["steps"]), ("error", 0))
        self.assertEqual(result.metrics["messages_sent"], 0)

    def test_too_large_message_is_a_controller_error(self):
        class Chatty(DroneController):
            def step(self, obs):
                return Command.hold(messages=[(-1, "x" * 999)])

        result = self.run_it(scenario(), Chatty, FakeEngine())
        self.assertEqual(result.verdict, "error")
        self.assertIn("limit 256", self.lines(result, "events.jsonl")[-1]["message"])

    def test_wrecks_do_not_send(self):
        # Drones 0 and 1 hit each other; drone 2 flies on.
        class Radio(DroneController):
            def step(self, obs):
                vx = {0: 10, 1: -10, 2: 0}[obs.drone_id]
                return Command.velocity(vx, 0, messages=[(-1, 1)])

        places = ((10, 10), (11.5, 10), (50, 50))
        result = self.run_it(scenario(places, time_limit=1), Radio, ToyEngine())
        self.assertEqual(result.verdict, "fail", result.metrics)
        self.assertEqual(result.metrics["drones_lost"], 2)
        self.assertLess(result.metrics["messages_sent"], 3 * result.metrics["steps"])


class TestMetricsAndRecording(Base):
    def test_collision_run(self):
        class Inward(DroneController):
            def step(self, obs):
                return Command.velocity(5 if obs.drone_id == 0 else -5, 0)

        result = self.run_it(scenario(((10, 10), (14, 10))), Inward, ToyEngine())
        m = result.metrics
        self.assertEqual((m["collisions"], m["drones_lost"]), (2, 2))
        self.assertEqual(m["end_reason"], "no_drones")
        self.assertLess(m["min_separation"], 0)
        hits = [e for e in self.lines(result, "events.jsonl") if e["type"] == "collision"]
        self.assertEqual([(e["drone"], e["other"], e["what"]) for e in hits],
                         [(0, 1, "drone"), (1, 0, "drone")])

    def test_what_was_hit(self):
        class West(DroneController):
            def step(self, obs):
                return Command.velocity(-5 if obs.drone_id == 0 else 5, 0)

        rect = {"type": "rect", "x": 12, "y": 5, "w": 4, "h": 10}
        result = self.run_it(scenario(((2, 10), (10, 10)), obstacles=[rect]), West,
                             ToyEngine())
        events = self.lines(result, "events.jsonl")
        self.assertEqual(sorted((e["drone"], e["what"]) for e in events if "what" in e),
                         [(0, "edge"), (1, "obstacle")])
        self.assertTrue(all("what" not in e for e in events if e["type"] != "collision"))

    def test_collisions_ignored(self):
        class Inward(DroneController):
            def step(self, obs):
                return Command.velocity(5 if obs.drone_id == 0 else -5, 0)

        result = self.run_it(scenario(((10, 10), (14, 10)), collisions="ignore"), Inward,
                             ToyEngine())
        self.assertEqual(result.metrics["collisions"], 0)
        self.assertLess(result.metrics["min_separation"], 0)

    def test_min_separation(self):
        result = self.run_it(scenario(((10, 10), (13, 14), (40, 40))), Still, ToyEngine())
        self.assertAlmostEqual(result.metrics["min_separation"], 5 - 0.6)
        alone = self.run_it(scenario(((10, 10),)), Still, ToyEngine())
        self.assertIsNone(alone.metrics["min_separation"])

    def test_sweep_matches_brute_force(self):
        import random
        rng = random.Random(5)
        for _ in range(20):
            separation, smallest = Separation(), math.inf
            for _step in range(5):
                truth = [State(i, DRONE_ACTIVE, rng.uniform(0, 60), rng.uniform(0, 60),
                               0, 0, 0, rng.choice((0.3, 2.0)), 1) for i in range(30)]
                separation.add(truth)
                smallest = min(smallest, min(
                    math.hypot(a.x - b.x, a.y - b.y) - a.radius - b.radius
                    for k, a in enumerate(truth) for b in truth[k + 1:]))
                self.assertAlmostEqual(separation.value, smallest)

    def test_old_wrecks_do_not_count(self):
        def state(i, status, x):
            return State(i, status, x, 0, 0, 0, 0, 0.3, 1)

        separation = Separation()
        wreck = state(0, DRONE_CRASHED, 0)
        separation.add([wreck, state(1, DRONE_ACTIVE, 5), state(2, DRONE_ACTIVE, 20)])
        separation.add([wreck, state(1, DRONE_ACTIVE, 0.1), state(2, DRONE_ACTIVE, 20)])
        self.assertAlmostEqual(separation.value, 15 - 0.6)

    def test_record_every(self):
        sc = scenario(time_limit=1)           # 10 steps
        full = self.run_it(sc, Still, ToyEngine())
        some = self.run_it(sc, Still, ToyEngine(), record_every=4)
        frames = self.lines(full, "frames.jsonl")
        self.assertEqual(self.lines(some, "frames.jsonl"),
                         [frames[0], frames[4], frames[8], frames[10]])
        even = self.run_it(sc, Still, ToyEngine(), record_every=5)
        self.assertEqual(self.lines(even, "frames.jsonl"),
                         [frames[0], frames[5], frames[10]])
        self.assertEqual(some.metrics["steps"], 10)
        meta = json.loads((some.path / "meta.json").read_text(encoding="utf-8"))
        self.assertEqual(meta["record_every"], 4)
        for bad in (0, -1, 1.5):
            with self.assertRaises(ValueError):
                self.run_it(sc, Still, ToyEngine(), record_every=bad)

    def test_record_every_keeps_last_frame_before_a_controller_error(self):
        class Boom(DroneController):
            count = 0

            def step(self, obs):
                self.count += 1
                if self.count == 4:
                    raise RuntimeError("boom")
                return Command.hold()

        result = self.run_it(scenario(), Boom, ToyEngine(), record_every=10)
        times = [f["t"] for f in self.lines(result, "frames.jsonl")]
        self.assertEqual(len(times), 2)
        self.assertAlmostEqual(times[1], 0.3)


class TestToyEngine(Base):
    def test_go_to_waypoint(self):
        result = self.run_it(SCENARIOS / "one-drone-waypoint.json", GoToWaypoint,
                             ToyEngine())
        self.assertEqual(result.verdict, "pass", result.metrics)
        meta = json.loads((result.path / "meta.json").read_text(encoding="utf-8"))
        self.assertEqual(meta["engine"]["name"], "toy")

    def test_neighbours_are_exact_and_in_range(self):
        sc = scenario(((10, 10), (13, 14), (40, 40)))
        with ToyEngine().create(sc) as world:
            first, second, third = world.observations()
        self.assertEqual(first.neighbours, (Neighbour(1, 3.0, 4.0, 0.0, 0.0, 0.0),))
        self.assertEqual(second.neighbours[0].other_id, 0)
        self.assertEqual(third.neighbours, ())

    def test_radio_range_and_errors(self):
        sc = scenario(((10, 10), (20, 10), (40, 10)))
        with ToyEngine().create(sc) as world:
            world.send([(1, 0, -1)])
            world.step({})
            self.assertEqual(world.received(), [Envelope(1, 0, 1)])
            self.assertEqual(world.received(), [])
            with self.assertRaises(EngineError):
                world.send([(2, 0, 1), (3, 7, -1)])
            world.step({})
            self.assertEqual(world.received(), [])

    def test_refuses_what_it_cannot_do(self):
        for name in ("formation-turn-6.json", "obstacle-slalom.json"):
            with self.assertRaises(EngineError):
                ToyEngine().create(load_scenario(SCENARIOS / name))
        with self.assertRaises(EngineError):
            ToyEngine().create("{}")
        with ToyEngine().create(scenario()) as world:
            with self.assertRaises(EngineError):
                world.step({0: Command.turn(1, 0)})
            with self.assertRaises(EngineError):
                world.snapshot()


class TestScenarios(unittest.TestCase):
    def test_files_match_the_script(self):
        with tempfile.TemporaryDirectory() as folder:
            written = make_scenarios.write(folder)
            self.assertEqual(len(written), 9)
            for path in written:
                self.assertEqual(path.read_bytes().replace(b"\r\n", b"\n"),
                                 (SCENARIOS / path.name).read_bytes().replace(b"\r\n", b"\n"),
                                 path.name)

    def test_contents(self):
        def read(name):
            return load_scenario(SCENARIOS / f"{name}.json")

        swarm = read("swarm-crossing")
        self.assertEqual(len(swarm["drones"]), 20)
        self.assertEqual(swarm["drone_types"]["quad"]["sensors"]["neighbour_range"], 8)
        self.assertEqual(len({w["drone"] for w in swarm["mission"]["waypoints"]}), 20)
        flock = read("flock-20")
        self.assertEqual(len({(w["x"], w["y"]) for w in flock["mission"]["waypoints"]}), 1)
        wings = read("formation-turn-6")
        self.assertEqual((len(wings["drones"]), wings["time_limit"]), (6, 60))
        self.assertEqual(wings["mission"]["waypoints"], [])
        slalom = read("obstacle-slalom")
        self.assertEqual(len(slalom["mission"]["waypoints"]), 3)
        self.assertIn("polygon", [o["type"] for o in slalom["obstacles"]])


class TestOrcaMath(unittest.TestCase):
    def test_free_velocity_is_kept(self):
        self.assertEqual(solve([], 5, (3.0, 0.0)), (3.0, 0.0))
        self.assertAlmostEqual(math.hypot(*solve([], 5, (30.0, 40.0))), 5)

    def test_head_on(self):
        line = orca_line((4.0, 0.0), (5.0, 0.1), (8.0, 0.0), 1.0, 2.0, 0.02)
        vx, vy = solve([line], 5, (4.0, 0.0))
        px, py, dx, dy = line
        self.assertLessEqual(dx * (py - vy) - dy * (px - vx), 1e-9)
        self.assertLess(vy, 0)     # the other drone is slightly left: pass right

    def test_infeasible_lines_take_the_least_bad(self):
        # Allowed: vx >= 1 and vx <= -1. Nothing satisfies both; the middle is fairest.
        lines = [(1.0, 0.0, 0.0, -1.0), (-1.0, 0.0, 0.0, 1.0)]
        vx, _vy = solve(lines, 5, (3.0, 0.0))
        self.assertAlmostEqual(vx, 0.0)


class TestExamplesOnToy(Base):
    """The algorithms do their job (exact sensors)."""

    def test_orca_crosses_without_collisions(self):
        result = self.run_it(SCENARIOS / "swarm-crossing.json", Orca, ToyEngine(),
                             record_every=50)
        self.assertEqual(result.verdict, "pass", result.metrics)
        self.assertEqual(result.metrics["collisions"], 0)

    def test_flocking(self):
        result = self.run_it(SCENARIOS / "flock-20.json", Flocking, ToyEngine(),
                             record_every=50)
        self.assertEqual(result.verdict, "pass", result.metrics)

    def test_leader_follower(self):
        result = self.run_it(LEADER_SCENARIO, LeaderFollower, ToyEngine())
        self.assertEqual(result.verdict, "pass", result.metrics)
        self.assertGreater(result.metrics["messages_delivered"], 0)
        # Followers still hold their places at the end.
        truth = self.lines(result, "frames.jsonl")[-1]["truth"]
        lead_x, lead_y = truth[0][2:4]
        starts = LEADER_SCENARIO["drones"]
        for row, start in zip(truth[1:], starts[1:]):
            off = math.hypot(row[2] - lead_x - (start["x"] - starts[0]["x"]),
                             row[3] - lead_y - (start["y"] - starts[0]["y"]))
            self.assertLess(off, 1.0, row)


class Real(Base):
    """Needs the C++ engine with API version 3."""

    def setUp(self):
        super().setUp()
        self.engine = CEngine()


class TestRealOrca(Real):
    def test_crossing_without_collisions(self):
        result = self.run_it(SCENARIOS / "swarm-crossing.json", Orca, self.engine, seed=1,
                             record_every=50)
        self.assertEqual(result.metrics["collisions"], 0, result.metrics)
        self.assertEqual(result.verdict, "pass", result.metrics)


class TestRealRepeat(Real):
    def test_flock_same_seed_same_frames(self):
        def digest(seed):
            sc = dict(load_scenario(SCENARIOS / "flock-20.json"), time_limit=5)
            result = self.run_it(sc, Flocking, self.engine, seed=seed)
            return hashlib.sha256((result.path / "frames.jsonl").read_bytes()).hexdigest()

        first = digest(7)
        self.assertEqual(first, digest(7))
        self.assertNotEqual(first, digest(8))


class TestRealEngine(Real):
    def test_examples_on_their_scenarios(self):
        for path, controller in ((SCENARIOS / "flock-20.json", Flocking),
                                 (SCENARIOS / "formation-turn-6.json", JustHKrishnaprasad),
                                 (SCENARIOS / "obstacle-slalom.json", GoToWaypoint),
                                 (LEADER_SCENARIO, LeaderFollower)):
            result = self.run_it(path, controller, self.engine, seed=1, record_every=50)
            self.assertEqual(result.verdict, "pass",
                             (controller.__name__, result.metrics))

    def test_formation_forms(self):
        result = self.run_it(SCENARIOS / "formation-turn-6.json", JustHKrishnaprasad,
                             self.engine, seed=1, record_every=50)
        truth = self.lines(result, "frames.jsonl")[-1]["truth"]
        headings = [row[6] for row in truth]
        # 1 = all pointing the same way.
        order = math.hypot(sum(map(math.cos, headings)), sum(map(math.sin, headings)))
        self.assertGreater(order / len(headings), 0.95)
        for row in truth:
            nearest = min(math.hypot(row[2] - o[2], row[3] - o[3])
                          for o in truth if o is not row)
            self.assertLess(abs(nearest - DISTANCE), 0.6 * DISTANCE, truth)

    def test_neighbours_and_radio(self):
        sc = scenario(((10, 10), (13, 14), (40, 40)))
        with self.engine.create(sc, seed=1, cheat=True) as world:
            first, _second, third = world.observations()
            self.assertEqual(len(first.neighbours), 1)
            near = first.neighbours[0]
            self.assertEqual(near.other_id, 1)
            self.assertAlmostEqual(near.dx, 3.0)
            self.assertAlmostEqual(near.dy, 4.0)
            self.assertEqual(third.neighbours, ())
            world.send([(1, 0, -1)])
            world.step({})
            self.assertEqual(world.received(), [Envelope(1, 0, 1)])
            self.assertEqual(world.received(), [])
            with self.assertRaises(EngineError):
                world.send([(2, 0, 99)])

    def test_many_neighbours(self):
        # More readings than the first buffer holds.
        sc = hundred(load_scenario(SCENARIOS / "flock-20.json"), count=100, spacing=1.0)
        sc["drone_types"]["quad"]["sensors"]["neighbour_range"] = 100
        with self.engine.create(sc, cheat=True) as world:
            observations = world.observations()
        self.assertEqual([len(o.neighbours) for o in observations], [99] * 100)

    def test_snapshot_restore(self):
        sc = load_scenario(SCENARIOS / "flock-20.json")

        def fly(world):
            seen = []
            for step in range(30):
                world.send([(1000 + step, step % 20, -1)])
                world.step({i: Command.velocity(2, 1 + 0.1 * i) for i in range(20)})
                seen.append((world.time(), world.truth(), world.observations(),
                             world.events(), world.received()))
            return seen

        with self.engine.create(sc, seed=3) as world:
            for _ in range(10):
                world.step({0: Command.velocity(1, 1)})
            saved = world.snapshot()
            self.assertIsInstance(saved, bytes)
            seen_before = world.observations()
            first = fly(world)
            world.restore(saved)
            self.assertEqual(world.observations(), seen_before)
            self.assertEqual(fly(world), first)
        with self.engine.create(load_scenario(SCENARIOS / "swarm-crossing.json")) as other:
            with self.assertRaises(EngineError):
                other.restore(saved)

    def test_speed_run(self):
        sc = dict(hundred(load_scenario(SCENARIOS / "flock-20.json")), time_limit=1)
        result = self.run_it(sc, Idle, self.engine)
        self.assertEqual((result.verdict, result.metrics["steps"]), ("pass", 50))


if __name__ == "__main__":
    unittest.main()
