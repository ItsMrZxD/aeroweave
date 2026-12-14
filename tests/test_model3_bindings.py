"""Engine model 3 seen from Python (docs/p1-3d-spec.md, part A): the scenario
keys, the 3D fields of State, Obs, Neighbour and Command, and that models 1 and 2
look as before. The physics is tested in core/tests/test_model3.cpp."""

import json
import math
import pathlib
import sys
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "python"))

from aeroweave import (CEngine, Command, EngineError, ScenarioError, ToyEngine,
                       validate_scenario)
from aeroweave.types import (CMD_TURN, CMD_VELOCITY, FAULT_CODES, HIT_GROUND,
                             LOST_CRASH, OBS_ALTITUDE, Neighbour, Obs, Range, State)


def scenario(model=3, **changes):
    quad = {"sensors": {"position_noise": 0, "velocity_noise": 0, "heading_noise": 0,
                        "neighbour_range": 30, "neighbour_noise": 0,
                        "range": {"beams": 4, "noise": 0}}}
    if model == 3:
        quad.update(baro_noise=0, baro_drift=0, range_rows=[0, -0.5], range_down=True)
    found = {
        "format": 1, "name": "model-three", "model": model,
        "world": {"width": 40, "height": 40}, "time_limit": 30,
        "drone_types": {"quad": quad},
        "drones": [{"id": 0, "type": "quad", "x": 10, "y": 20},
                   {"id": 1, "type": "quad", "x": 20, "y": 20}],
    }
    if model == 3:
        found["drones"][1]["z"] = 12
        found["ground"] = {"x": 1, "y": 1, "z": 2, "range": 100}
    found.update(changes)
    return found


class TestKeys(unittest.TestCase):
    def test_every_new_key_is_allowed_and_accepted(self):
        box = {"type": "rect", "x": 30, "y": 30, "w": 4, "h": 4}
        full = scenario(
            start_altitude=6,
            world={"width": 40, "height": 40, "ceiling": 25},
            obstacles=[dict(box, z0=3, z1=5),
                       {"type": "polygon", "points": [[1, 30], [5, 30], [3, 34]],
                        "z1": 2}],
            wind={"steady": [1, 0, 0.5],
                  "zones": [{"shape": box, "wind": [0, 1, 0], "z0": 1, "z1": 9},
                            {"shape": dict(box, z0=1), "wind": [0, 1]}]},
            radio_zones=[{"shape": box, "loss": 0.5, "z0": 0, "z1": 4}],
            mission={"waypoints": [{"drone": 0, "x": 20, "y": 10, "z": 9}]},
            faults=[{"at": 1, "drone": 0, "fault": "baro_drift", "strength": -0.2}])
        full["drone_types"]["quad"].update(
            mass=1.5, thrust_ratio=2.5, max_tilt=0.5, max_climb=4, max_descent=3,
            crash_speed=1, motor_tau_up=0, motor_tau_down=0.1, tilt_tau=0.2,
            range_up=True)
        full["drone_types"]["quad"]["sensors"].update(position_noise_z=0.1,
                                                      position_drift_z=0.2)
        validate_scenario(full)
        with CEngine().create(full) as world:
            self.assertEqual(world.model_version(), 3)
            self.assertEqual(world.truth()[0].z, 6.0)
            self.assertEqual(len(world.ranges()[0]), 4 * 2 + 2)

    def test_wrong_values(self):
        for changes in ({"model": 4}, {"start_altitude": -1},
                        {"wind": {"steady": [1, 2, 3, 4]}},
                        {"drones": [{"id": 0, "type": "quad", "x": 1, "y": 1,
                                     "z": "high"}]}):
            with self.subTest(changes=changes), self.assertRaises(ScenarioError):
                validate_scenario(scenario(**changes))

    def test_type_keys_need_model_3(self):
        found = scenario(2)
        found["drone_types"]["quad"]["thrust_ratio"] = 2
        with self.assertRaisesRegex(EngineError, 'thrust_ratio needs "model": 3'):
            CEngine().create(found)

    def test_toy_engine_refuses(self):
        with self.assertRaisesRegex(EngineError, "model 3"):
            ToyEngine().create(scenario())


class TestCommand(unittest.TestCase):
    def test_old_forms(self):
        self.assertEqual(Command.velocity(1, 2), Command(CMD_VELOCITY, 1.0, 2.0))
        self.assertEqual(Command.turn(1, 2), Command(CMD_TURN, 1.0, 2.0))
        self.assertEqual(Command.velocity(1, 2).c, 0.0)
        for command in (Command.velocity(1, 0, [(-1, 5)]),
                        Command.velocity(1, 0, messages=[(-1, 5)]),
                        Command.turn(1, 0, [(-1, 5)]),
                        Command(CMD_VELOCITY, 1.0, 0.0, [(-1, 5)])):
            self.assertEqual((command.messages, command.c), (((-1, 5),), 0.0))
        self.assertEqual(Command.velocity(1, 0, None).messages, ())

    def test_vertical(self):
        self.assertEqual(Command.velocity(1, 2, 3).c, 3.0)
        self.assertEqual(Command.velocity(1, 2, vz=-1).c, -1.0)
        self.assertEqual(Command.turn(1, 2, 0.5).c, 0.5)
        both = Command.turn(1, 2, climb=3, messages=[(0, 1)])
        self.assertEqual((both.c, both.messages), (3.0, ((0, 1),)))


class TestModel3(unittest.TestCase):
    def setUp(self):
        self.engine = CEngine()
        self.world = self.engine.create(scenario())
        self.addCleanup(self.world.close)

    def test_versions(self):
        self.assertEqual(self.engine.api_version(), 11)
        self.assertEqual(self.engine.version(), "0.3.0")

    def test_state_obs_and_neighbours(self):
        for _ in range(100):
            self.world.step({0: Command.velocity(1, 0, 2), 1: Command.velocity(0, 0)})
        first, second = self.world.truth()
        self.assertIsInstance(first, State)
        self.assertGreater(first.z, 8.0)
        self.assertGreater(first.vz, 1.5)
        self.assertGreater(first.tilt, 0.0)
        self.assertAlmostEqual(first.thrust, 0.5, delta=0.05)
        self.assertEqual((first.radius, first.battery), (0.3, 1.0))
        self.assertAlmostEqual(second.z, 12.0)

        obs = self.world.observations()[0]
        self.assertTrue(obs.has_altitude)
        self.assertIn("altitude", obs.fresh)
        self.assertEqual((obs.x, obs.y, obs.z), (first.x, first.y, first.z))
        self.assertEqual((obs.vx, obs.vz, obs.altitude), (first.vx, first.vz, first.z))
        self.assertEqual((obs.heading, obs.battery, obs.age),
                         (first.heading, 1.0, 0.0))

        seen, = obs.neighbours
        self.assertIsInstance(seen, Neighbour)
        self.assertEqual(seen.other_id, 1)
        for got, wanted in ((seen.dx, second.x - first.x), (seen.dy, 0.0),
                            (seen.dz, second.z - first.z), (seen.dvx, -first.vx),
                            (seen.dvz, second.vz - first.vz),
                            (seen.heading, second.heading)):
            self.assertAlmostEqual(got, wanted)
        self.assertEqual(self.world.neighbours()[1][0].dz, -seen.dz)

    def test_ranges(self):
        beams = self.world.range_beams()[0]
        self.assertEqual(len(beams), 9)
        self.assertIsInstance(beams[0], Range)
        self.assertEqual([b.beam for b in beams], list(range(9)))
        self.assertEqual([b.elevation for b in beams[:8]], [0.0] * 4 + [-0.5] * 4)
        self.assertAlmostEqual(beams[8].elevation, -math.pi / 2)
        self.assertAlmostEqual(beams[8].distance, 5.0)       # down, from 5 m up
        distances = tuple(b.distance for b in beams)
        self.assertEqual(self.world.ranges()[0], distances)
        self.assertEqual(self.world.observations()[0].ranges, distances)

    def test_turn_drone(self):
        found = scenario()
        found["drone_types"] = {"quad": {"commands": "turn", "min_speed": 3}}
        with self.engine.create(found) as world:
            for _ in range(100):
                world.step({0: Command.turn(4, 0, 1)})
            self.assertGreater(world.truth()[0].vz, 0.9)

    def test_ground_link_and_failure(self):
        self.world.step_ground({0: Command.velocity(0, 0, 2)})
        self.world.step_ground({})
        seen = self.world.ground_observations()[0]
        self.assertGreater(seen.obs.vz, 0.0)
        self.assertGreater(seen.obs.altitude, 5.0)
        self.assertEqual(seen.obs.age, seen.age)
        self.world.inject("drone_failure", 0)
        events = []
        for _ in range(100):
            self.world.step({})
            events += self.world.events()
        self.assertEqual([e.value for e in events if e.name == "collision"],
                         [HIT_GROUND])
        self.assertEqual([e.value for e in events if e.name == "drone_lost"],
                         [LOST_CRASH])
        self.assertEqual(self.world.truth()[0].z, 0.0)

    def test_baro_fault_and_override(self):
        self.world.inject(FAULT_CODES["baro_drift"], 0, strength=1.0)
        for _ in range(101):
            self.world.step({})
        error = lambda: (self.world.observations()[0].altitude
                         - self.world.truth()[0].z)
        self.assertAlmostEqual(error(), 2.0, delta=0.05)
        self.world.override("perfect_altitude", 0)
        self.world.step({})
        self.assertEqual(error(), 0.0)

    def test_snapshot(self):
        self.world.step({0: Command.velocity(1, 1, 1)})
        saved = self.world.snapshot()
        fly = lambda: [self.world.step({}) or self.world.truth() for _ in range(20)]
        first = fly()
        self.world.restore(saved)
        self.assertEqual(fly(), first)
        with self.engine.create(scenario(2)) as flat, \
                self.assertRaisesRegex(EngineError, "engine model"):
            flat.restore(saved)


class TestFlatModels(unittest.TestCase):
    def test_3d_fields_stay_zero(self):
        for model in (1, 2):
            with self.subTest(model=model), CEngine().create(scenario(model)) as world:
                world.step({0: Command.velocity(1, 0, 5)})      # vz is ignored
                state = world.truth()[0]
                self.assertEqual((state.z, state.vz, state.tilt, state.thrust),
                                 (0.0,) * 4)
                obs = world.observations()[0]
                self.assertEqual((obs.z, obs.vz, obs.altitude), (0.0,) * 3)
                self.assertFalse(obs.has_altitude)
                self.assertEqual(obs.flags & OBS_ALTITUDE, 0)
                self.assertEqual(obs.fresh,
                                 {"position", "velocity", "heading", "battery"})
                seen, = obs.neighbours
                self.assertEqual((seen.dz, seen.dvz), (0.0, 0.0))
                self.assertEqual(len(obs.ranges), 4)
                self.assertEqual([b.elevation for b in world.range_beams()[0]],
                                 [0.0] * 4)

    def test_defaults(self):
        self.assertEqual(State(0, 0, 1, 2, 0, 0, 0, 0.3, 1).z, 0.0)
        self.assertEqual(Obs(0, 0, 0, 0, 0, 0, 0, 0).altitude, 0.0)
        self.assertEqual(Neighbour(1, 0, 0, 0, 0, 0), (1, 0, 0, 0, 0, 0, 0.0, 0.0))
        self.assertEqual(Range(0, 0.0, 1.0).elevation, 0.0)
        json.dumps(scenario())


if __name__ == "__main__":
    unittest.main()
