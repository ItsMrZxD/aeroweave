"""Engine model 4 through Python: its scenario keys, the new commands, truth4,
rotor_model, min_separation, and run() with an ordinary controller
(docs/model4.md; the physics is tested in core/tests/test_model4.cpp)."""

import math
import pathlib
import sys
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "python"))

from aeroweave import ScenarioError, run, validate_scenario
from aeroweave.cengine import CEngine
from aeroweave.command import Command
from aeroweave.controller import FleetController
from aeroweave.engine import EngineError


def scene(model=4, kinds=None, **more):
    scenario = {
        "format": 1, "name": "model-four", "model": model,
        "world": {"width": 200, "height": 200}, "time_limit": 100,
        "drone_types": kinds or {"q": {}},
        "drones": [{"id": 0, "type": "q", "x": 50, "y": 50, "z": 10},
                   {"id": 1, "type": "q", "x": 50, "y": 60, "z": 10}],
    }
    scenario.update(more)
    return scenario


class TestScenario(unittest.TestCase):
    def test_model_4_keys(self):
        kind = {"mass": 0.772, "inertia": [0.0025, 0.0021, 0.0043],
                "rotors": {"count": 4, "arm": [0.078, 0.116], "radius": 0.0648,
                           "layout": "x"},
                "thrust_coeff": 1.5e-6, "torque_coeff": 2e-8, "rotor_inertia": 9e-6,
                "max_rotor_speed": 2300, "min_rotor_speed": 200, "motor_tau_up": 0.03,
                "motor_tau_down": 0.03, "zero_thrust_pitch": 0.024, "rotor_drag": 5e-5,
                "translational_lift": 0.002, "drag_area": [0.008, 0.01, 0.02],
                "skid_height": 0.03, "yaw": "hold", "k_rate": 12, "k_att": 4, "kv": 2,
                "battery": {"capacity_wh": 20, "cells": 4, "resistance": 0.02,
                            "idle_power": 3, "efficiency": 0.8}}
        scenario = scene(kinds={"q": kind}, substeps=8, air_density=1.0)
        validate_scenario(scenario)
        with CEngine().create(scenario) as world:
            self.assertEqual(world.model_version(), 4)

    def test_refused(self):
        for kind, text in (
                ({"drag": 0.1}, "drag"), ({"thrust_ratio": 2}, "thrust_ratio"),
                ({"tilt_tau": 0.1}, "tilt_tau"), ({"min_speed": 1}, "min_speed"),
                ({"commands": "turn"}, "commands"),
                ({"battery": {"hover_drain": 1}}, "hover_drain"),
                ({"rotors": {"arms": 1}}, "arms"), ({"rotors": {"layout": "+"}}, "layout"),
                ({"inertia": [1, 2]}, "inertia"), ({"yaw": "free"}, "yaw"),
                ({"ki": 1}, "ki")):
            with self.subTest(text), self.assertRaisesRegex(ScenarioError, text):
                validate_scenario(scene(kinds={"q": kind}))
        for more in ({"kinds": {"q": {"rotor_drag": 1}}}, {"substeps": 4},
                     {"air_density": 1.2}):
            with self.subTest(more), self.assertRaisesRegex(ScenarioError, '"model": 4'):
                validate_scenario(scene(model=3, **more))
        for more in ({"wind": {"roughness": 0.1}}, {"wind": {"waves": []}},
                     {"faults": [{"fault": "rotor_failure", "drone": 0, "at": 1}]},
                     {"kinds": {"q": {"battery": {"capacity_wh": 5}}}}):
            with self.subTest(more), self.assertRaisesRegex(ScenarioError, '"model": 4'):
                validate_scenario(scene(model=3, **more))
        validate_scenario(scene(faults=[{"fault": "rotor_damage", "drone": 0, "at": 1,
                                         "beam": 2, "strength": 0.5}]))
        with self.assertRaisesRegex(ScenarioError, "waves"):
            validate_scenario(scene(wind={"waves": [{"k": [1, 0, 0], "amplitude": 1}]}))
        # The engine says the same on its own.
        with self.assertRaisesRegex(EngineError, 'drag does not apply to "model": 4'):
            CEngine().create(__import__("json").dumps(scene(kinds={"q": {"drag": 0.1}})))


class TestWorld(unittest.TestCase):
    def setUp(self):
        self.world = CEngine().create(scene(), seed=3)
        self.addCleanup(self.world.close)

    def test_flies_in_3d(self):
        for _ in range(100):
            self.world.step({0: Command.velocity(3, 0, 1), 1: Command.velocity(0, 0)})
        state = self.world.truth()[0]
        self.assertGreater(state.x, 53)
        self.assertGreater(state.z, 11)
        self.assertGreater(state.tilt, 0.01)
        obs = self.world.observations()[0]
        self.assertTrue(obs.has_altitude)

    def test_commands_and_truth4(self):
        hover = math.sqrt(9.81 / (4 * 5.3e-6))
        first = self.world.truth4()[0]
        self.assertEqual(first.q, (1.0, 0.0, 0.0, 0.0))
        self.assertEqual(len(first.rotor_speeds), 8)
        self.assertAlmostEqual(first.rotor_speeds[3], hover)
        self.assertEqual(first.rotor_speeds[4:], (0.0, 0.0, 0.0, 0.0))
        # No battery block: 3.8 V, and the power of the hovering rotors.
        self.assertEqual((first.voltage, first.wake), (3.8, 0.0))
        self.assertAlmostEqual(first.power, 4 * 7.0e-8 * hover ** 3)
        thrust = 9.81 / (4 * 5.3e-6 * 1100 ** 2)
        for _ in range(50):
            self.world.step({0: Command.attitude(0.0, 0.2, 0.0, thrust),
                             1: Command.rates(0.0, 0.0, 1.0, thrust)})
        a, b = self.world.truth()
        self.assertGreater(a.x, 50.3)             # positive pitch flies forward
        self.assertGreater(b.heading, 0.5)        # yaw counter-clockwise
        level = (hover - 100) / 1000
        for _ in range(10):
            self.world.step({0: Command.motors(level + 0.05, level + 0.05,
                                               level - 0.05, level - 0.05)})
        self.assertGreater(self.world.truth4()[0].rates[0], 0.1)

    def test_rotor_model(self):
        hover = math.sqrt(9.81 / (4 * 5.3e-6))
        force, torque = self.world.rotor_model(0, (0, 0, 0), (0, 0, 0), [hover] * 4 + [0] * 4)
        self.assertAlmostEqual(force[2], 9.81)
        self.assertAlmostEqual(torque[2], 0.0)
        with self.assertRaises(EngineError):
            self.world.rotor_model(9, (0, 0, 0), (0, 0, 0), [0] * 8)

    def test_min_separation(self):
        with self.assertRaisesRegex(EngineError, "aw_track_separation"):
            self.world.min_separation()           # off until asked
        self.world.track_separation()
        radius = 0.17 + 0.1016                    # arm + rotor radius by default
        self.assertAlmostEqual(self.world.min_separation()[0], 10 - 2 * radius)
        for _ in range(50):
            self.world.step({0: Command.velocity(0, 2), 1: Command.velocity(0, -2)})
        state = self.world.truth()
        gap = math.dist((state[0].x, state[0].y, state[0].z),
                        (state[1].x, state[1].y, state[1].z)) - 2 * radius
        measured = self.world.min_separation()
        self.assertEqual(measured[0], measured[1])
        self.assertAlmostEqual(measured[0], gap, places=1)
        self.assertLessEqual(measured[0], gap + 1e-12)

    def test_snapshot(self):
        for _ in range(30):
            self.world.step({0: Command.velocity(4, 1)})
        saved = self.world.snapshot()
        for _ in range(30):
            self.world.step({0: Command.velocity(-4, 1)})
        after = (self.world.truth(), self.world.truth4())
        self.world.restore(saved)
        for _ in range(30):
            self.world.step({0: Command.velocity(-4, 1)})
        self.assertEqual((self.world.truth(), self.world.truth4()), after)

    def test_kinds_of_other_models(self):
        with CEngine().create(scene(model=3)) as world:
            with self.assertRaisesRegex(EngineError, 'need "model": 4'):
                world.step({0: Command.motors(0, 0, 0, 0)})
            self.assertEqual(world.truth4()[0].q, (0.0, 0.0, 0.0, 0.0))


class TestAir(unittest.TestCase):
    def test_wind_waves_downwash_and_the_imu(self):
        wave = {"k": [0.2, 0.0, 0.0], "e": [0.0, 1.0, 0.0], "amp": 2.0, "phase": 0.0,
                "omega": 0.0}
        scenario = scene(kinds={"q": {"imu": True}},
                         wind={"steady": [3, 0], "roughness": 0.1, "waves": [wave]})
        scenario["drones"][1].update(x=50, y=50, z=9.2)     # right under the other
        with CEngine().create(scenario, cheat=True) as world:
            obs = world.observations()[0]
            self.assertTrue(obs.specific_force)
            self.assertAlmostEqual(obs.az, 9.81)
            world.step({0: Command.velocity(0, 0), 1: Command.velocity(0, 0)})
            top, below = world.truth4()
            self.assertEqual(top.wake, 0.0)
            self.assertGreater(below.wake, 1.0)
        with CEngine().create(scenario, cheat=True) as world:
            world.override("no_downwash", 1)
            world.step({})
            self.assertEqual(world.truth4()[1].wake, 0.0)


class Forward(FleetController):
    name = "forward"

    def reset(self, info):
        self.drones = list(info["drones"])

    def step(self, observations):
        return {i: Command.velocity(2.0, 0.0) for i in self.drones}


class TestRun(unittest.TestCase):
    def test_run_with_an_ordinary_controller(self):
        result = run(scene(time_limit=4), Forward(), seed=1, record=False)
        self.assertEqual(result.metrics["end_reason"], "time_limit")
        self.assertEqual(result.metrics["collisions"], 0)
        self.assertGreater(result.metrics["path_length_total"], 10)


if __name__ == "__main__":
    unittest.main()
