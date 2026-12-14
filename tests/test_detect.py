"""Detection sensors (docs/p4b-spec.md, P4b)."""

import json
import math
import pathlib
import sys
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "python"))
sys.path.insert(0, str(ROOT / "examples"))

from aeroweave import (ScenarioError, ScriptedPath, Sensor, SensorField, load_scenario,
                       run, validate_scenario)
from aeroweave.sensors_defense import cfar, clear_los, sensor_from
from aeroweave.types import DRONE_ACTIVE, DRONE_CRASHED, State

import detect_proof as proof

HELLO = ROOT / "scenarios" / "defense" / "hello.json"
POST = {"id": "a", "type": "radar", "x": 0, "y": 0, "range": 100}


def state(drone_id, x, y, z=0.0, status=DRONE_ACTIVE):
    return State(**{**dict.fromkeys(State.__dataclass_fields__, 0.0),
                    "drone_id": drone_id, "status": status, "x": x, "y": y, "z": z})


def look(scenario, truth, seed=0):
    field = SensorField(scenario, seed)
    field.after_step(0.1, truth, [])
    return field.detections


class TestSchema(unittest.TestCase):
    def bad(self, change):
        scenario = proof.defense_scenario(HELLO)
        change(scenario["sensors"])
        with self.assertRaises(ScenarioError):
            validate_scenario(scenario)

    def test_accepted(self):
        validate_scenario(proof.defense_scenario(HELLO))

    def test_bad_values(self):
        for key in ("id", "type", "x", "y", "range"):
            self.bad(lambda s: s[0].pop(key))
        self.bad(lambda s: s[0].update(type="sonar"))
        self.bad(lambda s: s[0].update(range=0))
        self.bad(lambda s: s[0].update(miss_prob=-0.1))
        self.bad(lambda s: s[0].update(detection="magic"))
        self.bad(lambda s: s[0].update(occlusion=1))
        self.bad(lambda s: s[0].update(fov={"azimuth": 1}))
        self.bad(lambda s: s[0].update(noise=1))
        self.bad(lambda s: s[1].update(id=s[0]["id"]))

    def test_type_defaults_and_overrides(self):
        radar = sensor_from(POST)
        self.assertIsInstance(radar, Sensor)
        self.assertEqual((radar.range, radar.fov_az), (100, math.pi))
        camera = sensor_from({**POST, "type": "camera", "fov": {"az": 0.1}})
        self.assertEqual((camera.fov_az, camera.fov_el), (0.1, math.radians(20)))


class TestGeometry(unittest.TestCase):
    def test_only_live_drones_in_drone_order(self):
        found = look({"model": 3, "sensors": [POST]},
                     [state(2, 5, 0), state(1, 0, 5), state(0, 3, 3, status=DRONE_CRASHED)])
        self.assertEqual([d.drone for d in found], [1, 2])
        self.assertAlmostEqual(found[0].bearing, math.pi / 2)
        self.assertAlmostEqual(found[0].range, 5.0)

    def test_view_across_the_back(self):
        post = {**POST, "bearing": math.pi, "fov": {"az": 0.2}}
        found = look({"model": 3, "sensors": [post]},
                     [state(0, -10, 1), state(1, -10, -1), state(2, 10, 0)])
        self.assertEqual([d.drone for d in found], [0, 1])

    def test_two_dimensions_ignore_height(self):
        post = {**POST, "fov": {"el": 0.1}}
        found, = look({"model": 2, "sensors": [post]}, [state(0, 3, 4, 50)])
        self.assertEqual((found.elevation, found.range), (0.0, 5.0))
        self.assertEqual(look({"model": 3, "sensors": [post]}, [state(0, 3, 4, 50)]), [])

    def test_thin_slanted_wall(self):
        wall = {"type": "polygon", "points": [[0, 4], [10, 6], [10, 6.01], [0, 4.01]],
                "z0": 0, "z1": 5}
        scenario = {"model": 3, "obstacles": [wall]}
        self.assertFalse(clear_los((5, 0, 1), (5, 10, 1), scenario))
        self.assertTrue(clear_los((5, 0, 8), (5, 10, 8), scenario))       # over it
        self.assertFalse(clear_los((5, 0, 8), (5, 10, 0), scenario))      # down into it
        self.assertTrue(clear_los((20, 0, 1), (20, 10, 1), scenario))     # past its end
        self.assertTrue(clear_los((5, 5, 5.0), (5, 5, 9.0), scenario))    # on its top
        self.assertFalse(clear_los((5, 0, 8), (5, 10, 8), {**scenario, "model": 2}))

    def test_touching_a_wall_does_not_block(self):
        scenario = {"model": 3, "obstacles": [{"type": "rect", "x": 0, "y": 0, "w": 1,
                                               "h": 1}]}
        self.assertTrue(clear_los((1, 0.5, 1), (5, 0.5, 1), scenario))
        self.assertFalse(clear_los((-1, 0.5, 1), (5, 0.5, 1), scenario))

    def test_voxels(self):
        with tempfile.TemporaryDirectory() as folder:
            scenario = {"model": 3, "world": {"file": str(proof.voxel_world(folder))}}
            self.assertFalse(clear_los((60, 10, 0), (60, 40, 10), scenario))
            self.assertTrue(clear_los((60, 10, 30), (60, 40, 30), scenario))
            # An end in a solid cell does not block itself.
            self.assertTrue(clear_los((60, 24.5, 5), (60, 10, 5), scenario))
            self.assertTrue(clear_los((60, 26, 5), (60, 40, 5), scenario))


class TestProof(unittest.TestCase):
    def test_1_rates(self):
        found, alarms, share = proof.rates(range(20))
        self.assertGreater(share, 0.3)
        self.assertLess(share, 0.9)         # it does cross the view's edges
        for got, want in ((found, 1 - proof.MISS), (alarms, proof.FALSE_ALARMS)):
            half = (got["ci_high"] - got["ci_low"]) / 2
            # 1.5 half-widths: about a 3 sigma bound.
            self.assertLess(abs(got["mean"] - want), 1.5 * half)

    def test_2_noise(self):
        sigma, n = proof.noise(0)
        self.assertGreater(n, 3000)
        for got, want in zip(sigma, (proof.ANGLE_NOISE, proof.ANGLE_NOISE,
                                     proof.RANGE_NOISE)):
            self.assertAlmostEqual(got / want, 1.0, delta=0.05)

    def test_3_gates(self):
        seen = proof.gates(0)
        for name, count in seen.items():
            if name in proof.HIDDEN:
                self.assertEqual(count, 0, name)
            else:
                self.assertEqual(count, 100, name)

    def test_4_same_seed_same_bytes(self):
        scenario = proof.defense_scenario(HELLO)
        with tempfile.TemporaryDirectory() as folder:
            files = [(proof.watched(scenario, seed, folder, name).run.path
                      / "detections.jsonl").read_bytes()
                     for seed, name in ((0, "a"), (0, "b"), (1, "c"))]
        self.assertEqual(files[0], files[1])
        self.assertNotEqual(files[0], files[2])
        lines = [json.loads(line) for line in files[0].decode().splitlines()]
        self.assertEqual(set(lines[0]), {"t", "sensor", "drone", "bearing", "elevation",
                                         "range", "false"})
        self.assertEqual([d["t"] for d in lines], sorted(d["t"] for d in lines))
        self.assertTrue(any(d["false"] and d["drone"] is None for d in lines))

    def test_a_field_can_be_used_again(self):
        scenario = proof.defense_scenario(HELLO)
        scenario["time_limit"] = 2
        field = SensorField(scenario, 3)
        takes = []
        for _ in range(2):
            run(scenario, to_one_point, 3, record=False, hooks=[field])
            takes.append(field.detections)
        self.assertTrue(takes[0])
        self.assertEqual(takes[0], takes[1])

    def test_5_cfar(self):
        radar = sensor_from(POST)
        far, near = cfar(5000, radar), cfar(2500, radar)
        self.assertAlmostEqual(far[0], 1e-4 ** (1 / 21))
        self.assertAlmostEqual(far[1], 1 / math.sqrt(20))
        self.assertAlmostEqual(near[0], 1e-4 ** (1 / 321))
        self.assertAlmostEqual(near[1], 1 / math.sqrt(320))
        acoustic = sensor_from({**POST, "type": "acoustic"})
        self.assertAlmostEqual(cfar(150, acoustic)[1], 1 / math.sqrt(80))

    def test_5_cfar_is_used(self):
        post = {**POST, "detection": "cfar", "range_ref": 20, "miss_prob": 1.0}
        field = SensorField({"model": 3, "sensors": [post]}, 0)
        for _ in range(2000):
            field.after_step(0.0, [state(0, 20, 0), state(1, 80, 0)], [])
        near, far = (sum(d.drone == i for d in field.detections) / 2000 for i in (0, 1))
        self.assertAlmostEqual(near, 1e-4 ** (1 / 21), delta=0.04)
        self.assertLess(far, 0.01)

    def test_6_the_flight_is_unchanged(self):
        scenario = proof.defense_scenario(HELLO)
        scenario["time_limit"] = 3
        plain = {k: v for k, v in scenario.items() if k != "sensors"}
        with tempfile.TemporaryDirectory() as folder:
            runs = [run(s, to_one_point, 0, runs_dir=folder, name=name,
                        hooks=hooks)
                    for s, name, hooks in ((plain, "a", ()), (scenario, "b", ()),
                                           (scenario, "c", [SensorField(scenario, 0)]))]
            for file in ("frames.jsonl", "events.jsonl"):
                self.assertEqual(len({(r.path / file).read_bytes() for r in runs}), 1,
                                 file)
            self.assertFalse((runs[2].path / "detections.jsonl").exists())

    def test_no_sensors_no_file(self):
        with tempfile.TemporaryDirectory() as folder:
            scenario = load_scenario(HELLO)
            scenario["time_limit"] = 1
            result = proof.watched(scenario, 0, folder, "none")
            self.assertFalse((result.run.path / "detections.jsonl").exists())
            self.assertNotIn("sensors", result.run.metrics["hooks"])


def to_one_point():
    return ScriptedPath([(40.0, 30.0, 8.0)])


if __name__ == "__main__":
    unittest.main()
