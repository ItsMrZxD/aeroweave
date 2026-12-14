"""Voxel occupancy collision (docs/p2-spec.md, P2b) through the Python bindings: the
tower proof. The engine rules are tested in core/tests/test_voxels.cpp."""

import pathlib
import sys
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "python"))

from aeroweave import CEngine, Command, EngineError
from aeroweave.engine import pack_voxels
from aeroweave.types import DRONE_CRASHED, EV_COLLISION, HIT_OBSTACLE

# A solid tower: x 40..46, y 40..46, z 0..10.
SHAPE = (6, 6, 10)
TOWER = [(i, j, k) for i in range(6) for j in range(6) for k in range(10)]


def scenario(x, y, z, beams=1):
    return {
        "format": 1, "name": "tower", "model": 3, "time_limit": 60,
        "world": {"width": 100, "height": 100, "ceiling": 40},
        "drone_types": {"quad": {
            "radius": 0.5, "max_speed": 8, "max_accel": 5, "response_time": 0.2,
            "baro_noise": 0, "baro_drift": 0, "range_down": True,
            "sensors": {"position_noise": 0, "velocity_noise": 0, "heading_noise": 0,
                        "range": {"beams": beams, "fov": 0.001, "max_range": 38,
                                  "noise": 0}}}},
        "drones": [{"id": 0, "type": "quad", "x": x, "y": y, "z": z}],
    }


class TestPack(unittest.TestCase):
    def test_bit_order(self):
        # Bit n = (ix * ny + iy) * nz + iz, least significant bit first.
        self.assertEqual(pack_voxels((2, 2, 2), [(0, 0, 0)]), bytes([1]))
        self.assertEqual(pack_voxels((2, 2, 2), [(0, 0, 1)]), bytes([2]))
        self.assertEqual(pack_voxels((2, 2, 2), [(1, 1, 1)]), bytes([128]))
        self.assertEqual(len(pack_voxels((3, 3, 3), [])), 4)
        with self.assertRaises(EngineError):
            pack_voxels((2, 2, 2), [(2, 0, 0)])


class TestTowerProof(unittest.TestCase):
    def tower(self, world):
        world.set_voxels((40, 40, 0), 1.0, SHAPE, pack_voxels(SHAPE, TOWER))

    def test_beam_reads_the_distance_to_the_wall(self):
        with CEngine().create(scenario(30, 43, 5)) as world:
            self.assertAlmostEqual(world.ranges()[0][0], 38.0)  # nothing yet
            self.tower(world)
            level, down = world.ranges()[0]
            self.assertAlmostEqual(level, 10.0, places=9)
            self.assertAlmostEqual(down, 5.0, places=9)

    def test_beam_down_onto_the_top(self):
        with CEngine().create(scenario(43, 43, 15)) as world:
            self.tower(world)
            self.assertAlmostEqual(world.ranges()[0][1], 5.0, places=9)

    def test_drone_stops_at_the_wall(self):
        with CEngine().create(scenario(30, 43, 5)) as world:
            self.tower(world)
            for _ in range(400):
                world.step({0: Command.velocity(8, 0, 0)})
                if world.done():
                    break
            state = world.truth()[0]
            self.assertEqual(state.status, DRONE_CRASHED)
            self.assertGreaterEqual(state.x, 39.5 - 1e-9)
            self.assertLess(state.x, 40.0)
            hits = [e for e in world.events() if e.type == EV_COLLISION]
            self.assertEqual(len(hits), 1)
            self.assertEqual(hits[0].value, HIT_OBSTACLE)

    def test_errors(self):
        with CEngine().create(scenario(30, 43, 5)) as world:
            with self.assertRaises(EngineError):  # one byte short
                world.set_voxels((40, 40, 0), 1.0, SHAPE, pack_voxels(SHAPE, TOWER)[:-1])
            self.tower(world)
            world.step({})
            with self.assertRaises(EngineError):  # after the first step
                self.tower(world)
        with CEngine().create(scenario(43, 43, 5)) as world:
            with self.assertRaises(EngineError):  # starts inside
                self.tower(world)


if __name__ == "__main__":
    unittest.main()
