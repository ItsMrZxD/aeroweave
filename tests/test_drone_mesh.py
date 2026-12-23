"""tools/drone_mesh.py leaves out the floor a model file may carry."""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))

from drone_mesh import drop_floor_sheet


def square(half, z):
    a, b, c, d = (-half, -half, z), (half, -half, z), (half, half, z), (-half, half, z)
    return [[a, b, c], [a, c, d]]


def box(half):
    """A cube: its top and bottom are level and as wide as the whole, but no floor."""
    sides = []
    for k in (-half, half):
        for x, y in ((0, 1), (1, 0)):
            def at(u, v):
                p = [0.0, 0.0, v]
                p[x], p[y] = k, u
                return tuple(p)
            sides += [[at(-half, -half), at(half, -half), at(half, half)],
                      [at(-half, -half), at(half, half), at(-half, half)]]
    return square(half, -half) + square(half, half) + sides


class FloorSheet(unittest.TestCase):
    def test_floor_under_a_drone_is_left_out(self):
        self.assertEqual(drop_floor_sheet(box(1.0) + square(5.0, -1.0)), box(1.0))

    def test_a_models_own_faces_stay(self):
        self.assertEqual(drop_floor_sheet(box(1.0)), box(1.0))


if __name__ == "__main__":
    unittest.main()
