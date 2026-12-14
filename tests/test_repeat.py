"""Same seed, same run, with the real engine. Build it first (build.ps1)."""

import hashlib
import pathlib
import sys
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
for folder in ("python", "examples"):
    sys.path.insert(0, str(ROOT / folder))

from aeroweave import run
from go_to_waypoint import GoToWaypoint

SCENARIO = ROOT / "scenarios" / "one-drone-waypoint.json"


class TestRepeat(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        temp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(temp.cleanup)
        cls.first, cls.again, cls.other = [
            run(SCENARIO, GoToWaypoint, seed, runs_dir=temp.name) for seed in (7, 7, 8)]

    @staticmethod
    def frames_hash(result):
        return hashlib.sha256((result.path / "frames.jsonl").read_bytes()).hexdigest()

    def test_same_seed_is_identical(self):
        self.assertEqual(self.frames_hash(self.first), self.frames_hash(self.again))

    def test_other_seed_differs(self):
        self.assertNotEqual(self.frames_hash(self.first), self.frames_hash(self.other))

    def test_waypoint_reached(self):
        self.assertEqual(self.first.verdict, "pass", self.first.metrics)
        self.assertEqual(self.first.metrics["waypoints_reached"], 1)


if __name__ == "__main__":
    unittest.main()
