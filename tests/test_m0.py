import json
import pathlib
import sys
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "python"))

from aeroweave import CEngine, EngineError
from aeroweave.cengine import API_VERSION

SCENARIO_PATH = ROOT / "scenarios" / "one-drone-waypoint.json"


class TestM0(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.engine = CEngine()
        cls.scenario_text = SCENARIO_PATH.read_text(encoding="utf-8")

    def test_api_version(self):
        self.assertEqual(self.engine.api_version(), API_VERSION)

    def test_engine_version(self):
        version = self.engine.version()
        self.assertIsInstance(version, str)
        self.assertTrue(len(version) > 0)

    def test_build_info(self):
        self.assertIn("g++", self.engine.build_info())

    def test_create_and_time_zero(self):
        with self.engine.create(self.scenario_text, seed=1) as w:
            self.assertEqual(w.time(), 0.0)

    def test_create_from_dict(self):
        w = self.engine.create(json.loads(self.scenario_text), seed=2)
        self.assertEqual(w.time(), 0.0)
        w.close()

    def test_close_twice(self):
        w = self.engine.create(self.scenario_text)
        w.close()
        w.close()

    def test_closed_world_raises(self):
        w = self.engine.create(self.scenario_text)
        w.close()
        with self.assertRaises(EngineError):
            w.time()

    def test_bad_scenario_raises(self):
        with self.assertRaises(EngineError) as cm:
            self.engine.create("{}")
        self.assertIn("format", str(cm.exception))

    def test_bad_dll_path(self):
        with self.assertRaises(EngineError):
            CEngine(dll_path=ROOT / "build" / "missing.dll")


if __name__ == "__main__":
    unittest.main()
