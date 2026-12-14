"""Usability round 1, part A: install files, per-drone outcomes and InjectAt
(docs/usability-1-spec.md). Most tests need no DLL; the last class does."""

import dataclasses
import json
import os
import pathlib
import subprocess
import sys
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
for folder in ("python", "tests"):
    sys.path.insert(0, str(ROOT / folder))

import aeroweave
from aeroweave import (CEngine, Command, DroneController, DroneOutcome, EngineError,
                       InjectAt, run)
from aeroweave.cengine import DEFAULT_DLL
from aeroweave.hooks import InjectAt as HooksInjectAt
from fake_engine import FakeEngine

EAST = Command.velocity(10, 0)


def scenario(drones=((10, 10), (10, 20)), kind=None, **changes):
    """Drones at these places, 10 Hz, 4 s."""
    base = {
        "format": 1, "name": "u1", "world": {"width": 100, "height": 100},
        "control_hz": 10, "time_limit": 4,
        "drone_types": {"quad": kind or {"max_speed": 10, "max_accel": 100}},
        "drones": [{"id": i, "type": "quad", "x": x, "y": y}
                   for i, (x, y) in enumerate(drones)],
    }
    base.update(changes)
    return base


class East(DroneController):
    def step(self, obs):
        return EAST


class Still(DroneController):
    def step(self, obs):
        return Command.velocity(0, 0)


class Broken(DroneController):
    def step(self, obs):
        raise RuntimeError("broken")


class Base(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.runs = pathlib.Path(temp.name) / "runs"

    def run_it(self, sc, controller=East, engine=None, **kw):
        return run(sc, controller, 0, engine=engine or FakeEngine(),
                   runs_dir=self.runs, **kw)

    @staticmethod
    def lines(result, filename):
        text = (result.path / filename).read_text(encoding="utf-8")
        return [json.loads(line) for line in text.splitlines()]

    def faults(self, result):
        return [(e["type"], round(e["t"], 6), e["drone"], e["fault"])
                for e in self.lines(result, "events.jsonl")
                if e["type"] in ("fault", "fault_end")]


class TestDroneOutcomes(Base):
    def test_active_and_waypoints(self):
        mission = {"waypoints": [{"drone": 0, "x": 15, "y": 10},
                                 {"drone": 0, "x": 90, "y": 90}]}
        result = self.run_it(scenario(mission=mission, time_limit=1))
        self.assertEqual(result.drones, {
            0: DroneOutcome("active", None, None, None, 1, 2),
            1: DroneOutcome("active", None, None, None, 0, 0)})

    def test_crash_into_a_drone(self):
        engine = FakeEngine(crash={5: [(0, 1)]})
        result = self.run_it(scenario(drones=((10, 10), (10, 20), (10, 30))),
                             engine=engine)
        for i, other in ((0, 1), (1, 0)):
            d = result.drones[i]
            self.assertEqual((d.state, d.lost_cause, d.hit),
                             ("crashed", "crash", f"drone {other}"))
            self.assertAlmostEqual(d.lost_at, 0.5)
        self.assertEqual(result.drones[2].state, "active")

    def test_battery_lands(self):
        kind = {"max_speed": 10, "battery": {"hover_drain": 0.6}}
        d = self.run_it(scenario(kind=kind)).drones[0]
        self.assertEqual((d.state, d.lost_cause, d.hit), ("landed", "battery", None))
        self.assertGreater(d.lost_at, 1.5)

    def test_failure_is_lost(self):
        result = self.run_it(scenario(), hooks=[InjectAt(1.0, "drone_failure", 1)])
        d = result.drones[1]
        self.assertEqual((d.state, d.lost_cause, d.hit), ("lost", "failure", None))
        self.assertAlmostEqual(d.lost_at, 1.0, delta=0.11)
        self.assertEqual(result.drones[0].state, "active")

    def test_edge_does_not_stop_a_drone(self):
        result = self.run_it(scenario(), engine=FakeEngine(collide_at={3}))
        self.assertEqual((result.drones[0].state, result.drones[0].hit),
                         ("active", "edge"))

    def test_controller_error(self):
        result = self.run_it(scenario(), Broken)
        self.assertEqual(result.verdict, "error")
        self.assertEqual([d.state for d in result.drones.values()], ["active"] * 2)

    def test_drones_json(self):
        result = self.run_it(scenario(), engine=FakeEngine(crash={5: [(0, 1)]}))
        text = (result.path / "drones.json").read_text(encoding="utf-8")
        data = json.loads(text)
        self.assertEqual(data["format"], 1)
        self.assertEqual(data["drones"], {str(i): dataclasses.asdict(d)
                                          for i, d in result.drones.items()})

    def test_without_recording(self):
        result = self.run_it(scenario(), record=False)
        self.assertIsNone(result.path)
        self.assertEqual(sorted(result.drones), [0, 1])
        self.assertFalse(self.runs.exists())

    def test_skipped_frames_do_not_matter(self):
        every = self.run_it(scenario(), engine=FakeEngine(crash={5: [(0, 1)]}))
        some = self.run_it(scenario(), engine=FakeEngine(crash={5: [(0, 1)]}),
                           record_every=7)
        self.assertEqual(every.drones, some.drones)

    def test_frozen(self):
        d = self.run_it(scenario()).drones[0]
        with self.assertRaises(dataclasses.FrozenInstanceError):
            d.state = "crashed"


class TestInjectAt(Base):
    def test_exported(self):
        self.assertIs(InjectAt, HooksInjectAt)
        for name in ("InjectAt", "DroneOutcome"):
            self.assertIn(name, aeroweave.__all__)

    def test_injects_once(self):
        result = self.run_it(scenario(), hooks=[InjectAt(1.0, "gps_dropout", 0, 2.0)])
        found = self.faults(result)
        self.assertEqual([(f[0], f[2], f[3]) for f in found],
                         [("fault", 0, "gps_dropout"), ("fault_end", 0, "gps_dropout")])
        self.assertAlmostEqual(found[1][1] - found[0][1], 2.0, delta=0.11)
        self.assertEqual(result.metrics["faults"], {"gps_dropout": 1})

    def test_first_step_at_or_after_t(self):
        calls = []

        class View:
            def inject(self, *fault):
                calls.append((now, fault))

        hook = InjectAt(0.3, "radio_loss", 2, 1.0, 0.5, 3)
        for now in (0.0, 0.1, 0.2, 0.1 * 3 - 1e-12, 0.4):
            hook.before_step(now, View())
        self.assertEqual(calls, [(0.1 * 3 - 1e-12, ("radio_loss", 2, 1.0, 0.5, 3))])
        # A time between two steps means the later one; reset arms it again.
        hook, calls[:] = InjectAt(0.25, "radio_loss", 0), []
        for _ in range(2):
            hook.reset({})
            for now in (0.2, 0.3, 0.4):
                hook.before_step(now, View())
        self.assertEqual([c[0] for c in calls], [0.3, 0.3])

    def test_reused_across_runs(self):
        hook = InjectAt(1.0, "gps_dropout", 0, 1.0)
        first = self.run_it(scenario(), hooks=[hook])
        second = self.run_it(scenario(), hooks=[hook])
        self.assertEqual(self.faults(first), self.faults(second))
        self.assertEqual(len(self.faults(second)), 2)

    def test_two_of_them(self):
        hooks = [InjectAt(1.0, "gps_dropout", 0), InjectAt(2.0, "gps_dropout", 1)]
        result = self.run_it(scenario(), hooks=hooks)
        self.assertEqual([f[2] for f in self.faults(result)], [0, 1])


class TestInstall(unittest.TestCase):
    def help_text(self, module):
        env = {**os.environ, "PYTHONPATH": str(ROOT / "python")}
        with tempfile.TemporaryDirectory() as elsewhere:
            done = subprocess.run(
                [sys.executable, "-m", module, "--help"], cwd=elsewhere, env=env,
                capture_output=True, text=True, timeout=60)
        self.assertEqual(done.returncode, 0, done.stderr)
        return done.stdout

    def test_experiment_help(self):
        self.assertIn("experiments/<name>.json", self.help_text("aeroweave.experiment"))

    def test_search_help(self):
        self.assertIn("searches/<name>.json", self.help_text("aeroweave.search"))

    def test_pyproject(self):
        try:
            import tomllib
        except ImportError:
            self.skipTest("tomllib needs Python 3.11")
        data = tomllib.loads((ROOT / "pyproject.toml").read_text(encoding="utf-8"))
        self.assertEqual(data["project"]["dependencies"], [])
        self.assertEqual(data["tool"]["setuptools"]["packages"]["find"]["where"],
                         ["python"])
        for name, target in data["project"]["scripts"].items():
            module, function = target.split(":")
            self.assertEqual(name, module.replace(".", "-"))
            __import__(module)
            self.assertTrue(callable(getattr(sys.modules[module], function)))

    def test_missing_dll_says_build(self):
        with self.assertRaisesRegex(EngineError, r"build\.ps1"):
            CEngine(ROOT / "build" / "no_such.dll")


@unittest.skipUnless(DEFAULT_DLL.exists(), "no engine DLL")
class TestRealEngine(Base):
    def test_obstacle_edge_and_drone(self):
        # Drone 0 flies into a box, drone 1 to the edge, drones 2 and 3 into each other.
        class Head(DroneController):
            def reset(self, drone_id, info):
                self.command = Command.velocity(-10 if drone_id == 3 else 10, 0)

            def step(self, obs):
                return self.command

        sc = scenario(drones=((10, 10), (80, 30), (10, 50), (30, 50)),
                      obstacles=[{"type": "rect", "x": 20, "y": 5, "w": 5, "h": 10}])
        drones = self.run_it(sc, Head, engine=CEngine()).drones
        self.assertEqual([(d.state, d.lost_cause, d.hit) for d in drones.values()],
                         [("crashed", "crash", "obstacle"), ("active", None, "edge"),
                          ("crashed", "crash", "drone 3"), ("crashed", "crash", "drone 2")])

    def test_inject_at_lasts_its_duration(self):
        result = self.run_it(scenario(), Still, engine=CEngine(),
                             hooks=[InjectAt(1.0, "gps_dropout", 0, 2.0)])
        found = self.faults(result)
        self.assertEqual([f[0] for f in found], ["fault", "fault_end"])
        self.assertAlmostEqual(found[0][1], 1.0, delta=0.11)
        self.assertAlmostEqual(found[1][1] - found[0][1], 2.0, delta=0.11)

    def test_failure_is_lost(self):
        d = self.run_it(scenario(), Still, engine=CEngine(),
                        hooks=[InjectAt(1.0, "drone_failure", 0)]).drones[0]
        self.assertEqual((d.state, d.lost_cause), ("lost", "failure"))


if __name__ == "__main__":
    unittest.main()
