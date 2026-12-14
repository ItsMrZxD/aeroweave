"""Engine model 2 seen from Python (docs/review-fix-2-spec.md, part A): the
"model" key, what runs and found scenarios record, the new faults and pinned
frames. The physics and the draws are tested in core/tests/test_model2.cpp."""

import hashlib
import json
import math
import pathlib
import sys
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "python"))
sys.path.insert(0, str(ROOT / "tests"))

from aeroweave import (CEngine, Command, DroneController, EngineError, InjectAt,
                       ScenarioError, ToyEngine, load_scenario, run,
                       validate_scenario)
from aeroweave import cengine
from pinned import check_pinned_hash

SCENARIOS = ROOT / "scenarios"


def scenario(**changes):
    found = {
        "format": 1, "name": "model-two", "world": {"width": 40, "height": 40},
        "time_limit": 2,
        "drone_types": {"quad": {"sensors": {"position_noise": 0,
                                             "range": {"beams": 8, "noise": 0}}}},
        "drones": [{"id": 0, "type": "quad", "x": 10, "y": 20}],
    }
    found.update(changes)
    return found


class Still(DroneController):
    def step(self, obs):
        return Command.velocity(0, 0)


class Circle(DroneController):
    """Commands that depend on nothing but the drone and the step."""

    def reset(self, drone_id, info):
        self.id, self.k = drone_id, 0

    def step(self, obs):
        phase = 0.01 * self.k + self.id
        self.k += 1
        return Command.velocity(3 * math.cos(phase), 3 * math.sin(phase))


class Base(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.temp = pathlib.Path(temp.name)

    def meta(self, sc, engine, **kw):
        result = run(sc, Still, 1, engine=engine, runs_dir=self.temp, **kw)
        return json.loads((result.path / "meta.json").read_text(encoding="utf-8"))


class TestScenarioKeys(unittest.TestCase):
    def test_model(self):
        for model in (1, 2, 3):
            validate_scenario(scenario(model=model))
        for wrong in (0, 4, 1.5, "2", True, None, [2]):
            with self.subTest(wrong=wrong), self.assertRaises(ScenarioError):
                validate_scenario(scenario(model=wrong))

    def test_max_bank_and_faults(self):
        sc = scenario(faults=[{"at": 0, "drone": 0, "fault": "gps_jump"},
                              {"at": 0, "drone": 0, "fault": "range_burst", "beam": 1,
                               "strength": 0.5}])
        sc["drone_types"]["quad"]["max_bank"] = 0.5
        validate_scenario(sc)

    def test_found_scenarios_stay_on_model_1(self):
        files = sorted((SCENARIOS / "found").glob("*.json"))
        self.assertTrue(files)
        for file in files:
            # v1 found scenarios stay on model 1; v2 defense blind spots are model 3.
            expected = 3 if file.name.startswith("found-blindspot") else 1
            self.assertEqual(load_scenario(file)["model"], expected, file.name)


class TestToyEngine(Base):
    def test_model_1(self):
        self.assertEqual(self.meta(scenario(), ToyEngine())["model"], 1)
        self.assertEqual(self.meta(scenario(model=1), ToyEngine())["model"], 1)

    def test_refuses_model_2_only_if_asked(self):
        with self.assertRaises(EngineError):
            ToyEngine().create(scenario(model=2))


class TestRealEngine(Base):
    def setUp(self):
        super().setUp()
        self.engine = CEngine()

    def test_version(self):
        self.assertEqual(self.engine.api_version(), 11)
        self.assertEqual(self.engine.version(), "0.3.0")
        self.assertRegex(self.engine.build_info(), r", (ucrt|msvcrt|glibc \d+\.\d+)$")
        self.assertEqual(cengine.DEFAULT_DLL.name,
                         "aeroweave_core.dll" if sys.platform == "win32"
                         else "libaeroweave_core.so")

    def test_model_version_and_meta(self):
        for sc, model in ((scenario(), 2), (scenario(model=2), 2), (scenario(model=1), 1)):
            with self.engine.create(sc) as world:
                self.assertEqual(world.model_version(), model)
            self.assertEqual(self.meta(sc, self.engine)["model"], model)

    def test_restore_across_models(self):
        with self.engine.create(scenario(model=1)) as old, \
                self.engine.create(scenario(model=2)) as new:
            with self.assertRaisesRegex(EngineError, "engine model"):
                new.restore(old.snapshot())

    def test_inject_at_the_new_faults(self):
        class Watch:
            def __init__(self):
                self.world, self.errors, self.beams = None, [], []

            def before_step(self, t, view):
                self.world = view._world

            def after_step(self, t, truth, events):
                obs = self.world.observations()[0]
                self.errors.append(math.hypot(obs.x - truth[0].x, obs.y - truth[0].y))
                self.beams.append(obs.ranges)

        watch = Watch()
        run(scenario(), Still, 1, engine=self.engine, record=False,
            hooks=[InjectAt(0.5, "gps_jump", 0, duration=0.5),
                   InjectAt(1.5, "range_burst", 0, strength=0.5, beam=0), watch])
        self.assertAlmostEqual(max(watch.errors), 3.0)
        self.assertAlmostEqual(watch.errors[0], 0.0)
        before, after = watch.beams[0], watch.beams[-1]
        for beam in range(8):
            share = 0.5 if beam in (7, 0, 1) else 1.0
            self.assertAlmostEqual(after[beam], share * before[beam], msg=beam)


class TestPinnedFrames(Base):
    """frames.jsonl of a run with wind, random faults and radio loss. The model 1
    hash is what engine 0.0.1 (commit 65d758e) wrote."""

    MODEL_1 = "75373276927cf89749e987e00b3d24c0d8e2507b4d577e8ddd1e53d3ea0eb07a"
    MODEL_2 = "e6f3afca91f87769516c290f2547a26909e634ae27d21bdf53b0c620e8fa8d7b"

    def frames(self, model):
        sc = load_scenario(SCENARIOS / "faults-flock.json")
        sc.update(model=model, time_limit=10)
        result = run(sc, Circle, 3, engine=CEngine(), runs_dir=self.temp,
                     record_obs=True)
        return hashlib.sha256((result.path / "frames.jsonl").read_bytes()).hexdigest()

    def test_model_1(self):
        check_pinned_hash(self, "py/faults-flock/seed3/model1/frames", self.MODEL_1,
                          self.frames(1))

    def test_model_2(self):
        check_pinned_hash(self, "py/faults-flock/seed3/model2/frames", self.MODEL_2,
                          self.frames(2))


if __name__ == "__main__":
    unittest.main()
