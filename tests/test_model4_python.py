"""The Python package around engine model 4 (docs/model4.md): a model 4 run
is a full 3D run. Recording and the readers of a run folder, the black box and
counterfactual replay, the training environment, voxel worlds, the closest approach,
the rotor faults' listing, the defense lab and the assurance layer."""

import base64
import json
import math
import pathlib
import random
import sys
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "python"))
sys.path.insert(0, str(ROOT / "examples"))

from aeroweave import (AeroEnv, AeroVecEnv, FaultSchedule, ScenarioError, SensorField,
                       TeamDefender, TeamRunner, ToyEngine, Trace, check_spec, fault,
                       load_scenario, load_specs, qualify, run)
from aeroweave.cengine import CEngine
from aeroweave.command import Command
from aeroweave.controller import DroneController, FleetController
from aeroweave.engine import pack_voxels
from aeroweave.evidence import domain_of
from aeroweave.falsify import violation_rate
from aeroweave.mcap import export
from aeroweave.metrics import Separation, deterministic
from aeroweave.models import is_3d, model_of
from aeroweave.oracle import Spec, always, pred
from aeroweave.types import CMD_ATTITUDE, CMD_VELOCITY
from couriers import BlindCourier, Courier
from go_to_waypoint import GoToWaypoint
from orca import Orca


def scene(model=4, **more):
    """Two drones that swap places, a little apart so that both controllers get by."""
    scenario = {
        "format": 1, "name": "four", "model": model,
        "world": {"width": 40, "height": 20, "ceiling": 30}, "time_limit": 12,
        "drone_types": {"q": {"sensors": {"neighbour_range": 15, "position_noise": 0.1}}},
        "drones": [{"id": 0, "type": "q", "x": 8, "y": 9, "z": 10},
                   {"id": 1, "type": "q", "x": 20, "y": 11, "z": 10, "heading": 3.14159}],
        "mission": {"waypoints": [{"drone": 0, "x": 20, "y": 9, "radius": 1.0},
                                  {"drone": 1, "x": 8, "y": 11, "radius": 1.0}]},
    }
    scenario.update(more)
    return scenario


def head_on(**more):
    return scene(time_limit=8, drones=[
        {"id": 0, "type": "q", "x": 8, "y": 10, "z": 10},
        {"id": 1, "type": "q", "x": 20, "y": 10, "z": 10, "heading": 3.14159}],
        mission={"waypoints": [{"drone": 0, "x": 20, "y": 10},
                               {"drone": 1, "x": 8, "y": 10}]}, **more)


def lines(path):
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()]


class Tmp(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.folder = pathlib.Path(folder.name)


class TestModels(unittest.TestCase):
    def test_which_are_3d(self):
        self.assertEqual([is_3d({"model": m}) for m in (1, 2, 3, 4)],
                         [False, False, True, True])
        self.assertFalse(is_3d({}))             # the engine's default is 2
        for model in (2, 3, 4):
            with CEngine().create(scene(model=model)) as world:
                self.assertEqual((model_of(world), is_3d(world)), (model, model >= 3))


class TestRun(Tmp):
    def flown(self, controller, record):
        return run(scene(), controller, seed=2, runs_dir=self.folder, record=record)

    def test_ordinary_controllers(self):
        for controller in (GoToWaypoint, Orca):
            with self.subTest(controller.__name__):
                random.seed(1)
                recorded = self.flown(controller, True)
                unrecorded = self.flown(controller, False)
                self.assertEqual(deterministic(recorded.metrics),
                                 deterministic(unrecorded.metrics))
                metrics = recorded.metrics
                self.assertEqual(metrics["waypoints_reached"], 2)
                self.assertEqual(metrics["ground_crashes"], 0)
                self.assertAlmostEqual(metrics["mean_altitude"], 10, delta=1.0)
                self.assertGreater(metrics["path_length_total"], 20)

    def test_the_run_folder(self):
        result = self.flown(GoToWaypoint, True)
        meta = json.loads((result.path / "meta.json").read_text())
        self.assertEqual((meta["model"], meta["dims"]), (4, 3))
        frames = lines(result.path / "frames.jsonl")
        self.assertEqual(list(frames[0]), ["t", "truth", "cmd", "body"])
        self.assertEqual(len(frames[0]["truth"][0]), 10)
        for frame in frames:
            self.assertEqual([row[0] for row in frame["body"]], [0, 1])
            self.assertEqual([len(row) for row in frame["body"]], [16, 16])
            self.assertAlmostEqual(math.hypot(*frame["body"][0][1:5]), 1.0)
        first = frames[0]["body"][0]
        self.assertEqual(first[1:8], [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        self.assertGreater(first[8], 100)       # rotor 0 turns
        self.assertEqual(first[12:], [0.0] * 4)  # a quad has no rotors 4 to 7
        self.assertEqual(frames[1]["cmd"][0][:2], [0, CMD_VELOCITY])
        self.assertEqual([len(row) for row in frames[1]["cmd"]], [6, 6])

    def test_all_four_numbers_of_a_command(self):
        class Lean(FleetController):
            def step(self, observations):
                return {0: Command.attitude(0.1, 0.2, 0.3, 0.4),
                        1: Command.velocity(1.0, 0.0, 0.5)}

        result = run(scene(time_limit=0.2), Lean(), runs_dir=self.folder)
        rows = lines(result.path / "frames.jsonl")[1]["cmd"]
        self.assertEqual(rows, [[0, CMD_ATTITUDE, 0.1, 0.2, 0.3, 0.4],
                                [1, CMD_VELOCITY, 1.0, 0.0, 0.5, 0.0]])
        # Model 3 rows stay as they were.
        class Climb(FleetController):
            def step(self, observations):
                return {0: Command.velocity(1.0, 0.0, 0.5)}

        older = run(scene(model=3, time_limit=0.2), Climb(), runs_dir=self.folder)
        self.assertEqual(lines(older.path / "frames.jsonl")[1]["cmd"],
                         [[0, CMD_VELOCITY, 1.0, 0.0]])
        self.assertNotIn("body", lines(older.path / "frames.jsonl")[1])

    def test_a_number_that_is_not_finite(self):
        class Broken(DroneController):
            def step(self, obs):
                return Command.rates(0.0, 0.0, math.nan, 0.5)

        result = run(scene(time_limit=1), Broken, runs_dir=self.folder)
        self.assertEqual(result.verdict, "error")
        self.assertIn("finite", result.error)
        self.assertEqual(result.failures[0]["drone"], 0)

    def test_readers_of_the_run_folder(self):
        result = self.flown(GoToWaypoint, True)
        trace = Trace.from_run(result.path)
        self.assertTrue(trace.three_d)
        self.assertAlmostEqual(trace.drones[0][0].pos[2], 10.0)
        spec = Spec("height", "stays at its height",
                    always(pred("altitude_margin", ">=", 0.0, lo=5, hi=15)))
        self.assertTrue(check_spec(spec, trace).passed)
        written = export(result.path, self.folder / "run.mcap")
        self.assertGreater(written.stat().st_size, 1000)

    def test_closest_approach_is_not_above_the_recorded_samples(self):
        result = self.flown(GoToWaypoint, True)
        with CEngine().create(scene()) as world:
            start = Separation(three_d=True)
            start.add(world.truth())
            radii = sum(state.radius for state in world.truth())
        trace = Trace.from_run(result.path)
        closest = min(math.dist(s[0].pos, s[1].pos) for s in trace.drones)
        self.assertLessEqual(result.metrics["min_separation"], closest - radii + 1e-9)
        self.assertLessEqual(result.metrics["min_separation"], start.value)


class TestClosestApproach(unittest.TestCase):
    """Two drones that pass each other between two control steps."""

    # One control step in two seconds: they cross in the middle of a step, so the
    # samples before and after it are both metres apart.
    SCENE = {
        "format": 1, "name": "pass", "control_hz": 1, "time_limit": 4,
        "world": {"width": 100, "height": 40},
        "drone_types": {"q": {"radius": 0.3}},
        "drones": [{"id": 0, "type": "q", "x": 40, "y": 20},
                   {"id": 1, "type": "q", "x": 60, "y": 21}],
    }

    class Cross(FleetController):
        def step(self, observations):
            return {0: Command.velocity(8.0, 0.0), 1: Command.velocity(-8.0, 0.0)}

    def sampled_and_reported(self, model):
        scenario = dict(self.SCENE, model=model)
        with tempfile.TemporaryDirectory() as folder:
            result = run(scenario, self.Cross(), runs_dir=folder)
            frames = lines(result.path / "frames.jsonl")
        self.assertEqual(result.metrics["collisions"], 0)
        at = 4 if model >= 3 else 3         # vx, after x, y(, z)
        self.assertGreater(frames[-1]["truth"][0][at], 1.0)     # they flew
        sampled = min(math.hypot(a[2] - b[2], a[3] - b[3]) for a, b in
                      (frame["truth"] for frame in frames))
        return sampled, result.metrics["min_separation"]

    def test_a_pass_between_two_samples_is_seen(self):
        for model in (2, 3, 4):
            with self.subTest(model=model):
                sampled, reported = self.sampled_and_reported(model)
                radius = 0.3
                self.assertGreater(sampled - 2 * radius, 1.0)
                # They fly 1 m apart sideways: the gap is 1 m less both radii.
                self.assertAlmostEqual(reported, 1.0 - 2 * radius, delta=0.15)

    def test_without_the_engine_the_samples_count(self):
        scenario = dict(self.SCENE, model=1)
        result = run(scenario, self.Cross(), engine=ToyEngine(), record=False)
        self.assertGreater(result.metrics["min_separation"], 1.0)


class TestFailures(Tmp):
    def test_black_box_and_counterfactual_of_a_crash(self):
        result = run(head_on(), GoToWaypoint, seed=1, runs_dir=self.folder,
                     counterfactual=True, cf_replicas=5)
        self.assertEqual(result.metrics["collisions"], 2)
        self.assertEqual(len(result.failures), 2)
        for failure in result.failures:
            found = failure["counterfactual"]
            self.assertTrue(found["baseline_reproduced"])
            names = [t["name"] for t in found["tests"]]
            self.assertIn("perfect_neighbours", names)
            self.assertIn("no_downwash", names)
        self.assertIn("proven_causes", result.metrics)
        files = sorted((result.path / "blackbox").glob("d*.jsonl"))
        self.assertEqual(len(files), 2)
        entry = lines(files[0])[-1]
        self.assertEqual(len(entry["cmd"]), 5)          # kind, a, b, c, d
        self.assertIn("z", entry["truth"])
        self.assertIn("tilt", entry["truth"])


class TestEnv(Tmp):
    def test_reset_and_step(self):
        env = AeroEnv(scene(), seed=3, render_mode="run", runs_dir=self.folder)
        self.addCleanup(env.close)
        first, _info = env.reset()
        for _ in range(100):
            obs, _reward, terminated, truncated, info = env.step((3.0, 0.0, 0.0))
        self.assertFalse(terminated or truncated)
        self.assertGreater(info["truth"].x, 10)
        self.assertGreater(info["progress"], 0)
        self.assertEqual(env.reset(seed=3)[0], first)
        for _ in range(5):
            env.step((0.0, 0.0, 1.0))
        path = env.render()
        meta = json.loads((path / "meta.json").read_text())
        self.assertEqual((meta["model"], meta["dims"]), (4, 3))
        frames = lines(path / "frames.jsonl")
        self.assertEqual(len(frames), 6)
        self.assertEqual(len(frames[-1]["body"][0]), 16)
        self.assertEqual(len(frames[-1]["cmd"][0]), 6)

    def test_vector_env(self):
        with AeroVecEnv(scene(), 2, seed=1) as venv:
            venv.reset()
            obs, *_ = venv.step([(1.0, 0.0, 0.0), (0.0, 1.0, 0.0)])
            self.assertEqual(len(obs), 2)

    def test_needs_a_3d_scenario(self):
        with self.assertRaisesRegex(ValueError, "3D"):
            AeroEnv(scene(model=2))


class TestVoxels(Tmp):
    def world_file(self):
        """A wall of voxels across x = 14..15, up to 20 m."""
        shape = (40, 20, 30)
        bits = pack_voxels(shape, [(14, y, z) for y in range(20) for z in range(20)])
        path = self.folder / "wall.json"
        path.write_text(json.dumps({
            "format": 1, "size": {"width": 40, "height": 20, "ceiling": 30},
            "collision": {"voxels": {
                "origin": [0, 0, 0], "cell": 1.0, "nx": shape[0], "ny": shape[1],
                "nz": shape[2], "bits": base64.b64encode(bits).decode("ascii")}}}))
        return str(path)

    def test_a_model_4_drone_hits_voxels(self):
        scenario = scene(world={"file": self.world_file()})
        result = run(scenario, GoToWaypoint, seed=1, runs_dir=self.folder,
                     counterfactual=True, cf_replicas=2, cf_horizons=())
        self.assertEqual(result.metrics["collisions"], 2)
        self.assertEqual([d.hit for d in result.drones.values()], ["obstacle"] * 2)
        self.assertTrue(result.failures[0]["counterfactual"]["baseline_reproduced"])
        self.assertTrue((result.path / "world.json").is_file())
        self.assertFalse(SensorField(scenario, 0).geometry.clear((8, 9, 10), (20, 9, 10)))

    def test_older_models_still_refuse_voxels(self):
        with self.assertRaisesRegex(ScenarioError, "voxels"):
            run(scene(model=2, world={"file": self.world_file()}), GoToWaypoint,
                record=False)


class TestDefense3d(Tmp):
    """The defense lab needs no more than to see that model 4 is 3D."""

    def scenario(self, team):
        return scene(
            sensors=[{"id": "post", "type": "radar", "x": 1, "y": 1, "z": 0,
                      "range": 100, "fov": {"az": 3.14159, "el": 1.5}}],
            zones=[{"id": "yard", "shape": "box", "x": 30, "y": 0, "w": 10, "h": 20,
                    "z0": 0, "z1": 5}],
            drones=[{"id": 0, "type": "q", "x": 8, "y": 9, "z": 10, "team": team},
                    {"id": 1, "type": "q", "x": 8, "y": 15, "z": 2, "team": "defender"}],
            mission={"waypoints": [{"drone": 0, "x": 35, "y": 9}]}, time_limit=2)

    def test_height_counts(self):
        scenario = self.scenario("traffic")
        self.assertTrue(SensorField(scenario, 0).tall)
        brain = TeamDefender()
        runner = TeamRunner({"traffic": GoToWaypoint, "defender": brain.factory})
        result = runner.run(scenario, 1, runs_dir=self.folder, hooks=[brain])
        self.assertIsNone(result.run.error)
        self.assertTrue(brain.tall)
        self.assertTrue((result.run.path / "detections.jsonl").is_file())

    def test_a_tag_sets_an_intruder_down(self):
        scenario = self.scenario("intruder")
        scenario["drone_types"]["q"]["battery"] = {"capacity_wh": 50}
        scenario["drones"][1].update(x=12, y=10.5, z=10)    # beside its way
        scenario["time_limit"] = 6
        runner = TeamRunner({"intruder": GoToWaypoint, "defender": GoToWaypoint})
        result = runner.run(scenario, 1, runs_dir=self.folder)
        self.assertEqual([e.drone_id for e in result.events], [0])
        # Set down by its empty battery, not by running into something.
        self.assertEqual(result.run.drones[0].state, "landed")

    def test_an_intruder_needs_a_battery_that_model_4_has(self):
        runner = TeamRunner({"intruder": GoToWaypoint, "defender": GoToWaypoint})
        with self.assertRaisesRegex(ScenarioError, "capacity_wh"):
            runner.run(self.scenario("intruder"), record=False)


class TestAssurance(Tmp):
    """The couriers' round, flown by model 4 drones: the assurance layer tells the good
    courier from the one with the planted bug, as it does on model 2."""

    def setUp(self):
        super().setUp()
        flat = load_scenario(ROOT / "scenarios/assurance/no-fly-round.json")
        for kind in flat["drone_types"].values():
            kind.pop("drag", None)                      # a model 2 key
        flat["world"]["ceiling"] = 30
        self.round = dict(flat, model=4, start_altitude=10)
        self.dropout = FaultSchedule(faults=[
            fault("gps_dropout", "all", at=[2.0, 12.0], duration=3.0)])
        self.no_fly = load_specs(ROOT / "specs/no-fly.json")[0]

    def test_reruns_are_the_same_bytes(self):
        found = qualify(self.round, Courier, self.dropout, seed=0)
        self.assertEqual((found.level, found.paired_testing), ("D0", True))

    def test_the_planted_bug_is_found(self):
        flown = self.dropout.apply(self.round, 0)
        good = violation_rate(flown, self.no_fly, Courier, range(5))
        blind = violation_rate(flown, self.no_fly, BlindCourier, range(5))
        self.assertEqual((good["violations"], good["errors"]), (0, 0))
        self.assertEqual((blind["violations"], blind["errors"]), (5, 0))

    def test_a_claim_says_it_is_model_4(self):
        self.assertEqual(domain_of([self.round], profile="round", seeds="0")["model"], [4])


if __name__ == "__main__":
    unittest.main()
