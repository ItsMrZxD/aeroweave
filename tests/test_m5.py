"""M5: new metrics, compute budget, record=False, tags and the frozen benchmark
(no DLL), then experiments with the real engine (build it first: build.ps1)."""

import contextlib
import io
import json
import math
import os
import pathlib
import shutil
import subprocess
import sys
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
for folder in ("python", "scenarios", "tests"):
    sys.path.insert(0, str(ROOT / folder))

import make_scenarios
from aeroweave import (DRONE_ACTIVE, DRONE_CRASHED, Command, DroneController,
                       FleetController, State, run)
from aeroweave.cengine import DEFAULT_DLL
from aeroweave.experiment import (CONDITIONS, TAG_VALUES, ExperimentError, check_rule,
                                  file_hash, load_definition, main, make_jobs,
                                  merge_patch, run_experiment, scenario_conditions)
from aeroweave.metrics import AgeOfInformation, Flight, deterministic
from fake_engine import FakeEngine

BENCH = ROOT / "scenarios" / "benchmark"
# sha256 of bench-1.json itself. bench-1 is frozen: if this fails, undo the change
# (or make bench-2); do not update the number. Updated once, in review fix round 2,
# which added "model" and "tiers": scenarios, seeds and their hashes did not change.
BENCH_1 = "a2f3cef170a96029d939331b6886111a2a7e370b079790f6dd140bd2e86070e4"
EAST = Command.velocity(10, 0)


def scenario(**changes):
    """Two drones, 10 Hz, 2 s. Drone 0 reaches its waypoint after 4 steps east."""
    base = {
        "format": 1, "name": "m5", "world": {"width": 100, "height": 100},
        "control_hz": 10, "time_limit": 2,
        "drone_types": {"quad": {"max_speed": 10, "max_accel": 100}},
        "drones": [{"id": 0, "type": "quad", "x": 10, "y": 10},
                   {"id": 1, "type": "quad", "x": 10, "y": 20}],
        "mission": {"waypoints": [{"drone": 0, "x": 15, "y": 10}]},
    }
    base.update(changes)
    return base


class East(DroneController):
    def step(self, obs):
        return EAST


class Talk(DroneController):
    """Drone 0 broadcasts on its first step only."""

    count = 0

    def step(self, obs):
        self.count += 1
        send = [(-1, 1)] if obs.drone_id == 0 and self.count == 1 else None
        return Command.velocity(1, 0, send)


class Temp(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.temp = pathlib.Path(temp.name)
        self.runs = self.temp / "runs"

    def run_it(self, sc=None, controller=East, **kw):
        kw.setdefault("engine", FakeEngine())
        return run(sc or scenario(), controller, runs_dir=self.runs, **kw)

    @staticmethod
    def lines(path):
        return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()]


def state(i, x, y, vx, vy, heading, status=DRONE_ACTIVE):
    return State(i, status, x, y, vx, vy, heading, 0.3, 1.0)


class TestFlight(unittest.TestCase):
    def test_path_smoothness_and_speed(self):
        flight = Flight()
        flight.add([state(0, 0, 0, 0, 0, 0.0), state(1, 5, 5, 0, 0, 0.0)])
        flight.add([state(0, 1, 0, 1, 0, 0.0), state(1, 5, 5, 0, 0, 0.0)])
        flight.add([state(0, 1, 1, 0, 1, math.pi / 2), state(1, 5, 5.1, 0, 0.1, 1.5)])
        m = flight.metrics()
        self.assertAlmostEqual(m["path_length_total"], 2.1)
        self.assertAlmostEqual(m["path_length_mean"], 1.05)
        # Drone 1 flew too little (and too slowly) to count.
        self.assertAlmostEqual(m["path_smoothness"], (math.pi / 2) / 2)
        self.assertAlmostEqual(m["mean_speed"], (1 + 0 + 1 + 0.1) / 4)

    def test_heading_wraps(self):
        flight = Flight()
        flight.add([state(0, 0, 0, 0, 0, 3.1)])
        flight.add([state(0, 2, 0, 2, 0, -3.1)])
        self.assertAlmostEqual(flight.metrics()["path_smoothness"],
                               (math.tau - 6.2) / 2)

    def test_slow_steps_and_wrecks(self):
        flight = Flight()
        flight.add([state(0, 0, 0, 0, 0, 0)])
        flight.add([state(0, 1, 0, 4, 0, 0, DRONE_CRASHED)])   # flown, then crashed
        flight.add([state(0, 9, 0, 4, 0, 1, DRONE_CRASHED)])   # a wreck does not fly
        m = flight.metrics()
        self.assertEqual(m["path_length_total"], 1.0)
        self.assertIsNone(m["mean_speed"])

    def test_nobody_flew_a_metre(self):
        flight = Flight()
        flight.add([state(0, 0, 0, 0, 0, 0)])
        flight.add([state(0, 0.5, 0, 1, 0, 0)])
        self.assertIsNone(flight.metrics()["path_smoothness"])


class TestAge(unittest.TestCase):
    def test_pairs_and_late_messages(self):
        age = AgeOfInformation()
        age.sample(1.0)
        self.assertIsNone(age.mean)
        age.delivered(1, 0, 1.0)
        age.sample(2.0)                      # pair (1, 0): 1
        age.delivered(2, 0, 1.5)
        age.delivered(1, 0, 0.5)             # older than what drone 1 has
        age.sample(3.0)                      # 2 and 1.5
        self.assertAlmostEqual(age.mean, (1 + 2 + 1.5) / 3)


class TestMetrics(Temp):
    def test_mission_done(self):
        m = self.run_it().metrics
        self.assertIs(m["success"], True)
        self.assertEqual(m["task_completion"], 1.0)
        self.assertEqual(m["time_to_finish"], m["sim_time"])
        self.assertAlmostEqual(m["path_length_total"], 8.0)    # 2 drones, 4 steps of 1 m
        self.assertAlmostEqual(m["path_length_mean"], 4.0)
        self.assertEqual((m["path_smoothness"], m["mean_speed"]), (0.0, 10.0))
        self.assertEqual((m["battery_used"], m["aoi_mean"], m["budget_overruns"]),
                         (None, None, 0))

    def test_not_finished(self):
        sc = scenario(mission={"waypoints": [{"drone": 0, "x": 15, "y": 10},
                                             {"drone": 0, "x": 90, "y": 90}]})
        m = self.run_it(sc).metrics
        self.assertEqual((m["success"], m["task_completion"], m["time_to_finish"]),
                         (False, 0.5, None))

    def test_task_completion_without_waypoints_and_with_coverage(self):
        self.assertIsNone(self.run_it(scenario(mission={})).metrics["task_completion"])
        coverage = {"area": {"x": 0, "y": 0, "w": 100, "h": 20}, "cell": 10}
        m = self.run_it(scenario(mission={"coverage": coverage})).metrics
        self.assertEqual(m["task_completion"], m["coverage"])
        self.assertTrue(0 < m["coverage"] < 1)

    def test_controller_error(self):
        class Boom(DroneController):
            def step(self, obs):
                raise RuntimeError("boom")

        result = self.run_it(controller=Boom)
        self.assertIs(result.metrics["success"], False)
        self.assertEqual(result.error, "RuntimeError: boom")
        self.assertIsNone(self.run_it().error)

    def test_battery_used(self):
        kind = {"max_speed": 10, "battery": {"hover_drain": 0.1}}
        sc = scenario(drone_types={"quad": kind}, mission={})
        self.assertAlmostEqual(self.run_it(sc).metrics["battery_used"], 2 * 0.1 * 2)

    def test_age_of_information(self):
        # Sent at t = 0 on 10 Hz, 20 steps: both receivers have it 0.1 ... 2.0 s old.
        sc = scenario(mission={}, drones=[{"id": i, "type": "quad", "x": 10, "y": 10 * i + 5}
                                          for i in range(3)])
        m = self.run_it(sc, Talk).metrics
        self.assertEqual(m["messages_delivered"], 2)
        self.assertAlmostEqual(m["aoi_mean"], 1.05)

    def test_every_step_counts_not_only_recorded_frames(self):
        every = self.run_it().metrics
        some = self.run_it(record_every=50).metrics
        self.assertEqual(deterministic(every), deterministic(some))

    def test_controllers_are_told_the_seed(self):
        seen = []

        class PerDrone(East):
            def reset(self, drone_id, info):
                seen.append(info["seed"])

        class Fleet(FleetController):
            def reset(self, info):
                seen.extend([info["seed"], info["drones"][1]["seed"]])

            def step(self, fleet_obs):
                return {}

        self.run_it(controller=PerDrone, seed=7)
        self.run_it(controller=Fleet(), seed=9)
        self.assertEqual(seen, [7, 7, 9, 9])

    def test_deterministic_drops_wall_clock(self):
        m = self.run_it().metrics
        left = deterministic(m)
        self.assertEqual(set(m) - set(left), {"controller_ms_mean", "controller_ms_max",
                                              "wall_time_s", "realtime_factor"})
        self.assertNotIn("budget_overruns", deterministic(m, compute_budget_ms=1))


class TestRecordOff(Temp):
    def test_nothing_is_written(self):
        recorded = self.run_it()
        shutil.rmtree(self.runs)
        result = self.run_it(record=False, record_ranges=True)
        self.assertIsNone(result.path)
        self.assertFalse(self.runs.exists())
        self.assertEqual(deterministic(result.metrics), deterministic(recorded.metrics))


class TestBudget(Temp):
    def frames(self, result):
        return (result.path / "frames.jsonl").read_bytes()

    def test_log_counts_and_changes_nothing(self):
        plain = self.run_it()
        logged = self.run_it(compute_budget_ms=0)
        m = logged.metrics
        self.assertEqual(m["budget_overruns"], m["steps"])
        self.assertEqual(self.frames(logged), self.frames(plain))
        events = [e for e in self.lines(logged.path / "events.jsonl")
                  if e["type"] == "budget_overrun"]
        self.assertEqual(len(events), m["steps"])
        self.assertEqual((events[0]["t"], events[0]["drone"]), (0.0, -1))
        self.assertGreater(events[0]["value"], 0)

    def test_generous_budget(self):
        self.assertEqual(self.run_it(compute_budget_ms=60000).metrics["budget_overruns"], 0)

    def test_skip_throws_commands_and_messages_away(self):
        engine = FakeEngine()
        result = self.run_it(controller=Talk, engine=engine, compute_budget_ms=0,
                             budget_mode="skip")
        m = result.metrics
        self.assertEqual(m["budget_overruns"], m["steps"])
        self.assertEqual((m["messages_sent"], m["path_length_total"]), (0, 0.0))
        self.assertEqual(engine.worlds[0].commands_seen, [{}] * m["steps"])
        self.assertTrue(all(f["cmd"] == [] for f in
                            self.lines(result.path / "frames.jsonl")))

    def test_bad_arguments(self):
        for kw in ({"compute_budget_ms": -1}, {"compute_budget_ms": "5"},
                   {"budget_mode": "drop"}):
            with self.assertRaises(ValueError):
                self.run_it(**kw)


class TestScenarios(unittest.TestCase):
    def test_tags(self):
        made = [make() for make in make_scenarios.SCENARIOS]
        made += [make() for make, _focus in make_scenarios.BENCHMARK]
        for sc in made:
            self.assertEqual(set(sc["tags"]), set(TAG_VALUES), sc["name"])
            for key, value in sc["tags"].items():
                self.assertIn(value, TAG_VALUES[key], sc["name"])

    def test_conditions(self):
        self.assertEqual(scenario_conditions(scenario()), set())
        found = set()
        for make, _focus in make_scenarios.BENCHMARK:
            found |= scenario_conditions(make())
        self.assertEqual(set(CONDITIONS) - found,
                         {"wind_zones", "ground_link", "turn_drones", "battery",
                          "velocity_bias", "heading_drift", "slow_position"})

    def test_unused_drone_types_do_not_count(self):
        sc = scenario()
        sc["drone_types"]["spare"] = {"commands": "turn", "battery": {}}
        self.assertEqual(scenario_conditions(sc), set())


class TestBenchmark(Temp):
    def index(self, folder=BENCH):
        return json.loads((folder / "bench-1.json").read_text(encoding="utf-8"))

    def test_frozen(self):
        self.assertEqual(file_hash(BENCH / "bench-1.json"), BENCH_1)
        index = self.index()
        self.assertEqual(index["name"], "bench-1")
        self.assertEqual(index["seeds"], list(range(1, 21)))
        files = [entry["file"] for entry in index["scenarios"]]
        self.assertEqual(len(files), 11)
        self.assertEqual(sorted(index["hashes"]), sorted(files))
        self.assertEqual(sorted(p.name for p in BENCH.glob("b*.json")),
                         sorted(files + ["bench-1.json"]))
        for entry in index["scenarios"]:
            self.assertEqual(file_hash(BENCH / entry["file"]),
                             index["hashes"][entry["file"]], entry["file"])
            sc = json.loads((BENCH / entry["file"]).read_text(encoding="utf-8"))
            self.assertEqual((sc["name"] + ".json", sc["tags"]),
                             (entry["file"], entry["tags"]))
            self.assertTrue(entry["focus"])

    def test_drone_counts(self):
        counts = {"b01": 20, "b04": 40, "b05": 100, "b06": 16, "b07": 1, "b08": 1,
                  "b09": 20, "b10": 8}
        for entry in self.index()["scenarios"]:
            sc = json.loads((BENCH / entry["file"]).read_text(encoding="utf-8"))
            expected = counts.get(entry["file"][:3])
            if expected:
                self.assertEqual(len(sc["drones"]), expected, entry["file"])

    def test_generator_gives_the_same_files(self):
        written = make_scenarios.write_benchmark(self.temp / "b")
        self.assertEqual(len(written), 12)
        for path in written:
            self.assertEqual(file_hash(path), file_hash(BENCH / path.name), path.name)
        make_scenarios.write_benchmark(self.temp / "b")          # again: no complaint

    def test_generator_refuses_to_change_it(self):
        folder = self.temp / "b"
        make_scenarios.write_benchmark(folder)
        index = self.index(folder)
        index["hashes"]["b07-slalom.json"] = "0" * 64
        (folder / "bench-1.json").write_text(json.dumps(index), encoding="utf-8")
        with self.assertRaisesRegex(ValueError, "b07-slalom"):
            make_scenarios.write_benchmark(folder)

    def test_experiment_refuses_a_changed_file(self):
        folder = self.temp / "b"
        shutil.copytree(BENCH, folder)
        definition = {"format": 1, "name": "x",
                      "scenarios": {"benchmark": str(folder / "bench-1.json")},
                      "controllers": [{"name": "go", "class": "GoToWaypoint",
                                       "file": "examples/go_to_waypoint.py"}]}
        loaded = load_definition(definition)
        self.assertEqual((loaded["benchmark"], loaded["seeds"]),
                         ("bench-1", list(range(1, 21))))
        self.assertEqual(len(loaded["scenarios"]), 11)
        self.assertEqual(load_definition({**definition, "seeds": [3]})["seeds"], [3])
        # Windows line endings are the same file.
        path = folder / "b07-slalom.json"
        path.write_bytes(path.read_bytes().replace(b"\r\n", b"\n").replace(b"\n", b"\r\n"))
        load_definition(definition)
        path.write_bytes(path.read_bytes().replace(b'"time_limit": 60', b'"time_limit": 61'))
        with self.assertRaisesRegex(ExperimentError, "b07-slalom.json"):
            load_definition(definition)

    def test_shipped_experiments_load(self):
        crossing = load_definition(ROOT / "experiments" / "crossing-naive-vs-orca.json")
        self.assertEqual(len(make_jobs(crossing)), 1 * 3 * 2 * 30)
        smoke = load_definition(ROOT / "experiments" / "bench-1-smoke.json")
        self.assertEqual((len(make_jobs(smoke)), smoke["record"]), (11 * 2 * 5, "none"))


class TestDefinition(Temp):
    def definition(self, **changes):
        (self.temp / "s.json").write_text(json.dumps(scenario()), encoding="utf-8")
        (self.temp / "c.py").write_text("", encoding="utf-8")
        base = {"format": 1, "name": "d", "scenarios": [str(self.temp / "s.json")],
                "controllers": [{"name": "c", "file": str(self.temp / "c.py"),
                                 "class": "C"}],
                "seeds": [2, 1]}
        base.update(changes)
        return base

    def test_merge_patch(self):
        # Examples of RFC 7386.
        for target, patch, result in (
                ({"a": "b"}, {"a": "c"}, {"a": "c"}),
                ({"a": "b"}, {"b": "c"}, {"a": "b", "b": "c"}),
                ({"a": "b", "b": "c"}, {"a": None}, {"b": "c"}),
                ({"a": ["b"]}, {"a": "c"}, {"a": "c"}),
                ({"a": [{"b": "c"}]}, {"a": [1]}, {"a": [1]}),
                ({"a": {"b": "c"}}, {"a": {"b": "d", "c": None}}, {"a": {"b": "d"}}),
                ({"e": None}, {"a": 1}, {"e": None, "a": 1}),
                ({}, {"a": {"bb": {"ccc": None}}}, {"a": {"bb": {}}}),
                ([1, 2], {"a": "b", "c": None}, {"a": "b"}),
                ({"a": "foo"}, None, None)):
            self.assertEqual(merge_patch(target, patch), result, (target, patch))
        original = {"a": {"b": [1]}}
        merged = merge_patch(original, {"c": 2})
        merged["a"]["b"].append(2)
        self.assertEqual(original, {"a": {"b": [1]}})

    def test_defaults_and_jobs(self):
        loaded = load_definition(self.definition())
        self.assertEqual(loaded["variants"], [{"name": "base", "patch": {}}])
        self.assertEqual(loaded["seeds"], [1, 2])
        self.assertEqual((loaded["record"], loaded["cheat"], loaded["budget_mode"],
                          loaded["compute_budget_ms"], loaded["rules"]),
                         ("failures", False, "log", None, []))
        self.assertEqual(load_definition(self.definition(), record="all")["record"], "all")
        counted = load_definition(self.definition(seeds={"start": 5, "count": 3}))
        self.assertEqual(counted["seeds"], [5, 6, 7])
        variants = [{"name": "z", "patch": {"time_limit": 3}}, {"name": "base"}]
        jobs = make_jobs(load_definition(self.definition(variants=variants)))
        self.assertEqual([(j["variant"], j["seed"], j["content"]["time_limit"],
                           j["first_seed"]) for j in jobs],
                         [("base", 1, 2, True), ("base", 2, 2, False),
                          ("z", 1, 3, True), ("z", 2, 3, False)])

    def test_mistakes(self):
        controller = self.definition()["controllers"][0]
        rule = {"metric": "success", "stat": "rate", "op": ">=", "value": 1}
        for changes in ({"format": 2}, {"name": "a/b"}, {"scenarios": []},
                        {"scenarios": ["no-such.json"]}, {"seeds": []},
                        {"seeds": [1, 1]}, {"seeds": [-1]}, {"seeds": None},
                        {"controllers": []}, {"controllers": [controller, controller]},
                        {"variants": [{"name": "base", "patch": {"a": 1}}]},
                        {"record": "some"}, {"budget_mode": "x"},
                        {"compute_budget_ms": -1}, {"rule": []},
                        {"rules": [{**rule, "op": "~"}]},
                        {"rules": [{**rule, "stat": "median"}]}):
            with self.assertRaises(ExperimentError, msg=changes):
                load_definition(self.definition(**changes))

    def test_rules(self):
        metrics = {"success": {"rate": 0.9, "ci_low": 0.7, "ci_high": 1.0, "n": 10},
                   "gap": {"mean": 2.0, "min": -0.1, "max": 3.0, "ci_low": None,
                           "ci_high": None, "n": 1}}

        def check(metric, stat, op, value, **more):
            result = check_rule({"metric": metric, "stat": stat, "op": op,
                                 "value": value, **more}, metrics)
            return result["value"], result["pass"]

        self.assertEqual(check("success", "rate", ">=", 0.95), (0.9, False))
        # A mean or rate is judged on its interval (here 0.7 to 1.0), or, asked
        # for, on the value itself.
        self.assertEqual(check("success", "rate", ">=", 0.8), (0.9, False))
        self.assertEqual(check("success", "rate", ">=", 0.8, bound="point"), (0.9, True))
        self.assertEqual(check("success", "mean", "<", 0.95), (0.9, False))
        self.assertEqual(check("success", "mean", "<", 0.95, bound="point"), (0.9, True))
        self.assertEqual(check("success", "ci_low", ">", 0.5), (0.7, True))
        self.assertEqual(check("gap", "min", ">=", 0.0), (-0.1, False))
        self.assertEqual(check("gap", "max", "<=", 3.0), (3.0, True))
        # No value, no pass.
        self.assertEqual(check("gap", "ci_low", ">", -100), (None, False))
        self.assertEqual(check("gap", "rate", ">", -100), (None, False))
        self.assertEqual(check("nothing", "mean", "!=", 0), (None, False))


CONTROLLERS = '''import os

from aeroweave import Command, DroneController, FleetController


class Fly(DroneController):
    """East at `speed`, with some noise from the run's generator for the drone."""

    def __init__(self, speed=10.0):
        self.speed = speed

    def reset(self, drone_id, info):
        self.rng = info["rng"]

    def step(self, obs):
        return Command.velocity(self.speed + 0.01 * self.rng.random(), 0.0)


class Still(FleetController):
    def __init__(self, label="still"):
        self.label = label

    def step(self, fleet_obs):
        return {i: Command.hold() for i in fleet_obs}


class Raises(DroneController):
    def step(self, obs):
        raise RuntimeError("in the controller")


class CannotBeMade(DroneController):
    def __init__(self):
        raise OSError("no model file")

    def step(self, obs):
        return Command.hold()


class Dies(DroneController):
    def step(self, obs):
        os._exit(3)
'''


@unittest.skipUnless(DEFAULT_DLL.exists(),
                     "engine not built (run build.ps1)")
class TestExperiment(Temp):
    def definition(self, **changes):
        sc = scenario(time_limit=1.5, tags={"mission": "path", "planning": "online",
                                            "world": "static"})
        sc["drone_types"]["quad"] = {"max_speed": 12, "max_accel": 100,
                                     "response_time": 0.02, "drag": 0.0}
        (self.temp / "small.json").write_text(json.dumps(sc), encoding="utf-8")
        (self.temp / "ctl.py").write_text(CONTROLLERS, encoding="utf-8")
        base = {
            "format": 1, "name": "small", "scenarios": [str(self.temp / "small.json")],
            "variants": [{"name": "hard", "patch": {
                "wind": {"steady": [1, 0], "gust_strength": 0.5},
                "faults": [{"at": 0.5, "drone": "all", "fault": "gps_noise"}]}},
                {"name": "base"}],
            "controllers": [self.controller("still", "Still"),
                            self.controller("fly", "Fly", speed=8.0)],
            "seeds": [3, 1, 2],
            # "point": 3 seeds can never put the interval above 0.95.
            "rules": [{"metric": "success", "stat": "rate", "op": ">=", "value": 0.95,
                       "bound": "point"}],
        }
        base.update(changes)
        return base

    def controller(self, name, cls, **args):
        return {"name": name, "file": str(self.temp / "ctl.py"), "class": cls,
                "args": args}

    def go(self, definition, folder="out", workers=2, **kw):
        return run_experiment(definition, workers, out=self.temp / folder, **kw)

    @staticmethod
    def read(folder, name):
        return json.loads((folder / name).read_text(encoding="utf-8"))

    def comparable(self, folder):
        """results.jsonl and summary.json without what depends on the PC."""
        results = self.lines(folder / "results.jsonl")
        for line in results:
            line["metrics"] = deterministic(line["metrics"])
        summary = self.read(folder, "summary.json")
        for part in summary["groups"] + summary["paired"]:
            part["metrics"] = deterministic(part["metrics"])
        return json.dumps(results), json.dumps(summary)

    def test_files_and_content(self):
        folder, summary = self.go(self.definition())
        for name in ("experiment.json", "results.jsonl", "summary.json",
                     "thoroughness.json", "report.md"):
            self.assertTrue((folder / name).is_file(), name)
        self.assertEqual(summary, self.read(folder, "summary.json"))

        experiment = self.read(folder, "experiment.json")
        self.assertEqual(experiment["seeds"], [1, 2, 3])
        self.assertEqual(experiment["scenarios"][0]["name"], "m5")
        self.assertEqual(experiment["variants"][0]["patch"]["wind"]["steady"], [1, 0])
        self.assertEqual(experiment["workers"], 2)
        for key in ("git_commit", "engine", "python", "start_time"):
            self.assertIn(key, experiment)

        results = self.lines(folder / "results.jsonl")
        keys = [(r["scenario"], r["variant"], r["controller"], r["seed"])
                for r in results]
        self.assertEqual(keys, [("m5", v, c, s) for v in ("base", "hard")
                                for c in ("fly", "still") for s in (1, 2, 3)])
        self.assertEqual(list(results[0]), ["scenario", "variant", "controller", "seed",
                                            "verdict", "error", "run", "metrics",
                                            "failure_causes", "failures",
                                            "normal_windows"])
        fly, still = results[0], results[3]
        self.assertEqual((fly["verdict"], still["verdict"]), ("pass", "fail"))
        # "failures": the failed runs, and the first seed of every group.
        for line in results:
            keep = line["verdict"] != "pass" or line["seed"] == 1
            name = (f"runs/{line['scenario']}__{line['variant']}__{line['controller']}"
                    f"__s{line['seed']}")
            self.assertEqual(line["run"], name if keep else None)
            self.assertEqual((folder / name).is_dir(), keep, name)
        self.assertEqual(self.read(folder / still["run"], "metrics.json"),
                         still["metrics"])

        groups = summary["groups"]
        self.assertEqual([(g["variant"], g["controller"], g["n"], g["errors"])
                          for g in groups],
                         [("base", "fly", 3, 0), ("base", "still", 3, 0),
                          ("hard", "fly", 3, 0), ("hard", "still", 3, 0)])
        self.assertEqual(groups[0]["metrics"]["success"]["rate"], 1.0)
        self.assertEqual(groups[1]["metrics"]["time_to_finish"]["n"], 0)
        self.assertNotIn("format", groups[0]["metrics"])
        self.assertNotIn("end_reason", groups[0]["metrics"])
        self.assertEqual([g["rules"][0]["pass"] for g in groups],
                         [True, False, True, False])

        # a - b in the order of the definition: still - fly.
        self.assertEqual([(p["variant"], p["a"], p["b"]) for p in summary["paired"]],
                         [("base", "still", "fly"), ("hard", "still", "fly")])
        length = summary["paired"][0]["metrics"]["path_length_total"]
        by_key = {(r["variant"], r["controller"], r["seed"]):
                  r["metrics"]["path_length_total"] for r in results}
        differences = [by_key["base", "still", s] - by_key["base", "fly", s]
                       for s in (1, 2, 3)]
        self.assertAlmostEqual(length["mean"], sum(differences) / 3)
        self.assertEqual((length["n"], length["significant"]), (3, True))
        self.assertFalse(summary["paired"][0]["metrics"]["collisions"]["significant"])
        self.assertNotIn("success", summary["paired"][0]["metrics"])

        covered = self.read(folder, "thoroughness.json")
        self.assertEqual(covered["tags"]["covered"],
                         {"mission": ["path"], "planning": ["online"],
                          "world": ["static"]})
        self.assertEqual(covered["tags"]["not_covered"]["planning"], ["offline"])
        self.assertEqual(covered["conditions"]["covered"], ["wind", "gusts"])
        self.assertIn("obstacles", covered["conditions"]["not_covered"])
        self.assertEqual(covered["faults"]["covered"], ["gps_noise"])
        self.assertEqual(covered["faults"]["seen"], ["gps_noise"])
        self.assertEqual(len(covered["faults"]["not_covered"]), 11)

        report = (folder / "report.md").read_text(encoding="utf-8")
        for heading in ("## Summary", "## Pass rates", "## Rules",
                        "## Paired comparisons", "## Thoroughness"):
            self.assertIn(heading, report)
        self.assertNotIn("## Warnings", report)
        self.assertIn("2 of 4 passed", report)

    def test_same_results_with_1_and_4_workers(self):
        one, _ = self.go(self.definition(), "one", workers=1)
        four, _ = self.go(self.definition(), "four", workers=4)
        self.assertEqual(self.comparable(one), self.comparable(four))
        # The seeds do make a difference.
        results = self.lines(one / "results.jsonl")
        self.assertEqual(len({r["metrics"]["path_length_total"] for r in results[:3]}), 3)

    def test_record_modes(self):
        none, _ = self.go(self.definition(record="none"), "none")
        self.assertFalse((none / "runs").exists())
        self.assertTrue(all(r["run"] is None for r in self.lines(none / "results.jsonl")))
        every, _ = self.go(self.definition(), "all", record="all")
        results = self.lines(every / "results.jsonl")
        self.assertEqual(len(list((every / "runs").iterdir())), len(results))
        self.assertTrue(all((every / r["run"] / "frames.jsonl").is_file()
                            for r in results))

    def test_errors_do_not_stop_the_experiment(self):
        controllers = [self.controller("fly", "Fly"),
                       self.controller("raises", "Raises"),
                       self.controller("unmade", "CannotBeMade"),
                       self.controller("missing", "NoSuchClass")]
        variants = [{"name": "base"},
                    {"name": "broken", "patch": {"time_limit": -1}}]
        folder, summary = self.go(self.definition(
            controllers=controllers, variants=variants, seeds=[1, 2]), record="all")
        results = {(r["variant"], r["controller"], r["seed"]): r
                   for r in self.lines(folder / "results.jsonl")}
        self.assertEqual(len(results), 16)
        self.assertEqual(results["base", "fly", 2]["verdict"], "pass")
        # An error inside the controller is an ordinary, recorded run...
        inside = results["base", "raises", 1]
        self.assertEqual((inside["verdict"], inside["error"]),
                         ("error", "RuntimeError: in the controller"))
        self.assertIsNotNone(inside["run"])
        self.assertIn("steps", inside["metrics"])
        # ... a job that raises leaves no run.
        for key, text in ((("base", "unmade", 1), "no model file"),
                          (("base", "missing", 1), "NoSuchClass"),
                          (("broken", "fly", 1), "ScenarioError")):
            line = results[key]
            self.assertEqual((line["verdict"], line["run"], line["metrics"]),
                             ("error", None, {"success": False}), key)
            self.assertIn(text, line["error"])
        self.assertEqual(len(list((folder / "runs").iterdir())), 4)  # fly + raises
        groups = {(g["variant"], g["controller"]): g for g in summary["groups"]}
        self.assertEqual(groups["base", "unmade"]["errors"], 2)
        self.assertEqual(groups["base", "unmade"]["metrics"]["success"]["rate"], 0.0)
        self.assertFalse(groups["broken", "fly"]["rules"][0]["pass"])
        report = (folder / "report.md").read_text(encoding="utf-8")
        self.assertIn("## Warnings", report)
        self.assertIn("14 of 16 runs ended in an error", report)

    def test_a_dying_worker_fails_only_its_own_job(self):
        folder, summary = self.go(self.definition(
            controllers=[self.controller("fly", "Fly"), self.controller("dies", "Dies")],
            variants=[{"name": "base"}], seeds=[1, 2]))
        verdicts = [(r["controller"], r["verdict"])
                    for r in self.lines(folder / "results.jsonl")]
        self.assertEqual(verdicts, [("dies", "error")] * 2 + [("fly", "pass")] * 2)
        self.assertEqual([p.name for p in (folder / "runs").iterdir()],
                         ["m5__base__fly__s1"])

    def test_compute_budget(self):
        folder, _ = self.go(self.definition(compute_budget_ms=0, cheat=True,
                                            budget_mode="skip"))
        results = self.lines(folder / "results.jsonl")
        self.assertTrue(all(r["metrics"]["budget_overruns"] == r["metrics"]["steps"]
                            and r["metrics"]["path_length_total"] == 0 for r in results))
        report = (folder / "report.md").read_text(encoding="utf-8")
        self.assertIn('"skip" mode', report)
        self.assertIn("Cheat mode is on", report)

    def test_output_folder_must_be_empty(self):
        (self.temp / "out").mkdir()
        (self.temp / "out" / "keep.txt").write_text("mine", encoding="utf-8")
        with self.assertRaisesRegex(ExperimentError, "not empty"):
            self.go(self.definition())

    def test_command_line(self):
        path = self.temp / "small-experiment.json"
        path.write_text(json.dumps(self.definition(rules=[])), encoding="utf-8")
        done = subprocess.run(
            [sys.executable, "-m", "aeroweave.experiment", str(path), "--workers", "2",
             "--record", "none", "--out", str(self.temp / "cli")],
            env={**os.environ, "PYTHONPATH": str(ROOT / "python")}, cwd=ROOT,
            capture_output=True, text=True, timeout=300)
        self.assertEqual(done.returncode, 0, done.stderr)
        self.assertNotIn("Warning", done.stderr)
        self.assertTrue((self.temp / "cli" / "report.md").is_file())

    def test_exit_codes(self):
        path = self.temp / "rules.json"
        path.write_text(json.dumps(self.definition()), encoding="utf-8")
        with contextlib.redirect_stdout(io.StringIO()), \
                contextlib.redirect_stderr(io.StringIO()):
            self.assertEqual(main([str(path), "--workers", "1", "--out",
                                   str(self.temp / "failed-rule")]), 1)
            self.assertEqual(main([str(self.temp / "no-such.json")]), 2)


if __name__ == "__main__":
    unittest.main()
