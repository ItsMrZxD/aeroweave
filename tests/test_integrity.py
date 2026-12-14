"""Review fix round 1, part B: run integrity (docs/review-fix-1-spec.md)."""

import hashlib
import inspect
import json
import pathlib
import random
import signal
import sys
import tempfile
import threading
import time
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
for folder in ("python", "tests"):
    sys.path.insert(0, str(ROOT / folder))

from aeroweave import (CEngine, Command, DroneController, EngineError, FleetController,
                       InjectAt, ScenarioError, load_scenario, run, scenario_hash,
                       validate_scenario)
from fake_engine import FakeEngine

EAST = Command.velocity(1, 0)
RANDOM_TEXT = "controller used the global random module"


def scenario(drones=((10, 10), (10, 20), (10, 30)), **changes):
    """Drones at these places, 10 Hz, 2 s."""
    base = {
        "format": 1, "name": "integrity", "world": {"width": 100, "height": 100},
        "control_hz": 10, "time_limit": 2,
        "drone_types": {"quad": {"max_speed": 10, "max_accel": 100,
                                 "radio": {"range": 500}}},
        "drones": [{"id": i, "type": "quad", "x": x, "y": y}
                   for i, (x, y) in enumerate(drones)],
    }
    base.update(changes)
    return base


class East(DroneController):
    def step(self, obs):
        return EAST


class Base(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.runs = pathlib.Path(temp.name) / "runs"

    def run_it(self, sc=None, controller=East, engine=None, seed=0, **kw):
        return run(sc or scenario(), controller, seed, engine=engine or FakeEngine(),
                   runs_dir=self.runs, **kw)

    @staticmethod
    def read(result, filename):
        return json.loads((result.path / filename).read_text(encoding="utf-8"))

    @staticmethod
    def frames(result):
        text = (result.path / "frames.jsonl").read_text(encoding="utf-8")
        return [json.loads(line) for line in text.splitlines()]


class TestValidation(unittest.TestCase):
    def refused(self, sc, *words):
        with self.assertRaises(ScenarioError) as caught:
            validate_scenario(sc)
        for word in words:
            self.assertIn(word, str(caught.exception))
        return str(caught.exception)

    def test_every_shipped_world_passes(self):
        from aeroweave.worldfile import check_world
        files = sorted((ROOT / "worlds").glob("*.json"))
        self.assertGreaterEqual(len(files), 2)
        for f in files:
            check_world(json.loads(f.read_text(encoding="utf-8")), f.name)

    def test_every_shipped_scenario_passes(self):
        manifests = {"bench-1.json", "defense-bench-1.json",
                     "defense-bench-1-reference.json"}   # benchmark files, not scenarios
        files = [f for f in (ROOT / "scenarios").rglob("*.json")
                 if f.name not in manifests]
        self.assertGreaterEqual(len(files), 30)
        self.assertTrue(any(f.parent.name == "found" for f in files))
        self.assertTrue(any(f.parent.name == "benchmark" for f in files))
        for file in files:
            with self.subTest(file=file.name):
                validate_scenario(load_scenario(file))

    def test_the_shipped_scenarios_with_experiment_patches_pass(self):
        from aeroweave.experiment import load_definition, make_jobs
        for file in (ROOT / "experiments").glob("*.json"):
            with self.subTest(file=file.name):
                for job in make_jobs(load_definition(file)):
                    validate_scenario(job["content"])

    def test_unknown_keys_name_the_path_and_suggest(self):
        sc = scenario()
        sc["drone_types"]["quad"]["sensors"] = {"neighbor_range": 5}
        self.refused(sc, "drone_types.quad.sensors.neighbor_range",
                     'did you mean "neighbour_range"?')
        self.refused(scenario(fualts=[]), "fualts", 'did you mean "faults"?')
        sc = scenario()
        sc["drones"][1]["headin"] = 1
        self.refused(sc, "drones[1].headin", 'did you mean "heading"?')
        self.refused(scenario(wind={"zones": [{"shape": {"type": "rect", "widht": 1},
                                               "wind": [0, 1]}]}),
                     "wind.zones[0].shape.widht")
        self.refused(scenario(end={"on_misson_done": True}), "end.on_misson_done",
                     '"on_mission_done"')
        self.refused(scenario(**{"pass": {"max_colisions": 1}}), '"max_collisions"')
        self.refused(scenario(zzz=1), "zzz", "known keys: format")

    def test_every_object_is_checked(self):
        rect = {"type": "rect", "x": 1, "y": 1, "w": 1, "h": 1}
        cases = (
            {"world": {"width": 9, "height": 9, "q": 1}},
            {"mission": {"q": 1}},
            {"mission": {"waypoints": [{"drone": 0, "x": 1, "y": 1, "q": 1}]}},
            {"mission": {"coverage": {"cell": 1, "q": 1}}},
            {"mission": {"coverage": {"area": {"q": 1}}}},
            {"obstacles": [{**rect, "q": 1}]},
            {"obstacles": [{**rect, "points": []}]},       # a rect has none
            {"obstacles": [{"type": "polygon", "points": [], "w": 1}]},
            {"wind": {"q": 1}},
            {"radio_zones": [{"shape": rect, "loss": 1, "q": 1}]},
            {"ground": {"q": 1}},
            {"faults": [{"q": 1}]},
            {"drone_types": {"quad": {"q": 1}}},
            {"drone_types": {"quad": {"sensors": {"range": {"q": 1}}}}},
            {"drone_types": {"quad": {"battery": {"q": 1}}}},
            {"drone_types": {"quad": {"radio": {"q": 1}}}},
        )
        for case in cases:
            with self.subTest(case=case):
                self.refused(scenario(**case), "is not a known key")

    def test_kinds_and_signs(self):
        rect = {"type": "rect", "x": 1, "y": 1, "w": -1, "h": 1}
        cases = (
            ({"time_limit": -1}, "must not be negative"),
            ({"time_limit": "5"}, "must be a number"),
            ({"time_limit": float("nan")}, "must be a number"),
            ({"control_hz": True}, "must be a number"),
            ({"obstacles": {}}, "must be an array"),
            ({"world": []}, "must be an object"),
            ({"obstacles": [rect]}, "obstacles[0].w"),
            ({"obstacles": [{"type": "circle"}]}, "not a known shape type"),
            ({"faults": [{"fault": "gps_dropot", "drone": 0, "at": 1}]},
             'did you mean "gps_dropout"?'),
            ({"faults": [{"fault": "gps_dropout", "drone": "every", "at": 1}]},
             "faults[0].drone"),
            ({"collisions": "bounce"}, "collision rule"),
            ({"end": {"on_mission_done": 1}}, "true or false"),
            ({"wind": {"steady": [1]}}, "[x, y]"),
        )
        for case, words in cases:
            with self.subTest(case=case):
                self.refused(scenario(**case), words)
        validate_scenario(scenario(faults=[
            {"fault": "compass_drift", "drone": "any", "at": 1, "strength": -0.1}]))

    def test_comment_keys_anywhere(self):
        sc = scenario(note="a", description="b", tags={"any": 1}, found_by={"x": 1},
                      _mine=[1])
        sc["drone_types"]["quad"].update(note="c", _x={"deep": 1})
        sc["drones"][0]["description"] = "d"
        sc["world"]["_why"] = "e"
        validate_scenario(sc)
        with CEngine().create(sc):
            pass

    def test_load_and_run_refuse(self):
        bad = scenario(fualts=[])
        for error in (ScenarioError, EngineError, ValueError):
            with self.assertRaises(error):
                load_scenario(bad)
        with tempfile.TemporaryDirectory() as folder:
            path = pathlib.Path(folder) / "bad.json"
            path.write_text(json.dumps(bad), encoding="utf-8")
            with self.assertRaises(ScenarioError):
                load_scenario(path)
            with self.assertRaises(ScenarioError):
                run(path, East, engine=FakeEngine(), record=False)
            other = pathlib.Path(folder) / "other.json"
            other.write_text('{"format": 1, "scenarios": []}', encoding="utf-8")
            self.assertEqual(load_scenario(other)["scenarios"], [])
        runs = pathlib.Path(tempfile.gettempdir()) / "aeroweave-never-made"
        with self.assertRaises(ScenarioError):
            run(bad, East, engine=FakeEngine(), runs_dir=runs)
        self.assertFalse(runs.exists())


class TestMetadata(Base):
    def test_hash_is_canonical(self):
        sc = scenario()
        turned = dict(reversed(list(sc.items())))
        self.assertEqual(scenario_hash(sc), scenario_hash(turned))
        self.assertNotEqual(scenario_hash(sc), scenario_hash(scenario(time_limit=3)))
        self.assertEqual(scenario_hash({"b": [1], "a": 2}),
                         hashlib.sha256(b'{"a":2,"b":[1]}').hexdigest())

    def test_meta_and_scenario_file(self):
        sc = scenario(note="kept")
        result = self.run_it(sc)
        meta = self.read(result, "meta.json")
        self.assertEqual(meta["scenario_sha256"], scenario_hash(sc))
        self.assertIs(meta["reproducible"], True)
        self.assertIn("version", meta["engine"])
        self.assertEqual(self.read(result, "scenario.json"), sc)

    def test_budget_skip_is_not_reproducible(self):
        for mode, expected in (("log", True), ("skip", False)):
            result = self.run_it(compute_budget_ms=1000, budget_mode=mode)
            self.assertIs(self.read(result, "meta.json")["reproducible"], expected)


class Watcher(DroneController):
    """Notes every call, and tries to talk."""

    calls = None

    def reset(self, drone_id, info):
        self.id = drone_id
        self.steps = []
        self.lost = []
        if self.calls is None:
            type(self).calls = {}
        self.calls[drone_id] = self

    def step(self, obs):
        self.steps.append(obs.flags)
        return Command.velocity(1, 0, messages=[(-1, self.id)])

    def on_lost(self, cause, t):
        self.lost.append((cause, round(t, 6)))


class TestLostDrones(Base):
    def watcher(self):
        class Fresh(Watcher):
            calls = None
        return Fresh

    def check(self, controller, drone, cause, lost_step):
        found = controller.calls[drone]
        self.assertEqual(found.lost, [(cause, lost_step / 10)])
        self.assertEqual(len(found.steps), lost_step)

    def test_crash(self):
        controller = self.watcher()
        result = self.run_it(controller=controller,
                             engine=FakeEngine(crash={5: [(0, 1)]}))
        self.check(controller, 0, "crash", 5)
        self.check(controller, 1, "crash", 5)
        self.assertEqual(controller.calls[2].lost, [])
        self.assertEqual(len(controller.calls[2].steps), 20)
        frames = self.frames(result)
        self.assertEqual([row[0] for row in frames[5]["cmd"]], [0, 1, 2])
        self.assertEqual([row[0] for row in frames[6]["cmd"]], [2])
        self.assertEqual(result.metrics["messages_sent"], 5 * 3 + 15)

    def test_battery_and_failure_with_the_real_engine(self):
        controller = self.watcher()
        sc = scenario()
        sc["drone_types"]["flat"] = {"battery": {"hover_drain": 2.0},
                                     "radio": {"range": 500}}
        sc["drones"][1]["type"] = "flat"
        result = self.run_it(sc, controller, CEngine(),
                             hooks=[InjectAt(1.0, "drone_failure", 2)])
        self.assertEqual([c[0] for c in controller.calls[1].lost], ["battery"])
        self.assertEqual([c[0] for c in controller.calls[2].lost], ["failure"])
        for i in (1, 2):
            found = controller.calls[i]
            self.assertTrue(all(found.steps))              # never flags == 0
            # A failure starts with its step, so that step was still asked for.
            self.assertIn(len(found.steps) - round(found.lost[0][1] * 10), (0, 1))
        self.assertEqual(result.drones[1].state, "landed")

    def test_last_drone_is_told_too(self):
        controller = self.watcher()
        self.run_it(scenario(((10, 10), (10, 20))), controller,
                    FakeEngine(crash={20: [(0, 1)]}))
        self.check(controller, 0, "crash", 20)

    def test_error_in_on_lost(self):
        class Broken(East):
            def on_lost(self, cause, t):
                raise RuntimeError("no")

        result = self.run_it(controller=Broken, engine=FakeEngine(crash={5: [(0, 1)]}))
        self.assertEqual((result.verdict, result.error), ("error", "RuntimeError: no"))
        self.assertEqual(len(self.frames(result)), 6)

    def test_fleet_sees_every_drone(self):
        seen = []

        class Fleet(FleetController):
            def step(self, fleet_obs):
                seen.append({i: o.flags for i, o in fleet_obs.items()})
                return {}

        self.run_it(scenario(), Fleet(), CEngine(),
                    hooks=[InjectAt(0.5, "drone_failure", 1)])
        self.assertEqual(sorted(seen[-1]), [0, 1, 2])
        self.assertEqual(seen[-1][1], 0)
        self.assertNotEqual(seen[-1][0], 0)


class Drawer(DroneController):
    draws = None

    def reset(self, drone_id, info):
        self.id = drone_id
        self.rng = info["rng"]

    def step(self, obs):
        value = self.rng.random()
        self.draws.append((self.id, value))
        return Command.velocity(value, 0)


class TestRandomness(Base):
    def draws(self, seed):
        controller = type("D", (Drawer,), {"draws": []})
        result = self.run_it(controller=controller, seed=seed)
        self.assertEqual(result.warnings, ())
        return controller.draws

    def test_rng_is_the_same_every_run(self):
        first = self.draws(4)
        random.random()
        self.assertEqual(first, self.draws(4))
        self.assertNotEqual(first, self.draws(5))
        self.assertEqual(len({value for _i, value in first}), len(first))

    def test_fleet_rng(self):
        class Fleet(FleetController):
            def reset(self, info):
                self.got = [info["rng"].random(),
                            *(d["rng"].random() for d in info["drones"].values())]

            def step(self, fleet_obs):
                return {}

        first, second = Fleet(), Fleet()
        self.run_it(controller=first, seed=4)
        self.run_it(controller=second, seed=4)
        self.assertEqual(first.got, second.got)
        self.assertEqual(len(set(first.got)), 4)
        self.assertEqual(first.got[1], self.draws(4)[0][1])

    def test_global_random_is_flagged_once(self):
        class Global(DroneController):
            def step(self, obs):
                return Command.velocity(random.random(), 0)

        result = self.run_it(controller=Global)
        self.assertEqual(len(result.warnings), 1)
        self.assertIn(RANDOM_TEXT, result.warnings[0])
        self.assertIn("info['rng']", result.warnings[0])
        self.assertEqual(self.read(result, "explanations.json")["warnings"],
                         list(result.warnings))
        self.assertNotIn("proven_causes", result.metrics)

    def test_flagged_when_the_step_raises(self):
        class Dies(DroneController):
            def step(self, obs):
                random.random()
                raise RuntimeError("after drawing")

        self.assertIn(RANDOM_TEXT, self.run_it(controller=Dies).warnings[0])

    def test_use_outside_a_step_is_fine(self):
        class AtReset(East):
            def reset(self, drone_id, info):
                random.random()

        class Hook:
            def before_step(self, t, view):
                random.random()

        result = self.run_it(controller=AtReset, hooks=[Hook()])
        self.assertEqual(result.warnings, ())
        self.assertNotIn("warnings", self.read(result, "explanations.json"))


class TestStateProtocol(unittest.TestCase):
    def test_optional_by_default(self):
        class Fleet(FleetController):
            def step(self, fleet_obs):
                return {}

        for controller in (East(), Fleet()):
            with self.assertRaises(NotImplementedError):
                controller.get_state()
            with self.assertRaises(NotImplementedError):
                controller.set_state(None)


def spin(seconds=20.0):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        pass


class Hangs(DroneController):
    def step(self, obs):
        self.count = getattr(self, "count", 0) + 1
        if self.count == 4:
            try:
                spin()
            except Exception:       # must not catch the timeout
                pass
        return EAST


class TestTimeout(Base):
    def assert_timed_out(self, result, text="timeout after 0.4 s"):
        self.assertEqual((result.verdict, result.error), ("error", text))
        self.assertEqual(result.metrics["end_reason"], "timeout")
        self.assertFalse(result.metrics["success"])
        self.assertIs(self.read(result, "meta.json")["reproducible"], False)
        self.assertEqual(self.read(result, "metrics.json")["verdict"], "error")

    def test_hung_controller(self):
        handler = signal.getsignal(signal.SIGINT)
        started = time.monotonic()
        result = self.run_it(controller=Hangs, timeout_s=0.4)
        self.assertLess(time.monotonic() - started, 10)
        self.assert_timed_out(result)
        self.assertEqual(len(self.frames(result)), 4)
        self.assertIs(signal.getsignal(signal.SIGINT), handler)

    def test_hung_reset_and_hooks(self):
        class SlowReset(East):
            def reset(self, drone_id, info):
                spin()

        class SlowAfter:
            def after_step(self, t, truth, events):
                spin()

        self.assert_timed_out(self.run_it(controller=SlowReset, timeout_s=0.4))
        self.assert_timed_out(self.run_it(hooks=[SlowAfter()], timeout_s=0.4))

    def test_swallowed_interrupt_still_ends_the_run(self):
        class Swallows(DroneController):
            def step(self, obs):
                try:
                    spin(1.0)
                except BaseException:
                    pass
                return EAST

        self.assert_timed_out(self.run_it(controller=Swallows, timeout_s=0.4))

    def test_a_c_call_ends_when_it_returns(self):
        class Sleeps(DroneController):
            def step(self, obs):
                time.sleep(0.8)
                return EAST

        self.assert_timed_out(self.run_it(controller=Sleeps, timeout_s=0.4))

    def test_long_analysis_is_not_cut_off(self):
        class SlowInReplay(DroneController):
            calls = []

            def step(self, obs):
                self.calls.append(1)
                if len(self.calls) > 60:           # the flight: 20 steps, 3 drones
                    if len(self.calls) < 90:
                        spin(0.05)                 # 1.4 s in all, over the limit
                return EAST

        started = time.monotonic()
        result = self.run_it(scenario(), SlowInReplay, CEngine(), counterfactual=True,
                             cf_replicas=1, timeout_s=1.0,
                             hooks=[InjectAt(1.0, "drone_failure", 0)])
        self.assertGreater(time.monotonic() - started, 1.2)
        self.assertNotEqual(result.verdict, "error", result.error)
        self.assertEqual(result.warnings, ())
        self.assertIn("counterfactual", result.failures[0])
        self.assertIn("proven_causes", result.metrics)
        self.assertIs(self.read(result, "meta.json")["reproducible"], True)

    def test_only_the_flight_is_limited(self):
        class SlowMetrics:
            def metrics(self):
                spin(0.8)
                return {"done": True}

        def factory():
            spin(0.8)
            return East()

        result = self.run_it(controller=factory, hooks=[SlowMetrics()], timeout_s=1.0)
        self.assertEqual(result.verdict, "pass", result.error)
        self.assertEqual(result.metrics["hooks"]["SlowMetrics"], {"done": True})

    def test_in_time_changes_nothing(self):
        plain, limited = self.run_it(), self.run_it(timeout_s=60)
        self.assertEqual((plain.path / "frames.jsonl").read_bytes(),
                         (limited.path / "frames.jsonl").read_bytes())
        self.assertIs(self.read(limited, "meta.json")["reproducible"], True)
        self.assertEqual(limited.verdict, "pass")
        self.assertIs(signal.getsignal(signal.SIGINT), signal.default_int_handler)

    def test_without_recording(self):
        result = self.run_it(controller=Hangs, timeout_s=0.4, record=False)
        self.assertEqual(result.error, "timeout after 0.4 s")

    def test_real_interrupt_is_not_a_timeout(self):
        class Interrupted(DroneController):
            def step(self, obs):
                signal.raise_signal(signal.SIGINT)
                return EAST

        with self.assertRaises(KeyboardInterrupt):
            self.run_it(controller=Interrupted, timeout_s=60)

    def test_arguments(self):
        for bad in (0, -1, "1", float("inf"), float("nan"), True):
            with self.assertRaises(ValueError, msg=bad):
                self.run_it(timeout_s=bad)
        caught = []

        def elsewhere():
            try:
                self.run_it(timeout_s=1)
            except ValueError as e:
                caught.append(str(e))

        thread = threading.Thread(target=elsewhere)
        thread.start()
        thread.join()
        self.assertIn("main thread", caught[0])


class TestReplayArguments(Base):
    def test_defaults(self):
        arguments = inspect.signature(run).parameters
        self.assertEqual(arguments["cf_replicas"].default, 30)
        self.assertEqual(arguments["cf_horizons"].default, (1.0, 3.0, 6.0))
        # A checkpoint a second: enough of them for the longest horizon.
        self.assertGreater(arguments["checkpoint_keep"].default
                           * arguments["checkpoint_every"].default,
                           max(arguments["cf_horizons"].default))
        self.assertIsNone(arguments["timeout_s"].default)

    def test_horizons_are_checked(self):
        for bad in (3.0, "136", [0], [-1], [float("inf")], [None], [True]):
            with self.assertRaises(ValueError, msg=bad):
                self.run_it(cf_horizons=bad)

    def test_horizons_are_passed_on(self):
        for horizons, expected in (([2.0], [2.0]), ((), [])):
            result = self.run_it(
                scenario(time_limit=4), East, CEngine(), counterfactual=True,
                cf_replicas=1, cf_horizons=horizons,
                hooks=[InjectAt(3.0, "drone_failure", 0)])
            found = result.failures[0]["counterfactual"]
            self.assertEqual([h["lookback"] for h in found["horizons"]], expected,
                             result.warnings)


if __name__ == "__main__":
    unittest.main()


class Breaks(DroneController):
    def step(self, obs):
        raise RuntimeError("boom")


class TestExplainFailureDuringControllerError(Base):
    """Regression: a search died when explaining a controller error raised a
    second error. The run must still end as an error, with a warning."""

    def test_run_survives_and_warns(self):
        from unittest import mock
        with mock.patch("aeroweave.explain.explain", side_effect=IndexError("bad")):
            result = self.run_it(controller=Breaks)
        self.assertEqual(result.verdict, "error")
        self.assertTrue(any("could not be explained" in w and "IndexError" in w
                            for w in result.warnings), result.warnings)
