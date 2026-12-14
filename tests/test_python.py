"""Python side of M1: runner, recorder, controllers. Needs no DLL."""

import json
import math
import pathlib
import sys
import tempfile
import unittest
from datetime import datetime

ROOT = pathlib.Path(__file__).resolve().parents[1]
for folder in ("python", "examples", "tests"):
    sys.path.insert(0, str(ROOT / folder))

from aeroweave import (CMD_VELOCITY, EV_END, Command, DroneController, Event,
                       FleetController, load_scenario, run)
from aeroweave.recorder import default_run_name
from fake_engine import FakeEngine
from go_to_waypoint import GoToWaypoint

EAST = Command.velocity(10, 0)


def scenario(**changes):
    """Two drones, 10 Hz. Drone 0 reaches its waypoint after 4 steps east at 10 m/s."""
    base = {
        "format": 1,
        "name": "test",
        "world": {"width": 100, "height": 100},
        "control_hz": 10,
        "time_limit": 2,
        "drone_types": {"quad": {"max_speed": 10}},
        "drones": [{"id": 1, "type": "quad", "x": 10, "y": 20},
                   {"id": 0, "type": "quad", "x": 10, "y": 10}],
        "mission": {"waypoints": [{"drone": 0, "x": 15, "y": 10}]},
    }
    base.update(changes)
    return base


class East(DroneController):
    def step(self, obs):
        return EAST


class FleetEast(FleetController):
    def reset(self, info):
        self.info = info
        self.seen = []

    def step(self, fleet_obs):
        self.seen.append(fleet_obs)
        return {i: EAST for i in fleet_obs}


class Base(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.runs = pathlib.Path(temp.name) / "runs"
        self.engine = FakeEngine()

    def run_it(self, controller=East, sc=None, **kw):
        kw.setdefault("engine", self.engine)
        return run(sc or scenario(), controller, runs_dir=self.runs, **kw)

    @staticmethod
    def lines(result, filename):
        text = (result.path / filename).read_text(encoding="utf-8")
        return [json.loads(line) for line in text.splitlines()]


class TestRunner(Base):
    def test_mission_done(self):
        result = self.run_it()
        m = result.metrics
        self.assertEqual(result.verdict, "pass")
        self.assertEqual(m["end_reason"], "mission_done")
        self.assertEqual(m["steps"], 4)
        self.assertAlmostEqual(m["sim_time"], 0.4)
        self.assertEqual((m["waypoints_reached"], m["waypoints_total"]), (1, 1))
        self.assertEqual(len(m["waypoint_times"]), 1)
        self.assertGreaterEqual(m["controller_ms_max"], m["controller_ms_mean"])
        self.assertGreater(m["realtime_factor"], 0)
        self.assertTrue(self.engine.worlds[0].closed)

    def test_scenario_from_file_and_dict_is_copied(self):
        original = scenario()
        path = self.runs.parent / "s.json"
        path.write_text(json.dumps(original), encoding="utf-8")
        self.assertEqual(load_scenario(path), original)
        copied = load_scenario(original)
        copied["drones"].clear()
        self.assertEqual(len(original["drones"]), 2)
        self.assertEqual(self.run_it(sc=str(path)).verdict, "pass")

    def test_bad_controller_argument(self):
        for bad in (East(), None, FleetEast, lambda: object()):
            with self.assertRaises(TypeError):
                self.run_it(bad)
        self.assertTrue(all(w.closed for w in self.engine.worlds))
        self.assertFalse(self.runs.exists())

    def test_engine_failure_still_closes_world(self):
        class Broken(FakeEngine):
            def create(self, *a, **kw):
                world = super().create(*a, **kw)
                world.truth = lambda: 1 / 0
                return world

        engine = Broken()
        with self.assertRaises(ZeroDivisionError):
            self.run_it(engine=engine)
        self.assertTrue(engine.worlds[0].closed)


class TestRecorder(Base):
    def test_files(self):
        result = self.run_it(seed=7)
        for filename in ("meta.json", "frames.jsonl", "events.jsonl", "metrics.json"):
            data = (result.path / filename).read_bytes()
            self.assertTrue(data.endswith(b"\n"), filename)
            self.assertNotIn(b"\r", data, filename)
            for line in data.decode("utf-8").splitlines():
                self.assertEqual(line, json.dumps(json.loads(line), separators=(",", ":")))

        meta = json.loads((result.path / "meta.json").read_text(encoding="utf-8"))
        self.assertEqual(meta["format"], 1)
        self.assertEqual(meta["scenario"], scenario())
        self.assertEqual((meta["seed"], meta["controller"], meta["cheat"]), (7, "East", False))
        self.assertEqual(meta["engine"], {"name": "fake", "version": "0.0-fake",
                                          "api_version": None, "build_info": None})
        self.assertIn("git_commit", meta)
        self.assertIn("python", meta)
        datetime.fromisoformat(meta["start_time"])

        metrics = json.loads((result.path / "metrics.json").read_text(encoding="utf-8"))
        self.assertEqual(metrics, result.metrics)

    def test_frames(self):
        frames = self.lines(self.run_it(), "frames.jsonl")
        self.assertEqual(len(frames), 5)  # start + 4 steps
        self.assertEqual(list(frames[0]), ["t", "truth", "cmd"])
        self.assertEqual(frames[0]["t"], 0.0)
        self.assertEqual(frames[0]["cmd"], [])
        self.assertEqual(frames[0]["truth"][0], [0, 0, 10.0, 10.0, 0.0, 0.0, 0.0])
        self.assertEqual(frames[1]["truth"][0], [0, 0, 11.0, 10.0, 10.0, 0.0, 0.0])
        self.assertEqual(frames[1]["cmd"], [[0, CMD_VELOCITY, 10.0, 0.0],
                                            [1, CMD_VELOCITY, 10.0, 0.0]])

    def test_record_obs_holds_what_the_controller_saw(self):
        frames = self.lines(self.run_it(record_obs=True), "frames.jsonl")
        self.assertEqual(frames[0]["obs"], [])
        self.assertEqual(frames[2]["obs"][0], [0, 15, 11.0, 10.0, 10.0, 0.0, 0.0])

    def test_events(self):
        events = self.lines(self.run_it(), "events.jsonl")
        self.assertEqual([e["type"] for e in events], ["goal_reached", "end"])
        self.assertEqual(list(events[0]), ["t", "type", "drone", "other", "value"])
        self.assertEqual((events[0]["drone"], events[0]["other"], events[0]["value"]),
                         (0, -1, 0))

    def test_same_seed_same_frames(self):
        def frames(seed):
            result = self.run_it(GoToWaypoint, seed=seed, engine=FakeEngine(noise=0.2))
            return (result.path / "frames.jsonl").read_bytes()

        self.assertEqual(frames(7), frames(7))
        self.assertNotEqual(frames(7), frames(8))

    def test_folder_names(self):
        now = datetime(2026, 11, 28, 15, 30, 5)
        self.assertEqual(default_run_name("test", "East", 7, now),
                         "2026-11-28_153005_test_east_s7")
        result = self.run_it(seed=7)
        self.assertRegex(result.path.name, r"^\d{4}-\d\d-\d\d_\d{6}_test_east_s7(_\d+)?$")
        self.assertEqual(result.path.parent, self.runs)

    def test_existing_folder_gets_a_number(self):
        names = [self.run_it(name="same").path.name for _ in range(3)]
        self.assertEqual(names, ["same", "same_2", "same_3"])


class TestVerdict(Base):
    def test_unreached_waypoint_fails(self):
        class Still(DroneController):
            def step(self, obs):
                return Command.hold()

        result = self.run_it(Still)
        self.assertEqual(result.verdict, "fail")
        self.assertEqual(result.metrics["end_reason"], "time_limit")
        self.assertEqual(result.metrics["failed_rules"], ["all_waypoints: reached 0 of 1"])

    def test_waypoints_not_required(self):
        class Still(DroneController):
            def step(self, obs):
                return Command.hold()

        result = self.run_it(Still, scenario(**{"pass": {"all_waypoints": False}}))
        self.assertEqual(result.verdict, "pass")

    def test_no_waypoints_passes(self):
        result = self.run_it(sc=scenario(mission={}))
        self.assertEqual(result.verdict, "pass")
        self.assertEqual(result.metrics["end_reason"], "time_limit")

    def test_collision_limit(self):
        # Two drones collide on step 2: two collision events.
        for limit, verdict in ((None, "fail"), (1, "fail"), (2, "pass")):
            rules = {} if limit is None else {"max_collisions": limit}
            result = self.run_it(sc=scenario(**{"pass": rules}),
                                 engine=FakeEngine(collide_at=[2]))
            self.assertEqual(result.metrics["collisions"], 2)
            self.assertEqual(result.verdict, verdict, limit)
        self.assertEqual(result.metrics["failed_rules"], [])


class TestControllerErrors(Base):
    def check_error(self, result, text, drone, steps=0):
        self.assertEqual(result.verdict, "error")
        self.assertEqual(result.metrics["verdict"], "error")
        self.assertEqual(result.metrics["end_reason"], "controller_error")
        self.assertEqual(result.metrics["steps"], steps)
        self.assertEqual(len(self.lines(result, "frames.jsonl")), steps + 1)
        event = self.lines(result, "events.jsonl")[-1]
        self.assertEqual((event["type"], event["drone"]), ("controller_error", drone))
        self.assertIn(text, event["message"])
        self.assertIn("Traceback", event["traceback"])
        self.assertTrue(self.engine.worlds[-1].closed)

    def test_step_raises(self):
        class Boom(DroneController):
            count = 0

            def step(self, obs):
                self.count += 1
                if obs.drone_id == 1 and self.count == 3:
                    raise RuntimeError("boom")
                return EAST

        self.check_error(self.run_it(Boom), "boom", 1, steps=2)

    def test_reset_raises(self):
        class Boom(East):
            def reset(self, drone_id, info):
                raise KeyError("no such thing")

        self.check_error(self.run_it(Boom), "no such thing", 0)

    def test_fleet_raises(self):
        class Boom(FleetController):
            def step(self, fleet_obs):
                raise RuntimeError("fleet boom")

        self.check_error(self.run_it(Boom()), "fleet boom", -1)

    def test_bad_return_values(self):
        def returning(value):
            class Bad(DroneController):
                def step(self, obs):
                    return value
            return Bad

        self.check_error(self.run_it(returning(None)), "expected a Command", 0)
        self.check_error(self.run_it(returning(Command.velocity(math.nan, 0))), "finite", 0)

        class ListFleet(FleetController):
            def step(self, fleet_obs):
                return [EAST]

        self.check_error(self.run_it(ListFleet()), "must return a dict", -1)

    def test_engine_refuses_command(self):
        class Stranger(FleetController):
            def step(self, fleet_obs):
                return {99: EAST}

        self.check_error(self.run_it(Stranger()), "drone 99", -1)


class TestControllerStyles(Base):
    def test_one_controller_per_drone(self):
        made = []

        class Spy(East):
            def reset(self, drone_id, info):
                self.drone_id, self.info, self.seen = drone_id, info, set()
                made.append(self)

            def step(self, obs):
                self.seen.add(obs.drone_id)
                return EAST

        self.run_it(Spy)
        self.assertEqual([c.drone_id for c in made], [0, 1])
        self.assertEqual([c.seen for c in made], [{0}, {1}])
        info = made[0].info
        self.assertEqual(info["drone_id"], 0)
        self.assertAlmostEqual(info["control_dt"], 0.1)
        self.assertEqual(info["scenario"], scenario())
        self.assertEqual(info["drone_type"], {"max_speed": 10})
        self.assertEqual(info["waypoints"], [(15, 10, 1.0)])
        self.assertEqual(made[1].info["waypoints"], [])

    def test_factory(self):
        result = self.run_it(lambda: East())
        self.assertEqual(result.verdict, "pass")
        self.assertIn("_east_", result.path.name)

    def test_fleet_controller(self):
        fleet = FleetEast()
        result = self.run_it(fleet)
        self.assertEqual(result.verdict, "pass")
        self.assertIn("_fleeteast_", result.path.name)
        self.assertEqual(list(fleet.info["drones"]), [0, 1])
        self.assertEqual(fleet.info["drones"][0]["waypoints"], [(15, 10, 1.0)])
        self.assertEqual(list(fleet.seen[0]), [0, 1])
        self.assertEqual(fleet.seen[0][1].y, 20.0)

    def test_fleet_may_leave_drones_out(self):
        class OnlyZero(FleetController):
            def step(self, fleet_obs):
                return {0: EAST}

        result = self.run_it(OnlyZero())
        self.assertEqual(self.lines(result, "frames.jsonl")[1]["cmd"],
                         [[0, CMD_VELOCITY, 10.0, 0.0]])


class TestGoToWaypoint(Base):
    def test_visits_waypoints_in_order_then_holds(self):
        sc = scenario(time_limit=30, mission={"waypoints": [
            {"drone": 0, "x": 20, "y": 10}, {"drone": 0, "x": 20, "y": 30}]})
        result = self.run_it(GoToWaypoint, sc)
        self.assertEqual(result.verdict, "pass")
        self.assertEqual(result.metrics["waypoints_reached"], 2)
        # Drone 1 has no waypoints: it holds.
        self.assertEqual(self.lines(result, "frames.jsonl")[-1]["cmd"][1],
                         [1, CMD_VELOCITY, 0.0, 0.0])

    def test_speed_is_capped(self):
        sc = scenario(time_limit=0.1, drone_types={"quad": {"max_speed": 2}},
                      mission={"waypoints": [{"drone": 0, "x": 90, "y": 90}]})
        result = self.run_it(GoToWaypoint, sc)
        _, _, vx, vy = self.lines(result, "frames.jsonl")[1]["cmd"][0]
        self.assertAlmostEqual(math.hypot(vx, vy), 2.0)


class TestTypes(unittest.TestCase):
    def test_commands(self):
        self.assertEqual(Command.velocity(1, 2), Command(1, 1.0, 2.0))
        self.assertEqual(Command.turn(1, 2), Command(2, 1.0, 2.0))
        self.assertEqual(Command.hold(), Command(1, 0.0, 0.0))

    def test_event_name(self):
        self.assertEqual(Event(0.0, EV_END, -1, -1, 1.0).name, "end")


class TestResponseTimeGuard(unittest.TestCase):
    """A response_time below ~4 physics ticks makes the velocity relaxation unstable
    (review 2, docs/review-2-response.md C3)."""

    @staticmethod
    def _validate(response_time):
        from aeroweave import validate_scenario
        validate_scenario({"drone_types": {"q": {"commands": "velocity",
                                                  "response_time": response_time}}})

    def test_rejects_tiny_response_time(self):
        from aeroweave import ScenarioError
        for bad in (0, 0.001, 0.005, 0.019):
            with self.assertRaises(ScenarioError):
                self._validate(bad)

    def test_accepts_at_and_above_floor(self):
        for ok in (0.02, 0.15, 0.2, 1.0):
            self._validate(ok)   # no raise


if __name__ == "__main__":
    unittest.main()
