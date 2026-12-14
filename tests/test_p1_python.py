"""P1 part B (docs/p1-3d-spec.md): the Python side of engine model 3 - recording,
metrics, the scenarios in scenarios/3d/, the two examples, the MCAP height, and one
smoke test each for a run, an experiment, a search and a counterfactual replay on a
3D scenario. Needs the engine DLL (build it first: build.ps1)."""

import contextlib
import io
import json
import math
import pathlib
import shutil
import sys
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
for folder in ("python", "examples", "tests", "scenarios/3d"):
    sys.path.insert(0, str(ROOT / folder))

import climb_over
import crossing_3d
import make_3d
from aeroweave import Command, DroneController, load_scenario, mcap, run
from aeroweave.experiment import run_experiment
from aeroweave.metrics import Altitude, Flight, Separation
from aeroweave.search import run_search
from aeroweave.types import DRONE_ACTIVE, DRONE_CRASHED, OBS_ALTITUDE, State
from go_to_waypoint import GoToWaypoint
from test_mcap import on, read_mcap

SCENARIOS = ROOT / "scenarios"
THREE_D = SCENARIOS / "3d"
FIXTURE = ROOT / "tests" / "fixtures" / "viewer" / "run-3d"


def read_lines(path):
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()]


def with_failure(scenario, at=2.0):
    """The scenario with its drone 0 failing in the air at `at` s."""
    scenario["faults"] = [{"at": at, "drone": 0, "fault": "drone_failure"}]
    return scenario


class Base(unittest.TestCase):
    def setUp(self):
        self.temp = pathlib.Path(tempfile.mkdtemp())
        self.addCleanup(shutil.rmtree, self.temp, ignore_errors=True)

    def fly(self, scenario, controller, seed=1, **kw):
        kw.setdefault("runs_dir", self.temp / "runs")
        return run(scenario, controller, seed, **kw)


class TestRecording(Base):
    """The run folder of a model 3 run has the shape of the viewer's fixture."""

    @classmethod
    def setUpClass(cls):
        cls.temp_class = pathlib.Path(tempfile.mkdtemp())
        cls.result = run(FIXTURE / "scenario.json", GoToWaypoint, 1,
                         runs_dir=cls.temp_class, record_every=5, record_obs=True,
                         record_ranges=True)
        cls.frames = read_lines(cls.result.path / "frames.jsonl")
        cls.fixture_frames = read_lines(FIXTURE / "frames.jsonl")

    @classmethod
    def tearDownClass(cls):
        shutil.rmtree(cls.temp_class, ignore_errors=True)

    def test_meta_says_dims_3(self):
        meta = json.loads((self.result.path / "meta.json").read_text(encoding="utf-8"))
        fixture = json.loads((FIXTURE / "meta.json").read_text(encoding="utf-8"))
        self.assertEqual((meta["dims"], meta["model"]), (3, 3))
        self.assertLessEqual(set(fixture), set(meta))
        self.assertEqual(meta["scenario"], json.loads(
            (FIXTURE / "scenario.json").read_text(encoding="utf-8")))

    def test_scenario_json_is_written_as_always(self):
        written = json.loads((self.result.path / "scenario.json").read_text(
            encoding="utf-8"))
        self.assertEqual(written, load_scenario(FIXTURE / "scenario.json"))
        self.assertEqual(written["obstacles"][2]["z0"], 6)

    def test_frames_have_the_fixtures_shape(self):
        self.assertEqual(len(self.frames), len(self.fixture_frames))
        for frame, fixed in zip(self.frames, self.fixture_frames):
            self.assertAlmostEqual(frame["t"], fixed["t"])
            self.assertEqual(list(frame), list(fixed))
        later = self.frames[1:], self.fixture_frames[1:]
        for key, length in (("truth", 11), ("obs", 10), ("ranges", 18)):
            for frames in later:
                for frame in frames:
                    self.assertTrue(frame[key])
                    self.assertEqual({len(row) for row in frame[key]}, {length}, key)

    def test_truth_row_values(self):
        first = self.frames[0]["truth"]
        fixed = self.fixture_frames[0]["truth"]
        # [id, status, x, y, z, vx, vy, vz, heading, tilt, battery]
        self.assertEqual([row[:5] for row in first],
                         [[row[0], row[1], *[float(v) for v in row[2:5]]]
                          for row in fixed][:len(first)])
        for row in self.frames[3]["truth"]:
            self.assertTrue(0.0 < row[10] <= 1.0)       # battery is the 11th value
            self.assertTrue(0.0 <= row[9] < 1.0)        # tilt, rad

    def test_obs_row_has_z_vz_and_altitude(self):
        row = self.frames[2]["obs"][0]                  # [id, flags, x, y, z, vx, vy,
        truth = self.frames[1]["truth"][0]              #  vz, heading, altitude]
        self.assertTrue(row[1] & OBS_ALTITUDE)
        self.assertLess(abs(row[4] - truth[4]), 3.0)    # GPS height
        self.assertLess(abs(row[9] - truth[4]), 1.5)    # barometer

    def test_ranges_rows_hold_the_rows_and_the_down_beam(self):
        # 8 beams x 2 rows, then down, as the fixture has it.
        row = self.frames[2]["ranges"][0]
        self.assertEqual(len(row), 1 + 8 * 2 + 1)
        self.assertTrue(0 < row[-1] < 5)                # looks down from about 3 m

    def test_events_and_ground_crash(self):
        events = read_lines(self.result.path / "events.jsonl")
        fixed = read_lines(FIXTURE / "events.jsonl")

        def by_type(lines, kind, **match):
            return [e for e in lines if e["type"] == kind
                    and all(e.get(k) == v for k, v in match.items())]

        hit, = by_type(events, "collision", drone=3)
        self.assertEqual((hit["what"], hit["value"]), ("ground", 3.0))
        self.assertEqual(list(hit), list(by_type(fixed, "collision")[0]))
        lost, = by_type(events, "drone_lost", drone=3)
        self.assertEqual(lost["reason"], "crash")
        self.assertEqual(by_type(events, "fault")[0]["fault"], "drone_failure")
        self.assertEqual(self.result.drones[3].hit, "ground")
        self.assertEqual(self.result.drones[3].state, "crashed")

    def test_metrics_have_the_3d_ones(self):
        m = self.result.metrics
        fixture = json.loads((FIXTURE / "metrics.json").read_text(encoding="utf-8"))
        self.assertLessEqual(set(fixture) - {"format"}, set(m))
        self.assertEqual(m["ground_crashes"], 1)
        self.assertGreaterEqual(m["collisions"], 1)
        self.assertGreaterEqual(m["max_altitude"], m["mean_altitude"])
        self.assertGreater(m["mean_altitude"], 2.0)
        self.assertLessEqual(m["max_altitude"], 13.0)   # nobody climbs in this run

    def test_black_box_has_the_third_dimension(self):
        index = json.loads((self.result.path / "blackbox" / "index.json").read_text())
        ground = next(e for e in index if e["drone"] == 3)
        entries = read_lines(self.result.path / "blackbox" / ground["file"])
        entry = entries[-1]
        self.assertEqual({"z", "vz", "tilt"} - set(entry["truth"]), set())
        self.assertEqual({"z", "vz", "altitude"} - set(entry["obs"]), set())
        self.assertIn("altitude", entry["obs"]["fresh"])
        for row in entry["obs"]["neighbours"]:
            self.assertEqual(len(row), 8)               # + dz, dvz
        for row in entry["others"]:
            self.assertEqual(len(row), 8)               # + z, vz
        self.assertGreater(entry["truth"]["z"], 0.0 - 1e-9)


class TestOlderModelsAreUnchanged(Base):
    def run_model(self, model, **kw):
        scenario = load_scenario(SCENARIOS / "one-drone-waypoint.json")
        scenario["model"] = model
        scenario["time_limit"] = 3
        return self.fly(scenario, GoToWaypoint, record_obs=True, record_every=5, **kw)

    def test_no_dims_no_z_no_3d_metrics(self):
        for model in (1, 2):
            with self.subTest(model=model):
                result = self.run_model(model)
                meta = json.loads((result.path / "meta.json").read_text())
                self.assertNotIn("dims", meta)
                self.assertEqual(meta["model"], model)
                for frame in read_lines(result.path / "frames.jsonl")[1:]:
                    self.assertEqual({len(r) for r in frame["truth"]}, {7})
                    self.assertEqual({len(r) for r in frame["obs"]}, {7})
                for key in ("ground_crashes", "max_altitude", "mean_altitude"):
                    self.assertNotIn(key, result.metrics)

    def test_battery_is_the_eighth_value(self):
        scenario = load_scenario(SCENARIOS / "one-drone-waypoint.json")
        scenario["time_limit"] = 2
        scenario["drone_types"]["quad"]["battery"] = {"hover_drain": 0.01}
        result = self.fly(scenario, GoToWaypoint)
        frame = read_lines(result.path / "frames.jsonl")[-1]
        self.assertEqual({len(r) for r in frame["truth"]}, {8})

    def test_2d_black_box_is_as_before(self):
        scenario = load_scenario(SCENARIOS / "one-drone-waypoint.json")
        with_failure(scenario, at=1.0)["time_limit"] = 3
        result = self.fly(scenario, GoToWaypoint)
        index = json.loads((result.path / "blackbox" / "index.json").read_text())
        entry = read_lines(result.path / "blackbox" / index[0]["file"])[-1]
        self.assertEqual(set(entry["truth"]), {"status", "x", "y", "vx", "vy", "heading",
                                               "battery"})
        self.assertEqual(set(entry["obs"]), {"flags", "fresh", "x", "y", "vx", "vy",
                                             "heading", "battery", "neighbours",
                                             "ranges", "messages"})


def state(drone_id, x, y, z, status=DRONE_ACTIVE, radius=0.3):
    return State(drone_id, status, x, y, 0.0, 0.0, 0.0, radius, 1.0, z=z)


class TestMetrics(unittest.TestCase):
    def test_path_length_in_3d_only_on_model_3(self):
        flat, tall = Flight(), Flight(three_d=True)
        for flight in (flat, tall):
            flight.add([state(0, 0, 0, 0)])
            flight.add([state(0, 3, 0, 4)])
        self.assertEqual(flat.metrics()["path_length_total"], 3.0)
        self.assertEqual(tall.metrics()["path_length_total"], 5.0)

    def test_closest_approach_in_3d_only_on_model_3(self):
        above = [state(0, 5, 5, 4), state(1, 5, 5, 7)]       # 3 m apart in height
        flat, tall = Separation(), Separation(three_d=True)
        flat.add(above)
        tall.add(above)
        self.assertAlmostEqual(flat.value, -0.6)             # one on top of the other
        self.assertAlmostEqual(tall.value, 3.0 - 0.6)

    def test_closest_approach_sweep_still_finds_the_pair(self):
        tall = Separation(three_d=True)
        tall.add([state(0, 0, 0, 0), state(1, 40, 0, 0), state(2, 1, 0, 1),
                  state(3, 20, 20, 9)])
        self.assertAlmostEqual(tall.value, 2 ** 0.5 - 0.6)

    def test_altitude(self):
        altitude = Altitude()
        self.assertEqual(altitude.metrics(), {"max_altitude": None,
                                              "mean_altitude": None})
        altitude.add([state(0, 0, 0, 2), state(1, 0, 0, 4),
                      state(2, 0, 0, 0, status=DRONE_CRASHED)])    # a wreck: not counted
        altitude.add([state(0, 0, 0, 3), state(1, 0, 0, 5)])
        self.assertEqual(altitude.metrics(), {"max_altitude": 5, "mean_altitude": 3.5})


class TestScenarios(Base):
    def test_files_are_what_the_generator_writes(self):
        for make in make_3d.SCENARIOS:
            scenario = make()
            with self.subTest(name=scenario["name"]):
                written = (THREE_D / f"{scenario['name']}.json").read_text(
                    encoding="utf-8")
                self.assertEqual(written, make_3d._text(scenario))
                self.assertEqual(load_scenario(THREE_D / f"{scenario['name']}.json"),
                                 scenario)
                self.assertEqual(scenario["model"], 3)

    def test_crossing_has_four_layers_3_m_apart(self):
        scenario = load_scenario(THREE_D / "crossing-3d.json")
        swarm = load_scenario(SCENARIOS / "swarm-crossing.json")
        heights = sorted({d["z"] for d in scenario["drones"]})
        self.assertEqual([b - a for a, b in zip(heights, heights[1:])], [3.0] * 3)
        for z in heights:
            self.assertEqual(sum(d["z"] == z for d in scenario["drones"]), 5)
        mine = {d["id"]: d["z"] for d in scenario["drones"]}
        self.assertTrue(all(w["z"] == mine[w["drone"]]
                            for w in scenario["mission"]["waypoints"]))
        # The same crossing as in v1: ids, places and goals.
        self.assertEqual([(d["id"], d["x"], d["y"]) for d in scenario["drones"]],
                         [(d["id"], d["x"], d["y"]) for d in swarm["drones"]])
        self.assertEqual([(w["x"], w["y"]) for w in scenario["mission"]["waypoints"]],
                         [(w["x"], w["y"]) for w in swarm["mission"]["waypoints"]])

    def test_wall_hop_and_tower_field_shapes(self):
        wall = load_scenario(THREE_D / "wall-hop.json")
        self.assertEqual(wall["world"]["ceiling"], 20)
        self.assertEqual(len(wall["drones"]), 1)
        self.assertEqual([o["z1"] for o in wall["obstacles"]], [4])
        towers = load_scenario(THREE_D / "tower-field.json")
        heights = [(o.get("z0", 0), o.get("z1", towers["world"]["ceiling"]))
                   for o in towers["obstacles"]]
        self.assertIn((6, 8), heights)                       # the slab to fly under
        self.assertIn((0, 3), heights)                       # the block to fly over
        self.assertGreaterEqual(sum(z1 >= 20 for _z0, z1 in heights), 4)   # towers

    def test_tower_field_can_be_flown_in_straight_lines(self):
        result = self.fly(THREE_D / "tower-field.json", GoToWaypoint)
        self.assertEqual(result.verdict, "pass", result.metrics["failed_rules"])
        m = result.metrics
        self.assertEqual((m["collisions"], m["ground_crashes"]), (0, 0))
        self.assertAlmostEqual(m["max_altitude"], 15.0, delta=0.5)

    def test_wall_hop_straight_at_the_goal_hits_the_wall(self):
        result = self.fly(THREE_D / "wall-hop.json", GoToWaypoint)
        self.assertEqual(result.drones[0].hit, "obstacle")
        self.assertEqual(result.metrics["ground_crashes"], 0)


class TestSmokeOnA3DScenario(Base):
    """A run, an experiment, a search and a counterfactual replay on wall-hop."""

    WALL = THREE_D / "wall-hop.json"

    def test_run(self):
        result = self.fly(self.WALL, climb_over.ClimbOver)
        self.assertEqual(result.verdict, "pass")
        m = result.metrics
        self.assertEqual(m["end_reason"], "mission_done")
        self.assertEqual(m["ground_crashes"], 0)
        self.assertAlmostEqual(m["max_altitude"], 6.0, delta=0.3)

    def test_experiment_two_seeds(self):
        definition = {
            "format": 1, "name": "wall-smoke", "scenarios": [str(self.WALL)],
            "controllers": [
                {"name": "climb", "file": str(ROOT / "examples" / "climb_over.py"),
                 "class": "ClimbOver"},
                {"name": "straight",
                 "file": str(ROOT / "examples" / "go_to_waypoint.py"),
                 "class": "GoToWaypoint"}],
            "seeds": [1, 2], "record": "none"}
        folder, summary = run_experiment(definition, workers=2, out=self.temp / "exp")
        lines = read_lines(folder / "results.jsonl")
        self.assertEqual(len(lines), 4)
        self.assertEqual({(l["controller"], l["verdict"]) for l in lines},
                         {("climb", "pass"), ("straight", "fail")})
        groups = {g["controller"]: g for g in summary["groups"]}
        self.assertEqual(groups["climb"]["metrics"]["success"]["rate"], 1.0)
        self.assertEqual(groups["straight"]["metrics"]["success"]["rate"], 0.0)
        self.assertEqual(groups["climb"]["metrics"]["ground_crashes"]["max"], 0)
        self.assertAlmostEqual(groups["climb"]["metrics"]["max_altitude"]["mean"], 6.0,
                               delta=0.3)

    def test_search_tiny_budget(self):
        definition = {
            "format": 1, "name": "wall-search", "scenario": str(self.WALL),
            "controller": {"file": str(ROOT / "examples" / "climb_over.py"),
                           "class": "ClimbOver", "args": {}},
            "knobs": [
                {"name": "wind_speed", "type": "float", "path": "/wind/steady/0",
                 "min": 0, "max": 3},
                {"name": "fault1", "type": "fault",
                 "faults": ["motor_weak", "drone_failure"], "at": [0, 6],
                 "duration": [0.5, 3], "strength": [0.2, 1.0], "drone": "any"}],
            "budget": 8, "population": 4, "screen_seeds": [1, 2],
            "screen": "resample", "confirm": "equal", "confirm_seeds": 2,
            "confirm_top": 2, "search_seed": 1, "safety_gap": 1.0}
        folder, summary = run_search(definition, workers=2, out=self.temp / "search")
        evaluations = read_lines(folder / "evaluations.jsonl")
        self.assertEqual(len(evaluations), 16)               # 8 per method
        self.assertFalse(any(e["invalid"] for e in evaluations))
        self.assertTrue(any(e["failed"] for e in evaluations))
        self.assertEqual(summary["totals"]["ga"]["evaluations"], 8)

    def test_counterfactual_replay_proves_the_fault(self):
        scenario = with_failure(load_scenario(self.WALL))
        result = self.fly(scenario, climb_over.ClimbOver, counterfactual=True,
                          cf_replicas=3, cf_horizons=(1.0,))
        m = result.metrics
        self.assertEqual((m["collisions"], m["ground_crashes"]), (1, 1))
        self.assertEqual(result.warnings, ())
        failure, = result.failures
        self.assertEqual(failure["event"], "collision")
        self.assertTrue(failure["counterfactual"]["baseline_reproduced"])
        self.assertEqual(m["proven_causes"], {"no_faults": 1})
        self.assertEqual(result.drones[0].hit, "ground")


class TestCrossing3D(Base):
    @classmethod
    def setUpClass(cls):
        cls.temp_class = pathlib.Path(tempfile.mkdtemp())
        cls.results = crossing_3d.compare(THREE_D / "crossing-3d.json", [1, 2],
                                          cls.temp_class)

    @classmethod
    def tearDownClass(cls):
        shutil.rmtree(cls.temp_class, ignore_errors=True)

    def crashes(self, world, name):
        return sum(m["collisions"] for _, m in self.results[(world, name)])

    def test_naive_crashes_less_in_layers(self):
        self.assertGreater(self.crashes("flat", "naive"), 0)
        self.assertLess(self.crashes("layers", "naive"), self.crashes("flat", "naive"))

    def test_orca_does_not_crash_in_either_world(self):
        self.assertEqual(self.crashes("flat", "orca"), 0)
        self.assertEqual(self.crashes("layers", "orca"), 0)
        for world in ("flat", "layers"):
            for _, m in self.results[(world, "orca")]:
                self.assertEqual(m["waypoints_reached"], m["waypoints_total"])

    def test_layers_keep_orca_further_apart_and_faster(self):
        def worst(world):
            return min(m["min_separation"] for _, m in self.results[(world, "orca")])

        def mean_time(world):
            runs = self.results[(world, "orca")]
            return sum(m["sim_time"] for _, m in runs) / len(runs)

        self.assertGreater(worst("layers"), worst("flat"))
        self.assertLess(mean_time("layers"), mean_time("flat"))

    def test_table(self):
        text = crossing_3d.table(self.results)
        self.assertIn("crashes per controller and world", text)
        for world in ("flat", "layers"):
            for name in ("naive", "orca"):
                self.assertIn(f"{world:<8}{name:<8}", text)

    def test_main_prints_the_table(self):
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            code = crossing_3d.main(["--seeds", "1", "--runs-dir",
                                     str(self.temp / "runs")])
        self.assertEqual(code, 0)
        self.assertIn("crashes per controller and world", out.getvalue())

    def test_own_height_and_flat_world(self):
        layered = load_scenario(THREE_D / "crossing-3d.json")
        info = {"scenario": layered}
        self.assertEqual(crossing_3d.own_height(3, info), 13.0)
        flat = crossing_3d.flat_world(THREE_D / "crossing-3d.json")
        self.assertTrue(all("z" not in d for d in flat["drones"]))
        self.assertEqual(crossing_3d.own_height(3, {"scenario": flat}), 5.0)
        self.assertEqual(load_scenario(THREE_D / "crossing-3d.json"), layered)


class TestClimbOver(Base):
    WALL = THREE_D / "wall-hop.json"

    def test_geometry_helpers(self):
        box = (28, 0, 29.5, 45)
        self.assertTrue(climb_over._hits((5, 20), (55, 20), box))
        self.assertFalse(climb_over._hits((5, 50), (55, 50), box))
        self.assertTrue(climb_over._hits((20, 20), (20, 20 + 1e-15), (19, 19, 21, 21)))
        self.assertEqual(climb_over._box({"type": "polygon",
                                          "points": [[1, 2], [4, 2], [4, 7]]}),
                         (1, 2, 4, 7))

    def test_cruise_is_wall_top_plus_two(self):
        controller = climb_over.ClimbOver()
        scenario = load_scenario(self.WALL)
        controller.reset(0, {"scenario": scenario,
                             "drone_type": scenario["drone_types"]["quad"]})
        self.assertEqual(controller.cruise, 6.0)
        self.assertEqual(controller.ground, 0.0)
        self.assertGreater(controller.far, controller.near)

    def test_arrives_sooner_than_going_round_and_nobody_crashes(self):
        results = climb_over.flights(self.WALL, [1, 2], self.temp / "runs")
        for (_, over), (_, around) in zip(results["climb over"], results["round"]):
            self.assertEqual(over.verdict, "pass")
            self.assertEqual(around.verdict, "pass")
            self.assertLess(climb_over._arrival(over) + 1.0, climb_over._arrival(around))
            self.assertLess(over.metrics["battery_used"], around.metrics["battery_used"])
            for result in (over, around):
                self.assertEqual(result.metrics["collisions"], 0)
                self.assertEqual(result.metrics["ground_crashes"], 0)
        for _, straight in results["straight"]:
            self.assertEqual(straight.drones[0].hit, "obstacle")
        text = climb_over.table(results)
        self.assertIn("climb over", text)
        self.assertIn("means over the seeds that arrived", text)

    def test_lands_softly_when_the_run_goes_on(self):
        scenario = load_scenario(self.WALL)
        scenario["end"] = {"on_mission_done": False}
        scenario["time_limit"] = 20
        result = self.fly(scenario, climb_over.ClimbOver, record_every=10)
        self.assertEqual(result.metrics["ground_crashes"], 0)
        self.assertEqual(result.drones[0].state, "active")
        last = read_lines(result.path / "frames.jsonl")[-1]["truth"][0]
        self.assertEqual(last[1], DRONE_ACTIVE)
        self.assertEqual(last[4], 0.0)                       # resting on the ground
        self.assertLess(abs(last[2] - 55), 1.5)

    def test_does_not_start_over_the_wall_before_it_is_high_enough(self):
        class Slow(climb_over.ClimbOver):
            def reset(self, drone_id, info):
                info = {**info, "drone_type": {**info["drone_type"], "max_climb": 0.5}}
                super().reset(drone_id, info)

        result = self.fly(self.WALL, Slow)
        self.assertEqual(result.metrics["collisions"], 0)
        self.assertEqual(result.verdict, "pass")


class TestMcap(Base):
    def test_3d_run_puts_z_into_positions(self):
        out = mcap.export(FIXTURE, self.temp / "run3d.mcap")
        file = read_mcap(out)
        frames = read_lines(FIXTURE / "frames.jsonl")
        scene = on(file, "/scene")
        poses = on(file, "/drones")
        self.assertEqual(len(poses), len(frames))
        for (_, message), frame in zip(poses, frames):
            got = [(p["position"]["x"], p["position"]["y"], p["position"]["z"])
                   for p in message["poses"]]
            self.assertEqual(got, [(float(r[2]), float(r[3]), float(r[4]))
                                   for r in sorted(frame["truth"], key=lambda r: r[0])])
        _, last = scene[-1]
        entities = {e["id"]: e for e in last["entities"]}
        row = frames[-1]["truth"][2]
        pose = entities["drone-2"]["spheres"][0]["pose"]
        self.assertEqual(pose["position"]["z"], float(row[4]))
        # The heading comes from the 9th value, not the 7th.
        self.assertAlmostEqual(pose["orientation"]["z"], math.sin(row[8] / 2))

    def test_ground_crash_is_logged_as_such(self):
        out = mcap.export(FIXTURE, self.temp / "run3d.mcap")
        texts = [m["message"] for _, m in on(read_mcap(out), "/events")]
        self.assertIn("drone 3 collided with the ground", texts)

    def test_2d_run_is_untouched(self):
        result = run(SCENARIOS / "one-drone-waypoint.json", GoToWaypoint, 1,
                     runs_dir=self.temp / "runs", record_every=10)
        out = mcap.export(result.path, self.temp / "run2d.mcap")
        frames = read_lines(result.path / "frames.jsonl")
        for (_, message), frame in zip(on(read_mcap(out), "/drones"), frames):
            self.assertEqual([p["position"]["z"] for p in message["poses"]],
                             [0.0] * len(frame["truth"]))


if __name__ == "__main__":
    unittest.main()
