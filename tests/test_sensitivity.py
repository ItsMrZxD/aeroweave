"""Review fix round 2, part B: presets, sensitivity mode and benchmark tiers.
Most tests need no DLL; the experiment ones need it (build.ps1)."""

import contextlib
import copy
import io
import json
import pathlib
import shutil
import sys
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "python"))

from aeroweave import experiment, report, validate_scenario
from aeroweave.cengine import DEFAULT_DLL, CEngine
from aeroweave.experiment import (ExperimentError, conclusion_metrics, load_definition,
                                  main, make_jobs,
                                  run_experiment, sensitivity_summary, summarise)
from aeroweave.presets import PRESETS, apply_preset

BENCH = ROOT / "scenarios" / "benchmark"
OBSTACLE_TIER = ["b06-corridor", "b07-slalom", "b08-maze-range"]
needs_engine = unittest.skipUnless(DEFAULT_DLL.exists(),
                                   "engine not built (run build.ps1)")
CONTROLLERS = """
from aeroweave import Command, DroneController


class Fly(DroneController):
    def __init__(self, speed=8.0):
        self.speed = speed

    def step(self, obs):
        # Steers on the noisy position, so a preset changes the flight.
        return Command.velocity(self.speed, 0.5 * (15 - obs.y))
"""


def full():
    """A scenario that sets every key a preset scales."""
    return {
        "format": 1, "name": "full", "world": {"width": 100, "height": 100},
        "control_hz": 10, "time_limit": 2,
        "drone_types": {"quad": {
            "max_speed": 10, "max_accel": 100,
            "sensors": {
                "position_noise": 0.4, "velocity_noise": 0.2, "heading_noise": 0.04,
                "neighbour_range": 8, "neighbour_noise": 0.6, "neighbour_miss": 0.2,
                "position_rate": 5, "position_drift": 0.5, "position_drift_time": 30,
                "velocity_bias": 0.1, "heading_drift": 0.01,
                "range": {"beams": 4, "fov": 3.0, "max_range": 15, "noise": 0.1,
                          "p_short": 0.1, "p_max": 0.05, "p_rand": 0.02}},
            "radio": {"range": 20, "loss": 0.3, "delay": 0.1}}},
        "drones": [{"id": 0, "type": "quad", "x": 10, "y": 10},
                   {"id": 7, "type": "quad", "x": 10, "y": 20}],
        "ground": {"x": 0, "y": 0, "range": 90, "loss": 0.1, "delay": 0.2},
        "wind": {"steady": [1, 0], "gust_strength": 0.8, "gust_time": 3,
                 "zones": [{"shape": {"type": "rect", "x": 1, "y": 1, "w": 5, "h": 5},
                            "wind": [2, 0]}]},
        "radio_zones": [{"shape": {"type": "rect", "x": 50, "y": 50, "w": 5, "h": 5},
                         "loss": 0.4}],
        "faults": [{"at": 1.0, "drone": 0, "fault": "radio_loss", "strength": 0.7}],
    }


def bare():
    """No sensor, radio, wind or ground block at all."""
    return {"format": 1, "name": "bare", "world": {"width": 100, "height": 100},
            "control_hz": 10, "time_limit": 1,
            "drone_types": {"quad": {"max_speed": 10}},
            "drones": [{"id": 0, "type": "quad", "x": 10, "y": 10}]}


class TestPresets(unittest.TestCase):
    def scaled(self, factor):
        sc = full()
        sensors = sc["drone_types"]["quad"]["sensors"]
        for key in ("position_noise", "velocity_noise", "heading_noise",
                    "neighbour_noise", "neighbour_miss", "position_drift",
                    "velocity_bias", "heading_drift"):
            sensors[key] *= factor
        for key in ("noise", "p_short", "p_max", "p_rand"):
            sensors["range"][key] *= factor
        sc["drone_types"]["quad"]["radio"]["loss"] *= factor
        sc["ground"]["loss"] *= factor
        sc["wind"]["gust_strength"] *= factor
        return sc

    def test_default_changes_nothing_and_copies(self):
        sc = full()
        made = apply_preset(sc, "default")
        self.assertEqual(made, full())
        self.assertIsNot(made["drone_types"], sc["drone_types"])

    def test_mild_and_harsh_scale_exactly_the_listed_keys(self):
        for name, factor in (("mild", 0.5), ("harsh", 2.0)):
            sc = full()
            made = apply_preset(sc, name)
            self.assertEqual(made, self.scaled(factor), name)
            self.assertEqual(sc, full(), "the input is not changed")
            validate_scenario(made)

    def test_engine_defaults_are_scaled(self):
        made = apply_preset(bare(), "harsh")
        self.assertEqual(made["drone_types"]["quad"]["sensors"],
                         {"position_noise": 1.0, "velocity_noise": 0.2,
                          "heading_noise": 0.04})
        self.assertNotIn("radio", made["drone_types"]["quad"])
        self.assertNotIn("wind", made)
        seeing = bare()
        seeing["drone_types"]["quad"]["sensors"] = {"neighbour_range": 5, "range": {}}
        sensors = apply_preset(seeing, "mild")["drone_types"]["quad"]["sensors"]
        self.assertEqual(sensors["neighbour_noise"], 0.15)
        self.assertEqual(sensors["range"], {"noise": 0.025})

    def test_probabilities_are_capped(self):
        sc = full()
        kind = sc["drone_types"]["quad"]
        kind["sensors"]["neighbour_miss"] = 0.7
        kind["sensors"]["position_noise"] = 3.0          # not a probability
        kind["sensors"]["range"].update(p_short=0.8, p_max=0.0, p_rand=0.0)
        kind["radio"]["loss"] = 0.6
        sc["ground"]["loss"] = 1.0                       # not lowered by harsh
        made = apply_preset(sc, "harsh")
        kind = made["drone_types"]["quad"]
        self.assertEqual(kind["sensors"]["neighbour_miss"], 0.95)
        self.assertEqual(kind["sensors"]["position_noise"], 6.0)
        self.assertEqual(kind["sensors"]["range"]["p_short"], 0.95)
        self.assertEqual(kind["radio"]["loss"], 0.95)
        self.assertEqual(made["ground"]["loss"], 1.0)
        self.assertEqual(apply_preset(sc, "mild")["ground"]["loss"], 0.5)

    @needs_engine
    def test_range_chances_stay_a_distribution(self):
        sc = full()
        sc["drone_types"]["quad"]["sensors"]["range"].update(
            p_short=0.4, p_max=0.3, p_rand=0.2)
        finder = apply_preset(sc, "harsh")["drone_types"]["quad"]["sensors"]["range"]
        chances = [finder[k] for k in ("p_short", "p_max", "p_rand")]
        self.assertAlmostEqual(sum(chances), 0.95)
        self.assertAlmostEqual(chances[0] / chances[2], 0.8 / 0.4)
        with CEngine().create(apply_preset(sc, "harsh"), seed=1):
            pass

    def test_correlated(self):
        sc = full()
        made = apply_preset(sc, "correlated")
        faults = made.pop("faults")
        old = sc.pop("faults")
        self.assertEqual(made, sc, "only faults are added")
        self.assertEqual(faults[:len(old)], old)
        self.assertEqual(faults[1], {"fault": "gps_jump", "drone": "all",
                                     "chance_per_s": 0.01, "duration": 2.0,
                                     "strength": 3.0})
        bursts = faults[2:]
        self.assertEqual([(f["drone"], f["beam"]) for f in bursts],
                         [(d, b) for d in (0, 7) for b in range(4)])
        for f in bursts:
            self.assertEqual((f["fault"], f["duration"], f["strength"]),
                             ("range_burst", 1.0, 0.3))
        self.assertAlmostEqual(sum(f["chance_per_s"] for f in bursts
                                   if f["drone"] == 7), 0.01)

    @needs_engine
    def test_correlated_without_a_range_finder(self):
        made = apply_preset(bare(), "correlated")
        self.assertEqual([f["fault"] for f in made["faults"]], ["gps_jump"])
        sc = bare()
        sc["drone_types"]["quad"]["sensors"] = {"range": {}}          # 16 beams
        made = apply_preset(sc, "correlated")
        self.assertEqual(len(made["faults"]), 17)
        for model in (1, 2):
            with CEngine().create({**made, "model": model}, seed=1) as world:
                world.step([])

    @needs_engine
    def test_every_shipped_benchmark_scenario(self):
        for path in sorted(BENCH.glob("b0*.json")) + sorted(BENCH.glob("b1[01]*.json")):
            sc = json.loads(path.read_text(encoding="utf-8"))
            for name in PRESETS:
                with self.subTest(file=path.name, preset=name):
                    made = apply_preset(sc, name)
                    validate_scenario(made)
                    with CEngine().create(made, seed=1):
                        pass

    def test_unknown_preset_and_bad_values(self):
        with self.assertRaisesRegex(ValueError, "unknown preset 'rough'"):
            apply_preset(bare(), "rough")
        sc = bare()
        sc["drone_types"]["quad"]["sensors"] = {"position_noise": "much"}
        for name in PRESETS:              # left alone, for the engine to refuse
            made = apply_preset(sc, name)
            self.assertEqual(
                made["drone_types"]["quad"]["sensors"]["position_noise"], "much")


# --- the conclusion, on made-up results ---------------------------------------

LENGTH = {"metric": "path_length_mean", "stat": "mean", "op": ">", "value": 0,
          "bound": "point"}

def fake_definition(**changes):
    made = {"name": "fake", "seeds": list(range(1, 11)),
            "controllers": [{"name": "a"}, {"name": "b"}],
            "rules": [{"metric": "success", "stat": "rate", "op": ">=", "value": 0.5,
                       "bound": "point"}],
            "purpose": "exploratory", "primary": [], "compute_budget_ms": None}
    made.update(changes)
    return made


def fake_results(failing=0, shift=2.0):
    """failing: how many of a's runs fail. shift: how much longer a's paths are."""
    lines = []
    for controller in ("a", "b"):
        for seed in range(1, 11):
            ok = not (controller == "a" and seed <= failing)
            length = 10 + seed * 0.1 + (shift + seed % 2 * 0.1
                                        if controller == "a" else 0)
            lines.append({
                "scenario": "s", "variant": "base", "controller": controller,
                "seed": seed, "verdict": "pass" if ok else "fail", "error": None,
                "run": None, "failure_causes": {}, "failures": [],
                "normal_windows": [],
                "metrics": {"success": ok, "path_length_mean": length,
                            "wall_time_s": length}})
    return lines


class TestConclusion(unittest.TestCase):
    def found(self, definition=None, **per_preset):
        # A rule on the path length makes it a conclusion metric, with success.
        made = definition or fake_definition(rules=[*fake_definition()["rules"], LENGTH])
        summaries = {name: summarise(made, lines) for name, lines in per_preset.items()}
        return sensitivity_summary(made, summaries, per_preset)

    @staticmethod
    def said(entries):
        return [(c["preset"], c["kind"], c.get("metric"), c["baseline"], c["value"])
                for c in entries]

    def test_conclusion_metrics(self):
        self.assertEqual(conclusion_metrics(fake_definition()), ["success"])
        two = fake_definition(rules=[LENGTH, LENGTH])
        self.assertEqual(conclusion_metrics(two), ["path_length_mean", "success"])
        listed = fake_definition(purpose="confirmatory", primary=["collisions"])
        self.assertEqual(conclusion_metrics(listed), ["collisions"])

    def test_survives(self):
        found = self.found(default=fake_results(), mild=fake_results(shift=1.0),
                           harsh=fake_results(failing=2, shift=4.0))
        self.assertEqual((found["presets"], found["baseline"], found["metrics"]),
                         (["default", "mild", "harsh"], "default",
                          ["success", "path_length_mean"]))
        self.assertEqual((found["survives"], found["changes"], found["newly_clear"]),
                         (True, [], []))
        part = found["per_preset"]["harsh"]
        self.assertEqual((part["runs"], part["errors"]), (20, 0))
        self.assertEqual([r["pass"] for r in part["rules"]], [True] * 4)
        # Not the wall-clock metric; success is compared although it is a rate.
        self.assertEqual(
            [(c["metric"], c["direction"], c["counted"]) for c in part["comparisons"]],
            [("path_length_mean", "higher", True), ("success", None, True)])
        self.assertAlmostEqual(part["comparisons"][1]["mean"], -0.2)
        self.assertEqual(report.conclusion_line(found),
                         "Conclusion holds under all presets")

    def test_changes(self):
        found = self.found(default=fake_results(), mild=fake_results(shift=-2.0),
                           harsh=fake_results(failing=8, shift=-0.05))
        self.assertFalse(found["survives"])
        self.assertEqual(self.said(found["changes"]), [
            ("mild", "comparison", "path_length_mean", "higher", "lower"),   # flipped
            ("harsh", "rule", None, True, False),
            ("harsh", "comparison", "path_length_mean", "higher", None)])    # unclear
        # success: unclear under default, clear under harsh.
        self.assertEqual(self.said(found["newly_clear"]),
                         [("harsh", "comparison", "success", None, "lower")])
        rule = found["changes"][1]
        self.assertEqual((rule["controller"], rule["rule"]["metric"]), ("a", "success"))
        line = report.conclusion_line(found)
        self.assertTrue(line.startswith("Conclusion changes under: mild ("), line)
        self.assertIn("harsh (rule rate(success) >= 0.5 fails on s / base / a; "
                      "path_length_mean on s / base / a - b: no clear difference, "
                      "was higher)", line)
        self.assertNotIn("success on", line)
        self.assertIn("and 1 more", report.conclusion_line(found, shown=1))
        json.dumps(found, allow_nan=False)

    def test_newly_clear_alone_survives(self):
        found = self.found(default=fake_results(), harsh=fake_results(failing=4))
        self.assertEqual([c["value"] for c in found["newly_clear"]], ["lower"])
        self.assertEqual((found["survives"], found["changes"]), (True, []))

    def test_success_flips(self):
        def failing(controller):
            lines = fake_results()
            for line in lines:
                if line["controller"] == controller and line["seed"] <= 4:
                    line["metrics"]["success"] = False
            return lines

        found = self.found(fake_definition(rules=[]), default=failing("a"),
                           harsh=failing("b"))
        self.assertEqual(self.said(found["changes"]),
                         [("harsh", "comparison", "success", "lower", "higher")])

    def test_other_metrics_do_not_count(self):
        made = fake_definition()                  # the only rule is on success
        found = self.found(made, default=fake_results(), mild=fake_results(shift=-2.0),
                           harsh=fake_results(shift=-0.05))
        self.assertEqual((found["survives"], found["changes"], found["newly_clear"]),
                         (True, [], []))
        (length,) = [c for c in found["per_preset"]["mild"]["comparisons"]
                     if c["metric"] == "path_length_mean"]
        self.assertEqual((length["direction"], length["counted"]), ("lower", False))

    def test_primary_replaces_rules_and_success(self):
        made = fake_definition(purpose="confirmatory", primary=["path_length_mean"])
        found = self.found(made, default=fake_results(),
                           harsh=fake_results(failing=8, shift=-2.0))
        self.assertEqual(found["metrics"], ["path_length_mean"])
        self.assertEqual([(c["kind"], c.get("metric")) for c in found["changes"]],
                         [("rule", None), ("comparison", "path_length_mean")])
        self.assertEqual([c["metric"] for c in
                          found["per_preset"]["harsh"]["comparisons"]],
                         ["path_length_mean"])

    def test_baseline_without_default(self):
        found = self.found(harsh=fake_results(failing=8), mild=fake_results())
        self.assertEqual(found["baseline"], "harsh")
        self.assertEqual({c["preset"] for c in found["changes"]}, {"mild"})

    def report_of(self, found):
        shown = {"name": "fake", "seeds": [1], "start_time": "now", "workers": 1,
                 "python": "3", "git_commit": None, "benchmark": None,
                 "engine": {"name": "fake", "version": "0"}}
        return report.sensitivity_text(shown, found, {"harsh": ["careful"]})

    def test_report(self):
        text = self.report_of(self.found(fake_definition(), default=fake_results(),
                                         harsh=fake_results(failing=8)))
        for part in ("## Does the conclusion survive?",
                     "| where | rule or metric | default | harsh | result |",
                     "| s / base / a | rule rate(success) >= 0.5 | pass | **FAIL** | "
                     "**changes** |",
                     "| s / base / b | rule rate(success) >= 0.5 | pass | pass | same |",
                     "| s / base / a - b | success | no clear difference | "
                     "lower (-0.800) | newly clear, not counted |",
                     "| s / base / a - b | path_length_mean | higher (2.050) | "
                     "higher (2.050) | exploratory, not counted |",
                     "(default): 1. Newly clear, not counted: 1.",
                     "metrics (success)",
                     "**Conclusion changes under: harsh (rule", "- harsh: careful",
                     "[harsh/report.md](harsh/report.md)"):
            self.assertIn(part, text)

    def test_report_of_a_counted_change(self):
        text = self.report_of(self.found(default=fake_results(),
                                         harsh=fake_results(shift=-2.0)))
        self.assertIn("| s / base / a - b | path_length_mean | higher (2.050) | "
                      "lower (-1.950) | **changes** |", text)
        self.assertIn("| s / base / a - b | success | no clear difference | "
                      "no clear difference | same |", text)

    def test_definition(self):
        base = {"format": 1, "name": "x",
                "scenarios": ["scenarios/hover.json"],
                "controllers": [{"name": "go", "class": "GoToWaypoint",
                                 "file": "examples/go_to_waypoint.py"}],
                "seeds": [1]}
        base["scenarios"] = [str(BENCH / "b07-slalom.json")]
        self.assertEqual(load_definition(base)["sensitivity"], [])
        self.assertEqual(load_definition({**base, "sensitivity": False})["sensitivity"],
                         [])
        self.assertEqual(load_definition({**base, "sensitivity": True})["sensitivity"],
                         list(PRESETS))
        picked = {**base, "sensitivity": ["harsh", "default"]}
        self.assertEqual(load_definition(picked)["sensitivity"], ["harsh", "default"])
        for bad in (1, "harsh", [], ["rough"], ["mild", "mild"], [1]):
            with self.subTest(bad=bad), self.assertRaisesRegex(ExperimentError,
                                                               "sensitivity"):
                load_definition({**base, "sensitivity": bad})

    def test_preset_comes_after_the_variant(self):
        definition = load_definition({
            "format": 1, "name": "x", "scenarios": [str(BENCH / "b07-slalom.json")],
            "variants": [{"name": "noisy", "patch": {"drone_types": {"quad": {
                "sensors": {"position_noise": 1.5}}}}}],
            "controllers": [{"name": "go", "class": "GoToWaypoint",
                             "file": "examples/go_to_waypoint.py"}], "seeds": [1]})
        (plain,) = make_jobs(definition)
        (harsh,) = make_jobs({**definition, "preset": "harsh"})
        for job, noise in ((plain, 1.5), (harsh, 3.0)):
            self.assertEqual(
                job["content"]["drone_types"]["quad"]["sensors"]["position_noise"],
                noise)


class TestOldFolders(unittest.TestCase):
    def test_without_sensitivity_or_tiers(self):
        made = fake_definition()
        lines = fake_results()
        summary = summarise(made, lines)
        self.assertNotIn("sensitivity", summary)
        self.assertNotIn("tiers", summary)
        # experiment.json as it was before this round: none of the new keys.
        shown = {"start_time": "now", "workers": 1, "python": "3", "git_commit": None,
                 "engine": {"name": "fake", "version": "0"}, "scenarios": [{}],
                 "variants": [{}], "benchmark": "bench-1", "cheat": False,
                 "compute_budget_ms": None, "budget_mode": "log", **made}
        covered = experiment.tier_thoroughness(made, [], lines)
        self.assertNotIn("tiers", covered)
        text = report.text(shown, lines, summary, covered)
        self.assertIn("- Benchmark: bench-1", text)
        for absent in ("Tier", "Preset", "Engine model"):
            self.assertNotIn(absent, text)


# --- benchmark: model and tiers -----------------------------------------------

class Temp(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.temp = pathlib.Path(temp.name)

    def controller(self):
        (self.temp / "ctl.py").write_text(CONTROLLERS, encoding="utf-8")
        return [{"name": name, "file": str(self.temp / "ctl.py"), "class": "Fly",
                 "args": {"speed": speed}} for name, speed in (("slow", 4), ("fast", 8))]

    def benchmark(self, **changes):
        """A tiny benchmark: one open scenario, one with a wall and its own model."""
        folder = self.temp / "bench"
        folder.mkdir(exist_ok=True)
        open_ = full()
        open_["name"] = "open"
        walls = bare()
        walls.update(name="walls", model=2,
                     obstacles=[{"type": "rect", "x": 40, "y": 0, "w": 5, "h": 50}])
        hashes = {}
        for sc in (open_, walls):
            path = folder / f"{sc['name']}.json"
            path.write_text(json.dumps(sc), encoding="utf-8")
            hashes[path.name] = experiment.file_hash(path)
        index = {"name": "tiny", "model": 1, "seeds": [1, 2],
                 "scenarios": [{"file": name} for name in hashes],
                 "tiers": {"open-air": ["open.json"], "obstacles": ["walls.json"]},
                 "hashes": hashes}
        index.update(changes)
        (folder / "tiny.json").write_text(json.dumps(index), encoding="utf-8")
        return {"format": 1, "name": "t",
                "scenarios": {"benchmark": str(folder / "tiny.json")},
                "controllers": self.controller()}


class TestBenchmark(Temp):
    def test_bench_1(self):
        loaded = load_definition(ROOT / "experiments" / "bench-1-smoke.json")
        self.assertEqual(loaded["benchmark_model"], 1)
        self.assertEqual({s["content"]["model"] for s in loaded["scenarios"]}, {1})
        self.assertEqual(loaded["tiers"]["obstacles"], OBSTACLE_TIER)
        names = [s["name"] for s in loaded["scenarios"]]
        self.assertEqual(sorted(sum(loaded["tiers"].values(), [])), sorted(names))
        for scenario in loaded["scenarios"]:
            sc = scenario["content"]
            walled = bool(sc.get("obstacles"))
            self.assertEqual(walled, scenario["name"] in OBSTACLE_TIER, scenario["name"])
        # The files themselves set no model and are as they were.
        for path in BENCH.glob("b*-*.json"):
            if path.name != "bench-1.json":
                self.assertNotIn('"model"', path.read_text(encoding="utf-8"), path.name)
        for job in make_jobs(loaded):
            self.assertEqual(job["content"]["model"], 1)

    def test_a_scenario_keeps_its_own_model(self):
        loaded = load_definition(self.benchmark())
        self.assertEqual([s["content"]["model"] for s in loaded["scenarios"]], [1, 2])
        self.assertEqual(loaded["tiers"],
                         {"open-air": ["open"], "obstacles": ["walls"]})

    def test_without_model_and_tiers(self):
        definition = self.benchmark()
        path = pathlib.Path(definition["scenarios"]["benchmark"])
        index = json.loads(path.read_text(encoding="utf-8"))
        del index["model"], index["tiers"]
        path.write_text(json.dumps(index), encoding="utf-8")
        loaded = load_definition(definition)
        self.assertEqual((loaded["benchmark_model"], loaded["tiers"]), (None, None))
        self.assertNotIn("model", loaded["scenarios"][0]["content"])

    def test_bad_model_and_tiers(self):
        for changes, words in (
                ({"model": 3}, "model must be 1 or 2"),
                ({"model": True}, "model must be 1 or 2"),
                ({"tiers": {"a": ["open.json"]}}, "exactly one tier"),
                ({"tiers": {"a": ["open.json", "walls.json"], "b": ["walls.json"]}},
                 "exactly one tier"),
                ({"tiers": ["open.json"]}, "tiers must be")):
            with self.subTest(changes=changes), self.assertRaisesRegex(ExperimentError,
                                                                       words):
                load_definition(self.benchmark(**changes))

    def read(self, folder, name):
        return json.loads((folder / name).read_text(encoding="utf-8"))

    @needs_engine
    def test_tiers_in_the_output_and_the_model_in_the_runs(self):
        definition = {**self.benchmark(), "record": "all",
                      "rules": [{"metric": "collisions", "stat": "max", "op": "<=",
                                 "value": 0}]}
        folder, summary = run_experiment(definition, 2, out=self.temp / "out")
        self.assertEqual(summary, self.read(folder, "summary.json"))
        tiers = summary["tiers"]
        self.assertEqual(list(tiers), ["open-air", "obstacles"])
        self.assertEqual(tiers["obstacles"]["scenarios"], ["walls"])
        for found in tiers.values():
            self.assertEqual([(g["controller"], g["n"], g["rules"])
                              for g in found["groups"]],
                             [("fast", 2, 1), ("slow", 2, 1)])
            self.assertIn("rate", found["groups"][0]["metrics"]["success"])
        covered = self.read(folder, "thoroughness.json")
        self.assertIn("obstacles", covered["conditions"]["covered"])
        self.assertIn("obstacles",
                      covered["tiers"]["obstacles"]["conditions"]["covered"])
        self.assertIn("obstacles",
                      covered["tiers"]["open-air"]["conditions"]["not_covered"])
        self.assertIn("wind", covered["tiers"]["open-air"]["conditions"]["covered"])
        for scenario, model in (("open", 1), ("walls", 2)):
            meta = self.read(folder / "runs" / f"{scenario}__base__slow__s1",
                             "meta.json")
            self.assertEqual((meta["model"], meta["scenario"]["model"]), (model, model))
        text = (folder / "report.md").read_text(encoding="utf-8")
        for part in ("- Engine model 1: the benchmark's", "### Tier: open-air",
                     "### Tier: obstacles", "Scenarios: walls."):
            self.assertIn(part, text)
        thorough = text[text.index("## Thoroughness"):]
        self.assertIn("### Tier: obstacles", thorough)


# --- a whole sensitivity experiment -------------------------------------------

@needs_engine
class TestSensitivityRun(Temp):
    def definition(self, **changes):
        sc = full()
        sc["wind"] = {"gust_strength": 0.5}
        (self.temp / "full.json").write_text(json.dumps(sc), encoding="utf-8")
        made = {"format": 1, "name": "sens",
                "scenarios": [str(self.temp / "full.json")],
                "controllers": self.controller(), "seeds": [1, 2, 3],
                "sensitivity": True, "record": "none",
                "rules": [{"metric": "path_length_mean", "stat": "mean", "op": ">",
                           "value": 0, "bound": "point"}]}
        made.update(changes)
        return made

    def read(self, folder, name):
        return json.loads((folder / name).read_text(encoding="utf-8"))

    def test_folders_and_summary(self):
        done = []
        folder, summary = run_experiment(
            self.definition(), 2, out=self.temp / "out",
            progress=lambda n, total: done.append((n, total)))
        self.assertEqual(done, [(n, 24) for n in range(1, 25)])
        self.assertEqual(sorted(p.name for p in folder.iterdir()),
                         sorted([*PRESETS, "report.md", "summary.json"]))
        self.assertEqual(summary, self.read(folder, "summary.json"))
        found = summary["sensitivity"]
        self.assertEqual(found["presets"], list(PRESETS))
        self.assertEqual(list(found["per_preset"]), list(PRESETS))
        for key in ("survives", "changes"):
            self.assertIn(key, found)
        self.assertEqual(found["survives"], not found["changes"])

        metrics = {}
        for preset in PRESETS:
            own = folder / preset
            for name in ("experiment.json", "results.jsonl", "summary.json",
                         "thoroughness.json", "report.md"):
                self.assertTrue((own / name).is_file(), f"{preset}/{name}")
            self.assertEqual(self.read(own, "experiment.json")["preset"], preset)
            lines = [json.loads(line) for line in
                     (own / "results.jsonl").read_text(encoding="utf-8").splitlines()]
            self.assertEqual(sorted({line["seed"] for line in lines}), [1, 2, 3])
            self.assertEqual({line["verdict"] for line in lines} & {"error"}, set())
            metrics[preset] = [line["metrics"]["min_separation"] for line in lines]
            self.assertIn(f"- Preset: {preset}",
                          (own / "report.md").read_text(encoding="utf-8"))
            self.assertEqual(found["per_preset"][preset]["rules"][0]["rule"]["metric"],
                             "path_length_mean")
        self.assertNotEqual(metrics["default"], metrics["harsh"])   # it was applied
        self.assertEqual(summary["groups"],
                         self.read(folder / "default", "summary.json")["groups"])
        covered = self.read(folder / "correlated", "thoroughness.json")
        self.assertIn("gps_jump", covered["faults"]["covered"])
        self.assertIn("range_burst", covered["faults"]["covered"])
        text = (folder / "report.md").read_text(encoding="utf-8")
        self.assertIn("## Does the conclusion survive?", text)
        self.assertIn(report.conclusion_line(found), text)

        # "default" is the experiment without sensitivity, number for number.
        plain, without = run_experiment(self.definition(sensitivity=False), 1,
                                        out=self.temp / "plain")
        self.assertNotIn("sensitivity", without)
        self.assertFalse((plain / "default").exists())
        lengths = [[g["metrics"]["path_length_mean"] for g in s["groups"]]
                   for s in (without, summary)]
        self.assertEqual(lengths[0], lengths[1])

    def test_command_line_counts_every_preset(self):
        path = self.temp / "sens.json"
        rules = [{"metric": "path_length_mean", "stat": "mean", "op": "<", "value": 0,
                  "bound": "point"}]
        path.write_text(json.dumps(self.definition(
            sensitivity=["mild", "harsh"], rules=rules)), encoding="utf-8")
        out = io.StringIO()
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(io.StringIO()):
            code = main([str(path), "--workers", "1", "--out", str(self.temp / "o")])
        self.assertEqual(code, 1)
        said = out.getvalue()
        self.assertIn("runs:              12, 0 with errors", said)
        self.assertIn("failed rules:      4", said)
        self.assertIn("Conclusion ", said)


if __name__ == "__main__":
    unittest.main()
