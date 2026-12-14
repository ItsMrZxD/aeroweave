"""M7: the failure search (genes, pointers, invalid candidates, badness, NSGA-II,
novelty, clustering, confirmation; fake engine, no DLL), then determinism over
worker counts with the real engine (build it first: build.ps1)."""

import contextlib
import io
import json
import math
import pathlib
import random
import sys
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
for folder in ("python", "tests"):
    sys.path.insert(0, str(ROOT / folder))

from aeroweave import search
from aeroweave.search import (SearchError, badness, badness_terms, batch_sizes,
                              build_scenario, check_knob, confirm_chance, crowding,
                              descriptor, descriptor_distance, gene_count,
                              gene_distance, generation_seeds, join_cluster,
                              judge_case, knob_range, knob_values, latin_hypercube,
                              load_definition, non_dominated_sort, novelty, offspring,
                              pooled_failures, rank_correlation, run_search, save_found,
                              set_pointer, start_overlap, survivors, top_failures,
                              verdict_lines, weight_check)
from aeroweave.stats import wilson
from fake_engine import FakeEngine

# Flies east. With args {"every": n} it flies nowhere on seeds that divide by n.
CONTROLLER = '''
from aeroweave import Command, DroneController


class East(DroneController):
    def __init__(self, every=0):
        self.every = every

    def reset(self, drone_id, info):
        self.stay = bool(self.every) and info["seed"] % self.every == 0

    def step(self, obs):
        return Command.velocity(0 if self.stay else 10, 0)


class Broken(DroneController):
    def step(self, obs):
        raise RuntimeError("broken")
'''

FLOAT = {"name": "f", "type": "float", "path": "/a/b", "min": 2, "max": 6}
INT = {"name": "i", "type": "int", "path": "/a/i", "min": 1, "max": 4}
CHOICE = {"name": "c", "type": "choice", "path": "/a/c", "choices": ["x", "y", "z"]}
BOOL = {"name": "b", "type": "bool", "path": "/a/on"}
FAULT = {"name": "k", "type": "fault", "faults": ["gps_dropout", "motor_weak"],
         "at": [0, 10], "duration": [1, 5], "strength": [0.2, 1.0], "drone": "any"}
RECT = {"name": "r", "type": "rect", "x": [20, 40], "y": [5, 35], "w": [1, 6],
        "h": [1, 6]}


def scenario(**changes):
    """One drone, 10 Hz: flying east it reaches its waypoint after 4 steps."""
    base = {
        "format": 1, "name": "m7", "world": {"width": 100, "height": 50},
        "control_hz": 10, "time_limit": 2,
        "drone_types": {"quad": {"max_speed": 10, "max_accel": 100}},
        "drones": [{"id": 0, "type": "quad", "x": 10, "y": 10}],
        "mission": {"waypoints": [{"drone": 0, "x": 15, "y": 10}]},
    }
    base.update(changes)
    return base


def candidate(genes, primary="gps_error", x=0.5, y=0.5, t=0.5, badness=1.0,
              novel=1.0, method="ga", index=0):
    return {"genes": genes, "descriptor": {"x": x, "y": y, "t": t, "primary": primary},
            "badness": badness, "novelty": novel, "method": method, "index": index}


class Temp(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.temp = pathlib.Path(temp.name)

    def definition(self, sc=None, controller="East", args=None, **changes):
        (self.temp / "m7_controllers.py").write_text(CONTROLLER, encoding="utf-8")
        (self.temp / "scenario.json").write_text(json.dumps(sc or scenario()),
                                                 encoding="utf-8")
        found = {
            "format": 1, "name": "m7",
            "scenario": str(self.temp / "scenario.json"),
            "controller": {"file": str(self.temp / "m7_controllers.py"),
                           "class": controller, "args": args or {}},
            # With 0.3 s or less the waypoint is out of reach.
            "knobs": [{"name": "limit", "type": "float", "path": "/time_limit",
                       "min": 0.1, "max": 1.0}],
            "budget": 20, "population": 6, "screen_seeds": [101, 102],
            "confirm_seeds": 8, "confirm_top": 3,
        }
        found.update(changes)
        return found


class TestGenes(unittest.TestCase):
    def test_every_knob_type(self):
        knobs = [FLOAT, INT, CHOICE, BOOL, FAULT, RECT]
        self.assertEqual(gene_count(knobs), 13)
        values = knob_values(knobs, [0.25, 0.5, 0.99, 0.5,
                                     0.5, 0.6, 0.5, 0.25, 1.0,
                                     0.0, 0.5, 1.0, 0.2])
        self.assertEqual(values["f"], 3.0)
        self.assertEqual(values["i"], 3)          # 2.5 rounds up
        self.assertIsInstance(values["i"], int)
        self.assertEqual(values["c"], "z")
        self.assertIs(values["b"], True)
        self.assertEqual(values["k"], {"enabled": True, "fault": "motor_weak", "at": 5.0,
                                       "duration": 2.0, "strength": 1.0, "drone": "any"})
        self.assertEqual(values["r"], {"x": 20.0, "y": 20.0, "w": 6.0, "h": 2.0})

    def test_ends(self):
        low = knob_values([FLOAT, INT, CHOICE, BOOL, FAULT], [0.0] * 4 + [0.49] + [0] * 4)
        high = knob_values([FLOAT, INT, CHOICE, BOOL], [1.0] * 4)
        self.assertEqual((low["f"], low["i"], low["c"], low["b"]), (2, 1, "x", False))
        self.assertEqual(low["k"], {"enabled": False})
        self.assertEqual((high["f"], high["i"], high["c"], high["b"]), (6, 4, "z", True))

    def test_build_scenario(self):
        base = scenario(obstacles=[{"type": "rect", "x": 1, "y": 1, "w": 1, "h": 1}])
        before = json.dumps(base)
        knobs = [FLOAT, FAULT, dict(FAULT, name="k2", drone=[0, 3]),
                 dict(FAULT, name="off"), RECT]
        genes = [0.5] + [1.0, 0, 0, 0, 0] * 2 + [0.0] * 5 + [0.0] * 4
        built = build_scenario(base, knobs, knob_values(knobs, genes))
        self.assertEqual(json.dumps(base), before)
        self.assertEqual(built["a"], {"b": 4.0})
        self.assertEqual([f["drone"] for f in built["faults"]], ["any", 0, 3])
        self.assertEqual(built["faults"][0],
                         {"fault": "gps_dropout", "drone": "any", "at": 0, "duration": 1,
                          "strength": 0.2})
        self.assertEqual(built["obstacles"][1],
                         {"type": "rect", "x": 20, "y": 5, "w": 1, "h": 1})

    def test_bad_knobs(self):
        for bad in ({"name": "x", "type": "nope"}, dict(FLOAT, min=9),
                    dict(INT, min=1.5), dict(CHOICE, choices=[]),
                    dict(RECT, x=[5, 1]), dict(FAULT, drone="some"),
                    {"name": "x", "type": "float", "min": 0, "max": 1},
                    dict(BOOL, extra=1)):
            with self.assertRaises(SearchError, msg=bad):
                check_knob(bad)


class TestPointer(unittest.TestCase):
    def test_creates_missing_parents(self):
        d = {"x": {"y": 1}}
        set_pointer(d, "/drone_types/quad/radio/loss", 0.5)
        self.assertEqual(d["drone_types"], {"quad": {"radio": {"loss": 0.5}}})
        set_pointer(d, "/x/y", 2)
        set_pointer(d, "/x/a~1b/~0c", 3)
        self.assertEqual(d["x"], {"y": 2, "a/b": {"~c": 3}})

    def test_vectors_and_append(self):
        d = {}
        set_pointer(d, "/wind/steady/0", 4.0)
        self.assertEqual(d["wind"]["steady"], [4.0, 0])
        set_pointer(d, "/wind/steady/1", 2.0)
        self.assertEqual(d["wind"]["steady"], [4.0, 2.0])
        set_pointer(d, "/list/-", 1)
        set_pointer(d, "/list/-", 2)
        set_pointer(d, "/list/0", 9)
        self.assertEqual(d["list"], [9, 2])
        set_pointer(d, "/zones/-/loss", 0.1)
        self.assertEqual(d["zones"], [{"loss": 0.1}])

    def test_refused(self):
        for pointer in ("a/b", "/n/inside", "/list/5", "/list/x"):
            with self.assertRaises(SearchError, msg=pointer):
                set_pointer({"n": 1, "list": [0]}, pointer, 1)


class TestInvalid(unittest.TestCase):
    def test_rect_on_a_start(self):
        base = scenario()              # drone at (10, 10), radius 0.3
        knobs = [dict(RECT, x=[0, 20], y=[10, 10], w=[1, 1], h=[1, 1])]

        def at(x):
            return start_overlap(base, knobs, {"r": {"x": x, "y": 9.5, "w": 1, "h": 1}})

        self.assertIn("drone 0", at(9.5))
        self.assertIn("drone 0", at(10.79))
        self.assertIsNone(at(10.81))
        self.assertIsNone(start_overlap(base, [FLOAT], {"f": 1}))


class TestBadness(unittest.TestCase):
    def test_formula(self):
        metrics = {"task_completion": 0.75, "drones_lost": 2, "min_separation": 0.25}
        self.assertAlmostEqual(badness("fail", metrics, 20, 1.0), 1 + 0.25 + 0.1 + 0.75)
        self.assertEqual(badness("pass", {"task_completion": 1.0, "drones_lost": 0,
                                          "min_separation": 3.0}, 4, 1.0), 0.0)

    def test_clipped_and_missing(self):
        crash = {"task_completion": 0.0, "drones_lost": 4, "min_separation": -0.5}
        self.assertEqual(badness("fail", crash, 4, 1.0), 4.0)
        nothing = {"task_completion": None, "drones_lost": 0, "min_separation": None}
        self.assertEqual(badness("error", nothing, 4, 1.0), 1.0)


class TestNovelty(unittest.TestCase):
    def test_distances(self):
        self.assertAlmostEqual(gene_distance([0, 0], [1, 1]), 1.0)
        self.assertAlmostEqual(gene_distance([0.1, 0.5], [0.4, 0.5]), 0.3 / math.sqrt(2))
        a, b = candidate([0], x=0, y=0, t=0), candidate([0], "wind", 1, 1, 1)
        self.assertAlmostEqual(descriptor_distance(a["descriptor"], b["descriptor"]), 1.0)

    def test_nearest(self):
        me = candidate([0.5, 0.5])
        self.assertEqual(novelty(me, []), 1.0)
        self.assertEqual(novelty(me, [candidate([0.5, 0.5])]), 0.0)
        far, near = candidate([1, 1]), candidate([0.5, 0.7], x=0.5)
        self.assertAlmostEqual(novelty(me, [far, near]), 0.2 / math.sqrt(2) / 2)

    def test_descriptor(self):
        failures = [{"drone": 3, "t": 1.0, "primary": "gps_error"},
                    {"drone": 1, "t": 1.5, "primary": "wind"}]
        found = descriptor(scenario(), failures, {3: (25, 60), 1: (0, 0)}, 2.0)
        self.assertEqual(found, {"x": 0.25, "y": 1.0, "t": 0.5, "primary": "gps_error"})
        self.assertEqual(descriptor(scenario(), [], {}, 2.0),
                         {"x": 0.5, "y": 0.5, "t": 1.0, "primary": "no_event"})


class TestClusters(unittest.TestCase):
    def test_close_and_same_cause(self):
        clusters = []
        self.assertEqual(join_cluster(clusters, candidate([0.1, 0.1])), 0)
        self.assertEqual(join_cluster(clusters, candidate([0.2, 0.2])), 0)
        self.assertEqual(join_cluster(clusters, candidate([0.1, 0.1], "wind")), 1)
        # Compared with the first member, not with the newest.
        self.assertEqual(join_cluster(clusters, candidate([0.3, 0.3])), 2)

    def test_top(self):
        failures = [candidate([0.1], badness=2, novel=0.5, index=0),
                    candidate([0.12], badness=3, index=1, method="random"),
                    candidate([0.5], badness=2, novel=0.9, index=2),
                    candidate([0.9], badness=1, index=3)]
        top = top_failures(failures, 2)
        self.assertEqual([c[0]["index"] for c in top], [1, 2])
        self.assertEqual([c["index"] for c in top[0]], [1, 0])


class TestNsga(unittest.TestCase):
    POINTS = [(1, 5), (3, 3), (5, 1), (2, 2), (1, 1), (3, 3)]

    def test_fronts(self):
        self.assertEqual(non_dominated_sort(self.POINTS), [[0, 1, 2, 5], [3], [4]])

    def test_crowding(self):
        points = [(1, 5), (2, 4), (4, 2), (5, 1)]
        d = crowding(points, [0, 1, 2, 3])
        self.assertEqual((d[0], d[3]), (math.inf, math.inf))
        self.assertAlmostEqual(d[1], 3 / 4 + 3 / 4)
        self.assertAlmostEqual(d[2], 3 / 4 + 3 / 4)
        self.assertEqual(crowding([(1, 1)], [0]), {0: math.inf})
        flat = crowding([(1, 1)] * 3, [0, 1, 2])
        self.assertEqual(flat[1], 0.0)

    def test_survivors(self):
        points = [(1, 1), (1, 5), (2, 4), (2.1, 3.9), (4, 2), (5, 1)]
        population = [{"badness": b, "novelty": n} for b, n in points]
        kept = [(c["badness"], c["novelty"]) for c in survivors(population, 4)]
        # The ends first, then the least crowded; the dominated point is out.
        self.assertEqual(set(kept[:2]), {(1, 5), (5, 1)})
        self.assertIn((4, 2), kept)
        self.assertNotIn((1, 1), kept)

    def test_offspring(self):
        population = [{"genes": [0.0] * 8, "badness": 1, "novelty": 0},
                      {"genes": [1.0] * 8, "badness": 2, "novelty": 1}]
        children = offspring(population, random.Random(3), 7)
        self.assertEqual(len(children), 7)
        self.assertTrue(all(len(c) == 8 and all(0 <= g <= 1 for g in c)
                            for c in children))
        self.assertEqual(children, offspring(population, random.Random(3), 7))


class TestScreenSeeds(unittest.TestCase):
    def test_stream(self):
        seen = []
        for g in range(50):
            seeds = generation_seeds(1, g, 3)
            self.assertEqual(seeds, generation_seeds(1, g, 3))
            seen += seeds
        self.assertEqual(len(set(seen)), 150)
        # Far above the confirm seeds (1000..).
        self.assertGreaterEqual(min(seen), 100000)
        self.assertNotEqual(generation_seeds(1, 0, 3), generation_seeds(2, 0, 3))

    def test_failure_rule(self):
        def failures(failed, runs):
            verdicts = ["fail"] * (failed - 1) + ["error"] * min(failed, 1)
            verdicts += ["pass"] * (runs - failed)
            return len(pooled_failures([{"verdict": v} for v in verdicts]))

        for failed, runs, counts in ((0, 2, False), (1, 1, False), (1, 2, False),
                                     (1, 4, False), (2, 2, True), (2, 8, True),
                                     (2, 9, False), (3, 12, True), (3, 13, False)):
            self.assertEqual(failures(failed, runs), failed if counts else 0,
                             (failed, runs))


class ScriptedPool:
    """Stands for the worker pool: a candidate fails on the first `bad` of every
    job's seeds, `bad` coming from the test."""

    def __init__(self):
        self.bad = {}            # the candidate's time limit -> failing seeds

    def map(self, function, jobs):
        done = []
        for job in jobs:
            bad = self.bad[job["content"]["time_limit"]]
            runs = []
            for number, seed in enumerate(job["seeds"]):
                failed = number < bad
                runs.append({
                    "seed": seed, "verdict": "fail" if failed else "pass",
                    "primary": "wind" if failed else None,
                    "badness": 2.0 if failed else 0.5,
                    "descriptor": {"x": 0.5, "y": 0.5, "t": 0.5, "primary": "wind"}
                    if failed else None})
            done.append({"invalid": None, "runs": runs})
        return done


class TestPooled(Temp):
    def test_rerun_pools_and_drops(self):
        d = load_definition(self.definition(screen="resample"))
        pool, log = ScriptedPool(), io.StringIO()
        method = search._Method("ga", d, pool, log)
        # Two candidates close in genes, so in one cluster; a third that fails
        # on one seed only.
        genes = [[0.50], [0.55], [0.90]]
        limits = [knob_values(d["knobs"], g)["limit"] for g in genes]
        pool.bad = dict(zip(limits, (2, 2, 1)))
        first, second, third = method.evaluate(0, genes)
        self.assertEqual([c["failed"] for c in (first, second, third)],
                         [True, True, False])
        self.assertEqual((third["badness"], third["novelty"]), (1.25, 0.0))
        self.assertEqual(method.distinct, [1, 1, 1])
        self.assertEqual((first["novelty"], first["cluster"], second["cluster"]),
                         (1.0, 0, 0))

        pool.bad = dict(zip(limits, (0, 2, 1)))
        for g in range(1, 4):              # 2 failures of 8 seeds: still one
            method.rerun(g, [first])
        self.assertTrue(first["failed"])
        self.assertEqual(first["badness"], (2 * 2.0 + 6 * 0.5) / 8)
        self.assertEqual(first["novelty"], 1.0)
        method.rerun(4, [first])           # 2 of 10: dropped
        self.assertEqual((first["failed"], first["novelty"], first["primary"]),
                         (False, 0.0, None))
        self.assertEqual(method.archive, [second])
        self.assertEqual((len(method.clusters), second["cluster"]), (1, 0))
        self.assertIs(method.clusters[0][0], second)

        method.rerun(5, [third])           # 2 of 4: now it counts
        self.assertTrue(third["failed"])
        self.assertEqual(method.archive, [second, third])
        self.assertEqual(third["badness"], 1.25)
        self.assertGreater(third["novelty"], 0)

        totals = method.totals()
        self.assertEqual((totals["evaluations"], totals["reruns"], totals["failing"]),
                         (8, 5, 2))
        # The best so far is the best of the pooled records, so it can fall.
        self.assertEqual(method.best[-1], second["badness"])
        lines = [json.loads(line) for line in log.getvalue().splitlines()]
        self.assertEqual([line["index"] for line in lines], [*range(8)])
        self.assertEqual([line.get("rerun", False) for line in lines],
                         [False] * 3 + [True] * 5)
        last = lines[-1]
        self.assertEqual((last["of"], last["generation"], last["genes"]), (2, 5, [0.9]))
        self.assertEqual([s["seed"] for s in last["seeds"]], generation_seeds(1, 5, 2))
        self.assertEqual(third["generation"], 0)


class TestFakeSearch(Temp):
    def run_it(self, definition, **kw):
        return run_search(definition, out=self.temp / "out", engine=FakeEngine(), **kw)

    def lines(self, name):
        text = (self.temp / "out" / name).read_text(encoding="utf-8")
        return [json.loads(line) for line in text.splitlines()]

    def read(self, name):
        return json.loads((self.temp / "out" / name).read_text(encoding="utf-8"))

    def test_end_to_end(self):
        folder, summary = self.run_it(self.definition())
        evaluations = self.lines("evaluations.jsonl")
        self.assertEqual([e["method"] for e in evaluations], ["ga"] * 20 + ["random"] * 20)
        self.assertEqual([e["index"] for e in evaluations], [*range(20)] * 2)
        self.assertEqual([e["generation"] for e in evaluations[:20]],
                         [0] * 6 + [1] * 6 + [2] * 6 + [3] * 2)
        for e in evaluations:
            self.assertEqual(e["failed"], e["knobs"]["limit"] <= 0.3, e["knobs"])
            self.assertEqual([s["seed"] for s in e["seeds"]], [101, 102])
            self.assertEqual(e["failed"], e["badness"] > 0)
            if e["failed"]:
                self.assertEqual(e["primary"], "no_event")
            else:
                self.assertEqual(e["novelty"], 0)
        # Both methods start from their own random genes.
        rng = random.Random(2)
        self.assertEqual(evaluations[20]["genes"], [rng.random()])

        curves = self.read("curves.json")
        for method in ("ga", "random"):
            distinct = curves[method]["distinct"]
            self.assertEqual(len(distinct), 20)
            self.assertEqual(distinct, sorted(distinct))
            self.assertEqual(summary["totals"][method]["distinct"], distinct[-1])
            self.assertEqual(summary["totals"][method]["area"], sum(distinct))
        archive = self.read("archive.json")["failures"]
        self.assertEqual(len(archive), sum(e["failed"] for e in evaluations))

        cases = self.lines("confirm.jsonl")
        self.assertTrue(cases)
        self.assertEqual(cases, summary["cases"])
        for case in cases:
            self.assertEqual([s["seed"] for s in case["seeds"]], [*range(1000, 1008)])
            self.assertEqual((case["failures"], case["failure_rate"], case["confirmed"]),
                             (8, 1.0, True))
            self.assertGreater(case["ci_low"], 0.25)
            found = self.read(case["found"])
            self.assertEqual(found["time_limit"], case["knobs"]["limit"])
            self.assertEqual(found["found_by"]["method"], case["method"])
            self.assertEqual(found["found_by"]["genes"], case["genes"])
            self.assertEqual(found["found_by"]["ci"], [case["ci_low"], case["ci_high"]])
            self.assertIn("tags", found)
            run = folder / case["run"]
            self.assertTrue((run / "explanations.json").is_file())
            meta = json.loads((run / "meta.json").read_text())
            self.assertEqual(found["model"], meta.get("model", 1))    # found on
            self.assertEqual(json.loads((run / "meta.json").read_text())["seed"], 1000)
        report = (folder / "report.md").read_text(encoding="utf-8")
        self.assertIn("Area under the distinct-failure curve", report)
        self.assertIn("### Case 1", report)
        self.assertEqual(self.read("search.json")["search_seed"], 1)

        saved = save_found(folder, self.temp / "saved")
        self.assertEqual(len(saved), len(cases))
        self.assertEqual(save_found(folder, self.temp / "saved"), saved)
        saved[0].write_text("{}")
        self.assertTrue(save_found(folder, self.temp / "saved")[0].stem.endswith("_2"))
        self.assertEqual(saved[0].read_text(), "{}")

    def test_fixed_is_the_default(self):
        outputs = []
        for number, change in enumerate(({}, {"screen": "fixed"})):
            folder, _ = run_search(self.definition(**change), engine=FakeEngine(),
                                   out=self.temp / str(number))
            outputs.append((folder / "evaluations.jsonl").read_bytes())
        self.assertEqual(outputs[0], outputs[1])
        for line in outputs[0].splitlines():
            self.assertEqual(list(json.loads(line)),
                             ["method", "generation", "index", "genes", "knobs",
                              "invalid", "failed", "badness", "novelty", "primary",
                              "seeds"])

    def test_resample(self):
        # Flies nowhere, and so fails, on even seeds.
        definition = self.definition(
            screen="resample", args={"every": 2}, budget=40, population=6,
            search_seed=3,
            knobs=[{"name": "limit", "type": "float", "path": "/time_limit",
                    "min": 1.0, "max": 2.0}])
        folder, summary = self.run_it(definition)
        evaluations = self.lines("evaluations.jsonl")
        ga, rand = evaluations[:40], evaluations[40:]
        self.assertEqual([e["method"] for e in evaluations], ["ga"] * 40 + ["random"] * 40)
        for lines in (ga, rand):
            self.assertEqual([e["index"] for e in lines], [*range(40)])
            for e in lines:
                self.assertEqual([s["seed"] for s in e["seeds"]],
                                 generation_seeds(3, e["generation"], 2))
        # 6 new, then 6 parents + 6 new, twice, then 6 parents + 4 new.
        self.assertEqual([(e["generation"], e.get("rerun", False)) for e in ga],
                         [(0, False)] * 6
                         + [(g, again) for g in (1, 2) for again in [True] * 6 + [False] * 6]
                         + [(3, True)] * 6 + [(3, False)] * 4)
        self.assertEqual([e["generation"] for e in rand],
                         [g for g in range(7) for _ in range(6)][:40])
        self.assertFalse(any("rerun" in e for e in rand))

        # Every line carries the record pooled over all the candidate's seeds.
        for lines in (ga, rand):
            verdicts, last = {}, {}
            for e in lines:
                of = e.get("of", e["index"])
                if e.get("rerun"):
                    self.assertEqual(e["genes"], lines[of]["genes"])
                    self.assertNotIn("rerun", lines[of])
                verdicts.setdefault(of, []).extend(e["seeds"])
                self.assertEqual(e["failed"], bool(pooled_failures(verdicts[of])))
                if not e["failed"]:
                    self.assertEqual(e["novelty"], 0)
                last[of] = e
            method = lines[0]["method"]
            archive = [f for f in self.read("archive.json")["failures"]
                       if f["method"] == method]
            self.assertEqual(sorted(f["index"] for f in archive),
                             sorted(i for i, e in last.items() if e["failed"]))
            for f in archive:
                self.assertEqual(f["badness"], last[f["index"]]["badness"])
            totals = summary["totals"][method]
            self.assertEqual((totals["evaluations"], totals["failing"]), (40, len(archive)))
            self.assertEqual(totals["distinct"], len({f["cluster"] for f in archive}))
            self.assertEqual(totals["distinct"],
                             self.read("curves.json")[method]["distinct"][-1])
        self.assertEqual(summary["totals"]["ga"]["reruns"], 18)
        self.assertEqual(summary["totals"]["random"]["reruns"], 0)
        for case in summary["cases"]:
            self.assertEqual([s["seed"] for s in case["seeds"]], [*range(1000, 1008)])
        report = (folder / "report.md").read_text(encoding="utf-8")
        self.assertIn("| Re-runs among them | 18 | 0 |", report)
        self.assertIn("new each generation", report)

    def test_resample_budget_ends_among_the_reruns(self):
        _, summary = self.run_it(self.definition(screen="resample", budget=10,
                                                 population=6, confirm_top=0))
        ga = self.lines("evaluations.jsonl")[:10]
        self.assertEqual([e.get("rerun", False) for e in ga], [False] * 6 + [True] * 4)
        self.assertEqual(summary["totals"]["ga"]["evaluations"], 10)

    def test_resample_does_not_rerun_invalid_parents(self):
        definition = self.definition(screen="resample", budget=8, population=4,
                                     knobs=[dict(RECT, x=[9, 11], y=[9, 10])])
        _, summary = self.run_it(definition)
        self.assertEqual((summary["totals"]["ga"]["invalid"],
                          summary["totals"]["ga"]["reruns"]), (8, 0))

    def test_rarely_failing_case_is_not_confirmed(self):
        # Fails on seeds divisible by 101: screen seed 101, and no confirm seed
        # but 1010.
        definition = self.definition(
            args={"every": 101}, confirm_seeds=20,
            knobs=[{"name": "limit", "type": "float", "path": "/time_limit",
                    "min": 1.0, "max": 2.0}])
        folder, summary = self.run_it(definition)
        case = summary["cases"][0]
        self.assertEqual((case["failures"], case["n"], case["confirmed"]), (1, 20, False))
        self.assertIsNone(case["found"])
        self.assertTrue(case["run"].endswith("__s1010"))
        self.assertTrue((folder / case["run"]).is_dir())
        self.assertFalse((folder / "found").exists())

    def test_no_failures(self):
        definition = self.definition(
            knobs=[{"name": "limit", "type": "float", "path": "/time_limit",
                    "min": 1.0, "max": 2.0}])
        folder, summary = self.run_it(definition)
        self.assertEqual(summary["cases"], [])
        self.assertEqual(summary["totals"]["ga"]["distinct"], 0)
        self.assertIn("None.", (folder / "report.md").read_text(encoding="utf-8"))

    def test_invalid_candidates_use_the_budget(self):
        definition = self.definition(knobs=[dict(RECT, x=[9, 11], y=[9, 10])],
                                     budget=8, population=4)
        _, summary = self.run_it(definition)
        self.assertEqual(summary["totals"]["ga"]["evaluations"], 8)
        self.assertEqual(summary["totals"]["ga"]["invalid"], 8)
        first = self.lines("evaluations.jsonl")[0]
        self.assertEqual((first["badness"], first["failed"], first["seeds"]),
                         (0, False, []))
        self.assertIn("drone 0", first["invalid"])

    def test_controller_errors_are_failures(self):
        _, summary = self.run_it(self.definition(controller="Broken", budget=4,
                                                 population=4, confirm_top=1))
        self.assertEqual(summary["totals"]["ga"]["failing"], 4)
        self.assertEqual(summary["cases"][0]["primary"], "controller_error")

    def test_budget_override_and_bad_files(self):
        self.assertEqual(load_definition(self.definition(), budget=7)["budget"], 7)
        for change in ({"note": 1}, {"budget": 0}, {"population": 1}, {"screen_seeds": []},
                       {"safety_gap": 0}, {"knobs": []}, {"what": 1},
                       {"screen": "random"}, {"screen": "resample", "screen_seeds": [1]},
                       {"scenario": "no-such.json"}):
            with self.assertRaises(SearchError, msg=change):
                load_definition(self.definition(**change))
        with self.assertRaises(SearchError):
            self.run_it(self.definition(controller="Missing"))
        with contextlib.redirect_stderr(io.StringIO()):
            self.assertEqual(search.main([str(self.temp / "no-such.json")]), 2)

    def test_shipped_searches_load(self):
        # Defense searches (defense-*.json) are a different kind, read by their own
        # example, not generic run_search definitions. Falsification searches
        # (falsify-*.json) are generic ones with an objective: test_falsify.py.
        found = [load_definition(path) for path in sorted((ROOT / "searches").glob("*.json"))
                 if not path.name.startswith(("defense-", "falsify-"))]
        self.assertEqual([d["name"] for d in found],
                         ["orca-crossing", "planned-orca-crossing", "robust-orca-crossing"])
        plain, planned, robust = found
        self.assertEqual(robust["knobs"][:-1], plain["knobs"])
        self.assertEqual(robust["knobs"][-1]["type"], "rect")
        self.assertNotIn("rect", [knob["type"] for knob in plain["knobs"]])
        # The planned search is the robust one with another controller, nothing else.
        for key in set(planned) | set(robust):
            if key not in ("name", "note", "controller"):
                self.assertEqual(planned.get(key), robust.get(key), key)
        self.assertEqual(planned["controller"]["class"], "OrcaPlanned")
        for d in found:
            self.assertIn("obstacle", d["note"])
            self.assertEqual(d["screen"], "resample")
            self.assertEqual((d["confirm"], d["confirm_mode"]), ("equal", "fixed"))


class TestBadnessTerms(unittest.TestCase):
    def test_terms(self):
        metrics = {"task_completion": 0.75, "drones_lost": 2, "min_separation": 0.25}
        terms = badness_terms("fail", metrics, 20, 1.0)
        self.assertEqual(terms, {"fail": 1.0, "incomplete": 0.25, "lost": 0.1,
                                 "gap": 0.75})
        self.assertEqual(sum(terms.values()), badness("fail", metrics, 20, 1.0))
        nothing = {"task_completion": None, "min_separation": None}
        self.assertEqual(badness_terms("pass", nothing, 0, 1.0),
                         dict.fromkeys(search.TERMS, 0.0))


class TestLatinHypercube(unittest.TestCase):
    def test_one_value_per_slice(self):
        sample = latin_hypercube(random.Random(5), 8, 3)
        self.assertEqual((len(sample), len(sample[0])), (8, 3))
        for gene in zip(*sample):
            self.assertEqual(sorted(int(v * 8) for v in gene), [*range(8)])
        self.assertEqual(sample, latin_hypercube(random.Random(5), 8, 3))
        self.assertNotEqual(sample, latin_hypercube(random.Random(6), 8, 3))


FIXED = {"confirm": "equal", "confirm_mode": "fixed", "confirm_seeds": 20,
         "rare_rate": 0.05}
RARE = dict(FIXED, confirm_mode="rare")


class TestConfirmRules(unittest.TestCase):
    def test_fixed(self):
        self.assertEqual(batch_sizes(FIXED), [20])
        self.assertEqual(judge_case(FIXED, 9, 20), "confirmed")
        self.assertEqual(judge_case(FIXED, 8, 20), "not_confirmed")

    def test_rare(self):
        self.assertEqual(batch_sizes(RARE), [20] * 5)
        self.assertEqual(batch_sizes(dict(RARE, confirm_seeds=30)), [30, 30, 30, 10])
        self.assertEqual(batch_sizes(dict(RARE, confirm_seeds=150)), [150])
        self.assertIsNone(judge_case(RARE, 2, 20))
        self.assertEqual(judge_case(RARE, 3, 20), "confirmed")
        self.assertEqual(judge_case(RARE, 3, 100), "confirmed")
        # No failure: the interval ends below 5% from 73 seeds on.
        self.assertIsNone(judge_case(RARE, 0, 72))
        self.assertEqual(judge_case(RARE, 0, 73), "below_rate")
        self.assertIsNone(judge_case(RARE, 1, 100))
        # A high target rate: three failures of many seeds are below it.
        self.assertEqual(judge_case(dict(RARE, rare_rate=0.2), 3, 100), "below_rate")

    def test_chance_fixed(self):
        tail = sum(math.comb(20, k) * 0.45 ** k * 0.55 ** (20 - k) for k in range(9, 21))
        self.assertAlmostEqual(confirm_chance(FIXED, 0.45), tail)

    def test_chance_rare(self):
        self.assertEqual((confirm_chance(RARE, 0), confirm_chance(RARE, 1)), (0, 1))
        chances = [confirm_chance(RARE, p) for p in (0.01, 0.03, 0.05, 0.1, 0.3)]
        self.assertEqual(chances, sorted(chances))
        # Checked against drawing the sequential rule many times.
        rng, confirmed, tries = random.Random(1), 0, 20000
        for _ in range(tries):
            failures = n = 0
            for size in batch_sizes(RARE):
                failures += sum(rng.random() < 0.05 for _ in range(size))
                n += size
                decision = judge_case(RARE, failures, n)
                if decision:
                    break
            confirmed += decision == "confirmed"
        self.assertAlmostEqual(confirm_chance(RARE, 0.05), confirmed / tries, delta=0.01)


class TestWeights(unittest.TestCase):
    def test_rank_correlation(self):
        self.assertAlmostEqual(rank_correlation([1, 2, 3], [10, 20, 30]), 1.0)
        self.assertAlmostEqual(rank_correlation([1, 2, 3], [3, 2, 1]), -1.0)
        self.assertAlmostEqual(rank_correlation([1, 2, 3, 4, 5], [2, 1, 4, 3, 5]), 0.8)
        # Ties share a rank: ranks (1.5, 1.5, 3) against (1, 2, 3).
        self.assertAlmostEqual(rank_correlation([1, 1, 2], [1, 2, 3]), math.sqrt(3) / 2)
        self.assertIsNone(rank_correlation([1, 2], [1, 2]))
        self.assertIsNone(rank_correlation([1, 1, 1], [1, 2, 3]))

    def failures(self, *rows):
        return [{"terms": dict(zip(search.TERMS, row)), "method": "ga", "index": i,
                 "badness": sum(row), "runs": [], "primary": "wind"}
                for i, row in enumerate(rows)]

    def test_check(self):
        # Doubling "fail" turns the order round; doubling "gap" changes nothing.
        failures = self.failures((0.0, 1.0, 0.9, 0.0), (0.5, 0.6, 0.5, 0.0),
                                 (1.0, 0.2, 0.1, 0.0))
        found = weight_check(failures)
        self.assertEqual([w["weights"] for w in found], [[2, 1, 1, 1], [1, 1, 1, 2]])
        self.assertAlmostEqual(found[0]["correlation"], -1.0)
        self.assertAlmostEqual(found[1]["correlation"], 1.0)
        report = "\n".join(search._worst_table(failures, [], found))
        self.assertIn("The ranking depends on the weights.", report)
        holding = weight_check(self.failures((1, 1, 1, 1), (1, 0.5, 0, 0), (0, 0, 0, 0)))
        report = "\n".join(search._worst_table(failures, [], holding))
        self.assertIn("the ranking holds", report)


class TestVerdict(unittest.TestCase):
    TOTALS = {m: {"distinct": 3} for m in search.METHODS}

    def resolved(self, **changes):
        return {**FIXED, "budget": 480, "confirm_top": 10, "knobs": [FLOAT, FAULT],
                **changes}

    def test_nothing_confirmed(self):
        lines = verdict_lines(self.resolved(), self.TOTALS, [{"confirmed": False}])
        self.assertIn("No repeatable failure found within: f 2 to 6; k (off, or "
                      "gps_dropout/motor_weak; at 0 to 10 s", lines[0])
        self.assertIn("budget 480 per method, confirmation 20 fresh seeds", lines[0])
        # 9 of 20 confirm, so p = 45%, found 58.6% of the time: rounded down.
        self.assertIn("A failure with rate ≥ 45% would be found with chance ≥ 58%.",
                      lines[0])
        self.assertIn("confirmation step alone", lines[1])
        self.assertNotIn("breakable", " ".join(lines))

    def test_rare_and_undecided(self):
        lines = verdict_lines(self.resolved(confirm_mode="rare"), self.TOTALS,
                              [{"confirmed": False, "decision": "undecided"}])
        self.assertIn("rate ≥ 5% would be found with chance ≥ 88%.", lines[0])
        self.assertIn("1 case(s) are undecided", lines[-1])

    def test_confirmed(self):
        lines = verdict_lines(self.resolved(), self.TOTALS,
                              [{"confirmed": True}, {"confirmed": False}])
        self.assertEqual(len(lines), 1)
        self.assertTrue(lines[0].startswith("Repeatable failures found: 1 of 2 cases"))

    def test_knob_ranges(self):
        self.assertEqual(knob_range(CHOICE), 'c one of ["x", "y", "z"]')
        self.assertEqual(knob_range(BOOL), "b off or on")
        self.assertEqual(knob_range(RECT),
                         "r (x 20 to 40, y 5 to 35, w 1 to 6, h 1 to 6)")


class TestSection7Search(Temp):
    ALWAYS = [{"name": "limit", "type": "float", "path": "/time_limit",
               "min": 1.0, "max": 2.0}]

    def run_it(self, definition, out="out"):
        return run_search(definition, out=self.temp / out, engine=FakeEngine())

    def lines(self, name, out="out"):
        text = (self.temp / out / name).read_text(encoding="utf-8")
        return [json.loads(line) for line in text.splitlines()]

    def test_equal(self):
        definition = self.definition(confirm="equal", confirm_top=4, budget=30)
        folder, summary = self.run_it(definition)
        evaluations = self.lines("evaluations.jsonl")
        ga, rand = evaluations[:30], evaluations[30:]
        # One Latin hypercube sample, the same for both methods.
        first = [e["genes"] for e in ga[:6]]
        self.assertEqual(first, [e["genes"] for e in rand[:6]])
        self.assertEqual(first, latin_hypercube(random.Random("first 1"), 6, 1))
        self.assertNotEqual(ga[6]["genes"], rand[6]["genes"])
        for e in evaluations:
            self.assertEqual(list(e["terms"]), list(search.TERMS))
            self.assertAlmostEqual(sum(e["terms"].values()), e["badness"])

        archive = json.loads((folder / "archive.json").read_text())["failures"]
        for method in search.METHODS:
            own = [c for c in summary["cases"] if c["method"] == method]
            totals = summary["totals"][method]
            self.assertEqual(len(own), min(2, totals["distinct"]))
            self.assertTrue(own)
            # Each case is the first member of a different distinct failure.
            firsts = {}
            for f in archive:
                if f["method"] == method:
                    firsts.setdefault(f["cluster"], f["index"])
            self.assertLessEqual({c["index"] for c in own}, set(firsts.values()))
            self.assertEqual(len({c["index"] for c in own}), len(own))
            for c in own:
                self.assertEqual(c["members"][method], sum(c["members"].values()))
                self.assertIn("terms", c)
                self.assertNotIn("decision", c)
            self.assertEqual(totals["confirmed_rate"], 1.0)
            self.assertEqual((totals["rate_ci_low"], totals["rate_ci_high"]),
                             wilson(len(own), len(own)))
        report = (folder / "report.md").read_text(encoding="utf-8")
        for text in ("## Verdict", "Repeatable failures found",
                     "## Confirmed failure rate per method", "intervals overlap",
                     "## Worst by badness (secondary)",
                     "| fail | incomplete | lost | gap |", "- Badness terms: fail",
                     "Latin hypercube"):
            self.assertIn(text, report)
        self.assertNotIn("| Best badness |", report)
        self.assertEqual([w["weights"] for w in summary["weights"]],
                         [[2, 1, 1, 1], [1, 1, 1, 2]])
        self.assertTrue(summary["verdict"].startswith("Repeatable failures found"))
        resolved = json.loads((folder / "search.json").read_text())
        self.assertEqual((resolved["confirm"], resolved["confirm_mode"],
                          resolved["rare_rate"]), ("equal", "fixed", 0.05))
        # The same search again draws the same cases.
        _, again = self.run_it(definition, "again")
        self.assertEqual([(c["method"], c["index"]) for c in again["cases"]],
                         [(c["method"], c["index"]) for c in summary["cases"]])

    def test_verdict_prints_on_a_cp1252_console(self):
        path = self.temp / "search.json"
        path.write_text(json.dumps(self.definition(
            confirm="equal", knobs=self.ALWAYS, budget=2, population=2)),
            encoding="utf-8")
        console = io.TextIOWrapper(io.BytesIO(), encoding="cp1252")
        with contextlib.redirect_stdout(console),                 contextlib.redirect_stderr(io.StringIO()):
            code = search.main([str(path), "--workers", "1",
                                "--out", str(self.temp / "cli")])
        console.flush()
        self.assertEqual(code, 0)
        self.assertIn(b"would be found with chance >= ", console.buffer.getvalue())

    def test_equal_draw_is_random(self):
        class Method:
            def __init__(self, name):
                self.name, self.clusters = name, [[i] for i in range(50)]

        methods = [Method("ga"), Method("random")]
        drawn = search.equal_sample(methods, 5, 1)
        self.assertEqual(drawn, search.equal_sample(methods, 5, 1))
        self.assertEqual(len(drawn), 10)
        self.assertNotEqual(drawn[:5], [[i] for i in range(5)])
        self.assertNotEqual(drawn, search.equal_sample(methods, 5, 2))
        self.assertEqual(len(search.equal_sample(methods, 80, 1)), 100)

    def test_old_modes_get_nothing_new(self):
        outputs = []
        for number, change in enumerate(({}, {"confirm": "top", "confirm_mode": "fixed",
                                              "rare_rate": 0.1})):
            folder, summary = self.run_it(self.definition(**change), str(number))
            report = (folder / "report.md").read_text(encoding="utf-8")
            self.assertNotIn("## Verdict", report)
            self.assertNotIn("verdict", summary)
            self.assertIn("| Best badness |", report)
            outputs.append([(folder / name).read_bytes() for name in
                            ("evaluations.jsonl", "archive.json", "curves.json",
                             "confirm.jsonl")])
            self.assertNotIn(b'"terms"', b"".join(outputs[-1]))
        self.assertEqual(outputs[0], outputs[1])
        resolved = json.loads((self.temp / "0" / "search.json").read_text())
        self.assertNotIn("confirm", resolved)

    def rare(self, every, screen_seeds, **changes):
        definition = self.definition(
            args={"every": every}, confirm_mode="rare", confirm_top=1, confirm_seeds=20,
            screen_seeds=screen_seeds, budget=4, population=4, knobs=self.ALWAYS,
            **changes)
        folder, summary = self.run_it(definition)
        case = summary["cases"][0]
        self.assertEqual([s["seed"] for s in case["seeds"]],
                         [*range(1000, 1000 + case["seeds_used"])])
        self.assertEqual(case["n"], case["seeds_used"])
        self.assertEqual((case["ci_low"], case["ci_high"]),
                         wilson(case["failures"], case["n"]))
        return folder, summary, case

    def test_rare_confirmed_late(self):
        # Seeds divisible by 11: 2 of the first 20 confirm seeds, 4 of 40.
        folder, _, case = self.rare(11, [110, 121])
        self.assertEqual((case["seeds_used"], case["failures"], case["decision"],
                          case["confirmed"]), (40, 4, "confirmed", True))
        self.assertTrue((folder / case["found"]).is_file())
        report = (folder / "report.md").read_text(encoding="utf-8")
        self.assertIn("- Decision after 40 seeds: confirmed", report)
        self.assertNotIn("## Confirmed failure rate per method", report)

    def test_rare_undecided(self):
        # Only confirm seed 1010 divides by 101.
        folder, summary, case = self.rare(101, [101, 202])
        self.assertEqual((case["seeds_used"], case["failures"], case["decision"],
                          case["confirmed"]), (100, 1, "undecided", False))
        self.assertTrue(summary["verdict"].startswith("No repeatable failure found"))
        report = (folder / "report.md").read_text(encoding="utf-8")
        self.assertIn("case(s) are undecided", report)
        self.assertNotIn("breakable", report)

    def test_rare_below_the_rate(self):
        _, _, case = self.rare(101, [101, 202], rare_rate=0.1)
        self.assertEqual((case["seeds_used"], case["decision"], case["confirmed"]),
                         (60, "below_rate", False))

    def test_no_failures(self):
        folder, summary = self.run_it(self.definition(confirm="equal",
                                                      knobs=self.ALWAYS))
        self.assertEqual(summary["cases"], [])
        self.assertIsNone(summary["totals"]["ga"]["confirmed_rate"])
        self.assertIn("No repeatable failure found within: limit 1 to 2, budget 20",
                      summary["verdict"])
        self.assertIn("cannot be compared",
                      (folder / "report.md").read_text(encoding="utf-8"))

    def test_bad_values(self):
        for change in ({"confirm": "best"}, {"confirm_mode": "often"}, {"rare_rate": 0},
                       {"rare_rate": 1}, {"confirm": "equal", "confirm_top": 1}):
            with self.assertRaises(SearchError, msg=change):
                load_definition(self.definition(**change))


class TestRealEngine(Temp):
    def test_same_with_one_and_four_workers(self):
        self.one_and_four_workers("fixed")

    def test_resample_same_with_one_and_four_workers(self):
        lines = self.one_and_four_workers("resample")
        self.assertTrue(any(l.get("rerun") for l in lines))

    def test_equal_and_rare_same_with_one_and_four_workers(self):
        lines = self.one_and_four_workers("resample", confirm="equal",
                                          confirm_mode="rare", rare_rate=0.3)
        self.assertIn("terms", lines[0])

    def one_and_four_workers(self, screen, **changes):
        sc = scenario(
            control_hz=20, time_limit=6,
            drone_types={"quad": {"max_speed": 4, "max_accel": 8,
                                  "sensors": {"neighbour_range": 8}}},
            drones=[{"id": 0, "type": "quad", "x": 5, "y": 20},
                    {"id": 1, "type": "quad", "x": 25, "y": 20.2}],
            mission={"waypoints": [{"drone": 0, "x": 25, "y": 20, "radius": 1.5},
                                   {"drone": 1, "x": 5, "y": 20, "radius": 1.5}]})
        shipped = json.loads((ROOT / "searches" / "orca-crossing.json").read_text())
        # With an obstacle too, so that every kind of shipped knob and a rect run.
        knobs = [*shipped["knobs"], dict(RECT, x=[10, 18], y=[16, 22])]
        definition = self.definition(sc, knobs=knobs, budget=12, population=4,
                                     confirm_seeds=4, confirm_top=2, screen=screen,
                                     **changes)
        definition["controller"] = {"file": "examples/orca.py", "class": "Orca"}
        outputs = []
        for workers in (1, 4):
            folder, _ = run_search(definition, workers=workers,
                                   out=self.temp / f"w{workers}")
            outputs.append({name: (folder / name).read_bytes() for name in
                            ("evaluations.jsonl", "archive.json", "curves.json",
                             "confirm.jsonl")})
        self.assertEqual(outputs[0], outputs[1])
        lines = [json.loads(l) for l in outputs[0]["evaluations.jsonl"].splitlines()]
        self.assertEqual(len(lines), 24)
        self.assertTrue(any(l["failed"] for l in lines))
        self.assertFalse(all(l["invalid"] for l in lines))
        return lines

    def test_engine_refusal_is_invalid(self):
        knobs = [{"name": "miss", "type": "float", "min": 2, "max": 3,
                  "path": "/drone_types/quad/sensors/neighbour_miss"}]
        base = self.definition(knobs=knobs)
        d = load_definition(base)
        job = search._job(d, {"miss": 2.5})
        done = search.evaluate(job)
        self.assertIn("neighbour_miss", done["invalid"])
        self.assertEqual(done["runs"], [])


if __name__ == "__main__":
    unittest.main()
