"""Failure search (docs/m7-spec.md section 3).

    python run_search.py searches/x.json [--workers N] [--budget N] [--save] [--out DIR]

A search changes a base scenario with "knobs" (wind, sensor misses, faults,
obstacles ...) to find the situations in which a controller fails. Every
candidate is a list of genes in [0, 1]. Two methods get the same budget and the
same screen seeds: a small NSGA-II style genetic search with two goals (make it
go badly, and be different from the failures already found) and plain random
search. With "screen": "resample" (docs/m7-spec.md section 6) every generation
gets new screen seeds, so that the genetic search cannot breed candidates that
fail only on a few fixed ones. The worst distinct failures of both are then re-run
with fresh seeds.

"confirm": "equal" and "confirm_mode": "rare" (docs/m7-spec.md section 7) are the
fair and the sequential confirmation. With either of them a search also starts
both methods on one Latin hypercube sample, reports every badness term on its
own, checks the weights and ends in a verdict scoped to what was searched.
Without them the output is what it was before section 7.

A search with an "objective" (docs/p5-spec.md, P5c) judges every run by a
temporal-logic spec instead of the run's pass rules: falsify.py.

Runs go to worker processes; results are taken in candidate order, so the same
search_seed gives the same evaluations.jsonl whatever the number of workers.

Choices the spec leaves open:
  - budget is the number of candidates per method.
  - A pointer that needs a list which is not there makes one: [0, 0] (the
    vectors in a scenario are [x, y] pairs) for a number, [] for "-".
  - A fault knob with a list of drones adds one fault per listed drone.
  - A run that fails without any failure event (the task was not finished) has
    the primary cause "no_event", at the middle of the world, at its end.
  - The descriptor and primary cause of a candidate are those of the first
    screen seed that fails (resample: the first it ever failed on).
  - Gene distance is the root mean square difference, descriptor distance the
    Euclidean distance divided by its largest possible value: both are in [0, 1].
  - Novelty is set once, when the candidate is evaluated, against the failures
    its own method had archived before it. A candidate that did not fail has 0.
    (Resample: set each time a candidate enters the archive.)
  - "equal": a drawn distinct failure is re-run as its first member (the one that
    defines the cluster), not its worst, so that badness does not pick it.
  - "rare": seeds are added "confirm_seeds" at a time, up to RARE_MOST.
  - The weight check ranks the worst distinct failures of both methods (as in the
    report's table) and uses Spearman's rank correlation.

Exit code: 0 = done, 2 = could not run.
"""

import argparse
import copy
import json
import math
import os
import platform
import random
import re
import shutil
import sys
import time
from collections import Counter, defaultdict
from concurrent.futures import ProcessPoolExecutor
from concurrent.futures.process import BrokenProcessPool
from datetime import datetime
from pathlib import Path

from .experiment import _engine, _make_controller
from .engine import EngineError
from .explain import CAUSES
from .recorder import make_run_folder
from .runner import _git_commit, run
from .scenario import load_scenario
from .stats import wilson
from .types import EV_COLLISION, EV_DRONE_LOST

FORMAT_VERSION = 1
ROOT = Path(__file__).resolve().parents[2]
DEFAULT_OUT = ROOT / "runs" / "searches"
FOUND = ROOT / "scenarios" / "found"

METHODS = ("ga", "random")
NO_EVENT = "no_event"        # failed, but nothing happened that could be explained
CROSSOVER = 0.9              # chance that two parents are crossed
SIGMA = 0.1                  # Gaussian mutation, per gene
SAME = 0.15                  # gene distance below this (and same cause): one failure
START_CLEARANCE = 0.5        # m a new obstacle keeps from a drone's start
CONFIRM_START = 1000         # first confirm seed
CONFIRMED = 0.25             # lower end of the failure rate's interval
CONFIRMS = ("top", "equal")
CONFIRM_MODES = ("fixed", "rare")
RARE_MOST = 100              # rare: the most confirm seeds a case gets
RARE_LEAST = 3               # rare: failures that confirm a case
TERMS = ("fail", "incomplete", "lost", "gap")      # the parts of badness
WEIGHTINGS = ((2, 1, 1, 1), (1, 1, 1, 2))          # compared with (1, 1, 1, 1)
WEIGHT_TOP = 20              # failures the weight check ranks
WEIGHT_AGREE = 0.7           # a lower rank correlation: the weights matter
SCREENS = ("fixed", "resample")
RESAMPLE_START = 100000      # first seed a resampled screen may use
FAIL_SHARE = 0.25            # resample: a failure fails this share of its seeds
FAIL_LEAST = 2               # ... and at least this many
DEFAULTS = {"budget": 480, "population": 24, "screen_seeds": [101, 102],
            "confirm_seeds": 20, "confirm_top": 10, "search_seed": 1, "safety_gap": 1.0,
            "screen": "fixed"}
# Not in DEFAULTS: search.json of a search without them stays as it was.
SECTION_7 = {"confirm": "top", "confirm_mode": "fixed", "rare_rate": 0.05}
_KEYS = ("format", "name", "note", "scenario", "controller", "knobs", *DEFAULTS,
         *SECTION_7, "objective")
_KNOB_KEYS = {
    "float": ("path", "min", "max"), "int": ("path", "min", "max"),
    "choice": ("path", "choices"), "bool": ("path",),
    "fault": ("faults", "at", "duration", "strength", "drone"),
    "rect": ("x", "y", "w", "h"),
}
_GENES = {"float": 1, "int": 1, "choice": 1, "bool": 1, "fault": 5, "rect": 4}
_NAME = re.compile(r"[A-Za-z0-9][A-Za-z0-9 ._-]*")


class SearchError(ValueError):
    """The search file, or a file it names, cannot be used."""


def _need(ok, message):
    if not ok:
        raise SearchError(message)


# --- genes and knobs ----------------------------------------------------------

def gene_count(knobs):
    return sum(_GENES[knob["type"]] for knob in knobs)


def _linear(gene, low, high):
    return low + gene * (high - low)


def _pick(gene, count):
    """A gene as an index into a list of this length."""
    return min(int(gene * count), count - 1)


def knob_value(knob, genes):
    """What this knob's genes stand for."""
    kind = knob["type"]
    if kind == "float":
        return _linear(genes[0], knob["min"], knob["max"])
    if kind == "int":
        return math.floor(_linear(genes[0], knob["min"], knob["max"]) + 0.5)
    if kind == "choice":
        return knob["choices"][_pick(genes[0], len(knob["choices"]))]
    if kind == "bool":
        return genes[0] >= 0.5
    if kind == "rect":
        return {key: _linear(gene, *knob[key]) for key, gene in zip("xywh", genes)}
    enabled, which, at, duration, strength = genes
    if enabled < 0.5:
        return {"enabled": False}
    return {"enabled": True, "fault": knob["faults"][_pick(which, len(knob["faults"]))],
            "at": _linear(at, *knob["at"]),
            "duration": _linear(duration, *knob["duration"]),
            "strength": _linear(strength, *knob["strength"]), "drone": knob["drone"]}


def knob_values(knobs, genes):
    """{knob name: value} for a candidate's genes."""
    values, used = {}, 0
    for knob in knobs:
        count = _GENES[knob["type"]]
        values[knob["name"]] = knob_value(knob, genes[used:used + count])
        used += count
    return values


def set_pointer(document, pointer, value):
    """Set the value at a JSON pointer, making missing parents. "-" appends."""
    _need(isinstance(pointer, str) and pointer.startswith("/"),
          f'a path is a JSON pointer starting with "/", got {pointer!r}')
    tokens = [t.replace("~1", "/").replace("~0", "~") for t in pointer[1:].split("/")]
    node = document
    for number, token in enumerate(tokens):
        last = number == len(tokens) - 1
        if isinstance(node, dict):
            key = token
            missing = key not in node
        elif isinstance(node, list):
            if token == "-":
                node.append(None)
                key, missing = len(node) - 1, True
            else:
                _need(token.isdigit() and int(token) < len(node),
                      f"path {pointer}: there is no item {token!r}")
                key, missing = int(token), False
        else:
            raise SearchError(f"path {pointer}: {token!r} is inside a plain value")
        if last:
            node[key] = value
            return
        if missing:
            after = tokens[number + 1]
            if after == "-":
                node[key] = []
            elif after.isdigit():
                node[key] = [0] * max(2, int(after) + 1)
            else:
                node[key] = {}
        node = node[key]


def build_scenario(base, knobs, values):
    """The base scenario with these knob values. base is not changed."""
    scenario = copy.deepcopy(base)
    for knob in knobs:
        value = values[knob["name"]]
        if knob["type"] == "rect":
            scenario.setdefault("obstacles", []).append({"type": "rect", **value})
        elif knob["type"] == "fault":
            if not value["enabled"]:
                continue
            drones = value["drone"] if isinstance(value["drone"], list) else [value["drone"]]
            for drone in drones:
                scenario.setdefault("faults", []).append(
                    {"fault": value["fault"], "drone": drone, "at": value["at"],
                     "duration": value["duration"], "strength": value["strength"]})
        else:
            set_pointer(scenario, knob["path"], value)
    return scenario


def start_overlap(scenario, knobs, values):
    """Why a searched obstacle is too close to a drone's start, or None."""
    types = scenario.get("drone_types", {})
    for knob in knobs:
        if knob["type"] != "rect":
            continue
        r = values[knob["name"]]
        for drone in scenario.get("drones", []):
            radius = types.get(drone.get("type"), {}).get("radius", 0.3)
            dx = max(r["x"] - drone["x"], 0.0, drone["x"] - r["x"] - r["w"])
            dy = max(r["y"] - drone["y"], 0.0, drone["y"] - r["y"] - r["h"])
            if math.hypot(dx, dy) < radius + START_CLEARANCE:
                return f"{knob['name']} covers the start of drone {drone['id']}"
    return None


# --- screen seeds -------------------------------------------------------------

def generation_seeds(search_seed, generation, count):
    """The screen seeds of one resampled generation (GA) or batch (random): the
    same for both, all different, all >= RESAMPLE_START."""
    rng = random.Random(f"screen {search_seed} {generation}")
    return rng.sample(range(RESAMPLE_START, 2 ** 31), count)


def pooled_failures(runs):
    """The resample failure rule on every run a candidate has had: the failed
    runs if they are enough to count it as a failure, else []."""
    failing = [r for r in runs if r["verdict"] != "pass"]
    enough = len(failing) >= FAIL_LEAST and len(failing) >= FAIL_SHARE * len(runs)
    return failing if enough else []


# --- one run ------------------------------------------------------------------

def badness_terms(verdict, metrics, drone_count, safety_gap):
    """The four parts of one run's badness, each from 0 to 1: it failed, the share
    of the task left undone, the share of drones lost, and how far the smallest
    separation fell short of the safety gap. A part that is not measured is 0."""
    completion = metrics.get("task_completion")
    separation = metrics.get("min_separation")
    return {
        "fail": float(verdict != "pass"),
        "incomplete": 0.0 if completion is None else 1.0 - completion,
        "lost": metrics.get("drones_lost", 0) / drone_count if drone_count else 0.0,
        "gap": 0.0 if separation is None
        else min(max((safety_gap - separation) / safety_gap, 0.0), 1.0),
    }


def _total(terms):
    # Added one by one: sum() rounds floats differently.
    return terms["fail"] + terms["incomplete"] + terms["lost"] + terms["gap"]


def badness(verdict, metrics, drone_count, safety_gap):
    """How badly one run went (higher is worse), from 0 to 4."""
    return _total(badness_terms(verdict, metrics, drone_count, safety_gap))


class _Probe:
    """A hook that notes where drones were when something happened to them."""

    def __init__(self, scenario):
        self.last = {d["id"]: (d["x"], d["y"]) for d in scenario.get("drones", [])}
        self.hit = {}          # drone id -> where its first collision or loss was

    def after_step(self, t, truth, events):
        for s in truth:
            self.last[s.drone_id] = (s.x, s.y)
        for e in events:
            if e.type in (EV_COLLISION, EV_DRONE_LOST):
                self.hit.setdefault(e.drone_id, self.last.get(e.drone_id))


def descriptor(scenario, failures, where, sim_time):
    """What a failing run looked like: place and time of its first failure
    (as shares of the world and the time limit) and its primary cause.

    where: {drone id: (x, y)}.
    """
    world = scenario["world"]
    first = failures[0] if failures else None
    place = where.get(first["drone"]) if first else None
    x, y = place if place else (world["width"] / 2, world["height"] / 2)
    t = first["t"] if first else sim_time

    def share(value, whole):
        return min(max(value / whole, 0.0), 1.0)

    return {"x": share(x, world["width"]), "y": share(y, world["height"]),
            "t": share(t, scenario["time_limit"]),
            "primary": first["primary"] if first else NO_EVENT}


def _run_seed(job, seed, engine, **options):
    random.seed(seed)      # for a controller that uses the global generator
    probe = _Probe(job["content"])
    result = run(job["content"], _make_controller(job), seed, engine=engine,
                 hooks=[probe], **options)
    seen = None
    if result.verdict != "pass":
        seen = descriptor(job["content"], result.failures,
                          {**probe.last, **probe.hit}, result.metrics["sim_time"])
    return result, seen


def evaluate(job, engine=None):
    """One candidate on every screen seed:
    {invalid (the reason, or None), runs: [{seed, verdict, primary, badness,
    terms, descriptor}]}."""
    if engine is None:
        engine = _engine()
    try:
        engine.create(job["content"], seed=job["seeds"][0]).close()
    except EngineError as e:
        return {"invalid": f"the engine refuses the scenario: {e}", "runs": []}
    runs = []
    if job.get("objective"):
        from .falsify import search_run       # here: falsify imports this module
        return {"invalid": None,
                "runs": [search_run(job, seed, engine) for seed in job["seeds"]]}
    for seed in job["seeds"]:
        result, seen = _run_seed(job, seed, engine, record=False)
        terms = badness_terms(result.verdict, result.metrics,
                              len(job["content"].get("drones", [])), job["safety_gap"])
        runs.append({
            "seed": seed, "verdict": result.verdict,
            "primary": seen["primary"] if seen else None,
            "badness": _total(terms), "terms": terms, "descriptor": seen,
        })
    return {"invalid": None, "runs": runs}


def confirm_run(job, engine=None):
    """One confirm seed of a case. With job["record"] = (runs folder, name) the
    run is written to disk."""
    if engine is None:
        engine = _engine()
    record = job.get("record")
    if job.get("objective"):
        from .falsify import search_run
        done = search_run(job, job["seed"], engine, record)
        return {k: done[k] for k in ("seed", "verdict", "primary", "run", "robustness")}
    options = ({"runs_dir": record[0], "name": record[1]} if record
               else {"record": False})
    result, seen = _run_seed(job, job["seed"], engine, **options)
    return {"seed": job["seed"], "verdict": result.verdict,
            "primary": seen["primary"] if seen else None,
            "run": result.path.name if result.path else None}


class _Pool:
    """Runs jobs in order: in worker processes, or here if an engine is given."""

    def __init__(self, workers, engine=None):
        self.engine = engine
        self.pool = None if engine else ProcessPoolExecutor(max_workers=workers)

    def map(self, function, jobs):
        if self.pool is None:
            return [function(job, self.engine) for job in jobs]
        return list(self.pool.map(function, jobs))

    def close(self):
        if self.pool:
            self.pool.shutdown(cancel_futures=True)


# --- novelty and distinct failures --------------------------------------------

def gene_distance(a, b):
    return math.sqrt(sum((x - y) ** 2 for x, y in zip(a, b)) / len(a))


def descriptor_distance(a, b):
    # Two different one-hot causes are sqrt(2) apart.
    squared = sum((a[k] - b[k]) ** 2 for k in "xyt") + 2 * (a["primary"] != b["primary"])
    return math.sqrt(squared / 5)


def novelty(candidate, archive):
    """Distance to the nearest archived failure; 1 if there is none yet."""
    return min(((gene_distance(candidate["genes"], other["genes"])
                 + descriptor_distance(candidate["descriptor"], other["descriptor"])) / 2
                for other in archive), default=1.0)


def join_cluster(clusters, failure):
    """Greedy clustering: add a failure to the first cluster whose first member
    is close in genes and has the same primary cause, else start one.
    Returns the cluster's number."""
    for number, members in enumerate(clusters):
        first = members[0]
        if (first["descriptor"]["primary"] == failure["descriptor"]["primary"]
                and gene_distance(first["genes"], failure["genes"]) < SAME):
            members.append(failure)
            return number
    clusters.append([failure])
    return len(clusters) - 1


def top_failures(failures, count):
    """The worst `count` distinct failures (by badness, ties by novelty), each
    as the list of its cluster's members, the worst first."""
    clusters = []
    for failure in sorted(failures, key=lambda f: (-f["badness"], -f["novelty"],
                                                   f["index"], f["method"])):
        join_cluster(clusters, failure)
    return clusters[:count]


# --- the genetic search -------------------------------------------------------

def _dominates(a, b):
    return all(x >= y for x, y in zip(a, b)) and any(x > y for x, y in zip(a, b))


def non_dominated_sort(points):
    """Fronts of indices into points (all goals are maximised), best first."""
    left = list(range(len(points)))
    fronts = []
    while left:
        front = [i for i in left
                 if not any(_dominates(points[j], points[i]) for j in left)]
        fronts.append(front)
        left = [i for i in left if i not in front]
    return fronts


def crowding(points, front):
    """{index: crowding distance} within one front."""
    distance = dict.fromkeys(front, 0.0)
    for goal in range(len(points[front[0]])):
        order = sorted(front, key=lambda i: (points[i][goal], i))
        span = points[order[-1]][goal] - points[order[0]][goal]
        distance[order[0]] = distance[order[-1]] = math.inf
        if span > 0:
            for before, i, after in zip(order, order[1:], order[2:]):
                distance[i] += (points[after][goal] - points[before][goal]) / span
    return distance


def _goals(population):
    return [(c["badness"], c["novelty"]) for c in population]


def ranked(population):
    """[(front number, -crowding)] per member: smaller is better."""
    points = _goals(population)
    keys = [None] * len(population)
    for number, front in enumerate(non_dominated_sort(points)):
        distance = crowding(points, front)
        for i in front:
            keys[i] = number, -distance[i]
    return keys


def survivors(population, size):
    """The best `size` members: whole fronts, then the least crowded."""
    keys = ranked(population)
    order = sorted(range(len(population)), key=lambda i: (keys[i], i))
    return [population[i] for i in order[:size]]


def random_genes(rng, count):
    return [rng.random() for _ in range(count)]


def latin_hypercube(rng, count, genes):
    """`count` candidates in which every gene takes one value from each of
    `count` equal slices of [0, 1]."""
    columns = []
    for _ in range(genes):
        slices = list(range(count))
        rng.shuffle(slices)
        columns.append([(s + rng.random()) / count for s in slices])
    return [list(one) for one in zip(*columns)]


def offspring(population, rng, count):
    """`count` children: binary tournaments, uniform crossover, Gaussian mutation."""
    keys = ranked(population)

    def parent():
        a, b = rng.randrange(len(population)), rng.randrange(len(population))
        return population[a if keys[a] <= keys[b] else b]["genes"]

    children = []
    while len(children) < count:
        first, second = list(parent()), list(parent())
        if rng.random() < CROSSOVER:
            for i in range(len(first)):
                if rng.random() < 0.5:
                    first[i], second[i] = second[i], first[i]
        for child in (first, second):
            for i in range(len(child)):
                if rng.random() < 1 / len(child):
                    child[i] = min(max(child[i] + rng.gauss(0.0, SIGMA), 0.0), 1.0)
        children += [first, second]
    return children[:count]


# --- one method's search ------------------------------------------------------

class _Method:
    """One method's evaluations, archive, clusters and curves."""

    def __init__(self, name, definition, pool, log):
        self.name = name
        self.definition = definition
        self.resample = definition["screen"] == "resample"
        self.section7 = uses_section_7(definition)
        self.pool = pool
        self.log = log                       # evaluations.jsonl, open
        self.evaluations = []                # the candidate of each run or re-run
        self.reruns = 0
        self.archive = []                    # the failing candidates
        self.clusters = []
        self.distinct = []                   # after each evaluation
        self.best = []                       # best badness after each evaluation

    def _job(self, values, generation):
        d = self.definition
        seeds = (generation_seeds(d["search_seed"], generation, len(d["screen_seeds"]))
                 if self.resample else None)
        return _job(d, values, seeds)

    def evaluate(self, generation, genes):
        """Evaluate a batch of new candidates; returns them in order."""
        d = self.definition
        batch, jobs = [], []
        for one in genes:
            values = knob_values(d["knobs"], one)
            candidate = {"method": self.name, "generation": generation,
                         "index": len(self.evaluations) + len(batch), "genes": one,
                         "knobs": values,
                         "invalid": start_overlap(d["base"], d["knobs"], values)}
            if candidate["invalid"] is None:
                jobs.append((candidate, self._job(values, generation)))
            batch.append(candidate)
        for (candidate, _), done in zip(jobs, self.pool.map(evaluate,
                                                            [j for _, j in jobs])):
            candidate["invalid"] = done["invalid"]
            candidate["runs"] = done["runs"]
        for candidate in batch:
            runs = candidate.setdefault("runs", [])
            self._judge(candidate)
            self._record(candidate, runs)
        self.log.flush()
        return batch

    def rerun(self, generation, parents):
        """Run candidates again, on this generation's seeds, and judge each on
        every run it has had. Each re-run is an evaluation."""
        jobs = [self._job(c["knobs"], generation) for c in parents]
        for candidate, done in zip(parents, self.pool.map(evaluate, jobs)):
            candidate["runs"] = candidate["runs"] + done["runs"]
            self.reruns += 1
            self._judge(candidate)
            self._record(candidate, done["runs"], rerun=generation)
        self.log.flush()

    def _judge(self, candidate):
        """Set a candidate's results from all its runs, and keep the archive and
        the clusters in step."""
        runs = candidate["runs"]
        failing = (pooled_failures(runs) if self.resample
                   else [r for r in runs if r["verdict"] != "pass"])
        archived = candidate.get("failed", False)
        candidate["badness"] = (sum(r["badness"] for r in runs) / len(runs)
                                if runs else 0.0)
        candidate["failed"] = bool(failing)
        candidate["descriptor"] = failing[0]["descriptor"] if failing else None
        candidate["primary"] = failing[0]["primary"] if failing else None
        if runs and "robustness" in runs[0]:
            candidate["robustness"] = min(r["robustness"] for r in runs)
        if self.section7:
            candidate["terms"] = {
                k: sum(r["terms"][k] for r in runs) / len(runs) if runs else 0.0
                for k in TERMS}
        if not failing:
            candidate["novelty"] = 0.0
            if archived:
                # The clusters are greedy: without this one they may differ.
                self.archive = [c for c in self.archive if c is not candidate]
                self.clusters = []
                for other in self.archive:
                    other["cluster"] = join_cluster(self.clusters, other)
        elif not archived:
            candidate["novelty"] = novelty(candidate, self.archive)
            self.archive.append(candidate)
            candidate["cluster"] = join_cluster(self.clusters, candidate)

    def _record(self, candidate, runs, rerun=None):
        """Count one evaluation and log it. runs: the ones it made. rerun: the
        generation, if the candidate had been evaluated before."""
        self.evaluations.append(candidate)
        self.distinct.append(len(self.clusters))
        if self.resample:        # pooled badness can fall, and so can the best
            self.best.append(max(c["badness"] for c in self.evaluations))
        else:
            self.best.append(max(candidate["badness"],
                                 self.best[-1] if self.best else 0.0))
        keys = ("method", "generation", "index", "genes", "knobs", "invalid", "failed",
                "badness", "novelty", "primary")
        if self.section7:
            keys = (*keys, "terms")
        line = {k: candidate[k] for k in keys}
        kept = ("seed", "verdict", "primary")
        if self.definition.get("objective"):
            kept = (*kept, "robustness")
            line["robustness"] = candidate.get("robustness")
        line["seeds"] = [{k: r[k] for k in kept} for r in runs]
        if rerun is not None:
            line.update(generation=rerun, index=len(self.evaluations) - 1, rerun=True,
                        of=candidate["index"])
        self.log.write(_line(line))

    def search(self, progress=None):
        d = self.definition
        budget, size = d["budget"], d["population"]
        count = gene_count(d["knobs"])
        rng = random.Random(d["search_seed"] + (self.name == "random"))
        population, generation = [], 0       # only the GA keeps a population
        while len(self.evaluations) < budget:
            if self.resample and population:
                parents = [c for c in population if c["invalid"] is None]
                self.rerun(generation, parents[:budget - len(self.evaluations)])
            n = min(size, budget - len(self.evaluations))
            if self.section7 and not generation:      # the same for both methods
                genes = latin_hypercube(
                    random.Random(f"first {d['search_seed']}"), n, count)
            elif self.name == "random" or not population:
                genes = [random_genes(rng, count) for _ in range(n)]
            else:
                genes = offspring(population, rng, n)
            batch = self.evaluate(generation, genes)
            if self.name == "ga":
                population = survivors(population + batch, size)
            generation += 1
            if progress:
                progress(self.name, len(self.evaluations), budget, len(self.clusters))

    def curves(self):
        return {"evaluations": list(range(1, len(self.evaluations) + 1)),
                "distinct": self.distinct, "best_badness": self.best}

    def totals(self):
        totals = {"evaluations": len(self.evaluations),
                  "invalid": sum(c["invalid"] is not None for c in self.evaluations),
                  "failing": len(self.archive), "distinct": len(self.clusters),
                  # One unit wide per evaluation.
                  "area": sum(self.distinct),
                  "best_badness": self.best[-1] if self.best else 0.0}
        if self.resample:
            totals["reruns"] = self.reruns
        if self.definition.get("objective"):
            values = [c["robustness"] for c in self.evaluations if "robustness" in c]
            totals["min_robustness"] = min(values) if values else None
            totals["first_violation"] = next(     # evaluations until the first
                (k for k, c in enumerate(self.evaluations, 1) if c.get("failed")), None)
        return totals


def _scenario_name(text):
    """A name the engine accepts (a-z, 0-9, '-'), made from any search name."""
    return re.sub(r"-+", "-", re.sub(r"[^a-z0-9-]", "-", text.lower())).strip("-") or "found"


def _job(definition, values, seeds=None):
    controller = definition["controller"]
    extra = ({"objective": definition["objective"]} if definition.get("objective")
             else {})
    return {**extra,
            "content": build_scenario(definition["base"], definition["knobs"], values),
            "file": str(_path(controller["file"])), "class": controller["class"],
            "args": controller["args"],
            "seeds": definition["screen_seeds"] if seeds is None else seeds,
            "safety_gap": definition["safety_gap"]}


# --- the definition -----------------------------------------------------------

def _path(name):
    path = Path(name)
    return path if path.is_absolute() else ROOT / path


def _find(name, folder):
    """A file named in a search: from the repository root, then beside the search."""
    _need(isinstance(name, str) and name, f"expected a file name, got {name!r}")
    path = Path(name)
    for candidate in ([path] if path.is_absolute() else [ROOT / path, folder / path]):
        if candidate.is_file():
            return candidate.resolve()
    raise SearchError(f"file not found: {name}")


def _shown(path):
    return (path.relative_to(ROOT).as_posix() if path.is_relative_to(ROOT)
            else path.as_posix())


def _plain_json(path):
    return json.loads(Path(path).read_text(encoding="utf-8-sig"))


def _read_json(path, load=load_scenario):
    try:
        return load(path)
    except (OSError, ValueError) as e:
        raise SearchError(f"{path}: {e}") from None


def _number(value):
    return type(value) in (int, float) and math.isfinite(value)


def _span(value):
    return (isinstance(value, list) and len(value) == 2
            and all(_number(v) for v in value) and value[0] <= value[1])


def check_knob(knob):
    _need(isinstance(knob, dict) and isinstance(knob.get("name"), str) and knob["name"],
          f"every knob needs a name: {knob!r}")
    name, kind = knob["name"], knob.get("type")
    _need(kind in _KNOB_KEYS, f"knob {name}: type must be one of {', '.join(_KNOB_KEYS)}")
    wanted = set(_KNOB_KEYS[kind])
    given = set(knob) - {"name", "type"}
    _need(given == wanted,
          f"knob {name} ({kind}) needs exactly: {', '.join(sorted(wanted))}")
    if kind in ("float", "int"):
        low, high = knob["min"], knob["max"]
        whole = kind != "int" or (type(low) is int and type(high) is int)
        _need(_number(low) and _number(high) and low <= high and whole,
              f"knob {name}: min and max must be {kind} numbers with min <= max")
    elif kind == "choice":
        _need(isinstance(knob["choices"], list) and knob["choices"],
              f"knob {name}: choices must be a non-empty list")
    elif kind == "rect":
        _need(all(_span(knob[k]) for k in "xywh"),
              f"knob {name}: x, y, w and h must each be [low, high]")
    elif kind == "fault":
        _need(isinstance(knob["faults"], list) and knob["faults"]
              and all(isinstance(f, str) for f in knob["faults"]),
              f"knob {name}: faults must be a list of fault names")
        _need(all(_span(knob[k]) for k in ("at", "duration", "strength")),
              f"knob {name}: at, duration and strength must each be [low, high]")
        drone = knob["drone"]
        _need(drone in ("any", "all") or (isinstance(drone, list) and drone
                                          and all(type(i) is int for i in drone)),
              f'knob {name}: drone must be "any", "all" or a list of drone ids')


def uses_section_7(definition):
    """Whether a search asks for anything of docs/m7-spec.md section 7."""
    return any(definition.get(key, SECTION_7[key]) != SECTION_7[key]
               for key in ("confirm", "confirm_mode"))


def load_definition(source, budget=None):
    """Read and check a search file (path or dict). Returns it with defaults
    filled in, plus "base": the scenario's content."""
    if isinstance(source, dict):
        given, folder = copy.deepcopy(source), ROOT
    else:
        folder = Path(source).resolve().parent
        given = _read_json(source, _plain_json)    # a search is not a scenario
    _need(isinstance(given, dict), "a search is a JSON object")
    unknown = sorted(set(given) - set(_KEYS))
    _need(not unknown, f"unknown keys in the search: {', '.join(unknown)}")
    _need(given.get("format") == FORMAT_VERSION, f'"format" must be {FORMAT_VERSION}')
    d = {**copy.deepcopy(DEFAULTS), **given}
    if budget is not None:
        d["budget"] = budget
    _need(isinstance(d.get("name"), str) and _NAME.fullmatch(d["name"]),
          f"search name {d.get('name')!r}: use letters, digits, spaces and . _ -")
    _need(isinstance(d.get("note", ""), str), "note must be text")
    for key, least in (("budget", 1), ("population", 2), ("confirm_seeds", 1),
                       ("confirm_top", 0), ("search_seed", 0)):
        _need(type(d[key]) is int and d[key] >= least,
              f"{key} must be a whole number >= {least}")
    seeds = d["screen_seeds"]
    _need(isinstance(seeds, list) and seeds
          and all(type(s) is int and 0 <= s < 2 ** 64 for s in seeds),
          "screen_seeds must be a non-empty list of whole numbers >= 0")
    _need(d["screen"] in SCREENS, f"screen must be one of {', '.join(SCREENS)}")
    _need(d["screen"] == "fixed" or len(seeds) >= FAIL_LEAST,
          f"resample needs at least {FAIL_LEAST} screen_seeds (only their number is used)")
    _need(_number(d["safety_gap"]) and d["safety_gap"] > 0, "safety_gap must be > 0")
    full = {**SECTION_7, **d}
    for key, allowed in (("confirm", CONFIRMS), ("confirm_mode", CONFIRM_MODES)):
        _need(full[key] in allowed, f"{key} must be one of {', '.join(allowed)}")
    _need(_number(full["rare_rate"]) and 0 < full["rare_rate"] < 1,
          "rare_rate must be between 0 and 1")
    _need(full["confirm"] != "equal" or d["confirm_top"] >= 2,
          'confirm "equal" needs confirm_top >= 2 (half of it goes to each method)')
    if uses_section_7(d):
        d = {**SECTION_7, **d}
    if "objective" in d:
        from .falsify import check_objective
        d["objective"] = check_objective(d["objective"], folder)
        # Section 7 ranks by the four terms of v1's badness, which this replaces.
        _need(not uses_section_7(d), 'an "objective" does not go with confirm '
                                     '"equal" or confirm_mode "rare"')
        _need(d["screen"] == "resample"
              or not any(CONFIRM_START <= s < RESAMPLE_START for s in seeds),
              f"with an objective, screen_seeds from {CONFIRM_START} to "
              f"{RESAMPLE_START - 1} are kept for confirming")

    path = _find(d.get("scenario"), folder)
    base = _read_json(path)
    _need(isinstance(base, dict), f"{path}: a scenario is a JSON object")
    d["scenario"] = _shown(path)

    controller = d.get("controller")
    _need(isinstance(controller, dict) and isinstance(controller.get("class"), str),
          '"controller" must be {file, class, args}')
    args = controller.get("args", {})
    _need(isinstance(args, dict), "a controller's args must be an object")
    d["controller"] = {"file": _shown(_find(controller.get("file"), folder)),
                       "class": controller["class"], "args": args}

    knobs = d.get("knobs")
    _need(isinstance(knobs, list) and knobs, '"knobs" must be a non-empty list')
    for knob in knobs:
        check_knob(knob)
    names = [knob["name"] for knob in knobs]
    _need(len(set(names)) == len(names), "two knobs have the same name")
    # A path that cannot be used shows up now, not in the middle of the search.
    build_scenario(base, knobs, knob_values(knobs, [0.5] * gene_count(knobs)))
    d["base"] = base
    return d


# --- output -------------------------------------------------------------------

def _line(value):
    return json.dumps(value, separators=(",", ":"), allow_nan=False) + "\n"


def _write(path, text):
    path.write_text(text, encoding="utf-8", newline="\n")


def _json(value):
    return json.dumps(value, indent=1, allow_nan=False) + "\n"


def equal_sample(methods, per_method, search_seed):
    """For "confirm": "equal": up to per_method distinct failures of each method,
    drawn at random. Each is a cluster, as the list of its members."""
    chosen = []
    for method in methods:
        rng = random.Random(f"confirm {search_seed} {method.name}")
        count = len(method.clusters)
        for number in sorted(rng.sample(range(count), min(per_method, count))):
            chosen.append(method.clusters[number])
    return chosen


def batch_sizes(definition):
    """How many confirm seeds are run before each look at a case."""
    step = definition["confirm_seeds"]
    if definition.get("confirm_mode") != "rare":
        return [step]
    most = max(RARE_MOST, step)
    return [min(step, most - done) for done in range(0, most, step)]


def judge_case(definition, failures, n):
    """What `failures` of n confirm seeds say: "confirmed", "not_confirmed"
    ("fixed"), "below_rate" ("rare") or None, which is not decided yet ("rare")."""
    low, high = wilson(failures, n)
    if definition.get("confirm_mode") != "rare":
        return "confirmed" if low >= CONFIRMED else "not_confirmed"
    if high < definition["rare_rate"]:
        return "below_rate"
    return "confirmed" if failures >= RARE_LEAST and low > 0 else None


def confirm_chance(definition, rate):
    """The chance that the confirmation rule confirms a case which fails with this
    rate on every seed, independently."""
    undecided = {0: 1.0}           # failures so far -> chance
    n, confirmed = 0, 0.0
    for size in batch_sizes(definition):
        n += size
        after = defaultdict(float)
        for failures, chance in undecided.items():
            for more in range(size + 1):
                after[failures + more] += (chance * math.comb(size, more)
                                           * rate ** more * (1 - rate) ** (size - more))
        undecided = {}
        for failures, chance in after.items():
            decision = judge_case(definition, failures, n)
            if decision == "confirmed":
                confirmed += chance
            elif decision is None:
                undecided[failures] = chance
    return min(confirmed, 1.0)


def confirm(definition, clusters, pool, folder):
    """Re-run these cases with fresh seeds. Returns the lines of confirm.jsonl;
    writes found/*.json and the recorded failures in runs/."""
    rare = definition.get("confirm_mode") == "rare"
    lines = []
    for number, members in enumerate(clusters, 1):
        case = members[0]
        job = _job(definition, case["knobs"])
        results, failed, decision = [], [], None
        objective = definition.get("objective")
        for size in batch_sizes(definition):
            first = CONFIRM_START + len(results)
            results += pool.map(confirm_run, [{**job, "seed": seed}
                                              for seed in range(first, first + size)])
            failed = [r for r in results if r["verdict"] != "pass"]
            decision = judge_case(definition, len(failed), len(results))
            if decision:
                break
        low, high = wilson(len(failed), len(results))
        line = {
            "case": number, "method": case["method"], "index": case["index"],
            "genes": case["genes"], "knobs": case["knobs"], "badness": case["badness"],
            "novelty": case["novelty"], "primary": case["primary"],
            "members": {m: sum(c["method"] == m for c in members) for m in METHODS},
            "seeds": [{k: r[k] for k in ("seed", "verdict", "primary",
                                         *(("robustness",) if objective else ()))}
                      for r in results],
            "failures": len(failed), "n": len(results),
            "failure_rate": len(failed) / len(results), "ci_low": low, "ci_high": high,
            "confirmed": decision == "confirmed",
            "causes": dict(Counter(r["primary"] for r in failed).most_common()),
            "run": None, "found": None,
        }
        if objective:
            line["min_robustness"] = min(r["robustness"] for r in results)
        if uses_section_7(definition):
            line["terms"] = case["terms"]
        if rare:
            line.update(seeds_used=len(results), decision=decision or "undecided")
        if failed:
            name = f"{definition['name']}-{number}__s{failed[0]['seed']}"
            again = pool.map(confirm_run, [{**job, "seed": failed[0]["seed"],
                                            "record": (str(folder / "runs"), name)}])
            line["run"] = f"runs/{again[0]['run']}"
        if line["confirmed"]:
            line["found"] = f"found/{definition['name']}-{number}.json"
            found = {**job["content"], "name": _scenario_name(f"{definition['name']}-{number}"),
                     "model": json.loads((folder / line["run"] / "meta.json").read_text(encoding="utf-8")).get("model", 1),  # found on
                     "tags": job["content"].get("tags", {}),
                     "found_by": {"search": definition["name"], "method": case["method"],
                                  "genes": case["genes"], "knobs": case["knobs"],
                                  "failure_rate": line["failure_rate"],
                                  "ci": [low, high]}}
            if objective:
                found["found_by"]["objective"] = {k: objective[k]
                                                  for k in ("specs", "spec")}
            (folder / "found").mkdir(exist_ok=True)
            _write(folder / line["found"], _json(found))
        lines.append(line)
    return lines


def _value_text(value):
    if isinstance(value, float):
        return f"{value:.3g}"
    if isinstance(value, dict):
        if value.get("enabled") is False:
            return "off"
        if "enabled" in value:
            return (f"{value['fault']} at {value['at']:.3g} s for "
                    f"{value['duration']:.3g} s, strength {value['strength']:.2g}, "
                    f"drone {value['drone']}")
        return ", ".join(f"{k} {_value_text(v)}" for k, v in value.items())
    return str(value)


def _ranks(values):
    """The rank of each value, from 1; equal values share their mean rank."""
    order = sorted(range(len(values)), key=lambda i: values[i])
    ranks, start = [0.0] * len(values), 0
    while start < len(order):
        end = start
        while end + 1 < len(order) and values[order[end + 1]] == values[order[start]]:
            end += 1
        for i in order[start:end + 1]:
            ranks[i] = (start + end) / 2 + 1
        start = end + 1
    return ranks


def rank_correlation(a, b):
    """Spearman's correlation of two equally long lists, or None where it is not
    defined (fewer than 3 values, or one list with all values equal)."""
    if len(a) < 3:
        return None
    x, y = _ranks(a), _ranks(b)
    middle = (len(a) + 1) / 2
    xx = sum((v - middle) ** 2 for v in x)
    yy = sum((v - middle) ** 2 for v in y)
    if not xx or not yy:
        return None
    return sum((p - middle) * (q - middle) for p, q in zip(x, y)) / math.sqrt(xx * yy)


def weight_check(failures):
    """How the ranking of these failures by badness holds under other weights:
    [{weights, correlation, n}]."""
    def scores(weights):
        # Rounded, so that equal sums do not differ in their last digit.
        return [round(sum(w * f["terms"][k] for w, k in zip(weights, TERMS)), 9)
                for f in failures]

    base = scores((1, 1, 1, 1))
    return [{"weights": list(w), "correlation": rank_correlation(base, scores(w)),
             "n": len(failures)} for w in WEIGHTINGS]


def knob_range(knob):
    """What a knob was searched over, in words."""
    def span(pair):
        return f"{pair[0]:g} to {pair[1]:g}"

    name, kind = knob["name"], knob["type"]
    if kind in ("float", "int"):
        return f"{name} {span((knob['min'], knob['max']))}"
    if kind == "choice":
        return f"{name} one of {json.dumps(knob['choices'])}"
    if kind == "bool":
        return f"{name} off or on"
    if kind == "rect":
        return f"{name} (" + ", ".join(f"{k} {span(knob[k])}" for k in "xywh") + ")"
    drone = knob["drone"]
    return (f"{name} (off, or {'/'.join(knob['faults'])}; at {span(knob['at'])} s, "
            f"duration {span(knob['duration'])} s, strength {span(knob['strength'])}, "
            f"drone {drone if isinstance(drone, str) else json.dumps(drone)})")


def confirmation_rule(resolved):
    seeds = resolved["confirm_seeds"]
    if resolved["confirm_mode"] == "rare":
        return (f"{seeds} fresh seeds, then {seeds} more at a time up to "
                f"{sum(batch_sizes(resolved))}: confirmed with {RARE_LEAST} or more "
                "failures, dropped once the 95% interval of the failure rate ends "
                f"below {100 * resolved['rare_rate']:.3g}%")
    return (f"{seeds} fresh seeds per case, confirmed if the 95% interval of the "
            f"failure rate starts at {CONFIRMED} or more")


def _selection(resolved):
    if resolved["confirm"] == "equal":
        return (f"up to {resolved['confirm_top'] // 2} distinct failures drawn at "
                "random from each method")
    return f"the {resolved['confirm_top']} worst distinct failures of both methods"


def verdict_lines(resolved, totals, cases):
    """The verdict first, then what limits it. It never says more than what was
    searched."""
    within = "; ".join(knob_range(k) for k in resolved["knobs"])
    scope = (f"within: {within}, budget {resolved['budget']} per method, confirmation "
             f"{confirmation_rule(resolved)}.")
    confirmed = sum(c["confirmed"] for c in cases)
    if confirmed:
        return [f"Repeatable failures found: {confirmed} of {len(cases)} cases "
                f"confirmed, {scope}"]
    if resolved["confirm_mode"] == "rare":
        rate = resolved["rare_rate"]
    else:       # the lowest failure share the rule accepts
        seeds = resolved["confirm_seeds"]
        rate = next((k / seeds for k in range(seeds + 1)
                     if judge_case(resolved, k, seeds) == "confirmed"), 1.0)
    chance = math.floor(100 * confirm_chance(resolved, rate) + 1e-9)
    lines = [f"No repeatable failure found {scope} A failure with rate ≥ "
             f"{100 * rate:.3g}% would be found with chance ≥ {chance}%."]
    distinct = sum(totals[m]["distinct"] for m in METHODS)
    lines.append(
        "That chance is for the confirmation step alone: the search must first reach "
        "the failure, its screen runs must show it, and it must be among the cases "
        f"confirmed ({len(cases)} here: {_selection(resolved)}; {distinct} distinct "
        "failures on the screen runs). Nothing is said about values outside these "
        "ranges.")
    undecided = sum(c.get("decision") == "undecided" for c in cases)
    if undecided:
        lines.append(f"{undecided} case(s) are undecided: they failed on some seeds, "
                     "too few to confirm them and too many to rule the rate out.")
    return lines


def _share(value):
    return "-" if value is None else f"{value:.0%}"


def _method_rates(totals):
    out = ["## Confirmed failure rate per method", "",
           "The share of each method's randomly drawn distinct failures that was "
           "confirmed.", "",
           "| Method | Distinct failures | Drawn | Confirmed | Confirmed rate | "
           "95% interval |", "|---|---|---|---|---|---|"]
    for m in METHODS:
        t = totals[m]
        interval = (f"{_share(t['rate_ci_low'])} to {_share(t['rate_ci_high'])}"
                    if t["cases"] else "-")
        out.append(f"| {m} | {t['distinct']} | {t['cases']} | {t['confirmed']} | "
                   f"{_share(t['confirmed_rate'])} | {interval} |")
    ga, rand = (totals[m] for m in METHODS)
    if not ga["cases"] or not rand["cases"]:
        note = "The methods cannot be compared: one of them has no case."
    elif (ga["rate_ci_low"] <= rand["rate_ci_high"]
          and rand["rate_ci_low"] <= ga["rate_ci_high"]):
        note = "The intervals overlap: no clear difference between GA and random."
    else:
        better = "GA" if ga["confirmed_rate"] > rand["confirmed_rate"] else "random"
        note = f"The intervals do not overlap: {better} has the higher confirmed rate."
    return [*out, "", note, ""]


def _worst_table(worst, cases, weights):
    out = ["## Worst by badness (secondary)", "",
           "The worst distinct failures on the screen runs, each shown as its worst "
           "candidate. Screen badness does not compare the methods: candidates have "
           "run on different numbers of seeds.", ""]
    if not worst:
        return [*out, "None.", ""]
    out += ["| # | Method | Evaluation | Badness | " + " | ".join(TERMS)
            + " | Seeds | First flagged factor | Confirmation case |",
            "|" + "---|" * (len(TERMS) + 7)]
    numbers = {(c["method"], c["index"]): c for c in cases}
    for number, f in enumerate(worst, 1):
        case = numbers.get((f["method"], f["index"]))
        shown = (f"{case['case']} ({'' if case['confirmed'] else 'not '}confirmed)"
                 if case else "-")
        terms = " | ".join(f"{f['terms'][k]:.3g}" for k in TERMS)
        out.append(f"| {number} | {f['method']} | {f['index']} | {f['badness']:.3g} | "
                   f"{terms} | {len(f['runs'])} | {f['primary']} | {shown} |")
    out += ["", f"Weight check on these {len(worst)}: rank correlation with the "
            f"ranking under weights (1, 1, 1, 1) of ({', '.join(TERMS)}).", ""]
    for w in weights:
        value = ("not defined (fewer than 3 failures, or all tied)"
                 if w["correlation"] is None else f"{w['correlation']:.2f}")
        out.append(f"- Weights ({', '.join(map(str, w['weights']))}): {value}")
    known = [w["correlation"] for w in weights if w["correlation"] is not None]
    if any(value < WEIGHT_AGREE for value in known):
        out += ["", "**The ranking depends on the weights.**"]
    elif known and len(known) == len(weights):
        out += ["", f"All are {WEIGHT_AGREE} or more: the ranking holds under these "
                "weights."]
    else:
        out += ["", "The weight check could not be made in full."]
    return [*out, ""]


def report_text(resolved, totals, cases, worst=(), weights=()):
    """The content of report.md. worst and weights: only used by a search with
    docs/m7-spec.md section 7."""
    section7 = uses_section_7(resolved)
    controller = resolved["controller"]
    resample = resolved.get("screen") == "resample"
    screen = (f"{len(resolved['screen_seeds'])} screen seeds, new each generation (GA "
              "parents are re-run; failures are judged on all their seeds)"
              if resample else f"screen seeds {resolved['screen_seeds']}")
    note = [resolved["note"], ""] if resolved.get("note") else []
    out = [f"# Failure search: {resolved['name']}", "", *note,
           f"- Scenario: `{resolved['scenario']}`",
           f"- Controller: `{controller['class']}` from `{controller['file']}`"
           + (f" with {json.dumps(controller['args'])}" if controller["args"] else ""),
           f"- Budget per method: {resolved['budget']} candidates, population "
           f"{resolved['population']}, {screen}, "
           f"search seed {resolved['search_seed']}",
          (f"- Confirmation: {_selection(resolved)}; {confirmation_rule(resolved)}"
           if section7 else
           f"- Confirmation: the {resolved['confirm_top']} worst distinct failures of "
           f"both methods, {resolved['confirm_seeds']} fresh seeds each; confirmed if "
           f"the 95% interval of the failure rate starts at {CONFIRMED} or more"),
           f"- Run time: {resolved['run_time_s']:.0f} s with {resolved['workers']} "
           "worker(s)"]
    if section7:
        out.append("- First generation: one Latin hypercube sample, the same for both "
                   "methods")
    out.append("")
    if section7:
        out += ["## Verdict", ""]
        for line in verdict_lines(resolved, totals, cases):
            out += [line, ""]
        if resolved["confirm"] == "equal":
            out += _method_rates(totals)
    out += ["## Genetic search against random search", "",
            "| | GA | random |", "|---|---|---|"]
    rows = (("Evaluations", "evaluations"), ("Invalid", "invalid"),
            ("Failing candidates", "failing"), ("Distinct failures", "distinct"),
            ("Area under the distinct-failure curve", "area"),
            ("Best badness", "best_badness"),
            ("Cases sent to confirmation", "cases"), ("Confirmed cases", "confirmed"))
    if section7:       # best badness belongs to the secondary table
        rows = tuple(row for row in rows if row[1] != "best_badness")
    if resample:
        rows = (rows[0], ("Re-runs among them", "reruns"), *rows[1:])
    if resolved.get("objective"):
        rows = (*rows, ("Lowest robustness", "min_robustness"),
                ("Evaluations to the first violation", "first_violation"))
        objective = resolved["objective"]
        out[-2:-2] = [f"Objective: the lowest robustness of spec `{objective['spec']}` "
                      f"(`{objective['specs']}`); a run fails when it is below 0.", ""]
    for title, key in rows:
        out.append(f"| {title} | " + " | ".join(
            _value_text(totals[m][key]) for m in METHODS) + " |")
    out += ["", "A distinct failure is a group of failing candidates with a gene "
            f"distance below {SAME} and the same primary cause. A confirmation case "
            + ("is one method's randomly drawn distinct failure, re-run as its first "
               "candidate." if resolved.get("confirm") == "equal" else
               "counts for the method that found its worst candidate."), ""]
    if section7:
        out += _worst_table(worst, cases, weights)
    for title, wanted in (("Confirmed cases", True), ("Not confirmed", False)):
        chosen = [c for c in cases if c["confirmed"] is wanted]
        out += [f"## {title}", ""]
        if not chosen:
            out += ["None.", ""]
            continue
        names = [knob["name"] for knob in resolved["knobs"]]
        for c in chosen:
            causes = ", ".join(f"{k} {n}" for k, n in c["causes"].items()) or "none"
            out += [f"### Case {c['case']} ({c['method']}, evaluation {c['index']})", "",
                    f"- Failure rate: {c['failure_rate']:.0%} ({c['failures']} of "
                    f"{c['n']}), 95% interval {c['ci_low']:.0%} to {c['ci_high']:.0%}",
                    f"- {'First flagged factor' if section7 else 'Primary cause'}: "
                    f"{c['primary']} on the screen seeds; first "
                    f"failures on the confirm seeds: {causes}",
                    f"- Badness {c['badness']:.3g}, novelty {c['novelty']:.3g}"]
            if section7:
                out.append("- Badness terms: " + ", ".join(
                    f"{k} {c['terms'][k]:.3g}" for k in TERMS))
            if "decision" in c:
                out.append(f"- Decision after {c['seeds_used']} seeds: "
                           f"{c['decision'].replace('_', ' ')}")
            out += [f"- {name}: {_value_text(c['knobs'][name])}" for name in names]
            if c["found"]:
                out.append(f"- Scenario: `{c['found']}`")
            if c["run"]:
                out.append(f"- Recorded failure: `{c['run']}`")
            out.append("")
    return "\n".join(out)


def save_found(folder, target=None):
    """Copy a search's confirmed scenarios to scenarios/found/. A file that is
    there with other content is kept; the new one gets a number."""
    target = Path(target or FOUND)
    saved = []
    for source in sorted((Path(folder) / "found").glob("*.json")):
        target.mkdir(parents=True, exist_ok=True)
        path, number = target / source.name, 1
        while path.exists() and path.read_bytes() != source.read_bytes():
            number += 1
            path = target / f"{source.stem}_{number}.json"
        shutil.copyfile(source, path)
        saved.append(path)
    return saved


# --- running ------------------------------------------------------------------

def _output_folder(out, name):
    if out is None:
        return make_run_folder(DEFAULT_OUT, f"{datetime.now():%Y-%m-%d_%H%M%S}_{name}")
    folder = Path(out)
    _need(not folder.exists() or (folder.is_dir() and not any(folder.iterdir())),
          f"output folder is not empty: {folder}")
    folder.mkdir(parents=True, exist_ok=True)
    return folder


def run_search(source, workers=None, budget=None, out=None, progress=None, engine=None):
    """Run a search and write its output folder.

    source: search file or dict. budget: overrides the file's. out: the folder
    to fill (default runs/searches/<date>_<name>/). progress: called with
    (method, evaluations done, budget, distinct failures). engine: run everything
    in this process with this engine (tests). Returns (folder, summary), summary
    being {"totals": {method: ...}, "cases": [lines of confirm.jsonl]}; with
    docs/m7-spec.md section 7 also "verdict" (text) and "weights" (weight_check).
    """
    start = time.perf_counter()
    definition = load_definition(source, budget)
    if workers is None:
        workers = max(1, (os.cpu_count() or 2) - 1)
    _need(type(workers) is int and workers >= 1, "workers must be at least 1")
    workers = 1 if engine else min(workers, 61)      # 61: the most Windows allows
    host = engine or _engine()                       # fail now if there is no DLL
    # So do a base scenario the engine refuses and a controller that cannot be made.
    host.create(definition["base"]).close()
    values = knob_values(definition["knobs"], [0.5] * gene_count(definition["knobs"]))
    try:
        _make_controller(_job(definition, values))
    except Exception as e:
        raise SearchError(f"the controller cannot be made: "
                          f"{type(e).__name__}: {e}") from e
    folder = _output_folder(out, definition["name"]).resolve()

    resolved = {k: v for k, v in definition.items() if k != "base"}
    resolved.update(
        git_commit=_git_commit(),
        engine={"name": host.name, "version": host.version(),
                "api_version": host.api_version() if engine is None else None,
                "build_info": host.build_info() if engine is None else None},
        python=platform.python_version(), workers=workers,
        start_time=datetime.now().astimezone().isoformat(timespec="seconds"))
    _write(folder / "search.json", _json(resolved))

    pool = _Pool(workers, engine)
    try:
        with open(folder / "evaluations.jsonl", "w", encoding="utf-8",
                  newline="\n") as log:
            methods = [_Method(name, definition, pool, log) for name in METHODS]
            for method in methods:
                method.search(progress)
        failures = [c for method in methods for c in method.archive]
        equal = definition.get("confirm") == "equal"
        chosen = (equal_sample(methods, definition["confirm_top"] // 2,
                               definition["search_seed"]) if equal
                  else top_failures(failures, definition["confirm_top"]))
        cases = confirm(definition, chosen, pool, folder)
    finally:
        pool.close()

    section7 = uses_section_7(definition)
    keys = ("method", "generation", "index", "genes", "knobs", "badness", "novelty",
            "descriptor", "primary", "cluster", *(("terms",) if section7 else ()))
    _write(folder / "archive.json", _json({"format": FORMAT_VERSION, "failures": [
        {k: c[k] for k in keys} for c in failures]}))
    _write(folder / "curves.json", _json(
        {"format": FORMAT_VERSION, "name": definition["name"],
         **{method.name: method.curves() for method in methods}}))
    _write(folder / "confirm.jsonl", "".join(_line(c) for c in cases))
    totals = {}
    for method in methods:
        own = [c for c in cases if c["method"] == method.name]
        confirmed = sum(c["confirmed"] for c in own)
        totals[method.name] = {**method.totals(), "cases": len(own),
                               "confirmed": confirmed}
        if equal:
            low, high = wilson(confirmed, len(own))
            totals[method.name].update(
                confirmed_rate=confirmed / len(own) if own else None,
                rate_ci_low=low, rate_ci_high=high)
    resolved["run_time_s"] = time.perf_counter() - start
    _write(folder / "search.json", _json(resolved))
    summary = {"totals": totals, "cases": cases}
    worst, weights = [], []
    if section7:
        worst = [members[0] for members in top_failures(failures, WEIGHT_TOP)]
        weights = weight_check(worst)
        summary.update(weights=weights,
                       verdict=verdict_lines(resolved, totals, cases)[0])
    _write(folder / "report.md",
           report_text(resolved, totals, cases, worst, weights))
    return folder, summary


def main(argv=None):
    parser = argparse.ArgumentParser(prog="python run_search.py",
                                     description="Search for situations that fail.")
    parser.add_argument("search", help="searches/<name>.json")
    parser.add_argument("--workers", type=int, help="processes (default: CPUs - 1)")
    parser.add_argument("--budget", type=int, help="candidates per method")
    parser.add_argument("--save", action="store_true",
                        help="copy the confirmed scenarios to scenarios/found/")
    parser.add_argument("--out", help="folder to fill (default: runs/searches/...)")
    parser.add_argument("--minimise", action="store_true",
                        help="with an objective: shrink the worst confirmed violation")
    args = parser.parse_args(argv)

    def progress(method, done, budget, distinct):
        print(f"  {method}: {done} of {budget} evaluated, {distinct} distinct failures",
              file=sys.stderr, flush=True)

    start = time.perf_counter()
    try:
        if args.minimise:
            from .falsify import falsify_search
            done = falsify_search(args.search, args.out, workers=args.workers,
                           budget=args.budget, progress=progress,
                           say=lambda text: print(f"  shrink: {text}", file=sys.stderr))
            folder, summary = done["folder"], done["summary"]
            small = done["minimal"]
            if small:
                before, after = small.elements
                print(f"minimal:       {small.path} ({before} -> {after} elements, "
                      f"robustness {small.robustness:.3f})")
            else:
                print("minimal:       no confirmed violation to shrink")
        else:
            folder, summary = run_search(args.search, args.workers, args.budget,
                                         args.out, progress)
        saved = save_found(folder) if args.save else []
    except (SearchError, EngineError, OSError, BrokenProcessPool) as e:
        print(f"error: {e}", file=sys.stderr)
        return 2
    print(f"search folder: {folder}")
    print(f"report:        {folder / 'report.md'}")
    for name, t in summary["totals"].items():
        print(f"{name + ':':<15}{t['distinct']} distinct failures, area {t['area']}, "
              f"{t['confirmed']} of {t['cases']} cases confirmed"
              + (f", rate {_share(t['confirmed_rate'])} (95% interval "
                 f"{_share(t['rate_ci_low'])} to {_share(t['rate_ci_high'])})"
                 if t.get("confirmed_rate") is not None else ""))
    if "verdict" in summary:
        # A piped Windows console may have no "greater or equal" sign.
        print(f"verdict:       {summary['verdict']}".replace("≥", ">="))
    if args.save:
        print(f"saved:         {len(saved)} scenarios to {FOUND}")
    print(f"time:          {time.perf_counter() - start:.1f} s")
    return 0


if __name__ == "__main__":
    # Run the imported module, not this "__main__" copy, so worker processes
    # find the same functions.
    from aeroweave.search import main as _main
    sys.exit(_main())
