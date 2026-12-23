"""Experiments: scenarios x variants x controllers x seeds (docs/design.md 4, 9).

    python -m aeroweave.experiment experiments/x.json [--workers N]
        [--record none|failures|all] [--out DIR]

(python/ must be on the import path: $env:PYTHONPATH = "python")

Every controller gets the same seeds, so it meets the same noise, wind and
faults as the others. Runs go to worker processes; the results are sorted, so
they do not depend on the number of workers.

A benchmark may set "model" (for every scenario that does not set its own) and
"tiers" (groups of its scenarios, summed up apart). With "sensitivity" the
experiment runs once per preset (presets.py), each into a folder of its own, and
the top folder says whether the conclusion is the same under all of them
(docs/design.md B).

Paths in a definition are looked up from the repository root, then from the
definition's own folder. Files a benchmark lists are relative to the benchmark.

Exit code: 0 = done, 1 = a rule failed or a job raised, 2 = could not run.
"""

import argparse
import copy
import functools
import hashlib
import importlib.util
import json
import math
import os
import platform
import random
import re
import shutil
import sys
import time
from collections import Counter
from concurrent.futures import ProcessPoolExecutor, as_completed
from concurrent.futures.process import BrokenProcessPool
from datetime import datetime
from pathlib import Path

from . import report
from .cengine import CEngine
from .controller import FleetController
from .counterfactual import TEST_NAMES
from .engine import EngineError
from .explain import CAUSES, FACTORS
from .metrics import WALL_CLOCK_METRICS
from .models import is_3d, model_of
from .presets import PRESETS, apply_preset
from .recorder import make_run_folder
from .runner import BUDGET_MODES, _git_commit, run
from .scenario import load_scenario
from .stats import (benjamini_hochberg, binomial_tail, bootstrap_interval, holm,
                    mean_summary, paired_summary, rate_summary, seeds_needed, skewness,
                    t_test, wilson)
from .types import FAULT_NAMES

FORMAT_VERSION = 1
ROOT = Path(__file__).resolve().parents[2]
DEFAULT_OUT = ROOT / "runs" / "experiments"
RECORD_MODES = ("none", "failures", "all")
RULE_STATS = ("mean", "min", "max", "rate", "ci_low", "ci_high")
RULE_OPS = {
    ">=": lambda a, b: a >= b, "<=": lambda a, b: a <= b,
    ">": lambda a, b: a > b, "<": lambda a, b: a < b,
    "==": lambda a, b: a == b, "!=": lambda a, b: a != b,
}
TAG_VALUES = {
    "mission": ("path", "distribution", "coverage", "formation"),
    "planning": ("online", "offline"),
    "world": ("static", "dynamic"),
}
CONDITIONS = ("obstacles", "wind", "gusts", "wind_zones", "jamming", "ground_link",
              "range_finder", "battery", "turn_drones", "neighbour_sensor", "radio",
              "gps_drift", "neighbour_miss", "velocity_bias", "heading_drift",
              "slow_position", "range_errors")
_NOT_A_METRIC = ("format",)
_KEYS = ("format", "name", "scenarios", "variants", "controllers", "seeds", "cheat",
         "record", "compute_budget_ms", "budget_mode", "rules", "blackbox_files",
         "counterfactual", "record_every", "purpose", "primary", "run_timeout_s",
         "cf_replicas", "cf_horizons", "sensitivity")
_RULE_KEYS = ("metric", "stat", "op", "value", "bound", "note")
RULE_BOUNDS = ("interval", "point")
PURPOSES = ("exploratory", "confirmatory")
CF_KEYS = ("cf_replicas", "cf_horizons")     # passed to run() only when given
BLACKBOX_FILES = 2      # black-box files per recorded run, unless the definition says
RUN_TIMEOUT_S = 600     # wall-clock limit of one run, unless the definition says
# Metrics pooled over the scenarios of a tier, besides success.
TIER_METRICS = ("task_completion", "collisions", "drones_lost")
# These always get a bootstrap interval; any other metric if its skewness is > 1.
SKEWED = ("time_to_finish", "min_separation", "path_length_total", "path_length_mean")
# Names end up in folder names.
_NAME = re.compile(r"[A-Za-z0-9][A-Za-z0-9 ._-]*")


class ExperimentError(ValueError):
    """The definition, or a file it names, cannot be used."""


# --- the definition -----------------------------------------------------------

def merge_patch(target, patch):
    """JSON merge patch (RFC 7386). Neither argument is changed."""
    if not isinstance(patch, dict):
        return copy.deepcopy(patch)
    result = copy.deepcopy(target) if isinstance(target, dict) else {}
    for key, value in patch.items():
        if value is None:
            result.pop(key, None)
        else:
            result[key] = merge_patch(result.get(key), value)
    return result


def file_hash(path):
    """sha256 of a text file with Unix line endings (git may check out CRLF)."""
    data = Path(path).read_bytes().replace(b"\r\n", b"\n")
    return hashlib.sha256(data).hexdigest()


def _need(ok, message):
    if not ok:
        raise ExperimentError(message)


def _find(name, folder):
    _need(isinstance(name, str) and name, f"expected a file name, got {name!r}")
    path = Path(name)
    for candidate in ([path] if path.is_absolute() else [ROOT / path, folder / path]):
        if candidate.is_file():
            return candidate.resolve()
    raise ExperimentError(f"file not found: {name}")


def _read_json(path):
    try:
        return load_scenario(path)         # any JSON file
    except (OSError, ValueError) as e:
        raise ExperimentError(f"{path}: {e}") from None


def _shown(path):
    """A path as experiment.json shows it: inside the repository, relative."""
    return (path.relative_to(ROOT).as_posix() if path.is_relative_to(ROOT)
            else path.as_posix())


def _unique(names, what):
    seen = set()
    for name in names:
        _need(isinstance(name, str) and _NAME.fullmatch(name),
              f"{what} name {name!r}: use letters, digits, spaces and . _ -")
        _need(name.lower() not in seen, f"two {what}s are called {name!r}")
        seen.add(name.lower())


def _seeds(value):
    if isinstance(value, dict):
        start, count = value.get("start"), value.get("count")
        _need(type(start) is int and type(count) is int,
              'seeds needs whole numbers "start" and "count"')
        value = list(range(start, start + count))
    _need(isinstance(value, list) and value
          and all(type(s) is int and 0 <= s < 2 ** 64 for s in value),
          "seeds must be a non-empty list of whole numbers >= 0, or {start, count}")
    _need(len(set(value)) == len(value), "a seed is listed twice")
    return sorted(value)


def _benchmark(name, folder):
    """(benchmark name, scenario paths, seeds, model or None, {tier: file names}
    or None). Refuses changed files."""
    path = _find(name, folder)
    bench = _read_json(path)
    try:
        files = [entry["file"] for entry in bench["scenarios"]]
        hashes = bench["hashes"]
        paths = []
        for file in files:
            scenario = path.parent / file
            _need(scenario.is_file(), f"{path.name}: file not found: {file}")
            _need(file_hash(scenario) == hashes[file],
                  f"{path.name}: {file} no longer matches its hash. A benchmark is "
                  "frozen: undo the change, or make a new benchmark.")
            paths.append(scenario.resolve())
        model = bench.get("model")
        _need(model is None or (type(model) is int and model in (1, 2)),
              f"{path.name}: model must be 1 or 2")
        tiers = bench.get("tiers")
        if tiers is not None:
            _need(isinstance(tiers, dict) and tiers
                  and all(isinstance(t, list) and t for t in tiers.values()),
                  f"{path.name}: tiers must be {{name: [files]}}")
            _unique(list(tiers), "tier")
            _need(Counter(f for t in tiers.values() for f in t) == Counter(files),
                  f"{path.name}: every scenario file must be in exactly one tier")
        return bench["name"], paths, bench["seeds"], model, tiers
    except (KeyError, TypeError) as e:
        raise ExperimentError(f"{path}: not a benchmark file ({e!r})") from None


def load_definition(source, record=None):
    """Read and check a definition (path or dict) and resolve everything in it.

    record: overrides the definition's record mode.
    Returns a dict like the definition, with defaults filled in, the full seed
    list, and for each scenario its name, file and loaded content.
    """
    if isinstance(source, dict):
        definition, folder = copy.deepcopy(source), ROOT
    else:
        folder = Path(source).resolve().parent
        definition = _read_json(source)
    _need(isinstance(definition, dict), "a definition is a JSON object")
    unknown = sorted(set(definition) - set(_KEYS))
    _need(not unknown, f"unknown keys in the definition: {', '.join(unknown)}")
    _need(definition.get("format") == FORMAT_VERSION,
          f'"format" must be {FORMAT_VERSION}')
    name = definition.get("name")
    _unique([name], "experiment")

    listed = definition.get("scenarios")
    benchmark, seeds = None, definition.get("seeds")
    model = tiers = None
    if isinstance(listed, dict):
        benchmark, paths, bench_seeds, model, tiers = _benchmark(
            listed.get("benchmark"), folder)
        seeds = bench_seeds if seeds is None else seeds
    else:
        _need(isinstance(listed, list) and listed,
              '"scenarios" must be a list of files or {"benchmark": file}')
        paths = [_find(item, folder) for item in listed]
    scenarios = []
    for path in paths:
        content = _read_json(path)
        _need(isinstance(content, dict), f"{path}: a scenario is a JSON object")
        if model is not None:             # the benchmark's, unless it has its own
            content.setdefault("model", model)
        scenarios.append({"name": content.get("name") or path.stem,
                          "file": _shown(path), "tags": content.get("tags"),
                          "content": content})
    _unique([s["name"] for s in scenarios], "scenario")
    if tiers is not None:                  # file names -> scenario names
        named = {file.name: s["name"] for file, s in zip(paths, scenarios)}
        tiers = {tier: [named[Path(file).name] for file in files]
                 for tier, files in tiers.items()}

    variants = definition.get("variants") or [{"name": "base"}]
    _need(isinstance(variants, list) and all(isinstance(v, dict) for v in variants),
          '"variants" must be a list of {name, patch}')
    resolved_variants = []
    for variant in variants:
        patch = variant.get("patch", {})
        _need(isinstance(patch, dict), "a variant's patch must be an object")
        _need(variant.get("name") != "base" or not patch,
              'the variant "base" cannot have a patch')
        resolved_variants.append({"name": variant.get("name"), "patch": patch})
    _unique([v["name"] for v in resolved_variants], "variant")

    controllers = definition.get("controllers")
    _need(isinstance(controllers, list) and controllers
          and all(isinstance(c, dict) for c in controllers),
          '"controllers" must be a list of {name, file, class}')
    resolved_controllers = []
    for entry in controllers:
        args = entry.get("args", {})
        _need(isinstance(entry.get("class"), str), "a controller needs a class name")
        _need(isinstance(args, dict), "a controller's args must be an object")
        path = _find(entry.get("file"), folder)
        resolved_controllers.append({"name": entry.get("name"), "file": _shown(path),
                                     "class": entry["class"], "args": args})
    _unique([c["name"] for c in resolved_controllers], "controller")

    mode = record or definition.get("record", "failures")
    _need(mode in RECORD_MODES, f"record must be one of {', '.join(RECORD_MODES)}")
    every = definition.get("record_every", 1)
    _need(type(every) is int and every >= 1,
          "record_every must be a whole number >= 1")
    budget = definition.get("compute_budget_ms")
    _need(budget is None or (type(budget) in (int, float) and budget >= 0),
          "compute_budget_ms must be null or a number >= 0")
    budget_mode = definition.get("budget_mode", "log")
    _need(budget_mode in BUDGET_MODES, 'budget_mode must be "log" or "skip"')

    files = definition.get("blackbox_files", BLACKBOX_FILES)
    _need(type(files) is int and files >= 0,
          "blackbox_files must be a whole number >= 0")

    counterfactual = definition.get("counterfactual", False)
    _need(type(counterfactual) is bool, "counterfactual must be true or false")

    sensitivity = definition.get("sensitivity", False)
    if type(sensitivity) is bool:
        sensitivity = list(PRESETS) if sensitivity else []
    else:
        _need(isinstance(sensitivity, list) and sensitivity
              and all(p in PRESETS for p in sensitivity)
              and len(set(sensitivity)) == len(sensitivity),
              "sensitivity must be true, false or a list of different presets "
              f"({', '.join(PRESETS)})")

    rules = definition.get("rules", [])
    _need(isinstance(rules, list), '"rules" must be a list')
    for rule in rules:
        _need(isinstance(rule, dict) and isinstance(rule.get("metric"), str)
              and rule.get("stat") in RULE_STATS and rule.get("op") in RULE_OPS
              and type(rule.get("value")) in (int, float, bool),
              f"bad rule {rule!r}: needs metric, stat ({', '.join(RULE_STATS)}), "
              f"op ({' '.join(RULE_OPS)}) and a number as value")
        unknown = sorted(set(rule) - set(_RULE_KEYS))
        _need(not unknown, f"bad rule {rule!r}: unknown keys {', '.join(unknown)}")
        _need(rule.get("bound", "interval") in RULE_BOUNDS,
              f'bad rule {rule!r}: bound must be "interval" or "point"')

    purpose = definition.get("purpose", "exploratory")
    _need(purpose in PURPOSES, 'purpose must be "exploratory" or "confirmatory"')
    primary = definition.get("primary")
    if purpose == "confirmatory":
        _need(isinstance(primary, list) and primary
              and all(isinstance(m, str) and m for m in primary)
              and len(set(primary)) == len(primary),
              'a confirmatory experiment needs "primary": a list of metric names')
    else:
        _need(primary is None, '"primary" is only for "purpose": "confirmatory"')

    timeout = definition.get("run_timeout_s", RUN_TIMEOUT_S)
    _need(timeout is None or (type(timeout) in (int, float) and 0 < timeout < math.inf),
          "run_timeout_s must be null or a number > 0")
    replays = {key: definition[key] for key in CF_KEYS if key in definition}
    if "cf_replicas" in replays:
        count = replays["cf_replicas"]
        _need(type(count) is int and count >= 1,
              "cf_replicas must be a whole number >= 1")
    if "cf_horizons" in replays:
        horizons = replays["cf_horizons"]
        _need(isinstance(horizons, list) and horizons
              and all(type(h) in (int, float) and 0 < h < math.inf for h in horizons)
              and len(set(horizons)) == len(horizons),
              "cf_horizons must be a list of different numbers > 0 (seconds)")

    return {"format": FORMAT_VERSION, "name": name, "benchmark": benchmark,
            "scenarios": scenarios, "variants": resolved_variants,
            "controllers": resolved_controllers, "seeds": _seeds(seeds),
            "cheat": bool(definition.get("cheat", False)), "record": mode,
            "compute_budget_ms": budget, "budget_mode": budget_mode, "rules": rules,
            "blackbox_files": files, "counterfactual": counterfactual,
            "record_every": every, "purpose": purpose, "primary": primary or [],
            "run_timeout_s": timeout, "sensitivity": sensitivity,
            "benchmark_model": model, "tiers": tiers, **replays}


def make_jobs(definition):
    """One dict per run, sorted by (scenario, variant, controller, seed).

    definition["preset"], if there is one, is applied to every scenario, after
    the variant's patch.
    """
    preset = definition.get("preset")
    jobs = []
    for scenario in definition["scenarios"]:
        for variant in definition["variants"]:
            patched = merge_patch(scenario["content"], variant["patch"])
            if preset:
                patched = apply_preset(patched, preset)
            for controller in definition["controllers"]:
                path = Path(controller["file"])
                for seed in definition["seeds"]:
                    jobs.append({
                        "scenario": scenario["name"], "variant": variant["name"],
                        "controller": controller["name"], "seed": seed,
                        "content": patched,
                        "file": str(path if path.is_absolute() else ROOT / path),
                        "class": controller["class"], "args": controller["args"],
                        "cheat": definition["cheat"], "record": definition["record"],
                        "compute_budget_ms": definition["compute_budget_ms"],
                        "budget_mode": definition["budget_mode"],
                        "blackbox_files": definition["blackbox_files"],
                        "counterfactual": definition.get("counterfactual", False),
                        "record_every": definition.get("record_every", 1),
                        "run_timeout_s": definition.get("run_timeout_s", RUN_TIMEOUT_S),
                        **{k: definition[k] for k in CF_KEYS if k in definition},
                    })
    jobs.sort(key=_job_key)
    first = definition["seeds"][0]
    for job in jobs:
        job["first_seed"] = job["seed"] == first
    return jobs


def _job_key(job):
    return job["scenario"], job["variant"], job["controller"], job["seed"]


# --- one job, in a worker process ---------------------------------------------

def _import_file(path):
    """The module in this file, imported once per process."""
    path = Path(path).resolve()
    folder = str(path.parent)
    if folder not in sys.path:
        sys.path.insert(0, folder)       # the file may import its neighbours
    name = path.stem
    found = sys.modules.get(name)
    if found is not None and getattr(found, "__file__", None):
        if Path(found.__file__).resolve() == path:
            return found
    if found is not None or name in sys.stdlib_module_names or not name.isidentifier():
        name = "controller_" + hashlib.sha256(str(path).encode()).hexdigest()[:16]
        if name in sys.modules:
            return sys.modules[name]
    spec = importlib.util.spec_from_file_location(name, path)
    if spec is None:
        raise ImportError(f"not a Python file: {path}")
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    try:
        spec.loader.exec_module(module)
    except BaseException:
        del sys.modules[name]
        raise
    return module


def _make_controller(job):
    """What run() takes: a FleetController instance, or a per-drone factory."""
    made = getattr(_import_file(job["file"]), job["class"])
    args = job["args"]
    if isinstance(made, type) and issubclass(made, FleetController):
        return made(**args)
    return functools.partial(made, **args) if args else made


@functools.cache
def _engine():
    return CEngine()


def _run_name(job):
    return "{scenario}__{variant}__{controller}__s{seed}".format(**job)


def _line(job, verdict, error, folder, metrics, failures=(), normal_windows=(),
          warnings=()):
    line = {"scenario": job["scenario"], "variant": job["variant"],
            "controller": job["controller"], "seed": job["seed"], "verdict": verdict,
            "error": error, "run": folder, "metrics": metrics,
            "failure_causes": metrics.get("failure_causes", {}),
            "failures": [_brief(f) for f in failures],
            "normal_windows": list(normal_windows)}
    if warnings:
        line["warnings"] = list(warnings)
    return line


def _brief(failure):
    """What results.jsonl keeps of one failure explanation."""
    brief = {key: failure[key] for key in ("t", "drone", "event", "primary")}
    brief["factors"] = [x["name"] for x in failure["factors"] if x["present"]]
    if "counterfactual" in failure:
        brief["counterfactual"] = failure["counterfactual"]
    return brief


def _failed_job(job, error):
    # It counts as not successful; it has no other metrics.
    return _line(job, "error", f"{type(error).__name__}: {error}", None,
                 {"success": False})


def run_job(job, runs_dir):
    """One run. Returns its results.jsonl line; never raises for a bad job."""
    mode = job["record"]
    folder = Path(runs_dir) / _run_name(job)
    try:
        # For a controller that uses the global generator: the same in any worker.
        random.seed(job["seed"])
        result = run(job["content"], _make_controller(job), job["seed"],
                     engine=_engine(), cheat=job["cheat"], runs_dir=runs_dir,
                     name=folder.name, record=mode != "none",
                     compute_budget_ms=job["compute_budget_ms"],
                     budget_mode=job["budget_mode"],
                     blackbox_max_files=job["blackbox_files"],
                     counterfactual=job.get("counterfactual", False),
                     record_every=job.get("record_every", 1),
                     timeout_s=job.get("run_timeout_s", RUN_TIMEOUT_S),
                     **{k: job[k] for k in CF_KEYS if k in job})
    except Exception as e:
        shutil.rmtree(folder, ignore_errors=True)      # half a run is no use
        return _failed_job(job, e)
    recorded = None
    if result.path is not None:
        # "failures" learns the verdict only afterwards, so it records every run
        # and removes the folders it does not want.
        if mode == "failures" and result.verdict == "pass" and not job["first_seed"]:
            shutil.rmtree(result.path, ignore_errors=True)
        else:
            recorded = f"runs/{result.path.name}"
    return _line(job, result.verdict, result.error, recorded, result.metrics,
                 result.failures, result.normal_windows, result.warnings)


def _run_jobs(jobs, runs_dir, workers, progress):
    results, broken = [], []
    with ProcessPoolExecutor(max_workers=workers) as pool:
        futures = {pool.submit(run_job, job, runs_dir): job for job in jobs}
        for future in as_completed(futures):
            try:
                results.append(future.result())
            except BrokenProcessPool:
                broken.append(futures[future])
                continue
            except Exception as e:
                results.append(_failed_job(futures[future], e))
            if progress:
                progress(len(results), len(jobs))
    # A worker process died (a crash, not an exception), which fails every job
    # still waiting. Run those one per process to find out which ones are bad.
    for job in sorted(broken, key=_job_key):
        shutil.rmtree(Path(runs_dir) / _run_name(job), ignore_errors=True)
        with ProcessPoolExecutor(max_workers=1) as pool:
            try:
                results.append(pool.submit(run_job, job, runs_dir).result())
            except Exception as e:
                shutil.rmtree(Path(runs_dir) / _run_name(job), ignore_errors=True)
                results.append(_failed_job(job, e))
        if progress:
            progress(len(results), len(jobs))
    results.sort(key=_job_key)
    return results


# --- summary ------------------------------------------------------------------

def _metric_kinds(results):
    """{metric name: "rate" or "mean"} for the metrics that can be summarised."""
    kinds, empty = {}, []
    for line in results:
        for key, value in line["metrics"].items():
            if key in _NOT_A_METRIC:
                continue
            if isinstance(value, bool):
                kinds[key] = "rate"
            elif isinstance(value, (int, float)):
                kinds.setdefault(key, "mean")
            elif value is None:
                empty.append(key)
    for key in empty:                  # null in every run: a number nobody had
        kinds.setdefault(key, "mean")
    return kinds


def check_rule(rule, metrics, seeds=None):
    """{rule, value, bound, compared, pass, p} for one group's metric summaries.

    value: the statistic itself. A mean or a rate is judged on its 95% interval:
    ">=" and ">" compare the lower end ("bound": "lower"), "<=" and "<" the upper
    one ("upper"); the bootstrap interval where the summary's ci_method says so.
    Everything else, and a rule with "bound": "point", compares value ("point").
    compared: the number that was compared. p: for an interval rule, the one-sided
    p-value that the rule holds (exact binomial for a rate, t-test for a mean).

    A rate rule that would fail even if no run went wrong also gets "cannot_pass":
    true and "seeds_needed", the fewest seeds it could pass with (null: none).
    seeds: how many seeds the group has (default: the runs with a value).
    """
    summary = metrics.get(rule["metric"], {})
    stat = rule["stat"]
    if stat == "mean" and "rate" in summary:
        stat = "rate"
    value = summary.get(stat)
    op, limit = rule["op"], rule["value"]
    side = {">=": "low", ">": "low", "<=": "high", "<": "high"}.get(op)
    interval = (side is not None and stat in ("mean", "rate")
                and rule.get("bound") != "point")
    bound, compared, p = "point", value, None
    if interval:
        bound = "lower" if side == "low" else "upper"
        compared = None
        if value is not None:          # None: also "rate" of a metric that is none
            boot = "boot_" if summary.get("ci_method") == "bootstrap" else ""
            compared = summary.get(f"{boot}ci_{side}")
            direction = 1 if side == "low" else -1
            if stat == "mean":
                p = t_test(summary, limit, direction)
            else:
                n = summary["n"]
                good = round(summary["rate"] * n)
                p = (binomial_tail(good, n, limit) if direction > 0
                     else binomial_tail(n - good, n, 1 - limit))
    result = {"rule": rule, "value": value, "bound": bound, "compared": compared,
              "pass": compared is not None and RULE_OPS[op](compared, limit), "p": p}
    seeds = summary.get("n") if seeds is None else seeds
    if (side and "rate" in summary and seeds
            and (interval or stat == f"ci_{side}")
            and not _could_pass(op, limit, seeds)):
        result.update(cannot_pass=True, seeds_needed=_fewest_seeds(op, limit))
    return result


def _could_pass(op, limit, n):
    """Would a rule on a rate's interval pass n runs of which none went wrong?"""
    low = op in (">=", ">")
    best = wilson(n if low else 0, n)[0 if low else 1]
    return RULE_OPS[op](best, limit)


def _fewest_seeds(op, limit):
    n = seeds_needed(limit if op in (">=", ">") else 1 - limit)
    if n is None:
        return None
    while n > 1 and _could_pass(op, limit, n - 1):      # rounding, and ">" not ">="
        n -= 1
    while not _could_pass(op, limit, n):
        n += 1
    return n


def _correct(entries, definition):
    """Add p_holm, q_bh and exploratory to [(metric, entry with "p")].

    An exploratory experiment: both corrections over all entries. A confirmatory
    one: Holm over its primary metrics, Benjamini-Hochberg over the others.
    Metrics that depend on how fast the PC is are in neither family, so that the
    other numbers repeat exactly.
    """
    confirmatory = definition.get("purpose") == "confirmatory"
    primary = set(definition.get("primary") or ()) if confirmatory else set()
    untested = set(WALL_CLOCK_METRICS)
    if definition.get("compute_budget_ms") is not None:
        untested.add("budget_overruns")
    for metric, entry in entries:
        entry.update(p_holm=None, q_bh=None, exploratory=metric not in primary)
    for key, adjust, wanted in (
            ("p_holm", holm, lambda m: not confirmatory or m in primary),
            ("q_bh", benjamini_hochberg, lambda m: m not in primary)):
        family = [entry for metric, entry in entries
                  if metric not in untested and wanted(metric)]
        for entry, value in zip(family, adjust([entry["p"] for entry in family])):
            entry[key] = value


def _metric_summary(definition, group, metric, values):
    """mean_summary, plus ci_method and for skewed metrics the bootstrap interval."""
    summary = mean_summary(values)
    summary["ci_method"] = "t"
    skew = skewness(values)
    if summary["n"] > 1 and (metric in SKEWED or (skew is not None and skew > 1)):
        # Seeded from what identifies these numbers, so the interval repeats.
        seed = json.dumps([definition.get("name"), definition.get("seeds"),
                           *group, metric])
        low, high = bootstrap_interval(values, seed)
        summary.update(ci_method="bootstrap", boot_ci_low=low, boot_ci_high=high)
    return summary


def why(lines):
    """Why the runs of one group failed:
    {failures, normal_windows, primary, factor_rates}.

    primary: for each primary cause that appeared, most frequent first, how many
    failures it explains and their share, with a Wilson interval. factor_rates
    ({} without failures): for each factor, the share of the failures and of the
    windows of normal flight it was present in, with their Wilson intervals
    (normal: null without such windows). It stands out if the interval for
    failures lies wholly above the one for normal flight.
    """
    failures = [f for line in lines for f in line.get("failures", ())]
    normal = [w for line in lines for w in line.get("normal_windows", ())]
    total = len(failures)
    primary = {}
    counts = {c: sum(f["primary"] == c for f in failures) for c in CAUSES}
    for cause in sorted(CAUSES, key=lambda c: -counts[c]):     # ties: priority order
        if counts[cause]:
            low, high = wilson(counts[cause], total)
            primary[cause] = {"count": counts[cause], "share": counts[cause] / total,
                              "ci_low": low, "ci_high": high}
    rates = {}
    for factor in FACTORS if total else ():
        among = _share(factor, failures)
        usual = _share(factor, normal)
        rates[factor] = {
            "failures": among[0], "failures_ci": among[1],
            "normal": usual[0], "normal_ci": usual[1],
            "stands_out": usual[1] is not None and among[1][0] > usual[1][1],
        }
    return {"failures": total, "normal_windows": len(normal), "primary": primary,
            "factor_rates": rates}


def _share(factor, cases):
    """(share of the cases the factor is present in, [low, high]), or Nones."""
    if not cases:
        return None, None
    count = sum(factor in case["factors"] for case in cases)
    return count / len(cases), list(wilson(count, len(cases)))


def proven(lines):
    """What the replays of one group's failures showed: {failures, not_reproduced,
    not_replayed, p_base, tests_run, tests, verdicts}.

    failures: how many were replayed and happened again unchanged; only those
    count below. p_base: mean_summary of their p_base (counterfactual.py).
    tests_run: per test, how many of them it ran on. tests: per test, "effect",
    the mean_summary (Student's t) of its effect over those failures,
    "significant", true if that interval lies above 0, and "proven": in how many
    it was proven, their share with a Wilson interval.
    """
    failures = [f for line in lines for f in line.get("failures", ())]
    replayed = [f["counterfactual"] for f in failures if "counterfactual" in f]
    analysed = [c for c in replayed if c["baseline_reproduced"]]
    ran, found = {}, {}
    for name in TEST_NAMES:
        pairs = [(c, t) for c in analysed for t in c["tests"] if t["name"] == name]
        if not pairs:
            continue
        effect = mean_summary([t["effect"] for _c, t in pairs])
        count = sum(name in c["proven"] for c, _t in pairs)
        low, high = wilson(count, len(pairs))
        ran[name] = len(pairs)
        found[name] = {
            "effect": effect,
            "significant": effect["ci_low"] is not None and effect["ci_low"] > 0,
            "proven": {"count": count, "share": count / len(pairs),
                       "ci_low": low, "ci_high": high}}
    verdicts = Counter(c["verdict"] for c in analysed)
    return {"failures": len(analysed),
            "not_reproduced": len(replayed) - len(analysed),
            "not_replayed": len(failures) - len(replayed),
            "p_base": mean_summary([c["p_base"] for c in analysed]),
            "tests_run": ran, "tests": found,
            "verdicts": dict(sorted(verdicts.items(),
                                    key=lambda item: (-item[1], item[0])))}


def summarise(definition, results):
    """The content of summary.json. results: sorted results.jsonl lines."""
    kinds = _metric_kinds(results)
    grouped = {}
    for line in results:
        key = line["scenario"], line["variant"], line["controller"]
        grouped.setdefault(key, []).append(line)

    groups = []
    for (scenario, variant, controller), lines in grouped.items():
        # In the order the runs report them.
        keys = dict.fromkeys(k for line in lines for k in line["metrics"] if k in kinds)
        metrics = {}
        for key in keys:
            values = [line["metrics"].get(key) for line in lines]
            metrics[key] = (
                rate_summary(values) if kinds[key] == "rate" else
                _metric_summary(definition, (scenario, variant, controller), key,
                                values))
        reasons = why(lines)
        if definition.get("counterfactual"):
            reasons["proven"] = proven(lines)
        groups.append({
            "scenario": scenario, "variant": variant, "controller": controller,
            "n": len(lines),
            "errors": sum(line["verdict"] == "error" for line in lines),
            "metrics": metrics,
            "rules": [check_rule(rule, metrics, len(lines))
                      for rule in definition["rules"]],
            "why": reasons,
        })

    paired = []
    names = [c["name"] for c in definition["controllers"]]
    for scenario, variant in dict.fromkeys(key[:2] for key in grouped):
        for i, a in enumerate(names):
            for b in names[i + 1:]:
                first = {l["seed"]: l["metrics"] for l in grouped[scenario, variant, a]}
                second = {l["seed"]: l["metrics"] for l in grouped[scenario, variant, b]}
                keys = dict.fromkeys(
                    k for run_metrics in (*first.values(), *second.values())
                    for k in run_metrics if kinds.get(k) == "mean")
                paired.append({
                    "scenario": scenario, "variant": variant, "a": a, "b": b,
                    "metrics": {key: paired_summary(
                        {seed: m.get(key) for seed, m in first.items()},
                        {seed: m.get(key) for seed, m in second.items()})
                        for key in keys},
                })

    _correct([item for pair in paired for item in pair["metrics"].items()], definition)
    rules = [(r["rule"]["metric"], r) for group in groups for r in group["rules"]]
    _correct(rules, definition)
    for _metric, result in rules:
        del result["q_bh"]              # the rule suite gets Holm only

    summary = {"format": FORMAT_VERSION, "name": definition["name"],
               "purpose": definition.get("purpose", "exploratory"),
               "primary": definition.get("primary") or [], "groups": groups,
               "paired": paired}
    if definition.get("tiers"):
        summary["tiers"] = {
            tier: _tier_summary(names, results, groups)
            for tier, names in definition["tiers"].items()}
    return summary


def _tier_summary(scenarios, results, groups):
    """{scenarios, groups}: per variant and controller, the runs of one tier's
    scenarios taken together."""
    pooled = {}
    for line in results:
        if line["scenario"] in scenarios:
            pooled.setdefault((line["variant"], line["controller"]), []).append(line)
    made = []
    for (variant, controller), lines in pooled.items():
        rules = [r for g in groups if g["scenario"] in scenarios
                 and (g["variant"], g["controller"]) == (variant, controller)
                 for r in g["rules"]]
        metrics = {"success": rate_summary([line["metrics"].get("success")
                                            for line in lines])}
        for key in TIER_METRICS:
            metrics[key] = mean_summary([line["metrics"].get(key) for line in lines])
        made.append({
            "variant": variant, "controller": controller, "n": len(lines),
            "errors": sum(line["verdict"] == "error" for line in lines),
            "metrics": metrics, "rules": len(rules),
            "rules_passed": sum(r["pass"] for r in rules)})
    return {"scenarios": list(scenarios), "groups": made}


# --- sensitivity --------------------------------------------------------------

def conclusion_metrics(definition):
    """The metrics whose comparisons are part of the conclusion: "primary" if the
    experiment lists them, else those its rules name, and success."""
    if definition.get("primary"):
        return list(definition["primary"])
    named = [rule["metric"] for rule in definition["rules"]]
    return list(dict.fromkeys([*named, "success"]))


def _conclusions(definition, summary, lines):
    """{rules, comparisons, runs, errors} of one preset's summary and results."""
    wanted = conclusion_metrics(definition)
    untested = set(WALL_CLOCK_METRICS)      # they say how fast the PC was
    if definition.get("compute_budget_ms") is not None:
        untested.add("budget_overruns")
    rules = [{"scenario": g["scenario"], "variant": g["variant"],
              "controller": g["controller"], **result}
             for g in summary["groups"] for result in g["rules"]]
    by_group = {}
    for line in lines:
        key = line["scenario"], line["variant"], line["controller"]
        by_group.setdefault(key, {})[line["seed"]] = line["metrics"]
    comparisons = []
    for pair in summary["paired"]:
        entries = dict(pair["metrics"])
        # A rate (success) has no paired comparison in "paired": a conclusion
        # metric that is one is compared here, as 0 and 1 for every seed.
        for metric in wanted:
            if metric in entries or metric in untested:
                continue
            a, b = ({seed: m.get(metric) for seed, m in
                     by_group[pair["scenario"], pair["variant"], pair[side]].items()}
                    for side in ("a", "b"))
            if any(isinstance(v, bool) for v in (*a.values(), *b.values())):
                entries[metric] = paired_summary(a, b)
        for metric, d in entries.items():
            if metric in untested:
                continue
            direction = None                # the interval includes 0, or none
            if d["significant"]:
                direction = "higher" if d["ci_low"] > 0 else "lower"
            comparisons.append({
                "scenario": pair["scenario"], "variant": pair["variant"],
                "a": pair["a"], "b": pair["b"], "metric": metric,
                **{k: d.get(k)
                   for k in ("mean", "ci_low", "ci_high", "n", "p", "p_holm")},
                "direction": direction, "counted": metric in wanted})
    return {"rules": rules, "comparisons": comparisons,
            "runs": sum(g["n"] for g in summary["groups"]),
            "errors": sum(g["errors"] for g in summary["groups"])}


# (kind, key in per_preset, what is compared, what names an entry)
_CONCLUDED = (
    ("rule", "rules", "pass", ("scenario", "variant", "controller", "rule")),
    ("comparison", "comparisons", "direction",
     ("scenario", "variant", "a", "b", "metric")),
)


def sensitivity_summary(definition, summaries, results):
    """summary.json's "sensitivity": {presets, baseline, metrics, per_preset,
    survives, changes, newly_clear}. summaries: {preset: summarise() of that
    preset}, in order; results: {preset: its results.jsonl lines}.

    The conclusion is every rule's pass or fail, and the direction ("higher":
    a - b is above 0, "lower", or null if its 95% interval includes 0) of every
    paired comparison on a conclusion metric ("metrics": conclusion_metrics()).
    changes: where a preset differs from the baseline ("default", or the first
    preset): a rule that flips, or a direction the baseline has that is the
    opposite or null. The conclusion survives if there are none. newly_clear:
    comparisons that are null in the baseline and have a direction under a
    preset; listed, not counted. Other metrics are in per_preset only.
    """
    presets = list(summaries)
    baseline = "default" if "default" in presets else presets[0]
    per_preset = {name: _conclusions(definition, summaries[name], results[name])
                  for name in presets}
    changes, newly_clear = [], []
    for kind, key, said, named in _CONCLUDED:
        tables = {name: {json.dumps([e[k] for k in named], sort_keys=True): e
                         for e in per_preset[name][key] if e.get("counted", True)}
                  for name in presets}
        every = dict.fromkeys(i for table in tables.values() for i in table)
        for name in presets:
            for i in every:
                was, now = tables[baseline].get(i), tables[name].get(i)
                before = was[said] if was else None
                after = now[said] if now else None
                if before != after:
                    entry = now or was
                    found = (newly_clear if kind == "comparison" and before is None
                             else changes)
                    found.append({"preset": name, "kind": kind,
                                  **{k: entry[k] for k in named},
                                  "baseline": before, "value": after})
    for found in (changes, newly_clear):
        found.sort(key=lambda change: presets.index(change["preset"]))   # stable
    return {"presets": presets, "baseline": baseline,
            "metrics": conclusion_metrics(definition), "per_preset": per_preset,
            "survives": not changes, "changes": changes, "newly_clear": newly_clear}


# --- thoroughness -------------------------------------------------------------

def scenario_conditions(scenario):
    """Which of CONDITIONS a scenario sets up (ground_link is seen in the runs)."""
    types = scenario.get("drone_types", {})
    used = [types.get(d.get("type"), {}) for d in scenario.get("drones", [])]
    sensors = [kind.get("sensors", {}) for kind in used]
    control_hz = scenario.get("control_hz", 50)
    wind = scenario.get("wind", {})
    steady = wind.get("steady", (0, 0))
    found = {
        "obstacles": scenario.get("obstacles"),
        "wind": any(steady),
        "gusts": wind.get("gust_strength", 0) > 0,
        "wind_zones": wind.get("zones"),
        "jamming": scenario.get("radio_zones"),
        "range_finder": any("range" in s for s in sensors),
        "battery": any("battery" in kind for kind in used),
        "turn_drones": any(kind.get("commands") == "turn" for kind in used),
        "neighbour_sensor": any(s.get("neighbour_range", 0) > 0 for s in sensors),
        "radio": any("radio" in kind for kind in used),
        "gps_drift": any(s.get("position_drift", 0) > 0 for s in sensors),
        "neighbour_miss": any(s.get("neighbour_miss", 0) > 0 for s in sensors),
        "velocity_bias": any(s.get("velocity_bias", 0) > 0 for s in sensors),
        "heading_drift": any(s.get("heading_drift", 0) > 0 for s in sensors),
        "slow_position": any(s.get("position_rate", control_hz) < control_hz
                             for s in sensors),
        "range_errors": any(s.get("range", {}).get(p, 0) > 0 for s in sensors
                            for p in ("p_short", "p_max", "p_rand")),
    }
    return {name for name, present in found.items() if present}


def tier_thoroughness(definition, jobs, results):
    """thoroughness(), with "tiers": the same for each tier's scenarios alone."""
    found = thoroughness(jobs, results)
    if definition.get("tiers"):
        found["tiers"] = {
            tier: thoroughness([j for j in jobs if j["scenario"] in names],
                               [r for r in results if r["scenario"] in names])
            for tier, names in definition["tiers"].items()}
    return found


def thoroughness(jobs, results):
    """The content of thoroughness.json, from the runs that took place."""
    ran = {_job_key(line) for line in results if "steps" in line["metrics"]}
    tags = {key: set() for key in TAG_VALUES}
    untagged, conditions, planned, seen = set(), set(), set(), set()
    checked = set()
    for job in jobs:
        group = job["scenario"], job["variant"]
        if group in checked or _job_key(job) not in ran:
            continue
        checked.add(group)
        scenario = job["content"]
        own = scenario.get("tags")
        if not own:
            untagged.add(job["scenario"])
        else:
            for key, value in own.items():
                if value in TAG_VALUES.get(key, ()):
                    tags[key].add(value)
        conditions |= scenario_conditions(scenario)
        planned |= {fault.get("fault") for fault in scenario.get("faults", [])}
    causes = {cause for line in results for cause in line.get("failure_causes", {})}
    for line in results:
        seen |= set(line["metrics"].get("faults", {}))
        if "ground_link" in line["metrics"]:
            conditions.add("ground_link")

    covered = planned | seen
    # "baro_drift" needs height and the rotor faults need rotors, so they are only
    # missing where something flew in 3D, or on model 4.
    three_d = any(is_3d(job["content"]) for job in jobs)
    four = any(model_of(job["content"]) == 4 for job in jobs)
    needs = {"baro_drift": three_d, "rotor_failure": four, "rotor_damage": four}
    kinds = [name for name in FAULT_NAMES.values()
             if needs.get(name, True) or name in covered]
    found = {
        "tags": {
            "covered": {key: [v for v in values if v in tags[key]]
                        for key, values in TAG_VALUES.items()},
            "not_covered": {key: [v for v in values if v not in tags[key]]
                            for key, values in TAG_VALUES.items()},
        },
        "untagged_scenarios": sorted(untagged),
        "conditions": {
            "covered": [c for c in CONDITIONS if c in conditions],
            "not_covered": [c for c in CONDITIONS if c not in conditions],
        },
        "faults": {
            "covered": [f for f in kinds if f in covered],
            "not_covered": [f for f in kinds if f not in covered],
            "seen": [f for f in kinds if f in seen],
        },
        "causes": {
            "covered": [c for c in CAUSES if c in causes],
            "not_covered": [c for c in CAUSES if c not in causes],
        },
    }
    if any(job.get("counterfactual") for job in jobs):
        tested = {test["name"] for line in results for f in line.get("failures", ())
                  for test in f.get("counterfactual", {}).get("tests", ())}
        found["replay_tests"] = {
            "covered": [t for t in TEST_NAMES if t in tested],
            "not_covered": [t for t in TEST_NAMES if t not in tested
                            and (t != "no_downwash" or four)],
        }
    return found


# --- running ------------------------------------------------------------------

def _write(path, text):
    path.write_text(text, encoding="utf-8", newline="\n")


def _json(value, indent=1):
    return json.dumps(value, indent=indent, allow_nan=False) + "\n"


def _output_folder(out, name):
    if out is None:
        stamp = f"{datetime.now():%Y-%m-%d_%H%M%S}"
        return make_run_folder(DEFAULT_OUT, f"{stamp}_{name}")
    folder = Path(out)
    _need(not folder.exists() or (folder.is_dir() and not any(folder.iterdir())),
          f"output folder is not empty: {folder}")
    folder.mkdir(parents=True, exist_ok=True)
    return folder


def run_experiment(source, workers=None, record=None, out=None, progress=None):
    """Run an experiment and write its output folder.

    source: definition file or dict. record: overrides the definition. out: the
    folder to fill (default runs/experiments/<date>_<name>/). progress: called
    with (jobs done, jobs in all). Returns (folder, summary).

    With "sensitivity", each preset gets a whole experiment folder of its own,
    <folder>/<preset>/. The summary returned (and written to <folder>/summary.json)
    is then the baseline preset's, plus "sensitivity".
    """
    definition = load_definition(source, record)
    presets = definition["sensitivity"]
    jobs = make_jobs({**definition, "preset": presets[0]} if presets else definition)
    if workers is None:
        workers = max(1, (os.cpu_count() or 2) - 1)
    _need(type(workers) is int and workers >= 1, "workers must be at least 1")
    workers = min(workers, len(jobs), 61)      # 61: the most Windows allows
    engine = CEngine()                         # fail now if there is no DLL
    folder = _output_folder(out, definition["name"])
    if not presets:
        summary, _resolved, _results = _run_into(folder, definition, jobs, engine,
                                                 workers, progress)
        return folder, summary

    summaries, lines, warnings, shown = {}, {}, {}, None
    total = len(jobs) * len(presets)
    for k, preset in enumerate(presets):
        one = {**definition, "preset": preset}
        if k:
            jobs = make_jobs(one)
        counted = None
        if progress:
            def counted(done, _total, before=k * len(jobs)):
                progress(before + done, total)
        sub = folder / preset
        sub.mkdir()
        summaries[preset], resolved, lines[preset] = _run_into(sub, one, jobs, engine,
                                                               workers, counted)
        warnings[preset] = report.warnings(resolved, lines[preset])
        shown = shown or resolved
    found = sensitivity_summary(definition, summaries, lines)
    summary = {**summaries[found["baseline"]], "sensitivity": found}
    _write(folder / "summary.json", _json(summary))
    _write(folder / "report.md", report.sensitivity_text(shown, found, warnings))
    return folder, summary


def _run_into(folder, definition, jobs, engine, workers, progress):
    """Run the jobs and fill one experiment folder. Returns (summary, the content
    of experiment.json, results)."""
    resolved = dict(definition)
    resolved["scenarios"] = [{k: s[k] for k in ("name", "file", "tags")}
                             for s in definition["scenarios"]]
    resolved.update(
        git_commit=_git_commit(),
        engine={"name": engine.name, "version": engine.version(),
                "api_version": engine.api_version(),
                "build_info": engine.build_info()},
        python=platform.python_version(), workers=workers,
        start_time=datetime.now().astimezone().isoformat(timespec="seconds"))
    _write(folder / "experiment.json", _json(resolved))

    results = _run_jobs(jobs, str(folder.resolve() / "runs"), workers, progress)
    _write(folder / "results.jsonl", "".join(
        json.dumps(line, separators=(",", ":")) + "\n" for line in results))
    summary = summarise(definition, results)
    _write(folder / "summary.json", _json(summary))
    covered = tier_thoroughness(definition, jobs, results)
    _write(folder / "thoroughness.json", _json(covered))
    _write(folder / "report.md", report.text(resolved, results, summary, covered))
    return summary, resolved, results


def main(argv=None):
    parser = argparse.ArgumentParser(prog="python -m aeroweave.experiment",
                                     description="Run an experiment.")
    parser.add_argument("definition", help="experiments/<name>.json")
    parser.add_argument("--workers", type=int, help="processes (default: CPUs - 1)")
    parser.add_argument("--record", choices=RECORD_MODES,
                        help="which runs to keep (default: as the definition says)")
    parser.add_argument("--out", help="folder to fill (default: runs/experiments/...)")
    args = parser.parse_args(argv)

    def progress(done, total):
        if done == total or done * 10 // total != (done - 1) * 10 // total:
            print(f"  {done} of {total} runs done", file=sys.stderr, flush=True)

    start = time.perf_counter()
    try:
        folder, summary = run_experiment(args.definition, args.workers, args.record,
                                         args.out, progress)
    except (ExperimentError, EngineError, OSError) as e:
        print(f"error: {e}", file=sys.stderr)
        return 2
    found = summary.get("sensitivity")
    # With sensitivity, the runs of every preset count.
    parts = found["per_preset"].values() if found else [
        {"runs": group["n"], "errors": group["errors"], "rules": group["rules"]}
        for group in summary["groups"]]
    runs = sum(part["runs"] for part in parts)
    errors = sum(part["errors"] for part in parts)
    rules = [r for part in parts for r in part["rules"]]
    failed = sum(not r["pass"] for r in rules)
    short = sum(r.get("cannot_pass", False) for r in rules)
    print(f"experiment folder: {folder}")
    print(f"report:            {folder / 'report.md'}")
    print(f"runs:              {runs}, {errors} with errors")
    print(f"failed rules:      {failed}" + (
        f" ({short} cannot pass with this many seeds)" if short else ""))
    if found:
        print(report.conclusion_line(found))
    print(f"time:              {time.perf_counter() - start:.1f} s")
    return 1 if errors or failed else 0


if __name__ == "__main__":
    # Run the imported module, not this "__main__" copy, so worker processes
    # find the same functions.
    from aeroweave.experiment import main as _main
    sys.exit(_main())
