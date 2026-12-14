"""Blind-spot search for a defender (docs/p4f-spec.md, P4f).

v1's failure search hunts a single controller's failures by maximising a generic
"badness"; a defender is a team scored by leakage, so this is a thin search of its
own that reuses v1's knob machinery (knobs -> genes -> a scenario) but runs the
built-in defender through TeamRunner and scores it with defense_metrics.

A blind spot is a knob setting (a jammed or ill-placed sensor, a bearing, wind)
where the defender lets intruders through on a batch of screen seeds AND keeps
leaking when confirmed on a fresh seed set -- though the same defender holds on
defense-bench-1. The worst confirmed candidate is saved to scenarios/found/.

    result = defense_search(base, KNOBS, make_defender, {"intruder": StraightApproach},
                            search_seed=1, budget=40, screen_seeds=[101, 102],
                            confirm_seeds=range(200, 220))
    result.scenario, result.screen_leak, result.confirm_leak, result.saved

Deterministic: the candidate genes come from a search_seed-keyed RNG and each run
gets a fresh defender, so the same search_seed finds the same blind spot.
"""

import copy
import json
import random
import tempfile
from dataclasses import dataclass
from pathlib import Path

from .defense_metrics import defense_metrics
from .scenario import scenario_hash
from .search import FOUND, build_scenario, gene_count, generation_seeds, knob_values
from .teams import TeamRunner

_CONFIRM_GEN = 10 ** 6       # a generation number no screen batch uses


@dataclass
class BlindSpot:
    scenario: dict          # the found scenario (base + the worst knob values)
    values: dict            # the knob values
    screen_leak: float      # mean leak_rate on the screen seeds
    confirm_leak: float     # mean leak_rate on the confirm seeds
    leak_share: float       # share of confirm seeds with any leak
    saved: object           # path it was written to, or None


def _leak_rate(run_path):
    """Fraction of intruders that reached a zone in a recorded run (0 if none)."""
    return defense_metrics(run_path)["leak_rate"] or 0.0


def _run_leaks(scenario, make_defender, others, seeds, runs_dir):
    """leak_rate for each seed, the defender fresh each run."""
    leaks = []
    for seed in seeds:
        defender = make_defender()
        result = TeamRunner({"defender": defender.factory, **others}).run(
            scenario, seed=seed, hooks=[defender], runs_dir=runs_dir)
        leaks.append(_leak_rate(result.run.path))
    return leaks


def _mean(values):
    return sum(values) / len(values) if values else 0.0


def defense_search(base, knobs, make_defender, others, *, search_seed=1, budget=40,
                   screen_seeds=(101, 102), confirm_seeds=range(200, 220),
                   leak_threshold=0.5, runs_dir=None, save=False):
    """Search `knobs` over `base` for the worst blind spot of the built-in defender.

    base: a defense scenario (dict or path). knobs: v1 search knobs. make_defender:
    a 0-arg callable giving a fresh TeamDefender. others: {role: controller factory}
    for intruder/traffic. Returns a BlindSpot (the worst candidate), confirmed on
    confirm_seeds; `saved` is the scenarios/found/ path when save=True and it leaks
    at least leak_threshold on the confirm seeds."""
    from .scenario import load_scenario
    from .worldfile import resolve_scenario
    base = resolve_scenario(load_scenario(base))
    if runs_dir is None:
        with tempfile.TemporaryDirectory() as tmp:
            return defense_search(
                base, knobs, make_defender, others, search_seed=search_seed,
                budget=budget, screen_seeds=screen_seeds, confirm_seeds=confirm_seeds,
                leak_threshold=leak_threshold, runs_dir=tmp, save=save)
    n_genes = gene_count(knobs)
    rng = random.Random(f"defense-search {search_seed}")

    best = None
    for candidate in range(budget):
        genes = [rng.random() for _ in range(n_genes)]
        values = knob_values(knobs, genes)
        scenario = build_scenario(base, knobs, values)
        seeds = generation_seeds(search_seed, candidate, len(screen_seeds)) \
            if screen_seeds == "resample" else list(screen_seeds)
        leak = _mean(_run_leaks(scenario, make_defender, others, seeds, runs_dir))
        if best is None or leak > best[0]:
            best = (leak, values, scenario)

    screen_leak, values, scenario = best
    confirm = _run_leaks(scenario, make_defender, others, list(confirm_seeds), runs_dir)
    confirm_leak = _mean(confirm)
    leak_share = sum(1 for x in confirm if x > 0) / len(confirm) if confirm else 0.0

    saved = None
    if save and confirm_leak >= leak_threshold:
        FOUND.mkdir(parents=True, exist_ok=True)
        found = copy.deepcopy(scenario)
        found["name"] = f"found-blindspot-{search_seed}"
        found["found_by"] = {"search": "defense-blindspot", "search_seed": search_seed,
                             "confirm_leak": round(confirm_leak, 3),
                             "base": base.get("name")}
        saved = FOUND / f"{found['name']}.json"
        saved.write_text(json.dumps(found, indent=2) + "\n", encoding="utf-8")
    return BlindSpot(scenario, values, screen_leak, confirm_leak, leak_share, saved)
