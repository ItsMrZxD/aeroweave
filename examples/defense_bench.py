"""Score the built-in defender on defense-bench-1 (docs/p4e-spec.md, P4e).

    python examples/defense_bench.py [--seeds N]

Runs the built-in TeamDefender over the frozen defense-bench-1 set, prints the
aggregated metric bundle (95% CIs) for each scene, then a paired comparison of
sparse vs dense sensor coverage on the same two-sided approach (d05 vs d06) with a
significance verdict. A bundle, not one number: leakage and timing sit beside
tracking quality and cost (P47).
"""

import argparse
import json
import sys
import tempfile

import common  # also puts python/ on the import path

from aeroweave import ScriptedPath, StraightApproach, TeamDefender, TeamRunner
from aeroweave.defense_metrics import (aggregate, compare, defense_metrics,
                                       reference_check)
from aeroweave.experiment import load_definition

FOLDER = common.ROOT / "scenarios" / "benchmark"
BENCH = FOLDER / "defense-bench-1.json"
REFERENCE = FOLDER / "defense-bench-1-reference.json"
BUNDLE = ("leak_rate", "tagged_rate", "time_to_first_detection", "time_to_tag",
          "mota", "false_engaged", "responders_per_tag")


def intruder():
    return StraightApproach(speed=5.0)


def traffic():
    return ScriptedPath(points=[(10, 50, 10.0)], speed=5.0)


def score_scene(path, seeds, runs_dir):
    """{seed: metrics} for the built-in defender on one scenario."""
    out = {}
    for seed in seeds:
        d = TeamDefender()
        r = TeamRunner({"defender": d.factory, "intruder": intruder,
                        "traffic": traffic}).run(path, seed=seed, hooks=[d],
                                                 runs_dir=runs_dir)
        out[seed] = defense_metrics(r.run.path)
    return out


def _interval(s, form):
    """The 95% interval as text. One seed has none."""
    if s["ci_low"] is None:
        return "(no interval: one value)"
    return f"[{s['ci_low']:{form}}, {s['ci_high']:{form}}]"


def _show(name, summaries):
    print(f"\n{name}")
    for metric in BUNDLE:
        s = summaries[metric]
        mean = s.get("mean", s.get("rate"))
        if mean is None:
            print(f"  {metric:24s}  --")
        else:
            print(f"  {metric:24s}  {mean:7.3f}  "
                  f"{_interval(s, '.3f')}  n={s['n']}")


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--seeds", type=int, default=5, metavar="N",
                   help="how many of the benchmark's seeds to fly (default 5)")
    nseeds = p.parse_args(argv).seeds
    if nseeds < 1:
        p.error("--seeds must be at least 1")

    # Validate the frozen benchmark (hashes) and take its seeds.
    load_definition({"format": 1, "name": "defense-bench-run",
                     "scenarios": {"benchmark": str(BENCH)},
                     "controllers": [{"name": "builtin", "file": str(common.ROOT / "examples" / "defend.py"),
                                      "class": "TeamDefender"}], "record": "none"})
    manifest = json.loads(BENCH.read_text(encoding="utf-8"))
    seeds = manifest["seeds"][:nseeds]
    try:
        reference = json.loads(REFERENCE.read_text(encoding="utf-8"))["scenes"]
    except FileNotFoundError:
        reference = None        # run examples/freeze_defense_reference.py to create it

    regressions = 0
    scored = {}
    with tempfile.TemporaryDirectory() as runs:
        for entry in manifest["scenarios"]:
            by_seed = score_scene(FOLDER / entry["file"], seeds, runs)
            summaries = aggregate(by_seed)
            scored[entry["file"]] = by_seed
            _show(entry["file"], summaries)
            if reference is not None:
                checked = reference_check(summaries, reference.get(entry["file"], {}))
                for metric, c in checked.items():
                    if not c["ok"]:
                        regressions += 1
                        bound = f">= {c['min']}" if c["min"] is not None else f"<= {c['max']}"
                        print(f"  REGRESSION {metric} = {c['mean']} (needs {bound})")

        print("\nPaired: sparse (d05) vs dense (d06) sensor coverage")
        cmp = compare(scored["d05-sparse-sensors.json"],
                      scored["d06-dense-sensors.json"],
                      metrics=("false_engaged", "mota", "time_to_tag"))
        for metric, c in cmp.items():
            if c["mean"] is None:
                print(f"  {metric:16s} sparse - dense = --  (no pairs)")
                continue
            verdict = "significant" if c["significant"] else "not significant"
            print(f"  {metric:16s} sparse - dense = {c['mean']:+.3f} "
                  f"{_interval(c, '+.3f')}  {verdict}")

    if reference is None:
        print("\n(no reference bounds; run examples/freeze_defense_reference.py)")
    elif regressions:
        print(f"\n{regressions} metric(s) regressed past the frozen acceptance bounds.")
        return 1
    else:
        print("\nAll scenes within the frozen acceptance bounds.")
    return 0


if __name__ == "__main__":
    sys.exit(common.main(main))
