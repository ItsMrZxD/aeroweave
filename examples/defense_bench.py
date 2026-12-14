"""Score the built-in defender on defense-bench-1 (docs/p4e-spec.md, P4e).

    python examples/defense_bench.py [--seeds N]

Runs the built-in TeamDefender over the frozen defense-bench-1 set, prints the
aggregated metric bundle (95% CIs) for each scene, then a paired comparison of
sparse vs dense sensor coverage on the same two-sided approach (d05 vs d06) with a
significance verdict. A bundle, not one number: leakage and timing sit beside
tracking quality and cost (P47).
"""

import json
import sys
import tempfile

import common  # also puts python/ on the import path

from aeroweave import ScriptedPath, StraightApproach, TeamDefender, TeamRunner
from aeroweave.defense_metrics import (aggregate, compare, defense_metrics,
                                       reference_check)
from aeroweave.experiment import load_definition

BENCH = "scenarios/benchmark/defense-bench-1.json"
REFERENCE = "scenarios/benchmark/defense-bench-1-reference.json"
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


def _show(name, summaries):
    print(f"\n{name}")
    for metric in BUNDLE:
        s = summaries[metric]
        mean = s.get("mean", s.get("rate"))
        if mean is None:
            print(f"  {metric:24s}  --")
        else:
            print(f"  {metric:24s}  {mean:7.3f}  "
                  f"[{s['ci_low']:.3f}, {s['ci_high']:.3f}]  n={s['n']}")


def main(argv=None):
    args = sys.argv[1:] if argv is None else list(argv)
    nseeds = int(args[args.index("--seeds") + 1]) if "--seeds" in args else 5

    # Validate the frozen benchmark (hashes) and take its seeds.
    load_definition({"format": 1, "name": "defense-bench-run",
                     "scenarios": {"benchmark": BENCH},
                     "controllers": [{"name": "builtin", "file": "examples/defend.py",
                                      "class": "TeamDefender"}], "record": "none"})
    manifest = json.loads(open(BENCH, encoding="utf-8").read())
    seeds = manifest["seeds"][:nseeds]
    folder = "scenarios/benchmark/"
    try:
        reference = json.loads(open(REFERENCE, encoding="utf-8").read())["scenes"]
    except FileNotFoundError:
        reference = None        # run examples/freeze_defense_reference.py to create it

    regressions = 0
    scored = {}
    with tempfile.TemporaryDirectory() as runs:
        for entry in manifest["scenarios"]:
            path = folder + entry["file"]
            by_seed = score_scene(path, seeds, runs)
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
            verdict = "significant" if c["significant"] else "not significant"
            print(f"  {metric:16s} sparse - dense = {c['mean']:+.3f} "
                  f"[{c['ci_low']:+.3f}, {c['ci_high']:+.3f}]  {verdict}")

    if reference is None:
        print("\n(no reference bounds; run examples/freeze_defense_reference.py)")
    elif regressions:
        print(f"\n{regressions} metric(s) regressed past the frozen acceptance bounds.")
        return 1
    else:
        print("\nAll scenes within the frozen acceptance bounds.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
