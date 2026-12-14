"""Proof of falsification search and minimal counter-example (docs/p5-spec.md, P5c).

    python examples/falsify_proof.py [--search-seeds N] [--workers N] [--out DIR]

The system under test is BlindCourier (examples/couriers.py), a waypoint
follower with a bug put in on purpose: without GPS it repeats its last command.
The requirement is specs/no-fly.json: no drone enters the no-fly zone.

  1 search    v1's genetic and random search look for the lowest STL robustness
  2 shrink    ddmin removes everything the violation does not need
  3 replay    the reproducer is flown again from its own scenario.json
  4 confirm   fresh seeds, and the same scenario on the 3D engine
  5 honest    genetic against random search, over several search seeds
"""

import argparse
import json
import math
import sys
import tempfile
from pathlib import Path

import common  # also puts python/ on the import path

from aeroweave import (Trace, check_specs, falsify_search, load_scenario, load_specs,
                       run, violation_rate)
from aeroweave.search import METHODS, run_search
from couriers import BlindCourier, Courier

SEARCH = common.ROOT / "searches" / "falsify-no-fly.json"
SPECS = common.ROOT / "specs" / "no-fly.json"


def lines(path):
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()]


def main(argv=None):
    parser = argparse.ArgumentParser(description="Falsify, shrink, replay.")
    parser.add_argument("--search-seeds", type=int, default=5,
                        help="searches of step 5")
    parser.add_argument("--workers", type=int)
    parser.add_argument("--out", help="folder to fill (default: a new one in runs/falsify/)")
    args = parser.parse_args(argv)
    ok = True

    def check(name, passed):
        nonlocal ok
        ok = ok and bool(passed)
        print(f"  {'ok  ' if passed else 'FAIL'} {name}")

    def work():
        out = args.out
        if out is None:
            base = common.ROOT / "runs" / "falsify"
            base.mkdir(parents=True, exist_ok=True)
            out = Path(tempfile.mkdtemp(prefix="proof-", dir=base))
        spec = load_specs(SPECS)[0]

        print("1 search")
        done = falsify_search(SEARCH, out, workers=args.workers, reference=Courier,
                              say=lambda text: print(f"    shrink: {text}"))
        folder, small = done["folder"], done["minimal"]
        for name in METHODS:
            t = done["summary"]["totals"][name]
            print(f"    {name:6} {t['evaluations']} candidates, lowest robustness "
                  f"{t['min_robustness']:+.3f}, first violation at evaluation "
                  f"{t['first_violation']}, {t['confirmed']} of {t['cases']} cases confirmed")
        check("a confirmed violation with negative robustness", small)
        if not small:
            return 1

        print("\n2 shrink")
        before, after = small.elements
        print(f"    before {small.before}")
        print(f"    after  {small.after}")
        print(f"    {before} -> {after} elements ({small.reduction:.0%} removed), time "
              f"limit {small.time_limit[0]} -> {small.time_limit[1]} s, "
              f"{small.tests} candidates flown, system {small.level}")
        print(f"    robustness {small.robustness:+.3f}, violated at "
              f"{small.violation_time:.2f} s, seed {small.seed}")
        check("smaller than it was", after < before)
        check("still violates", small.robustness < 0)

        print("\n3 replay")
        print(f"    {small.path}")
        scenario = load_scenario(small.path / "scenario.json")
        with tempfile.TemporaryDirectory() as runs:
            again = run(scenario, BlindCourier, small.seed, runs_dir=runs, name="again")
            same = all((again.path / n).read_bytes() == (small.path / n).read_bytes()
                       for n in ("frames.jsonl", "events.jsonl"))
            result = check_specs([spec], Trace.from_run(again.path))[0]
            fixed = run(scenario, Courier, small.seed, runs_dir=runs, name="fixed")
            fine = check_specs([spec], Trace.from_run(fixed.path))[0]
        check("the same bytes again", same and small.byte_identical)
        check(f"negative again ({result.robustness:+.3f})", result.robustness < 0)
        check(f"the courier without the bug passes it ({fine.robustness:+.3f})",
              fine.passed)
        margin = lines(small.path / "robustness.jsonl")
        first = next((m["t"] for m in margin if m["rho"] < 0), None)
        check(f"the robustness timeline starts at {margin[0]['rho']:+.2f} and goes "
              f"negative at {first or math.nan:.2f} s", margin[0]["rho"] > 0 and first is not None)
        print("    see it: open viewer/index.html and load that folder")

        print("\n4 confirm")
        screen = {s["seed"] for line in lines(folder / "evaluations.jsonl")
                  for s in line["seeds"]}
        confirm = {s["seed"] for c in done["summary"]["cases"] for s in c["seeds"]}
        sets = [screen, confirm, set(range(*_span(done["held_out"]))),
                set(range(*_span(done["model3"])))]
        check(f"discovery ({len(screen)} seeds), confirmation ({len(confirm)}), held "
              "out and 3D seeds are all different",
              sum(map(len, sets)) == len(set().union(*sets)) and small.seed not in screen)
        for title, rate in (("held-out seeds", done["held_out"]),
                            ("model 3 (3D)", done["model3"])):
            print(f"    {title:15} {rate['violations']} of {rate['n']} violate, 95% "
                  f"interval {rate['ci_low']:.0%} to {rate['ci_high']:.0%}")
            check(f"repeatable on {title}", rate["ci_low"] >= 0.25)
        control = violation_rate(scenario, spec, Courier, range(5000, 5020))
        check(f"control: the courier without the bug violates {control['violations']} "
              f"of {control['n']}", control["violations"] == 0)

        print(f"\n5 honest: genetic against random search, {args.search_seeds} search "
              "seeds")
        print("    seed   first violation (evaluation)   lowest robustness   confirmed")
        print("             ga     random                  ga    random      ga random")
        definition = json.loads(SEARCH.read_text(encoding="utf-8"))
        sums = {m: [0, 0] for m in METHODS}
        with tempfile.TemporaryDirectory() as scratch:
            for seed in range(1, args.search_seeds + 1):
                _, summary = run_search({**definition, "search_seed": seed},
                                        workers=args.workers, out=Path(scratch) / str(seed))
                t = summary["totals"]
                for m in METHODS:
                    sums[m][0] += t[m]["failing"]
                    sums[m][1] += t[m]["confirmed"]
                print(f"    {seed:4}  " + "".join(
                    f"{str(t[m]['first_violation'] or '-'):>7}" for m in METHODS)
                      + "          " + "".join(
                    f"{t[m]['min_robustness']:+10.2f}" for m in METHODS)
                      + "  " + "".join(f"{t[m]['confirmed']:6}" for m in METHODS))
        print("    totals: " + "; ".join(
            f"{m} {sums[m][0]} failing candidates, {sums[m][1]} confirmed cases"
            for m in METHODS))
        ga, rand = (sums[m][1] for m in METHODS)
        print(f"    The genetic search confirmed {'more' if ga > rand else 'no more'} "
              "cases than random search. These are few cases on one shallow bug: no "
              "general claim either way.")

        print("\nPROOF HOLDS" if ok else "\nPROOF FAILED")
        return 0 if ok else 1

    return common.main(work)


def _span(rate):
    low, high = rate["seeds"]
    return low, high + 1


if __name__ == "__main__":      # also: search workers import this file again
    sys.exit(main())
