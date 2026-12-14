"""The PLAN proof: find a defender blind spot, then close it (docs/p4f-spec.md, P4f).

    python examples/defense_blindspot.py [--save]

Reads searches/defense-blindspot.json, searches for a knob setting where the built-in
defender leaks (lets the intruder reach the zone) though it holds on defense-bench-1,
then states a fix -- a second, unjammed sensor at the approach -- and shows it closes
the leak. Three guards against reading too much into one tuned scenario (review 2,
docs/review-2-response.md C1/C2):
  * the before/after is scored on a HELD-OUT seed set, disjoint from both the screen
    seeds that selected the scenario and the confirm seeds;
  * the paired difference of two leak rates is bounded in [-1, 1], so it is reported
    with a bootstrap interval (clipped) and an exact McNemar p, not the Student-t
    interval that can escape the range;
  * the search is then re-run against the FIXED defense, to show the fix is not just a
    patch for this one scenario.
With --save the found scenario is written to scenarios/found/.
"""

import copy
import json
import sys
import tempfile

import common  # also puts python/ on the import path

from aeroweave import StraightApproach, TeamDefender, TeamRunner
from aeroweave.defense_metrics import compare, defense_metrics
from aeroweave.defense_search import defense_search

SEARCH = "searches/defense-blindspot.json"


def intruder():
    return StraightApproach(speed=5.0)


def _seeds(spec):
    if isinstance(spec, dict):
        return list(range(spec["start"], spec["start"] + spec["count"]))
    return list(spec)


def _score(scenario, seeds, runs_dir):
    out = {}
    for seed in seeds:
        d = TeamDefender()
        r = TeamRunner({"defender": d.factory, "intruder": intruder}).run(
            scenario, seed=seed, hooks=[d], runs_dir=runs_dir)
        out[seed] = defense_metrics(r.run.path)
    return out


def main(argv=None):
    args = sys.argv[1:] if argv is None else list(argv)
    save = "--save" in args
    cfg = json.loads(open(SEARCH, encoding="utf-8").read())
    confirm = _seeds(cfg["confirm_seeds"])
    holdout = _seeds(cfg.get("holdout_seeds", {"start": 300, "count": len(confirm)}))

    print(f"Searching {cfg['base']} for a blind spot "
          f"(budget {cfg['budget']}, seed {cfg['search_seed']}) ...")
    spot = defense_search(cfg["base"], cfg["knobs"], TeamDefender,
                          {"intruder": intruder}, search_seed=cfg["search_seed"],
                          budget=cfg["budget"], screen_seeds=cfg["screen_seeds"],
                          confirm_seeds=confirm, leak_threshold=cfg["leak_threshold"],
                          save=save)
    knobs = {k: round(v, 2) if isinstance(v, float) else v
             for k, v in spot.values.items()}
    print(f"  worst knobs: {knobs}")
    print(f"  screen leak {spot.screen_leak:.2f}, confirm leak {spot.confirm_leak:.2f} "
          f"(leaks on {spot.leak_share:.0%} of confirm seeds)")
    if spot.saved:
        print(f"  saved: {spot.saved}")

    fixed = copy.deepcopy(spot.scenario)
    fixed.setdefault("sensors", []).append(cfg["fix"]["sensor"])
    print(f"\nFix: {cfg['fix']['note']}")

    # Score the fix on held-out seeds, disjoint from the screen and confirm seeds.
    with tempfile.TemporaryDirectory() as runs:
        before = _score(spot.scenario, holdout, runs)
        after = _score(fixed, holdout, runs)
    b = sum(m["leak_rate"] for m in before.values()) / len(before)
    a = sum(m["leak_rate"] for m in after.values()) / len(after)
    c = compare(before, after, metrics=("leak_rate",))["leak_rate"]
    verdict = "significant" if c["significant"] else "not significant"
    mcnemar = f", exact McNemar p={c['p_mcnemar']:.4f}" if c["p_mcnemar"] is not None else ""
    print(f"  held-out seeds {holdout[0]}..{holdout[-1]} (disjoint from the search)")
    print(f"  leak_rate  before {b:.2f}  ->  after {a:.2f}")
    print(f"  paired before - after = {c['mean']:+.2f} "
          f"[{c['ci_low']:+.2f}, {c['ci_high']:+.2f}] (bootstrap){mcnemar}  {verdict}")

    # Re-search against the fixed defense: is the fix general, or just a patch here?
    print(f"\nRe-searching the fixed defense (budget {cfg['budget']}) ...")
    with tempfile.TemporaryDirectory() as runs:
        again = defense_search(fixed, cfg["knobs"], TeamDefender, {"intruder": intruder},
                               search_seed=cfg["search_seed"], budget=cfg["budget"],
                               screen_seeds=cfg["screen_seeds"], confirm_seeds=confirm,
                               leak_threshold=cfg["leak_threshold"], runs_dir=runs)
    held = again.confirm_leak < cfg["leak_threshold"]
    print(f"  worst confirm leak now {again.confirm_leak:.2f} "
          f"(the search found {spot.confirm_leak:.2f} before the fix)")
    print("  the fix holds against a fresh search" if held else
          "  (!) the search found a new blind spot in the fixed defense")

    closed = a < b and c["significant"]
    print(f"\nPLAN proof: the search found a blind spot (confirm leak "
          f"{spot.confirm_leak:.2f}); the fix closed it on held-out seeds "
          f"({b:.2f} -> {a:.2f}{mcnemar}) and "
          f"{'held' if held else 'did NOT hold'} against a fresh search."
          if closed else
          "\n(!) The fix did not close the leak as expected.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
