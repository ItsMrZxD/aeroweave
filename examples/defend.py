"""The built-in defender in action (docs/p4d-spec.md, P4d).

    python examples/defend.py [--seed N]

Runs three fictional defense scenarios and prints, for each, whether any intruder
got through, which intruders were tagged and by which responder, and how many
responders did the tagging:
  single         one intruder, one responder -> tagged before the zone
  among-traffic  an intruder and a harmless passer-by -> intruder tagged, traffic left be
  two-intruders  two intruders, two responders -> one each
All abstract: a "tag" is only closeness. Run folders are written for the viewer.
"""

import argparse
import sys

import common  # also puts python/ on the import path

from aeroweave import ScriptedPath, StraightApproach, TeamDefender, TeamRunner


def intruder():
    return StraightApproach(speed=5.0)


def traffic():
    # Harmless: up the far edge, well clear of the zone.
    return ScriptedPath(points=[(10, 50, 10.0)], speed=5.0)


FOLDER = common.ROOT / "scenarios" / "defense"
SCENES = (
    ("single", FOLDER / "single.json", {"intruder": intruder}),
    ("among-traffic", FOLDER / "among-traffic.json",
     {"intruder": intruder, "traffic": traffic}),
    ("two-intruders", FOLDER / "two-intruders.json", {"intruder": intruder}),
)


def defend(scenario, controllers, seed=0, runs_dir=common.ROOT / "runs"):
    """Run one defense scenario with the built-in defender. -> (TeamDefender, TeamResult)."""
    defender = TeamDefender()
    result = TeamRunner({"defender": defender.factory, **controllers}).run(
        scenario, seed=seed, hooks=[defender], runs_dir=runs_dir)
    return defender, result


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--seed", type=int, default=0)
    seed = p.parse_args(argv).seed
    for name, scenario, controllers in SCENES:
        d, r = defend(scenario, controllers, seed)
        responders = len(set(r.tagged.values()))
        leak = list(r.got_through)
        print(f"{name:14s} got_through={leak} tagged={r.tagged} "
              f"responders_used={responders} folder={r.run.path}")
    return 0


if __name__ == "__main__":
    sys.exit(common.main(main))
