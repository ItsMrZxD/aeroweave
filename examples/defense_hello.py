"""The first defense scenario (docs/p4-spec.md, P4a): teams, one protected zone, and
the two abstract outcomes.

    python examples/defense_hello.py [--seed N]

Two flights of scenarios/defense/hello.json with the same scripted intruder and the
same passing drone:
  idle       the defender stays where it is: the intruder reaches the zone
  intercept  the defender flies to a point on the intruder's way and tags it

This defender is a fixed script, not a defence system: it has no sensors yet and is
told the point to fly to. Both runs are recorded; open their folders in
viewer/index.html.
"""

import sys

import common  # also puts python/ on the import path

from aeroweave import Passerby, ScriptedPath, StraightApproach, TeamRunner

INTERCEPT = (40.0, 30.0, 7.8)       # on the intruder's straight way to the zone
HOME = (50.0, 15.0, 5.0)            # where the defender starts


def flights(scenario, seed, runs_dir, engine=None):
    """{name: TeamResult}"""
    out = {}
    for name, point in (("idle", HOME), ("intercept", INTERCEPT)):
        runner = TeamRunner({
            "defender": lambda point=point: ScriptedPath([point], speed=8.0),
            "intruder": StraightApproach,
            "traffic": Passerby,
        })
        out[name] = runner.run(scenario, seed, engine=engine, runs_dir=runs_dir,
                               name=f"defense-hello_{name}_s{seed}")
    return out


def report(name, result):
    print(f"-- {name}")
    for e in result.events:
        if e.name == "tag":
            print(f"   {e.time:6.2f} s  EV_TAG: drone {e.drone_id} tagged by defender "
                  f"{e.other_id} at {e.value:.2f} m")
        else:
            print(f"   {e.time:6.2f} s  EV_ZONE_BREACH: drone {e.drone_id} got through")
    traffic = [e for e in result.events if e.drone_id == 2]
    print(f"   got through: {list(result.got_through)}   tagged: {sorted(result.tagged)}"
          f"   events on the traffic drone: {len(traffic)}")
    m = result.run.metrics
    print(f"   collisions: {m['collisions']}   verdict: {result.run.verdict}")
    print(f"   run folder: {result.run.path}")


def main(argv=None):
    args = common.parser("Teams, a protected zone, breach and tag.",
                         "defense/hello.json").parse_args(argv)

    def work():
        engine = common.make_engine(args.engine)
        for name, result in flights(args.scenario, args.seed, args.runs_dir,
                                    engine).items():
            report(name, result)
        return 0

    return common.main(work)


if __name__ == "__main__":
    sys.exit(main())
