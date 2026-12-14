"""Straight-line flying against ORCA when two swarms cross, over several seeds.

    python examples/compare_crossing.py [--seeds 1 2 3 4 5] [--engine toy]
"""

import sys

import common  # also puts python/ on the import path

from aeroweave import run
from go_to_waypoint import GoToWaypoint
from orca import Orca

CONTROLLERS = (("go_to_waypoint", GoToWaypoint), ("orca", Orca))
ROW = "{:<16}{:>6}{:>12}{:>13}{:>16}{:>10}"


def compare(scenario, seeds, engine, runs_dir, cheat=False):
    """{controller name: [(seed, metrics), ...]}"""
    return {name: [(seed, run(scenario, controller, seed, engine=engine, cheat=cheat,
                              runs_dir=runs_dir, record_every=5).metrics)
                   for seed in seeds]
            for name, controller in CONTROLLERS}


def _gap(value):
    return "-" if value is None else f"{value:.2f}"


def table(results):
    lines = [ROW.format("controller", "seed", "collisions", "drones lost",
                        "min gap (m)", "time (s)")]
    for name, runs in results.items():
        for seed, m in runs:
            lines.append(ROW.format(name, seed, m["collisions"], m["drones_lost"],
                                    _gap(m["min_separation"]), f"{m['sim_time']:.1f}"))
    lines.append("")
    lines.append("totals (min gap: smallest over all seeds; time: mean)")
    for name, runs in results.items():
        gaps = [m["min_separation"] for _, m in runs if m["min_separation"] is not None]
        lines.append(ROW.format(
            name, "all", sum(m["collisions"] for _, m in runs),
            sum(m["drones_lost"] for _, m in runs), _gap(min(gaps, default=None)),
            f"{sum(m['sim_time'] for _, m in runs) / len(runs):.1f}"))
    return "\n".join(lines)


def main(argv=None):
    parser = common.parser("Compare go_to_waypoint and ORCA.", "swarm-crossing.json")
    parser.add_argument("--seeds", type=int, nargs="+", default=[1, 2, 3, 4, 5])
    args = parser.parse_args(argv)   # --seed is ignored here, see --seeds

    def work():
        results = compare(args.scenario, args.seeds, common.make_engine(args.engine),
                          args.runs_dir, args.cheat)
        print(table(results))
        for name, runs in results.items():
            done = sum(m["waypoints_reached"] for _, m in runs)
            total = sum(m["waypoints_total"] for _, m in runs)
            print(f"{name}: {done} of {total} waypoints reached")
        return 0

    return common.main(work)


if __name__ == "__main__":
    sys.exit(main())
