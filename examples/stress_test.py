"""What do hard conditions do to ORCA? swarm-crossing, one condition at a time.

    python examples/stress_test.py [--seeds 1 2 3 4 5] [--cheat]

ORCA flies on its own neighbour sensor and never uses the radio, so radio loss
cannot touch it. To show what a bad radio does, a second controller (RadioOrca)
runs the same crossing knowing the others only from the position reports they
broadcast.

(The toy engine ignores all of these conditions: use the C engine.)
"""

import copy
import math
import sys
from dataclasses import replace

import common  # also puts python/ on the import path

from aeroweave import Command, Neighbour, load_scenario, run
from orca import Orca

WIND = {"steady": [6.0, -4.0], "gust_strength": 3.0, "gust_time": 2.0}
GPS = {"position_drift": 1.5, "position_drift_time": 20.0}
MISS = {"neighbour_miss": 0.3}
RADIO_LOSS = 0.7

REPORT_EVERY = 5     # control steps between a drone's reports (10 Hz)
REPORT_LIFE = 1.0    # s a report stays in use
REPORT_RANGE = 8.0   # m: further drones are ignored, like the neighbour sensor
RADIO_RANGE = 20.0   # m
REPORT_MARGIN = 0.5  # m of extra room: a report carries two GPS errors, not one


class RadioOrca(Orca):
    """ORCA that learns where the others are from their radio reports."""

    def reset(self, drone_id, info):
        super().reset(drone_id, info)
        self.combined_radius += REPORT_MARGIN
        self.reports = {}        # drone id -> ([x, y, vx, vy], age in s)
        self.count = drone_id    # so drones do not all report on the same step

    def step(self, obs):
        self.reports = {i: (data, age + self.dt)
                        for i, (data, age) in self.reports.items()
                        if age + self.dt <= REPORT_LIFE}
        for message in obs.messages:
            self.reports[message.from_id] = (message.data, 0.0)
        near = []
        for i, ((x, y, vx, vy), age) in sorted(self.reports.items()):
            # Carry the report forward to now.
            dx, dy = x + vx * age - obs.x, y + vy * age - obs.y
            if math.hypot(dx, dy) <= REPORT_RANGE:
                near.append(Neighbour(i, dx, dy, vx - obs.vx, vy - obs.vy, 0.0))
        command = super().step(replace(obs, neighbours=tuple(near)))
        self.count += 1
        if self.count % REPORT_EVERY:
            return command
        report = [round(v, 2) for v in (obs.x, obs.y, obs.vx, obs.vy)]
        return Command(command.kind, command.a, command.b, [(-1, report)])


def conditions(base):
    """[(name, controller, scenario)] to compare."""
    def changed(wind=False, gps=False, miss=False, radio=False, loss=False):
        scenario = copy.deepcopy(base)
        kind = scenario["drone_types"]["quad"]
        if wind:
            scenario["wind"] = dict(WIND)
        if gps:
            kind["sensors"].update(GPS)
        if miss:
            kind["sensors"].update(MISS)
        if radio or loss:
            kind["radio"] = {"range": RADIO_RANGE, "loss": RADIO_LOSS if loss else 0.0}
        return scenario

    return [
        ("nothing", Orca, changed()),
        ("wind", Orca, changed(wind=True)),
        ("GPS drift", Orca, changed(gps=True)),
        ("neighbour miss 30%", Orca, changed(miss=True)),
        (f"radio loss {RADIO_LOSS:.0%}", Orca, changed(loss=True)),
        ("all together", Orca, changed(wind=True, gps=True, miss=True, loss=True)),
        ("nothing", RadioOrca, changed(radio=True)),
        (f"radio loss {RADIO_LOSS:.0%}", RadioOrca, changed(loss=True)),
    ]


def stress(base, seeds, engine, runs_dir, cheat=False):
    """[(name, controller name, [metrics per seed])]"""
    return [(name, controller.__name__,
             [run(scenario, controller, seed, engine=engine, cheat=cheat,
                  runs_dir=runs_dir, record_every=50).metrics for seed in seeds])
            for name, controller, scenario in conditions(base)]


ROW = "{:<20}{:>11}{:>12}{:>11}{:>14}{:>10}"


def table(results):
    lines = [ROW.format("condition", "collisions", "drones lost", "goals",
                        "min gap (m)", "time (s)")]
    shown = None
    for name, controller, runs in results:
        if controller != shown:
            shown = controller
            lines.append(f"-- {controller}")
        gaps = [m["min_separation"] for m in runs if m["min_separation"] is not None]
        reached = sum(m["waypoints_reached"] for m in runs)
        total = sum(m["waypoints_total"] for m in runs)
        lines.append(ROW.format(
            name, sum(m["collisions"] for m in runs),
            sum(m["drones_lost"] for m in runs), f"{reached}/{total}",
            "-" if not gaps else f"{min(gaps):.2f}",
            f"{sum(m['sim_time'] for m in runs) / len(runs):.1f}"))
    return "\n".join(lines)


def main(argv=None):
    parser = common.parser("ORCA under hard conditions.", "swarm-crossing.json")
    parser.add_argument("--seeds", type=int, nargs="+", default=[1, 2, 3, 4, 5])
    args = parser.parse_args(argv)   # --seed is ignored here, see --seeds

    def work():
        if args.engine == "toy":
            print("error: the toy engine ignores these conditions, use --engine c",
                  file=sys.stderr)
            return 2
        results = stress(load_scenario(args.scenario), args.seeds,
                         common.make_engine(args.engine), args.runs_dir, args.cheat)
        print(f"totals over seeds {' '.join(map(str, args.seeds))} "
              "(min gap: smallest over all seeds; time: mean)")
        print(table(results))
        print("(Orca never uses the radio, so radio loss cannot change its rows.)")
        return 0

    return common.main(work)


if __name__ == "__main__":
    sys.exit(main())
