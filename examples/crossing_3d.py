"""The swarm crossing on model 3: all drones at one height (the flat world) against
the same drones in 4 altitude layers 3 m apart, for naive flying and for ORCA.

    python examples/crossing_3d.py [--seeds 1 2 3 4 5]

Both controllers hold their own height (vz from the barometer; a plain vz = 0 only
holds the climb rate, and ORCA's sudden turns make that drift by metres). ORCA works
per layer: it only sees the neighbours at about its own height (|dz| < 1.5 m), the
way it does in a flat world, so a drone in another layer is no obstacle to it.
"""

import dataclasses
import sys

import common  # also puts python/ on the import path

from aeroweave import Command, load_scenario, run
from go_to_waypoint import GoToWaypoint
from orca import Orca

LAYER_GAP = 1.5     # m: neighbours further apart in height are in another layer
HEIGHT_GAIN = 1.5   # 1/s: climb rate per metre of height error
DEFAULT_START = 5.0  # m, the engine's start_altitude

ROW = "{:<8}{:<8}{:>6}{:>12}{:>13}{:>12}{:>10}"


def own_height(drone_id, info):
    """The height this drone keeps: its first waypoint's z, else its start z."""
    scenario = info["scenario"]
    for w in scenario.get("mission", {}).get("waypoints", []):
        if w["drone"] == drone_id and "z" in w:
            return float(w["z"])
    for d in scenario["drones"]:
        if d["id"] == drone_id:
            return float(d.get("z", scenario.get("start_altitude", DEFAULT_START)))
    raise ValueError(f"no drone {drone_id}")


class HoldsHeight:
    """Mixin: after the 2D controller has chosen, add a vz that keeps the height,
    and show it only the neighbours of its own layer."""

    def reset(self, drone_id, info):
        super().reset(drone_id, info)
        self.height = own_height(drone_id, info)
        self.climb = info["drone_type"].get("max_climb", 3.0)
        self.sink = info["drone_type"].get("max_descent", 2.0)

    def step(self, obs):
        mine = tuple(n for n in obs.neighbours if abs(n.dz) < LAYER_GAP)
        command = super().step(dataclasses.replace(obs, neighbours=mine))
        measured = obs.altitude if obs.has_altitude else obs.z
        vz = max(-self.sink, min(self.climb, HEIGHT_GAIN * (self.height - measured)))
        return Command.velocity(command.a, command.b, vz)


class NaiveHold(HoldsHeight, GoToWaypoint):
    """Straight at the waypoint, holding its height."""


class OrcaHold(HoldsHeight, Orca):
    """ORCA among the neighbours of its own layer, holding its height."""


CONTROLLERS = (("naive", NaiveHold), ("orca", OrcaHold))


def flat_world(scenario):
    """The same crossing with every drone at the engine's start altitude: the drones
    and waypoints lose their z."""
    flat_scenario = load_scenario(scenario)
    flat_scenario["name"] = "crossing-3d-flat"
    for item in flat_scenario["drones"] + flat_scenario["mission"]["waypoints"]:
        item.pop("z", None)
    return flat_scenario


def compare(scenario, seeds, runs_dir):
    """{(world, controller): [(seed, metrics), ...]}"""
    worlds = (("flat", flat_world(scenario)), ("layers", load_scenario(scenario)))
    engine = common.make_engine("c")
    return {(world, name): [(seed, run(content, controller, seed, engine=engine,
                                       runs_dir=runs_dir, record_every=5).metrics)
                            for seed in seeds]
            for world, content in worlds for name, controller in CONTROLLERS}


def _gap(value):
    return "-" if value is None else f"{value:.2f}"


def table(results):
    lines = [ROW.format("world", "ctrl", "seed", "crashes", "drones lost",
                        "min gap (m)", "time (s)")]
    for (world, name), runs in results.items():
        for seed, m in runs:
            lines.append(ROW.format(world, name, seed, m["collisions"], m["drones_lost"],
                                    _gap(m["min_separation"]), f"{m['sim_time']:.1f}"))
    lines += ["", "crashes per controller and world (all seeds)"]
    lines.append(ROW.format("world", "ctrl", "seeds", "crashes", "drones lost",
                            "waypoints", "time (s)"))
    for (world, name), runs in results.items():
        done = sum(m["waypoints_reached"] for _, m in runs)
        total = sum(m["waypoints_total"] for _, m in runs)
        lines.append(ROW.format(
            world, name, len(runs), sum(m["collisions"] for _, m in runs),
            sum(m["drones_lost"] for _, m in runs), f"{done}/{total}",
            f"{sum(m['sim_time'] for _, m in runs) / len(runs):.1f}"))
    return "\n".join(lines)


def main(argv=None):
    parser = common.parser("Flat world against 4 altitude layers.", "3d/crossing-3d.json")
    parser.add_argument("--seeds", type=int, nargs="+", default=[1, 2, 3, 4, 5])
    args = parser.parse_args(argv)   # --seed, --cheat and --engine are ignored here

    def work():
        print(table(compare(args.scenario, args.seeds, args.runs_dir)))
        return 0

    return common.main(work)


if __name__ == "__main__":
    sys.exit(main())
