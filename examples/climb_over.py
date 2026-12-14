"""A low wall between a drone and its goal: go round it at a fixed height, or climb
over it and land at the goal. Model 3.

    python examples/climb_over.py [--seeds 1 2 3 4 5]

Three flights on scenarios/3d/wall-hop.json:
  straight   GoToWaypoint on the scenario as it is: it flies into the wall
  round      GoToWaypoint, one extra waypoint past the wall's end, same height
  climb over ClimbOver: climb to wall top + 2 m, cross, descend, land at the goal
"""

import math
import sys

import common  # also puts python/ on the import path

from aeroweave import OBS_POSITION, Command, DroneController, load_scenario, run
from go_to_waypoint import GoToWaypoint

CLEARANCE = 2.0         # m above the wall top that ClimbOver cruises
GAIN = 1.0              # 1/s: horizontal speed per metre of distance
HEIGHT_GAIN = 1.5       # 1/s: climb rate per metre of height error
SINK_SHARE = 0.9        # of the engine's max_descent: the most it descends at
SOFT = 0.6              # m/s: it never descends faster than this plus 1 m/s per metre
                        # of height, so it touches down at a speed far below crash_speed
PAST = 1.0              # m: beyond the wall's far side before the descent starts
DETOUR = 2.5            # m: the round flight's extra waypoint, past the wall's end

ROW = "{:<12}{:>8}{:>11}{:>13}{:>8}{:>12}{:>14}"


def _box(shape):
    """(x0, y0, x1, y1) of an obstacle's footprint."""
    if shape["type"] == "rect":
        return (shape["x"], shape["y"], shape["x"] + shape["w"], shape["y"] + shape["h"])
    xs, ys = [p[0] for p in shape["points"]], [p[1] for p in shape["points"]]
    return (min(xs), min(ys), max(xs), max(ys))


def _hits(start, goal, box):
    """True if the segment start-goal crosses the box (slab method)."""
    low, high = 0.0, 1.0
    for a, b, lo, hi in ((start[0], goal[0], box[0], box[2]),
                         (start[1], goal[1], box[1], box[3])):
        d = b - a
        if abs(d) < 1e-12:
            if not lo <= a <= hi:
                return False
            continue
        t0, t1 = sorted(((lo - a) / d, (hi - a) / d))
        low, high = max(low, t0), min(high, t1)
    return low <= high


class ClimbOver(DroneController):
    """Fly over what is lower than the world is high, between start and goal.

    Climbs to the highest crossed obstacle top + CLEARANCE while it approaches (it
    waits in front of the wall if it is not high enough in time), crosses at that
    height, descends once past, and lands at the last waypoint (its z, default the
    ground). Obstacles as tall as the world cannot be climbed and are not looked at.
    """

    def reset(self, drone_id, info):
        scenario, kind = info["scenario"], info["drone_type"]
        mine = [w for w in scenario["mission"]["waypoints"] if w["drone"] == drone_id]
        goal = mine[-1]
        start = next(d for d in scenario["drones"] if d["id"] == drone_id)
        self.goal = (goal["x"], goal["y"])
        self.ground = goal.get("z", 0.0)
        self.radius = kind.get("radius", 0.3)
        self.max_speed = kind.get("max_speed", 10.0)
        self.climb = kind.get("max_climb", 3.0)
        self.sink = SINK_SHARE * kind.get("max_descent", 2.0)
        ceiling = scenario["world"].get("ceiling", 50.0)
        route = ((start["x"], start["y"]), self.goal)
        crossed = [(_box(s), s["z1"]) for s in scenario.get("obstacles", [])
                   if s.get("z1", ceiling) < ceiling and _hits(*route, _box(s))]
        top = max((z1 for _box_, z1 in crossed), default=0.0)
        self.cruise = top + CLEARANCE
        self.safe = top + self.radius + 0.5      # high enough to be over the wall
        # The wall as a stretch of the route: s runs from the start towards the goal.
        length = math.dist(*route) or 1.0
        self.ux, self.uy = ((self.goal[0] - route[0][0]) / length,
                            (self.goal[1] - route[0][1]) / length)
        self.origin = route[0]
        spans = [self._project(x, y) for (box, _z1) in crossed
                 for x, y in ((box[0], box[1]), (box[2], box[1]),
                              (box[0], box[3]), (box[2], box[3]))]
        self.near = min(spans, default=math.inf) - self.radius
        self.far = max(spans, default=-math.inf) + self.radius + PAST

    def _project(self, x, y):
        return (x - self.origin[0]) * self.ux + (y - self.origin[1]) * self.uy

    def step(self, obs):
        if not obs.flags & OBS_POSITION:
            return Command.hold()
        height = obs.altitude if obs.has_altitude else obs.z
        along = self._project(obs.x, obs.y)
        gx, gy = self.goal[0] - obs.x, self.goal[1] - obs.y
        distance = math.hypot(gx, gy)
        speed = min(self.max_speed, GAIN * distance)

        if along < self.far:
            target = self.cruise                 # approach and cross the wall
            if height < self.safe:               # not yet over it: do not arrive low
                wait = (self.safe - height) / self.climb
                speed = min(speed, max(0.0, (self.near - along) / wait))
        else:
            target = self.ground - 0.5           # past it: down and land
            above = height - self.ground
            if above > 1.0:                      # do not get to the goal still high
                speed = min(speed, max(0.5, distance / (above / (0.8 * self.sink))))
        sink = min(self.sink, SOFT + max(height - self.ground, 0.0))
        vz = max(-sink, min(self.climb, HEIGHT_GAIN * (target - height)))
        scale = speed / distance if distance > 1e-9 else 0.0
        return Command.velocity(gx * scale, gy * scale, vz)


def round_scenario(scenario):
    """The wall-hop scenario for a drone that stays low: a waypoint past the wall's
    end, then the goal, both on the ground plan (no z)."""
    patched = load_scenario(scenario)
    wall = max(patched["obstacles"], key=lambda s: _box(s)[3] - _box(s)[1])
    x0, _y0, x1, y1 = _box(wall)
    goal = patched["mission"]["waypoints"][-1]
    via = {"drone": goal["drone"], "x": (x0 + x1) / 2, "y": y1 + DETOUR, "radius": 1.5}
    patched["mission"]["waypoints"] = [via, {k: v for k, v in goal.items() if k != "z"}]
    patched["name"] = "wall-hop-round"
    return patched


def flights(scenario, seeds, runs_dir):
    """{name: [(seed, RunResult), ...]}"""
    engine = common.make_engine("c")
    plan = (("straight", scenario, GoToWaypoint),
            ("round", round_scenario(scenario), GoToWaypoint),
            ("climb over", scenario, ClimbOver))
    return {name: [(seed, run(content, controller, seed, engine=engine,
                              runs_dir=runs_dir, record_every=5))
                   for seed in seeds]
            for name, content, controller in plan}


def _arrival(result):
    """When the last waypoint was reached, or None."""
    m = result.metrics
    done = m["waypoints_reached"] == m["waypoints_total"]
    return m["waypoint_times"][-1] if done and m["waypoint_times"] else None


def _cell(value, spec):
    return "-" if value is None else format(value, spec)


def table(results):
    lines = [ROW.format("flight", "seed", "arrival s", "energy used", "ground", "other hits",
                        "end")]
    for name, runs in results.items():
        for seed, result in runs:
            m = result.metrics
            lines.append(ROW.format(
                name, seed, _cell(_arrival(result), ".2f"),
                _cell(m["battery_used"], ".4f"), m["ground_crashes"],
                m["collisions"] - m["ground_crashes"], m["end_reason"]))
    lines += ["", "means over the seeds that arrived (energy: share of the battery)"]
    lines.append(ROW.format("flight", "arrived", "arrival s", "energy used", "ground",
                            "other hits", ""))
    for name, runs in results.items():
        got = [(_arrival(r), r.metrics["battery_used"]) for _s, r in runs
               if _arrival(r) is not None]
        crashes = sum(r.metrics["ground_crashes"] for _s, r in runs)
        walls = sum(r.metrics["collisions"] - r.metrics["ground_crashes"] for _s, r in runs)
        lines.append(ROW.format(
            name, f"{len(got)}/{len(runs)}",
            _cell(sum(t for t, _e in got) / len(got) if got else None, ".2f"),
            _cell(sum(e for _t, e in got) / len(got) if got else None, ".4f"),
            crashes, walls, ""))
    return "\n".join(lines)


def main(argv=None):
    parser = common.parser("Go round a wall, or climb over it.", "3d/wall-hop.json")
    parser.add_argument("--seeds", type=int, nargs="+", default=[1, 2, 3, 4, 5])
    args = parser.parse_args(argv)   # --seed, --cheat and --engine are ignored here

    def work():
        print(table(flights(args.scenario, args.seeds, args.runs_dir)))
        return 0

    return common.main(work)


if __name__ == "__main__":
    sys.exit(main())
