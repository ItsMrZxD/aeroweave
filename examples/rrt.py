"""RRT path planning (LaValle 1998) against flying straight at the waypoint.

    python examples/rrt.py [scenario] [--seeds N] [--cheat] [--runs-dir DIR]

Each drone plans once, at the start, from the scenario's obstacles (offline
planning, static world): one tree per leg, a path through all its waypoints in
order, then shortcut smoothing. It follows that path with velocity commands and
replans from where it sees itself if it has not progressed for a while. It does
not avoid other drones.

The planner's randomness comes from the run seed and the drone id, so the same
seed flies the same run again.
"""

import argparse
import math
import random
import sys
import tempfile
from functools import partial

import common  # also puts python/ on the import path

from aeroweave import (DRONE_ACTIVE, OBS_POSITION, Command, DroneController,
                       load_scenario, run)
from go_to_waypoint import GoToWaypoint

STEP = 2.0             # m a tree grows at a time
GOAL_BIAS = 0.1        # share of samples that are the goal itself
MARGIN = 0.5           # m kept from obstacles, on top of the drone's radius
MAX_SAMPLES = 20000    # per leg
SHORTCUTS = 200        # smoothing attempts per leg

CRUISE = 3.0           # m/s along the path
LOOKAHEAD = 1.0        # m: steer at the path point this far ahead
GAIN = 1.5             # 1/s: slows down at the end of the path
STALL_TIME = 5.0       # s without progress before planning again
STALL_DISTANCE = 0.5   # m of path that counts as progress


# ---- Geometry ---------------------------------------------------------------

def _point_segment(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    length = dx * dx + dy * dy
    t = 0.0 if length == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * dx
                                                   + (p[1] - a[1]) * dy) / length))
    return math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy)


def _side(a, b, c):
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])


def _segments(a, b, c, d):
    """Distance between segments ab and cd."""
    if _side(a, b, c) * _side(a, b, d) < 0 and _side(c, d, a) * _side(c, d, b) < 0:
        return 0.0
    return min(_point_segment(a, c, d), _point_segment(b, c, d),
               _point_segment(c, a, b), _point_segment(d, a, b))


def _inside(p, polygon):
    inside = False
    for a, b in zip(polygon, polygon[1:] + polygon[:1]):
        if ((a[1] > p[1]) != (b[1] > p[1])
                and p[0] < a[0] + (p[1] - a[1]) * (b[0] - a[0]) / (b[1] - a[1])):
            inside = not inside
    return inside


def _corners(obstacle):
    if obstacle["type"] == "rect":
        x, y, w, h = (obstacle[k] for k in ("x", "y", "w", "h"))
        return [(x, y), (x + w, y), (x + w, y + h), (x, y + h)]
    return [tuple(p) for p in obstacle["points"]]


class Space:
    """Where a drone may fly: the world, with obstacles and edges grown by `clearance`."""

    def __init__(self, scenario, clearance):
        self.width = scenario["world"]["width"]
        self.height = scenario["world"]["height"]
        self.clearance = clearance
        self.obstacles = []     # (corners, grown bounding box)
        for obstacle in scenario.get("obstacles", []):
            corners = _corners(obstacle)
            xs, ys = [p[0] for p in corners], [p[1] for p in corners]
            self.obstacles.append((corners, (min(xs) - clearance, min(ys) - clearance,
                                             max(xs) + clearance, max(ys) + clearance)))

    def free(self, a, b):
        """Can a drone fly straight from a to b? (free(p, p) asks about a place.)"""
        c = self.clearance
        for x, y in (a, b):
            if not (c <= x <= self.width - c and c <= y <= self.height - c):
                return False
        low_x, high_x = sorted((a[0], b[0]))
        low_y, high_y = sorted((a[1], b[1]))
        for corners, (left, bottom, right, top) in self.obstacles:
            if high_x < left or low_x > right or high_y < bottom or low_y > top:
                continue
            if _inside(a, corners) or _inside(b, corners):
                return False
            if any(_segments(a, b, p, q) < c
                   for p, q in zip(corners, corners[1:] + corners[:1])):
                return False
        return True

    def nearest_free(self, p):
        """p, or a free place close to it (None if there is none within 3 m)."""
        if self.free(p, p):
            return p
        for ring in range(1, 31):
            for k in range(24):
                angle = math.tau * k / 24
                q = (p[0] + 0.1 * ring * math.cos(angle),
                     p[1] + 0.1 * ring * math.sin(angle))
                if self.free(q, q):
                    return q
        return None


# ---- Planning ---------------------------------------------------------------

def rrt(space, start, goal, rng):
    """A free path [start, ..., goal] found with a random tree, or None."""
    if space.free(start, goal):
        return [start, goal]
    nodes, parents = [start], [None]
    for _ in range(MAX_SAMPLES):
        if rng.random() < GOAL_BIAS:
            sample = goal
        else:
            sample = (rng.uniform(0, space.width), rng.uniform(0, space.height))
        distances = [math.dist(node, sample) for node in nodes]
        nearest = distances.index(min(distances))
        near, away = nodes[nearest], distances[nearest]
        if away == 0:
            continue
        reach = min(1.0, STEP / away)
        new = (near[0] + reach * (sample[0] - near[0]),
               near[1] + reach * (sample[1] - near[1]))
        if not space.free(near, new):
            continue
        nodes.append(new)
        parents.append(nearest)
        if math.dist(new, goal) <= STEP and space.free(new, goal):
            path, at = [goal], len(nodes) - 1
            while at is not None:
                path.append(nodes[at])
                at = parents[at]
            return path[::-1]
    return None


def _along(path, lengths, s):
    """(segment index, point) at distance s along a path."""
    i = 0
    while i < len(path) - 2 and lengths[i + 1] < s:
        i += 1
    span = lengths[i + 1] - lengths[i]
    t = 0.0 if span == 0 else max(0.0, min(1.0, (s - lengths[i]) / span))
    a, b = path[i], path[i + 1]
    return i, (a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]))


def _lengths(path):
    """Distance along the path to each of its points."""
    total = [0.0]
    for a, b in zip(path, path[1:]):
        total.append(total[-1] + math.dist(a, b))
    return total


def smooth(space, path, rng):
    """Shorten a path: join random pairs of points on it where the way is free."""
    for _ in range(SHORTCUTS):
        if len(path) < 3:
            break
        lengths = _lengths(path)
        first, second = sorted(rng.uniform(0, lengths[-1]) for _ in range(2))
        i, p = _along(path, lengths, first)
        j, q = _along(path, lengths, second)
        if i < j and space.free(p, q):
            path = path[:i + 1] + [p, q] + path[j + 1:]
    return path


def plan(space, start, goals, rng):
    """One smoothed path from start through the goals in order.

    It ends early at the first goal no path was found to. A start or goal that is
    too close to an obstacle is replaced by a free place next to it.
    """
    path = [start]
    here = space.nearest_free(start)
    if here is None:
        return path
    if here != start:
        path.append(here)       # first get clear of the obstacle
    for goal in goals:
        there = space.nearest_free(goal)
        leg = there and rrt(space, here, there, rng)
        if not leg:
            break
        path += smooth(space, leg, rng)[1:]
        here = there
    return path


# ---- Flying -----------------------------------------------------------------

class Rrt(DroneController):
    """Plans with RRT, follows the path, replans when stuck."""

    def __init__(self, seed=None):
        self.seed = seed        # None: the run's seed from info, if it is there

    def reset(self, drone_id, info):
        seed = info.get("seed", 0) if self.seed is None else self.seed
        self.rng = random.Random(f"{seed}:{drone_id}")
        kind = info["drone_type"]
        self.speed = min(CRUISE, kind.get("max_speed", 10.0))
        self.space = Space(info["scenario"], kind.get("radius", 0.3) + MARGIN)
        self.dt = info["control_dt"]
        self.waypoints = list(info["waypoints"])
        self.next = 0
        self.plans = 0
        self.path = None
        start = next(d for d in info["scenario"]["drones"] if d["id"] == drone_id)
        self._plan((start["x"], start["y"]))

    def _plan(self, start):
        goals = [(x, y) for x, y, _radius in self.waypoints[self.next:]]
        path = plan(self.space, start, goals, self.rng)
        if len(path) < 2:
            path = [start, start]
        self.path, self.lengths = path, _lengths(path)
        self.done = 0.0         # distance along the path already flown
        self.best = 0.0         # ... when progress was last seen
        self.stalled = 0.0      # s since then
        self.plans += 1

    def _progress(self, position):
        """Move self.done to the closest path point a little further on."""
        window = self.done + 2 * LOOKAHEAD
        closest = None
        for i, (a, b) in enumerate(zip(self.path, self.path[1:])):
            low, high = max(self.lengths[i], self.done), min(self.lengths[i + 1], window)
            if high < low:
                continue
            dx, dy = b[0] - a[0], b[1] - a[1]
            span = self.lengths[i + 1] - self.lengths[i]
            s = low
            if span > 0:
                s += ((position[0] - a[0]) * dx + (position[1] - a[1]) * dy) / span \
                    - (low - self.lengths[i])
                s = max(low, min(high, s))
            away = math.dist(position, _along(self.path, self.lengths, s)[1])
            if closest is None or away < closest[0]:
                closest = (away, s)
        if closest:
            self.done = closest[1]

    def step(self, obs):
        if not obs.flags & OBS_POSITION:
            return Command.hold()
        position = (obs.x, obs.y)
        while self.next < len(self.waypoints):
            x, y, radius = self.waypoints[self.next]
            if math.dist(position, (x, y)) > radius:
                break
            self.next += 1
        else:
            return Command.hold()

        self._progress(position)
        if self.done > self.best + STALL_DISTANCE:
            self.best, self.stalled = self.done, 0.0
        else:
            self.stalled += self.dt
            if self.stalled >= STALL_TIME:
                self._plan(position)

        _, target = _along(self.path, self.lengths, self.done + LOOKAHEAD)
        dx, dy = target[0] - obs.x, target[1] - obs.y
        away = math.hypot(dx, dy)
        if away == 0:
            return Command.hold()
        speed = self.speed
        if self.done + LOOKAHEAD >= self.lengths[-1]:
            speed = min(speed, GAIN * away)
        return Command.velocity(speed * dx / away, speed * dy / away)


# ---- The comparison ---------------------------------------------------------

class PathLength:
    """Hook: metres flown by all drones together (true positions, while active)."""

    def reset(self, info):
        self.at = {d["id"]: (d["x"], d["y"]) for d in info["scenario"]["drones"]}
        self.total = 0.0

    def after_step(self, t, truth, events):
        for s in truth:
            if s.drone_id in self.at:
                self.total += math.dist(self.at[s.drone_id], (s.x, s.y))
            if s.status == DRONE_ACTIVE:
                self.at[s.drone_id] = (s.x, s.y)
            else:
                self.at.pop(s.drone_id, None)

    def metrics(self):
        return {"total": self.total}


def compare(scenario, seeds, engine=None, cheat=False, runs_dir="runs"):
    """[(seed, {controller name: metrics})], both controllers on the same seeds."""
    rows = []
    for seed in seeds:
        found = {}
        for name, controller in (("go_to_waypoint", GoToWaypoint),
                                 ("rrt", partial(Rrt, seed=seed))):
            found[name] = run(scenario, controller, seed, engine=engine, cheat=cheat,
                              runs_dir=runs_dir, record_every=10,
                              name=f"{name}-s{seed}", hooks=[PathLength()]).metrics
        rows.append((seed, found))
    return rows


def table(rows):
    names = ("go_to_waypoint", "rrt")

    def cells(m):
        return (f"{m['verdict']:<5} {m['waypoints_reached']:>2}/{m['waypoints_total']:<2} "
                f"{m['collisions']:>5} {m['hooks']['PathLength']['total']:>8.1f}")

    head = f"{'ok':<5} {'wp':<5} {'hits':>5} {'path m':>8}"
    lines = [f"{'':>4} | {names[0]:<26} | {names[1]}",
             f"{'seed':>4} | {head} | {head}"]
    for seed, found in rows:
        lines.append(f"{seed:>4} | " + " | ".join(cells(found[n]) for n in names))
    lines.append("")
    for name in names:
        runs = [found[name] for _seed, found in rows]
        passed = [m for m in runs if m["verdict"] == "pass"]
        reached = sum(m["waypoints_reached"] for m in runs)
        total = sum(m["waypoints_total"] for m in runs)
        path = (f"{sum(m['hooks']['PathLength']['total'] for m in passed) / len(passed):.1f} m"
                if passed else "-")
        lines.append(f"{name:<14}  success {len(passed)}/{len(runs)}, "
                     f"waypoints {reached}/{total}, "
                     f"mean path of successful runs {path}")
    return "\n".join(lines)


def main(argv=None):
    p = argparse.ArgumentParser(description="RRT path planning against flying straight.")
    p.add_argument("scenario", nargs="?",
                   default=str(common.ROOT / "scenarios" / "rrt-forest.json"))
    p.add_argument("--seeds", type=int, default=10, help="run seeds 1..N")
    p.add_argument("--cheat", action="store_true", help="noise-free sensors")
    p.add_argument("--engine", choices=common.ENGINES, default="c")
    p.add_argument("--runs-dir", help="keep the recorded runs here (default: throw away)")
    args = p.parse_args(argv)
    if args.seeds < 1:
        p.error("--seeds must be at least 1")

    def work():
        scenario = load_scenario(args.scenario)
        with tempfile.TemporaryDirectory() as throw_away:
            rows = compare(scenario, range(1, args.seeds + 1),
                           engine=common.make_engine(args.engine), cheat=args.cheat,
                           runs_dir=args.runs_dir or throw_away)
        print(table(rows))
        return 0

    return common.main(work)


if __name__ == "__main__":
    sys.exit(main())
