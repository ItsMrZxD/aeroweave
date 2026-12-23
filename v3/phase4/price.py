"""What the shield costs, the Phase 0 one against the new one (marks f to i), and what is
only reported: computing time per step and how often drones block each other for good.

Braking: where the first command is replaced when flying at 5.65 m/s straight at a wall
(distance from the drone's centre to the wall). Speed: the fastest it gets in 16
directions. Room: a corridor. Trips: a field of obstacles with a controller that plans
a path and slows for what is ahead, with and without the shield.

Everything but the computing times is the same for the same seed.
"""

import argparse
import heapq
import importlib.util
import json
import math
import multiprocessing
import random
import sys
import time
from dataclasses import replace

from attack import Sensor
from conformance import OUTPUT
from shield import CERTIFICATE, HERE, Rule, Shield, read_certificate  # also sets sys.path
import space
from aeroweave import Command, DroneController
from aeroweave.cengine import CEngine
from aeroweave.types import EV_COLLISION

SPEED = 5.65                # m/s, the Phase 0 limit per axis
TRIPS, JAMS = 100, 40       # default numbers of fields and of crossing runs
RADIUS = 0.3


def phase0():
    """The Phase 0 shield module, without letting its checker replace ours."""
    folder = HERE.parent / "phase0" / "proof"
    path, checker = list(sys.path), sys.modules.pop("checker", None)
    try:
        sys.path.insert(0, str(folder))
        spec = importlib.util.spec_from_file_location("phase0_shield", folder / "shield.py")
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
    finally:
        sys.path[:] = path
        if checker is not None:
            sys.modules["checker"] = checker
        else:
            sys.modules.pop("checker", None)
    return module


class Ask(DroneController):
    """Always the same velocity."""

    def __init__(self, vx, vy):
        self.command = (vx, vy)

    def step(self, obs):
        return Command.velocity(*self.command)


def world_of(width, height, starts, polygons=()):
    rule = Rule(read_certificate())
    kind = {"radius": RADIUS, "max_speed": rule.V, "max_accel": rule.A,
            "response_time": rule.tau, "drag": rule.d,
            "sensors": {"position_noise": 0, "velocity_noise": 0, "heading_noise": 0}}
    scenario = {"format": 1, "name": "price", "model": 2, "control_hz": 50,
                "world": {"width": width, "height": height}, "time_limit": 100000,
                "drone_types": {"q": kind},
                "obstacles": [{"type": "polygon", "points": p} for p in polygons],
                "drones": [{"id": i, "type": "q", "x": x, "y": y}
                           for i, (x, y) in enumerate(starts)]}
    info = {"drone_type": kind, "scenario": scenario, "control_dt": rule.step_time}
    return scenario, info


def first_braking(certificate, error):
    """(distance to the wall, speed then, closest it came), old and new shield."""
    rule = Rule(certificate)
    out = {}
    old = phase0()
    for name in ("phase0", "new"):
        scenario, info = world_of(64, 64, [(5.0, 32.0)])
        if name == "new":
            shield = Shield(lambda: Ask(SPEED, 0.0),
                            space.Book(space.Walls((0, 0, 64, 64))), certificate)
        else:       # its fence bounds the centre: keep the body's room
            shield = old.Shield(lambda: Ask(SPEED, 0.0), fence=(0.3, 0.3, 63.7, 63.7))
        shield.reset(0, info)
        sensor = Sensor("exact" if error == "pessimistic" else error, random.Random(0),
                        rule.E, rule.Ev)
        first, closest = None, math.inf
        with CEngine().create(scenario) as world:
            for _ in range(1000):
                before = world.truth()[0]
                obs = world.observations()[0]
                if error == "pessimistic":      # the reading is nearer the wall
                    obs = replace(obs, x=obs.x + rule.E * (1 - 1e-9))
                command = shield.step(sensor.read(obs, (1.0, 0.0)))
                replaced = shield.first if name == "new" else (
                    True if shield.braked[-1] else None)
                if replaced is not None and first is None:
                    first = (64.0 - before.x, before.vx)
                world.step({0: command})
                closest = min(closest, 64.0 - world.truth()[0].x)
        out[name] = {"first_braking": first[0], "speed_then": first[1], "closest": closest}
    return out


def top_speeds(certificate):
    """{direction in degrees: fastest true speed in 4 s of asking for 10 m/s}."""
    out = {}
    for k in range(16):
        angle = 2.0 * math.pi * k / 16
        scenario, info = world_of(120, 120, [(60.0, 60.0)])
        shield = Shield(lambda: Ask(10.0 * math.cos(angle), 10.0 * math.sin(angle)),
                        space.Book(space.Walls((0, 0, 120, 120))), certificate)
        shield.reset(0, info)
        fastest = 0.0
        with CEngine().create(scenario) as world:
            for _ in range(200):
                world.step({0: shield.step(world.observations()[0])})
                s = world.truth()[0]
                fastest = max(fastest, math.hypot(s.vx, s.vy))
        out[str(22.5 * k)] = fastest
    return out


class Along(DroneController):
    """Flies east along the middle of a corridor."""

    def __init__(self, middle):
        self.middle = middle

    def step(self, obs):
        return Command.velocity(7.0, 1.0 * (self.middle - obs.y))


def corridor(certificate, width, error, seed):
    """True if it flies 50 m of a corridor of this width, without touch or alarm."""
    rule = Rule(certificate)
    scenario, info = world_of(60, width, [(3.0, width / 2)])
    shield = Shield(lambda: Along(width / 2),
                    space.Book(space.Walls((0, 0, 60, width))), certificate)
    shield.reset(0, info)
    sensor = Sensor(error, random.Random(f"corridor/{seed}/{width}/{error}"), rule.E, rule.Ev)
    with CEngine().create(scenario, seed=seed) as world:
        for step in range(3000):
            obs = world.observations()[0]
            way = (0.0, 1.0 if world.truth()[0].y > width / 2 else -1.0)
            world.step({0: shield.step(sensor.read(obs, way))})
            if shield.alarm or any(e.type == EV_COLLISION for e in world.events()):
                return {"flew": False, "why": shield.alarm or "touch", "time": None}
            if world.truth()[0].x > 53.0:
                return {"flew": True, "why": "", "time": (step + 1) * rule.step_time}
    return {"flew": False, "why": "did not get there", "time": None}


# ---- trips through obstacles

FIELD, CELL = 60.0, 0.5


def field(seed):
    """Obstacles that leave ways of at least 4 m, a start and a goal."""
    rng = random.Random(f"field/{seed}")
    placed, polygons = [], []
    for _ in range(600):
        if len(polygons) >= 30:
            break
        x, y, r = rng.uniform(4, FIELD - 4), rng.uniform(4, FIELD - 4), rng.uniform(1, 2.5)
        if (math.hypot(x - 4, y - 4) < r + 4 or math.hypot(x - 56, y - 56) < r + 4
                or any(math.hypot(x - a, y - b) < r + s + 4.0 for a, b, s in placed)):
            continue
        k, turn = rng.randint(3, 7), rng.uniform(0.0, 2.0 * math.pi)
        polygons.append([[x + r * math.cos(turn + 2 * math.pi * j / k),
                          y + r * math.sin(turn + 2 * math.pi * j / k)] for j in range(k)])
        placed.append((x, y, r))
    return polygons


def clearances(polygons):
    """Distance from each grid point to the nearest wall."""
    walls = space.Walls((0, 0, FIELD, FIELD), polygons)
    count = int(FIELD / CELL) + 1
    return [[walls.distance(i * CELL, j * CELL)[0] for j in range(count)]
            for i in range(count)]


def look(grid, x, y):
    i, j = int(round(x / CELL)), int(round(y / CELL))
    if 0 <= i < len(grid) and 0 <= j < len(grid):
        return grid[i][j]
    return 0.0


def path(grid, start, goal, keep):
    """A* over grid points at least keep from every wall, cheaper in the open."""
    a, b = (tuple(int(round(v / CELL)) for v in p) for p in (start, goal))
    came, cost = {a: None}, {a: 0.0}
    queue = [(0.0, a)]
    while queue:
        _, at = heapq.heappop(queue)
        if at == b:
            points = []
            while at:
                points.append((at[0] * CELL, at[1] * CELL))
                at = came[at]
            return points[::-1]
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                to = at[0] + di, at[1] + dj
                if not (di or dj) or not (0 <= to[0] < len(grid) and 0 <= to[1] < len(grid)):
                    continue
                room = grid[to[0]][to[1]]
                if room < keep:
                    continue
                total = cost[at] + math.hypot(di, dj) * (1.0 + max(0.0, 3.0 - room))
                if total < cost.get(to, math.inf):
                    cost[to], came[to] = total, at
                    heapq.heappush(queue, (total + math.dist(to, b), to))
    return None


class Sensible(DroneController):
    """Follows a planned path and only goes as fast as it can stop before what is in
    the way of the direction it is heading."""

    def __init__(self, grid, points, goal):
        self.grid, self.points, self.goal = grid, points, goal
        self.at = 0

    def step(self, obs):
        points = self.points
        ahead = range(self.at, min(self.at + 20, len(points)))
        self.at = min(ahead, key=lambda k: math.dist(points[k], (obs.x, obs.y)))
        aim = points[min(self.at + 5, len(points) - 1)]
        dx, dy = space.towards((obs.x, obs.y), aim)
        free = 0.0
        while free < 14.0 and look(self.grid, obs.x + dx * (free + 0.5),
                                   obs.y + dy * (free + 0.5)) > 1.2:
            free += 0.5
        left = math.dist((obs.x, obs.y), self.goal)
        speed = min(7.0, 1.0 + math.sqrt(2.0 * 2.5 * free), math.sqrt(2.0 * 2.0 * left))
        return Command.velocity(speed * dx, speed * dy)


def trip(job):
    """One field: (time without the shield, time with it, step times in ms)."""
    seed, certificate = job
    rule = Rule(certificate)
    polygons = field(seed)
    grid = clearances(polygons)
    start, goal = (4.0, 4.0), (56.0, 56.0)
    points = path(grid, start, goal, 1.8) or path(grid, start, goal, 1.3)
    out = {"seed": seed}
    spent = []
    for name in ("bare", "shield"):
        scenario, info = world_of(FIELD, FIELD, [start], polygons)
        controller = Sensible(grid, points, goal)
        if name == "shield":
            controller = Shield(lambda c=controller: c,
                                space.Book(space.Walls((0, 0, FIELD, FIELD), polygons)),
                                certificate)
            controller.reset(0, info)
        sensor = Sensor("random", random.Random(f"trip/{seed}"), rule.E, rule.Ev)
        result = {"time": None, "touched": False, "alarm": None}
        with CEngine().create(scenario, seed=seed) as world:
            for step in range(3000):
                obs = sensor.read(world.observations()[0], (1.0, 0.0))
                began = time.perf_counter()
                command = controller.step(obs)
                if name == "shield":
                    spent.append(1000.0 * (time.perf_counter() - began))
                world.step({0: command})
                s = world.truth()[0]
                if any(e.type == EV_COLLISION for e in world.events()):
                    result["touched"] = True
                    break
                if math.dist((s.x, s.y), goal) < 2.0:
                    result["time"] = (step + 1) * rule.step_time
                    break
        if name == "shield":
            result["alarm"] = controller.alarm
        out[name] = result
    out["spent"] = spent
    return out


# ---- drones that block each other


class Crossing(DroneController):
    """Straight to the goal; with keep_right it also goes round others to the right."""

    def __init__(self, goal, keep_right):
        self.goal, self.keep_right = goal, keep_right
        self.near = []

    def step(self, obs):
        left = math.dist((obs.x, obs.y), self.goal)
        dx, dy = space.towards((obs.x, obs.y), self.goal)
        speed = min(5.0, math.sqrt(2.0 * 2.0 * left))
        vx, vy = speed * dx, speed * dy
        if self.keep_right and left > 2.0:
            for n in obs.neighbours:
                far = math.hypot(n.dx, n.dy)
                if far < 7.0 and n.dx * dx + n.dy * dy > 0.0:
                    push = 4.0 * (7.0 - far) / 7.0
                    vx += push * (dy - n.dx / far)
                    vy += push * (-dx - n.dy / far)
        return Command.velocity(vx, vy)


def jam(job):
    """Drones on a circle swap places. Blocked for good: not there, and it moved less
    than 0.5 m in the last 15 s of 60."""
    seed, count, keep_right, certificate = job
    rule = Rule(certificate)
    rng = random.Random(f"jam/{seed}")
    turn = rng.uniform(0.0, 2.0 * math.pi)
    starts, goals = [], []
    for i in range(count):
        a = turn + 2.0 * math.pi * i / count + rng.uniform(-0.05, 0.05)
        starts.append((25.0 + 18.0 * math.cos(a), 25.0 + 18.0 * math.sin(a)))
        goals.append((25.0 - 18.0 * math.cos(a), 25.0 - 18.0 * math.sin(a)))
    scenario, info = world_of(50, 50, starts)
    scenario["drone_types"]["q"]["sensors"].update(neighbour_range=8.0, neighbour_noise=0)
    book = space.Book(space.Walls((0, 0, 50, 50)))
    shields = []
    for i in range(count):
        shield = Shield(lambda i=i: Crossing(goals[i], keep_right), book, certificate)
        shield.reset(i, info)
        shields.append(shield)
    sensors = [Sensor("random", random.Random(f"jam/{seed}/{i}"), rule.E, rule.Ev)
               for i in range(count)]
    arrived, spent, later = [False] * count, [], None
    touched = False
    with CEngine().create(scenario, seed=seed) as world:
        for step in range(3000):
            observed = world.observations()
            sent = {}
            for i in range(count):
                began = time.perf_counter()
                sent[i] = shields[i].step(sensors[i].read(observed[i], (1.0, 0.0)))
                spent.append(1000.0 * (time.perf_counter() - began))
            world.step(sent)
            states = world.truth()
            touched = touched or any(e.type == EV_COLLISION for e in world.events())
            for i, s in enumerate(states):
                arrived[i] = arrived[i] or math.dist((s.x, s.y), goals[i]) < 2.0
            if step == 2250:
                later = [(s.x, s.y) for s in states]
            if all(arrived):
                break
    blocked = 0 if all(arrived) else sum(
        not arrived[i] and math.dist(later[i], (states[i].x, states[i].y)) < 0.5
        for i in range(count))
    return {"count": count, "keep_right": keep_right, "arrived": sum(arrived),
            "blocked": blocked, "touched": touched, "spent": spent}


def spread(times):
    times = sorted(times)
    return {"mean": sum(times) / len(times), "median": times[len(times) // 2],
            "95th": times[int(0.95 * len(times))], "max": times[-1], "steps": len(times)}


def median(values):
    values = sorted(values)
    half = len(values) // 2
    return values[half] if len(values) % 2 else 0.5 * (values[half - 1] + values[half])


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--size", type=float, default=1.0,
                    help=f"share of the {TRIPS} trips and {JAMS} crossing runs")
    ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--certificate", default=str(CERTIFICATE))
    args = ap.parse_args()
    certificate = read_certificate(args.certificate)
    began = time.time()

    braking = {e: first_braking(certificate, e)
               for e in ("exact", "optimistic", "pessimistic")}
    print(f"first braking at {SPEED} m/s, straight at a wall (centre to wall):")
    for error, both in braking.items():
        print(f"  {error:<12}" + "   ".join(
            f"{name} {row['first_braking']:.2f} m (came to {row['closest']:.2f} m)"
            for name, row in both.items()))
    speeds = top_speeds(certificate)
    print(f"top speed: slowest direction {min(speeds.values()):.3f}, axis "
          f"{speeds['0.0']:.3f}, diagonal {speeds['45.0']:.3f} m/s (Phase 0: {SPEED} per axis)")

    errors = ("exact", "constant", "random", "optimistic")
    rooms = {str(w): {e: corridor(certificate, w, e, args.seed) for e in errors}
             for w in (6.0, 5.0, 4.5, 4.0, 3.5, 3.0, 2.6)}
    print("corridor of 50 m, flown with each kind of reading error:")
    for width, row in rooms.items():
        print(f"  {width:>4} m  " + "  ".join(
            f"{e} " + (f"{r['time']:.1f} s" if r["flew"] else f"NO ({r['why']})")
            for e, r in row.items()))

    jobs = max(1, min(args.jobs, 4))
    fields = max(1, round(TRIPS * args.size))
    crossings = max(3, round(JAMS * args.size))
    with multiprocessing.Pool(jobs) as pool:
        trips = pool.map(trip, [(args.seed * 1000 + k, certificate) for k in range(fields)],
                         chunksize=1)
        jams = pool.map(jam, [(args.seed * 1000 + k, (4, 8, 12)[k % 3], keep, certificate)
                              for keep in (False, True) for k in range(crossings)],
                        chunksize=1)

    both = [t for t in trips if not t["bare"]["touched"] and t["bare"]["time"]]
    bare = median([t["bare"]["time"] for t in both])
    shielded = median([t["shield"]["time"] or math.inf for t in both])
    lost = sum(t["shield"]["time"] is None for t in both)
    print(f"trips: {fields} fields, unshielded touched in "
          f"{sum(t['bare']['touched'] for t in trips)}, shielded touched in "
          f"{sum(t['shield']['touched'] for t in trips)}, shielded did not arrive in {lost}")
    print(f"  median {shielded:.2f} s against {bare:.2f} s: {shielded / bare:.3f} times "
          f"(over the {len(both)} fields the unshielded one finished)")

    print("crossing circles, blocked for good:")
    blocked = {}
    for keep in (False, True):
        for count in (4, 8, 12):
            rows = [j for j in jams if j["keep_right"] == keep and j["count"] == count]
            if rows:
                name = f"{count} drones, " + ("keeping right" if keep else "straight")
                blocked[name] = {
                    "runs": len(rows), "runs_blocked": sum(r["blocked"] > 0 for r in rows),
                    "arrived": sum(r["arrived"] for r in rows) / (count * len(rows)),
                    "touched": sum(r["touched"] for r in rows)}
                b = blocked[name]
                print(f"  {name:<26}{b['runs_blocked']} of {b['runs']} runs, "
                      f"{100 * b['arrived']:.0f} % arrived, {b['touched']} with a touch")

    computing = {"one drone, obstacles (ms)": spread(sum((t["spent"] for t in trips), [])),
                 "crossing circles (ms)": spread(sum((j["spent"] for j in jams), []))}
    for name, s in computing.items():
        print(f"time per shield step, {name}: median {s['median']:.3f}, 95th {s['95th']:.3f}, "
              f"max {s['max']:.2f}")

    verdicts = {
        "f braking within 6 m": all(braking[e]["new"]["first_braking"] <= 6.0
                                    for e in ("exact", "optimistic")),
        "g 7.5 m/s every way": min(speeds.values()) >= 7.5,
        "h 5 m corridor": all(r["flew"] for r in rooms["5.0"].values()),
        "i trips within 1.3": shielded <= 1.3 * bare
        and not any(t["shield"]["touched"] for t in trips),
    }
    for name, right in verdicts.items():
        print(f"mark {name}: " + ("met" if right else "MISSED"))
    if braking["pessimistic"]["new"]["first_braking"] > 6.0:
        print("note: with a reading E nearer the wall than the truth it brakes "
              f"{braking['pessimistic']['new']['first_braking']:.2f} m before it")
    for row in trips + jams:
        row.pop("spent")
    OUTPUT.mkdir(parents=True, exist_ok=True)
    (OUTPUT / "price.json").write_text(json.dumps(
        {"seed": args.seed, "braking": braking, "speeds": speeds, "corridor": rooms,
         "trips": trips, "trip_ratio": shielded / bare, "crossings": blocked,
         "computing": computing, "marks": verdicts}, indent=2) + "\n", encoding="utf-8")
    print(f"({time.time() - began:.0f} s)")
    return 0 if all(verdicts.values()) else 1


if __name__ == "__main__":
    sys.exit(main())
