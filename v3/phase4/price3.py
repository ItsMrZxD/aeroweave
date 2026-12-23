"""What the stage B shield costs on engine model 3.

Braking (the mark, part of mark l: at most 9 m): where the first command is replaced
when flying at 5.65 m/s straight at a wall, centre to wall. Only reported: the fastest it
gets in 16 directions, a corridor, trips through obstacles, computing time per step and
how often drones block each other for good.

Everything but the computing times is the same for the same seed.
"""

import argparse
import json
import math
import multiprocessing
import random
import sys
import time
from dataclasses import replace

from attack import Sensor
from conformance import OUTPUT
from price import (FIELD, Ask, Crossing, Sensible, Along, clearances, field, median, path,
                   spread)
from shield3 import CERTIFICATE, Rule, Shield, read_certificate  # also sets sys.path
import space
from aeroweave.cengine import CEngine
from aeroweave.types import EV_COLLISION

SPEED, MARK = 5.65, 9.0     # m/s, m
TRIPS, JAMS = 100, 40       # default numbers of fields and of crossing runs
RADIUS = 0.3


def world_of(rule, width, height, starts, polygons=(), wind=None, **sensors):
    kind = {"radius": RADIUS, "sensors": {"position_noise": 0, "velocity_noise": 0,
                                          "heading_noise": 0, **sensors}}
    scenario = {"format": 1, "name": "price3", "model": 3, "control_hz": 50,
                "start_altitude": 40, "time_limit": 100000,
                "world": {"width": width, "height": height, "ceiling": 200},
                "drone_types": {"q": kind},
                "obstacles": [{"type": "polygon", "points": p} for p in polygons],
                "drones": [{"id": i, "type": "q", "x": x, "y": y}
                           for i, (x, y) in enumerate(starts)]}
    if wind:
        scenario["wind"] = {"steady": list(wind)}
    info = {"drone_type": kind, "scenario": scenario, "control_dt": rule.step_time}
    return scenario, info


def first_braking(certificate, error, wind):
    """Distance to the wall and speed at the first replaced command, and how close it
    came. error: how the reading is off; wind: m/s towards the wall."""
    rule = Rule(certificate)
    scenario, info = world_of(rule, 64, 64, [(5.0, 32.0)], wind=(wind, 0.0) if wind else None)
    shield = Shield(lambda: Ask(SPEED, 0.0), space.Book(space.Walls((0, 0, 64, 64))),
                    certificate)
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
            if shield.first is not None and first is None:
                first = (64.0 - before.x, before.vx)
            world.step({0: command})
            closest = min(closest, 64.0 - world.truth()[0].x)
    return {"first_braking": first[0], "speed_then": first[1], "closest": closest,
            "alarm": shield.alarm}


def top_speeds(certificate):
    """{direction in degrees: fastest true speed in 5 s of asking for 10 m/s}."""
    rule = Rule(certificate)
    out = {}
    for k in range(16):
        angle = 2.0 * math.pi * k / 16
        scenario, info = world_of(rule, 160, 160, [(80.0, 80.0)])
        shield = Shield(lambda a=angle: Ask(10.0 * math.cos(a), 10.0 * math.sin(a)),
                        space.Book(space.Walls((0, 0, 160, 160))), certificate)
        shield.reset(0, info)
        fastest = 0.0
        with CEngine().create(scenario) as world:
            for _ in range(250):
                world.step({0: shield.step(world.observations()[0])})
                s = world.truth()[0]
                fastest = max(fastest, math.hypot(s.vx, s.vy))
        out[str(22.5 * k)] = fastest
    return out


def corridor(certificate, width, error, seed):
    """True if it flies 50 m of a corridor of this width, without touch or alarm."""
    rule = Rule(certificate)
    scenario, info = world_of(rule, 60, width, [(3.0, width / 2)])
    shield = Shield(lambda: Along(width / 2),
                    space.Book(space.Walls((0, 0, 60, width))), certificate)
    shield.reset(0, info)
    sensor = Sensor(error, random.Random(f"corridor/{seed}/{width}/{error}"), rule.E, rule.Ev)
    with CEngine().create(scenario, seed=seed) as world:
        for step in range(2000):
            obs = world.observations()[0]
            way = (0.0, 1.0 if world.truth()[0].y > width / 2 else -1.0)
            world.step({0: shield.step(sensor.read(obs, way))})
            if shield.alarm or any(e.type == EV_COLLISION for e in world.events()):
                return {"flew": False, "why": shield.alarm or "touch", "time": None}
            if world.truth()[0].x > 53.0:
                return {"flew": True, "why": "", "time": (step + 1) * rule.step_time}
    return {"flew": False, "why": "did not get there", "time": None}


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
        scenario, info = world_of(rule, FIELD, FIELD, [start], polygons)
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
                if math.dist((s.x, s.y), goal) < 3.0:
                    result["time"] = (step + 1) * rule.step_time
                    break
        if name == "shield":
            result["alarm"] = controller.alarm
        out[name] = result
    out["spent"] = spent
    return out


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
    scenario, info = world_of(rule, 50, 50, starts, neighbour_range=8.0, neighbour_noise=0)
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
                arrived[i] = arrived[i] or math.dist((s.x, s.y), goals[i]) < 3.0
            if step == 2250:
                later = [(s.x, s.y) for s in states]
            if all(arrived):
                break
    blocked = 0 if all(arrived) else sum(
        not arrived[i] and math.dist(later[i], (states[i].x, states[i].y)) < 0.5
        for i in range(count))
    return {"count": count, "keep_right": keep_right, "arrived": sum(arrived),
            "blocked": blocked, "touched": touched, "spent": spent}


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

    braking = {f"{e}, wind {w:g}": first_braking(certificate, e, w)
               for e in ("exact", "optimistic", "pessimistic") for w in (0.0, 1.0)}
    print(f"first braking at {SPEED} m/s, straight at a wall (centre to wall):")
    for name, row in braking.items():
        print(f"  {name:<22}{row['first_braking']:.2f} m at {row['speed_then']:.2f} m/s "
              f"(came to {row['closest']:.2f} m)")
    speeds = top_speeds(certificate)
    print(f"top speed: slowest direction {min(speeds.values()):.3f}, axis "
          f"{speeds['0.0']:.3f}, diagonal {speeds['45.0']:.3f} m/s")

    errors = ("exact", "constant", "random", "optimistic")
    rooms = {str(w): {e: corridor(certificate, w, e, args.seed) for e in errors}
             for w in (8.0, 6.0, 5.0, 4.5, 4.0, 3.5)}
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
    there = [t for t in both if t["shield"]["time"] is not None]
    bare = median([t["bare"]["time"] for t in there]) if there else math.inf
    shielded = median([t["shield"]["time"] for t in there]) if there else math.inf
    print(f"trips: {fields} fields, unshielded touched in "
          f"{sum(t['bare']['touched'] for t in trips)}, shielded touched in "
          f"{sum(t['shield']['touched'] for t in trips)}, shielded did not arrive in "
          f"{len(both) - len(there)} of {len(both)}")
    print(f"  median of those it finished: {shielded:.2f} s against {bare:.2f} s")

    print("crossing circles, blocked for good:")
    blocked = {}
    for keep in (False, True):
        for count in (4, 8, 12):
            rows = [j for j in jams if j["keep_right"] == keep and j["count"] == count]
            if rows:
                name = f"{count} drones, " + ("keeping right" if keep else "straight")
                b = blocked[name] = {
                    "runs": len(rows), "runs_blocked": sum(r["blocked"] > 0 for r in rows),
                    "arrived": sum(r["arrived"] for r in rows) / (count * len(rows)),
                    "touched": sum(r["touched"] for r in rows)}
                print(f"  {name:<26}{b['runs_blocked']} of {b['runs']} runs, "
                      f"{100 * b['arrived']:.0f} % arrived, {b['touched']} with a touch")

    computing = {"one drone, obstacles (ms)": spread(sum((t["spent"] for t in trips), [])),
                 "crossing circles (ms)": spread(sum((j["spent"] for j in jams), []))}
    for name, s in computing.items():
        print(f"time per shield step, {name}: median {s['median']:.3f}, mean {s['mean']:.3f}, "
              f"95th {s['95th']:.3f}, max {s['max']:.2f}")

    met = (all(r["first_braking"] <= MARK and not r["alarm"] for r in braking.values())
           and not any(t["shield"]["touched"] for t in trips)
           and not any(j["touched"] for j in jams))
    print(f"mark l, braking within {MARK:g} m (and no touch here): " + ("met" if met else "MISSED"))
    for row in trips + jams:
        row.pop("spent")
    OUTPUT.mkdir(parents=True, exist_ok=True)
    (OUTPUT / "price3.json").write_text(json.dumps(
        {"seed": args.seed, "braking": braking, "speeds": speeds, "corridor": rooms,
         "trips": trips, "crossings": blocked, "computing": computing,
         "marks": {"l braking": met}}, indent=2) + "\n", encoding="utf-8")
    print(f"({time.time() - began:.0f} s)")
    return 0 if met else 1


if __name__ == "__main__":
    sys.exit(main())
