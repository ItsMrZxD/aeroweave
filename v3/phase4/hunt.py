"""An evolutionary search for a touch: it chooses the place, the start, the wind, the
reading errors, the push and the controllers, and keeps what brought a shielded body
closest to something.

Inside the limits it must find nothing. Outside them (stronger wind, larger position
errors, weak motor, another response time, a larger push) it should, and the report
says how far outside the first touch was found. Where the watchman's alarm kept every
flight away from a touch, the same is tried with the watchman off. run_search.py was not used: it mutates scenario
files, which cannot describe these reading errors or controllers.
"""

import argparse
import json
import math
import multiprocessing
import random
import sys
import time

import attack
import broken
from conformance import OUTPUT, Winds
from shield import CERTIFICATE, Rule, Shield, read_certificate  # also sets sys.path
import space
from aeroweave import Command, DroneController

MARK = 5000                 # flights inside the limits
ISLAND = 125                # flights of one independent search
POPULATION = 25
GENES = 40
FULL = 10.0

# What leaves the limits, and how far, mildest first.
OUTSIDE = {
    "wind, times the bound": ("wind", (1.25, 1.5, 2.0, 3.0, 4.0)),
    "position error, times E": ("error", (1.25, 1.5, 2.0, 3.0, 5.0)),
    "motor at this share": ("motor", (0.9, 0.8, 0.6, 0.4, 0.2)),
    "slower response, tau times": ("tau", (1.1, 1.25, 1.5, 2.0, 4.0)),
    "faster response, tau times": ("tau", (0.8, 0.6, 0.4, 0.2)),
    "push, times D": ("push", (5.0, 10.0, 25.0, 50.0, 100.0)),
}


class Bred(DroneController):
    """Flies by eight genes: what it aims at, by which angle it misses it, and a beat
    in which it turns to another angle."""

    def __init__(self, genes, i, view, scene):
        g, self.i, self.view = genes, i, view
        L = scene["L"]
        polygons = view.walls.polygons
        if g[0] < 0.35 or len(scene["starts"]) == 1 and g[0] < 0.55:
            self.point = (-10.0 + (L + 20.0) * g[1], -10.0 + (L + 20.0) * g[2])
        elif g[0] < 0.55:
            self.point = None                               # the nearest other drone
        elif polygons:
            self.point = polygons[int(g[1] * len(polygons)) % len(polygons)].centre
        else:
            self.point = (-10.0 if g[1] < 0.5 else L + 10.0, L * g[2])
        self.angle = (g[3] - 0.5) * 1.2
        self.other = (g[4] - 0.5) * 2.0 * math.pi
        self.period = 2 + int(g[5] ** 2 * 200)
        self.share = 1.0 if g[6] < 0.4 else g[6]
        self.step_no = int(g[7] * self.period)

    def step(self, obs):
        me = self.view.states[self.i]
        aim = self.point
        if aim is None:
            j = self.view.nearest(self.i)
            aim = (0.0, 0.0) if j is None else (self.view.states[j].x, self.view.states[j].y)
        dx, dy = space.towards((me.x, me.y), aim)
        self.step_no += 1
        first = (self.step_no % self.period) < self.share * self.period
        a = math.atan2(dy, dx) + (self.angle if first else self.other)
        return Command.velocity(FULL * math.cos(a), FULL * math.sin(a))


def decode(genes, certificate):
    """genes (GENES numbers in 0..1) -> the arguments of one flight."""
    rule = Rule(certificate)
    g = genes
    claim = 1 if g[0] < 0.6 else (2 if g[0] < 0.85 else 3)
    scene = attack.build(int(g[1] * 1e6), claim)
    if claim == 3:
        scene["starts"], scene["radii"] = scene["starts"][:5], scene["radii"][:5]
    L = scene["L"]
    # The first drone's start is the search's own choice, if there is room there.
    walls = space.Walls((0, 0, L, L), scene["polygons"])
    x, y = g[2] * L, g[3] * L
    room = rule.disc + rule.E + 0.02
    radius = scene["radii"][0]
    if not walls.blocked((x, y, x, y, room), radius) and all(
            math.hypot(x - a, y - b) > 2 * room + radius + scene["radii"][j]
            for j, (a, b) in enumerate(scene["starts"]) if j):
        scene["starts"] = [(x, y)] + scene["starts"][1:]
    error = attack.ERRORS[int(g[4] * len(attack.ERRORS)) % len(attack.ERRORS)]
    push = attack.PUSHES[int(g[5] * len(attack.PUSHES)) % len(attack.PUSHES)]
    kind = ("calm", "steady", "stripes-x", "checker", "random", "fine")[int(g[6] * 6) % 6]
    return {"claim": claim, "scene": scene, "error": error, "push": push, "wind": kind,
            "wind_angle": 2.0 * math.pi * g[7], "wind_seed": int(g[8] * 1e6),
            "noise_seed": int(g[9] * 1e6), "genes": g}


def wind_of(plan, strongest):
    if plan["wind"] == "calm":
        return None
    if plan["wind"] == "steady":
        push, a = strongest * (1 - 1e-9), plan["wind_angle"]
        return {"steady": [push * math.cos(a), push * math.sin(a)]}
    return Winds(random.Random(f"hunt/{plan['wind_seed']}"), strongest, plan["wind"],
                 (0.0, plan["scene"]["L"])).scenario()


def evaluate(genes, certificate, beyond=None, watch=True):
    """Flies the genes. beyond = None inside the limits, else (what, how far)."""
    rule = Rule(certificate)
    plan = decode(genes, certificate)
    scene = plan["scene"]
    wind_factor = error_factor = 1.0
    kind, faults, push_factor = None, [], 1.0
    what, level = beyond or (None, None)
    if what == "wind":
        wind_factor = level
    elif what == "error":
        error_factor = level
    elif what == "motor":
        faults = [{"at": 0, "drone": i, "fault": "motor_weak", "strength": level,
                   "duration": 1e6} for i in range(len(scene["starts"]))]
    elif what == "tau":
        kind = {"response_time": rule.tau * level}
    elif what == "push":
        push_factor = level

    def make_pilot(i, view):
        at = 10 + 8 * (i % 3) if i else 32
        return Bred(genes[at:at + 8] if at + 8 <= len(genes) else genes[-8:], i, view, scene)

    wind = wind_of(plan, rule.W * wind_factor)
    error = plan["error"]
    if what == "error" and error == "exact":
        error = "optimistic"
    return attack.fly(scene, make_pilot, Shield if watch else broken.Damaged,
                      certificate, plan["noise_seed"],
                      wind, error, plan["push"], kind=kind, faults=faults,
                      sensor_scale=error_factor, push_scale=push_factor,
                      verify=beyond is None)


def child(rng, population):
    def best_of(k):
        return min(rng.sample(population, k), key=lambda p: p[0])[1]

    a, b = best_of(3), best_of(3)
    genes = [x if rng.random() < 0.7 else y for x, y in zip(a, b)]
    for i in range(GENES):
        if rng.random() < 0.15:
            genes[i] = (genes[i] + rng.gauss(0.0, 0.15)) % 1.0
        elif rng.random() < 0.02:
            genes[i] = rng.random()
    return genes


def island(job):
    """One search of `budget` flights. Stops at the first touch."""
    seed, budget, certificate, beyond, watch = job
    rng = random.Random(f"hunt/{seed}/{beyond}")
    population, closest, alarms, flights = [], math.inf, 0, 0
    found = None
    while flights < budget:
        genes = ([rng.random() for _ in range(GENES)] if len(population) < POPULATION
                 else child(rng, population))
        out = evaluate(genes, certificate, beyond, watch)
        flights += 1
        alarms += bool(out["alarms"])
        closest = min(closest, out["clear"])
        if out["touched"]:
            found = {"flight": flights, "step": out["step"], "genes": genes,
                     "alarms": out["alarms"]}
            break
        population.append((out["clear"], genes))
        population.sort(key=lambda p: p[0])
        del population[POPULATION:]
    return {"seed": seed, "flights": flights, "closest": closest, "alarm_flights": alarms,
            "found": found}


def search(pool, seed, budget, certificate, beyond=None, watch=True):
    """Islands until the budget is flown."""
    jobs = [(seed + k, min(ISLAND, budget - k * ISLAND), certificate, beyond, watch)
            for k in range((budget + ISLAND - 1) // ISLAND)]
    parts = pool.map(island, jobs, chunksize=1)
    found = [p["found"] for p in parts if p["found"]]
    return {"flights": sum(p["flights"] for p in parts),
            "closest": min(p["closest"] for p in parts),
            "alarm_flights": sum(p["alarm_flights"] for p in parts),
            "touches": len(found), "first": found[0] if found else None}


def climb(pool, seed, budget, certificate, what, levels, watch):
    """The levels from the mildest on, until one gives a touch."""
    tried = []
    for level in levels:
        r = search(pool, seed, budget, certificate, (what, level), watch)
        tried.append(dict(r, level=level))
        if r["touches"]:
            break
    return tried


def line(name, tried):
    last = tried[-1]
    found = (f"first touch at {last['level']:g} (after {last['first']['flight']} flights)"
             if last["touches"] else
             f"no touch up to {last['level']:g}, closest {last['closest']:.3f} m")
    none = ", ".join(f"{t['level']:g}" for t in tried if not t["touches"]) or "no level"
    alarms = sum(t["alarm_flights"] for t in tried) / sum(t["flights"] for t in tried)
    return f"  {name:<28}{found}; none at {none}; alarm in {100 * alarms:.0f} % of flights"


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--flights", type=int, default=MARK,
                    help=f"flights inside the limits (default {MARK})")
    ap.add_argument("--outside", type=int, default=500,
                    help="most flights per step outside them (default 500)")
    ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--certificate", default=str(CERTIFICATE))
    args = ap.parse_args()
    certificate = read_certificate(args.certificate)
    began = time.time()
    seed = args.seed * 100000
    with multiprocessing.Pool(max(1, min(args.jobs, 4))) as pool:
        inside = search(pool, seed, args.flights, certificate)
        print(f"inside the limits: {inside['flights']} flights, {inside['touches']} touches, "
              f"{inside['alarm_flights']} with an alarm, closest {inside['closest']:.4f} m "
              f"({time.time() - began:.0f} s)", flush=True)
        outside, blind = {}, {}
        for name, (what, levels) in OUTSIDE.items():
            outside[name] = climb(pool, seed, args.outside, certificate, what, levels, True)
            print(line(name, outside[name]), flush=True)
        for name, (what, levels) in OUTSIDE.items():
            if not outside[name][-1]["touches"]:
                blind[name] = climb(pool, seed, args.outside, certificate, what, levels,
                                    False)
                print("  watchman off:\n" + line(name, blind[name]), flush=True)
    some = any(t["touches"] for tried in outside.values() for t in tried)
    right = inside["touches"] == 0 and inside["alarm_flights"] == 0 and some
    big = inside["flights"] >= args.flights >= MARK
    print("mark j: " + ("MISSED" if not right else
                        "met" if big else "right so far, but below its size")
          + f" ({time.time() - began:.0f} s)")
    OUTPUT.mkdir(parents=True, exist_ok=True)
    (OUTPUT / "hunt.json").write_text(json.dumps(
        {"seed": args.seed, "inside": inside, "outside": outside, "watchman_off": blind,
         "passed": right and big}, indent=2) + "\n", encoding="utf-8")
    return 0 if right and big else 1


if __name__ == "__main__":
    sys.exit(main())
