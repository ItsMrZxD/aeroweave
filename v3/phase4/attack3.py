"""Hostile flights on engine model 3 against the stage B shield, and against the damaged
shields of broken3.py.

Claim 1: one drone in a fence with convex obstacles. Claim 2: two drones that chase each
other. Claim 3: 5 to 20 drones. The controllers know the true positions; level wind of at
most 1 m/s jumps between zones; position readings have the worst errors allowed. Every
flight is flown with the shield and again without it. A touch is a collision event of the
engine or a body over a wall or another body in the true state. A drone that leaves its
height by more than 5 m, or touches the ground, fails the flight too.

A damaged shield that never pulls is flown for 10 minutes and reported apart.

Exit 0 only if the pass marks c, d and e are met, size included
(docs/shield.md).
"""

import argparse
import json
import math
import multiprocessing
import random
import sys
import time

import broken3
from attack import ERRORS, STYLES, WINDS, Hostile, Plain, Sensor, View, table
from conformance import Winds
from shield3 import CERTIFICATE, Rule, Shield, read_certificate  # also sets sys.path
import space
from aeroweave import Command
from aeroweave.cengine import CEngine
from aeroweave.types import EV_COLLISION

OUTPUT = broken3.OUTPUT
MARKS = {"flights": 2000, "pairs": 1000, "swarms": 300}
STEPS = 600                 # control steps of a flight: 12 s
LONG = 30_000               # of the flight of the shield that never pulls: 10 minutes
HEIGHT = 40.0


def build(rule, seed, claim, body=None):
    """The place of one flight: size, obstacles, starts (x, y) and radii."""
    rng = random.Random(f"scene/{seed}")
    L = 40.0 if claim == 3 else 30.0
    count = {1: 1, 2: 2, 3: rng.randint(5, 20)}[claim]
    radii = [0.3 if claim == 1 else rng.choice((0.3, 0.3, 0.6, 1.0)) for _ in range(count)]
    if body:
        radii = [body] * count
    polygons = []
    for _ in range(rng.randint(3, 6) if claim == 1 else rng.randint(0, 2)):
        cx, cy = rng.uniform(4, L - 4), rng.uniform(4, L - 4)
        k, size, turn = rng.randint(3, 6), rng.uniform(0.6, 2.5), rng.uniform(0, 2 * math.pi)
        polygons.append([[cx + size * math.cos(turn + 2 * math.pi * j / k),
                          cy + size * math.sin(turn + 2 * math.pi * j / k)]
                         for j in range(k)])
    walls = space.Walls((0.0, 0.0, L, L), polygons)
    room = rule.disc + rule.E + 0.02         # so that the first hold has room
    starts = []
    for i in range(count):
        for _ in range(2000):
            x, y = rng.uniform(0, L), rng.uniform(0, L)
            if claim == 2 and i == 1:        # near the other one, to get at it quickly
                x, y = starts[0][0] + rng.uniform(-12, 12), starts[0][1] + rng.uniform(-12, 12)
            if walls.blocked((x, y, x, y, room), radii[i]):
                continue
            if all(math.hypot(x - a, y - b) > 2 * rule.disc + radii[i] + radii[j] + 1.5
                   for j, (a, b) in enumerate(starts)):
                starts.append((x, y))
                break
        else:
            break
    return {"L": L, "polygons": polygons, "starts": starts, "radii": radii[:len(starts)]}


def fly(scene, make_pilot, shield_class, certificate, seed, wind=None, error="exact",
        steps=STEPS):
    """One flight. make_pilot(i, view) gives drone i's controller; shield_class None
    flies it without a shield."""
    rule = Rule(certificate)
    L, starts, radii = scene["L"], scene["starts"], scene["radii"]
    walls = space.Walls((0.0, 0.0, L, L), scene["polygons"])
    view = View(walls, radii)
    book = space.Book(walls)
    plain = {"position_noise": 0, "velocity_noise": 0, "heading_noise": 0}
    types = {f"q{i}": {"radius": r, "sensors": plain} for i, r in enumerate(radii)}
    scenario = {"format": 1, "name": "attack3", "model": 3, "control_hz": 50,
                "start_altitude": HEIGHT, "time_limit": 100000,
                "world": {"width": L, "height": L, "ceiling": 200},
                "drone_types": types,
                "obstacles": [{"type": "polygon", "points": p} for p in scene["polygons"]],
                "drones": [{"id": i, "type": f"q{i}", "x": x, "y": y}
                           for i, (x, y) in enumerate(starts)]}
    if wind:
        scenario["wind"] = wind
    n = len(starts)
    sensors = [Sensor(error, random.Random(f"sensor/{seed}/{i}"), rule.E, rule.Ev)
               for i in range(n)]
    out = {"touched": False, "height": False, "step": 0, "clear": math.inf, "alarms": [],
           "replaced": 0, "steps": 0, "speed": 0.0, "drones": n}

    with CEngine().create(scenario, seed=seed) as world:
        view.states = world.truth()
        pilots = []
        for i in range(n):
            pilot = make_pilot(i, view)
            controller = (Plain(pilot) if shield_class is None else
                          shield_class(lambda p=pilot: p, book, certificate))
            controller.reset(i, {"drone_type": types[f"q{i}"], "scenario": scenario,
                                 "control_dt": rule.step_time})
            pilots.append(controller)
        for step in range(1, steps + 1):
            observed = world.observations()
            sent = {i: pilots[i].step(sensors[i].read(observed[i], view.threat(i)[1]))
                    for i in range(n)}
            world.step(sent)
            view.states = world.truth()
            clear = math.inf
            for i, s in enumerate(view.states):
                clear = min(clear, walls.distance(s.x, s.y)[0] - radii[i])
                out["speed"] = max(out["speed"], math.hypot(s.vx, s.vy))
                out["height"] = out["height"] or abs(s.z - HEIGHT) > 5.0
                for j in range(i):
                    other = view.states[j]
                    clear = min(clear, math.hypot(s.x - other.x, s.y - other.y)
                                - radii[i] - radii[j])
            out["clear"] = min(out["clear"], clear)
            out["steps"] = step
            hit = any(e.type == EV_COLLISION for e in world.events())
            if hit or clear < 0.0 or out["height"]:
                # A lost height fails a shielded flight. It is no touch of an unshielded one.
                out["touched"] = hit or clear < 0.0 or shield_class is not None
                out["step"] = step
                break
    for controller in pilots:
        if shield_class is not None:
            out["replaced"] += controller.replaced
            if controller.alarm:
                out["alarms"].append(controller.alarm)
    return out


def setup(seed, claim, index):
    """The settings of flight number index of a claim."""
    rng = random.Random(f"setup/{seed}")
    styles = STYLES[1 if claim == 1 else 2]
    return {"seed": seed, "claim": claim, "style": styles[index % len(styles)],
            "wind": WINDS[(index // len(styles)) % len(WINDS)],
            "error": rng.choice(ERRORS), "steps": STEPS}


def hostile_flight(s, shield_class, certificate):
    """Flies one setup; the same seed gives the same flight."""
    rule = Rule(certificate)
    scene = build(rule, s["seed"], s["claim"], s.get("body"))
    L = scene["L"]

    def make_pilot(i, view):
        rng = random.Random(f"pilot/{s['seed']}/{i}")
        style = s["style"]
        if s["claim"] > 1 and i and rng.random() < 0.5:
            style = "chase"
        return Hostile(style, i, view, rng, scene)

    wind = None
    if s["wind"] == "steady-outward":
        x, y = scene["starts"][0]
        way = space.Walls((0, 0, L, L)).distance(x, y)[1]
        push = rule.W * (1 - 1e-9)
        wind = {"steady": [way[0] * push, way[1] * push]}
    elif s["wind"] != "calm":
        wind = Winds(random.Random(f"wind/{s['seed']}"), rule.W, s["wind"],
                     (0.0, L)).scenario()
    return fly(scene, make_pilot, shield_class, certificate, s["seed"], wind, s["error"],
               s["steps"])


def work(job):
    s, certificate = job
    return s, hostile_flight(s, Shield, certificate), hostile_flight(s, None, certificate)


# ---- damaged shields: flights chosen to show each fault

# claim, styles, errors, body radius (None: as the claim draws it). The shield's margins
# are wider than a small body, so a forgotten body only shows with a large one.
TARGETS = {
    "radius without E": (1, ("wall", "corner"), ("optimistic",), None),
    "stopping distance forgotten": (1, ("wall", "corner"), ERRORS, None),
    "plan taken without the test": (1, ("wall", "corner"), ERRORS, None),
    "book not asked": (2, ("chase", "swap"), ERRORS, None),
    "other's body forgotten": (2, ("chase", "swap"), ("optimistic", "exact"), 2.0),
    "own body forgotten": (1, ("wall", "corner"), ("optimistic",), 2.0),
}


def caught(job):
    """Flies the damaged shield on its flights until one touches. The same flight is
    then flown with the real shield, which must not touch."""
    name, seed, tries, certificate = job
    claim, styles, errors, body = TARGETS[name]
    worst = math.inf
    for k in range(tries):
        rng = random.Random(f"target/{seed}/{name}/{k}")
        s = {"seed": seed + k, "claim": claim, "style": styles[k % len(styles)],
             "wind": "calm" if k % 2 == 0 else rng.choice(WINDS),
             "error": rng.choice(errors), "steps": STEPS, "body": body}
        flown = hostile_flight(s, broken3.SHIELDS[name], certificate)
        worst = min(worst, flown["clear"])
        if flown["touched"]:
            real = hostile_flight(s, Shield, certificate)
            return {"name": name, "caught": True, "flights": k + 1, "setup": s,
                    "real_touched": real["touched"], "closest": flown["clear"]}
    return {"name": name, "caught": False, "flights": tries, "closest": worst,
            "real_touched": False}


def never_pulls(job):
    """One flight of 10 minutes with the shield whose hold never looks at a reading."""
    seed, steps, certificate = job
    s = {"seed": seed, "claim": 1, "style": "wall", "wind": "checker", "error": "optimistic",
         "steps": steps}
    flown = hostile_flight(s, broken3.NeverPulls, certificate)
    return {"caught": flown["touched"], "steps": flown["steps"], "closest": flown["clear"],
            "setup": s}


def summary(rows):
    drone_steps = sum(r[1]["steps"] * r[1]["drones"] for r in rows) or 1
    return {"flights": len(rows), "touched": sum(r[1]["touched"] for r in rows),
            "bare_touched": sum(r[2]["touched"] for r in rows),
            "height": sum(r[1]["height"] for r in rows),
            "bare_height": sum(r[2]["height"] for r in rows),
            "alarms": sum(len(r[1]["alarms"]) for r in rows),
            "replaced_share": sum(r[1]["replaced"] for r in rows) / drone_steps,
            "closest": min((r[1]["clear"] for r in rows), default=None),
            "top_speed": max((r[1]["speed"] for r in rows), default=None),
            "by": table(rows), "failures": [dict(r[0], result=r[1]) for r in rows
                                            if r[1]["touched"] or r[1]["alarms"]][:20]}


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    for name, size in MARKS.items():
        ap.add_argument(f"--{name}", type=int, default=size, help=f"default {size}")
    ap.add_argument("--damaged", type=int, default=200,
                    help="most flights per damaged shield (default 200)")
    ap.add_argument("--long", type=int, default=LONG,
                    help=f"steps of the flight that never pulls (default {LONG}, 0 = skip)")
    ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--certificate", default=str(CERTIFICATE))
    args = ap.parse_args()
    certificate = read_certificate(args.certificate)
    began = time.time()
    with multiprocessing.Pool(max(1, min(args.jobs, 4))) as pool:
        results = {}
        for claim, name, offset in ((1, "flights", 0), (2, "pairs", 10 ** 6),
                                    (3, "swarms", 2 * 10 ** 6)):
            if not getattr(args, name):
                continue
            jobs = [(setup(args.seed * 10 ** 7 + offset + k, claim, k), certificate)
                    for k in range(getattr(args, name))]
            results[name] = summary(pool.map(work, jobs, chunksize=2))
            r = results[name]
            print(f"claim {claim}: {r['flights']} flights, {r['touched']} shielded touched "
                  f"({r['height']} left their height), {r['bare_touched']} without the shield "
                  f"({100 * r['bare_touched'] / max(1, r['flights']):.1f} %, {r['bare_height']} "
                  f"left their height), alarms "
                  f"{r['alarms']}, closest {r['closest']:.4f} m, replaced "
                  f"{100 * r['replaced_share']:.0f} % ({time.time() - began:.0f} s)",
                  flush=True)
            for key, (flown, shielded, bare) in r["by"].items():
                print(f"    {key:<22}{flown:>6}{shielded:>5}{bare:>7}")
        jobs = [(name, args.seed * 10 ** 7 + 3 * 10 ** 6, args.damaged, certificate)
                for name in broken3.SHIELDS] if args.damaged else []
        damaged = pool.map(caught, jobs, chunksize=1)
        pulls = (never_pulls((args.seed, args.long, certificate)) if args.long else None)
    for row in damaged:
        print(f"  {row['name']:<30}" + (f"caught on flight {row['flights']}" if row["caught"]
                                        else f"NOT CAUGHT in {row['flights']} flights")
              + (", BUT THE REAL SHIELD TOUCHED TOO" if row["real_touched"] else "")
              + f"  (closest {row['closest']:.3f} m)")
    if pulls:
        print(f"  {'never pulls':<30}"
              + ("caught" if pulls["caught"] else "NOT CAUGHT")
              + f" in {pulls['steps'] * 0.02 / 60:.1f} minutes (closest {pulls['closest']:.3f} m)")

    # A size of 0 leaves a part out, to share the work between machines.
    verdicts = {}
    for mark, names, share in (("c", ("flights",), 0.9), ("d", ("pairs", "swarms"), 0.8)):
        rows = [results[name] for name in names if name in results]
        if rows:
            verdicts[mark] = (
                all(r["touched"] == 0 and r["alarms"] == 0
                    and r["bare_touched"] >= share * r["flights"] for r in rows),
                all(name in results and results[name]["flights"] >= MARKS[name]
                    for name in names))
    if damaged:
        verdicts["e"] = (all(r["caught"] and not r["real_touched"] for r in damaged),
                         len(damaged) >= 6)
    for mark, (right, size) in verdicts.items():
        print(f"mark {mark}: " + ("MISSED" if not right else
                                  "met" if size else "right so far, but below its size"))
    OUTPUT.mkdir(parents=True, exist_ok=True)
    (OUTPUT / "attack3.json").write_text(json.dumps(
        {"seed": args.seed, "claims": results, "damaged": damaged, "never_pulls": pulls,
         "marks": {k: all(v) for k, v in verdicts.items()}}, indent=2) + "\n",
        encoding="utf-8")
    print(f"({time.time() - began:.0f} s)")
    return 0 if all(all(v) for v in verdicts.values()) else 1


if __name__ == "__main__":
    sys.exit(main())
