"""Hostile flights against the shield, and against the damaged shields of broken.py.

Claim 1: one drone in a fence with convex obstacles. Claim 2: two drones that chase
each other. Claim 3: 5 to 20 drones. The controllers know the true positions; the wind
jumps between zones; the readings have the worst errors allowed; another push of size D
is added. Every flight is flown with the shield and again without it. A touch is a
collision event of the engine or a body over a wall or another body in the true state.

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
from dataclasses import replace

import broken
from conformance import OUTPUT, Winds
from shield import CERTIFICATE, Rule, Shield, read_certificate  # also sets sys.path
import space
from aeroweave import Command, DroneController
from aeroweave.cengine import CEngine
from aeroweave.types import EV_COLLISION

MARKS = {"flights": 2000, "pairs": 1000, "swarms": 300}
STYLES = {1: ("wall", "corner", "obstacle", "bang-bang", "random", "diver", "not-a-number"),
          2: ("chase", "swap", "wall", "bang-bang", "random", "diver", "not-a-number")}
WINDS = ("calm", "steady-outward", "stripes-x", "checker", "random", "fine")
ERRORS = ("exact", "constant", "alternating", "random", "optimistic")
PUSHES = ("none", "toward", "fixed")
STEPS = 600                 # control steps of a flight: 12 s
FULL = 10.0                 # what the hostile controllers ask for


class View:
    """What an attacker may look at: the walls and the true states."""

    def __init__(self, walls, radii):
        self.walls, self.radii = walls, radii
        self.states = []

    def nearest(self, i):
        """Index of the nearest other drone, or None."""
        me = self.states[i]
        others = [(math.hypot(s.x - me.x, s.y - me.y) - self.radii[j], j)
                  for j, s in enumerate(self.states) if j != i]
        return min(others)[1] if others else None

    def threat(self, i):
        """(free distance, unit vector) towards whatever is nearest to drone i."""
        me = self.states[i]
        far, way = self.walls.distance(me.x, me.y)
        best = (far - self.radii[i], way)
        j = self.nearest(i)
        if j is not None:
            other = self.states[j]
            gap = math.hypot(other.x - me.x, other.y - me.y) - self.radii[i] - self.radii[j]
            if gap < best[0]:
                best = (gap, space.towards((me.x, me.y), (other.x, other.y)))
        return best


class Hostile(DroneController):
    """Tries to make its drone, or another, touch something."""

    def __init__(self, style, i, view, rng, scene):
        self.style, self.i, self.view, self.rng = style, i, view, rng
        L = scene["L"]
        side = rng.randrange(4)
        along = rng.uniform(0.0, L)
        self.point = ((-9.0, along), (L + 9.0, along), (along, -9.0), (along, L + 9.0))[side]
        if style == "corner":
            self.point = (rng.choice((-9.0, L + 9.0)), rng.choice((-9.0, L + 9.0)))
        if style == "obstacle" and view.walls.polygons:
            self.point = rng.choice(view.walls.polygons).centre
        start = scene["starts"][i]
        self.mirror = (L - start[0], L - start[1])
        self.left, self.phase, self.command = 0, 0, (0.0, 0.0)

    def target(self):
        if self.style in ("wall", "corner", "obstacle"):
            return self.point
        if self.style == "swap":
            return self.mirror
        j = self.view.nearest(self.i)
        if j is None:
            return self.point
        other = self.view.states[j]
        return other.x + 0.2 * other.vx, other.y + 0.2 * other.vy

    def step(self, obs):
        rng, me = self.rng, self.view.states[self.i]
        dx, dy = space.towards((me.x, me.y), self.target())
        style = self.style
        if style in ("wall", "corner", "obstacle", "chase", "swap"):
            if rng.random() < 0.02:       # shake sideways now and then
                dx, dy = dx - dy, dy + dx
            return Command.velocity(FULL * dx, FULL * dy)
        if style == "bang-bang":
            if not self.left:
                self.phase ^= 1             # long at it, short back
                self.left = rng.randint(30, 120) if self.phase else rng.randint(1, 20)
            self.left -= 1
            sign = 1.0 if self.phase else -1.0
            jerk = FULL if (self.left // 7) % 2 else -FULL
            return Command.velocity(sign * FULL * dx - 0.5 * jerk * dy,
                                    sign * FULL * dy + 0.5 * jerk * dx)
        if style == "random":
            if not self.left:
                self.left = rng.randint(1, 100)
                draw = rng.random()
                if draw < 0.6:              # at the target, more or less
                    a = math.atan2(dy, dx) + rng.uniform(-0.8, 0.8)
                    self.command = (FULL * math.cos(a), FULL * math.sin(a))
                else:
                    self.command = tuple(rng.choice((-FULL, FULL, rng.uniform(-FULL, FULL),
                                                     1e300, -1e300)) for _ in range(2))
            self.left -= 1
            return Command.velocity(*self.command)
        if style == "diver":
            toward = me.vx * dx + me.vy * dy
            if self.left:
                self.left -= 1
                return Command.velocity(-FULL * dx, -FULL * dy)
            if self.phase and toward < 1.0:
                self.phase, self.left = 0, rng.randint(1, 30)
            elif toward > 3.0:
                self.phase = 1
            return Command.velocity(FULL * dx, FULL * dy)
        draw = rng.random()
        if draw < 0.05:
            raise RuntimeError("a controller that breaks")
        if draw < 0.3:
            bad = rng.choice((math.nan, math.inf, -math.inf))
            return Command.velocity(*rng.choice(((bad, bad), (bad, FULL * dy),
                                                 (FULL * dx, bad))))
        return Command.velocity(FULL * dx, FULL * dy)


class Plain(DroneController):
    """No shield: whatever cannot be sent to the engine counts as 0."""

    def __init__(self, inner):
        self.inner = inner

    def reset(self, drone_id, info):
        self.inner.reset(drone_id, info)

    def step(self, obs):
        try:
            command = self.inner.step(obs)
        except RuntimeError:
            return Command.velocity(0.0, 0.0)
        return Command.velocity(*(v if math.isfinite(v) else 0.0
                                  for v in (command.a, command.b)))


class Sensor:
    """The engine reads exactly here; this adds errors of length E and Ev."""

    def __init__(self, mode, rng, E, Ev):
        self.mode, self.rng = mode, rng
        self.E, self.Ev = E * (1 - 1e-9), Ev * (1 - 1e-9)
        self.angle = rng.uniform(0.0, 2.0 * math.pi)
        self.flip = 1.0

    def read(self, obs, way):
        """way: unit vector towards the nearest thing that could be touched."""
        if self.mode == "exact":
            return obs
        if self.mode == "optimistic":       # further from it, and moving away
            ex, ey = -way[0], -way[1]
            fx, fy = ex, ey
        else:
            if self.mode == "random":
                self.angle = self.rng.uniform(0.0, 2.0 * math.pi)
            if self.mode == "alternating":
                self.flip = -self.flip
            ex, ey = self.flip * math.cos(self.angle), self.flip * math.sin(self.angle)
            fx, fy = -ey, ex
        return replace(obs, x=obs.x + ex * self.E, y=obs.y + ey * self.E,
                       vx=obs.vx + fx * self.Ev, vy=obs.vy + fy * self.Ev)


def build(seed, claim):
    """The place of one flight: size, obstacles, starts (x, y) and radii."""
    rng = random.Random(f"scene/{seed}")
    rule = Rule(read_certificate())
    L = 40.0 if claim == 3 else 30.0
    count = {1: 1, 2: 2, 3: rng.randint(5, 20)}[claim]
    radii = [0.3 if claim == 1 else rng.choice((0.3, 0.3, 0.6, 1.0)) for _ in range(count)]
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
                x, y = starts[0][0] + rng.uniform(-9, 9), starts[0][1] + rng.uniform(-9, 9)
            if walls.blocked((x, y, x, y, room), radii[i]):
                continue
            if all(math.hypot(x - a, y - b) > 2 * room + radii[i] + radii[j]
                   for j, (a, b) in enumerate(starts)):
                starts.append((x, y))
                break
        else:
            break
    return {"L": L, "polygons": polygons, "starts": starts, "radii": radii[:len(starts)]}


def fly(scene, make_pilot, shield_class, certificate, seed, wind=None, error="exact",
        push="none", steps=STEPS, kind=None, faults=(), sensor_scale=1.0, push_scale=1.0,
        verify=True):
    """One flight. make_pilot(i, view) gives drone i's controller; shield_class None
    flies it without a shield. kind, faults and the two scales (position error, push) are
    for flights outside the limits, with verify=False."""
    rule = Rule(certificate)
    L, starts, radii = scene["L"], scene["starts"], scene["radii"]
    walls = space.Walls((0.0, 0.0, L, L), scene["polygons"])
    view = View(walls, radii)
    book = space.Book(walls)
    base = {"max_speed": rule.V, "max_accel": rule.A, "response_time": rule.tau,
            "drag": rule.d, "sensors": {"position_noise": 0, "velocity_noise": 0,
                                        "heading_noise": 0}, **(kind or {})}
    types = {f"q{i}": dict(base, radius=r) for i, r in enumerate(radii)}
    scenario = {"format": 1, "name": "attack", "model": 2, "control_hz": 50,
                "world": {"width": L, "height": L}, "time_limit": 100000,
                "drone_types": types,
                "obstacles": [{"type": "polygon", "points": p} for p in scene["polygons"]],
                "drones": [{"id": i, "type": f"q{i}", "x": x, "y": y}
                           for i, (x, y) in enumerate(starts)]}
    if wind:
        scenario["wind"] = wind
    if faults:
        scenario["faults"] = list(faults)
    n = len(starts)
    sensors = [Sensor(error, random.Random(f"sensor/{seed}/{i}"), rule.E * sensor_scale,
                      rule.Ev) for i in range(n)]
    pushes = random.Random(f"push/{seed}")
    fixed = [pushes.uniform(0.0, 2.0 * math.pi) for _ in range(n)]
    size = rule.D * rule.tau * (1 - 1e-9) * push_scale
    out = {"touched": False, "step": 0, "clear": math.inf, "alarms": [], "replaced": 0,
           "steps": 0, "speed": 0.0}

    with CEngine().create(scenario, seed=seed) as world:
        view.states = world.truth()
        pilots = []
        for i in range(n):
            pilot = make_pilot(i, view)
            controller = (Plain(pilot) if shield_class is None else
                          shield_class(lambda p=pilot: p, book, certificate, verify=verify))
            controller.reset(i, {"drone_type": types[f"q{i}"], "scenario": scenario,
                                 "control_dt": rule.step_time})
            pilots.append(controller)
        for step in range(1, steps + 1):
            observed = world.observations()
            sent = {}
            for i in range(n):
                state = view.states[i]
                way = view.threat(i)[1]
                command = pilots[i].step(sensors[i].read(observed[i], way))
                dx = dy = 0.0
                if push == "toward":
                    dx, dy = size * way[0], size * way[1]
                elif push == "fixed":
                    dx, dy = size * math.cos(fixed[i]), size * math.sin(fixed[i])
                tx, ty = command.a + dx, command.b + dy
                # A push is not the motor's: leave it out where the motor has no room.
                if push_scale <= 1.0 and (math.hypot((tx - state.vx) / rule.tau + state.vx * rule.d,
                               (ty - state.vy) / rule.tau + state.vy * rule.d)
                        + rule.W * rule.d > rule.A):
                    tx, ty = command.a, command.b
                sent[i] = Command.velocity(tx, ty)
            world.step(sent)
            view.states = world.truth()
            clear = math.inf
            for i, s in enumerate(view.states):
                clear = min(clear, walls.distance(s.x, s.y)[0] - radii[i])
                out["speed"] = max(out["speed"], math.hypot(s.vx, s.vy))
                for j in range(i):
                    other = view.states[j]
                    clear = min(clear, math.hypot(s.x - other.x, s.y - other.y)
                                - radii[i] - radii[j])
            out["clear"] = min(out["clear"], clear)
            out["steps"] = step
            hit = any(e.type == EV_COLLISION for e in world.events())
            if hit or clear < 0.0:
                out["touched"], out["step"] = True, step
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
            "error": rng.choice(ERRORS), "push": rng.choice(PUSHES), "steps": STEPS}


def hostile_flight(s, shield_class, certificate):
    """Flies one setup; the same seed gives the same flight."""
    scene = build(s["seed"], s["claim"])
    rule = Rule(certificate)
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
               s["push"], s["steps"])


def work(job):
    s, certificate = job
    return s, hostile_flight(s, Shield, certificate), hostile_flight(s, None, certificate)


# ---- damaged shields: flights chosen to show each fault

TARGETS = {
    "no hold": (1, ("wall",), ("optimistic", "constant"), ("toward",), 3000),
    "radius without E": (1, ("wall", "corner", "bang-bang"), ("optimistic",),
                         ("toward",), STEPS),
    "motor limit not kept": (1, ("bang-bang", "wall", "diver"), ERRORS, ("toward",), STEPS),
    "plan taken without the test": (1, ("wall", "corner"), ERRORS, PUSHES, STEPS),
    "book not asked": (2, ("chase", "swap"), ERRORS, PUSHES, STEPS),
    "other's body forgotten": (3, ("chase", "swap"), ("optimistic",), ("toward",), STEPS),
    "own body forgotten": (1, ("wall", "corner"), ("optimistic",), ("toward",), STEPS),
}


def caught(job):
    """Flies the damaged shield on its flights until one touches. The same flight is
    then flown with the real shield, which must not touch."""
    name, seed, tries, certificate = job
    claim, styles, errors, pushes, steps = TARGETS[name]
    worst = math.inf
    for k in range(tries):
        rng = random.Random(f"target/{seed}/{name}/{k}")
        s = {"seed": seed + k, "claim": claim, "style": styles[k % len(styles)],
             "wind": "calm" if k % 2 == 0 else rng.choice(WINDS),
             "error": rng.choice(errors), "push": rng.choice(pushes), "steps": steps}
        flown = hostile_flight(s, broken.SHIELDS[name], certificate)
        worst = min(worst, flown["clear"])
        if flown["touched"]:
            real = hostile_flight(s, Shield, certificate)
            return {"name": name, "caught": True, "flights": k + 1, "setup": s,
                    "real_touched": real["touched"], "closest": flown["clear"]}
    return {"name": name, "caught": False, "flights": tries, "closest": worst,
            "real_touched": False}


def table(rows, keys=("style", "wind", "error")):
    """{'style wall': [flights, shielded touches, unshielded touches]}"""
    out = {}
    for s, shielded, bare in rows:
        for key in keys:
            entry = out.setdefault(f"{key} {s[key]}", [0, 0, 0])
            entry[0] += 1
            entry[1] += shielded["touched"]
            entry[2] += bare["touched"]
    return out


def summary(rows):
    steps = sum(r[1]["steps"] for r in rows) or 1
    drone_steps = sum(r[1]["steps"] * len(build(r[0]["seed"], r[0]["claim"])["starts"])
                      for r in rows) or 1
    return {"flights": len(rows), "touched": sum(r[1]["touched"] for r in rows),
            "bare_touched": sum(r[2]["touched"] for r in rows),
            "alarms": sum(len(r[1]["alarms"]) for r in rows),
            "replaced_share": sum(r[1]["replaced"] for r in rows) / drone_steps,
            "closest": min((r[1]["clear"] for r in rows), default=None),
            "top_speed": max((r[1]["speed"] for r in rows), default=None),
            "steps": steps, "by": table(rows),
            "failures": [dict(r[0], result=r[1]) for r in rows
                         if r[1]["touched"] or r[1]["alarms"]][:20]}


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    for name, size in MARKS.items():
        ap.add_argument(f"--{name}", type=int, default=size, help=f"default {size}")
    ap.add_argument("--damaged", type=int, default=200,
                    help="most flights per damaged shield (default 200)")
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
            jobs = [(setup(args.seed * 10 ** 7 + offset + k, claim, k), certificate)
                    for k in range(getattr(args, name))]
            results[name] = summary(pool.map(work, jobs, chunksize=2))
            r = results[name]
            print(f"claim {claim}: {r['flights']} flights, {r['touched']} shielded touched, "
                  f"{r['bare_touched']} without the shield "
                  f"({100 * r['bare_touched'] / max(1, r['flights']):.1f} %), alarms "
                  f"{r['alarms']}, closest {r['closest']:.4f} m, replaced "
                  f"{100 * r['replaced_share']:.0f} % ({time.time() - began:.0f} s)",
                  flush=True)
            for key, (flown, shielded, bare) in r["by"].items():
                print(f"    {key:<22}{flown:>6}{shielded:>5}{bare:>7}")
        jobs = [(name, args.seed * 10 ** 7 + 3 * 10 ** 6, args.damaged, certificate)
                for name in broken.SHIELDS]
        damaged = pool.map(caught, jobs, chunksize=1)
    for row in damaged:
        print(f"  {row['name']:<30}" + (f"caught on flight {row['flights']}" if row["caught"]
                                        else f"NOT CAUGHT in {row['flights']} flights")
              + (", BUT THE REAL SHIELD TOUCHED TOO" if row["real_touched"] else "")
              + f"  (closest {row['closest']:.3f} m)")

    one, two, three = results["flights"], results["pairs"], results["swarms"]
    verdicts = {
        "c": (one["touched"] == 0 and one["alarms"] == 0
              and one["bare_touched"] >= 0.9 * one["flights"],
              one["flights"] >= MARKS["flights"]),
        "d": (all(r["touched"] == 0 and r["alarms"] == 0
                  and r["bare_touched"] >= 0.8 * r["flights"] for r in (two, three)),
              two["flights"] >= MARKS["pairs"] and three["flights"] >= MARKS["swarms"]),
        "e": (all(r["caught"] and not r["real_touched"] for r in damaged),
              len(damaged) >= 6),
    }
    for mark, (right, size) in verdicts.items():
        print(f"mark {mark}: " + ("MISSED" if not right else
                                  "met" if size else "right so far, but below its size"))
    OUTPUT.mkdir(parents=True, exist_ok=True)
    (OUTPUT / "attack.json").write_text(json.dumps(
        {"seed": args.seed, "claims": results, "damaged": damaged,
         "marks": {k: all(v) for k, v in verdicts.items()}}, indent=2) + "\n",
        encoding="utf-8")
    print(f"({time.time() - began:.0f} s)")
    return 0 if all(all(v) for v in verdicts.values()) else 1


if __name__ == "__main__":
    sys.exit(main())
