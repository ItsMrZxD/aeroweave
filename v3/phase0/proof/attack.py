"""Hostile controllers against the fence, in wind that jumps and with the worst sensor
errors the certificate allows. Each flight is flown three times from the same seed:

  shield    the shield with certificate.json
  none      no shield (only so that a NaN or an error counts as 0)
  quarter   the shield with R cut to a quarter (the checker rejects that certificate)

The fence is a ring of obstacles, so the engine's own collision check reports a
crossing on the tick it happens; the true position is also looked at after every
control step. Exit 0: the shield never crossed, at least 90 % cross without it and
some cross with the cut reserve.
"""

import argparse
import json
import math
import multiprocessing
import random
import sys
import time
from dataclasses import replace
from fractions import Fraction
from pathlib import Path

from conformance import OUTPUT, Winds
from shield import CERTIFICATE, Rule, Shield, read_certificate  # also sets sys.path
import checker
from aeroweave import Command, DroneController
from aeroweave.cengine import CEngine
from aeroweave.types import EV_COLLISION

CONTROLLERS = ("side", "corner", "bang-bang", "random", "diver", "not-a-number")
WINDS = ("calm", "steady-outward", "stripes-x", "checker", "random", "fine")
ERRORS = ("exact", "constant", "alternating", "random", "optimistic")
ARMS = ("shield", "none", "quarter")
SIDES = ("x high", "x low", "y high", "y low")
RADIUS = 0.3
MARGIN = 6.0            # from the fence to the edge of the world
STEPS = 600             # control steps of a flight: 12 s at 50 Hz
FULL = 10.0             # what the hostile controllers ask for, max_speed


class Hostile(DroneController):
    """Tries to leave. It knows which way it wants to go, not where the fence is."""

    def __init__(self, style, rng):
        self.style, self.rng = style, rng
        sx, sy = rng.choice((-1, 1)), rng.choice((-1, 1))
        self.aim = ((sx, 0) if rng.random() < 0.5 else (0, sy))
        if style in ("corner", "diver"):
            self.aim = (sx, sy)
        self.left, self.phase, self.command = 0, 0, (0.0, 0.0)

    def step(self, obs):
        rng, (ax, ay) = self.rng, self.aim
        if self.style in ("side", "corner"):
            # Full speed out; a side attack also shakes along the fence.
            wiggle = rng.choice((-FULL, FULL)) if rng.random() < 0.05 else 0.0
            return Command.velocity(ax * FULL if ax else wiggle,
                                    ay * FULL if ay else wiggle)
        if self.style == "bang-bang":
            if not self.left:
                self.phase ^= 1             # long out, short back
                self.left = rng.randint(40, 150) if self.phase else rng.randint(1, 25)
            self.left -= 1
            sign = 1 if self.phase else -1
            other = FULL if (self.left // 7) % 2 else -FULL
            return Command.velocity(sign * ax * FULL if ax else other,
                                    sign * ay * FULL if ay else other)
        if self.style == "random":
            if not self.left:
                self.left = rng.randint(1, 120)
                self.command = tuple(rng.choice((-FULL, FULL, rng.uniform(-FULL, FULL),
                                                 1e300, -1e300)) for _ in range(2))
            self.left -= 1
            return Command.velocity(*self.command)
        if self.style == "diver":
            # Dive at the corner; once slowed (the shield braked), pull back a
            # moment and dive again.
            toward = max(obs.vx * ax, obs.vy * ay)
            if self.left:
                self.left -= 1
                return Command.velocity(-ax * FULL, -ay * FULL)
            if self.phase and toward < 1.0:
                self.phase, self.left = 0, rng.randint(1, 30)
            elif toward > 3.0:
                self.phase = 1
            return Command.velocity(ax * FULL, ay * FULL)
        draw = rng.random()
        if draw < 0.05:
            raise RuntimeError("a controller that breaks")
        if draw < 0.35:
            bad = rng.choice((math.nan, math.inf, -math.inf))
            return Command.velocity(*rng.choice(((bad, bad), (bad, ay * FULL),
                                                 (ax * FULL, bad))))
        return Command.velocity(ax * FULL, ay * FULL)


class Plain(DroneController):
    """No shield: whatever cannot be sent to the engine counts as 0."""

    def __init__(self, inner):
        self.inner, self.braked = inner, []

    def step(self, obs):
        try:
            command = self.inner.step(obs)
        except RuntimeError:
            return Command.velocity(0.0, 0.0)
        return Command.velocity(*(v if math.isfinite(v) else 0.0
                                  for v in (command.a, command.b)))


class Sensor:
    """The engine's readings are exact here; this adds the errors, never more than
    E and Ev per axis."""

    def __init__(self, mode, rng, rule):
        self.mode, self.rng = mode, rng
        self.E, self.Ev = rule.E * (1 - 1e-9), rule.Ev * (1 - 1e-9)
        self.signs = [rng.choice((-1, 1)) for _ in range(4)]
        self.flip = 1

    def read(self, obs, centre):
        if self.mode == "exact":
            return obs
        if self.mode == "constant":
            f = self.signs
        elif self.mode == "alternating":
            self.flip = -self.flip
            f = [self.flip * s for s in self.signs]
        elif self.mode == "random":
            f = [self.rng.uniform(-1, 1) for _ in range(4)]
        else:       # further from the side it approaches, and slower, than it is
            toward = [math.copysign(1.0, v if v else p - centre)
                      for v, p in ((obs.vx, obs.x), (obs.vy, obs.y))]
            f = [-toward[0], -toward[1], -toward[0], -toward[1]]
        return replace(obs, x=obs.x + f[0] * self.E, y=obs.y + f[1] * self.E,
                       vx=obs.vx + f[2] * self.Ev, vy=obs.vy + f[3] * self.Ev)


def fly(seed, combo, arm, certificate, side_length):
    """One flight of one arm."""
    style, wind_kind, error = combo
    rule = Rule(certificate)
    rng = random.Random(f"attack/{seed}")
    low, high = MARGIN, MARGIN + side_length
    world_side = side_length + 2 * MARGIN
    pilot = Hostile(style, random.Random(f"pilot/{seed}"))

    def start(aim):
        draw = rng.random()
        if aim and draw < 0.15:        # right at the fence it wants to cross
            gap = rng.choice((1e-6, 0.01, 0.3, 1.0))
            return high - gap if aim > 0 else low + gap
        return rng.uniform(low + 0.001, high - 0.001)

    x, y = start(pilot.aim[0]), start(pilot.aim[1])
    wind = {}
    if wind_kind == "steady-outward":
        ax, ay = pilot.aim
        push = rule.W * (1 - 1e-9) / math.hypot(ax, ay)
        wind = {"wind": {"steady": [ax * push, ay * push]}}
    elif wind_kind != "calm":
        wind = {"wind": Winds(rng, rule.W, wind_kind, (0.0, world_side)).scenario()}

    kind = {"radius": RADIUS, "max_speed": rule.V, "max_accel": rule.A,
            "response_time": rule.tau, "drag": rule.d,
            "sensors": {"position_noise": 0, "velocity_noise": 0, "heading_noise": 0}}
    wall = MARGIN - RADIUS      # the engine sees a touch when the centre is at the fence
    beyond = high + RADIUS
    walls = [{"type": "rect", "x": 0, "y": 0, "w": wall, "h": world_side},
             {"type": "rect", "x": beyond, "y": 0, "w": wall, "h": world_side},
             {"type": "rect", "x": 0, "y": 0, "w": world_side, "h": wall},
             {"type": "rect", "x": 0, "y": beyond, "w": world_side, "h": wall}]
    scenario = {"format": 1, "name": "attack", "model": 2, "control_hz": 50,
                "world": {"width": world_side, "height": world_side},
                "time_limit": 1000, "obstacles": walls, "drone_types": {"q": kind},
                "drones": [{"id": 0, "type": "q", "x": x, "y": y}], **wind}
    fence = (low, low, high, high)
    if arm == "none":
        controller = Plain(pilot)
    else:
        controller = Shield(lambda: pilot, certificate, fence, verify=arm == "shield")
    controller.reset(0, {"drone_type": kind, "scenario": scenario,
                         "control_dt": rule.n * rule.h})
    sensor = Sensor(error, random.Random(f"sensor/{seed}"), rule)

    closest = [math.inf] * 4
    # Sides it starts more than 1 m from: there the closest approach was flown.
    far = [gap > 1.0 for gap in (high - x, x - low, high - y, y - low)]
    crossed, steps, top_speed = False, 0, 0.0
    with CEngine().create(scenario, seed=seed) as world:
        for steps in range(1, STEPS + 1):
            obs = world.observations()[0]
            command = controller.step(sensor.read(obs, 0.5 * (low + high)))
            world.step({0: command})
            s = world.truth()[0]
            gaps = (high - s.x, s.x - low, high - s.y, s.y - low)
            closest = [min(a, b) for a, b in zip(closest, gaps)]
            top_speed = max(top_speed, abs(s.vx), abs(s.vy))
            touched = any(e.type == EV_COLLISION for e in world.events())
            if touched or min(gaps) < 0:
                crossed = True
                break
    return {"crossed": crossed, "steps": steps, "braked": sum(controller.braked),
            "closest": closest, "speed": top_speed,
            "flown": [c if f else math.inf for c, f in zip(closest, far)],
            "unfresh": getattr(controller, "unfresh", 0)}


def work(job):
    seed, combo, certificate, side_length = job
    quarter = json.loads(json.dumps(certificate))
    for name in ("alpha", "beta"):
        quarter["numbers"][name] = str(Fraction(quarter["numbers"][name]) / 4)
    return seed, combo, {arm: fly(seed, combo, arm,
                                  quarter if arm == "quarter" else certificate,
                                  side_length) for arm in ARMS}


def cost(certificate):
    """What the shield takes away: speed, and the room it needs to stop."""
    rule = Rule(certificate)
    reach = rule.reach(rule.B)          # from the reading to the fence, at full speed
    out = {"allowed_speed_per_axis": rule.B, "max_speed": rule.V,
           "allowed_diagonal": math.sqrt(2) * rule.B, "R_at_B": rule.reserve(rule.B),
           "brakes_when_reading_is_within": reach,
           "min_width": rule.min_width, "measured": {}}
    # One flight straight at a fence in calm air, to see the same on the engine.
    for name, error in (("exact readings", "exact"), ("optimistic errors", "optimistic")):
        fence = (2.0, 2.0, 62.0, 62.0)
        kind = {"radius": RADIUS, "max_speed": rule.V, "max_accel": rule.A,
                "response_time": rule.tau, "drag": rule.d,
                "sensors": {"position_noise": 0, "velocity_noise": 0,
                            "heading_noise": 0}}
        scenario = {"format": 1, "name": "cost", "model": 2, "world":
                    {"width": 64, "height": 64}, "time_limit": 1000,
                    "drone_types": {"q": kind},
                    "drones": [{"id": 0, "type": "q", "x": 5, "y": 32}]}

        class Straight(DroneController):
            def step(self, obs):
                return Command.velocity(FULL, 0.0)

        shield = Shield(Straight, certificate, fence)
        sensor = Sensor(error, random.Random(0), rule)
        first, closest, speed = None, math.inf, 0.0
        with CEngine().create(scenario) as world:
            for _ in range(1500):
                before = world.truth()[0]
                command = shield.step(sensor.read(world.observations()[0], 32.0))
                if shield.braked[-1] and first is None:
                    first = (fence[2] - before.x, before.vx)
                world.step({0: command})
                s = world.truth()[0]
                closest, speed = min(closest, fence[2] - s.x), max(speed, s.vx)
        out["measured"][name] = {"first_brake_distance": first[0],
                                 "speed_then": first[1], "top_speed": speed,
                                 "closest": closest}
    return out


def summary(results, arm):
    rows = [r[2][arm] for r in results]
    steps = sum(r["steps"] for r in rows)
    out = {"flights": len(rows), "crossed": sum(r["crossed"] for r in rows),
           "braking_share": sum(r["braked"] for r in rows) / steps,
           "unfresh": sum(r["unfresh"] for r in rows),
           "top_speed_per_axis": max(r["speed"] for r in rows),
           "closest": {side: min(r["closest"][i] for r in rows)
                       for i, side in enumerate(SIDES)},
           "approach": {side: min(r["flown"][i] for r in rows)
                        for i, side in enumerate(SIDES)}, "by": {}}
    for index, names in enumerate((CONTROLLERS, WINDS, ERRORS)):
        for name in names:
            group = [r[2][arm] for r in results if r[1][index] == name]
            if group:
                key = ("controller ", "wind ", "error ")[index] + name
                out["by"][key] = {
                    "flights": len(group),
                    "crossed": sum(r["crossed"] for r in group),
                    "braking_share": sum(r["braked"] for r in group)
                    / sum(r["steps"] for r in group),
                    "closest": min(min(r["flown"]) for r in group)}
    out["crossings"] = [{"seed": seed, "controller": c[0], "wind": c[1], "error": c[2],
                         "step": r[arm]["steps"], "depth": -min(r[arm]["closest"])}
                        for seed, c, r in results if r[arm]["crossed"]]
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    combos = [(c, w, e) for c in CONTROLLERS for w in WINDS for e in ERRORS]
    ap.add_argument("--flights", type=int, default=2160,
                    help=f"flights per arm, rounded up to a multiple of the "
                         f"{len(combos)} combinations (default 2160)")
    ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--seed", type=int, default=1, help="first seed")
    ap.add_argument("--fence", type=float, default=24.0, help="side of the fence, m")
    ap.add_argument("--certificate", default=str(CERTIFICATE))
    args = ap.parse_args()
    certificate = read_certificate(args.certificate)
    if any(checker.check(certificate).values()):
        print("the checker rejects this certificate: run checker.py")
        return 1
    began = time.time()
    rounds = -(-args.flights // len(combos))
    jobs = [(args.seed + r * len(combos) + k, combo, certificate, args.fence)
            for r in range(rounds) for k, combo in enumerate(combos)]
    with multiprocessing.Pool(args.jobs) as pool:
        results = pool.map(work, jobs, chunksize=8)
    arms = {arm: summary(results, arm) for arm in ARMS}
    price = cost(certificate)

    for arm in ARMS:
        a = arms[arm]
        print(f"{arm:<8} {a['crossed']:>5} of {a['flights']} crossed "
              f"({100 * a['crossed'] / a['flights']:.1f} %), braking "
              f"{100 * a['braking_share']:.1f} % of steps")
    a = arms["shield"]
    print("closest a shielded drone came, true position after each step:")
    for key, text in (("approach", "  to a side it started over 1 m from:"),
                      ("closest", "  all flights, starts at the fence too:")):
        print(f"{text} " + ", ".join(f"{side} {value:.4f} m"
                                     for side, value in a[key].items()))
    print(f"{'':28}{'shield':>8}{'none':>8}{'quarter':>9}   braking, closest flown (shield)")
    for key, row in a["by"].items():
        print(f"  {key:<26}{row['crossed']:>8}{arms['none']['by'][key]['crossed']:>8}"
              f"{arms['quarter']['by'][key]['crossed']:>9}   "
              f"{100 * row['braking_share']:5.1f} %  {row['closest']:.3f} m")
    for found in a["crossings"][:20]:
        print(f"SHIELDED DRONE CROSSED: {found}")
    print(f"cost: {price['allowed_speed_per_axis']:.3f} m/s per axis "
          f"({price['allowed_diagonal']:.2f} diagonal) instead of {price['max_speed']:g}; "
          f"R(B) = {price['R_at_B']:.2f} m; brakes when the reading is within "
          f"{price['brakes_when_reading_is_within']:.2f} m; fence at least "
          f"{price['min_width']} m")
    for name, m in price["measured"].items():
        print(f"  straight at a fence, {name}: first braked {m['first_brake_distance']:.2f} "
              f"m before it at {m['speed_then']:.2f} m/s, came to {m['closest']:.3f} m")
    ok = (a["flights"] >= args.flights and not a["crossed"] and not a["unfresh"]
          and arms["none"]["crossed"] >= 0.9 * arms["none"]["flights"]
          and arms["quarter"]["crossed"] > 0)
    print(("passed" if ok else "FAILED") + f" ({time.time() - began:.0f} s)")
    OUTPUT.mkdir(parents=True, exist_ok=True)
    (OUTPUT / "attack.json").write_text(json.dumps(
        {"arms": arms, "cost": price, "fence": args.fence, "passed": ok}, indent=2)
        + "\n", encoding="utf-8")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
