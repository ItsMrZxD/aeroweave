"""Flies the real engine at 200 control steps a second and checks every tick against
the lemmas behind the certificate: random and extreme commands, the shield's braking
commands from readings with the worst speed errors, wind that jumps between zones.

A "segment" is the n ticks of one control step of the shield, one command held.
Exit 0 if nothing disagrees.
"""

import argparse
import json
import math
import multiprocessing
import random
import sys
import time
from decimal import Decimal, localcontext
from pathlib import Path

from shield import CERTIFICATE, Rule, read_certificate  # also sets sys.path
from aeroweave import Command
from aeroweave.cengine import CEngine

OUTPUT = Path(__file__).resolve().parents[3] / "build" / "v3" / "proof"
DRONES = 8
WORLD_TICKS = 800          # ticks per world, then a new world
SAMPLE = 997               # every so many drone-ticks, redo the tick with 40 digits
GAP = 1e-3                 # zones never touch, so wind vectors never add up twice
CHECKS = ("speed box", "velocity rule", "position rule", "change per tick",
          "shield bound on v", "shield bound on x", "braking has s = 1",
          "braking formula", "braking stays in reserve", "reserve after the step",
          "velocity rule, 40 digits")


class Winds:
    """A wind field of zones, and the same sum the engine makes."""

    def __init__(self, rng, strongest, kind=None, span=(50.0, 150.0)):
        most = strongest * (1 - 1e-9)     # rounding must not push the sum past W
        self.kind = kind or rng.choice(("stripes-x", "stripes-y", "checker", "random",
                                        "fine"))
        # "fine": stripes so narrow that a moving drone's wind flips every few ticks.
        fine = self.kind == "fine"
        if fine:
            self.kind = "stripes-x"
        self.cell = rng.uniform(0.08, 0.15) if fine else rng.uniform(4.0, 7.0)
        self.count = math.ceil((span[1] - span[0]) / self.cell)
        self.low = 0.5 * (span[0] + span[1] - self.count * self.cell)
        self.width = self.cell - GAP
        self.steady = self.vector(rng, rng.choice((0.0, 0.5, 1.0)) * most)
        first = self.vector(rng, most)
        self.cells = {}
        for i in range(1 if self.kind == "stripes-y" else self.count):
            for j in range(1 if self.kind == "stripes-x" else self.count):
                sign = -1.0 if (i + j) % 2 else 1.0
                target = ((sign * first[0], sign * first[1]) if self.kind != "random"
                          else self.vector(rng, most if rng.random() < 0.8
                                           else rng.uniform(0, most)))
                self.cells[i, j] = (target[0] - self.steady[0],
                                    target[1] - self.steady[1])

    @staticmethod
    def vector(rng, length):
        angle = rng.uniform(0.0, 2.0 * math.pi)
        return length * math.cos(angle), length * math.sin(angle)

    def scenario(self):
        long = self.count * self.cell
        zones = []
        for (i, j), wind in self.cells.items():
            shape = {"type": "rect", "x": self.low + i * self.cell,
                     "y": self.low + j * self.cell, "w": self.width, "h": self.width}
            if self.kind == "stripes-x":
                shape["h"] = long
            if self.kind == "stripes-y":
                shape["w"] = long
            zones.append({"shape": shape, "wind": list(wind)})
        return {"steady": list(self.steady), "zones": zones}

    def at(self, x, y):
        i = math.floor((x - self.low) / self.cell)
        j = math.floor((y - self.low) / self.cell)
        in_x = in_y = True
        if self.kind == "stripes-x":
            j = 0
        else:
            low = self.low + j * self.cell
            in_y = low <= y <= low + self.width
        if self.kind == "stripes-y":
            i = 0
        else:
            low = self.low + i * self.cell
            in_x = low <= x <= low + self.width
        zone = self.cells.get((i, j)) if in_x and in_y else None
        if zone is None:
            return self.steady
        return self.steady[0] + zone[0], self.steady[1] + zone[1]


class Pilot:
    """Chooses one drone's commands, a segment at a time."""

    def __init__(self, rng, rule):
        self.rng, self.rule = rng, rule
        self.left = 0

    def command(self, v):
        """(tx, ty, (side x, side y), (vmx, vmy)); side 0 = that axis not braking."""
        rng, rule = self.rng, self.rule
        if not self.left:
            self.left = rng.choice((1, 2, 5, 20, 60))
            self.mode = rng.choice(("any", "corner", "corner", "brake", "brake", "stop"))
            box = rule.B
            self.target = ((rng.choice((-box, box)), rng.choice((-box, box)))
                           if self.mode == "corner"
                           else (rng.uniform(-box, box), rng.uniform(-box, box)))
            if self.mode == "stop":
                self.target = (0.0, 0.0)
            self.sides = rng.choice([(a, b) for a in (-1, 0, 1) for b in (-1, 0, 1)
                                     if a or b])
        self.left -= 1
        vm = tuple(value + rule.Ev * rng.choice((-1.0, 1.0, rng.uniform(-1, 1)))
                   for value in v)
        if self.mode != "brake":
            return self.target[0], self.target[1], (0, 0), vm
        t = [side * rule.brake(side * reading) if side else rule.cut(reading)
             for side, reading in zip(self.sides, vm)]
        return t[0], t[1], self.sides, vm


def exact_residual(exact, before, after, t, w):
    """How far a real tick is from exact arithmetic (40 digits, spec parameters)."""
    with localcontext() as context:
        context.prec = 40
        h, tau, d, most = (Decimal(exact[k].numerator) / Decimal(exact[k].denominator)
                           for k in ("h", "tau", "d", "A"))
        v = [Decimal(before.vx), Decimal(before.vy)]
        air = [v[i] - Decimal(w[i]) for i in range(2)]
        demand = [(Decimal(t[i]) - v[i]) / tau + air[i] * d for i in range(2)]
        length = (demand[0] ** 2 + demand[1] ** 2).sqrt()
        s = Decimal(1) if length <= most else most / length
        new = [v[i] + (s * demand[i] - air[i] * d) * h for i in range(2)]
        real = (Decimal(after.vx), Decimal(after.vy))
        place = (Decimal(before.x), Decimal(before.y))
        moved = (Decimal(after.x), Decimal(after.y))
        return float(max(max(abs(real[i] - new[i]),
                             abs(moved[i] - place[i] - real[i] * h)) for i in range(2)))


def work(job):
    seed, ticks, certificate = job
    rule = Rule(certificate)
    rng = random.Random(f"conformance/{seed}")
    engine = CEngine()
    h, tau, d, A, eps, top, g, Ev, n = (rule.h, rule.tau, rule.d, rule.A, rule.eps,
                                        rule.top, rule.g, rule.Ev, rule.n)
    rho = 1.0 - h / tau
    powers = [rho ** k for k in range(n + 1)]
    stats = {"world_ticks": 0, "drone_ticks": 0, "braking": 0, "saturated": 0,
             "jumps": 0, "sampled": 0, "residual": 0.0, "residual_40": 0.0,
             "speed": 0.0, "wind": 0.0, "tightest": -math.inf, "worlds": 0}
    failures = {name: 0 for name in CHECKS}
    first = {}

    def wrong(name, **detail):
        failures[name] += 1
        first.setdefault(name, dict(detail, seed=seed, tick=stats["world_ticks"]))

    while stats["world_ticks"] < ticks:
        winds = Winds(rng, rule.W)
        stats["worlds"] += 1
        kind = {"radius": 0.3, "max_speed": rule.V, "max_accel": A,
                "response_time": tau, "drag": d,
                "sensors": {"position_noise": 0, "velocity_noise": 0,
                            "heading_noise": 0}}
        scenario = {"format": 1, "name": "conformance", "model": 2, "control_hz": 200,
                    "world": {"width": 200, "height": 200}, "time_limit": 1000,
                    "collisions": "ignore", "drone_types": {"q": kind},
                    "drones": [{"id": i, "type": "q", "x": rng.uniform(80, 120),
                                "y": rng.uniform(80, 120)} for i in range(DRONES)],
                    "wind": winds.scenario()}
        pilots = [Pilot(rng, rule) for _ in range(DRONES)]
        with engine.create(scenario, seed=seed) as world:
            state = world.truth()
            blown = [None] * DRONES
            for _ in range(WORLD_TICKS // n):
                plan = [pilots[i].command((s.vx, s.vy)) for i, s in enumerate(state)]
                commands = {i: Command.velocity(p[0], p[1]) for i, p in enumerate(plan)}
                start = state
                reach = [[[0.0, 0.0], [0.0, 0.0]] for _ in range(DRONES)]   # sum u_j h
                for k in range(1, n + 1):
                    world.step(commands)
                    after = world.truth()
                    stats["world_ticks"] += 1
                    for i in range(DRONES):
                        a, b, s0 = state[i], after[i], start[i]
                        tx, ty, sides, vm = plan[i]
                        stats["drone_ticks"] += 1
                        wx, wy = winds.at(a.x, a.y)
                        if blown[i] is not None and blown[i] != (wx, wy):
                            stats["jumps"] += 1
                        blown[i] = (wx, wy)
                        stats["wind"] = max(stats["wind"], math.hypot(wx, wy))

                        dx = (tx - a.vx) / tau + (a.vx - wx) * d
                        dy = (ty - a.vy) / tau + (a.vy - wy) * d
                        length = math.hypot(dx, dy)
                        s = 1.0 if length <= A else A / length
                        stats["saturated"] += s < 1.0
                        m1, m2 = s * h / tau, (1.0 - s) * d * h
                        keep = 1.0 - m1 - m2
                        off = max(abs(b.vx - (keep * a.vx + m1 * tx + m2 * wx)),
                                  abs(b.vy - (keep * a.vy + m1 * ty + m2 * wy)))
                        stats["residual"] = max(stats["residual"], off)
                        if off > eps:
                            wrong("velocity rule", off=off)
                        off = max(abs(b.x - (a.x + b.vx * h)), abs(b.y - (a.y + b.vy * h)))
                        if off > eps:
                            wrong("position rule", off=off)
                        speed = max(abs(b.vx), abs(b.vy))
                        stats["speed"] = max(stats["speed"], speed)
                        if speed > top:
                            wrong("speed box", speed=speed)
                        if max(abs(b.vx - a.vx), abs(b.vy - a.vy)) > g + eps:
                            wrong("change per tick")

                        # The shield's bounds, for any command, on all four sides.
                        for axis, v0, vk, moved in ((0, s0.vx, b.vx, b.x - s0.x),
                                                    (1, s0.vy, b.vy, b.y - s0.y)):
                            for j, side in ((0, 1), (1, -1)):
                                u = min(side * vm[axis] + Ev + k * (g + eps), top)
                                reach[i][axis][j] += max(u, 0.0) * h
                                if side * vk > u:
                                    wrong("shield bound on v", by=side * vk - u)
                                if side * moved > reach[i][axis][j] + k * eps:
                                    wrong("shield bound on x", v=v0, moved=moved)
                        if not any(sides):
                            continue
                        stats["braking"] += 1
                        if s < 1.0:
                            wrong("braking has s = 1", length=length)
                        for t, v0, vk in ((tx, s0.vx, b.vx), (ty, s0.vy, b.vy)):
                            off = abs(vk - (t + (v0 - t) * powers[k]))
                            if off > k * eps:
                                wrong("braking formula", off=off)
                        for side, v0, vk, moved in (
                                (sides[0], s0.vx, b.vx, b.x - s0.x),
                                (sides[1], s0.vy, b.vy, b.y - s0.y)):
                            if not side:
                                continue
                            room = rule.reserve(side * v0)
                            if side * moved > room:
                                wrong("braking stays in reserve", by=side * moved - room)
                            if k == n:
                                over = side * moved + rule.reserve(side * vk) - room
                                stats["tightest"] = max(stats["tightest"], over)
                                if over > 0.0:
                                    wrong("reserve after the step", by=over, v=v0)
                    if stats["drone_ticks"] // SAMPLE != stats["sampled"]:
                        stats["sampled"] = stats["drone_ticks"] // SAMPLE
                        i = rng.randrange(DRONES)
                        a = state[i]
                        off = exact_residual(rule.p, a, after[i], plan[i][:2],
                                             winds.at(a.x, a.y))
                        stats["residual_40"] = max(stats["residual_40"], off)
                        if off > eps:
                            wrong("velocity rule, 40 digits", off=off)
                    state = after
    return stats, failures, first


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--ticks", type=int, default=1_000_000,
                    help="world ticks in total, each with 8 drones (default 1000000)")
    ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--certificate", default=str(CERTIFICATE))
    args = ap.parse_args()
    certificate = read_certificate(args.certificate)
    began = time.time()
    share = -(-args.ticks // args.jobs)
    jobs = [(args.seed * 1000 + j, share, certificate) for j in range(args.jobs)]
    with multiprocessing.Pool(args.jobs) as pool:
        parts = pool.map(work, jobs)
    total, failures, first = {}, {name: 0 for name in CHECKS}, {}
    for stats, bad, examples in parts:
        for key, value in stats.items():
            if key in ("residual", "residual_40", "speed", "wind", "tightest"):
                total[key] = max(total.get(key, -math.inf), value)
            else:
                total[key] = total.get(key, 0) + value
        for name, count in bad.items():
            failures[name] += count
        for name, example in examples.items():
            first.setdefault(name, example)
    agreed = not any(failures.values())
    print(f"world ticks {total['world_ticks']}, drone ticks {total['drone_ticks']}, "
          f"worlds {total['worlds']}")
    print(f"braking drone ticks {total['braking']}, motor-limited {total['saturated']}, "
          f"wind jumps under a drone {total['jumps']}")
    print(f"largest speed per axis {total['speed']:.6f} m/s, largest wind "
          f"{total['wind']:.6f} m/s")
    print(f"largest distance from the rule: {total['residual']:.3g} (floats), "
          f"{total['residual_40']:.3g} (40 digits, {total['sampled']} ticks); "
          f"eps = {float(Rule(certificate).eps):g}")
    print(f"closest a braking step came to using up the reserve: "
          f"{-total['tightest']:.3g} m")
    for name, count in failures.items():
        print(f"  {name:<28}" + ("ok" if not count else f"FAILED {count} times, "
                                 f"first {first[name]}"))
    print(("all ticks agree" if agreed else "DISAGREEMENT") +
          f" ({time.time() - began:.0f} s)")
    OUTPUT.mkdir(parents=True, exist_ok=True)
    (OUTPUT / "conformance.json").write_text(json.dumps(
        {"stats": total, "failures": failures, "first": first}, indent=2) + "\n",
        encoding="utf-8")
    return 0 if agreed and total["world_ticks"] >= args.ticks else 1


if __name__ == "__main__":
    sys.exit(main())
