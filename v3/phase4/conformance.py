"""Flies the real engine one tick at a time and checks every drone tick against the
lemmas of the certificate: random and extreme clean commands, stops and holds, another
push of size D, wind that jumps between zones, the worst position readings.

The commands come from shield.Rule (clean, brake, hold, the braking formula). The
nominal flight here is stepped tick by tick, apart from the shield's formulas.

The push is made by adding D tau to the command that goes to the engine. It is left out
on ticks where that would need more motor than there is: a real push is not the motor's.
Exit 0 if nothing disagrees.
"""

import argparse
import json
import math
import multiprocessing
import random
import sys
import time

from shield import CERTIFICATE, HERE, Rule, read_certificate  # also sets sys.path
from aeroweave import Command
from aeroweave.cengine import CEngine

OUTPUT = HERE.parents[1] / "build" / "v3" / "phase4"
MARK = 5_000_000            # drone ticks, the pass mark
DRONES = 8
WORLD_TICKS = 800
CHUNK = 125_000             # drone ticks of one piece of work, so --jobs changes nothing
GAP = 1e-3                  # zones never touch, so wind vectors never add up twice
FLOAT = 1e-9                # this script's own rounding
CHECKS = ("command is clean", "airspeed limit", "velocity rule", "position rule",
          "Lemma 1: speed error", "Lemma 3: X grows", "Lemma 3: radius",
          "Lemma 4: |Y - xs|", "Lemma 4: |x - xs|", "Lemma 4: speed",
          "Lemma 4: command", "braking: reaches the hold in time",
          "braking: ticks and place as the formula says")


class Winds:
    """A wind field of zones, never stronger than asked, and the engine's own sum."""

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
                self.cells[i, j] = (target[0] - self.steady[0], target[1] - self.steady[1])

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
    """Chooses one drone's commands a control step at a time, and keeps its nominal
    flight: (x, y, vx, vy) and the bound bx on |X| at its last restart."""

    def __init__(self, rng, rule):
        self.rng, self.rule = rng, rule
        self.left, self.mode = 0, "random"
        self.nom = None
        self.push_angle = rng.uniform(0.0, 2.0 * math.pi)

    def restart(self, state):
        """A new plan from a fresh reading with the largest error (Lemma 5)."""
        rule, rng = self.rule, self.rng
        ex, ey = Winds.vector(rng, rule.E * (1 - 1e-9))
        vx, vy = (self.nom[2], self.nom[3]) if self.nom else (state.vx, state.vy)
        self.nom = [state.x + ex, state.y + ey, vx, vy]
        self.bx, self.ticks = rule.E + rule.lag, 0
        self.stop = None

    def begin(self, state):
        rule, rng = self.rule, self.rng
        self.mode = rng.choice(("random", "extreme", "stop", "stop", "bang-bang"))
        self.left = rng.choice((1, 2, 5, 20, 60)) if self.mode != "stop" else (
            rng.choice((40, 100, 200)))
        if rng.random() < 0.3:
            self.restart(state)
        if self.mode == "stop" and self.bx + self.ticks * rule.grow > rule.X0:
            self.restart(state)          # no plan starts above X0
        box = 2.0 * rule.S if self.mode == "random" else 100.0
        angle = rng.uniform(0.0, 2.0 * math.pi)
        self.target = (box * math.cos(angle), box * math.sin(angle))
        if self.mode == "random":
            self.target = (rng.uniform(-box, box), rng.uniform(-box, box))
        self.stop = None
        self.holding = False

    def command(self, state):
        """The command for the next n ticks."""
        rule, rng = self.rule, self.rng
        if self.nom is None:
            self.restart(state)
        if not self.left:
            self.begin(state)
        self.left -= 1
        x, y, vx, vy = self.nom
        if self.mode == "stop":
            if self.stop is None:
                ticks, sx, sy = rule.stop(x, y, vx, vy)
                self.stop = {"ticks": ticks, "sx": sx, "sy": sy, "after": 0}
            if not self.holding and math.hypot(vx, vy) <= rule.hold_speed:
                self.holding = True
                self.at = (x + rule.c * vx, y + rule.c * vy)
            if not self.holding:
                return rule.brake(vx, vy)
            sx, sy = self.at
            ax, ay = state.x + rule.c * state.vx - sx, state.y + rule.c * state.vy - sy
            far = math.hypot(ax, ay) or 1.0
            E = rule.E * (1 - 1e-9)
            kind = rng.random()
            if kind < 0.6:        # the reading that makes the command push outwards
                ex, ey = -E * ax / far, -E * ay / far
            elif kind < 0.8:
                ex, ey = Winds.vector(rng, E)
            else:
                ex, ey = E * (-1) ** self.left, 0.0
            return rule.hold(state.x + ex, state.y + ey, sx, sy)
        if self.mode == "bang-bang" and rng.random() < 0.25:
            self.target = (-self.target[0], -self.target[1])
        return rule.clean(self.target[0], self.target[1], vx, vy)

    def push(self, state):
        """A push of length D tau on the command, the worst or any direction."""
        rule, rng = self.rule, self.rng
        size = rule.D * rule.tau * (1 - 1e-9)
        x, y, vx, vy = self.nom
        X = (state.x - x + rule.c * (state.vx - vx), state.y - y + rule.c * (state.vy - vy))
        far = math.hypot(*X)
        draw = rng.random()
        if draw < 0.5 and far > 0.0:       # makes |X| grow fastest
            return size * X[0] / far, size * X[1] / far
        if draw < 0.9:                     # long one way: largest speed error
            return size * math.cos(self.push_angle), size * math.sin(self.push_angle)
        return Winds.vector(rng, size)


def work(job):
    seed, drone_ticks, certificate = job
    rule = Rule(certificate)
    rng = random.Random(f"conformance/{seed}")
    engine = CEngine()
    h, tau, d, A, V, n, c = (rule.h, rule.tau, rule.d, rule.A, rule.V, rule.n, rule.c)
    rho, eps, u = rule.rho, rule.eps, rule.u
    stats = {"drone_ticks": 0, "holding": 0, "braking": 0, "pushed": 0, "jumps": 0,
             "stops": 0, "worlds": 0, "speed_error": 0.0, "radius_used": 0.0,
             "hold_used": 0.0, "top_speed": 0.0, "motor_used": 0.0, "residual": 0.0}
    failures = {name: 0 for name in CHECKS}
    first = {}

    def wrong(name, **detail):
        failures[name] += 1
        first.setdefault(name, dict(detail, seed=seed, tick=stats["drone_ticks"]))

    while stats["drone_ticks"] < drone_ticks:
        winds = Winds(rng, rule.W)
        stats["worlds"] += 1
        kind = {"radius": 0.3, "max_speed": V, "max_accel": A, "response_time": tau,
                "drag": d, "sensors": {"position_noise": 0, "velocity_noise": 0,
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
                plan = [pilots[i].command(state[i]) for i in range(DRONES)]
                for k in range(1, n + 1):
                    sent = {}
                    pushes = []
                    for i in range(DRONES):
                        a, (tx, ty) = state[i], plan[i]
                        wx, wy = winds.at(a.x, a.y)
                        dx, dy = pilots[i].push(a)
                        need = math.hypot((tx + dx - a.vx) / tau + (a.vx - wx) * d,
                                          (ty + dy - a.vy) / tau + (a.vy - wy) * d)
                        if need > A or math.hypot(tx + dx, ty + dy) > V:
                            dx = dy = 0.0
                        else:
                            stats["pushed"] += 1
                        pushes.append((dx, dy, wx, wy))
                        sent[i] = Command.velocity(tx + dx, ty + dy)
                    world.step(sent)
                    after = world.truth()
                    for i in range(DRONES):
                        a, b, pilot = state[i], after[i], pilots[i]
                        (tx, ty), (dx, dy, wx, wy) = plan[i], pushes[i]
                        stats["drone_ticks"] += 1
                        if blown[i] is not None and blown[i] != (wx, wy):
                            stats["jumps"] += 1
                        blown[i] = (wx, wy)

                        need = math.hypot((tx - a.vx) / tau + (a.vx - wx) * d,
                                          (ty - a.vy) / tau + (a.vy - wy) * d)
                        stats["motor_used"] = max(stats["motor_used"], need)
                        if need > A or math.hypot(tx, ty) > rule.S + FLOAT:
                            wrong("command is clean", need=need, t=(tx, ty))
                        air = math.hypot(b.vx - wx, b.vy - wy)
                        if air > V - eps:
                            wrong("airspeed limit", air=air)
                        off = max(abs(b.vx - (rho * a.vx + (1 - rho) * (tx + dx))),
                                  abs(b.vy - (rho * a.vy + (1 - rho) * (ty + dy))))
                        stats["residual"] = max(stats["residual"], off)
                        if off > eps:
                            wrong("velocity rule", off=off)
                        off = max(abs(b.x - (a.x + b.vx * h)), abs(b.y - (a.y + b.vy * h)))
                        if off > eps:
                            wrong("position rule", off=off)

                        nom = pilot.nom
                        nom[2] = rho * nom[2] + (1 - rho) * tx
                        nom[3] = rho * nom[3] + (1 - rho) * ty
                        nom[0] += h * nom[2]
                        nom[1] += h * nom[3]
                        pilot.ticks += 1
                        ex, ey = b.vx - nom[2], b.vy - nom[3]
                        err = math.hypot(ex, ey)
                        stats["speed_error"] = max(stats["speed_error"], err)
                        stats["top_speed"] = max(stats["top_speed"], math.hypot(b.vx, b.vy))
                        if err > rule.Z + FLOAT:
                            wrong("Lemma 1: speed error", error=err)
                        X = math.hypot(b.x - nom[0] + c * ex, b.y - nom[1] + c * ey)
                        bound = pilot.bx + pilot.ticks * rule.grow
                        if X > bound + FLOAT:
                            wrong("Lemma 3: X grows", X=X, bound=bound)
                        far = math.hypot(b.x - nom[0], b.y - nom[1])
                        stats["radius_used"] = max(stats["radius_used"],
                                                   far - bound - rule.lag)
                        if far > bound + rule.lag + FLOAT:
                            wrong("Lemma 3: radius", far=far, radius=bound + rule.lag)

                        if pilot.mode != "stop":
                            continue
                        stop = pilot.stop
                        if not pilot.holding:
                            stats["braking"] += 1
                            stop["after"] += 1
                            if stop["after"] > rule.N:
                                wrong("braking: reaches the hold in time", ticks=stop["after"])
                            continue
                        stats["holding"] += 1
                        sx, sy = pilot.at
                        if stop["after"] is not None:
                            stats["stops"] += 1
                            if (stop["after"] > stop["ticks"] or math.hypot(
                                    sx - stop["sx"], sy - stop["sy"]) > rule.slack):
                                wrong("braking: ticks and place as the formula says",
                                      ticks=(stop["after"], stop["ticks"]))
                            stop["after"] = None
                        Y = math.hypot(b.x + c * b.vx - sx, b.y + c * b.vy - sy)
                        off = math.hypot(b.x - sx, b.y - sy)
                        stats["hold_used"] = max(stats["hold_used"], off)
                        if Y > rule.R + FLOAT:
                            wrong("Lemma 4: |Y - xs|", Y=Y)
                        if off > rule.disc + FLOAT:
                            wrong("Lemma 4: |x - xs|", off=off)
                        if math.hypot(b.vx, b.vy) > u + rule.Z + FLOAT:
                            wrong("Lemma 4: speed", speed=math.hypot(b.vx, b.vy))
                        if math.hypot(tx, ty) > u + FLOAT:
                            wrong("Lemma 4: command", t=(tx, ty))
                    state = after
    return stats, failures, first


def run(ticks, jobs, seed, certificate):
    """(stats, failures, first examples) over `jobs` processes."""
    work_list = [(seed * 1000 + j, min(CHUNK, ticks - j * CHUNK), certificate)
                 for j in range(-(-ticks // CHUNK))]
    if jobs == 1:
        parts = [work(work_list[0])]
    else:
        with multiprocessing.Pool(jobs) as pool:
            parts = pool.map(work, work_list, chunksize=1)
    total, failures, first = {}, {name: 0 for name in CHECKS}, {}
    largest = ("speed_error", "radius_used", "hold_used", "top_speed", "motor_used",
               "residual")
    for stats, bad, examples in parts:
        for key, value in stats.items():
            total[key] = (max(total.get(key, 0), value) if key in largest
                          else total.get(key, 0) + value)
        for name, count in bad.items():
            failures[name] += count
        for name, example in examples.items():
            first.setdefault(name, example)
    return total, failures, first


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--ticks", type=int, default=MARK,
                    help=f"drone ticks in total (default {MARK})")
    ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--certificate", default=str(CERTIFICATE))
    args = ap.parse_args()
    certificate = read_certificate(args.certificate)
    began = time.time()
    total, failures, first = run(args.ticks, max(1, min(args.jobs, 4)), args.seed,
                                 certificate)
    rule = Rule(certificate)
    agreed = not any(failures.values())
    enough = total["drone_ticks"] >= MARK
    print(f"drone ticks {total['drone_ticks']}, worlds {total['worlds']}, "
          f"braking {total['braking']}, holding {total['holding']}, stops {total['stops']}")
    print(f"pushed {total['pushed']}, wind jumps under a drone {total['jumps']}")
    print(f"largest speed {total['top_speed']:.4f} m/s; speed error "
          f"{total['speed_error']:.6f} of Z {rule.Z:.6f}")
    print(f"motor used {total['motor_used']:.4f} of {rule.A:g}; hold {total['hold_used']:.4f} "
          f"of disc {rule.disc:.4f} m; residual {total['residual']:.2g}")
    for name, count in failures.items():
        print(f"  {name:<46}" + ("ok" if not count else
                                 f"FAILED {count} times, first {first[name]}"))
    print(("all ticks agree" if agreed else "DISAGREEMENT")
          + ("" if enough else f"; fewer drone ticks than the mark ({MARK}), mark b not met")
          + f" ({time.time() - began:.0f} s)")
    OUTPUT.mkdir(parents=True, exist_ok=True)
    (OUTPUT / "conformance.json").write_text(json.dumps(
        {"seed": args.seed, "stats": total, "failures": failures, "first": first,
         "passed": agreed and enough}, indent=2) + "\n", encoding="utf-8")
    return 0 if agreed and enough else 1


if __name__ == "__main__":
    sys.exit(main())
