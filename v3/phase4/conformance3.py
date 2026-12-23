"""Checks Lemmas B1 to B5 against real engine ticks (model 3, control_hz 200).

Tube: drones fly commands at the edge of what the levels allow, in wind that jumps between
zones. The shield's nominal copy flies the same commands. After every tick the truth must
be what the bounds say: inside the level used, within Z of the nominal (speed, thrust
size and direction, and the length of a path), and |X| and the place within their bounds.
The engine's thrust is read back from two speeds in a row, and must follow the rule.

Holding: whole shields hold for at least 60 s with readings off by E and jumping wind.
The drone must stay in its disc, |X| below its bound, commands at most u.

Exit 0 only with no disagreement and at least 5,000,000 drone ticks (mark b).
"""

import argparse
import json
import math
import multiprocessing
import random
import sys
import time
from dataclasses import replace

from conformance import OUTPUT, Winds
from shield3 import CERTIFICATE, Rule, Shield, read_certificate  # also sets sys.path
import space
from aeroweave import Command, DroneController
from aeroweave.cengine import CEngine

MARK = 5_000_000
CHUNK = 100_000             # drone ticks of one world, so --jobs does not change results
HOLD_SHARE = 0.2            # of them flown by whole shields
DRONES = 8
TOL = 1e-9
CHECKS = ("engine rule", "truth inside the level", "speed within iv Z", "size within iy Z",
          "direction within iy Z / g", "path to the truth at most Z", "|X| within its bound",
          "place within |X| + spread Z", "hold: inside the disc",
          "hold: |X| within BX", "hold: command at most u", "hold: inside level 0",
          "hold: speed within iv Z", "hold: no alarm")


def norm(a):
    return math.sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2])


def angle(a, b):
    cross = (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])
    return math.atan2(norm(cross), a[0] * b[0] + a[1] * b[1] + a[2] * b[2])


def path_length(rule, v0, f0, v1, f1):
    """The length, in the certificate's norm, of one path from (v0, f0) to (v1, f1):
    speed and thrust size straight, direction on the great circle. It is no shorter than
    the distance of the two states."""
    F0, F1 = norm(f0), norm(f1)
    a = [c / F0 for c in f0]
    b = [c / F1 for c in f1]
    turn = angle(a, b)
    side = [b[i] - a[i] * math.cos(turn) for i in range(3)]
    long = norm(side)
    side = [c / long for c in side] if long > 1e-15 else [0.0, 0.0, 0.0]
    dv = [v1[i] - v0[i] for i in range(3)]
    total = 0.0
    for part in range(4):
        t = (part + 0.5) / 4
        c, s = math.cos(turn * t), math.sin(turn * t)
        y = [(a[i] * c + side[i] * s) * (F1 - F0)
             + rule.g * turn * (side[i] * c - a[i] * s) for i in range(3)]
        total += math.sqrt(max(0.0, sum(rule.p * dv[i] ** 2 + 2 * rule.r * dv[i] * y[i]
                                        + y[i] ** 2 for i in range(3)))) / 4
    return total


def inside(rule, lv, v, f, t, w):
    """Is the true state, with the thrust it wants, inside the level's region?"""
    fw = ((t[0] - v[0]) / rule.tau + (v[0] - w[0]) * rule.d,
          (t[1] - v[1]) / rule.tau + (v[1] - w[1]) * rule.d,
          (0.0 - v[2]) / rule.tau + v[2] * rule.d + rule.g)
    F, Fw = norm(f), norm(fw)
    return (math.hypot(f[0], f[1]) <= lv["sine"] * F and math.hypot(fw[0], fw[1]) <= lv["sine"] * Fw
            and angle(f, fw) <= lv["th"] and lv["lo"] <= min(F, Fw) and max(F, Fw) <= lv["hi"]
            and max(F, Fw) <= lv["ratio"] * min(F, Fw))


def thrust_after(rule, v, f, t, w):
    """The engine's rule with wind: the thrust after one tick."""
    fw = ((t[0] - v[0]) / rule.tau + (v[0] - w[0]) * rule.d,
          (t[1] - v[1]) / rule.tau + (v[1] - w[1]) * rule.d,
          (0.0 - v[2]) / rule.tau + v[2] * rule.d + rule.g)
    F, Fw = norm(f), norm(fw)
    size = F + (rule.su if Fw > F else rule.sd) * (Fw - F)
    u = [(1 - rule.k) * f[i] / F + rule.k * fw[i] / Fw for i in range(3)]
    long = norm(u)
    return [size * c / long for c in u]


def thrust_of(rule, v0, v1, w):
    """The thrust that took the speed from v0 to v1 in one tick."""
    return [(v1[0] - v0[0]) / rule.h + (v0[0] - w[0]) * rule.d,
            (v1[1] - v0[1]) / rule.h + (v0[1] - w[1]) * rule.d,
            (v1[2] - v0[2]) / rule.h + v0[2] * rule.d + rule.g]


def scenario(rng, places, strongest, kind):
    winds = Winds(rng, strongest, kind, span=(0.0, 200.0))
    plain = {"position_noise": 0, "velocity_noise": 0, "heading_noise": 0}
    return winds, {"format": 1, "name": "conformance3", "model": 3, "control_hz": 200,
                   "time_limit": 100000, "start_altitude": 100,
                   "world": {"width": 200, "height": 200, "ceiling": 400},
                   "drone_types": {"q": {"radius": 0.3, "sensors": plain}},
                   "wind": winds.scenario(),
                   # each drone at its own height, so that they never meet
                   "drones": [{"id": i, "type": "q", "x": x, "y": y, "z": 100.0 + 8.0 * i}
                              for i, (x, y) in enumerate(places)]}


class Count:
    def __init__(self):
        self.stats = {"tube_ticks": 0, "hold_ticks": 0, "worlds": 0, "wind_jumps": 0,
                      "pulls": 0, "stuck": 0, "top_speed": 0.0, "Z_top": 0.0, "speed_used": 0.0,
                      "path_used": 0.0, "X_used": 0.0, "disc_used": 0.0, "u_used": 0.0,
                      "residual": 0.0}
        self.bad = {name: 0 for name in CHECKS}
        self.first = {}

    def check(self, name, holds, what):
        if not holds:
            self.bad[name] += 1
            self.first.setdefault(name, what)

    def most(self, name, value):
        if value > self.stats[name]:
            self.stats[name] = value


class Pushy:
    """Commands for the tube test: far, hard, jerky, or stopping."""

    def __init__(self, rng):
        self.rng, self.left, self.mode, self.aim = rng, 0, "stop", (0.0, 0.0)

    def tries(self, rule, s, x, y):
        """Commands to try, the boldest first. The last ones always calm things."""
        rng = self.rng
        if not self.left:
            self.mode = rng.choice(("push", "cruise", "stop", "jitter", "cruise", "push"))
            self.left = rng.randint(1, 30) if self.mode == "jitter" else rng.randint(20, 600)
            a, size = rng.uniform(0, 2 * math.pi), rng.uniform(0, 1) ** 0.5
            self.aim = (size * math.cos(a), size * math.sin(a))
        self.left -= 1
        if math.hypot(x - 100.0, y - 100.0) > 70.0:          # come back
            self.aim = space.towards((x, y), (100.0, 100.0))
        ax, ay = self.aim
        if self.mode in ("push", "jitter"):
            want = 5.0 if self.mode == "push" else 3.0
            wx, wy = want * ax, want * ay
            if math.hypot(s.vx, s.vy) > 8.0:
                wx, wy = -2.0 * s.vx / 8.0, -2.0 * s.vy / 8.0
            yield (s.vx + rule.tau * (wx - s.vx * rule.d), s.vy + rule.tau * (wy - s.vy * rule.d))
        if self.mode == "cruise":
            yield rule.toward(s, 8.0 * ax, 8.0 * ay)
        yield rule.braking(s)
        yield s.vx, s.vy


def tube(rule, seed, ticks, count):
    rng = random.Random(f"tube/{seed}")
    places = [(70.0 + 20 * (i % 4), 80.0 + 40 * (i // 4)) for i in range(DRONES)]
    winds, sc = scenario(rng, places, rule.W, None)
    pilots = [Pushy(random.Random(f"pilot/{seed}/{i}")) for i in range(DRONES)]
    count.stats["worlds"] += 1
    with CEngine().create(sc, seed=seed) as world:
        truth = world.truth()
        nominal, thrust, winds_now = [], [], []
        for i, t in enumerate(truth):
            a, far = rng.uniform(0, 2 * math.pi), rule.E * (1 - 1e-9)
            nominal.append(rule.rest(t.x + far * math.cos(a), t.y + far * math.sin(a)))
            thrust.append([0.0, 0.0, rule.g])
            winds_now.append(winds.at(t.x, t.y))
        alive = [True] * DRONES
        for _ in range(ticks // DRONES):
            sent, used, level = {}, {}, {}
            for i, s in enumerate(nominal):
                if not alive[i]:
                    continue
                for tx, ty in pilots[i].tries(rule, s, truth[i].x, truth[i].y):
                    long = math.hypot(tx, ty)
                    if long > 9.0:
                        tx, ty = tx / long * 9.0, ty / long * 9.0
                    # Take it only if braking can still follow.
                    after = s.copy()
                    if rule.one(after, tx, ty) and rule.one(after, *rule.braking(after)):
                        level[i], used[i] = rule.one(s, tx, ty), (tx, ty)
                        sent[i] = Command.velocity(tx, ty)
                        break
                else:                           # the pilot flew itself into a corner
                    alive[i] = False
                    count.stats["stuck"] += 1
            before = truth
            world.step(sent)
            truth = world.truth()
            for i in sent:
                old, new, s, lv = before[i], truth[i], nominal[i], level[i]
                where = f"seed {seed} drone {i} tick {count.stats['tube_ticks']}"
                w = winds.at(old.x, old.y)
                count.stats["wind_jumps"] += math.hypot(w[0] - winds_now[i][0],
                                                        w[1] - winds_now[i][1]) > 0.5
                winds_now[i] = w
                v0, v1 = (old.vx, old.vy, old.vz), (new.vx, new.vy, new.vz)
                f0, f1 = thrust[i], thrust_of(rule, v0, v1, w)
                count.check("truth inside the level", inside(rule, lv, v0, f0, used[i], w), where)
                want = thrust_after(rule, v0, f0, used[i], w)
                residual = max(abs(want[j] - f1[j]) for j in range(3))
                count.most("residual", residual)
                count.check("engine rule", residual < 1e-8, where)
                thrust[i] = f1
                vbar, fbar = (s.vx, s.vy, s.vz), (s.fx, s.fy, s.fz)
                dv = (v1[0] - s.vx, v1[1] - s.vy, v1[2] - s.vz)
                count.check("speed within iv Z", norm(dv) <= rule.iv * s.Z + TOL, where)
                count.check("size within iy Z",
                            abs(norm(f1) - norm(fbar)) <= rule.iy * s.Z + TOL, where)
                count.check("direction within iy Z / g",
                            angle(f1, fbar) <= rule.iy * s.Z / rule.g + TOL, where)
                long = path_length(rule, vbar, fbar, v1, f1)
                count.check("path to the truth at most Z", long <= s.Z + 1e-7, where)
                lag = (1 - rule.k) * rule.G
                X = math.hypot(new.x - s.x + rule.c * dv[0] + lag * (f1[0] - s.fx),
                               new.y - s.y + rule.c * dv[1] + lag * (f1[1] - s.fy))
                count.check("|X| within its bound", X <= s.X + TOL, where)
                count.check("place within |X| + spread Z",
                            math.hypot(new.x - s.x, new.y - s.y) <= s.X + rule.spread * s.Z + TOL,
                            where)
                count.stats["tube_ticks"] += 1
                count.most("top_speed", math.hypot(new.vx, new.vy))
                count.most("Z_top", s.Z)
                count.most("speed_used", norm(dv) / (rule.iv * s.Z))
                count.most("path_used", long / s.Z)
                count.most("X_used", X / s.X)
                # A drone far from the start has a large |X|: begin again from a reading.
                if s.X > 3.0:
                    s.x, s.y, s.X = new.x, new.y, rule.E + rule.spread * s.Z


class Ask(DroneController):
    """Flies somewhere for a while, then asks for nothing."""

    def __init__(self, ax, ay, steps):
        self.ask, self.left = (ax, ay), steps

    def step(self, obs):
        self.left -= 1
        return Command.velocity(*(self.ask if self.left >= 0 else (0.0, 0.0)))


class Counted(Shield):
    """A shield that takes no new plan once its controller asks for nothing, so that one
    hold lasts, and counts the pulls."""

    pulls = 0

    def choose(self, ax, ay, xm, ym):
        return None if self.inner.left < 0 else super().choose(ax, ay, xm, ym)

    held = False

    def hold(self, xm, ym):
        self.held = True
        rho = self.rule.rho + (self.plan.bound - self.rule.BX)
        self.pulls += math.hypot(xm - self.state.x, ym - self.state.y) > rho
        return super().hold(xm, ym)


def holding(rule, certificate, seed, ticks, count):
    rng = random.Random(f"hold/{seed}")
    places = [(30.0 + 45 * (i % 4), 60.0 + 80 * (i // 4)) for i in range(DRONES)]
    winds, sc = scenario(rng, places, rule.W, rng.choice(("fine", "checker", "random")))
    walls = space.Walls((0.0, 0.0, 200.0, 200.0), [])
    book = space.Book(walls)
    modes, angles, shields = [], [], []
    for i in range(DRONES):
        moving = rng.random() < 0.5
        ask = Ask(rng.uniform(-5, 5), rng.uniform(-5, 5), rng.randint(20, 150) if moving else 0)
        shield = Counted(lambda a=ask: a, book, certificate)
        shield.reset(i, {"drone_type": sc["drone_types"]["q"], "scenario": sc,
                         "control_dt": rule.step_time})
        shields.append(shield)
        modes.append(("constant", "outward", "random", "alternating", "turning")[(seed + i) % 5])
        angles.append(rng.uniform(0, 2 * math.pi))
    count.stats["worlds"] += 1
    far = rule.E * (1 - 1e-9)
    lv = rule.levels[0]
    with CEngine().create(sc, seed=seed) as world:
        truth = world.truth()
        thrust = [[0.0, 0.0, rule.g] for _ in range(DRONES)]
        sent = {}
        for tick in range(ticks // DRONES):
            if tick % rule.n == 0:
                observed = world.observations()
                for i, shield in enumerate(shields):
                    a = angles[i]
                    if modes[i] == "random":
                        a = angles[i] = rng.uniform(0, 2 * math.pi)
                    elif modes[i] == "alternating":
                        a = angles[i] = angles[i] + math.pi
                    elif modes[i] == "turning":
                        a = angles[i] = angles[i] + 0.01
                    elif modes[i] == "outward" and shield.plan is not None:
                        dx, dy = space.towards((shield.plan.xs, shield.plan.ys),
                                               (truth[i].x, truth[i].y))
                        a = math.atan2(dy, dx)
                    obs = replace(observed[i], x=observed[i].x + far * math.cos(a),
                                  y=observed[i].y + far * math.sin(a))
                    sent[i] = shield.step(obs)
            before = truth
            world.step(sent)
            truth = world.truth()
            for i, shield in enumerate(shields):
                old, new, where = before[i], truth[i], f"seed {seed} drone {i} tick {tick}"
                w = winds.at(old.x, old.y)
                v0, v1 = (old.vx, old.vy, old.vz), (new.vx, new.vy, new.vz)
                f0, thrust[i] = thrust[i], thrust_of(rule, v0, v1, w)
                plan, s = shield.plan, shield.state
                count.check("hold: no alarm", not shield.alarm, f"{where} {shield.alarm}")
                # The command of the last braking step is still flown in the first ticks.
                if shield.alarm or plan.i < len(plan.steps) or not shield.held:
                    continue
                t = (sent[i].a, sent[i].b)
                gap = math.hypot(new.x - plan.xs, new.y - plan.ys)
                count.stats["hold_ticks"] += 1
                count.most("disc_used", gap / plan.disc)
                count.check("hold: inside the disc", gap <= plan.disc, where)
                count.most("u_used", math.hypot(*t) / rule.u)
                count.check("hold: command at most u", math.hypot(*t) <= rule.u + TOL, where)
                count.check("hold: inside level 0", inside(rule, lv, v0, f0, t, w), where)
                if tick % rule.n == rule.n - 1:          # the nominal is at this tick too
                    dv = (new.vx - s.vx, new.vy - s.vy, new.vz - s.vz)
                    lag = (1 - rule.k) * rule.G
                    X = math.hypot(new.x - s.x + rule.c * dv[0] + lag * (thrust[i][0] - s.fx),
                                   new.y - s.y + rule.c * dv[1] + lag * (thrust[i][1] - s.fy))
                    count.most("X_used", X / plan.bound)
                    count.check("hold: |X| within BX", X <= plan.bound + TOL, where)
                    count.check("hold: speed within iv Z", norm(dv) <= rule.iv * s.Z + TOL, where)
    count.stats["pulls"] += sum(shield.pulls for shield in shields)


def work(item):
    seed, drone_ticks, certificate = item
    rule = Rule(certificate)
    count = Count()
    held = int(drone_ticks * HOLD_SHARE)
    tube(rule, seed, drone_ticks - held, count)
    # A hold world is flown at least 60 s past the longest start.
    holding(rule, certificate, seed, max(held, DRONES * 200 * 70), count)
    return count.stats, count.bad, count.first


def run(ticks, jobs, seed, certificate):
    """(stats, failures, first examples) over `jobs` processes."""
    items = [(seed * 1000 + j, min(CHUNK, ticks - j * CHUNK), certificate)
             for j in range(-(-ticks // CHUNK))]
    if jobs == 1:
        parts = [work(item) for item in items]
    else:
        with multiprocessing.Pool(jobs) as pool:
            parts = pool.map(work, items, chunksize=1)
    total, failures, first = {}, {name: 0 for name in CHECKS}, {}
    largest = ("top_speed", "Z_top", "speed_used", "path_used", "X_used", "disc_used",
               "u_used", "residual")
    for stats, bad, examples in parts:
        for key, value in stats.items():
            total[key] = (max(total.get(key, 0), value) if key in largest
                          else total.get(key, 0) + value)
        for name, number in bad.items():
            failures[name] += number
        for name, example in examples.items():
            first.setdefault(name, example)
    return total, failures, first


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--ticks", type=int, default=MARK, help=f"drone ticks (default {MARK})")
    ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--certificate", default=str(CERTIFICATE))
    args = ap.parse_args()
    certificate = read_certificate(args.certificate)
    began = time.time()
    total, failures, first = run(args.ticks, max(1, min(args.jobs, 4)), args.seed,
                                 certificate)
    agreed = not any(failures.values())
    drone_ticks = total["tube_ticks"] + total["hold_ticks"]
    enough = drone_ticks >= MARK
    print(f"drone ticks {drone_ticks} (tube {total['tube_ticks']}, holding "
          f"{total['hold_ticks']}), worlds {total['worlds']}, wind jumps "
          f"{total['wind_jumps']}, pulls {total['pulls']}, pilot stuck {total['stuck']}")
    print(f"top speed {total['top_speed']:.3f} m/s, largest Z {total['Z_top']:.3f}; used of "
          f"the bound: speed {total['speed_used']:.3f}, path {total['path_used']:.3f}, "
          f"|X| {total['X_used']:.3f}, disc {total['disc_used']:.3f}, u {total['u_used']:.3f}; "
          f"residual {total['residual']:.2g}")
    for name, number in failures.items():
        print(f"  {name:<32}" + ("ok" if not number else
                                 f"FAILED {number} times, first {first[name]}"))
    print(("all ticks agree" if agreed else "DISAGREEMENT")
          + ("" if enough else f"; fewer drone ticks than the mark ({MARK}), mark b not met")
          + f" ({time.time() - began:.0f} s)")
    OUTPUT.mkdir(parents=True, exist_ok=True)
    (OUTPUT / "conformance3.json").write_text(json.dumps(
        {"seed": args.seed, "stats": total, "failures": failures, "first": first,
         "passed": agreed and enough}, indent=2) + "\n", encoding="utf-8")
    return 0 if agreed and enough else 1


if __name__ == "__main__":
    sys.exit(main())
