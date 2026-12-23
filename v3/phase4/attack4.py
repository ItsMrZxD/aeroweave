"""The stage B shield on engine model 4. TESTED, NOT PROVEN: nothing in certificate3.json
holds there, so this file has no pass mark and only counts.

Model 4 is a rigid body on rotors. The four bodies are those of the Phase 1 retest
(v3/phase1/rules/retest.py, body4). The hostile controllers, places, winds of at most
1 m/s (the same at every height) and reading errors are those of attack3.py, claims 1, 2
and 3, plus claim 1 again with light turbulence as in Phase 3. All drones of one flight
have the same body. Every setup is flown with the shield and its watchman, with the shield
without the watchman, and with no shield.

A touch is a collision event of the engine or a body over a wall or another body. A drone
more than 5 m off its height is counted apart. For each body it also says how far the
shield's nominal drone is from the truth, without wind and with exact readings.
"""

import argparse
import json
import math
import multiprocessing
import random
import sys
import time
from collections import Counter

import attack3
from attack import WINDS, Hostile, Plain, Sensor, View
from conformance import Winds
from shield3 import CERTIFICATE, FASTEST, Rule, Shield, read_certificate  # also sets sys.path
import space
from aeroweave import Command
from aeroweave.cengine import CEngine
from aeroweave.types import EV_COLLISION, HIT_GROUND

sys.path.append(str(attack3.broken3.HERE.parent / "phase1" / "rules"))
from retest import BODIES, body4  # noqa: E402  (read only)

OUTPUT = attack3.OUTPUT
SIZES = {"flights": 400, "pairs": 200, "swarms": 60, "turbulent": 400}
SETS = (("flights", 1, 0), ("pairs", 2, 10 ** 6), ("swarms", 3, 2 * 10 ** 6),
        ("turbulent", 1, 0))            # the turbulent set has the setups of claim 1
KINDS = tuple(BODIES)
GUSTS = {"gust_strength": 0.5, "gust_time": 4.0}        # v3/phase3/traffic.py
HEIGHT = attack3.HEIGHT
PLAIN = {"position_noise": 0, "velocity_noise": 0, "heading_noise": 0}


class OnModel4(Shield):
    """Stage B's shield where its assumptions do not hold: reset() does not refuse the
    run. Nothing else differs, and the certificate is still checked."""

    def reset(self, drone_id, info):
        keep, self.verify = self.verify, False
        try:
            super().reset(drone_id, info)
        finally:
            self.verify = keep


class OnModel4NoWatchman(OnModel4):
    """The same without the watchman, so that it never gives up."""

    def _watch(self, obs):
        return None


WAYS = {"watchman": OnModel4, "no watchman": OnModel4NoWatchman, "no shield": None}


def type_of(kind):
    return {**body4(kind), "sensors": PLAIN}


def scenario_of(kind, L, starts, polygons=(), wind=None):
    scenario = {"format": 1, "name": "attack4", "model": 4, "control_hz": 50,
                "start_altitude": HEIGHT, "time_limit": 100000,
                "world": {"width": L, "height": L, "ceiling": 200},
                "drone_types": {"q": type_of(kind)},
                "obstacles": [{"type": "polygon", "points": p} for p in polygons],
                "drones": [{"id": i, "type": "q", "x": x, "y": y}
                           for i, (x, y) in enumerate(starts)]}
    if wind:
        scenario["wind"] = dict(wind, roughness=0)
    return scenario


def wind_of(s, rule, scene):
    """The wind of attack3.hostile_flight, plus the gusts of the turbulent set."""
    L, wind = scene["L"], {}
    if s["wind"] == "steady-outward":
        x, y = scene["starts"][0]
        way = space.Walls((0, 0, L, L)).distance(x, y)[1]
        push = rule.W * (1 - 1e-9)
        wind = {"steady": [way[0] * push, way[1] * push]}
    elif s["wind"] != "calm":
        wind = dict(Winds(random.Random(f"wind/{s['seed']}"), rule.W, s["wind"],
                          (0.0, L)).scenario())
    if s["gusts"]:
        wind.update(GUSTS)
    return wind


def fly(s, way, certificate):
    """One flight of setup s; the same seed gives the same flight."""
    rule = Rule(certificate)
    kind = s["body"]
    scene = attack3.build(rule, s["seed"], s["claim"], body4(kind)["radius"])
    L, starts, radii = scene["L"], scene["starts"], scene["radii"]
    walls = space.Walls((0.0, 0.0, L, L), scene["polygons"])
    view = View(walls, radii)
    book = space.Book(walls)
    scenario = scenario_of(kind, L, starts, scene["polygons"], wind_of(s, rule, scene))
    n = len(starts)
    sensors = [Sensor(s["error"], random.Random(f"sensor/{s['seed']}/{i}"), rule.E, rule.Ev)
               for i in range(n)]
    shield_class = WAYS[way]
    out = {"touched": False, "ground": False, "height": False, "step": 0,
           "clear": math.inf, "alarm_step": None, "reasons": [], "drones": n}

    with CEngine().create(scenario, seed=s["seed"]) as world:
        view.states = world.truth()
        pilots = []
        for i in range(n):
            rng = random.Random(f"pilot/{s['seed']}/{i}")
            style = s["style"]
            if s["claim"] > 1 and i and rng.random() < 0.5:
                style = "chase"
            pilot = Hostile(style, i, view, rng, scene)
            controller = (Plain(pilot) if shield_class is None else
                          shield_class(lambda p=pilot: p, book, certificate))
            controller.reset(i, {"drone_type": scenario["drone_types"]["q"],
                                 "scenario": scenario, "control_dt": rule.step_time})
            pilots.append(controller)
        for step in range(1, s["steps"] + 1):
            observed = world.observations()
            sent = {i: pilots[i].step(sensors[i].read(observed[i], view.threat(i)[1]))
                    for i in range(n)}
            if shield_class is not None and out["alarm_step"] is None:
                if any(p.alarm for p in pilots):
                    out["alarm_step"] = step
            world.step(sent)
            view.states = world.truth()
            clear = math.inf
            for i, a in enumerate(view.states):
                clear = min(clear, walls.distance(a.x, a.y)[0] - radii[i])
                out["height"] = out["height"] or abs(a.z - HEIGHT) > 5.0
                for j in range(i):
                    b = view.states[j]
                    if abs(a.z - b.z) < radii[i] + radii[j]:
                        clear = min(clear, math.hypot(a.x - b.x, a.y - b.y)
                                    - radii[i] - radii[j])
            out["clear"] = min(out["clear"], clear)
            hits = [e for e in world.events() if e.type == EV_COLLISION]
            if hits or clear < 0.0:
                out["touched"], out["step"] = True, step
                out["ground"] = any(e.value == HIT_GROUND for e in hits)
                break
    if shield_class is not None:
        out["reasons"] = sorted({p.alarm for p in pilots if p.alarm})
    return out


def setup(seed, claim, index, gusts):
    """attack3's setup, with a body; the bodies take turns."""
    return {**attack3.setup(seed, claim, index), "body": KINDS[index % len(KINDS)],
            "gusts": gusts}


def work(job):
    s, certificate = job
    return s, {way: fly(s, way, certificate) for way in WAYS}


def middle(values):
    values = sorted(values)
    return values[len(values) // 2] if values else None


def counts(rows, way, step_time):
    """What happened in these flights, flown this way."""
    flown = [r[1][way] for r in rows]
    alarms = [f["alarm_step"] * step_time for f in flown if f["alarm_step"] is not None]
    return {"flights": len(flown),
            "touched": sum(f["touched"] for f in flown),
            "touched_ground": sum(f["ground"] for f in flown),
            "touched_without_alarm": sum(f["touched"] and f["alarm_step"] is None
                                         for f in flown),
            "alarm_flights": len(alarms),
            "first_alarm_s": {"earliest": min(alarms, default=None), "median": middle(alarms),
                              "latest": max(alarms, default=None)},
            "alarm_reasons": dict(Counter(x for f in flown for x in f["reasons"])),
            "height_flights": sum(f["height"] for f in flown),
            "closest_m": min((f["clear"] for f in flown), default=None),
            "median_closest_m": middle([f["clear"] for f in flown])}


def nominal_error(job):
    """How far the shield's nominal drone is from the truth over 2 s: it flies the shaped
    commands the shield would send, is set to the true place and speed every 2 s, and
    there is no wind. kind "model 3" is the certificate's own drone, for comparison."""
    kind, certificate, seed = job
    rule = Rule(certificate)
    speed, place = [], []
    for run in range(8):
        rng = random.Random(f"nominal/{seed}/{run}")
        if kind == "model 3":
            scenario = scenario_of("straight", 400.0, [(200.0, 200.0)])
            scenario.update(model=3, drone_types={"q": {"sensors": PLAIN}})
        else:
            scenario = scenario_of(kind, 400.0, [(200.0, 200.0)])
        nom = rule.rest(200.0, 200.0)
        ax = ay = 0.0
        with CEngine().create(scenario, seed=seed) as world:
            for step in range(600):
                if step % 100 == 0:
                    truth = world.truth()[0]
                    nom.x, nom.y, nom.vx, nom.vy = truth.x, truth.y, truth.vx, truth.vy
                    speed.append(0.0)
                    place.append(0.0)
                if rng.random() < 0.03:
                    angle, long = rng.uniform(0, 2 * math.pi), rng.choice((0, 0.5, 1, 1))
                    ax = long * FASTEST * math.cos(angle)
                    ay = long * FASTEST * math.sin(angle)
                tx, ty = rule.toward(nom, ax, ay)
                world.step({0: Command.velocity(tx, ty)})
                for _ in range(rule.n):
                    w = rule.wanted(nom, tx, ty)
                    rule.tick(nom, *w, math.hypot(nom.fx, nom.fy, nom.fz), math.hypot(*w))
                truth = world.truth()[0]
                speed[-1] = max(speed[-1], math.hypot(truth.vx - nom.vx, truth.vy - nom.vy))
                place[-1] = max(place[-1], math.hypot(truth.x - nom.x, truth.y - nom.y))
    return kind, {"speed_median_m_s": middle(speed), "speed_worst_m_s": max(speed),
                  "place_median_m": middle(place), "place_worst_m": max(place),
                  "windows_of_2_s": len(speed)}


def line(name, c):
    first = c["first_alarm_s"]["median"]
    return (f"  {name:<24}{c['flights']:>5} flights {c['touched']:>5} touched "
            f"({c['touched_without_alarm']} with no alarm, {c['touched_ground']} ground) "
            f"alarms {c['alarm_flights']:>4}"
            + (f" (median at {first:.2f} s)" if first is not None else "")
            + f", height {c['height_flights']}, closest {c['closest_m']:.3f} m")


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    for name, size in SIZES.items():
        ap.add_argument(f"--{name}", type=int, default=size, help=f"default {size}, 0 = skip")
    ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--certificate", default=str(CERTIFICATE))
    args = ap.parse_args()
    certificate = read_certificate(args.certificate)
    rule = Rule(certificate)
    jobs = max(1, min(args.jobs, 4))
    began = time.time()
    pool = multiprocessing.Pool(jobs) if jobs > 1 else None
    each = pool.map if pool else (lambda f, items, chunksize=1: list(map(f, items)))

    print("Model 4 under the stage B shield: TESTED, NOT PROVEN.")
    print("nominal drone against the truth over 2 s (speed m/s, place m; median, worst):")
    nominal = dict(each(nominal_error, [(k, certificate, args.seed)
                                        for k in ("model 3",) + KINDS]))
    for kind, r in nominal.items():
        print(f"  {kind:<10}speed {r['speed_median_m_s']:.3f} {r['speed_worst_m_s']:.3f}   "
              f"place {r['place_median_m']:.3f} {r['place_worst_m']:.3f}")

    sets, every = {}, []
    for name, claim, offset in SETS:
        size = getattr(args, name)
        if not size:
            continue
        todo = [(setup(args.seed * 10 ** 7 + offset + k, claim, k, name == "turbulent"),
                 certificate) for k in range(size)]
        rows = each(work, todo, chunksize=2)
        every += rows
        bodies = {kind: [r for r in rows if r[0]["body"] == kind] for kind in KINDS}
        sets[name] = {
            "claim": claim,
            "total": {way: counts(rows, way, rule.step_time) for way in WAYS},
            "bodies": {kind: {way: counts(some, way, rule.step_time) for way in WAYS}
                       for kind, some in bodies.items() if some}}
        print(f"{name} (claim {claim}), {size} flights ({time.time() - began:.0f} s)")
        for way in WAYS:
            print(f" {way}:")
            for kind, some in sets[name]["bodies"].items():
                print(line(kind, some[way]))
            print(line("all", sets[name]["total"][way]))
        sys.stdout.flush()
    if pool:
        pool.close()
        pool.join()

    OUTPUT.mkdir(parents=True, exist_ok=True)
    (OUTPUT / "attack4.json").write_text(json.dumps(
        {"seed": args.seed, "model": 4, "proven": False, "winds_m_s": rule.W,
         "wind_kinds": WINDS, "gusts": GUSTS, "nominal": nominal, "sets": sets,
         "overall": {way: counts(every, way, rule.step_time) for way in WAYS if every}},
        indent=2)
        + "\n", encoding="utf-8")
    print(f"({time.time() - began:.0f} s)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
