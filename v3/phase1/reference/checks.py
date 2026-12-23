"""Pass marks 3 to 10 of docs/model4.md section 9, the contact rules of
amendments 16 and 20 (rows "16" and "20"), and that the comparison flights are
not chaotic (rows "11"), on the reference model.

    python checks.py                 the checks
    python checks.py --findings    also the further measurements and open problems
    python checks.py --choices       how far each open reading moves the flights
    python checks.py --detail        one line for every steering step

Every expected value comes from physics (a closed formula, a conservation law,
turbulence theory), not from the model's own code. The limits are those of the
spec; nothing here is tuned to make a row pass.

The drone types are the sourced presets of v3/phase1/presets/presets.json.
"""

import json
import math
import random
import sys
import time
from multiprocessing import Pool
from pathlib import Path

import reference as ref

G, RHO = 9.81, 1.225

PRESET_FILE = Path(__file__).resolve().parent.parent / "presets" / "presets.json"


def load_presets():
    """The sourced presets as model 4 drone types. Each entry there is
    {"value": ...}; rotor_count, arm and radius belong under "rotors" and the
    "battery.x" keys under "battery"."""
    data = json.loads(PRESET_FILE.read_text(encoding="utf-8"))["presets"]
    out = {}
    for name, preset in data.items():
        spec, battery, rotors = {}, {}, {"layout": "x"}
        for key, entry in preset["params"].items():
            if key.startswith("battery."):
                battery[key[8:]] = entry["value"]
            elif key in ("rotor_count", "arm", "radius"):
                rotors["count" if key == "rotor_count" else key] = entry["value"]
            else:
                spec[key] = entry["value"]
        spec.update(rotors=rotors, battery=battery)
        out[name] = spec
    return out


PRESETS = load_presets()
PALM = "palm_crazyflie2"  # 27 g, for pass mark 8


def one_drone(spec, z=10.0, **extra):
    scenario = {"model": 4, "drone_types": {"d": spec},
                "drones": [{"id": 0, "type": "d", "x": 0.0, "y": 0.0, "z": z}]}
    scenario.update(extra)
    return ref.World(scenario)


def row(mark, case, value, limit, ok):
    return (mark, case, value, limit, ok)


# ---- 3: free fall ---------------------------------------------------------

def free_fall(name):
    t = ref.drone_type(PRESETS[name])
    w = one_drone(PRESETS[name], z=20000.0, ground_contact=False)
    w.fault(0, "drone_failure")
    w.run(40.0)
    d = w.drones[0]
    want = math.sqrt(2.0 * t["mass"] * G / (RHO * t["drag_area"][2]))
    got = -d.vel[2]
    error = abs(got / want - 1.0)
    return [row(3, name, f"{got:.3f} m/s, formula {want:.3f}, off {100 * error:.3f} %",
                "2 %", error <= 0.02)]


# ---- 4: hover -------------------------------------------------------------

def hover(name):
    t = ref.drone_type(PRESETS[name])
    w = one_drone(PRESETS[name], z=10.0)
    want = math.sqrt(t["mass"] * G / (t["rotors"]["count"] * t["thrust_coeff"]))
    worst = {"speed": 0.0, "height": 0.0}

    def look(world):
        d = world.drones[0]
        worst["speed"] = max(worst["speed"], max(abs(s / want - 1.0) for s in d.speeds))
        worst["height"] = max(worst["height"], abs(d.pos[2] - 10.0))

    w.run(60.0, look)
    return [row(4, name + " rotor speed", f"off {100 * worst['speed']:.5f} % of {want:.1f} rad/s",
                "0.5 %", worst["speed"] <= 0.005),
            row(4, name + " height", f"drift {1000 * worst['height']:.3f} mm in 60 s",
                "10 mm", worst["height"] < 0.01)]


# ---- 5: spinning free -----------------------------------------------------

def spin_free():
    """No air, no gravity, motors stopped: angular momentum, linear momentum and
    energy of the state must not change."""
    spec = {"inertia": [0.008, 0.012, 0.02], "min_rotor_speed": 0.0}
    t = ref.drone_type(spec)
    worst = {"L": 0.0, "P": 0.0, "E": 0.0}
    for rates in ((2.0, 15.0, 1.0), (20.0, -12.0, 8.0), (0.5, 0.3, 30.0)):
        w = one_drone(spec, air_density=0.0, gravity=0.0, ground_contact=False)
        d = w.drones[0]
        d.speeds = [0.0] * 4
        d.w, d.vel = rates, (3.0, -2.0, 1.0)
        w.command(0, "motors", 0.0, 0.0, 0.0, 0.0)

        def state():
            jw = tuple(t["inertia"][i] * d.w[i] for i in range(3))
            momentum = ref.to_world(d.q, jw)
            linear = ref.scale(d.vel, t["mass"])
            energy = 0.5 * t["mass"] * ref.dot(d.vel, d.vel) + 0.5 * ref.dot(d.w, jw)
            return momentum, linear, energy

        l0, p0, e0 = state()

        def look(world):
            l1, p1, e1 = state()
            worst["L"] = max(worst["L"], ref.norm(ref.sub(l1, l0)) / ref.norm(l0))
            worst["P"] = max(worst["P"], ref.norm(ref.sub(p1, p0)) / ref.norm(p0))
            worst["E"] = max(worst["E"], abs(e1 / e0 - 1.0))

        w.run(10.0, look)
    return [row(5, "angular momentum", f"{worst['L']:.2e} relative", "1e-9", worst["L"] <= 1e-9),
            row(5, "linear momentum", f"{worst['P']:.2e} relative", "1e-9", worst["P"] <= 1e-9),
            row(5, "energy", f"{100 * worst['E']:.5f} %", "0.5 %", worst["E"] <= 0.005)]


# ---- 6: finer steps -------------------------------------------------------

def manoeuvres(t):
    v, up, down = t["max_speed"], t["max_climb"], t["max_descent"]
    share = t["mass"] * G / (t["rotors"]["count"] * t["thrust_coeff"] * t["max_rotor_speed"] ** 2)
    return [(0.0, "velocity3", 0.8 * v, 0.0, 0.0, 0.0),
            (3.0, "velocity3", -0.8 * v, 0.0, 0.0, 0.0),
            (6.0, "velocity3", 0.0, 0.8 * v, 0.8 * up, 0.0),
            (9.0, "velocity3", 0.0, -0.8 * v, -0.8 * down, 0.0),
            (12.0, "attitude", 0.5, -0.4, 2.0, min(1.0, 1.3 * share)),
            (13.0, "velocity3", 0.0, 0.0, 0.0, 0.0),
            (15.0, "rates", 10.0, 0.0, 0.0, 0.6 * share),
            (15.6, "velocity3", 0.5 * v, 0.5 * v, 0.0, 0.0),
            (18.0, "velocity3", 0.0, 0.0, 0.0, 0.0)]


def furthest_apart(spec, coarse=4, fine=16):
    """Fly the hard manoeuvres with two substep counts; distances at 50 Hz."""
    t = ref.drone_type(spec)
    commands = [{"t": c[0], "drone": 0, "kind": c[1], "a": c[2], "b": c[3], "c": c[4], "d": c[5]}
                for c in manoeuvres(t)]
    paths = []
    for substeps in (coarse, fine):
        scenario = {"model": 4, "substeps": substeps, "drone_types": {"d": spec},
                    "drones": [{"id": 0, "type": "d", "x": 0.0, "y": 0.0, "z": 150.0}]}
        paths.append(ref.fly(scenario, commands, 20.0)["drones"]["0"]["pos"])
    return [math.dist(a, b) for a, b in zip(*paths)]


def finer_steps(name):
    apart = furthest_apart(PRESETS[name])
    return [row(6, name, f"most {100 * max(apart):.2f} cm apart, {100 * apart[-1]:.2f} cm at 20 s",
                "5 cm", max(apart) < 0.05)]


# ---- 7: steering ----------------------------------------------------------

SETTLE, AFTER = 15.0, 12.0  # s before the step, and watched after it


def steering_cases(t):
    v, up, down = t["max_speed"], t["max_climb"], t["max_descent"]
    cases = []
    for share in (0.2, 0.5, 0.8):
        for label, way in (("with wind", (1, 0)), ("into wind", (-1, 0)), ("across", (0, 1))):
            cases.append((f"{int(100 * share)} % {label}", (0, 0, 0),
                          (share * v * way[0], share * v * way[1], 0)))
    cases.append(("stop from 80 %", (0.8 * v, 0, 0), (0, 0, 0)))
    cases.append(("climb 80 %", (0, 0, 0), (0, 0, 0.8 * up)))
    cases.append(("descend 80 %", (0, 0, 0), (0, 0, -0.8 * down)))
    return cases


def beyond_limits(t, wind, velocity):
    """Can this velocity be held at all? Solve for the attitude and the rotor
    speed that balance all forces (Newton), then compare with the limits. With
    the air's force fed forward the controller asks for exactly the thrust
    sum kT W^2 along body z, so only tilt and rotor speed can be in the way.
    Returns the list of limits that are exceeded, empty if it can be held."""
    n, kt, mass = t["rotors"]["count"], t["thrust_coeff"], t["mass"]
    yaw = math.atan2(velocity[1], velocity[0]) if math.hypot(*velocity[:2]) > 1.0 else 0.0
    air = ref.sub(velocity, (wind, 0.0, 0.0))

    def attitude(x, y):
        axis = ref.unit((x, y, 1.0))
        return ref.q_mul(ref.q_between((0.0, 0.0, 1.0), axis), ref.q_from_yaw(yaw))

    def residual(p):
        q = attitude(p[0], p[1])
        force = ref.rotor_model(t, ref.to_body(q, air), (0, 0, 0), [p[2]] * n)[0]
        out = ref.to_world(q, force)
        return (out[0], out[1], out[2] - mass * G)

    p = [0.0, 0.0, ref.hover_speed(t)]
    for _ in range(60):
        r = residual(p)
        if ref.norm(r) < 1e-9 * mass * G:
            break
        steps = (1e-6, 1e-6, 1e-3)
        columns = []
        for i in range(3):
            moved = list(p)
            moved[i] += steps[i]
            columns.append([(a - b) / steps[i] for a, b in zip(residual(moved), r)])
        jacobian = [[columns[j][i] for j in range(3)] + [0.0] for i in range(3)]
        inverse = ref.invert([row_[:3] for row_ in jacobian])
        p = [p[i] - sum(inverse[i][j] * r[j] for j in range(3)) for i in range(3)]
    else:
        return ["no balance found"]
    axis = ref.to_world(attitude(p[0], p[1]), (0.0, 0.0, 1.0))
    over = []
    if math.acos(min(1.0, axis[2])) > t["max_tilt"]:
        over.append("max_tilt")
    if p[2] > t["max_rotor_speed"]:
        over.append("rotor speed")
    return over


def steer(job):
    name, wind, label, before, after, changes = job
    spec = dict(PRESETS[name], **changes)
    # climbing changes height, so the climb cases use a wind that is the same at
    # every height; otherwise the wind itself would be a second step
    # (the wind blows towards +x, so "with wind" flies towards +x)
    w = one_drone(spec, z=60.0, ground_contact=False,
                  wind={"steady": [wind, 0.0], "roughness": 0.0})
    d = w.drones[0]
    w.command(0, "velocity3", *before)
    w.run(SETTLE)
    size = math.dist(before, after)
    direction = ref.scale(ref.sub(after, before), 1.0 / size)
    off_start = math.dist(d.vel, before) / size
    w.command(0, "velocity3", *after)
    result = {"over": 0.0, "settled": 0.0, "rates": 0.0, "final": 0.0}
    start = w.tick

    def look(world):
        now = (world.tick - start) * ref.DT
        error = ref.sub(d.vel, after)
        result["over"] = max(result["over"], ref.dot(error, direction) / size)
        if ref.norm(error) > 0.05 * size:
            result["settled"] = now
        if now > AFTER - 4.0:  # "no lasting wobble": the drone is calm at the end
            result["rates"] = max(result["rates"], math.hypot(d.w[0], d.w[1]))
        result["final"] = ref.norm(error) / size

    w.run(AFTER, look)
    ok = (result["over"] < 0.2 and result["settled"] <= 5.0 and result["rates"] < 0.2
          and off_start <= 0.05)
    t = ref.drone_type(spec)
    over = beyond_limits(t, wind, before) + beyond_limits(t, wind, after)
    return (name, wind, label, result, off_start, ok, sorted(set(over)))


def steering_jobs(changes_for=lambda name: {}):
    return [(name, wind, label, before, after, changes_for(name))
            for name in PRESETS for wind in (0.0, 8.0)
            for label, before, after in steering_cases(ref.drone_type(PRESETS[name]))]


def steering_rows(results, mark=7, tag=""):
    rows = []
    for name in PRESETS:
        for wind in (0.0, 8.0):
            group = [r for r in results if r[0] == name and r[1] == wind]
            passed = sum(r[5] for r in group)
            over = max(r[3]["over"] for r in group)
            slow = max(r[3]["settled"] for r in group)
            late = "never" if slow > AFTER - 0.01 else f"{slow:.2f} s"
            beyond = sum(bool(r[6]) for r in group)
            note = f", {beyond} beyond limits" if beyond else ""
            rows.append(row(mark, f"{name}, wind {wind:.0f}{tag}",
                            f"{passed}/{len(group)} pass{note}; overshoot "
                            f"{100 * over:.0f} %, slowest {late}", "20 %, 5 s", passed == len(group)))
    return rows


def steering_line(result):
    name, wind, label, res, off, ok, over = result
    late = "never" if res["settled"] > AFTER - 0.01 else f"{res['settled']:.2f} s"
    return (f"{name:27s}wind {wind:.0f}  {label:17s} overshoot {100 * res['over']:5.1f} %  "
            f"settled {late:>7s}  end error {100 * res['final']:5.1f} %  "
            f"off before the step {100 * off:4.1f} %  {'pass' if ok else 'MISS'}"
            f"{'  beyond ' + ', '.join(over) if over else ''}")


# ---- 8: downwash ----------------------------------------------------------

def downwash_parts(gap, offset=0.0, spec=None):
    """A hovering 27 g drone under a second one, at the same rotor speeds as
    alone. Returns (free thrust, loss at the rotors, drag on the body) in N."""
    spec = spec or PRESETS[PALM]
    scenario = {"model": 4, "drone_types": {"d": spec},
                "drones": [{"id": 0, "type": "d", "x": offset, "y": 0.0, "z": 10.0},
                           {"id": 1, "type": "d", "x": 0.0, "y": 0.0, "z": 10.0 + gap}]}
    w = ref.World(scenario)
    w.update_wakes()
    low = w.drones[0]
    zero = (0.0, 0.0, 0.0)
    wake = [ref.to_body(low.q, a) for a in low.wake]
    free = ref.rotor_model(low.type, zero, zero, low.speeds)[0][2]
    rotors = ref.rotor_model(low.type, zero, zero, low.speeds, wake=wake)[0][2]
    both = ref.rotor_model(low.type, zero, zero, low.speeds, wake=wake,
                           centre_wake=ref.to_body(low.q, low.centre_wake))[0][2]
    return free, free - rotors, rotors - both


def grams(newton):
    return 1000.0 * newton / G


def downwash_flight():
    """The same in flight: how much more thrust the lower drone's motors make
    after 1 s, and how far it has sunk."""
    spec = PRESETS[PALM]
    t = ref.drone_type(spec)
    scenario = {"model": 4, "drone_types": {"d": spec},
                "drones": [{"id": 0, "type": "d", "x": 0.0, "y": 0.0, "z": 10.0},
                           {"id": 1, "type": "d", "x": 0.0, "y": 0.0, "z": 10.3}]}
    w = ref.World(scenario)
    low = w.drones[0]
    w.run(1.0)
    extra = sum(t["thrust_coeff"] * s * s for s in low.speeds) - t["mass"] * G
    return grams(extra), 10.0 - low.pos[2]


def downwash():
    free, rotors, body = downwash_parts(0.3)
    force = grams(rotors + body)
    rows = [row(8, "force at 30 cm",
                f"{force:.2f} g = rotors {grams(rotors):.2f} + body {grams(body):.2f} "
                f"(published 9 g)", "4.5 to 18 g", 4.5 <= force <= 18.0)]
    for gap, measured in ((0.13, "65 %"), (0.30, "-"), (0.62, "95 to 98 %")):
        free, rotors, body = downwash_parts(gap)
        rows.append(row(8, f"thrust kept at {100 * gap:.0f} cm below",
                        f"{100 * (1 - (rotors + body) / free):.1f} % (rotors alone "
                        f"{100 * (1 - rotors / free):.1f} %), measured {measured}", "info", None))
    extra, sag = downwash_flight()
    rows.append(row(8, "in flight after 1 s", f"motors add {extra:.2f} g, has sunk "
                    f"{100 * sag:.1f} cm", "info", None))
    return rows


# ---- 9: one motor out -----------------------------------------------------

def motor_out(job):
    name, height = job
    w = one_drone(PRESETS[name], z=height)
    d = w.drones[0]
    w.run(2.0)
    w.fault(0, "rotor_failure", rotor=0)
    log = []
    down = None
    for _ in range(int(20 * ref.PHYSICS_HZ)):
        w.step_tick()
        log.append((ref.norm(d.w) / (2.0 * math.pi), abs(d.w[2]) / (2.0 * math.pi), d.pos[2]))
        if d.pos[2] < 0.5:
            down = len(log) * ref.DT
            break
    last = log[-ref.PHYSICS_HZ:]  # the second before the end
    total = sum(x[0] for x in last) / len(last)
    yaw = sum(x[1] for x in last) / len(last)
    fate = f"down after {down:.2f} s" if down else f"still at {log[-1][2]:.0f} m after 20 s"
    label = f"{name}, from {height:.0f} m"
    return [row(9, label, f"spins {total:.2f} turns/s, {fate}", "> 1, comes down",
                total > 1.0 and down is not None),
            row(9, label + ", z only", f"{yaw:.2f} turns/s about body z (the mark counts "
                f"the total)", "info", None)]


# ---- 10: turbulence -------------------------------------------------------

SIGMA, LENGTH = 1.5, 20.0
SHARES = (0.1, 0.25, 0.5, 1.0, 2.0, 3.0)  # r / L


def f_theory(r):
    return math.exp(-r / LENGTH)


def g_theory(r):
    return (1.0 - r / (2.0 * LENGTH)) * math.exp(-r / LENGTH)


def spectrum_pair():
    """Is exp(-r/L) and (1 - r/2L) exp(-r/L) the pair that belongs to
    E ~ (Lk)^4 / (1 + (Lk)^2)^3? For isotropic turbulence, with x = k r,
        sigma^2 f = integral E(k) 2 (sin x - x cos x) / x^3 dk
        sigma^2 g = integral E(k) [sin x / x - (sin x - x cos x) / x^3] dk
    E is scaled so that its integral is 3 sigma^2 / 2. Integrated in s = L k by
    the midpoint rule up to s = 4000."""
    step, top = 0.005, 4000.0
    n = int(top / step)
    scale_e = 1.5 / (3.0 * math.pi / 16.0)  # sigma = 1
    energy, ks = [], []
    for i in range(n):
        s = (i + 0.5) * step
        energy.append(scale_e * s ** 4 / (1.0 + s * s) ** 3 * step)
        ks.append(s)
    worst = 0.0
    for share in SHARES:
        f = g = 0.0
        for e, s in zip(energy, ks):
            x = s * share
            if x < 0.01:
                shape, sinc = 1.0 / 3.0 - x * x / 30.0, 1.0 - x * x / 6.0
            else:
                shape = (math.sin(x) - x * math.cos(x)) / x ** 3
                sinc = math.sin(x) / x
            f += e * 2.0 * shape
            g += e * (sinc - shape)
        worst = max(worst, abs(f - f_theory(share * LENGTH)), abs(g - g_theory(share * LENGTH)))
    return [row(10, "theory: spectrum gives f, g", f"largest difference {worst:.4f}", "0.005",
                worst < 0.005)]


def turbulence_seed(job):
    """Sample one field: many random places and times, and at each a second
    point r away, in a random direction and along the fixed x axis."""
    seed, samples = job
    waves = ref.make_waves(seed, SIGMA, LENGTH)
    rng = random.Random(seed + 1000)
    carry = (5.0, 0.0, 0.0)
    square = [0.0, 0.0, 0.0]
    any_dir = {s: [0.0, 0.0] for s in SHARES}   # along, across
    x_axis = {s: [0.0, 0.0] for s in SHARES}
    for _ in range(samples):
        p = (rng.uniform(-3000, 3000), rng.uniform(-3000, 3000), rng.uniform(-3000, 3000))
        t = rng.uniform(0.0, 600.0)
        u = ref.turbulence(waves, p, t, carry)
        for i in range(3):
            square[i] += u[i] * u[i]
        n = ref.random_direction(rng)
        for s in SHARES:
            v = ref.turbulence(waves, ref.add(p, ref.scale(n, s * LENGTH)), t, carry)
            un, vn = ref.dot(u, n), ref.dot(v, n)
            any_dir[s][0] += un * vn
            any_dir[s][1] += 0.5 * (ref.dot(u, v) - un * vn)
            v = ref.turbulence(waves, (p[0] + s * LENGTH, p[1], p[2]), t, carry)
            x_axis[s][0] += u[0] * v[0]
            x_axis[s][1] += 0.5 * (u[1] * v[1] + u[2] * v[2])
    norm = samples * SIGMA * SIGMA

    def worst(table):
        return max(max(abs(table[s][0] / norm - f_theory(s * LENGTH)),
                       abs(table[s][1] / norm - g_theory(s * LENGTH))) for s in SHARES)

    spread = [math.sqrt(x / samples) / SIGMA - 1.0 for x in square]
    mean_any = {s: [x / norm for x in any_dir[s]] for s in SHARES}
    mean_x = {s: [x / norm for x in x_axis[s]] for s in SHARES}
    return (seed, spread, worst(any_dir), worst(x_axis), mean_any)


def turbulence_rows(results):
    n = len(results)
    spread = [max(abs(x) for x in r[1]) for r in results]
    ensemble = max(max(abs(sum(r[4][s][0] for r in results) / n - f_theory(s * LENGTH)),
                       abs(sum(r[4][s][1] for r in results) / n - g_theory(s * LENGTH)))
                   for s in SHARES)
    return [
        row(10, f"spread per axis, {n} seeds",
            f"{sum(s <= 0.05 for s in spread)}/{n} seeds within 5 %, worst {100 * max(spread):.1f} %",
            "5 %", max(spread) <= 0.05),
        row(10, "correlation, averaged over directions",
            f"{sum(r[2] <= 0.1 for r in results)}/{n} seeds within 0.1, "
            f"worst {max(r[2] for r in results):.3f}", "0.1", max(r[2] for r in results) <= 0.1),
        row(10, "correlation, mean over seeds", f"worst {ensemble:.3f}", "info", None),
        row(10, "correlation along x only",
            f"{sum(r[3] <= 0.1 for r in results)}/{n} seeds within 0.1, "
            f"worst {max(r[3] for r in results):.3f}", "info", None),
    ]


# ---- amendment 16: contact ----------------------------------------------

def mechanical_energy(t, d):
    jw = tuple(t["inertia"][i] * d.w[i] for i in range(3))
    return (0.5 * t["mass"] * ref.dot(d.vel, d.vel) + 0.5 * ref.dot(d.w, jw)
            + t["mass"] * G * d.pos[2])


def drop(name, height, tilt=0.0, side=0.0, spin=0.0, seconds=8.0):
    """Let go with motors off, no air, the lowest contact point `height` above
    the ground. Returns what happened, energy looked at after every substep."""
    spec = dict(PRESETS[name], min_rotor_speed=0.0)
    w = one_drone(spec, air_density=0.0)
    d, t = w.drones[0], w.drones[0].type
    d.speeds = [0.0] * d.n
    w.command(0, "motors", 0.0, 0.0, 0.0, 0.0)
    d.q = (math.cos(tilt / 2), math.sin(tilt / 2), 0.0, 0.0)
    lowest = min(ref.to_world(d.q, p)[2] for p in ref.contact_points(t))
    d.pos = (0.0, 0.0, height - lowest)
    d.vel, d.w = (side, 0.0, 0.0), (0.0, 0.0, spin)
    out = {"rise": 0.0, "moving": 0.0, "turning": 0.0, "deepest": 0.0, "rest": 0.0}
    first = last = mechanical_energy(t, d)
    highest = 0.0
    plain = w.substep

    def watched(drone, h):
        nonlocal last, highest
        plain(drone, h)
        energy = mechanical_energy(t, drone)
        out["rise"] = max(out["rise"], energy - last)
        highest = max(highest, energy - first)
        last = energy
        out["deepest"] = max(out["deepest"], -min(drone.pos[2] + ref.to_world(drone.q, p)[2]
                                                  for p in ref.contact_points(t)))

    def calm(world):  # "rest": the time from which it stays still
        if not (ref.norm(d.vel) < 0.01 and ref.norm(d.w) < 0.1):
            out["rest"] = world.tick * ref.DT

    w.substep = watched
    w.run(seconds - 1.0, calm)
    for _ in range(ref.PHYSICS_HZ):
        w.step_tick()
        calm(w)
        out["moving"] = max(out["moving"], ref.norm(d.vel))
        out["turning"] = max(out["turning"], ref.norm(d.w))
    out["end_still"] = ref.norm(d.vel) < 0.01 and ref.norm(d.w) < 0.1
    out.update(upright=ref.to_world(d.q, (0.0, 0.0, 1.0))[2], crashed=d.crashed,
               above=highest, scale=t["mass"] * G)
    return out


SHORT = {"palm_crazyflie2": "CF2", "palm_crazyflie21_brushless": "brushless",
         "racing_5in": "racer", "camera_phantom3": "Phantom"}


CONTACT_CASES = [("level", 0.05, 0, 0.0, 0.0), ("tilted 30", 0.2, 30, 0.0, 0.0),
                 ("sliding, spinning", 0.2, 15, 1.0, 5.0), ("on its back", 0.3, 180, 0.0, 0.0),
                 ("wreck from 10 m", 10.0, 70, 2.0, 8.0)]


def contact_case(job):
    label, name, height, tilt, side, spin = job
    return job, drop(name, height, math.radians(tilt), side, spin)


def contact_rows(results):
    """The five drops of each preset, summed up: energy and coming to rest."""
    rows = []
    for name in PRESETS:
        group = [(job[0], r) for job, r in results if job[1] == name]
        above = max(r["above"] for _, r in group)
        rise = max(r["rise"] for _, r in group)
        weight = group[0][1]["scale"]
        restless = [label for label, r in group if not (r["moving"] < 0.01 and r["turning"] < 0.1)]
        turning = max(r["turning"] for _, r in group)
        rows.append(row(16, f"{SHORT[name]} drops: energy above the start",
                        f"at most {1000 * above:.4f} mJ", "never rises",
                        above <= weight * 1e-6))
        # the same, looked at from one substep to the next
        rows.append(row(16, f"{SHORT[name]} drops: rise within one substep",
                        f"at most {1000 * rise:.4f} mJ, the energy of {1000 * rise / weight:.3f} mm "
                        f"of height", "info", None))
        rows.append(row(16, f"{SHORT[name]} drops: lie still in the end",
                        f"{len(group) - len(restless)}/{len(group)} do"
                        + (f"; not: {', '.join(restless)}, turning up to {turning:.2f} rad/s"
                           if restless else ""), "0.01 m/s, 0.1 rad/s", not restless))
    return rows


def contact_jobs():
    return [(label, name, height, tilt, side, spin) for name in PRESETS
            for label, height, tilt, side, spin in CONTACT_CASES]


def soft_landing(name):
    """Under the controller: come down at 0.15 m/s and keep asking to."""
    spec = PRESETS[name]
    t = ref.drone_type(spec)
    w = one_drone(spec, z=t["skid_height"] + 0.3)
    d = w.drones[0]
    w.command(0, "velocity3", 0.0, 0.0, -0.15)
    w.run(5.0)
    moving, turning = 0.0, 0.0
    for _ in range(ref.PHYSICS_HZ):
        w.step_tick()
        moving, turning = max(moving, ref.norm(d.vel)), max(turning, ref.norm(d.w))
    feet = 1000 * (d.pos[2] - t["skid_height"])
    return [row(16, f"{SHORT[name]} soft landing, flown",
                f"last second: up to {moving:.5f} m/s, {turning:.5f} rad/s, feet at {feet:.3f} mm"
                + (", crashed" if d.crashed else ""), "at rest, no crash",
                moving < 0.01 and turning < 0.1 and not d.crashed)]


def crash_flag(name):
    """Dropped a little under and a little over crash_speed."""
    t = ref.drone_type(PRESETS[name])
    flags = [drop(name, (share * t["crash_speed"]) ** 2 / (2.0 * G), seconds=2.0)["crashed"]
             for share in (0.9, 1.1)]
    words = ["flagged" if f else "not flagged" for f in flags]
    return [row(16, f"{SHORT[name]} dropped at 0.9 / 1.1 x crash_speed", " / ".join(words),
                "no / yes", flags == [False, True])]


def random_drops(name, count=30):
    """Amendment 20: any attitude, any speed. At rest within 8 s, and the energy
    never above its value at the start of the drop."""
    rng = random.Random(1)
    restless, rising, above, latest, weight = 0, 0, 0.0, 0.0, 0.0
    for _ in range(count):
        r = drop(name, rng.uniform(0.0, 3.0), math.radians(rng.uniform(0, 180)),
                 rng.uniform(-3, 3), rng.uniform(-10, 10))
        restless += not r["end_still"]
        rising += r["above"] > r["scale"] * 1e-6
        above = max(above, r["above"])
        if r["end_still"]:
            latest = max(latest, r["rest"])
    return [row(20, f"{SHORT[name]}, {count} random drops: at rest in 8 s",
                f"{count - restless}/{count} are, the last of them after {latest:.2f} s",
                "all", restless == 0),
            row(20, f"{SHORT[name]}, {count} random drops: energy",
                f"{rising} above the start, at most {1000 * above:.4f} mJ", "never rises",
                rising == 0)]


# ---- 11: the comparison flights are not chaotic ---------------------------

def moved_start(flight):
    """How far the end moves when every mass is one part in 1e9 larger or smaller, or
    the first drone starts turned by 1e-9 rad. (Moving the start would show nothing:
    away from obstacles the whole flight just moves along.)"""
    def ends(mass, turn):
        scenario = json.loads(json.dumps(flight["scenario"]))
        for kind in scenario["drone_types"].values():
            kind["mass"] *= 1.0 + mass
        first = scenario["drones"][0]
        first["heading"] = first.get("heading", 0.0) + turn
        out = ref.fly(scenario, flight["commands"], flight["seconds"])
        return [rows["pos"][-1] for rows in out["drones"].values()]

    base = ends(0.0, 0.0)
    worst = 0.0
    for change in ((1e-9, 0.0), (-1e-9, 0.0), (0.0, 1e-9)):
        worst = max(worst, max(math.dist(p, q) for p, q in zip(base, ends(*change))))
    return [row(11, f"{flight['name']}, changed by 1e-9", f"end moves {worst:.2e} m",
                "1e-4 m", worst < 1e-4)]


def comparison_flights():
    path = Path(__file__).parent / "flights.json"
    return json.loads(path.read_text(encoding="utf-8"))["flights"]


# ---- findings -------------------------------------------------------------

def finding_finer_steps(job):
    """Which part keeps the racer's two step sizes apart?"""
    label, changes, coarse = job
    apart = furthest_apart(dict(PRESETS["racing_5in"], **changes), coarse)
    return row("F", f"racer, {coarse} vs 16 substeps, {label}",
               f"most {100 * max(apart):.2f} cm apart", "5 cm", max(apart) < 0.05)


def finer_step_jobs():
    return [("as the spec says", {}, 4), ("as the spec says", {}, 8),
            ("max_accel never reached", {"max_accel": 1000.0}, 4),
            ("square arm 0.14", {"rotors": dict(PRESETS["racing_5in"]["rotors"], arm=0.14)}, 4)]


def tunnel_errors(changes, lift_law):
    """RMS error in lift and drag (N) of the Phantom against the NASA wind
    tunnel rows in presets.json (Russell et al. 2016): airframe held at a pitch
    angle in a 6.1 m/s stream at a given rotor speed."""
    data = json.loads(PRESET_FILE.read_text(encoding="utf-8"))["presets"]["camera_phantom3"]
    tunnel = data["wind_tunnel"]
    t = ref.drone_type(dict(PRESETS["camera_phantom3"], **changes))
    hover = ref.hover_speed(t)
    v0 = ref.hover_downwash(t)
    total = [0.0, 0.0]
    for rpm, pitch, lift, drag in tunnel["rows"]:
        speed = rpm * 2.0 * math.pi / 60.0
        angle = -math.radians(pitch)  # nose down is positive here
        q = (math.cos(angle / 2), 0.0, math.sin(angle / 2), 0.0)
        air = ref.to_body(q, (tunnel["airspeed"], 0.0, 0.0))
        force = ref.rotor_model(t, air, (0, 0, 0), [speed] * 4)[0]
        if lift_law == "without W / W_hover":
            extra = 4.0 * (ref.forward_lift(t, hover, air, v0, hover)
                           - ref.forward_lift(t, speed, air, v0, hover))
            force = ref.add(force, (0.0, 0.0, extra))
        world = ref.to_world(q, force)
        total[0] += (world[2] - lift) ** 2
        total[1] += (-world[0] - drag) ** 2
    n = len(tunnel["rows"])
    return math.sqrt(total[0] / n), math.sqrt(total[1] / n)


def finding_tunnel():
    rows = []
    for law in ("without W / W_hover", "with W / W_hover (amendment 8)"):
        lift, drag = tunnel_errors({}, law)
        rows.append(row("F", "Phantom tunnel, " + law.replace(" (amendment 8)", ""),
                        f"RMS error lift {lift:.3f} N, drag {drag:.3f} N, {35} points", "info", None))
    return rows


def finding_wake():
    """Momentum flux of the wake profile against the thrust that makes it."""
    area = 4 * math.pi * 0.12 ** 2
    w0, diameter = ref.wake_start(G, area)
    rows = []
    for share in (0.5, 5.0, 6.0, 20.0):
        s = share * diameter
        steps, total = 4000, 0.0
        half = max(0.5 * diameter, 0.1 * s)
        dy = 6.0 * half / steps
        for i in range(steps):
            y = (i + 0.5) * dy
            total += RHO * ref.wake_speed(s, y, w0, diameter) ** 2 * 2.0 * math.pi * y * dy
        rows.append(row("F", f"wake momentum at s = {share} D", f"{100 * total / G:.0f} % of thrust",
                        "100 %", None))
    return rows


def finding_downwash_sensitivity():
    base = PRESETS[PALM]
    rows = []
    for label, gap, offset, changes in (
            ("p = 0.005 (geometric pitch)", 0.3, 0.0, {"zero_thrust_pitch": 0.005}),
            ("p = 0.069 (Forster's richer fit)", 0.3, 0.0, {"zero_thrust_pitch": 0.069}),
            ("drag_area z halved", 0.3, 0.0, {"drag_area": [0.001, 0.001, 0.00175]}),
            ("upper drone 5 cm aside", 0.3, 0.05, {}),
            ("upper drone 10 cm aside", 0.3, 0.10, {}),
            ("gap 1 m", 1.0, 0.0, {})):
        _, rotors, body = downwash_parts(gap, offset, dict(base, **changes))
        rows.append(row("F", "downwash, " + label,
                        f"{grams(rotors + body):.2f} g (rotors {grams(rotors):.2f})", "info", None))
    return rows


def tilt_of(d):
    return math.degrees(math.acos(ref.clamp(ref.to_world(d.q, (0.0, 0.0, 1.0))[2], -1.0, 1.0)))


def finding_damage(job):
    """One rotor a little weaker (the controller is not told). The disturbance
    estimates have to find that out from how the drone moves."""
    name, strength = job
    w = one_drone(PRESETS[name], z=300.0, ground_contact=False)
    d = w.drones[0]
    w.run(2.0)
    w.fault(0, "rotor_damage", rotor=0, strength=strength)
    most = [0.0]
    w.run(10.0, lambda world: most.__setitem__(0, max(most[0], tilt_of(d))))
    return row("F", f"{name}, rotor at {strength:.2f}",
               f"tilts up to {most[0]:.0f} deg, after 10 s {math.hypot(d.vel[0], d.vel[1]):.2f} m/s "
               f"sideways, {d.pos[2] - 300:.1f} m height", "info", None)


def finding_beside_wake(job):
    """The lower drone partly inside a wake: the rotors lose unequally."""
    name, gap, aside = job
    scenario = {"model": 4, "drone_types": {"d": PRESETS[name]},
                "drones": [{"id": 0, "type": "d", "x": aside, "y": 0.0, "z": 60.0},
                           {"id": 1, "type": "d", "x": 0.0, "y": 0.0, "z": 60.0 + gap}]}
    w = ref.World(scenario)
    low = w.drones[0]
    most = [0.0]
    w.run(1.5, lambda world: most.__setitem__(0, max(most[0], tilt_of(low))))
    return row("F", f"{name}, {100 * gap:.0f} cm under, {100 * aside:.1f} cm aside",
               f"tilts up to {most[0]:.0f} deg, {low.pos[2] - 60.0:.2f} m height in 1.5 s",
               "info", None)


def finding_under(job):
    """Straight under another drone: how far it sinks before the force estimate
    has made up for the wake."""
    name, gap = job
    scenario = {"model": 4, "drone_types": {"d": PRESETS[name]},
                "drones": [{"id": 0, "type": "d", "x": 0.0, "y": 0.0, "z": 60.0},
                           {"id": 1, "type": "d", "x": 0.0, "y": 0.0, "z": 60.0 + gap}]}
    w = ref.World(scenario)
    low, heights, clamp_share = w.drones[0], [], 0.0
    for t in (1.0, 2.0, 2.0):
        w.run(t)
        heights.append(low.pos[2] - 60.0)
        clamp_share = max(clamp_share, ref.norm(low.d_force)
                          / (low.type["mass"] * low.type["max_accel"]))
    return row("F", f"{name}, {100 * gap:.0f} cm straight under",
               "height " + "/".join(f"{h:.2f}" for h in heights)
               + f" m at 1/3/5 s; d_f up to {100 * clamp_share:.0f} % of its limit", "info", None)


def finding_blade_lost(name):
    """A rotor that turns but gives nothing (rotor_damage 0), from 300 m."""
    w = one_drone(PRESETS[name], z=300.0)
    d = w.drones[0]
    w.run(2.0)
    w.fault(0, "rotor_damage", rotor=0, strength=0.0)
    down = None
    for i in range(30 * ref.PHYSICS_HZ):
        w.step_tick()
        if d.pos[2] < 0.5:
            down = (i + 1) * ref.DT
            break
    fate = f"down after {down:.1f} s" if down else f"still at {d.pos[2]:.0f} m after 30 s"
    return row("F", f"{name}, blade lost, from 300 m",
               f"{fate}, turning {ref.norm(d.w) / (2 * math.pi):.1f} times a second", "info", None)


def finding_landing(name):
    """Come down at 0.5 m/s, rest, take off at 1 m/s: thrust left on the ground
    and the time to get 0.1 m up."""
    t = ref.drone_type(PRESETS[name])
    w = one_drone(PRESETS[name], z=1.0)
    d = w.drones[0]
    w.command(0, "velocity3", 0.0, 0.0, -0.5)
    w.run(4.0)
    w.command(0, "velocity3", 0.0, 0.0, 0.0)
    w.run(4.0)
    rest = sum(t["thrust_coeff"] * s * s for s in d.speeds) / (t["mass"] * G)
    w.command(0, "velocity3", 0.0, 0.0, 1.0)
    start, off = w.tick, None
    for _ in range(10 * ref.PHYSICS_HZ):
        w.step_tick()
        if off is None and d.pos[2] > t["skid_height"] + 0.1:
            off = (w.tick - start) * ref.DT
    return row("F", f"{name}, land, rest, take off",
               f"rests at {100 * rest:.0f} % of its weight, 0.1 m up after "
               f"{off:.2f} s" if off else f"rests at {100 * rest:.0f} %, never leaves", "info", None)


# ---- open readings --------------------------------------------------------

ALTERNATIVES = {"wake_thrust": ["last_felt"], "expected_rotor_terms": ["momentum"],
                "bump_bounce": ["centre"], "bump_holds": ["no"], "effect_over_tops": ["no"]}


def choice_job(job):
    key, value = job
    default = ref.CHOICES.get(key)
    if key:
        ref.CHOICES[key] = value
    flights = json.loads((Path(__file__).parent / "flights.json").read_text(encoding="utf-8"))
    ends = {f["name"]: ref.fly(f["scenario"], f["commands"], f["seconds"])
            for f in flights["flights"]}
    if key:
        ref.CHOICES[key] = default
    return job, ends


def choices_report(pool):
    jobs = [(None, None)] + [(k, v) for k, values in ALTERNATIVES.items() for v in values]
    results = dict(pool.map(choice_job, jobs))
    base = results[(None, None)]
    names = list(base)
    print("\nLargest position difference from the reading used, in mm, over each whole flight")
    print(f"{'flight':17s}" + "".join(f"{job[0] + '=' + str(job[1]):>30s}" for job in jobs[1:]))
    for name in names:
        line = f"{name:17s}"
        for job in jobs[1:]:
            worst = max(math.dist(a, b)
                        for ident in base[name]["drones"]
                        for a, b in zip(base[name]["drones"][ident]["pos"],
                                        results[job][name]["drones"][ident]["pos"]))
            line += f"{1000 * worst:30.3f}"
        print(line)


# ---- run ------------------------------------------------------------------

def show(rows):
    print(f"{'mark':<5}{'case':<46}{'result':<84}{'limit':<20}pass")
    for mark, case, value, limit, ok in rows:
        word = "-" if ok is None else "yes" if ok else "NO"
        print(f"{mark!s:<5}{case:<46}{value:<84}{limit:<20}{word}")


def main(argv):
    started = time.time()
    with Pool() as pool:
        if "--choices" in argv:
            choices_report(pool)
            print(f"\n{time.time() - started:.0f} s")
            return 0
        steering = pool.map_async(steer, steering_jobs())
        slow = [pool.map_async(free_fall, PRESETS), pool.map_async(hover, PRESETS),
                pool.apply_async(spin_free), pool.map_async(finer_steps, PRESETS),
                pool.map_async(motor_out, [(n, 30.0) for n in PRESETS]
                               + [("racing_5in", 300.0)])]
        single = [pool.apply_async(downwash), pool.apply_async(spectrum_pair)]
        contact = [pool.map_async(contact_case, contact_jobs()),
                   pool.map_async(soft_landing, PRESETS), pool.map_async(crash_flag, PRESETS),
                   pool.map_async(random_drops, PRESETS),
                   pool.map_async(moved_start, comparison_flights())]
        turbulence = pool.map_async(turbulence_seed, [(seed, 4000) for seed in range(1, 21)])

        rows = [r for group in (slow[0], slow[1]) for part in group.get() for r in part]
        rows += slow[2].get()
        rows += [r for part in slow[3].get() for r in part]
        results = steering.get()
        rows += steering_rows(results)
        rows += single[0].get()
        rows += [r for part in slow[4].get() for r in part]
        rows += single[1].get()
        rows += turbulence_rows(turbulence.get())
        rows += contact_rows(contact[0].get())
        rows += [r for group in contact[1:] for part in group.get() for r in part]
        rows.sort(key=lambda r: r[0])
        show(rows)

        print("\nSteering steps that miss (every one)")
        for result in results:
            if not result[5] or "--detail" in argv:
                print(steering_line(result))

        if "--findings" in argv:
            print("\nFurther measurements")
            extra = finding_wake() + finding_downwash_sensitivity() + finding_tunnel()
            extra += pool.map(finding_finer_steps, finer_step_jobs())
            extra += pool.map(finding_damage, [(n, s) for n in PRESETS for s in (0.95, 0.8)])
            extra += pool.map(finding_beside_wake,
                              [("palm_crazyflie2", 0.3, 0.033), ("camera_phantom3", 1.0, 0.125)])
            extra += pool.map(finding_under, [("palm_crazyflie2", 0.3), ("camera_phantom3", 1.0)])
            extra += pool.map(finding_landing, PRESETS)
            extra += pool.map(finding_blade_lost, ["racing_5in"])
            show(extra)

    failed = sum(r[4] is False for r in rows)
    print(f"\n{failed} of {sum(r[4] is not None for r in rows)} rows fail; "
          f"{time.time() - started:.0f} s")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
