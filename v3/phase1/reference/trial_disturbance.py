"""TRIAL, now adopted as amendment 13 and part of reference.py. This file is kept
so that the comparison behind the amendment can be repeated: its "present"
controller is the integral one (reference.INTEGRAL_CONTROLLER = True).

In the spirit of incremental dynamic inversion (Smeur et al. 2016; Sun et al.
2022). The velocity integral goes and the rate loop gets no integral. Instead:

  torque, every substep:  d_t' = (tau_ext - d_t) / T_t
                          tau_ext = J dw/dt + w x J w - tau_expected
                          and the rate loop adds -d_t to its wanted torque
  force, every tick:      d_f' = (f_ext - d_f) / T_f
                          f_ext = m dv/dt + m g z - F_expected
                          and the velocity loop adds -d_f

"Expected" is computed from the ACTUAL rotor speeds and attitude with the drone's
own nominal, undamaged numbers, so both estimates stay at zero in flight as
planned, whatever the commands or the saturation.

    python trial_disturbance.py             the comparison
    python trial_disturbance.py --grid      T_t and T_f by a factor 2 each way
"""

import math
import sys
import time
from functools import partial
from multiprocessing import Pool

import checks
import reference as ref

ref.INTEGRAL_CONTROLLER = True  # "present" below, and the base the trial changes
Plain = ref.World
ZERO = (0.0, 0.0, 0.0)


def low_pass(old, new, step, tau):
    """One exact step of d' = (new - d) / tau."""
    share = 1.0 - math.exp(-step / tau)
    return ref.add(old, ref.scale(ref.sub(new, old), share))


class Trial(Plain):
    def __init__(self, scenario, seed=1, tt=1.0, tf=1.0, sampled=False, hold=False):
        super().__init__(scenario, seed)
        self.sampled = sampled  # F_expected once a tick instead of averaged
        self.hold = hold        # keep the estimates as they are while touching
        for d in self.drones:
            t = d.type
            d.t_torque = tt * 2.0 * t["motor_tau_up"]
            d.t_force = tf * max(0.3, 2.0 / d.gains["k_att"])
            d.gains = dict(d.gains, ki=0.0)
            d.d_torque, d.d_force = ZERO, ZERO
            d.force_sum, d.samples, d.vel_before = ZERO, 0, d.vel
            d.touched = False
            # what the rotors can give about each axis (and so the clamp)
            most = t["thrust_coeff"] * t["max_rotor_speed"] ** 2
            hubs = ref.rotor_positions(t)
            d.torque_limit = (
                most * sum(abs(h[1]) for h in hubs) / 2.0,
                most * sum(abs(h[0]) for h in hubs) / 2.0,
                most * len(hubs) / 2.0 * t["torque_coeff"] / t["thrust_coeff"])

    def expected(self, d, q, vel, w, speeds, accel):
        """Force and torque (body) the drone's own numbers predict."""
        air = ref.to_body(q, ref.sub(vel, d.wind))
        force, torque, _ = ref.rotor_model(d.type, air, w, speeds,
                                           rho=self.rho, g=self.g)
        if accel is not None:
            torque = ref.add(torque, ref.rotor_terms(d.type, w, speeds, accel))
        return force, torque

    def substep(self, d, h):
        q, w, vel, before = d.q, d.w, d.vel, list(d.speeds)
        super().substep(d, h)
        accel = [(new - old) / h for new, old in zip(d.speeds, before)]
        used = [0.5 * (old + new) for old, new in zip(before, d.speeds)]
        force, torque = self.expected(d, q, vel, w, used, accel)
        d.force_sum = ref.add(d.force_sum, ref.to_world(q, force))
        d.samples += 1
        if self.hold and self.ground and touching(d):
            d.touched = True
            return
        inertia = d.type["inertia"]
        middle = ref.scale(ref.add(w, d.w), 0.5)
        spun = tuple(inertia[i] * middle[i] for i in range(3))
        seen = ref.add(tuple(inertia[i] * (d.w[i] - w[i]) / h for i in range(3)),
                       ref.cross(middle, spun))
        estimate = low_pass(d.d_torque, ref.sub(seen, torque), h, d.t_torque)
        d.d_torque = tuple(ref.clamp(estimate[i], -d.torque_limit[i], d.torque_limit[i])
                           for i in range(3))

    def outer_loop(self, d):
        t = d.type
        if d.samples and not d.touched:
            if self.sampled:
                body, _ = self.expected(d, d.q, d.vel, d.w, d.speeds, None)
                mean = ref.to_world(d.q, body)
            else:
                mean = ref.scale(d.force_sum, 1.0 / d.samples)
            seen = ref.add(ref.scale(ref.sub(d.vel, d.vel_before), t["mass"] / ref.DT),
                           (0.0, 0.0, t["mass"] * self.g))
            d.d_force = low_pass(d.d_force, ref.sub(seen, mean), ref.DT, d.t_force)
            size, limit = ref.norm(d.d_force), t["mass"] * t["max_accel"]
            if size > limit:
                d.d_force = ref.scale(d.d_force, limit / size)
        d.force_sum, d.samples, d.vel_before, d.touched = ZERO, 0, d.vel, False
        if d.kind != ref.KINDS["velocity3"]:
            return super().outer_loop(d)
        v_set = ref.velocity_setpoint(t, d.cmd)
        known = ref.add(self.expected_aero(d), d.d_force)
        d.force, _ = ref.velocity_loop(t, d.gains, v_set, d.vel, ZERO, known,
                                       d.nominal_thrust(), self.g)
        d.yaw = ref.wanted_yaw(t, v_set, d.yaw)

    def motor_commands(self, d):
        plain = ref.rate_torque
        ref.rate_torque = lambda *a: ref.sub(plain(*a), d.d_torque)
        try:
            return super().motor_commands(d)
        finally:
            ref.rate_torque = plain


def touching(d):
    """Is any contact point on the ground (within 1 mm)?"""
    return any(d.pos[2] + ref.to_world(d.q, p)[2] < 0.001 for p in ref.contact_points(d.type))


def use(options):
    """Choose the controller for one job: None is the present one. checks.py and
    ref.fly build their worlds through ref.World."""
    ref.World = Plain if options is None else partial(Trial, **options)


# ---- tests ----------------------------------------------------------------

def tilt_of(d):
    return math.degrees(math.acos(ref.clamp(ref.to_world(d.q, (0.0, 0.0, 1.0))[2], -1.0, 1.0)))


def follow(world, drone, seconds):
    """Run and return the largest tilt on the way."""
    most = [tilt_of(drone)]
    world.run(seconds, lambda w: most.__setitem__(0, max(most[0], tilt_of(drone))))
    return most[0]


def test_damage(name, strength):
    w = checks.one_drone(checks.PRESETS[name], z=300.0, ground_contact=False)
    d = w.drones[0]
    w.run(2.0)
    w.fault(0, "rotor_damage", rotor=0, strength=strength)
    most = follow(w, d, 10.0)
    return {"tilt": most, "speed": math.hypot(d.vel[0], d.vel[1]), "height": d.pos[2] - 300.0,
            "end_tilt": tilt_of(d), "yaw": abs(d.w[2]) / (2.0 * math.pi)}


def pair(name, gap, aside):
    scenario = {"model": 4, "drone_types": {"d": checks.PRESETS[name]},
                "drones": [{"id": 0, "type": "d", "x": aside, "y": 0.0, "z": 60.0},
                           {"id": 1, "type": "d", "x": 0.0, "y": 0.0, "z": 60.0 + gap}]}
    return ref.World(scenario)


def side_of(name):
    """Half inside a wake: the axis passes over two of the four rotors."""
    return ref.rotor_positions(ref.drone_type(checks.PRESETS[name]))[0][1]


def test_half_wake(name, gap):
    w = pair(name, gap, side_of(name))
    d = w.drones[0]
    most = follow(w, d, 3.0)
    return {"tilt": most, "height": d.pos[2] - 60.0,
            "moved": math.hypot(d.pos[0] - side_of(name), d.pos[1])}


def test_under(name, gap):
    """Straight under another for 3 s; then the upper drone's motors stop, the
    wake is gone, and we time how long the lower one takes to hold still."""
    w = pair(name, gap, 0.0)
    d = w.drones[0]
    heights = []
    for t in (1.0, 2.0):
        w.run(t)
        heights.append(d.pos[2] - 60.0)
    w.run(2.0)
    heights.append(d.pos[2] - 60.0)
    w2 = pair(name, gap, 0.0)
    low = w2.drones[0]
    w2.run(3.0)
    w2.fault(1, "drone_failure")
    start, still, rise = w2.tick, [0.0], [0.0]

    def look(world):
        if ref.norm(low.vel) > 0.1:
            still[0] = (world.tick - start) * ref.DT
        rise[0] = max(rise[0], low.vel[2])

    w2.run(15.0, look)
    return {"heights": heights, "calm_after": still[0], "bounce": rise[0]}


def test_blade_lost(name):
    """The rotor keeps spinning but gives nothing (rotor_damage 0): the estimate
    then grows with the command. Must still come down."""
    w = checks.one_drone(checks.PRESETS[name], z=30.0)
    d = w.drones[0]
    w.run(2.0)
    w.fault(0, "rotor_damage", rotor=0, strength=0.0)
    turns, down = [], None
    for i in range(20 * ref.PHYSICS_HZ):
        w.step_tick()
        turns.append(ref.norm(d.w) / (2.0 * math.pi))
        if d.pos[2] < 0.5:
            down = (i + 1) * ref.DT
            break
    last = turns[-ref.PHYSICS_HZ:]
    return {"down": down, "spin": sum(last) / len(last), "height": d.pos[2]}


def test_quiet(name):
    """Undisturbed hard manoeuvres with flips and saturation: the estimates
    should be zero. Returns the largest values seen."""
    spec = checks.PRESETS[name]
    t = ref.drone_type(spec)
    w = checks.one_drone(spec, z=150.0, ground_contact=False)
    d = w.drones[0]
    todo = list(checks.manoeuvres(t))
    force, torque = 0.0, 0.0
    for tick in range(20 * ref.PHYSICS_HZ):
        while todo and todo[0][0] * ref.PHYSICS_HZ <= tick:
            c = todo.pop(0)
            w.command(0, c[1], *c[2:])
        w.step_tick()
        force = max(force, ref.norm(d.d_force) / t["mass"])
        torque = max(torque, max(abs(d.d_torque[i]) / d.torque_limit[i] for i in range(3)))
    return {"force": force, "torque": torque}


def test_ground(name):
    """Resting on the ground with velocity 0 for 4 s, then climb at 1 m/s."""
    spec = checks.PRESETS[name]
    t = ref.drone_type(spec)
    w = checks.one_drone(spec, z=t["skid_height"])
    d = w.drones[0]
    rest_tilt = follow(w, d, 4.0)
    resting = sum(t["thrust_coeff"] * s * s for s in d.speeds) / (t["mass"] * ref.G0)
    moved = math.hypot(d.pos[0], d.pos[1])
    w.command(0, "velocity3", 0.0, 0.0, 1.0)
    start, off, tilt = w.tick, None, tilt_of(d)
    for _ in range(6 * ref.PHYSICS_HZ):
        w.step_tick()
        tilt = max(tilt, tilt_of(d))
        if off is None and d.pos[2] > t["skid_height"] + 0.1:
            off = (w.tick - start) * ref.DT
    return {"rest_tilt": rest_tilt, "rest_thrust": resting, "moved": moved, "off": off,
            "tilt": tilt, "crashed": d.crashed}


def test_land(name):
    """Come down from 1 m at 0.5 m/s, go on asking for 2 s, rest, take off."""
    spec = checks.PRESETS[name]
    t = ref.drone_type(spec)
    w = checks.one_drone(spec, z=1.0)
    d = w.drones[0]

    def share():
        return sum(t["thrust_coeff"] * s * s for s in d.speeds) / (t["mass"] * ref.G0)

    w.command(0, "velocity3", 0.0, 0.0, -0.5)
    w.run(4.0)
    down = share()
    w.command(0, "velocity3", 0.0, 0.0, 0.0)
    w.run(4.0)
    rest = share()
    w.command(0, "velocity3", 0.0, 0.0, 1.0)
    start, off = w.tick, None
    for _ in range(12 * ref.PHYSICS_HZ):
        w.step_tick()
        if off is None and d.pos[2] > t["skid_height"] + 0.1:
            off = (w.tick - start) * ref.DT
    return {"down": down, "rest": rest, "off": off, "crashed": d.crashed}


TESTS = {"land": test_land, "damage": test_damage, "half": test_half_wake, "under": test_under,
         "lost": test_blade_lost, "quiet": test_quiet, "ground": test_ground,
         "six": lambda name: checks.finer_steps(name),
         "four": lambda name: checks.hover(name),
         "nine": lambda name, height: checks.motor_out((name, height))}


def job(item):
    """(controller options, test, arguments) in a worker process."""
    options, test, args = item
    use(options)
    if test == "seven":
        return checks.steer(args)
    return TESTS[test](*args)


# ---- reports --------------------------------------------------------------

def seven(pool, options):
    return pool.map(job, [(options, "seven", j) for j in checks.steering_jobs()], chunksize=1)


def table(title, header, rows):
    print(f"\n{title}")
    widths = [max(len(str(r[i])) for r in [header] + rows) + 2 for i in range(len(header))]
    for r in [header] + rows:
        print("".join(str(x).ljust(n) for x, n in zip(r, widths)))


def compare(pool):
    controllers = [("present", None), ("trial", {})]
    names = list(checks.PRESETS)

    def run(test, argument_lists):
        items = [(o, test, a) for _, o in controllers for a in argument_lists]
        out = pool.map(job, items, chunksize=1)
        n = len(argument_lists)
        return out[:n], out[n:]

    print("Mark 7, 96 steering steps")
    for label, options in controllers + [("trial, sampled F", {"sampled": True})]:
        results = seven(pool, options)
        print(f"  {label:18s} {sum(r[5] for r in results)}/96, worst overshoot within limits "
              f"{100 * max(r[3]['over'] for r in results if not r[6]):.0f} %, slowest within "
              f"limits {max(r[3]['settled'] for r in results if not r[6]):.2f} s")
        for r in results:
            if not r[5]:
                print("      " + checks.steering_line(r))

    old, new = run("six", [(n,) for n in names])
    table("Mark 6, 4 vs 16 substeps (limit 5 cm)", ["preset", "present", "trial"],
          [[n, a[0][2].split(",")[0], b[0][2].split(",")[0]] for n, a, b in zip(names, old, new)])
    old, new = run("four", [(n,) for n in names])
    table("Mark 4, hover (limits 0.5 %, 10 mm)", ["preset", "present", "trial"],
          [[n, f"{a[1][2]}", f"{b[1][2]}"] for n, a, b in zip(names, old, new)])

    cases = [(n, s) for n in names for s in (0.95, 0.80)]
    old, new = run("damage", cases)
    fmt = lambda r: (f"tilt {r['tilt']:3.0f} deg (end {r['end_tilt']:2.0f}), "
                     f"{r['speed']:5.2f} m/s, {r['height']:6.1f} m")
    table("One rotor weaker, 10 s after: most tilt, sideways speed, height change",
          ["preset", "rotor", "present", "trial"],
          [[n, s, fmt(a), fmt(b)] for (n, s), a, b in zip(cases, old, new)])

    cases = [("palm_crazyflie2", 0.3), ("palm_crazyflie21_brushless", 0.3),
             ("racing_5in", 0.7), ("camera_phantom3", 1.0)]
    old, new = run("half", cases)
    fmt = lambda r: (f"tilt {r['tilt']:2.0f} deg, height {r['height']:5.2f} m, "
                     f"sideways {r['moved']:4.2f} m")
    table("Half inside a wake, after 3 s", ["preset", "gap m", "present", "trial"],
          [[n, g, fmt(a), fmt(b)] for (n, g), a, b in zip(cases, old, new)])

    old, new = run("under", cases)
    fmt = lambda r: ("height " + "/".join(f"{h:.2f}" for h in r["heights"])
                     + f" m at 1/3/5 s; after: calm in {r['calm_after']:4.1f} s, "
                     f"rises {r['bounce']:.2f} m/s")
    table("Straight under another", ["preset", "gap m", "present", "trial"],
          [[n, g, fmt(a), fmt(b)] for (n, g), a, b in zip(cases, old, new)])

    cases = [(n, 30.0) for n in names] + [("racing_5in", 300.0)]
    old, new = run("nine", cases)
    table("Mark 9, one rotor stopped (rotor_failure)", ["case", "present", "trial"],
          [[f"{n} from {h:.0f} m", a[0][2], b[0][2]] for (n, h), a, b in zip(cases, old, new)])
    old, new = run("lost", [(n,) for n in names])
    fmt = lambda r: (f"spins {r['spin']:.2f} turns/s, "
                     + (f"down after {r['down']:.2f} s" if r["down"] else
                        f"STILL at {r['height']:.0f} m after 20 s"))
    table("Rotor spinning but giving nothing (rotor_damage 0), from 30 m",
          ["preset", "present", "trial"], [[n, fmt(a), fmt(b)] for n, a, b in zip(names, old, new)])

    out = pool.map(job, [({}, "quiet", (n,)) for n in names])
    table("Trial estimates in undisturbed hard manoeuvres (should be zero)",
          ["preset", "largest |d_f|/m, m/s^2", "largest d_t, share of clamp"],
          [[n, f"{r['force']:.2e}", f"{r['torque']:.2e}"] for n, r in zip(names, out)])
    out = pool.map(job, [({"sampled": True}, "quiet", (n,)) for n in names])
    table("The same with F_expected sampled once a tick", ["preset", "|d_f|/m, m/s^2"],
          [[n, f"{r['force']:.2f}"] for n, r in zip(names, out)])

    old, new = run("ground", [(n,) for n in names])
    fmt = lambda r: (f"rests at {100 * r['rest_thrust']:3.0f} % weight, tilt {r['rest_tilt']:3.1f} "
                     f"deg, slid {r['moved']:.2f} m; off after "
                     + (f"{r['off']:.2f} s" if r["off"] else "NEVER")
                     + (", CRASHED" if r["crashed"] else ""))
    table("On the ground, then climb at 1 m/s", ["preset", "present", "trial"],
          [[n, fmt(a), fmt(b)] for n, a, b in zip(names, old, new)])


def land_report(pool):
    names = list(checks.PRESETS)
    columns = [pool.map(job, [(o, "land", (n,)) for n in names]) for o in (None, {}, {"hold": True})]

    def fmt(r):
        off = f"{r['off']:.2f} s" if r["off"] else "NEVER"
        return f"rests at {100 * r['rest']:3.0f} %, 0.1 m up in {off}"

    table("Land, rest, take off (thrust at rest as a share of the weight)",
          ["preset", "present", "trial", "trial, held on contact"],
          [[n] + [fmt(c[i]) for c in columns] for i, n in enumerate(names)])


def grid(pool, factors=(0.5, 1.0, 2.0)):
    """One line per (T_t factor, T_f factor)."""
    names = list(checks.PRESETS)
    rows = []
    for tt in factors:
        for tf in factors:
            options = {"tt": tt, "tf": tf}
            steps = seven(pool, options)
            six = pool.map(job, [(options, "six", (n,)) for n in names])
            damage = pool.map(job, [(options, "damage", (n, s)) for n in names for s in (0.95, 0.8)])
            half = pool.map(job, [(options, "half", c) for c in (("palm_crazyflie2", 0.3),
                                                                 ("camera_phantom3", 1.0))])
            under = pool.map(job, [(options, "under", ("camera_phantom3", 1.0))])[0]
            lost = pool.map(job, [(options, "lost", (n,)) for n in names])
            weak, strong = damage[0::2], damage[1::2]
            rows.append([
                tt, tf, f"{sum(r[5] for r in steps)}/96",
                f"{max(float(r[0][2].split()[1]) for r in six):.1f}",
                f"{max(r['tilt'] for r in weak):.0f}",
                "/".join(f"{r['tilt']:.0f}" for r in strong),
                "/".join(f"{r['height']:.0f}" for r in strong),
                f"{half[0]['tilt']:.0f}/{half[1]['tilt']:.0f}",
                f"{under['heights'][-1]:.2f}",
                f"{sum(bool(r['down']) for r in lost)}/4"])
            print("  done", tt, tf, flush=True)
    table("T_t and T_f as multiples of the rule (damage columns: CF2/BL/racer/Phantom)",
          ["T_t x", "T_f x", "mark 7", "mark 6 cm", "tilt at 0.95 (worst)", "tilt at 0.80",
           "height at 0.80 m", "half wake tilt CF2/Ph", "Ph under, 5 s", "blade lost down"], rows)


def main(argv):
    started = time.time()
    with Pool() as pool:
        if "--grid" in argv:
            grid(pool)
        else:
            compare(pool)
            land_report(pool)
    print(f"\n{time.time() - started:.0f} s")


if __name__ == "__main__":
    main(sys.argv[1:])
