"""The stage B shield: wraps a velocity controller of an engine model 3 drone so that it
touches no wall and no other shielded drone (docs/shield.md).

One Shield per drone, one space.Book per world. The shield holds a plan: fly the asked
command for a moment, brake until calm, then hold. A new plan is flown only after its
whole flight, simulated tick by tick with the bounds, fits the levels of the certificate
and its space is free; otherwise the plan in hand goes on. Holding steers from the
shield's own estimate of where it is, which a reading may pull by at most sigma a step.

The book rules are stage A's: an entry covers from the start of the control step the
drone is in, and on its first step a shield only reserves its hold.
"""

import json
import math
import sys
import warnings
from pathlib import Path

HERE = Path(__file__).resolve().parent
for folder in (HERE, HERE.parents[1] / "python"):
    if str(folder) not in sys.path:
        sys.path.insert(0, str(folder))

import checker3  # noqa: E402
from aeroweave import OBS_POSITION, OBS_VELOCITY, Command, DroneController  # noqa: E402
from aeroweave.types import CMD_VELOCITY  # noqa: E402
from space import breaches  # noqa: E402

CERTIFICATE = HERE / "certificate3.json"

# How plans are chosen. Nothing here has a part in the proof: every plan is tested. Only
# FASTEST must stay below max_speed, where the engine would cut the command: Rule checks it.
EVERY = 5               # control steps between new plans (10 a second)
BRAKE = 3.5             # m/s^2, the strongest braking and turning asked for
GAIN = 3.5              # 1/s, braking: wanted = -GAIN v, at most BRAKE
AHEAD = 1.0             # m/s^2 the wanted thrust may be ahead of where the thrust is
FASTEST = 8.0           # m/s, the largest command flown
LIMIT = 500             # control steps within which a plan must be calm (10 s)
CHUNK = 8               # control steps under one capsule
_checked = {}


def read_certificate(source=CERTIFICATE):
    """A certificate dict, from a dict or a file."""
    if isinstance(source, dict):
        return source
    with open(source, encoding="utf-8") as f:
        return json.load(f)


def checked(certificate):
    """The checker's findings, remembered per certificate: it takes seconds."""
    key = json.dumps(certificate, sort_keys=True)
    if key not in _checked:
        _checked[key] = {k: v for k, v in checker3.check(certificate).items() if v}
    return _checked[key]


class State:
    """The nominal drone: place, speed and thrust (without wind), and the bounds: Z on
    the distance of the truth, X on |X| of the certificate."""

    __slots__ = ("x", "y", "vx", "vy", "vz", "fx", "fy", "fz", "Z", "X")

    def __init__(self, x, y, vx, vy, vz, fx, fy, fz, Z, X):
        self.x, self.y, self.vx, self.vy, self.vz = x, y, vx, vy, vz
        self.fx, self.fy, self.fz, self.Z, self.X = fx, fy, fz, Z, X

    def copy(self):
        return State(self.x, self.y, self.vx, self.vy, self.vz, self.fx, self.fy, self.fz,
                     self.Z, self.X)


class Rule:
    """The certificate's numbers as floats, the flight rule, and the plan test's parts."""

    def __init__(self, certificate):
        p, levels, hold = checker3.load(certificate)
        x = checker3.derived(p)
        for name, value in list(p.items()) + list(hold.items()):
            setattr(self, name, float(value))
        self.n = int(p["n"])
        if not FASTEST < self.V:
            raise ValueError("FASTEST must be below max_speed: the engine would cut commands")
        self.step_time = self.n * self.h
        self.c, self.G, self.a = float(x["c"]), float(x["G"]), float(x["a"])
        self.iv, self.iy = float(x["iv"]), float(x["iy"])
        self.levels = [{name: float(value) for name, value in lv.items()} for lv in levels]
        kappa = max(lv["hi"] for lv in self.levels) / self.g
        # |x - xbar| <= |X| + spread Z
        self.spread = self.c * self.iv + (1.0 - self.k) * self.G * kappa * self.iy

    def rest(self, x, y):
        """A drone that hovers still and was read at (x, y)."""
        return State(x, y, 0.0, 0.0, 0.0, 0.0, 0.0, self.g, 0.0, self.E)

    def shape(self, s, wx, wy):
        """The command that turns the thrust towards the level acceleration (wx, wy),
        no further than AHEAD from where it is."""
        long = math.hypot(wx, wy)
        if long > BRAKE:
            wx, wy = wx / long * BRAKE, wy / long * BRAKE
        dx, dy = wx - s.fx, wy - s.fy
        long = math.hypot(dx, dy)
        if long > AHEAD:
            wx, wy = s.fx + dx / long * AHEAD, s.fy + dy / long * AHEAD
        tx = s.vx + self.tau * (wx - s.vx * self.d)
        ty = s.vy + self.tau * (wy - s.vy * self.d)
        long = math.hypot(tx, ty)
        if long > FASTEST:
            tx, ty = tx / long * FASTEST, ty / long * FASTEST
        return tx, ty

    def toward(self, s, ax, ay):
        """shape() for a velocity command (ax, ay)."""
        long = math.hypot(ax, ay)
        if long > FASTEST:
            ax, ay = ax / long * FASTEST, ay / long * FASTEST
        return self.shape(s, (ax - s.vx) / self.tau + s.vx * self.d,
                          (ay - s.vy) / self.tau + s.vy * self.d)

    def braking(self, s):
        speed = math.hypot(s.vx, s.vy)
        gain = GAIN if speed * GAIN <= BRAKE else BRAKE / speed
        return self.shape(s, -gain * s.vx, -gain * s.vy)

    def wanted(self, s, tx, ty):
        """The thrust the engine wants from the nominal drone under command (tx, ty)."""
        inv = 1.0 / self.tau - self.d
        return (tx / self.tau - s.vx * inv, ty / self.tau - s.vy * inv, self.g - s.vz * inv)

    def fits(self, s, wx, wy, wz, F, Fw):
        """The calmest level that holds this nominal tick and everything within Z of it,
        with no limit acting (Lemmas B1, B2 and B4), or None."""
        Z, slack = s.Z, self.slack
        dF, dang = self.iy * Z, self.iy * Z / self.g
        dfw = self.a * self.iv * Z + self.d * self.W
        if not (F > dF + 1.0 and Fw > dfw + 1.0):
            return None
        level = math.hypot(wx, wy)
        if not (level + dfw <= self.A - slack and abs(wz - self.g) + dfw <= self.A - slack
                # the airspeed cut works on the new speed, at most 0.1 m/s more
                and math.hypot(s.vx, s.vy) + self.iv * Z + self.W <= self.V - 0.1):
            return None
        sine = max(math.hypot(s.fx, s.fy) / F + dang, level / Fw + dfw / Fw) + slack
        cross = math.hypot(s.fy * wz - s.fz * wy, s.fz * wx - s.fx * wz,
                           s.fx * wy - s.fy * wx)
        angle = (math.atan2(cross, s.fx * wx + s.fy * wy + s.fz * wz) + dang
                 + dfw / (Fw - dfw) + slack)
        low, high = min(F - dF, Fw - dfw) - slack, max(F + dF, Fw + dfw) + slack
        ratio = max((Fw + dfw) / (F - dF), (F + dF) / (Fw - dfw)) + slack
        for lv in self.levels:
            if (sine <= lv["sine"] and angle <= lv["th"] and low >= lv["lo"]
                    and high <= lv["hi"] and ratio <= lv["ratio"]):
                return lv
        return None

    def tick(self, s, wx, wy, wz, F, Fw):
        """The engine's rule without wind, on the nominal drone."""
        k, h, d = self.k, self.h, self.d
        size = F + (self.su if Fw > F else self.sd) * (Fw - F)
        ux = (1.0 - k) * s.fx / F + k * wx / Fw
        uy = (1.0 - k) * s.fy / F + k * wy / Fw
        uz = (1.0 - k) * s.fz / F + k * wz / Fw
        by = size / math.hypot(ux, uy, uz)
        s.fx, s.fy, s.fz = ux * by, uy * by, uz * by
        s.vx += (s.fx - s.vx * d) * h
        s.vy += (s.fy - s.vy * d) * h
        s.vz += (s.fz - self.g - s.vz * d) * h
        s.x += s.vx * h
        s.y += s.vy * h

    def one(self, s, tx, ty):
        """One tick under (tx, ty): the bounds carried along, then the nominal drone.
        Returns the level used, or None if the tick fits none (s is then unchanged)."""
        wx, wy, wz = self.wanted(s, tx, ty)
        F = math.hypot(s.fx, s.fy, s.fz)
        Fw = math.hypot(wx, wy, wz)
        lv = self.fits(s, wx, wy, wz, F, Fw)
        if lv is None:
            return None
        s.X += (self.G * (lv["cf"] * self.iy * s.Z
                          + lv["cw"] * (self.a * self.iv * s.Z + self.d * self.W))
                + self.round_x)
        s.Z = lv["q"] * s.Z + lv["kick"] + lv["round"]
        self.tick(s, wx, wy, wz, F, Fw)
        return lv

    def fly(self, s, tx, ty, points=None):
        """One control step of a plan: n ticks under (tx, ty). False if some tick fits no
        level. points gets (x, y, |x - xbar| bound) after every tick."""
        for _ in range(self.n):
            if self.one(s, tx, ty) is None:
                return False
            if points is not None:
                points.append((s.x, s.y, s.X + self.spread * s.Z))
        return True

    def calm(self, s):
        """May a hold start here (Hold 6)?"""
        level = math.hypot(s.fx, s.fy)
        return (s.Z <= self.Zlim - self.slack
                and math.hypot(s.vx, s.vy, s.vz) <= self.speed - self.slack
                and abs(math.hypot(level, s.fz) - self.g) <= self.size - self.slack
                and math.atan2(level, s.fz) <= self.tilt - self.slack)

    def anchor(self, s):
        """Yb = xbar + c vbar + (1-k) G fbar, the point that holding steers."""
        lag = (1.0 - self.k) * self.G
        return s.x + self.c * s.vx + lag * s.fx, s.y + self.c * s.vy + lag * s.fy

    def capsule(self, points):
        """One capsule over the discs (x, y, r) and the straight ticks between them."""
        ax, ay = points[0][0], points[0][1]
        bx, by = points[-1][0], points[-1][1]
        ex, ey = bx - ax, by - ay
        long = ex * ex + ey * ey
        radius = 0.0
        for px, py, r in points:
            t = ((px - ax) * ex + (py - ay) * ey) / long if long > 0.0 else 0.0
            t = 0.0 if t < 0.0 else 1.0 if t > 1.0 else t
            far = r + math.hypot(px - ax - t * ex, py - ay - t * ey)
            if far > radius:
                radius = far
        return (ax, ay, bx, by, radius + self.slack)


class Plan:
    """Commands and nominal states per control step, the capsules that cover them (with
    the step each ends at), and the hold at the end."""

    def __init__(self, steps, capsules, xs, ys, bound, disc):
        self.steps, self.capsules = steps, capsules
        self.xs, self.ys, self.bound, self.disc = xs, ys, bound, disc
        self.i = 0

    def remaining(self):
        """The space still needed from the start of the step about to be flown."""
        return ([cap for end, cap in self.capsules if end > self.i]
                + [(self.xs, self.ys, self.xs, self.ys, self.disc)])


class Shield(DroneController):
    """controller = a DroneController class or factory, book = the world's space.Book.

    Counters of one run:
      replaced  steps, after the first, on which it did not send what the controller
                asked (shaped as the shield would fly it)
      first     the number of the first such step, or None
      bad       commands that counted as zero (not finite, or the controller raised)
      alarm     None, or why an assumption is broken. From then on it asks for zero
                and claims nothing

    verify=False flies a certificate or a world that breaks the assumptions. Only for
    tests and damaged shields.
    """

    def __init__(self, controller, book, certificate=CERTIFICATE, verify=True):
        certificate = read_certificate(certificate)
        if verify and checked(certificate):
            raise ValueError(f"the checker rejects the certificate: {checked(certificate)}")
        self.verify = verify
        self.rule = Rule(certificate)
        self.book = book
        self.inner = controller()
        self.id, self.body = 0, 0.3
        self._clear()

    def _clear(self):
        self.state = self.plan = self.alarm = self.first = None
        self.steps = self.replaced = self.bad = 0

    def reset(self, drone_id, info):
        """Refuses a run whose scenario visibly breaks an assumption. It cannot see them
        all: sensors wrapped by the caller and faults from hooks are the user's promise."""
        rule = self.rule
        kind = info.get("drone_type", {})
        scenario = info.get("scenario", {})
        self.id, self.body = drone_id, float(kind.get("radius", 0.3))
        self._clear()
        if self.verify:
            wrong = []
            for key, default, want in (
                    ("response_time", 0.2, rule.tau), ("drag", 0.1, rule.d),
                    ("max_accel", 5.0, rule.A), ("max_speed", 10.0, rule.V),
                    ("motor_tau_up", 0.03, rule.tau_up), ("motor_tau_down", 0.06, rule.tau_down),
                    ("tilt_tau", 0.1, rule.tilt_tau), ("max_tilt", 0.6, rule.max_tilt),
                    ("thrust_ratio", 2.0, rule.thrust_ratio)):
                if kind.get(key, default) != want:
                    wrong.append(f"{key} is {kind.get(key, default)}, certificate {want}")
            if kind.get("commands", "velocity") != "velocity":
                wrong.append("not a velocity drone")
            if scenario.get("model") != 3:
                wrong.append("not engine model 3")
            if "control_dt" in info and abs(info["control_dt"] - rule.step_time) > 1e-12:
                wrong.append(f"control_dt is {info['control_dt']}, not {rule.step_time}")
            wind = scenario.get("wind", {})
            wrong += breaches(kind, scenario, self.book.walls, rule.W)
            if wind.get("steady_z", 0) or any(z.get("wind_z", 0) for z in wind.get("zones", ())):
                wrong.append("the wind must be level")
            if wrong:
                raise ValueError("the shield's assumptions do not hold: " + "; ".join(wrong))
        self.inner.reset(drone_id, info)

    def on_lost(self, cause, t):
        self.inner.on_lost(cause, t)

    def _ask(self, obs):
        """(tx, ty, messages) of the wrapped controller; whatever is unusable is 0."""
        try:
            command = self.inner.step(obs)
            if command.kind != CMD_VELOCITY:
                raise ValueError("not a velocity command")
            out = []
            for value in (command.a, command.b):
                value = float(value)
                if not math.isfinite(value):
                    self.bad += 1
                    value = 0.0
                out.append(value)
            return out[0], out[1], command.messages
        except Exception:        # whatever the controller does, the shield flies on
            self.bad += 1
            return 0.0, 0.0, ()

    # ---- the safety test: every new plan is made by plan_from, and asks way()

    def way(self, space, end):
        """None if this piece of a plan is free, else the direction of what is in the
        way. end is the control step it ends at, None for the hold disc."""
        return self.book.blocked(self.id, self.body, space)

    def plan_from(self, source, ax, ay):
        """The plan "command (ax, ay) for a moment, then brake until calm, then hold",
        flown from the nominal state source. Returns (Plan, None), or (None, way) with
        the direction of what is in the way, or (None, None) if it fits no level."""
        rule = self.rule
        s = source.copy()
        steps, capsules = [], []
        points = [(s.x, s.y, s.X + rule.spread * s.Z)]
        for step in range(1, LIMIT + 1):
            tx, ty = rule.toward(s, ax, ay) if step <= EVERY else rule.braking(s)
            if not rule.fly(s, tx, ty, points):
                return None, None
            steps.append((tx, ty, s.copy()))
            done = step >= EVERY and rule.calm(s)
            if done or step % CHUNK == 0:
                capsule = rule.capsule(points)
                way = self.way([capsule], step)
                if way is not None:
                    return None, way
                capsules.append((step, capsule))
                points = [points[-1]]
            if done:
                break
        else:
            return None, None
        xs, ys = rule.anchor(s)
        bound = max(rule.BX, s.X)
        disc = rule.disc + (bound - rule.BX) + rule.slack
        way = self.way([(xs, ys, xs, ys, disc)], None)
        if way is not None:
            return None, way
        return Plan(steps, capsules, xs, ys, bound, disc), None

    # ---- one control step

    def _start(self, xm, ym):
        """At rest and |x - xm| <= E, so |X| <= E: hold here."""
        rule = self.rule
        self.state = rule.rest(xm, ym)
        disc = rule.disc + rule.slack
        self.plan = Plan([], [], xm, ym, rule.BX, disc)
        space = self.plan.remaining()
        if self.book.blocked(self.id, self.body, space) is not None:
            self._give_up("no room to start")
            space = [(xm, ym, xm, ym, rule.E + rule.slack)]
        self.book.put(self.id, self.body, space)

    def _give_up(self, why):
        """The alarm, said aloud once per reason: from here on the shield promises nothing."""
        self.alarm = why
        if self.verify:
            warnings.warn(f"a shield gave up ({why}): from here on it promises nothing",
                          RuntimeWarning, stacklevel=2)

    def _watch(self, obs):
        """Is a reading further from the nominal flight than the assumptions allow?"""
        rule, plan, s = self.rule, self.plan, self.state
        if plan.i >= len(plan.steps):
            far = math.hypot(obs.x - plan.xs, obs.y - plan.ys) - plan.disc
        else:
            far = math.hypot(obs.x - s.x, obs.y - s.y) - s.X - rule.spread * s.Z
        if far > rule.E + rule.slack:
            return "position reading too far from the plan"
        if obs.flags & OBS_VELOCITY:
            off = math.hypot(obs.vx - s.vx, obs.vy - s.vy)
            if not off <= rule.iv * s.Z + rule.Ev + rule.slack:
                return "speed reading too far from the plan"
        return None

    def commands(self, ax, ay, blocker):
        """What to try, best first: as asked, without the part towards what is in the
        way, and both at half speed."""
        long = math.hypot(ax, ay)
        if long > FASTEST:
            ax, ay = ax / long * FASTEST, ay / long * FASTEST
        yield ax, ay
        nx, ny = blocker()
        along = max(0.0, ax * nx + ay * ny)
        sx, sy = ax - along * nx, ay - along * ny
        yield sx, sy
        yield 0.5 * ax, 0.5 * ay
        yield 0.5 * sx, 0.5 * sy

    def choose(self, ax, ay, xm, ym):
        """The first new plan that is safe, or None."""
        rule, s = self.rule, self.state
        blocker = [(0.0, 0.0)]
        read = s.copy()                     # from the reading: |x - xm| <= E
        read.x, read.y, read.X = xm, ym, rule.E + rule.spread * s.Z
        kept = s.copy()                     # or from the estimate
        if self.plan.i >= len(self.plan.steps):
            kept.X = self.plan.bound
        tried = set()
        for wx, wy in self.commands(ax, ay, lambda: blocker[0]):
            if (wx, wy) in tried:
                continue
            tried.add((wx, wy))
            for source in (read, kept):
                plan, way = self.plan_from(source, wx, wy)
                if plan is not None:
                    return plan
                if way is not None and blocker[0] == (0.0, 0.0):
                    blocker[0] = way
        return None

    def hold(self, xm, ym):
        """One step of holding: let the reading pull the estimate if it is far off, steer
        the anchor to where the hold began, and fly the nominal."""
        rule, plan, s = self.rule, self.plan, self.state
        rho = rule.rho + (plan.bound - rule.BX)
        far = math.hypot(xm - s.x, ym - s.y)
        if far > rho:
            s.x += (xm - s.x) / far * rule.sigma
            s.y += (ym - s.y) / far * rule.sigma
        yx, yy = rule.anchor(s)
        tx, ty = -rule.gain * (yx - plan.xs), -rule.gain * (yy - plan.ys)
        long = math.hypot(tx, ty)
        if long > rule.u:               # only if a reading breaks the assumptions
            tx, ty = tx / long * rule.u, ty / long * rule.u
        lv = rule.levels[0]
        for _ in range(rule.n):
            wx, wy, wz = rule.wanted(s, tx, ty)
            rule.tick(s, wx, wy, wz, math.hypot(s.fx, s.fy, s.fz), math.hypot(wx, wy, wz))
            s.Z = lv["q"] * s.Z + lv["kick"] + lv["round"]
        s.X = plan.bound
        return tx, ty

    def step(self, obs):
        ax, ay, messages = self._ask(obs)
        xm, ym = obs.x, obs.y
        self.steps += 1
        if not self.alarm and not (obs.flags & OBS_POSITION and math.isfinite(xm)
                                   and math.isfinite(ym)):
            self._give_up("no fresh position reading")
        starting = self.plan is None
        if not self.alarm:
            if starting:
                self._start(xm, ym)
            if not self.alarm:
                why = self._watch(obs)
                if why:
                    self._give_up(why)
        if self.alarm:
            self.note("shield_alarm", self.alarm)
            return Command.velocity(0.0, 0.0, messages=messages)

        asked = self.rule.toward(self.state, ax, ay)
        if not starting and (self.steps - 2) % EVERY == 0:
            new = self.choose(ax, ay, xm, ym)
            if new is not None:
                self.plan = new
        plan = self.plan
        space = plan.remaining()             # from the start of this step
        if plan.i < len(plan.steps):
            tx, ty, after = plan.steps[plan.i]
            self.state = after.copy()
            plan.i += 1
        else:
            tx, ty = self.hold(xm, ym)
        self.book.put(self.id, self.body, space)
        if not starting and math.hypot(tx - asked[0], ty - asked[1]) > 1e-9:
            self.replaced += 1
            if self.first is None:
                self.first = self.steps
        return Command.velocity(tx, ty, messages=messages)
