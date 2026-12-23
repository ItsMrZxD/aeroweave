"""The stage A shield: wraps any drone controller so that its drone touches no wall and
no other shielded drone (docs/shield.md).

One Shield per drone, one space.Book per world. The shield holds a plan: fly the next
command, brake to a stop, hold there. It takes a new plan only if safe() says that the
plan's space is free; otherwise it flies on with the plan in hand. It uses the drone's
own readings and the numbers of a certificate that checker.py accepts.

Two rules make the book right while drones are asked one after another:
- what a drone has in the book covers it from the START of the control step it is in,
  so a drone asked later in the same step still sees where it is now;
- on its first step a shield only reserves its hold. All drones must take their first
  step in the same control step, so that every start is in the book before any plan.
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

import checker  # noqa: E402
from aeroweave import OBS_POSITION, OBS_VELOCITY, Command, DroneController  # noqa: E402
from aeroweave.types import CMD_VELOCITY  # noqa: E402
from space import breaches, point_segment  # noqa: E402

CERTIFICATE = HERE / "certificate2.json"


def read_certificate(source=CERTIFICATE):
    """A certificate dict, from a dict or a file."""
    if isinstance(source, dict):
        return source
    with open(source, encoding="utf-8") as f:
        return json.load(f)


class Rule:
    """The certificate's numbers as floats, and the flight rule of clean commands."""

    def __init__(self, certificate):
        p = checker.load(certificate)
        self.p = p
        for name in checker.NAMES:
            setattr(self, name, float(p[name]))
        self.n, self.N = int(p["n"]), int(p["N"])
        self.rho = 1.0 - self.h / self.tau
        self.c = self.tau - self.h
        self.powers = [self.rho ** k for k in range(self.n + 1)]
        self.step_time = self.n * self.h
        # What (t - vbar)/tau + vbar d may be long, so that no limit acts (Lemma 2).
        self.motor = (self.A - self.Z * (1.0 / self.tau - self.d) - self.W * self.d
                      - self.slack)
        self.hold_speed = self.u - self.slack

    def clean(self, tx, ty, vx, vy):
        """The clean command nearest to (tx, ty) from nominal speed (vx, vy)."""
        long = math.hypot(tx, ty)
        if long > self.S:
            tx, ty = tx / long * self.S, ty / long * self.S
        keep = 1.0 - self.tau * self.d
        dx, dy = tx - keep * vx, ty - keep * vy
        long, limit = math.hypot(dx, dy), self.tau * self.motor
        if long > limit:
            tx, ty = keep * vx + dx / long * limit, keep * vy + dy / long * limit
        return tx, ty

    def brake(self, vx, vy):
        speed, drop = math.hypot(vx, vy), self.tau * self.b
        if speed <= drop:
            return 0.0, 0.0
        return vx * (1.0 - drop / speed), vy * (1.0 - drop / speed)

    def hold(self, xm, ym, sx, sy):
        tx, ty = -self.q * (xm - sx), -self.q * (ym - sy)
        long = math.hypot(tx, ty)
        if long > self.u:               # only if a reading breaks the assumptions
            tx, ty = tx / long * self.u, ty / long * self.u
        return tx, ty

    def nominal(self, x, y, vx, vy, tx, ty, k):
        """The nominal flight k <= n ticks after (x, y, vx, vy) under command t."""
        keep = self.powers[k]
        lag = self.c * (1.0 - keep)
        return (x + k * self.h * tx + lag * (vx - tx), y + k * self.h * ty + lag * (vy - ty),
                tx + (vx - tx) * keep, ty + (vy - ty) * keep)

    def stop(self, x, y, vx, vy):
        """Braking from here: (ticks until holding starts, where it holds).

        One braking step lowers the speed by fall and moves xbar + c vbar by n h t
        along the line; with command 0 that point stays. So no flight has to be
        stepped. One step is added to the ticks against rounding."""
        speed, drop = math.hypot(vx, vy), self.tau * self.b
        sx, sy = x + self.c * vx, y + self.c * vy
        keep = self.powers[self.n]
        steps = 0
        if speed > drop:
            fall = drop * (1.0 - keep)
            steps = math.ceil((speed - drop) / fall)
            far = self.step_time * (steps * (speed - drop) - fall * steps * (steps - 1) / 2)
            sx += vx / speed * far
            sy += vy / speed * far
            speed -= steps * fall
        if speed > self.hold_speed:
            steps += math.ceil(math.log(self.hold_speed / speed) / math.log(keep))
        return self.n * (steps + 1), sx, sy

    def disc_at(self, x, y):
        return (x, y, x, y, self.disc + self.slack)

    def plan_space(self, x, y, vx, vy, bx, tx, ty):
        """The space of "command t for one step, then brake, then hold", from nominal
        place (x, y), speed (vx, vy) and |X| <= bx. Returns (space, ticks, r_end)."""
        points = [self.nominal(x, y, vx, vy, tx, ty, k) for k in range(1, self.n + 1)]
        x1, y1, vx1, vy1 = points[-1]
        bulge = max((point_segment(px, py, x, y, x1, y1)[0] for px, py, _, _ in points[:-1]),
                    default=0.0)
        first = bx + self.lag + self.n * self.grow + self.slack
        ticks, sx, sy = self.stop(x1, y1, vx1, vy1)
        ticks += self.n
        r_end = bx + self.lag + ticks * self.grow + self.slack
        space = [(x, y, x1, y1, first + bulge), (x1, y1, sx, sy, r_end), self.disc_at(sx, sy)]
        return space, ticks, r_end


class Plan:
    """The plan in hand: the nominal state now, and where it ends."""

    def __init__(self, x, y, vx, vy, bx, sx, sy, r_end, holding):
        self.x, self.y, self.vx, self.vy, self.bx = x, y, vx, vy, bx
        self.sx, self.sy, self.r_end, self.holding = sx, sy, r_end, holding


class Shield(DroneController):
    """controller = a DroneController class or factory, book = the world's space.Book.

    Counters of one run:
      replaced  steps, after the first, on which it did not send what the controller
                asked (made clean)
      first     the number of the first such step, or None
      bad       commands that counted as zero (not finite, or the controller raised)
      alarm     None, or why an assumption is broken. From then on it asks for zero
                and claims nothing

    verify=False flies a certificate or a world that breaks the assumptions. Only for
    tests and the search outside the limits.
    """

    def __init__(self, controller, book, certificate=CERTIFICATE, verify=True):
        certificate = read_certificate(certificate)
        if verify:
            failed = {k: v for k, v in checker.check(certificate).items() if v}
            if failed:
                raise ValueError(f"the checker rejects the certificate: {failed}")
        self.verify = verify
        self.rule = Rule(certificate)
        self.book = book
        self.inner = controller()
        self.id, self.body = 0, 0.3
        self._clear()

    def _clear(self):
        self.plan = None
        self.alarm = None
        self.steps = self.replaced = self.bad = 0
        self.first = None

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
            for key, default, want in (("response_time", 0.2, rule.tau),
                                       ("drag", 0.1, rule.d), ("max_accel", 5.0, rule.A),
                                       ("max_speed", 10.0, rule.V)):
                if kind.get(key, default) != want:
                    wrong.append(f"{key} is {kind.get(key, default)}, certificate {want}")
            if kind.get("commands", "velocity") != "velocity":
                wrong.append("not a velocity drone")
            if scenario.get("model", 2) != 2:
                wrong.append("not engine model 2")
            if "control_dt" in info and abs(info["control_dt"] - rule.step_time) > 1e-12:
                wrong.append(f"control_dt is {info['control_dt']}, not {rule.step_time}")
            wrong += breaches(kind, scenario, self.book.walls, rule.W)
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
            values, messages = (command.a, command.b), command.messages
            out = []
            for value in values:
                value = float(value)
                if not math.isfinite(value):
                    self.bad += 1
                    value = 0.0
                out.append(value)
        except Exception:        # whatever the controller does, the shield flies on
            self.bad += 1
            return 0.0, 0.0, ()
        return out[0], out[1], messages

    # ---- the safety test: every new plan passes through here, nothing else counts

    def safe(self, bx, ticks, space):
        """None if the plan may be taken, else the direction of what is in the way."""
        if not (bx <= self.rule.X0 and ticks <= self.rule.N):
            return (0.0, 0.0)
        return self.book.blocked(self.id, self.body, space)

    # ---- one control step

    def _start(self, xm, ym):
        """At rest, |x - xm| <= E and v = vbar = 0, so |X| <= E: hold here."""
        rule = self.rule
        self.plan = Plan(xm, ym, 0.0, 0.0, rule.E, xm, ym, 0.0, True)
        space = [rule.disc_at(xm, ym)]
        if self.safe(rule.E, 0, space) is not None:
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
        rule, plan = self.rule, self.plan
        if plan.holding:
            far = math.hypot(obs.x - plan.sx, obs.y - plan.sy) - rule.disc
        else:
            far = math.hypot(obs.x - plan.x, obs.y - plan.y) - plan.bx - rule.lag
        if far > rule.E + rule.slack:
            return "position reading too far from the plan"
        if obs.flags & OBS_VELOCITY:
            off = math.hypot(obs.vx - plan.vx, obs.vy - plan.vy)
            if not off <= rule.Z + rule.Ev + rule.slack:
                return "speed reading too far from the plan"
        return None

    def commands(self, ax, ay, blocker):
        """What to try, best first: as asked, without the part towards what is in the
        way, and both at half speed."""
        long = math.hypot(ax, ay)
        if long > self.rule.S:
            ax, ay = ax / long * self.rule.S, ay / long * self.rule.S
        yield ax, ay
        nx, ny = blocker()
        along = max(0.0, ax * nx + ay * ny)
        sx, sy = ax - along * nx, ay - along * ny
        yield sx, sy
        yield 0.5 * ax, 0.5 * ay
        yield 0.5 * sx, 0.5 * sy

    def choose(self, ax, ay, xm, ym):
        """The first new plan that is safe: (command, Plan, space), or None."""
        rule, plan = self.rule, self.plan
        blocker = [(0.0, 0.0)]
        sources = [(xm, ym, rule.E + rule.lag)]          # from the reading (Lemma 5),
        if plan.bx <= rule.X0:                           # else from the nominal place
            sources.append((plan.x, plan.y, plan.bx))
        tried = set()
        for wx, wy in self.commands(ax, ay, lambda: blocker[0]):
            tx, ty = rule.clean(wx, wy, plan.vx, plan.vy)
            if (tx, ty) in tried:
                continue
            tried.add((tx, ty))
            for x, y, bx in sources:
                space, ticks, r_end = rule.plan_space(x, y, plan.vx, plan.vy, bx, tx, ty)
                found = self.safe(bx, ticks, space)
                if found is None:
                    sx, sy = space[-1][:2]
                    new = Plan(x, y, plan.vx, plan.vy, bx, sx, sy, r_end, False)
                    return (tx, ty), new, space
                if blocker[0] == (0.0, 0.0):
                    blocker[0] = found
        return None

    def fly_on(self, xm, ym):
        """The next command of the plan in hand. It needs no test: it was tested."""
        rule, plan = self.rule, self.plan
        if not plan.holding and math.hypot(plan.vx, plan.vy) <= rule.hold_speed:
            plan.holding = True
        if plan.holding:
            return rule.hold(xm, ym, plan.sx, plan.sy)
        return rule.brake(plan.vx, plan.vy)

    def remaining(self):
        """The space the plan in hand still needs from its nominal state now. A braking
        command moves along the line to the hold, so the capsule covers this step."""
        rule, plan = self.rule, self.plan
        if plan.holding:
            return [rule.disc_at(plan.sx, plan.sy)]
        return [(plan.x, plan.y, plan.sx, plan.sy, plan.r_end), rule.disc_at(plan.sx, plan.sy)]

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
        if starting:            # reserve and stay: the others have not all reserved yet
            self.plan.bx += self.rule.n * self.rule.grow
            return Command.velocity(0.0, 0.0, messages=messages)

        rule = self.rule
        asked = rule.clean(ax, ay, self.plan.vx, self.plan.vy)
        chosen = self.choose(ax, ay, xm, ym)
        if chosen:
            (tx, ty), self.plan, space = chosen
        else:
            tx, ty = self.fly_on(xm, ym)
            space = self.remaining()        # from where it is now, before this step
        if math.hypot(tx - asked[0], ty - asked[1]) > 1e-9:
            self.replaced += 1
            if self.first is None:
                self.first = self.steps
        plan = self.plan
        plan.x, plan.y, plan.vx, plan.vy = rule.nominal(plan.x, plan.y, plan.vx, plan.vy,
                                                        tx, ty, rule.n)
        plan.bx += rule.n * rule.grow
        self.book.put(self.id, self.body, space)
        return Command.velocity(tx, ty, messages=messages)
