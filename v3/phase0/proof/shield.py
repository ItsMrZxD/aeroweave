"""The fence shield: wraps any drone controller so its drone stays inside a rectangle.

It uses only the drone's own readings (obs) and the numbers of a certificate that
checker.py accepts; docs/how-it-was-checked.md, has the maths. The fence bounds
the drone's centre: leave room for the body.
"""

import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parents[2] / "python"))

import checker  # noqa: E402
from aeroweave import OBS_POSITION, OBS_VELOCITY, Command, DroneController  # noqa: E402
from aeroweave.types import CMD_VELOCITY  # noqa: E402

CERTIFICATE = HERE / "certificate.json"
FRESH = OBS_POSITION | OBS_VELOCITY


def read_certificate(source=CERTIFICATE):
    """A certificate dict, from a dict or a file."""
    if isinstance(source, dict):
        return source
    with open(source, encoding="utf-8") as f:
        return json.load(f)


class Rule:
    """The certificate's numbers as floats, and the shield's two formulas."""

    def __init__(self, certificate):
        p = checker.load(certificate)
        self.p = p
        self.n = int(p["n"])
        for name in ("h", "tau", "d", "A", "V", "W", "E", "Ev", "eps", "b", "B",
                     "alpha", "beta", "slack", "min_width"):
            setattr(self, name, float(p[name]))
        # The speed box with rounding (checker, Lemma 1).
        self.top = float(p["B"] + p["eps"] / min(p["h"] / p["tau"], p["d"] * p["h"]))
        self.g = (self.A + self.V * self.d) * self.h    # most v can change in a tick

    def reserve(self, v):
        return (self.alpha * v + self.beta) * v if v > 0.0 else 0.0

    def cut(self, t):
        """A command cut to the box."""
        return min(max(t, -self.B), self.B)

    def reach(self, vm):
        """How far beyond the position reading the drone could need, moving towards
        that side with speed reading vm and any command for one control step."""
        total = self.E + self.slack + self.n * self.eps
        u = 0.0
        for k in range(1, self.n + 1):
            u = min(vm + self.Ev + k * (self.g + self.eps), self.top)
            total += max(u, 0.0) * self.h
        return total + self.reserve(u)

    def safe(self, xm, vm, limit):
        """Upper side. For a lower side pass -xm, -vm, -limit."""
        return xm + self.reach(vm) <= limit

    def brake(self, vm):
        """The braking command towards the upper side. Lower side: -brake(-vm)."""
        return self.cut(min(vm, max(vm - self.tau * self.b, -self.Ev)))


class Shield(DroneController):
    """controller = a DroneController class or factory. fence = (x_min, y_min,
    x_max, y_max). One Shield per drone: pass run() a function that makes one.

    braked     per step: did the shield replace the command
    unfresh    steps without fresh readings. Then the assumptions are broken and
               nothing is claimed; the drone is only told to stop
    bad        commands of the controller that counted as 0 (not finite, or it raised)

    verify=False flies a certificate the checker rejects. Only for tests.
    """

    def __init__(self, controller, certificate=CERTIFICATE, fence=None, verify=True):
        certificate = read_certificate(certificate)
        if verify:
            failed = {k: v for k, v in checker.check(certificate).items() if v}
            if failed:
                raise ValueError(f"the checker rejects the certificate: {failed}")
        self.rule = Rule(certificate)
        if fence is None:
            raise ValueError("a shield needs a fence (x_min, y_min, x_max, y_max)")
        self.x0, self.y0, self.x1, self.y1 = (float(v) for v in fence)
        width = min(self.x1 - self.x0, self.y1 - self.y0)
        if not width >= self.rule.min_width:
            raise ValueError(f"the fence is {width} m across, the certificate needs "
                             f"{self.rule.min_width} m")
        self.inner = controller()
        self.braked = []
        self.unfresh = 0
        self.bad = 0

    def reset(self, drone_id, info):
        """Refuses a run that visibly breaks an assumption. It cannot see them all:
        faults, sensor error sizes and wind strength are the user's promise."""
        rule = self.rule
        kind = info.get("drone_type", {})
        scenario = info.get("scenario", {})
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
        if "control_dt" in info and abs(info["control_dt"] - rule.n * rule.h) > 1e-12:
            wrong.append(f"control_dt is {info['control_dt']}, not {rule.n * rule.h}")
        if scenario.get("wind", {}).get("gust_strength", 0) > 0:
            wrong.append("gusts have no bound")
        if wrong:
            raise ValueError("the shield's assumptions do not hold: " + "; ".join(wrong))
        self.braked, self.unfresh, self.bad = [], 0, 0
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

    def step(self, obs):
        rule = self.rule
        tx, ty, messages = self._ask(obs)
        readings = (obs.x, obs.y, obs.vx, obs.vy)
        if obs.flags & FRESH != FRESH or not all(map(math.isfinite, readings)):
            self.unfresh += 1
            self.braked.append(True)
            return Command.velocity(0.0, 0.0, messages=messages)

        high_x = not rule.safe(obs.x, obs.vx, self.x1)
        low_x = not rule.safe(-obs.x, -obs.vx, -self.x0)
        high_y = not rule.safe(obs.y, obs.vy, self.y1)
        low_y = not rule.safe(-obs.y, -obs.vy, -self.y0)
        brake = high_x or low_x or high_y or low_y
        self.braked.append(brake)
        if not brake:
            return Command.velocity(rule.cut(tx), rule.cut(ty), messages=messages)

        def axis(vm, high, low):
            if high:
                return rule.brake(vm)
            if low:
                return -rule.brake(-vm)
            return rule.cut(vm)      # hold the speed, so the braking stays exact

        return Command.velocity(axis(obs.vx, high_x, low_x), axis(obs.vy, high_y, low_y),
                                messages=messages)
