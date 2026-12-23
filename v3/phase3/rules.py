"""The rule language of docs/rulebook.md: when, who, does what.

A rule sees only what the drone senses. A rulebook is an ordered list of rules: the
"always" rules shape the plan, then the first other rule that applies acts.
"""

import math
import sys
from pathlib import Path
from typing import NamedTuple

ROOT = Path(__file__).resolve().parents[2]
for _folder in (ROOT / "python", ROOT / "examples", ROOT / "v3" / "phase0" / "rules"):
    if str(_folder) not in sys.path:
        sys.path.append(str(_folder))

from aeroweave import CMD_VELOCITY, Command, DroneController  # noqa: E402
from brains import height_hold  # noqa: E402
from rule import (CROSSING, HEAD_ON, MISS_HEIGHT, MISS_LEVEL, SLOW, TURN,  # noqa: E402
                  closest, direction, gives_way, meeting_angle)

CLIMB = 2.0             # m/s
ROOM = 2.0              # m of free height needed to be sent that way
SHIFT = 1.5             # m to the right of the line
SHIFT_SPEED = 2.0       # m/s sideways at most
LIMIT = 0.7             # share of top speed under the speed limit
STACK_LEVEL, STACK_HEIGHT = 2.0, 3.0    # m
CROWD, CROWD_RANGE = 3, 12.0            # more than this many within this range
FLOOR, TOP_ROOM, HIGHEST = 3.0, 2.0, 27.0   # m: bands lie between these
BANDS = 4

MEETINGS = ("any", "head-on", "side", "overtaking")
WHO = ("right", "left", "lower", "higher", "slower", "faster", "both")
WHAT = ("slow", "stop", "climb", "descend", "turn-right", "turn-left", "shift-right")


class Rule(NamedTuple):
    when: str       # "2s-any" and so on, "stack", "crowd" or "always"
    who: str
    what: str

    @property
    def id(self):
        return f"{self.when}-{self.who}-{self.what}"


def _sensible(when, who, what):
    """The fixed list of combinations left out, decided before any flight."""
    if (who, what) in (("lower", "climb"), ("higher", "descend")):
        return False            # sends the two at each other
    if who == "both" and what in ("climb", "descend"):
        return False            # both move alike, nothing changes
    if when.endswith("head-on") and who in ("right", "left"):
        return False            # each has the other straight ahead: noise decides
    return True


def all_rules():
    """Every single rule, always in the same order."""
    out = [Rule(f"{t}s-{m}", w, a) for t in (2, 4) for m in MEETINGS for w in WHO
           for a in WHAT if _sensible(f"{t}s-{m}", w, a)]
    out += [Rule("stack", w, a) for w in ("lower", "higher") for a in WHAT
            if a != "stop" and _sensible("stack", w, a)]
    out += [Rule("crowd", "both", a) for a in ("slow", "shift-right")]
    out += [Rule("always", "both", a) for a in ("bands", "shift-right", "limit")]
    return out


KNOWN = {r.id: r for r in all_rules()}
KEEP_RIGHT = (KNOWN["always-both-shift-right"], KNOWN["4s-any-both-turn-right"])
PHASE0 = (KNOWN["2s-any-higher-climb"],)


def book_id(book):
    return "+".join(r.id for r in book) if book else "none"


def book_of(text):
    return () if text == "none" else tuple(KNOWN[part] for part in text.split("+"))


_MEETING = {"any": "", "head-on": " head-on", "side": " from the side",
            "overtaking": " flying the same way"}
_WHO = {"right": "the one that has the other on its right",
        "left": "the one that has the other on its left",
        "lower": "the lower one", "higher": "the higher one", "slower": "the slower one",
        "faster": "the faster one", "both": "both"}
_ONE = {"slow": "slows to 40 % of its speed", "stop": "stops", "climb": "climbs at 2 m/s",
        "descend": "descends at 2 m/s", "turn-right": "turns 40 degrees right",
        "turn-left": "turns 40 degrees left", "shift-right": "moves 1.5 m to the right of its line"}
_BOTH = {"slow": "slow to 40 % of their speed", "stop": "stop",
         "turn-right": "turn 40 degrees right", "turn-left": "turn 40 degrees left",
         "shift-right": "move 1.5 m to the right of their lines"}
_ALWAYS = {"bands": "Always fly in the height band of your direction (4 bands: east lowest, then "
                    "north, west, south).",
           "shift-right": "Always fly 1.5 m to the right of your line.",
           "limit": "Never fly faster than 70 % of your top speed."}


def sentence(rule):
    if rule.when == "always":
        return _ALWAYS[rule.what]
    if rule.when == "crowd":
        return (f"With more than {CROWD} drones within {CROWD_RANGE:g} m, "
                + _ONE[rule.what].replace("slows", "slow").replace("moves", "move")
                .replace("its", "your") + ".")
    does = _BOTH[rule.what] if rule.who == "both" else _ONE[rule.what]
    if rule.when == "stack":
        return (f"When one drone is less than {STACK_HEIGHT:g} m above another and within "
                f"{STACK_LEVEL:g} m level, {_WHO[rule.who]} {does}.")
    seconds, meeting = rule.when.split("s-", 1)
    return (f"When two drones{_MEETING[meeting]} will be closest within {seconds} seconds, less "
            f"than {MISS_LEVEL:g} m apart level and {MISS_HEIGHT:g} m in height, "
            f"{_WHO[rule.who]} {does}.")


def _yields(who, obs, n):
    if who == "faster":
        return not gives_way("slower", obs, n)
    return gives_way(who, obs, n)


def _meets(meeting, angle):
    if meeting == "any":
        return True
    if meeting == "head-on":
        return angle > HEAD_ON
    if meeting == "side":
        return CROSSING <= angle <= HEAD_ON
    return angle < CROSSING


class Ruled(DroneController):
    """A mind with a rulebook on top. obeys(drone_id) False: it ignores every rule."""

    def __init__(self, make_mind, book=(), obeys=lambda drone_id: True):
        self.make_mind = make_mind
        self.always = [r.what for r in book if r.when == "always"]
        self.stack = any(r.when == "stack" for r in book)
        self.rules = [(r, *(r.when.split("s-", 1) if r.when[0].isdigit() else ("0", r.when)))
                      for r in book if r.when != "always"]
        self.horizon = max((float(s) for _, s, _ in self.rules), default=0.0)
        self.obeys = obeys

    def reset(self, drone_id, info):
        self.mind = self.make_mind(drone_id)
        self.mind.reset(drone_id, info)
        self.free = not self.obeys(drone_id) or not (self.always or self.rules)
        if self.free:
            return
        scenario = info["scenario"]
        start = next(d for d in scenario["drones"] if d["id"] == drone_id)
        gx, gy, _ = info["waypoints"][-1]
        dx, dy = gx - start["x"], gy - start["y"]
        far = math.hypot(dx, dy) or 1.0
        self.ux, self.uy = dx / far, dy / far           # along its line
        self.sx, self.sy = start["x"], start["y"]
        self.gx, self.gy = gx, gy
        self.top = info["drone_type"]["max_speed"]
        self.ceiling = scenario["world"]["ceiling"]
        high = min(self.ceiling - TOP_ROOM, HIGHEST)
        quarter = int(((math.degrees(math.atan2(dy, dx)) + 45.0) % 360.0) // 90.0)
        self.band = FLOOR + (quarter + 0.5) * (high - FLOOR) / BANDS

    # ---- what to do ----
    def shift(self, obs, a, b):
        """Sideways towards SHIFT m right of the line; back onto it close to the goal."""
        right_x, right_y = self.uy, -self.ux
        now = (obs.x - self.sx) * right_x + (obs.y - self.sy) * right_y
        left = math.hypot(self.gx - obs.x, self.gy - obs.y)
        wanted = SHIFT * min(1.0, max(0.0, (left - 5.0) / 5.0))
        v = max(-SHIFT_SPEED, min(SHIFT_SPEED, wanted - now))
        old = a * right_x + b * right_y
        return a + (v - old) * right_x, b + (v - old) * right_y

    def act(self, what, obs, a, b, c):
        if what in ("climb", "descend"):
            height = obs.altitude if obs.has_altitude else obs.z
            above, below = self.ceiling - height, height
            up = what == "climb"
            if (above if up else below) >= ROOM:
                return a, b, CLIMB if up else -CLIMB
            if (below if up else above) >= ROOM:
                return a, b, -CLIMB if up else CLIMB
            what = "slow"
        if what == "slow":
            return SLOW * a, SLOW * b, c
        if what == "stop":
            return 0.0, 0.0, c
        if what == "shift-right":
            return (*self.shift(obs, a, b), c)
        angle = -TURN if what == "turn-right" else TURN
        cos, sin = math.cos(angle), math.sin(angle)
        return a * cos - b * sin, a * sin + b * cos, c

    def applies(self, obs):
        """What the first rule that applies says, or None."""
        neighbours = obs.neighbours
        if not neighbours:
            return None
        close = []                  # (time, level miss, id, neighbour), most urgent first
        if self.horizon:
            for n in neighbours:
                if n.dx * n.dvx + n.dy * n.dvy + n.dz * n.dvz > 0.0:
                    continue        # drawing apart
                t, level, height = closest(n)
                if 0.0 <= t <= self.horizon and level < MISS_LEVEL and height < MISS_HEIGHT:
                    close.append((t, level, n.other_id, n))
            close.sort(key=lambda c: c[:3])
        for rule, seconds, kind in self.rules:
            if kind == "crowd":
                near = sum(n.dx * n.dx + n.dy * n.dy + n.dz * n.dz < CROWD_RANGE ** 2
                           for n in neighbours)
                if near > CROWD:
                    return rule.what
            elif kind == "stack":
                for n in neighbours:
                    if (abs(n.dz) < STACK_HEIGHT and n.dx * n.dx + n.dy * n.dy < STACK_LEVEL ** 2
                            and _yields(rule.who, obs, n)):
                        return rule.what
            else:
                horizon = float(seconds)
                for t, _, _, n in close:
                    if t > horizon:
                        break
                    if ((kind == "any" or _meets(kind, meeting_angle(obs, n)))
                            and _yields(rule.who, obs, n)):
                        return rule.what
        return None

    def step(self, obs):
        command = self.mind.step(obs)
        if self.free:
            return command
        a, b, c = command.a, command.b, command.c
        for what in self.always:
            if what == "bands":
                c = height_hold(self.band, obs)
            elif what == "shift-right":
                a, b = self.shift(obs, a, b)
            else:
                speed, most = math.hypot(a, b), LIMIT * self.top
                if speed > most:
                    a, b = a * most / speed, b * most / speed
        what = self.applies(obs) if self.rules else None
        if what is not None:
            a, b, c = self.act(what, obs, a, b, c)
        return Command(CMD_VELOCITY, a, b, (), c)


if __name__ == "__main__":
    for r in all_rules():
        print(f"{r.id:34s} {sentence(r)}")
    print(len(all_rules()), "rules")
