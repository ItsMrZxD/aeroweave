"""The 216 rules: when x who x what, on top of any brain.

A rule uses only the drone's own readings, noise and all. Two drones can then
disagree about who is lower or slower, so both or neither give way. That happens
to real aircraft too and is left in.

Own and neighbour direction come from the velocity (the neighbour's is own plus
relative). A drone slower than HOVER has no direction in its velocity, so its
compass heading is used instead: the way it was last going.
"""

import math
from typing import NamedTuple

from aeroweave import CMD_VELOCITY, Command, DroneController

WITHIN = (2.0, 4.0)                     # s to the closest approach
MEETINGS = ("any", "head-on", "crossing")
WHO = ("right", "left", "lower", "higher", "slower", "both")
WHAT = ("slow", "stop", "climb", "descend", "turn-right", "turn-left")

MISS_LEVEL = 4.0        # m
MISS_HEIGHT = 2.5       # m
HEAD_ON = 135.0         # degrees between headings, more than this
CROSSING = 45.0         # degrees, from this up to HEAD_ON
HOVER = 0.5             # m/s
SLOW = 0.4              # share of the level velocity kept
CLIMB = 2.0             # m/s
TURN = math.radians(40.0)


class Rule(NamedTuple):
    within: float
    meeting: str
    who: str
    what: str

    @property
    def id(self):
        return f"{self.within:g}s-{self.meeting}-{self.who}-{self.what}"


def all_rules():
    """All 216, always in the same order."""
    return [Rule(t, m, w, a) for t in WITHIN for m in MEETINGS for w in WHO for a in WHAT]


BOTH_TURN_RIGHT = Rule(4.0, "any", "both", "turn-right")

_MEETING_TEXT = {"any": "in any kind of meeting",
                 "head-on": "when the two meet head-on",
                 "crossing": "when the two paths cross from the side"}
_WHO_TEXT = {"right": "the drone that sees the other on its right",
             "left": "the drone that sees the other on its left",
             "lower": "the lower drone",
             "higher": "the higher drone",
             "slower": "the slower drone",
             "both": "both drones"}
# One drone / both drones.
_WHAT_TEXT = {
    "slow": ("slows to 40 % of its speed", "slow to 40 % of their speed"),
    "stop": ("stops", "stop"),
    "climb": ("climbs at 2 m/s", "climb at 2 m/s"),
    "descend": ("descends at 2 m/s", "descend at 2 m/s"),
    "turn-right": ("turns 40 degrees right", "turn 40 degrees right"),
    "turn-left": ("turns 40 degrees left", "turn 40 degrees left"),
}


def sentence(rule):
    if rule is None:
        return "No rule."
    what = _WHAT_TEXT[rule.what][rule.who == "both"]
    return (f"When two drones will be closest within {rule.within:g} seconds, "
            f"less than {MISS_LEVEL:g} m apart level and {MISS_HEIGHT:g} m in height, "
            f"{_MEETING_TEXT[rule.meeting]}, {_WHO_TEXT[rule.who]} {what}.")


def closest(n):
    """(seconds to the closest approach, level miss m, height miss m). The time is
    negative if the two are already drawing apart."""
    speed2 = n.dvx * n.dvx + n.dvy * n.dvy + n.dvz * n.dvz
    t = 0.0
    if speed2 > 1e-9:
        t = -(n.dx * n.dvx + n.dy * n.dvy + n.dz * n.dvz) / speed2
    return (t, math.hypot(n.dx + n.dvx * t, n.dy + n.dvy * t), abs(n.dz + n.dvz * t))


def direction(vx, vy, heading):
    if vx * vx + vy * vy >= HOVER * HOVER:
        return vx, vy
    return math.cos(heading), math.sin(heading)


def meeting_angle(obs, n):
    """Degrees between the two headings, 0 (same way) to 180 (nose to nose)."""
    ax, ay = direction(obs.vx, obs.vy, obs.heading)
    bx, by = direction(obs.vx + n.dvx, obs.vy + n.dvy, n.heading)
    return math.degrees(math.atan2(abs(ax * by - ay * bx), ax * bx + ay * by))


def is_meeting(meeting, obs, n):
    if meeting == "any":
        return True
    angle = meeting_angle(obs, n)
    if meeting == "head-on":
        return angle > HEAD_ON
    return CROSSING <= angle <= HEAD_ON


def gives_way(who, obs, n):
    if who == "both":
        return True
    if who in ("right", "left"):
        fx, fy = direction(obs.vx, obs.vy, obs.heading)
        side = fx * n.dy - fy * n.dx            # positive: the other is on the left
        return side < 0.0 if who == "right" else side > 0.0
    if who == "lower":
        return n.dz > 0.0
    if who == "higher":
        return n.dz < 0.0
    other_x, other_y = obs.vx + n.dvx, obs.vy + n.dvy
    return obs.vx * obs.vx + obs.vy * obs.vy < other_x * other_x + other_y * other_y


def most_urgent(rule, obs):
    """The matching neighbour whose closest approach comes first, or None."""
    best = None
    for n in obs.neighbours:
        # Cheapest tests first: this runs for every pair at every step.
        if n.dx * n.dvx + n.dy * n.dvy + n.dz * n.dvz > 0.0:
            continue                                        # drawing apart
        t, level, height = closest(n)
        if not (0.0 <= t <= rule.within and level < MISS_LEVEL and height < MISS_HEIGHT):
            continue
        key = (t, level, n.other_id)
        if best is not None and key >= best[0]:
            continue
        if is_meeting(rule.meeting, obs, n) and gives_way(rule.who, obs, n):
            best = (key, n)
    return None if best is None else best[1]


def act(what, command):
    """The brain's command with the rule's action on it. Only the velocity changes."""
    a, b, c = command.a, command.b, command.c
    if what == "slow":
        a, b = SLOW * a, SLOW * b
    elif what == "stop":
        a, b = 0.0, 0.0
    elif what == "climb":
        c = CLIMB
    elif what == "descend":
        c = -CLIMB
    else:
        angle = -TURN if what == "turn-right" else TURN
        cos, sin = math.cos(angle), math.sin(angle)
        a, b = a * cos - b * sin, a * sin + b * cos
    return Command(CMD_VELOCITY, a, b, (), c)


class Ruled(DroneController):
    """A drone's brain with a rule on top. The kind is picked by drone id in
    reset(), so the order in which the runner makes controllers does not matter."""

    def __init__(self, make_brain, rule=None, on_obs=None):
        self.make_brain = make_brain        # drone id -> brain
        self.rule = rule
        self.on_obs = on_obs

    def reset(self, drone_id, info):
        self.brain = self.make_brain(drone_id)
        self.brain.reset(drone_id, info)

    def step(self, obs):
        if self.on_obs:
            self.on_obs(obs)
        command = self.brain.step(obs)
        if self.rule is not None and most_urgent(self.rule, obs) is not None:
            return act(self.rule.what, command)
        return command
