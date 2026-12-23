"""Locked away until the exam: two places and a mind no rule was chosen with.
traffic.py imports this for the exam (and for practice seeds with no rules) only."""

import math

from aeroweave import Command
from brains import Straight, height_hold

SWING, PERIOD = 2.0, 8.0    # m to each side of its line, s
LATE = 4.0                  # m before the goal it starts to brake


class Drifter(Straight):
    """Flies in slow curves round its line and brakes late. It heeds nobody."""

    def reset(self, drone_id, info):
        super().reset(drone_id, info)
        self.t = 0.7 * drone_id

    def step(self, obs):
        self.t += self.dt
        dx, dy = self.gx - obs.x, self.gy - obs.y
        far = math.hypot(dx, dy) or 1.0
        ux, uy = dx / far, dy / far
        ahead = self.speed if far > LATE else far
        side = SWING * 2 * math.pi / PERIOD * math.cos(2 * math.pi * self.t / PERIOD)
        side *= min(1.0, far / 15.0)
        return Command.velocity(ahead * ux - side * uy, ahead * uy + side * ux,
                                height_hold(self.height, obs))


def roundabout(centre, ceiling):
    """Five entries round a tower. Everyone flies to the second entry on."""
    tower = {"type": "polygon", "z0": 0.0, "z1": ceiling + 5.0,
             "points": [[round(centre + 7.0 * math.cos(math.pi * k / 4), 3),
                         round(centre + 7.0 * math.sin(math.pi * k / 4), 3)] for k in range(8)]}
    lines = []
    for k in range(5):
        a, b = math.radians(72 * k), math.radians(72 * k + 144)
        lines.append((math.cos(a), math.sin(a), math.cos(b), math.sin(b)))
    return [tower], lines


def corridor(centre):
    """Walls 14 m apart, open at the middle for the side entries. x runs along it."""
    walls = []
    for side in (-1, 1):
        y = centre + 7.0 if side > 0 else centre - 7.0 - 6.0
        for x in (centre - 70.0, centre + 8.0):
            walls.append({"type": "rect", "x": x, "y": y, "w": 62.0, "h": 6.0, "z0": 0.0,
                          "z1": 30.0})
    east, west, north, south = (-1, 0, 1, 0), (1, 0, -1, 0), (0, -1, 0, 1), (0, 1, 0, -1)
    return walls, [east, west, east, west, east, west, north, south]
