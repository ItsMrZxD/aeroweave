"""Scripted test drones for defense scenarios (docs/guide.md).

Fixed paths only: nothing here learns, reacts to a defender or evades. Each is an
ordinary DroneController, so any other script plugs into TeamRunner the same way.
Where an intruder comes from is where the scenario puts its drone.

    StraightApproach   straight to the middle of a zone
    CurvedApproach     the same along a gentle bend
    Passerby           harmless traffic: a path that never enters a zone
    ScriptedPath       through given points, then it stays at the last one

`speed` is in m/s, `start` the time (s) at which it sets off (it hovers until
then): a number, or {drone_id: time} to stagger several. These command velocities,
so the drone type must take "velocity" commands.
"""

import math

from .command import Command
from .controller import DroneController
from .models import is_3d
from .teams import zones_of
from .types import OBS_POSITION

GAIN = 1.5              # 1/s: speed per metre to the last point, to settle there
REACH = 1.0             # m: a point on the way counts as passed
CURVE_POINTS = 12
CHECK_STEP = 0.1        # m: how finely a Passerby path is checked against the zones


class ScriptedPath(DroneController):
    """Fly through `points` [(x, y, z), ...] and stay at the last one."""

    def __init__(self, points=None, speed=5.0, start=0.0):
        self.points = points
        self.speed = speed
        self.start = start

    def reset(self, drone_id, info):
        scenario = info["scenario"]
        me = next(d for d in scenario["drones"] if d["id"] == drone_id)
        self.tall = is_3d(scenario)
        self.home = (me["x"], me["y"], me.get("z", scenario.get("start_altitude", 0.0)))
        self.dt = info["control_dt"]
        self.wait = (self.start.get(drone_id, 0.0) if isinstance(self.start, dict)
                     else self.start)
        self.path = [tuple(p) for p in self.build(drone_id, info)]
        self.next = 0
        self.steps = 0

    def build(self, drone_id, info):
        """The points to fly through, in order."""
        if not self.points:
            raise ValueError(f"drone {drone_id}: {type(self).__name__} needs points")
        return self.points

    def step(self, obs):
        t = self.steps * self.dt
        self.steps += 1
        if t < self.wait - 1e-9 or not obs.flags & OBS_POSITION:
            return Command.velocity(0.0, 0.0)
        while True:
            x, y, z = self.path[self.next]
            to = (x - obs.x, y - obs.y, z - obs.z if self.tall else 0.0)
            distance = math.hypot(*to)
            last = self.next == len(self.path) - 1
            if last or distance > REACH:
                break
            self.next += 1
        speed = min(self.speed, GAIN * distance) if last else self.speed
        scale = speed / distance if distance > 1e-9 else 0.0
        return Command.velocity(*(v * scale for v in to))


def _target(zone_id, info):
    zones = zones_of(info["scenario"])
    if not zones:
        raise ValueError("the scenario has no zone to approach")
    if zone_id is None:
        return zones[0]
    found = next((z for z in zones if z.id == zone_id), None)
    if found is None:
        raise ValueError(f"there is no zone {zone_id!r}")
    return found


class StraightApproach(ScriptedPath):
    """Straight from the start to the middle of a zone (default: the first one)."""

    def __init__(self, zone=None, speed=5.0, start=0.0):
        super().__init__(None, speed, start)
        self.zone = zone

    def build(self, drone_id, info):
        return [_target(self.zone, info).centre]


class CurvedApproach(ScriptedPath):
    """To the middle of a zone along one gentle bend: `bend` metres sideways at
    the control point of a quadratic curve, to the left if positive."""

    def __init__(self, zone=None, speed=5.0, start=0.0, bend=10.0):
        super().__init__(None, speed, start)
        self.zone = zone
        self.bend = bend

    def build(self, drone_id, info):
        a, c = self.home, _target(self.zone, info).centre
        dx, dy = c[0] - a[0], c[1] - a[1]
        length = math.hypot(dx, dy) or 1.0
        b = ((a[0] + c[0]) / 2 - dy / length * self.bend,
             (a[1] + c[1]) / 2 + dx / length * self.bend,
             (a[2] + c[2]) / 2)
        return [tuple((1 - u) ** 2 * a[k] + 2 * (1 - u) * u * b[k] + u ** 2 * c[k]
                      for k in range(3))
                for u in (n / CURVE_POINTS for n in range(1, CURVE_POINTS + 1))]


class Passerby(ScriptedPath):
    """Harmless traffic: through `points`, or else the drone's mission waypoints.
    A path that would enter a protected zone is refused."""

    def __init__(self, points=None, speed=4.0, start=0.0):
        super().__init__(points, speed, start)

    def build(self, drone_id, info):
        scenario = info["scenario"]
        points = self.points or [
            (w["x"], w["y"], w.get("z", self.home[2]))
            for w in scenario.get("mission", {}).get("waypoints", [])
            if w["drone"] == drone_id]
        if not points:
            raise ValueError(f"drone {drone_id}: Passerby needs points or waypoints")
        zones = zones_of(scenario)
        route = [self.home, *points]
        for a, b in zip(route, route[1:]):
            n = max(1, math.ceil(math.dist(a, b) / CHECK_STEP))
            for k in range(n + 1):
                x, y, z = (a[j] + (b[j] - a[j]) * k / n for j in range(3))
                if any(zone.contains(x, y, z if self.tall else None) for zone in zones):
                    raise ValueError(f"drone {drone_id}: its path enters a protected "
                                     "zone, so it is not harmless traffic")
        return points
