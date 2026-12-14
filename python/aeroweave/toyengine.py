"""A second engine, in plain Python: proof that engines are swappable.

Supports velocity drones, world edges, rectangle obstacles, drone-drone
crashes, waypoints, end conditions, an exact neighbour sensor and radio with
range only (no loss, no delay). No sensor noise, so the seed changes nothing.
Not bit-identical to the C++ core. Turn drones and polygon obstacles are
refused, as is anything else it cannot do honestly.

It is engine model 1: a scenario that asks for "model": 2 is refused (without
the key it runs, as model 1).

The M4 scenario keys are accepted and IGNORED: wind, battery (always full), the
extra sensor settings, the range finder (Obs.ranges stays empty), radio_zones,
the ground link (a FleetController talks to the drones directly) and faults
(inject() is refused). mission.coverage is measured by the runner, so it works.
"""

import json
import math
import platform

from .engine import Engine, EngineError, World
from .types import (CMD_NONE, CMD_VELOCITY, DRONE_ACTIVE, DRONE_CRASHED, EV_COLLISION,
                    EV_DRONE_LOST, EV_END, EV_GOAL_REACHED, HIT_DRONE, HIT_EDGE,
                    HIT_OBSTACLE, LOST_CRASH, Envelope, Event, Neighbour, Obs, State)

_ALL_FLAGS = 0xF
_MAX_DT = 0.02          # s, longest physics tick
_INVALID_ARG = -1
_SCENARIO = -3


class _Drone:
    def __init__(self, spec, kind):
        self.id = spec["id"]
        self.x, self.y = float(spec["x"]), float(spec["y"])
        self.vx = self.vy = 0.0
        self.heading = float(spec.get("heading", 0.0))
        self.command = (0.0, 0.0)
        self.status = DRONE_ACTIVE
        self.radius = kind.get("radius", 0.3)
        self.max_speed = kind.get("max_speed", 10.0)
        self.max_accel = kind.get("max_accel", 5.0)
        self.response_time = kind.get("response_time", 0.2)
        self.drag = kind.get("drag", 0.1)
        self.neighbour_range = kind.get("sensors", {}).get("neighbour_range", 0.0)
        self.radio_range = kind.get("radio", {}).get("range", 0.0)
        self.waypoints = []      # (x, y, radius)
        self.reached = 0
        self.on_edge = set()


def _capped(x, y, limit):
    length = math.hypot(x, y)
    if length <= limit:
        return x, y
    return x * limit / length, y * limit / length


def _distance(a, b):
    return math.hypot(b.x - a.x, b.y - a.y)


def _touches_rect(drone, rect):
    x, y, w, h = rect
    near_x = min(max(drone.x, x), x + w)
    near_y = min(max(drone.y, y), y + h)
    return math.hypot(drone.x - near_x, drone.y - near_y) <= drone.radius


class ToyEngine(Engine):
    name = "toy"

    def version(self):
        return "0.1"

    def build_info(self):
        return f"python {platform.python_version()}"

    def create(self, scenario, seed=0, cheat=False):
        try:
            if isinstance(scenario, str):
                scenario = json.loads(scenario)
            return ToyWorld(scenario)
        except (KeyError, TypeError, ValueError) as e:
            raise EngineError(f"scenario: {type(e).__name__}: {e}", _SCENARIO) from e


class ToyWorld(World):
    def __init__(self, scenario):
        if scenario["format"] != 1:
            raise ValueError("format must be 1")
        if scenario.get("model", 1) == 3:
            raise ValueError("toy engine is 2D only: model 3 (3D) needs the C++ engine")
        if scenario.get("model", 1) != 1:
            raise ValueError("toy engine is model 1 only")
        self.width = scenario["world"]["width"]
        self.height = scenario["world"]["height"]
        hz = scenario.get("control_hz", 50)
        self.ticks_per_step = max(1, math.ceil(1.0 / hz / _MAX_DT - 1e-9))
        self.dt = 1.0 / hz / self.ticks_per_step
        self.end_tick = round(scenario["time_limit"] / self.dt)
        self.end_on_mission = scenario.get("end", {}).get("on_mission_done", True)
        self.collisions = scenario.get("collisions", "crash") == "crash"

        self.rects = []
        for obstacle in scenario.get("obstacles", []):
            if obstacle["type"] != "rect":
                raise ValueError(f"toy engine has no {obstacle['type']!r} obstacles")
            self.rects.append(tuple(obstacle[k] for k in ("x", "y", "w", "h")))

        self.drones = {}
        for spec in sorted(scenario["drones"], key=lambda d: d["id"]):
            kind = scenario["drone_types"][spec["type"]]
            if kind.get("commands", "velocity") != "velocity":
                raise ValueError("toy engine has velocity drones only")
            if spec["id"] in self.drones:
                raise ValueError(f"duplicate drone id {spec['id']}")
            self.drones[spec["id"]] = _Drone(spec, kind)
        if not self.drones:
            raise ValueError("drones must not be empty")
        for w in scenario.get("mission", {}).get("waypoints", []):
            self.drones[w["drone"]].waypoints.append(
                (w["x"], w["y"], w.get("radius", 1.0)))

        if self.collisions:
            everyone = list(self.drones.values())
            for i, a in enumerate(everyone):
                if any(_touches_rect(a, r) for r in self.rects):
                    raise ValueError(f"drone {a.id} starts inside an obstacle")
                for b in everyone[i + 1:]:
                    if _distance(a, b) < a.radius + b.radius:
                        raise ValueError(f"drones {a.id} and {b.id} start overlapping")

        self.tick = 0
        self.ended = False
        self.closed = False
        self._events = []
        self._queued = []       # sent, not yet resolved
        self._in_flight = []    # resolved, delivered on the next tick
        self._received = []

    def _open(self):
        if self.closed:
            raise EngineError("world is closed")

    def _active(self):
        return [d for d in self.drones.values() if d.status == DRONE_ACTIVE]

    def model_version(self):
        return 1

    # ---- stepping -------------------------------------------------------

    def step(self, commands):
        self._open()
        if self.ended:
            raise EngineError("world is done", _INVALID_ARG)
        commands = dict(commands)
        for i, c in commands.items():
            if i not in self.drones:
                raise EngineError(f"unknown drone {i}", _INVALID_ARG)
            if c.kind not in (CMD_NONE, CMD_VELOCITY):
                raise EngineError(f"drone {i} takes velocity commands only", _INVALID_ARG)
            if not (math.isfinite(c.a) and math.isfinite(c.b)):
                raise EngineError(f"command for drone {i} is not finite", _INVALID_ARG)
        for i, c in commands.items():
            if c.kind == CMD_VELOCITY:
                self.drones[i].command = (c.a, c.b)
        self._resolve_radio()
        for _ in range(self.ticks_per_step):
            self._tick()
            if self.ended:
                break

    def _tick(self):
        self.tick += 1
        now = self.time()
        moved = self._active()
        for d in moved:
            self._move(d)
        for d in moved:
            self._walls(d, now)
        if self.collisions:
            self._obstacles(now)
            self._crashes(now)
        for d in self._active():
            if d.reached < len(d.waypoints):
                x, y, radius = d.waypoints[d.reached]
                if math.hypot(x - d.x, y - d.y) <= radius:
                    self._events.append(
                        Event(now, EV_GOAL_REACHED, d.id, -1, float(d.reached)))
                    d.reached += 1
        self._deliver()
        self._check_end(now)

    def _move(self, d):
        dt = self.dt
        tx, ty = _capped(*d.command, d.max_speed)
        ax = (tx - d.vx) / d.response_time + d.drag * d.vx
        ay = (ty - d.vy) / d.response_time + d.drag * d.vy
        ax, ay = _capped(ax, ay, d.max_accel)
        d.vx, d.vy = _capped(d.vx + (ax - d.drag * d.vx) * dt,
                             d.vy + (ay - d.drag * d.vy) * dt, d.max_speed)
        d.x += d.vx * dt
        d.y += d.vy * dt
        if math.hypot(d.vx, d.vy) > 0.05:
            d.heading = math.atan2(d.vy, d.vx)

    def _walls(self, d, now):
        r = d.radius
        for edge, crossed in (("left", d.x < r), ("right", d.x > self.width - r),
                              ("bottom", d.y < r), ("top", d.y > self.height - r)):
            if crossed:
                if edge == "left":
                    d.x, d.vx = r, max(d.vx, 0.0)
                elif edge == "right":
                    d.x, d.vx = self.width - r, min(d.vx, 0.0)
                elif edge == "bottom":
                    d.y, d.vy = r, max(d.vy, 0.0)
                else:
                    d.y, d.vy = self.height - r, min(d.vy, 0.0)
                if edge not in d.on_edge:
                    d.on_edge.add(edge)
                    self._events.append(
                        Event(now, EV_COLLISION, d.id, -1, float(HIT_EDGE)))
        # An edge is left once the drone is clear of it again.
        if d.x > r:
            d.on_edge.discard("left")
        if d.x < self.width - r:
            d.on_edge.discard("right")
        if d.y > r:
            d.on_edge.discard("bottom")
        if d.y < self.height - r:
            d.on_edge.discard("top")

    def _lose(self, d, now):
        d.status = DRONE_CRASHED
        d.vx = d.vy = 0.0
        self._events.append(Event(now, EV_DRONE_LOST, d.id, -1, float(LOST_CRASH)))

    def _obstacles(self, now):
        for d in self._active():
            if any(_touches_rect(d, r) for r in self.rects):
                self._events.append(
                    Event(now, EV_COLLISION, d.id, -1, float(HIT_OBSTACLE)))
                self._lose(d, now)

    def _crashes(self, now):
        # Sweep along x so only nearby pairs are measured.
        flying = sorted(self._active(), key=lambda d: d.x)
        if not flying:
            return
        widest = max(d.radius for d in flying)
        hits = {}               # drone id -> ids it overlaps
        for i, a in enumerate(flying):
            for b in flying[i + 1:]:
                if b.x - a.x >= a.radius + widest:
                    break
                if _distance(a, b) < a.radius + b.radius:
                    hits.setdefault(a.id, []).append(b.id)
                    hits.setdefault(b.id, []).append(a.id)
        for i in sorted(hits):
            for other in sorted(hits[i]):
                self._events.append(Event(now, EV_COLLISION, i, other, float(HIT_DRONE)))
            self._lose(self.drones[i], now)

    def _check_end(self, now):
        with_goals = [d for d in self.drones.values() if d.waypoints]
        if (self.end_on_mission and with_goals
                and all(d.reached == len(d.waypoints) for d in with_goals)):
            reason = 2
        elif not self._active():
            reason = 3
        elif self.tick >= self.end_tick:
            reason = 1
        else:
            return
        self.ended = True
        self._events.append(Event(now, EV_END, -1, -1, float(reason)))

    # ---- radio ----------------------------------------------------------

    def send(self, messages):
        self._open()
        messages = [Envelope(*m) for m in messages]
        for m in messages:
            sender = self.drones.get(m.from_id)
            if (sender is None or sender.status != DRONE_ACTIVE or sender.radio_range <= 0
                    or (m.to_id != -1 and m.to_id not in self.drones)):
                raise EngineError(f"cannot send message {m.msg_id} "
                                  f"from drone {m.from_id} to {m.to_id}", _INVALID_ARG)
        self._queued += messages

    def _resolve_radio(self):
        flying = self._active()
        for m in self._queued:
            sender = self.drones[m.from_id]
            if sender.status != DRONE_ACTIVE:
                continue
            for d in flying:
                if (d.id != m.from_id and m.to_id in (-1, d.id)
                        and _distance(sender, d) <= sender.radio_range):
                    self._in_flight.append(Envelope(m.msg_id, m.from_id, d.id))
        self._queued = []

    def _deliver(self):
        self._received += [m for m in self._in_flight
                           if self.drones[m.to_id].status == DRONE_ACTIVE]
        self._in_flight = []

    def received(self):
        self._open()
        found, self._received = self._received, []
        return found

    # ---- reading --------------------------------------------------------

    def observations(self):
        self._open()
        flying = self._active()
        result = []
        for d in self.drones.values():
            if d.status != DRONE_ACTIVE:
                result.append(Obs(d.id, 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0))
                continue
            near = ()
            if d.neighbour_range > 0:
                near = tuple(
                    Neighbour(o.id, o.x - d.x, o.y - d.y, o.vx - d.vx, o.vy - d.vy,
                              o.heading)
                    for o in flying
                    if o is not d and _distance(d, o) <= d.neighbour_range)
            result.append(Obs(d.id, _ALL_FLAGS, d.x, d.y, d.vx, d.vy, d.heading, 1.0,
                              near))
        return result

    def truth(self):
        self._open()
        return [State(d.id, d.status, d.x, d.y, d.vx, d.vy, d.heading, d.radius, 1.0)
                for d in self.drones.values()]

    def events(self):
        self._open()
        found, self._events = self._events, []
        return found

    def time(self):
        self._open()
        return self.tick * self.dt

    def done(self):
        self._open()
        return self.ended

    def close(self):
        self.closed = True
