"""The three brains discovery may use. The exam-only one lives in pusher.py and is
imported only when the exam asks for it.

Every brain flies to its goal at its body's top speed, holds the height it
started at from the barometer, and so comes back by itself after a rule has made
it climb or descend.
"""

import math
import sys
from dataclasses import replace
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
for _folder in (ROOT / "python", ROOT / "examples"):
    if str(_folder) not in sys.path:
        sys.path.append(str(_folder))

from aeroweave import Command, DroneController
from orca import Orca

from world import ExamOnly, EXAM_ONLY_KINDS

HEIGHT_GAIN = 1.5       # m/s of climb per m too low
MAX_HEIGHT_SPEED = 2.0  # m/s
ORCA_LAYER = 2.0        # m, ORCA is flat: it only heeds drones this close in height
STOP_AHEAD = 12.0       # m; its body needs about 9 m to stop from top speed
STOP_WIDTH = 3.0        # m, half width of what counts as ahead
STOP_LAYER = 2.0        # m
PATIENCE = 6.0          # s the stopper waits before it goes round
SIDESTEP = 3.0          # s it then slides to its right
SIDESTEP_SPEED = 2.0    # m/s


def goal_height(drone_id, info):
    """The height a drone started at, which is also the height of its goal."""
    return next(d["z"] for d in info["scenario"]["drones"] if d["id"] == drone_id)


def height_hold(height, obs):
    measured = obs.altitude if obs.has_altitude else obs.z
    return max(-MAX_HEIGHT_SPEED, min(MAX_HEIGHT_SPEED, HEIGHT_GAIN * (height - measured)))


class Straight(DroneController):
    """Flies to its goal and ignores everyone."""

    def reset(self, drone_id, info):
        self.gx, self.gy, _ = info["waypoints"][0]
        self.height = goal_height(drone_id, info)
        self.speed = info["drone_type"]["max_speed"]
        self.dt = info["control_dt"]

    def to_goal(self, obs):
        """Level velocity towards the goal, slower over the last metres."""
        vx, vy = self.gx - obs.x, self.gy - obs.y
        speed = math.hypot(vx, vy)
        if speed > self.speed:
            vx, vy = vx * self.speed / speed, vy * self.speed / speed
        return vx, vy

    def step(self, obs):
        vx, vy = self.to_goal(obs)
        return Command.velocity(vx, vy, height_hold(self.height, obs))


class Stopper(Straight):
    """Brakes for anything close ahead. Two of them nose to nose would wait for
    ever, so after PATIENCE it slides to its right for a moment."""

    def reset(self, drone_id, info):
        super().reset(drone_id, info)
        self.waited = 0.0
        self.sliding = 0.0

    def blocked(self, obs, ux, uy):
        for n in obs.neighbours:
            along = n.dx * ux + n.dy * uy
            if (0.0 < along < STOP_AHEAD and abs(n.dx * uy - n.dy * ux) < STOP_WIDTH
                    and abs(n.dz) < STOP_LAYER):
                return True
        return False

    def step(self, obs):
        vx, vy = self.to_goal(obs)
        vz = height_hold(self.height, obs)
        dx, dy = self.gx - obs.x, self.gy - obs.y
        far = math.hypot(dx, dy) or 1.0
        ux, uy = dx / far, dy / far
        if self.sliding > 0.0:
            self.sliding -= self.dt
            return Command.velocity(SIDESTEP_SPEED * uy, -SIDESTEP_SPEED * ux, vz)
        if not self.blocked(obs, ux, uy):
            self.waited = 0.0
            return Command.velocity(vx, vy, vz)
        self.waited += self.dt
        if self.waited >= PATIENCE:
            self.waited, self.sliding = 0.0, SIDESTEP
        return Command.velocity(0.0, 0.0, vz)


class OrcaBrain(Orca):
    """examples/orca.py with height hold, heeding only its own layer."""

    def reset(self, drone_id, info):
        super().reset(drone_id, info)
        self.height = goal_height(drone_id, info)

    def note(self, key, value):
        pass            # nobody reads them here and they cost time

    def step(self, obs):
        layer = tuple(n for n in obs.neighbours if abs(n.dz) < ORCA_LAYER)
        flat = super().step(replace(obs, neighbours=layer))
        return Command.velocity(flat.a, flat.b, height_hold(self.height, obs))


BRAINS = {"straight": Straight, "orca": OrcaBrain, "stopper": Stopper}


def make_brain(kind, stage):
    if kind in EXAM_ONLY_KINDS:
        if stage != "exam":
            raise ExamOnly(f"{kind} is for the exam only, not {stage}")
        from pusher import Pusher          # not loaded at any other stage
        return Pusher()
    return BRAINS[kind]()
