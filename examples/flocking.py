"""Flocking from local rules (P12: Olfati-Saber 2006, after Reynolds).

Every drone sees only its neighbours and its own waypoint, and adds up:

    goal        fly towards the waypoint at up to CRUISE m/s
    separation  push away from neighbours closer than SEPARATION
    alignment   match the neighbours' average velocity
    cohesion    drift towards the neighbours' average position

    python examples/flocking.py [scenario] [--seed N] [--cheat] [--engine toy]

Gains below. Separation grows steeply as two drones close in, so it wins over
the other three before they touch.
"""

import math
import sys

import common  # also puts python/ on the import path

from aeroweave import OBS_POSITION, Command, DroneController, run

CRUISE = 3.0         # m/s towards the goal
GOAL = 0.5           # 1/s, speed per metre when close to the goal
SEPARATION = 3.0     # m, neighbours closer than this push
SEPARATE = 2.0       # m/s of push per unit of (SEPARATION / distance - 1)
ALIGN = 0.6          # share of the neighbours' velocity difference
COHERE = 0.1         # 1/s towards the neighbours' centre


def _capped(x, y, limit):
    length = math.hypot(x, y)
    if length <= limit:
        return x, y
    return x * limit / length, y * limit / length


class Flocking(DroneController):
    def reset(self, drone_id, info):
        self.waypoints = list(info["waypoints"])
        self.max_speed = info["drone_type"].get("max_speed", 10.0)
        self.next = 0

    def _goal(self, obs):
        if not self.waypoints:
            return 0.0, 0.0
        while True:
            x, y, radius = self.waypoints[self.next]
            # The last waypoint stays the goal, so the flock gathers around it.
            if (self.next + 1 >= len(self.waypoints)
                    or math.hypot(x - obs.x, y - obs.y) > radius):
                break
            self.next += 1
        return _capped(GOAL * (x - obs.x), GOAL * (y - obs.y), CRUISE)

    def step(self, obs):
        if not obs.flags & OBS_POSITION:
            return Command.hold()
        vx, vy = goal = self._goal(obs)
        # The parts of the sum, only to be noted.
        separate_x = separate_y = align_x = align_y = cohere_x = cohere_y = 0.0
        near = obs.neighbours
        if near:
            share = 1.0 / len(near)
            for n in near:
                vx += share * (ALIGN * n.dvx + COHERE * n.dx)
                vy += share * (ALIGN * n.dvy + COHERE * n.dy)
                align_x += share * ALIGN * n.dvx
                align_y += share * ALIGN * n.dvy
                cohere_x += share * COHERE * n.dx
                cohere_y += share * COHERE * n.dy
                distance = max(math.hypot(n.dx, n.dy), 0.1)
                if distance < SEPARATION:
                    push = SEPARATE * (SEPARATION / distance - 1.0) / distance
                    vx -= push * n.dx
                    vy -= push * n.dy
                    separate_x -= push * n.dx
                    separate_y -= push * n.dy
        self.note("separation", (separate_x, separate_y))
        self.note("alignment", (align_x, align_y))
        self.note("cohesion", (cohere_x, cohere_y))
        self.note("goal", goal)
        return Command.velocity(*_capped(vx, vy, self.max_speed))


def main(argv=None):
    args = common.parser("Flocking.", "flock-20.json").parse_args(argv)

    def work():
        result = run(args.scenario, Flocking, args.seed, cheat=args.cheat,
                     engine=common.make_engine(args.engine), runs_dir=args.runs_dir)
        common.show(result)
        return 0 if result.verdict == "pass" else 1

    return common.main(work)


if __name__ == "__main__":
    sys.exit(main())
