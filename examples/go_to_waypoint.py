"""Simplest useful controller: fly straight at the next waypoint.

    python examples/go_to_waypoint.py [scenario] [--seed N] [--cheat] [--engine toy]
"""

import math
import sys

import common  # also puts python/ on the import path

from aeroweave import OBS_POSITION, Command, DroneController, run

GAIN = 1.0  # 1/s: target speed per metre of distance


class GoToWaypoint(DroneController):
    def reset(self, drone_id, info):
        self.waypoints = list(info["waypoints"])
        self.max_speed = info["drone_type"].get("max_speed", 10.0)
        self.next = 0

    def step(self, obs):
        if not obs.flags & OBS_POSITION:
            return Command.hold()
        while self.next < len(self.waypoints):
            x, y, radius = self.waypoints[self.next]
            if math.hypot(x - obs.x, y - obs.y) > radius:
                break
            self.next += 1
        else:
            return Command.hold()
        vx, vy = GAIN * (x - obs.x), GAIN * (y - obs.y)
        speed = math.hypot(vx, vy)
        if speed > self.max_speed:
            vx, vy = vx * self.max_speed / speed, vy * self.max_speed / speed
        return Command.velocity(vx, vy)


def main(argv=None):
    args = common.parser("Fly drones to their waypoints.",
                         "one-drone-waypoint.json").parse_args(argv)

    def work():
        result = run(args.scenario, GoToWaypoint, args.seed, cheat=args.cheat,
                     engine=common.make_engine(args.engine), runs_dir=args.runs_dir)
        common.show(result)
        return 0 if result.verdict == "pass" else 1

    return common.main(work)


if __name__ == "__main__":
    sys.exit(main())
