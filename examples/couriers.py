"""Two waypoint followers for the falsification proof (docs/p5-spec.md, P5c).

Courier stops while it has no position. BlindCourier is Courier with a bug put in
on purpose: with no position it repeats its last command and flies on blind. Both
pass every mission with working GPS, so only a fault at the right moment tells
them apart.

    python examples/couriers.py [scenario] [--seed N] [--cheat] [--engine toy]
"""

import math
import sys

import common  # also puts python/ on the import path

from aeroweave import Command, DroneController, run


class Courier(DroneController):
    def reset(self, drone_id, info):
        self.waypoints = list(info["waypoints"])
        self.max_speed = info["drone_type"].get("max_speed", 10.0)
        self.next = 0
        self.last = Command.hold()

    def blind(self):
        return Command.hold()

    def step(self, obs):
        if "position" not in obs.fresh:
            return self.blind()
        while self.next < len(self.waypoints):
            x, y, radius = self.waypoints[self.next]
            if math.hypot(x - obs.x, y - obs.y) > radius:
                break
            self.next += 1
        else:
            self.last = Command.hold()
            return self.last
        vx, vy = 2.0 * (x - obs.x), 2.0 * (y - obs.y)
        speed = math.hypot(vx, vy)
        if speed > self.max_speed:
            vx, vy = vx * self.max_speed / speed, vy * self.max_speed / speed
        self.last = Command.velocity(vx, vy)
        return self.last


class BlindCourier(Courier):
    def blind(self):
        return self.last            # the bug: nothing says this is still right


def main(argv=None):
    args = common.parser("Couriers on their rounds.", "assurance/no-fly-round.json").parse_args(argv)

    def work():
        result = run(args.scenario, BlindCourier, args.seed, cheat=args.cheat,
                     engine=common.make_engine(args.engine), runs_dir=args.runs_dir)
        common.show(result)
        return 0 if result.verdict == "pass" else 1

    return common.main(work)


if __name__ == "__main__":
    sys.exit(main())
