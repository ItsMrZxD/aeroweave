"""Area coverage with limited-range Voronoi cells (P20, P21: Cortes et al.).

Lloyd's method: every drone takes the part of the area that is closer to it than
to any neighbour it sees, but no further than CELL_RADIUS away (limited range),
and flies to the centre of that part. Neighbours push the cells away from each
other, so the fleet spreads out over the area. Only the drone's own sensors are
used. The centre is found by sampling points STEP apart.

    python examples/area_coverage.py [scenario] [--seed N] [--cheat] [--engine toy]
"""

import math
import sys

import common  # also puts python/ on the import path

from aeroweave import Command, DroneController, run

CELL_RADIUS = 7.5    # m, how far a drone's cell reaches
STEP = 0.75          # m between sample points
GAIN = 1.0           # 1/s towards the cell's centre
EVERY = 5            # control steps between new centres


def disk(radius, step):
    """Offsets of the sample points within radius."""
    n = int(radius / step)
    return [(i * step, j * step)
            for i in range(-n, n + 1) for j in range(-n, n + 1)
            if math.hypot(i * step, j * step) <= radius]


def cell_centre(x, y, neighbours, area, offsets):
    """Centre of the drone's limited Voronoi cell inside the area, or None if empty.

    neighbours: (dx, dy) of the drones seen. area: (x, y, w, h).
    """
    left, bottom, width, height = area
    # A point p (from the drone) is closer to a neighbour at n if 2 p.n > |n|^2.
    lines = [(2 * dx, 2 * dy, dx * dx + dy * dy) for dx, dy in neighbours]
    total_x = total_y = count = 0
    for px, py in offsets:
        if not (left <= x + px <= left + width and bottom <= y + py <= bottom + height):
            continue
        for a, b, c in lines:
            if a * px + b * py > c:
                break
        else:
            total_x += px
            total_y += py
            count += 1
    if not count:
        return None
    return x + total_x / count, y + total_y / count


class LloydCoverage(DroneController):
    def reset(self, drone_id, info):
        area = info["scenario"]["mission"]["coverage"]["area"]
        self.area = (area["x"], area["y"], area["w"], area["h"])
        self.max_speed = info["drone_type"].get("max_speed", 10.0)
        self.offsets = disk(CELL_RADIUS, STEP)
        self.count = 0
        self.target = None

    def step(self, obs):
        if self.count % EVERY == 0:
            self.target = cell_centre(obs.x, obs.y,
                                      [(n.dx, n.dy) for n in obs.neighbours],
                                      self.area, self.offsets)
            if self.target is None:      # outside the area: head for its nearest point
                left, bottom, width, height = self.area
                self.target = (min(max(obs.x, left), left + width),
                               min(max(obs.y, bottom), bottom + height))
        self.count += 1
        vx, vy = GAIN * (self.target[0] - obs.x), GAIN * (self.target[1] - obs.y)
        speed = math.hypot(vx, vy)
        if speed > self.max_speed:
            vx, vy = vx * self.max_speed / speed, vy * self.max_speed / speed
        return Command.velocity(vx, vy)


def main(argv=None):
    args = common.parser("Voronoi coverage.", "coverage-8.json").parse_args(argv)

    def work():
        result = run(args.scenario, LloydCoverage, args.seed, cheat=args.cheat,
                     engine=common.make_engine(args.engine), runs_dir=args.runs_dir)
        common.show(result)
        m = result.metrics
        if "coverage" not in m:
            print("error: the scenario has no mission.coverage", file=sys.stderr)
            return 2
        reached = m["coverage_time_90"]
        print(f"coverage:   {100 * m['coverage']:.1f}% of the area, 90% "
              + ("never reached" if reached is None else f"after {reached:.1f} s"))
        return 0 if result.verdict == "pass" else 1

    return common.main(work)


if __name__ == "__main__":
    sys.exit(main())
