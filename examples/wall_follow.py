"""Avoiding walls with a range finder (B12 sensor model).

The drone steers straight at its waypoint while that way is open. When it is not,
it follows the wall in the way, turning to whichever side the waypoint is on and
keeping HOLD metres off it, until the way to the waypoint is open again and it is
closer than where it met the wall ("Bug" navigation). While following, it takes
the open direction nearest to "along the wall".

Range readings are noisy and sometimes plain wrong, so the median of the last
few readings in each direction is used. A direction is open if no reading falls
inside a corridor of half width radius + MARGIN for LOOK metres.

    python examples/wall_follow.py [scenario] [--seed N] [--cheat]

(Needs the range finder, so it only runs on the C engine.)
"""

import math
import statistics
import sys
from collections import deque

import common  # also puts python/ on the import path

from aeroweave import OBS_POSITION, Command, DroneController, run

LOOK = 2.5           # m of open corridor needed to fly a direction
MARGIN = 0.6         # m, corridor half width beyond the drone's radius
CLOSE = 0.5          # m beyond the radius: readings this near push the drone away
PUSH = 2.0           # m/s of push per metre inside that
SPEED_GAIN = 0.8     # 1/s: speed per metre of open way ahead
LEAVE = 1.0          # m closer than the hit point before leaving a wall
HOLD = 1.0           # m beyond the radius kept to a wall being followed
TURN_IN = 0.8        # rad of turning towards or away from the wall per metre off HOLD
LOST = 5.0           # m: no reading this close means there is no wall to follow
FAN = math.pi / 24   # rad between the directions tried
WINDOW = 5           # readings per direction in the median


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class WallFollow(DroneController):
    def reset(self, drone_id, info):
        kind = info["drone_type"]
        finder = kind.get("sensors", {}).get("range")
        if not finder:
            raise ValueError("WallFollow needs a drone type with a range finder")
        beams = finder.get("beams", 16)
        fov = finder.get("fov", math.tau)
        self.angles = [-fov / 2 + (i + 0.5) * fov / beams for i in range(beams)]
        self.max_range = finder.get("max_range", 20.0)
        self.radius = kind.get("radius", 0.3)
        self.max_speed = kind.get("max_speed", 10.0)
        self.waypoints = list(info["waypoints"])
        self.next = 0
        # Readings are filed by absolute direction, so turning does not mix them up.
        self.sector = math.tau / beams * (fov / math.tau)
        self.history = {}        # sector number -> (distances, angle, step read)
        self.count = 0
        self.side = 0            # 0 = heading for the goal, +1 / -1 = following a wall
        self.hit = 0.0           # distance to the goal where the wall was met

    def _sense(self, obs):
        """[(absolute angle, filtered distance)] of the directions read lately."""
        self.count += 1
        for angle, distance in zip(self.angles, obs.ranges):
            if distance is None:     # dead beam
                continue
            direction = wrap(obs.heading + angle)
            key = round(direction / self.sector) % round(math.tau / self.sector)
            old = self.history.get(key)
            values = old[0] if old else deque(maxlen=WINDOW)
            values.append(distance)
            self.history[key] = (values, direction, self.count)
        # Forget directions that dropped out of view (or sit on a dead beam).
        self.history = {key: entry for key, entry in self.history.items()
                        if self.count - entry[2] < WINDOW}
        return [(direction, statistics.median(values))
                for values, direction, _read in self.history.values()]

    def clearance(self, direction, points):
        """How far the drone can fly in this direction before a reading gets in the way."""
        half = self.radius + MARGIN
        free = self.max_range
        for angle, distance in points:
            if distance >= self.max_range - 0.3:     # nothing there
                continue
            off = angle - direction
            along = distance * math.cos(off)
            if along > 0.0 and abs(distance * math.sin(off)) < half:
                free = min(free, along - self.radius)
        return max(free, 0.0)

    def _nearest(self, points, goal):
        """(distance, direction) of the closest reading."""
        return min(((d, angle) for angle, d in points), default=(self.max_range, goal))

    def _steer(self, goal, distance, points):
        """(direction to fly, how open it is)."""
        needed = min(LOOK, distance)
        ahead = self.clearance(goal, points)

        if self.side and ahead >= needed and distance < self.hit - LEAVE:
            self.side = 0
        if not self.side:
            if ahead >= needed:
                return goal, ahead
            # Blocked. Slide along the wall towards the side the goal is on: the
            # goal's side of the straight line to the nearest reading.
            _near, towards = self._nearest(points, goal)
            self.side = 1 if wrap(goal - towards) >= 0.0 else -1
            self.hit = distance

        if self.side:
            # Fly along the nearest wall, closer in or further out to keep HOLD.
            near, towards = self._nearest(points, goal)
            first = goal
            if near < LOST:
                error = max(-1.0, min(1.0, TURN_IN * (self.radius + HOLD - near)))
                first = towards + self.side * (math.pi / 2 + error)
            # If that way is shut (an inner corner), turn further from the wall.
            for k in range(int(math.tau / FAN)):
                direction = wrap(first + self.side * k * FAN)
                open_way = self.clearance(direction, points)
                if open_way >= LOOK * 0.5:
                    return direction, open_way
        # Boxed in: creep towards whatever is most open.
        return max(((wrap(goal + k * FAN), self.clearance(wrap(goal + k * FAN), points))
                    for k in range(int(math.tau / FAN))), key=lambda found: found[1])

    def step(self, obs):
        if not obs.flags & OBS_POSITION and (obs.x, obs.y) == (0.0, 0.0):
            return Command.hold()          # never had a position
        while self.next < len(self.waypoints):
            x, y, radius = self.waypoints[self.next]
            if math.hypot(x - obs.x, y - obs.y) > 0.8 * radius:
                break
            self.next += 1
            self.side = 0
        else:
            return Command.hold()
        points = self._sense(obs)
        dx, dy = x - obs.x, y - obs.y
        goal, distance = math.atan2(dy, dx), math.hypot(dx, dy)
        direction, open_way = self._steer(goal, distance, points)
        speed = min(self.max_speed, SPEED_GAIN * open_way, distance + 0.5)
        vx, vy = speed * math.cos(direction), speed * math.sin(direction)
        for angle, reading in points:
            inside = self.radius + CLOSE - reading
            if inside > 0.0:
                vx -= PUSH * inside * math.cos(angle)
                vy -= PUSH * inside * math.sin(angle)
        return Command.velocity(vx, vy)


def main(argv=None):
    args = common.parser("Range-finder wall following.",
                         "range-maze.json").parse_args(argv)

    def work():
        if args.engine == "toy":
            print("error: the toy engine has no range finder, use --engine c",
                  file=sys.stderr)
            return 2
        result = run(args.scenario, WallFollow, args.seed, cheat=args.cheat,
                     engine=common.make_engine(args.engine), runs_dir=args.runs_dir,
                     record_ranges=True)
        common.show(result)
        return 0 if result.verdict == "pass" else 1

    return common.main(work)


if __name__ == "__main__":
    sys.exit(main())
