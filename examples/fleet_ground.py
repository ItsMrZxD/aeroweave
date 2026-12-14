"""One controller on the ground flies the whole fleet over a radio link.

The station sends each drone towards its next waypoint. It only knows what comes
down the link (late, sometimes lost) and its commands go up the same way. A drone
out of range hears nothing and keeps doing the last thing it was told.

Two ways to fly are compared:

    naive    send every drone straight to its waypoints
    careful  never send a drone closer than EDGE to the end of the link's range

    python examples/fleet_ground.py [scenario] [--seed N] [--cheat] [--engine toy]

(The toy engine has no ground link: everything is heard at once.)
"""

import math
import sys

import common  # also puts python/ on the import path

from aeroweave import DRONE_ACTIVE, OBS_POSITION, Command, FleetController, run

GAIN = 1.0           # 1/s: speed per metre to the target
STALE = 1.0          # s: say nothing to a drone not heard from for this long
EDGE = 8.0           # m kept between a careful drone's targets and the range limit


class GroundAssigner(FleetController):
    def __init__(self, careful=False):
        self.careful = careful

    def reset(self, info):
        self.drones = info["drones"]
        self.station = info["scenario"].get("ground")
        self.next = dict.fromkeys(self.drones, 0)
        self.silence = dict.fromkeys(self.drones, 0.0)   # longest gap seen, s
        self.heard = {}          # drone id -> time of its newest observation
        self.time = 0.0
        self.dt = info["control_dt"]

    def _reachable(self, x, y):
        """The target, pulled inside the link's range if careful."""
        if not self.careful or not self.station:
            return x, y
        sx, sy = self.station.get("x", 0.0), self.station.get("y", 0.0)
        limit = self.station.get("range", 150.0) - EDGE
        distance = math.hypot(x - sx, y - sy)
        if distance <= limit:
            return x, y
        return sx + (x - sx) * limit / distance, sy + (y - sy) * limit / distance

    def step(self, fleet_obs):
        commands = {}
        for i, obs in fleet_obs.items():
            self.heard[i] = self.time - obs.age
            if obs.age > STALE or not obs.flags & OBS_POSITION:
                continue
            waypoints = self.drones[i]["waypoints"]
            while self.next[i] < len(waypoints):
                x, y, radius = waypoints[self.next[i]]
                if math.hypot(x - obs.x, y - obs.y) > radius:
                    break
                self.next[i] += 1
            else:
                commands[i] = Command.hold()
                continue
            x, y = self._reachable(x, y)
            vx, vy = GAIN * (x - obs.x), GAIN * (y - obs.y)
            speed = math.hypot(vx, vy)
            limit = self.drones[i]["drone_type"].get("max_speed", 10.0)
            if speed > limit:
                vx, vy = vx * limit / speed, vy * limit / speed
            commands[i] = Command.velocity(vx, vy)
        for i, when in self.heard.items():
            self.silence[i] = max(self.silence[i], self.time - when)
        self.time += self.dt
        return commands


class Flights:
    """Experiment hook: how far from the station each drone got, and its goals."""

    def reset(self, info):
        ground = info["scenario"].get("ground") or {}
        self.station = (ground.get("x", 0.0), ground.get("y", 0.0))
        ids = sorted(info["drones"])
        self.furthest = dict.fromkeys(ids, 0.0)
        self.reached = dict.fromkeys(ids, 0)
        self.flying = dict.fromkeys(ids, True)

    def after_step(self, t, truth, events):
        for s in truth:
            away = math.hypot(s.x - self.station[0], s.y - self.station[1])
            self.furthest[s.drone_id] = max(self.furthest[s.drone_id], away)
            self.flying[s.drone_id] = s.status == DRONE_ACTIVE
        for event in events:
            if event.name == "goal_reached":
                self.reached[event.drone_id] += 1

    def metrics(self):
        return {"drones": {str(i): {"furthest": self.furthest[i],
                                    "reached": self.reached[i],
                                    "flying": self.flying[i]}
                           for i in self.furthest}}


def report(controller, result):
    m = result.metrics
    lines = [f"{'drone':>5}{'goals':>8}{'furthest (m)':>14}"
             f"{'longest silence (s)':>21}  at the end"]
    for key, drone in m["hooks"]["Flights"]["drones"].items():
        i = int(key)
        total = len(controller.drones[i]["waypoints"])
        goals = f"{drone['reached']}/{total}"
        lines.append(f"{i:>5}{goals:>8}"
                     f"{drone['furthest']:>14.1f}{controller.silence[i]:>21.1f}  "
                     + ("flying" if drone["flying"] else "lost"))
    link = m.get("ground_link")
    if link and link["downlink_delivery_rate"] is not None:
        lines.append(f"link: uplink {100 * link['uplink_delivery_rate']:.0f}%, "
                     f"downlink {100 * link['downlink_delivery_rate']:.0f}%, "
                     f"mean age {link['mean_obs_age']:.2f} s")
    return "\n".join(lines)


def main(argv=None):
    args = common.parser("Fly a fleet from the ground.",
                         "ground-fleet.json").parse_args(argv)

    def work():
        engine = common.make_engine(args.engine)
        for careful in (False, True):
            controller = GroundAssigner(careful)
            result = run(args.scenario, controller, args.seed, cheat=args.cheat,
                         engine=engine, runs_dir=args.runs_dir, hooks=[Flights()])
            print(f"== {'careful' if careful else 'naive'} ==")
            common.show(result)
            print(report(controller, result))
            print()
        # Out of reach goals are the point, so a "fail" verdict is no error here.
        return 0

    return common.main(work)


if __name__ == "__main__":
    sys.exit(main())
