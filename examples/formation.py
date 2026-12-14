"""Two ways to fly in formation.

JustHKrishnaprasad (P27: Justh & Krishnaprasad 2002) is for drones that fly at
constant speed and only steer. Each drone averages, over the neighbours it sees:

    turn rate =  MU    * (neighbour's heading, seen to my left or right)   align
               + ALPHA * (1 - (DISTANCE / r)^2) * (bearing to the left)    spacing
               - ETA   * (bearing ahead) * (bearing to the left)           side by side

The spacing term is zero at the desired distance, pulls in when further and
pushes out when closer. Gains: MU = 1.0, ALPHA = 0.6, ETA = 0.4, DISTANCE = 8 m,
speed 5 m/s, turn rate in rad/s (the engine applies the drone's limit).

LeaderFollower is for velocity drones with radio. The lowest drone id leads: it
flies its waypoints at up to LEADER_SPEED and broadcasts position and velocity
every step. Each follower keeps the offset it had from the leader at the start:
velocity = leader velocity + FOLLOW * (place - own position), FOLLOW = 1.2 1/s.

    python examples/formation.py [both|jk|leader] [--seed N] [--cheat] [--engine toy]

(The toy engine has no turn drones, so it only runs "leader".)
"""

import math
import sys

import common  # also puts python/ on the import path

from aeroweave import OBS_POSITION, Command, DroneController, run

MU = 1.0
ALPHA = 0.6
ETA = 0.4
DISTANCE = 8.0       # m
SPEED = 5.0          # m/s

LEADER_SPEED = 3.0   # m/s
LEADER_GAIN = 0.8    # 1/s
FOLLOW = 1.2         # 1/s

# A V of five: the leader in front, two on each side behind.
LEADER_SCENARIO = {
    "format": 1,
    "name": "leader-follower-5",
    "world": {"width": 100, "height": 80},
    "control_hz": 50,
    "time_limit": 60,
    "drone_types": {"quad": {
        "radius": 0.3, "max_speed": 6, "max_accel": 5,
        "sensors": {"position_noise": 0.3, "velocity_noise": 0.1},
        "radio": {"range": 40},
    }},
    "drones": [{"id": 0, "type": "quad", "x": 16, "y": 20},
               {"id": 1, "type": "quad", "x": 12, "y": 23},
               {"id": 2, "type": "quad", "x": 12, "y": 17},
               {"id": 3, "type": "quad", "x": 8, "y": 26},
               {"id": 4, "type": "quad", "x": 8, "y": 14}],
    "mission": {"waypoints": [{"drone": 0, "x": 55, "y": 20, "radius": 2},
                              {"drone": 0, "x": 85, "y": 60, "radius": 2}]},
}


def _capped(x, y, limit):
    length = math.hypot(x, y)
    if length <= limit:
        return x, y
    return x * limit / length, y * limit / length


class JustHKrishnaprasad(DroneController):
    def reset(self, drone_id, info):
        kind = info["drone_type"]
        self.speed = min(max(SPEED, kind.get("min_speed", 0.0)),
                         kind.get("max_speed", 10.0))
        self.max_turn_rate = kind.get("max_turn_rate", 1.0)

    def step(self, obs):
        if not obs.flags & OBS_POSITION or not obs.neighbours:
            return Command.turn(self.speed, 0.0)
        ahead_x, ahead_y = math.cos(obs.heading), math.sin(obs.heading)
        total = 0.0
        for n in obs.neighbours:
            distance = max(math.hypot(n.dx, n.dy), 0.5)
            bx, by = n.dx / distance, n.dy / distance      # direction to neighbour
            ahead = bx * ahead_x + by * ahead_y
            left = by * ahead_x - bx * ahead_y
            spacing = ALPHA * (1.0 - (DISTANCE / distance) ** 2)
            total += (MU * math.sin(n.heading - obs.heading)
                      + spacing * left
                      - ETA * ahead * left)
        rate = total / len(obs.neighbours)
        rate = min(max(rate, -self.max_turn_rate), self.max_turn_rate)
        return Command.turn(self.speed, rate)


class LeaderFollower(DroneController):
    def reset(self, drone_id, info):
        starts = {d["id"]: (d["x"], d["y"]) for d in info["scenario"]["drones"]}
        self.leader = min(starts)
        self.leading = drone_id == self.leader
        self.waypoints = list(info["waypoints"])
        self.max_speed = info["drone_type"].get("max_speed", 10.0)
        self.offset = (starts[drone_id][0] - starts[self.leader][0],
                       starts[drone_id][1] - starts[self.leader][1])
        self.dt = info["control_dt"]
        self.heard = None        # (x, y, vx, vy) of the leader
        self.age = 0.0           # s since it was heard
        self.next = 0

    def step(self, obs):
        if not obs.flags & OBS_POSITION:
            return Command.hold()
        return self._lead(obs) if self.leading else self._follow(obs)

    def _lead(self, obs):
        vx = vy = 0.0
        if self.waypoints:
            while True:
                x, y, radius = self.waypoints[self.next]
                if (self.next + 1 >= len(self.waypoints)
                        or math.hypot(x - obs.x, y - obs.y) > radius):
                    break
                self.next += 1
            vx, vy = _capped(LEADER_GAIN * (x - obs.x), LEADER_GAIN * (y - obs.y),
                             LEADER_SPEED)
        news = [round(v, 2) for v in (obs.x, obs.y, obs.vx, obs.vy)]
        return Command.velocity(vx, vy, messages=[(-1, news)])

    def _follow(self, obs):
        self.age += self.dt
        for message in obs.messages:
            if message.from_id == self.leader:
                self.heard, self.age = message.data, 0.0
        if self.heard is None:
            return Command.hold()
        x, y, vx, vy = self.heard
        # Carry the last report forward, but not for long after the link drops.
        ahead = min(self.age, 1.0)
        place_x = x + vx * ahead + self.offset[0]
        place_y = y + vy * ahead + self.offset[1]
        if self.age > 1.0:
            vx = vy = 0.0
        return Command.velocity(*_capped(vx + FOLLOW * (place_x - obs.x),
                                         vy + FOLLOW * (place_y - obs.y),
                                         self.max_speed))


def main(argv=None):
    parser = common.parser("Formation flying.")
    parser.add_argument("which", nargs="?", choices=("both", "jk", "leader"),
                        default="both")
    args = parser.parse_args(argv)

    def work():
        demos = [("jk", common.ROOT / "scenarios" / "formation-turn-6.json",
                  JustHKrishnaprasad),
                 ("leader", LEADER_SCENARIO, LeaderFollower)]
        wanted = args.which
        if wanted == "both" and args.engine == "toy":
            print("the toy engine has no turn drones: running leader-follower only")
            wanted = "leader"
        code = 0
        for key, scenario, controller in demos:
            if wanted not in ("both", key):
                continue
            result = run(scenario, controller, args.seed, cheat=args.cheat,
                         engine=common.make_engine(args.engine), runs_dir=args.runs_dir)
            common.show(result)
            print()
            code = max(code, 0 if result.verdict == "pass" else 1)
        return code

    return common.main(work)


if __name__ == "__main__":
    sys.exit(main())
