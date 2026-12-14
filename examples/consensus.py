"""Heading consensus over radio (P24: Jadbabaie, Lin, Morse 2003; P23).

Turn drones fly at a constant speed and start off in different directions. Every
step each one broadcasts its heading. Each takes the average direction of its own
heading and the ones it heard lately, and turns towards it:

    turn rate = GAIN * angle from own heading to that average

An experiment hook measures how long it takes until all true headings are within
TOLERANCE of each other. Radio range, loss and delay decide how fast that is.

    python examples/consensus.py [--seed N] [--cheat] [--loss 0.1] [--range 30]

(Needs turn drones, so it only runs on the C engine.)
"""

import math
import sys

import common  # also puts python/ on the import path

from aeroweave import DRONE_ACTIVE, Command, DroneController, run

SPEED = 3.0          # m/s
GAIN = 1.0           # 1/s
MEMORY = 0.5         # s a heard heading stays in use
TOLERANCE = 0.1      # rad, all headings within this = agreed

CENTRE = 200.0       # m, the middle of the world
# (x, y) from the centre, and start heading (rad).
_STARTS = ((-18, -8, 1.4), (-6, -10, -0.9), (6, -9, 0.3), (18, -7, -1.5),
           (-17, 8, -0.4), (-5, 9, 1.1), (7, 10, -1.2), (19, 8, 0.8))


def consensus_scenario(radio_range=30.0, loss=0.1, delay=0.05):
    return {
        "format": 1,
        "name": "heading-consensus-8",
        "world": {"width": 2 * CENTRE, "height": 2 * CENTRE},
        "control_hz": 50,
        "time_limit": 30,
        "drone_types": {"wing": {
            "commands": "turn", "radius": 0.5, "min_speed": 2, "max_speed": 5,
            "max_accel": 4, "max_turn_rate": 1.0,
            "sensors": {"heading_noise": 0.02},
            "radio": {"range": radio_range, "loss": loss, "delay": delay}}},
        "drones": [{"id": i, "type": "wing", "x": CENTRE + x, "y": CENTRE + y,
                    "heading": heading}
                   for i, (x, y, heading) in enumerate(_STARTS)],
        # The question here is agreement, not avoidance.
        "collisions": "ignore",
    }


def wrap(angle):
    """The same angle in (-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def spread(headings):
    """The smallest arc (rad) that holds all these directions."""
    if len(headings) < 2:
        return 0.0
    turned = sorted(h % math.tau for h in headings)
    gaps = [b - a for a, b in zip(turned, turned[1:])]
    gaps.append(turned[0] + math.tau - turned[-1])
    return math.tau - max(gaps)


class HeadingConsensus(DroneController):
    def reset(self, drone_id, info):
        kind = info["drone_type"]
        self.speed = min(max(SPEED, kind.get("min_speed", 0.0)),
                         kind.get("max_speed", 10.0))
        self.max_turn_rate = kind.get("max_turn_rate", 1.0)
        self.dt = info["control_dt"]
        self.heard = {}          # drone id -> (heading, age in s)

    def step(self, obs):
        self.heard = {i: (h, age + self.dt) for i, (h, age) in self.heard.items()
                      if age + self.dt <= MEMORY}
        for message in obs.messages:
            self.heard[message.from_id] = (message.data, 0.0)
        headings = [obs.heading] + [h for h, _age in self.heard.values()]
        average = math.atan2(sum(map(math.sin, headings)), sum(map(math.cos, headings)))
        rate = GAIN * wrap(average - obs.heading)
        rate = min(max(rate, -self.max_turn_rate), self.max_turn_rate)
        return Command.turn(self.speed, rate,
                            messages=[(-1, round(wrap(obs.heading), 3))])


class AgreementTime:
    """Experiment hook: when did all true headings first agree?"""

    def __init__(self, tolerance=TOLERANCE):
        self.tolerance = tolerance

    def reset(self, info):
        self.agreed_at = None
        self.final_spread = None

    def after_step(self, t, truth, events):
        self.final_spread = spread([s.heading for s in truth if s.status == DRONE_ACTIVE])
        if self.agreed_at is None and self.final_spread <= self.tolerance:
            self.agreed_at = t

    def metrics(self):
        return {"agreed_at": self.agreed_at, "final_spread": self.final_spread}


def main(argv=None):
    parser = common.parser("Heading consensus over radio.")
    parser.add_argument("--range", type=float, default=30.0, help="radio range (m)")
    parser.add_argument("--loss", type=float, default=0.1, help="chance a message is lost")
    parser.add_argument("--delay", type=float, default=0.05, help="radio delay (s)")
    args = parser.parse_args(argv)

    def work():
        scenario = consensus_scenario(args.range, args.loss, args.delay)
        result = run(scenario, HeadingConsensus, args.seed, cheat=args.cheat,
                     engine=common.make_engine(args.engine), runs_dir=args.runs_dir,
                     hooks=[AgreementTime()])
        common.show(result)
        found = result.metrics["hooks"]["AgreementTime"]
        if found["agreed_at"] is None:
            print(f"headings:   never within {TOLERANCE} rad "
                  f"(spread at the end {found['final_spread']:.2f} rad)")
            return 1
        print(f"headings:   within {TOLERANCE} rad after {found['agreed_at']:.2f} s "
              f"(spread at the end {found['final_spread']:.2f} rad)")
        return 0 if result.verdict == "pass" else 1

    return common.main(work)


if __name__ == "__main__":
    sys.exit(main())
