"""ORCA made sturdier against sensor trouble (follow-up to the M6 findings).

Plain ORCA (orca.py) stops avoiding during a GPS dropout: it returns "hold"
(velocity 0, 0), so the drone stops dead and others can fly into it. Its
neighbour sensor still works then, and avoidance only needs relative positions. This version:

  1. Keeps avoiding during a dropout. Own position for the waypoint direction is
     dead-reckoned from the last fix with the observed velocity.
  2. Smooths own position (exponential filter, ALPHA) so GPS noise moves the
     preferred velocity less.
  3. Remembers a neighbour that drops out of the readings for up to MEMORY s,
     moving it on with its last relative velocity (neighbour sensor misses).

Each fix can be switched off with an argument, to measure what each one is worth:
    OrcaRobust(dead_reckoning=True, smoothing=True, memory=True)

Obstacles (obstacles=True) are avoided as in orca.py, from the same estimate of
its own position, so they are still avoided during a dropout.

    python examples/orca_robust.py [scenario] [--seed N] [--cheat]
"""

import math
import sys

import common  # also puts python/ on the import path

from aeroweave import OBS_POSITION, Command, run
from aeroweave.types import Neighbour
from orca import TIME_HORIZON, Orca, orca_line

ALPHA = 0.3     # weight of a new GPS fix in the smoothed position
MEMORY = 0.5    # s a missed neighbour is remembered


class OrcaRobust(Orca):
    def __init__(self, dead_reckoning=True, smoothing=True, memory=True,
                 obstacles=True):
        super().__init__(obstacles)
        self.use_dead_reckoning = dead_reckoning
        self.use_smoothing = smoothing
        self.use_memory = memory

    def reset(self, drone_id, info):
        super().reset(drone_id, info)
        self.pos = None          # own position estimate (x, y)
        self.remembered = {}     # other_id -> (Neighbour, age in s)

    def _update_position(self, obs):
        fresh = bool(obs.flags & OBS_POSITION)
        if self.pos is None:
            if fresh:
                self.pos = (obs.x, obs.y)
            return
        # Predict with the observed velocity, then blend in a new fix.
        px = self.pos[0] + obs.vx * self.dt
        py = self.pos[1] + obs.vy * self.dt
        if fresh:
            a = ALPHA if self.use_smoothing else 1.0
            px += a * (obs.x - px)
            py += a * (obs.y - py)
        self.pos = (px, py)

    def _neighbours(self, obs):
        seen = {n.other_id: n for n in obs.neighbours}
        if not self.use_memory:
            return list(seen.values())
        kept = {}
        for oid, (n, age) in self.remembered.items():
            if oid in seen:
                continue
            age += self.dt
            if age <= MEMORY:
                moved = Neighbour(n.other_id, n.dx + n.dvx * self.dt, n.dy + n.dvy * self.dt,
                                  n.dvx, n.dvy, n.heading)
                kept[oid] = (moved, age)
        for oid, n in seen.items():
            kept[oid] = (n, 0.0)
        self.remembered = kept
        return [n for n, _ in kept.values()]

    def step(self, obs):
        self._update_position(obs)
        if self.pos is None or (not self.use_dead_reckoning and not obs.flags & OBS_POSITION):
            return Command.hold()
        own = (obs.vx, obs.vy)
        near = sorted(self._neighbours(obs),
                      key=lambda n: (n.dx * n.dx + n.dy * n.dy, n.other_id))
        lines = [orca_line(own, (n.dx, n.dy), (-n.dvx, -n.dvy), self.combined_radius,
                           TIME_HORIZON, self.dt) for n in near]
        wanted = self.preferred(_At(self.pos))
        chosen, infeasible = self.choose(self.pos, own, lines, wanted)
        self.note("preferred", wanted)
        self.note("chosen", chosen)
        self.note("remembered", len(near) - len(obs.neighbours))
        self.note("infeasible", infeasible)
        self.note("nearest", math.hypot(near[0].dx, near[0].dy) if near else None)
        return Command.velocity(*chosen)


class _At:
    """Just enough of an Obs for Orca.preferred(): a position."""

    def __init__(self, pos):
        self.x, self.y = pos


def main(argv=None):
    args = common.parser("ORCA with dead reckoning, smoothing and neighbour memory.",
                         "swarm-crossing.json").parse_args(argv)

    def work():
        result = run(args.scenario, OrcaRobust, args.seed, cheat=args.cheat,
                     engine=common.make_engine(args.engine), runs_dir=args.runs_dir)
        common.show(result)
        return 0 if result.verdict == "pass" else 1

    return common.main(work)


if __name__ == "__main__":
    sys.exit(main())
