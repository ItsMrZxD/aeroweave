"""Bring your own attacker (docs/byo-attacker-spec.md).

    python examples/byo_attacker.py [--seed N]

The defense lab supplies the harness -- physics, sensors, tracker, the built-in
defender and the scoring -- and you supply what flies the intruder. An intruder
controller is just an ordinary DroneController: reset(drone_id, info) once, then
step(obs) -> Command every control step, seeing only its own drone's state and
noisy observations (never the defenders'). The lab runs it and scores it exactly
as it scores the built-in scripted intruders.

This shows the two ways to plug one in, on the defense-single scenario:
  A. Python API   -- pass your controller class to TeamRunner directly.
  B. scenario JSON -- a scenario's "attackers" block names it; the lab wires it up.
Both fly the SAME attacker and should give the same result. The sample attacker
below is deliberately trivial (a straight run with a fixed sideways nudge); it is a
template for your own code, not a capable attack. The defender tags it either way.
"""

import argparse
import sys

import common  # also puts python/ on the import path

from aeroweave import StraightApproach, TeamDefender, TeamRunner
from aeroweave.command import Command
from aeroweave.defense_metrics import defense_metrics


class Swerver(StraightApproach):
    """Sample attacker: fly straight at the zone but hold a constant sideways
    velocity, so the path leans off the direct line. Your own attacker goes here;
    it only has to be a DroneController (reset / step)."""

    def __init__(self, drift=1.0, speed=6.0):
        super().__init__(speed=speed)
        self.drift = drift

    def step(self, obs):
        command = super().step(obs)        # the straight-in velocity (a=vx, b=vy, c=vz)
        return Command.velocity(command.a, command.b - self.drift, command.c)  # sideways push


def run_one(scenario, controllers, attackers, seed, runs_dir=common.ROOT / "runs"):
    defender = TeamDefender()
    result = TeamRunner({"defender": defender.factory, **controllers}).run(
        scenario, seed=seed, hooks=[defender], attackers=attackers, runs_dir=runs_dir)
    return result


def show(label, result):
    metrics = defense_metrics(result.run.path)
    print(f"{label:28s} got_through={list(result.got_through)} "
          f"tagged={result.tagged} leak_rate={metrics['leak_rate']:.2f} "
          f"time_to_tag={metrics['time_to_tag']}")


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--seed", type=int, default=0)
    seed = p.parse_args(argv).seed
    scenes = common.ROOT / "scenarios" / "defense"

    # A. Python API: hand the attacker class straight to TeamRunner.
    a = run_one(scenes / "single.json", {"intruder": Swerver}, attackers=False, seed=seed)
    show("A  python-api Swerver", a)

    # B. Scenario JSON: the "attackers" block in defense-byo-attacker.json names a
    #    built-in CurvedApproach. It is a "code" entry, so the lab imports Python to
    #    build it -- allowed only because we pass attackers="allow".
    b = run_one(scenes / "byo-attacker.json", {}, attackers="allow", seed=seed)
    show("B  json-block CurvedApproach", b)

    print("\nBoth intruders were supplied by us, not by the built-in runner, and the "
          "defender tagged each one. Swap in your own 'code' class or a 'policy' file.")
    return 0


if __name__ == "__main__":
    sys.exit(common.main(main))
