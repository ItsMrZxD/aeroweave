"""Proof of fault schedules and determinism qualification (docs/p5-spec.md, P5b).

    python examples/determinism_proof.py [--seed N] [--repeats K]

  1 replay    a fault schedule, saved and loaded, has the same hash and writes the
              same frames again; another run seed draws other fault times
  2 native    AEROWEAVE's own controller classifies D0
  3 clock     a controller that reads the PC's clock classifies D2
  4 random    one that uses Python's global random classifies D2
  5 in-trace  one whose notes hold the clock classifies D1: same result, other bytes
"""

import argparse
import random
import sys
import tempfile
import time
from pathlib import Path

import common  # also puts python/ on the import path

from aeroweave import Command, FaultSchedule, fault, jam_window, qualify, run
from go_to_waypoint import GoToWaypoint

SCENARIO = common.ROOT / "scenarios" / "one-drone-waypoint.json"

SCHEDULE = FaultSchedule(
    faults=[fault("gps_dropout", 0, at=[2.0, 5.0], duration=1.5),
            fault("motor_weak", 0, at=[6.0, 8.0], duration=3.0, strength=0.5),
            fault("gps_noise", 0, chance_per_s=0.1, duration=1.0, strength=2.0),
            jam_window(at=4.0, duration=2.0, loss=0.8)],
    wind={"steady": [1.5, -1.0], "gust_strength": 1.0, "gust_time": 3.0},
    seed=11, name="rough-day")


class _Unsteady(GoToWaypoint):
    """GoToWaypoint with its speed scaled by a number from outside the simulation."""

    def outside(self):
        raise NotImplementedError

    def step(self, obs):
        command = super().step(obs)
        scale = 1.0 - 0.3 * self.outside()
        return Command.velocity(command.a * scale, command.b * scale)


class ClockController(_Unsteady):
    def outside(self):
        return (time.perf_counter_ns() % 1000) / 1000.0


class GlobalRandomController(_Unsteady):
    def outside(self):
        return random.random()


class ClockNoteController(GoToWaypoint):
    def step(self, obs):
        self.note("clock", time.perf_counter_ns())
        return super().step(obs)


def replay(seed, folder):
    path = Path(folder) / "schedule.json"
    SCHEDULE.save(path)
    loaded = FaultSchedule.load(path)

    def frames(schedule, run_seed, name):
        result = run(schedule.apply(SCENARIO, run_seed), GoToWaypoint, run_seed,
                     runs_dir=folder, name=name)
        return (result.path / "frames.jsonl").read_bytes(), result.metrics

    first, metrics = frames(SCHEDULE, seed, "first")
    again, _ = frames(loaded, seed, "again")
    other, _ = frames(SCHEDULE, seed + 1, "other")
    times = [round(f["at"], 2) for f in SCHEDULE.resolve(seed) if "at" in f]
    print(f"schedule    {SCHEDULE.name}  sha256 {SCHEDULE.hash[:16]}")
    print(f"  loaded    sha256 {loaded.hash[:16]}")
    print(f"  seed {seed}: fault times {times}, faults seen {metrics['faults']}")
    print(f"  seed {seed + 1}: fault times "
          f"{[round(f['at'], 2) for f in SCHEDULE.resolve(seed + 1) if 'at' in f]}")
    print(f"  same seed, same frames: {first == again} ({len(first)} bytes); "
          f"other seed differs: {first != other}")
    return (loaded.hash == SCHEDULE.hash and first == again and first != other
            and bool(metrics["faults"]))


def main(argv=None):
    parser = argparse.ArgumentParser(description="Qualify controllers as D0/D1/D2.")
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--repeats", type=int, default=5)
    args = parser.parse_args(argv)

    def work():
        with tempfile.TemporaryDirectory() as folder:
            ok = replay(args.seed, folder)
        print(f"\nclassifications ({args.repeats} reruns, seed {args.seed}, same schedule)")
        for controller, expected, options in (
                (GoToWaypoint, "D0", {}),
                (ClockController, "D2", {}),
                (GlobalRandomController, "D2", {}),
                (ClockNoteController, "D1", {"record_notes": True})):
            q = qualify(SCENARIO, controller, SCHEDULE, args.seed,
                        repeats=args.repeats, **options)
            ok = ok and q.level == expected
            print(f"  {controller.__name__:24} {q.level}  paired testing: "
                  f"{'yes' if q.paired_testing else 'NO':3}  "
                  f"flags: {', '.join(q.flags) or 'none'}")
            if q.first_divergence:
                print(f"    {'':22} first differs: {q.first_divergence}")
        f = q.fingerprint
        print(f"\ntoolchain   {f['engine']} {f['engine_version']} (API {f['api_version']}), "
              f"Python {f['python']}, {f['system']} {f['machine']}, "
              f"engine sha256 {f['engine_binary_sha256'][:16]}")
        print("PROOF HOLDS" if ok else "PROOF FAILED")
        return 0 if ok else 1

    return common.main(work)


if __name__ == "__main__":
    sys.exit(main())
