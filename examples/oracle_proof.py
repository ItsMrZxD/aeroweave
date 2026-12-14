"""Proof of the temporal-logic oracles (docs/p5-spec.md, P5a): two drones cross a
field past a tower's keep-out zone, and specs/flight-safety.json judges the run.

    python examples/oracle_proof.py [--seed N] [--severity S]

The same controller flies both runs. Its "severity" S is a seeded bug: from 1 s on
drone 0 drifts S m towards the tower and drone 1 2S m towards drone 0, and after
drone 0's GPS dropout it waits S s before it flies on. S = 0 is the good run.

  1 good       every spec passes, with a positive margin
  2 violation  keep-out, separation and recovery fail, each at the step a plain reading of frames.jsonl gives
  3 severity   the margins only fall as S rises
  4 same run   the verdicts of one run folder are the same, twice
"""

import json
import math
import sys
import tempfile
from pathlib import Path

import common  # also puts python/ on the import path

from aeroweave import (Command, DroneController, SensorField, Tracker, TrackerConfig,
                       Trace, check_specs, load_specs, run)

SPECS = common.ROOT / "specs" / "flight-safety.json"
SEVERITY = 5.0              # of the violating run
CRUISE, BUG_FROM = 4.0, 1.0
TOWER = {"id": "tower", "shape": "disc", "x": 30, "y": 20, "r": 3}
DROPOUT = {"at": 9.0, "drone": 0, "fault": "gps_dropout", "duration": 1.5}


def scenario():
    quad = {"commands": "velocity", "radius": 0.3, "max_speed": 8, "max_accel": 4,
            "response_time": 0.2, "drag": 0.1, "baro_noise": 0.1,
            "battery": {"hover_drain": 0.004},
            "sensors": {"position_noise": 0.2, "velocity_noise": 0.1,
                        "heading_noise": 0.02}}
    return {
        "format": 1, "name": "oracle-proof", "model": 3,
        "world": {"width": 60, "height": 40, "ceiling": 20},
        "control_hz": 50, "time_limit": 30,
        "zones": [dict(TOWER)],
        "sensors": [{"id": "radar", "type": "radar", "x": 30, "y": 38, "z": 12,
                     "range": 80, "angle_noise": 0.01, "range_noise": 0.3,
                     "miss_prob": 0.05}],
        "drone_types": {"quad": quad},
        "drones": [{"id": 0, "type": "quad", "x": 6, "y": 26, "z": 10, "heading": 0.0},
                   {"id": 1, "type": "quad", "x": 54, "y": 32, "z": 10,
                    "heading": math.pi}],
        "mission": {"waypoints": [{"drone": 0, "x": 52, "y": 26, "radius": 1.5},
                                  {"drone": 1, "x": 8, "y": 32, "radius": 1.5}]},
        "faults": [dict(DROPOUT)],
        "collisions": "ignore",
        "end": {"on_mission_done": True},
    }


class Lane(DroneController):
    """Flies along its waypoint's lane, then to the waypoint."""

    def __init__(self, severity):
        self.severity = severity

    def reset(self, drone_id, info):
        self.id, self.dt = drone_id, info["control_dt"]
        self.x, self.y, _ = info["waypoints"][0][:3]
        self.steps, self.lost, self.wait, self.done = 0, False, 0.0, False

    def step(self, obs):
        t = self.steps * self.dt
        self.steps += 1
        if "position" not in obs.fresh:             # no GPS: stop
            self.lost = True
            return Command.velocity(0.0, 0.0)
        if self.lost:
            self.lost, self.wait = False, self.severity      # the bug: a late restart
        if self.wait > 0:
            self.wait -= self.dt
            return Command.velocity(0.0, 0.0)
        if self.done or math.hypot(self.x - obs.x, self.y - obs.y) < 1.0:
            self.done = True
            return Command.velocity(0.0, 0.0)
        dx, dy = self.x - obs.x, self.y - obs.y
        if abs(dx) > 8:                             # still on the lane
            drift = self.severity * (1 if self.id == 0 else 2) if t >= BUG_FROM else 0.0
            dx, dy = math.copysign(4.0, dx), max(-3.0, min(3.0, dy - drift))
        length = math.hypot(dx, dy)
        return Command.velocity(CRUISE * dx / length, CRUISE * dy / length)


def fly(severity, seed, runs_dir):
    """One recorded run with the radar's tracks beside it. -> the run folder."""
    world = scenario()
    field = SensorField(world, seed)
    result = run(world, lambda: Lane(severity), seed, hooks=[field], runs_dir=runs_dir,
                 name=f"severity-{severity:g}")
    if result.error:
        raise RuntimeError(result.error)
    times = [json.loads(line)["t"]
             for line in (result.path / "frames.jsonl").read_text().splitlines()]
    by_time = {}
    for detection in field.detections:
        by_time.setdefault(detection.t, []).append(detection)
    tracker = Tracker(field.sensors, TrackerConfig(dim=3))
    with open(result.path / "tracks.jsonl", "w", encoding="utf-8", newline="\n") as f:
        for t, tracks in tracker.run([(t, by_time.get(t, [])) for t in times]):
            row = {"t": t, "tracks": [
                {"id": k.id, "x": k.position[0], "y": k.position[1], "z": k.position[2]}
                for k in tracks]}
            f.write(json.dumps(row, separators=(",", ":")) + "\n")
    return result.path


def by_hand(path):
    """The first violation times, read straight from the run's files."""
    frames = [json.loads(line)
              for line in (path / "frames.jsonl").read_text().splitlines()]
    events = [json.loads(line)
              for line in (path / "events.jsonl").read_text().splitlines()]
    back = next(e["t"] for e in events if e["type"] == "fault_end")

    def first(broken):
        return next((f["t"] for f in frames if broken(f)), None)

    # a truth row: id, status, x, y, z, vx, vy, vz, heading, tilt, battery
    under_way = [False]

    def late(f):
        row = f["truth"][0]
        if f["t"] < back:
            return False
        under_way[0] = under_way[0] or math.hypot(*row[5:8]) >= 3.0
        return not under_way[0] and f["t"] - back > 2.0

    return {
        "separation": first(lambda f: math.dist(f["truth"][0][2:5],
                                                f["truth"][1][2:5]) < 2.0),
        "keep-out": first(lambda f: any(
            math.hypot(r[2] - TOWER["x"], r[3] - TOWER["y"]) < TOWER["r"]
            for r in f["truth"])),
        "recovery": first(late),
    }


def table(results):
    for r in results:
        when = "" if r.passed else f"  violated at {r.violation_time:6.2f} s"
        print(f"  {r.requirement:11} {r.id:11} {'PASS' if r.passed else 'FAIL'}  "
              f"robustness {r.robustness:+9.3f}{when}")


def judge(path):
    return check_specs(load_specs(SPECS), Trace.from_run(path))


def main():
    p = common.parser(__doc__.splitlines()[0])
    p.add_argument("--severity", type=float, default=SEVERITY)
    args = p.parse_args()
    ok = True

    def check(name, passed):
        nonlocal ok
        ok = ok and passed
        print(f"  {'ok  ' if passed else 'FAIL'} {name}")

    with tempfile.TemporaryDirectory() as runs:
        good = fly(0.0, args.seed, runs)
        print("1 good run (severity 0)")
        results = judge(good)
        table(results)
        check("every spec passes, margins >= 0, windows complete",
              all(r.passed and r.robustness >= 0 and r.complete for r in results))

        bad = fly(args.severity, args.seed, runs)
        print(f"\n2 violating run (severity {args.severity:g})")
        results = judge(bad)
        table(results)
        found = {r.id: r.violation_time for r in results}
        for name, t in by_hand(bad).items():
            check(f"{name}: by hand {t} s, oracle {found[name]} s",
                  t is not None and t == found[name])

        print("\n3 robustness against severity")
        names = ("separation", "keep-out", "recovery")
        print("  severity " + "".join(f"{n:>12}" for n in names))
        rows = []
        for severity in range(6):
            run_results = judge(fly(float(severity), args.seed, runs))
            rows.append([r.robustness for n in names
                         for r in run_results if r.id == n])
            print(f"  {severity:8} " + "".join(f"{v:+12.3f}" for v in rows[-1]))
        for k, name in enumerate(names):
            column = [row[k] for row in rows]
            check(f"{name} only falls, from positive to negative",
                  all(b <= a for a, b in zip(column, column[1:]))
                  and column[0] > 0 > column[-1])

        print("\n4 same run, judged twice")
        first, second = (json.dumps([r.to_dict() for r in judge(bad)]) for _ in "ab")
        check("identical verdicts", first == second)
        again = fly(args.severity, args.seed, runs)
        check("identical verdicts for the same seed flown again",
              json.dumps([r.to_dict() for r in judge(again)]) == first)

    print("\nPROOF HOLDS" if ok else "\nPROOF FAILED")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
