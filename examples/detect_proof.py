"""Proof of the detection sensors (docs/p4b-spec.md, P4b): sensors that watch over a
protected zone by detecting drones.

    python examples/detect_proof.py [--seed N] [--seeds N]

  1 rates      a drone crosses a sensor's view: measured detection rate and false
               alarms per step against the configured ones, over many seeds
  2 noise      the spread of the measurement errors against the configured sigmas
  3 gates      out of range, out of view, behind a wall or voxels: not detected
  4 same seed  the same detections.jsonl, byte for byte
  5 cfar       the physics curve: surer and sharper as the distance falls
  6 engine     the flight itself is the same with and without sensors

The run folder of step 4 holds detections.jsonl.
"""

import json
import math
import statistics
import sys
import tempfile
from pathlib import Path

import common  # also puts python/ on the import path

from aeroweave import (Passerby, ScriptedPath, SensorField, StraightApproach,
                       TeamRunner, load_scenario, run)
from aeroweave.engine import pack_voxels
from aeroweave.sensors_defense import cfar, sensor_from
from aeroweave.stats import mean_summary
from aeroweave.worldfile import encode_bits

MISS, FALSE_ALARMS = 0.2, 0.1
ANGLE_NOISE, RANGE_NOISE = 0.02, 0.5
CAMERA = {"id": "cam", "type": "camera", "x": 60, "y": 10, "z": 0,
          "bearing": math.pi / 2, "range": 60,
          "fov": {"az": math.radians(30), "el": math.radians(45)}}
WALL = {"type": "rect", "x": 50, "y": 24, "w": 20, "h": 1, "z0": 0, "z1": 20}


def field_scenario(sensors, start=(30, 40, 10), time_limit=13, **more):
    """One drone in an open fictional field."""
    return {
        "format": 1, "name": "detect-proof", "model": 3,
        "world": {"width": 120, "height": 80, "ceiling": 40},
        "control_hz": 50, "time_limit": time_limit,
        "drone_types": {"quad": {"commands": "velocity", "radius": 0.3,
                                 "max_speed": 8, "max_accel": 4,
                                 "response_time": 0.2}},
        "drones": [{"id": 0, "type": "quad", "x": start[0], "y": start[1],
                    "z": start[2]}],
        "sensors": sensors, **more}


class _Truth:
    """A hook that keeps every step's true states."""

    def __init__(self):
        self.at = {}

    def after_step(self, t, truth, events):
        self.at[t] = {s.drone_id: s for s in truth}


def fly(scenario, seed, to=(90, 40, 10), hooks=()):
    """The scenario's drone flies to `to`; the sensors watch. -> (field, result)"""
    field = SensorField(scenario, seed)
    result = run(scenario, lambda: ScriptedPath([to]), seed, record=False,
                 hooks=[field, *hooks])
    return field, result


def rates(seeds):
    """Per seed: (detection rate on in-view steps, false alarms per step). The
    "all" sensor never misses, so it counts the steps the drone was in view."""
    scenario = field_scenario([
        {**CAMERA, "miss_prob": MISS, "false_alarm_rate": FALSE_ALARMS},
        {**CAMERA, "id": "all"}])
    found, alarms, shares = [], [], []
    for seed in seeds:
        field, result = fly(scenario, seed)
        in_view = {d.t for d in field.detections if d.sensor == "all"}
        mine = [d for d in field.detections if d.sensor == "cam"]
        hit = {d.t for d in mine if not d.false}
        assert hit <= in_view
        found.append(len(hit) / len(in_view))
        alarms.append(sum(d.false for d in mine) / result.metrics["steps"])
        shares.append(len(in_view) / result.metrics["steps"])
    return mean_summary(found), mean_summary(alarms), statistics.fmean(shares)


def noise(seed):
    """(stdev of the azimuth, elevation and range errors, how many) of a drone
    that stays put."""
    scenario = field_scenario(
        [{**CAMERA, "angle_noise": ANGLE_NOISE, "range_noise": RANGE_NOISE}],
        start=(60, 40, 10), time_limit=80)
    watch = _Truth()
    field, _ = fly(scenario, seed, to=(60, 40, 10), hooks=[watch])
    errors = ([], [], [])
    for d in field.detections:
        s = watch.at[d.t][d.drone]
        dx, dy, dz = s.x - CAMERA["x"], s.y - CAMERA["y"], s.z - CAMERA["z"]
        errors[0].append(math.remainder(d.bearing - math.atan2(dy, dx), 2 * math.pi))
        errors[1].append(d.elevation - math.atan2(dz, math.hypot(dx, dy)))
        errors[2].append(d.range - math.hypot(dx, dy, dz))
    return [statistics.pstdev(e) for e in errors], len(field.detections)


def voxel_world(folder):
    """A world file with a voxel wall where WALL stands. -> its path"""
    shape = (20, 1, 20)
    bits = pack_voxels(shape, [(i, 0, k) for i in range(20) for k in range(20)])
    path = Path(folder) / "voxel-wall.json"
    path.write_text(json.dumps({
        "format": 1, "name": "voxel-wall",
        "size": {"width": 120, "height": 80, "ceiling": 40},
        "collision": {"voxels": {"origin": [50, 24, 0], "cell": 1.0, "nx": 20,
                                 "ny": 1, "nz": 20, "bits": encode_bits(bits)}}}),
        encoding="utf-8")
    return path


def gates(seed):
    """{case: detections of a drone that stays at (60, 40, 10)}"""
    seen = {}

    def case(name, sensor, **more):
        scenario = field_scenario([{**CAMERA, **sensor}], start=(60, 40, 10),
                                  time_limit=2, **more)
        seen[name] = len(fly(scenario, seed, to=(60, 40, 10))[0].detections)

    case("in view", {})
    case("out of range", {"range": 25})
    case("outside azimuth", {"bearing": 0.0})
    case("outside elevation", {"fov": {"az": 0.5, "el": 0.1}})
    case("wall, occlusion off", {}, obstacles=[WALL])
    case("wall, occlusion on", {"occlusion": True}, obstacles=[WALL])
    case("over a low wall", {"occlusion": True}, obstacles=[{**WALL, "z1": 3}])
    with tempfile.TemporaryDirectory() as folder:
        world = {"file": str(voxel_world(folder))}
        case("voxels, occlusion off", {}, world=world)
        case("voxels, occlusion on", {"occlusion": True}, world=world)
    return seen


HIDDEN = ("out of range", "outside azimuth", "outside elevation",
          "wall, occlusion on", "voxels, occlusion on")


def defense_scenario(path):
    """The first defense scenario with two ground posts by its zone."""
    scenario = load_scenario(path)
    scenario["sensors"] = [
        {"id": "radar", "type": "radar", "x": 65, "y": 30, "range": 100,
         "detection": "cfar", "range_ref": 60, "angle_noise": 0.05,
         "range_noise": 2.0, "false_alarm_rate": 0.02},
        {"id": "camera", "type": "camera", "x": 57, "y": 30, "bearing": math.pi,
         "range": 40, "angle_noise": 0.005, "range_noise": 0.3, "miss_prob": 0.1}]
    return scenario


def watched(scenario, seed, runs_dir, name, engine=None):
    runner = TeamRunner({"defender": lambda: ScriptedPath([(50.0, 15.0, 5.0)]),
                         "intruder": StraightApproach, "traffic": Passerby})
    return runner.run(scenario, seed, engine=engine, runs_dir=runs_dir, name=name)


def curve():
    sensor = sensor_from({"id": "r", "type": "radar", "x": 0, "y": 0, "range": 8000})
    return [(d, *cfar(d, sensor)) for d in (8000, 5000, 2500, 1000)]


def main(argv=None):
    parser = common.parser("Detection sensors: the proof.", "defense/hello.json")
    parser.add_argument("--seeds", type=int, default=40)
    args = parser.parse_args(argv)

    def work():
        found, alarms, share = rates(range(args.seed, args.seed + args.seeds))
        print(f"1 rates over {args.seeds} seeds (in view {share:.0%} of the steps)")
        for label, got, want in (("detection rate", found, 1 - MISS),
                                 ("false alarms/step", alarms, FALSE_ALARMS)):
            inside = got["ci_low"] <= want <= got["ci_high"]
            print(f"   {label:18s} {got['mean']:.4f}  95% CI {got['ci_low']:.4f}.."
                  f"{got['ci_high']:.4f}  set {want:.4f}  "
                  f"{'inside' if inside else 'OUTSIDE'}")

        sigma, n = noise(args.seed)
        print(f"2 noise over {n} detections: measured sigma / set sigma")
        for label, got, want in zip(("azimuth rad", "elevation rad", "range m"), sigma,
                                    (ANGLE_NOISE, ANGLE_NOISE, RANGE_NOISE)):
            print(f"   {label:14s} {got:.5f} / {want:.5f}")

        print("3 gates: detections in 2 s")
        for name, count in gates(args.seed).items():
            print(f"   {name:22s} {count}")

        runs = Path(args.runs_dir)
        scenario = defense_scenario(args.scenario)
        first = watched(scenario, args.seed, runs, f"detect-proof_s{args.seed}")
        with tempfile.TemporaryDirectory() as folder:
            again = watched(scenario, args.seed, folder, "again")
            same = ((first.run.path / "detections.jsonl").read_bytes()
                    == (again.run.path / "detections.jsonl").read_bytes())
            plain = dict(scenario)
            del plain["sensors"]
            bare = watched(plain, args.seed, folder, "bare")
            unchanged = all((first.run.path / f).read_bytes()
                            == (bare.run.path / f).read_bytes()
                            for f in ("frames.jsonl", "events.jsonl"))
        m = first.run.metrics["hooks"]["sensors"]
        print(f"4 same seed, same detections.jsonl: {same}")
        print(f"   {m['detections']} detections ({m['true']} true, {m['false']} false), "
              f"drones seen {m['targets_seen']}")

        print("5 cfar, radar defaults: distance, detection probability, error scale")
        for distance, chance, scale in curve():
            print(f"   {distance:5d} m  {chance:.4f}  {scale:.4f}")

        print(f"6 frames and events the same without sensors: {unchanged}")
        print(f"run folder: {first.run.path}")
        return 0

    return common.main(work)


if __name__ == "__main__":
    sys.exit(main())
