"""Proof of the tracker (docs/p4c-spec.md, P4c): it follows what the sensors report,
so that a protected zone can be watched.

    python examples/track_proof.py [--seed N] [--seeds N]

  1 follow    a drone crosses a sensor's view, with noise, misses, false alarms and
              a forced gap: one confirmed track, no ID switch
  2 clutter   false alarms only: tentative tracks come and go, none is confirmed.
              Also a stress rate, to show the limit: the sensors spread false
              alarms evenly over range, so they crowd around the post, and at a
              high rate a few are confirmed there
  3 filter    the track is closer to the truth than the raw detections are
  4 same      the same detections, the same tracks, byte for byte
  5 ekf       the same crossing with measurement="ekf"

Check 6 of the spec (pinned hashes, test_capi) is the ordinary test suite.
"""

import argparse
import json
import math
import sys

import common  # also puts python/ on the import path

from aeroweave import (ScriptedPath, SensorField, Tracker, TrackerConfig, run)
from aeroweave.sensors_defense import sensor_from

START, END = (30, 40, 10), (90, 40, 10)
POST = {"id": "post", "type": "camera", "x": 60, "y": 10, "z": 0,
        "bearing": math.pi / 2, "range": 70,
        "fov": {"az": math.radians(60), "el": math.radians(45)},
        "angle_noise": 0.02, "range_noise": 0.5, "miss_prob": 0.1,
        "false_alarm_rate": 0.1}
GAP = (5.0, 5.4)        # s: every detection in here is thrown away
SAME_DRONE = 3.0        # m: a track this close to the drone is following it
CLUTTER, STRESS = 0.3, 1.0      # false alarms per step (P4b's proof uses 0.1)


def scenario(sensors, time_limit=13):
    """One drone in an open fictional field."""
    return {
        "format": 1, "name": "track-proof", "model": 3,
        "world": {"width": 120, "height": 80, "ceiling": 40},
        "control_hz": 50, "time_limit": time_limit,
        "drone_types": {"quad": {"commands": "velocity", "radius": 0.3,
                                 "max_speed": 8, "max_accel": 4,
                                 "response_time": 0.2}},
        "drones": [{"id": 0, "type": "quad", "x": START[0], "y": START[1],
                    "z": START[2]}],
        "sensors": sensors}


class _Truth:
    """A hook that keeps every step's true position, for scoring."""

    def __init__(self):
        self.at = {}

    def after_step(self, t, truth, events):
        self.at[t] = (truth[0].x, truth[0].y, truth[0].z)


def record(sensors, seed, gap=None, to=END):
    """Fly the drone past the sensors.
    -> ([(t, detections), ...] for every step, {t: true position})"""
    world = scenario(sensors)
    field, truth = SensorField(world, seed), _Truth()
    run(world, lambda: ScriptedPath([to]), seed, record=False, hooks=[field, truth])
    by_t = {t: [] for t in truth.at}
    for d in field.detections:
        if not (gap and gap[0] <= d.t < gap[1]):
            by_t[d.t].append(d)
    return list(by_t.items()), truth.at


def tracker(sensors, **config):
    return Tracker([sensor_from(s) for s in sensors], TrackerConfig(**config))


def rms(values):
    return math.sqrt(sum(v * v for v in values) / len(values))


def score(log, steps, truth, sensors):
    """Compare a track log with the truth."""
    posts = {s["id"]: s for s in sensors}
    ids, followers, errors, spreads, raw = set(), [], [], [], []
    for (t, tracks), (_, detections) in zip(log, steps):
        ids.update(k.id for k in tracks)
        near = [(math.dist(k.position, truth[t]), k) for k in tracks]
        near = [(d, k) for d, k in near if d <= SAME_DRONE]
        if near:
            error, best = min(near, key=lambda pair: pair[0])
            followers.append(best.id)
            errors.append(error)
            spreads.append(math.sqrt(sum(best.cov[i][i] for i in range(3))))
        for d in detections:
            if d.false:                 # truth label: used for scoring only
                continue
            s = posts[d.sensor]
            flat = d.range * math.cos(d.elevation)
            point = (s["x"] + flat * math.cos(d.bearing),
                     s["y"] + flat * math.sin(d.bearing),
                     s["z"] + d.range * math.sin(d.elevation))
            raw.append(math.dist(point, truth[t]))
    first = next((i for i, (_, tracks) in enumerate(log) if tracks), len(log))
    return {"tracks": len(ids),
            "switches": sum(a != b for a, b in zip(followers, followers[1:])),
            "confirmed_at": log[first][0] if first < len(log) else None,
            "lost_steps": len(log) - first - len(followers),
            "error": rms(errors) if errors else math.inf,
            "worst": max(errors, default=math.inf),
            "spread": max(spreads, default=math.inf),
            "raw": rms(raw)}


def follow(seed, measurement="convert", sensors=(POST,), gap=GAP):
    steps, truth = record(list(sensors), seed, gap)
    log = tracker(sensors, measurement=measurement).run(steps)
    return score(log, steps, truth, sensors)


def clutter(seed, rate=CLUTTER):
    """The drone is out of range, so every detection is a false alarm.
    -> (false alarms, tentative tracks made, steps with a confirmed track)"""
    sensors = [{**POST, "range": 25, "false_alarm_rate": rate}]
    steps, _ = record(sensors, seed)
    assert all(d.false for _, found in steps for d in found)
    follower = tracker(sensors)
    made, confirmed = set(), 0
    for t, found in steps:
        confirmed += bool(follower.step(t, found))
        made.update(k.serial for k in follower.tracks)
    return sum(len(found) for _, found in steps), len(made), confirmed


def dump(log):
    """A track log as bytes."""
    return json.dumps([[t, [[k.id, k.state, k.cov, k.hits, k.misses] for k in tracks]]
                       for t, tracks in log]).encode()


def same(seed):
    both = []
    for _ in range(2):
        steps, _ = record([POST], seed, GAP)
        both.append(dump(tracker([POST]).run(steps)))
    return both[0] == both[1]


def main(argv=None):
    parser = argparse.ArgumentParser(description="The tracker: the proof.")
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--seeds", type=int, default=20)
    args = parser.parse_args(argv)

    def work():
        seeds = range(args.seed, args.seed + args.seeds)

        def show(label, s):
            print(f"   {label}: {s['tracks']} confirmed track(s), "
                  f"{s['switches']} ID switches, error {s['error']:.3f} m rms "
                  f"(worst {s['worst']:.2f}), raw detections {s['raw']:.3f} m rms")

        one = follow(args.seed)
        print(f"1 follow, seed {args.seed}, gap {GAP[0]}..{GAP[1]} s")
        show("convert", one)
        print(f"   confirmed at {one['confirmed_at']:.2f} s, steps lost after that "
              f"{one['lost_steps']}")

        print(f"2 clutter over {args.seeds} seeds")
        for rate in (CLUTTER, STRESS):
            counts = [clutter(seed, rate) for seed in seeds]
            print(f"   {rate} per step: {sum(c[0] for c in counts)} false alarms, "
                  f"{sum(c[1] for c in counts)} tentative tracks, "
                  f"{sum(c[2] for c in counts)} steps with a confirmed track"
                  f"{'' if rate == CLUTTER else ' (stress, the limit)'}")

        scores = [follow(seed) for seed in seeds]
        print(f"3 over {args.seeds} seeds: tracks per run "
              f"{sorted({s['tracks'] for s in scores})}, "
              f"{sum(s['switches'] for s in scores)} ID switches, "
              f"{sum(s['lost_steps'] for s in scores)} steps lost")
        print(f"   mean error: track {sum(s['error'] for s in scores) / len(scores):.3f}"
              f" m, raw {sum(s['raw'] for s in scores) / len(scores):.3f} m; "
              f"worst error {max(s['worst'] for s in scores):.2f} m, "
              f"largest position sigma {max(s['spread'] for s in scores):.2f} m")

        print(f"4 same detections, same tracks: {same(args.seed)}")

        print("5 ekf")
        show("ekf", follow(args.seed, "ekf"))
        return 0

    return common.main(work)


if __name__ == "__main__":
    sys.exit(main())
