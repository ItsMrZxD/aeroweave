"""Defend the barn: a swarm battle over the imported farm world.

    python examples/defend_the_barn.py [--seed N] [--attackers A] [--defenders D]
                                        [--mode capture|kamikaze] [--save]

The protected zone is the airspace column above the barn in the centre of
`worlds/farm-and-barn.json`. A ring of built-in defender interceptors guards it;
a swarm of scripted intruders converges on it from every bearing. Everything flies
at ~26 m, clear of the 22 m-tall farm structures, so the fight is an aerial defense
over the 3D farm. Writes a run folder for the viewer and prints who got through and
who was tagged. With --save the scenario also goes to scenarios/defense/farm-barn.json.
"""

import argparse
import json
import math
import sys

import common  # also puts python/ on the import path

from aeroweave import StraightApproach, TeamDefender, TeamRunner

# Barn is centred near here in the imported world (found by scanning the voxels).
BARN = (103.0, 100.0)
CRUISE = 26.0           # m: above every structure (tallest ~21.5 m), below ceiling 30
ZONE_Z0, ZONE_Z1 = 22.0, 30.0
ZONE_R = 20.0
DEF_RING = 35.0         # m: defender ring radius around the barn
ATK_RING = 92.0         # m: attackers spawn near the world edge


def ring(n, radius, z, phase=0.0):
    return [(BARN[0] + radius * math.cos(phase + 2 * math.pi * k / n),
             BARN[1] + radius * math.sin(phase + 2 * math.pi * k / n), z)
            for k in range(n)]


def build_scenario(n_def, n_atk):
    defenders = ring(n_def, DEF_RING, CRUISE)
    attackers = ring(n_atk, ATK_RING, CRUISE, phase=math.pi / n_atk)
    drones = []
    for i, (x, y, z) in enumerate(defenders):
        drones.append({"id": i, "type": "interceptor", "team": "defender",
                       "x": round(x, 2), "y": round(y, 2), "z": z})
    for j, (x, y, z) in enumerate(attackers):
        drones.append({"id": n_def + j, "type": "quad", "team": "intruder",
                       "x": round(x, 2), "y": round(y, 2), "z": z})
    # Four radars on the barn, each 180 deg, overlapping to a full circle, 150 m.
    bx, by = BARN
    sensors = [
        {"id": "radar-e", "type": "radar", "x": bx + 8, "y": by, "z": ZONE_Z0,
         "bearing": 0.0, "range": 150, "angle_noise": 0.01, "range_noise": 0.3,
         "miss_prob": 0.05},
        {"id": "radar-n", "type": "radar", "x": bx, "y": by + 8, "z": ZONE_Z0,
         "bearing": math.pi / 2, "range": 150, "angle_noise": 0.01, "range_noise": 0.3,
         "miss_prob": 0.05},
        {"id": "radar-w", "type": "radar", "x": bx - 8, "y": by, "z": ZONE_Z0,
         "bearing": math.pi, "range": 150, "angle_noise": 0.01, "range_noise": 0.3,
         "miss_prob": 0.05},
        {"id": "radar-s", "type": "radar", "x": bx, "y": by - 8, "z": ZONE_Z0,
         "bearing": -math.pi / 2, "range": 150, "angle_noise": 0.01, "range_noise": 0.3,
         "miss_prob": 0.05},
    ]
    return {
        "format": 1,
        "name": "defend-the-barn",
        "description": "Swarm defense of the barn airspace over the imported farm world.",
        "model": 3,
        "world": {"file": "worlds/farm-and-barn.json"},
        "control_hz": 50,
        "time_limit": 35,
        "teams": {"defender": {}, "intruder": {}, "traffic": {}},
        "zones": [{"id": "barn", "shape": "disc", "x": bx, "y": by, "r": ZONE_R,
                   "z0": ZONE_Z0, "z1": ZONE_Z1}],
        "capture_radius": 2.5,
        "sensors": sensors,
        "drone_types": {
            "interceptor": {
                "commands": "velocity", "radius": 0.3, "max_speed": 16, "max_accel": 10,
                "response_time": 0.12, "drag": 0.1,
                "sensors": {"position_noise": 0.2, "velocity_noise": 0.1,
                            "heading_noise": 0.02, "neighbour_range": 50,
                            "neighbour_noise": 0.1},
                "baro_noise": 0.1, "battery": {"hover_drain": 0.002}},
            "quad": {
                "commands": "velocity", "radius": 0.3, "max_speed": 9, "max_accel": 6,
                "response_time": 0.2, "drag": 0.1,
                "sensors": {"position_noise": 0.2, "velocity_noise": 0.1,
                            "heading_noise": 0.02},
                "baro_noise": 0.1, "battery": {"hover_drain": 0.005}},
        },
        "drones": drones,
        "collisions": "ignore",
        "pass": {"all_waypoints": False, "max_collisions": 0},
    }


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--attackers", type=int, default=12)
    p.add_argument("--defenders", type=int, default=10)
    p.add_argument("--mode", choices=("capture", "kamikaze"), default="capture",
                   help="capture: a tag stops the intruder, the defender flies on. "
                        "kamikaze: the defender is spent too (both set down)")
    p.add_argument("--save", action="store_true",
                   help="also write the scenario to scenarios/defense/farm-barn.json")
    args = p.parse_args(argv)
    seed, n_atk, n_def, mode = args.seed, args.attackers, args.defenders, args.mode
    if n_atk < 1 or n_def < 1:
        p.error("at least one attacker and one defender")

    scenario = build_scenario(n_def, n_atk)
    scenario["intercept"] = mode
    print(f"{n_def} defenders vs {n_atk} attackers over the barn")
    if args.save:
        path = common.ROOT / "scenarios" / "defense" / "farm-barn.json"
        path.write_text(json.dumps(scenario, indent=2), encoding="utf-8", newline="\n")
        print(f"wrote {path.relative_to(common.ROOT)}")

    # Attackers set off in three staggered waves so the fight unfolds.
    starts = {n_def + j: 0.5 * (j % 3) for j in range(n_atk)}

    def intruder():
        return StraightApproach(zone="barn", speed=8.0, start=dict(starts))

    defender = TeamDefender()
    result = TeamRunner({"defender": defender.factory, "intruder": intruder}).run(
        scenario, seed=seed, hooks=[defender], runs_dir=common.ROOT / "runs")

    got = sorted(result.got_through)
    tagged = result.tagged
    print(f"intercept mode: {mode}")
    print(f"attackers tagged: {len(tagged)}/{n_atk}  got through to the barn: {len(got)}")
    print(f"  tagged (intruder -> defender): {tagged}")
    print(f"  breached: {got}")
    if mode == "kamikaze":
        spent = sorted(set(tagged.values()))
        print(f"  defenders spent in the intercepts: {len(spent)} {spent}")
    print(f"run folder: {result.run.path}")
    return 0


if __name__ == "__main__":
    sys.exit(common.main(main))
