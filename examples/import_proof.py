"""P2c proof: fly a path-following drone through the two imported worlds (a hollow
building from an OBJ, a floor plan from a PNG), and, as a control, straight at the
far waypoint through the walls (it must crash: the voxel walls are solid).

    python examples/import_proof.py [--runs-dir DIR] [--seeds 0 1 2]

Rebuild the worlds first with tools/import_world.py (see worlds/src/make_samples.py).
"""

import json
import sys

import common  # also puts python/ on the import path

from aeroweave import load_scenario, run
from aeroweave.worldfile import load_world_file
from crossing_3d import NaiveHold

WORLDS = ("hollow-building", "floorplan")


def straight(scenario):
    """The control: the same drone told to fly to the last waypoint, nothing between."""
    out = json.loads(json.dumps(scenario))
    out["name"] = scenario["name"] + "-straight"
    last = scenario["mission"]["waypoints"][-1]
    out["mission"]["waypoints"] = [last]
    out["pass"] = {"all_waypoints": True, "max_collisions": 0}
    return out


def main(argv=None):
    p = common.parser("P2c import proof.")
    p.add_argument("--seeds", type=int, nargs="+", default=[0, 1, 2])
    args = p.parse_args(argv)
    engine = common.make_engine("c")
    failures = 0
    for name in WORLDS:
        scenario = load_scenario(common.ROOT / "scenarios" / "3d" / f"{name}.json")
        grid = load_world_file(scenario["world"]["file"])[0]["collision"]["voxels"]
        print(f"== {name}: grid {grid['nx']} x {grid['ny']} x {grid['nz']} at "
              f"{grid['cell']} m, {len(scenario['mission']['waypoints'])} waypoints")
        for seed in args.seeds:
            m = run(scenario, NaiveHold, seed, engine=engine, runs_dir=args.runs_dir,
                    record_every=5, name=f"proof-{name}-s{seed}").metrics
            print(f"  seed {seed}: {m['verdict']}, waypoints {m['waypoints_reached']}/"
                  f"{m['waypoints_total']}, collisions {m['collisions']}, "
                  f"{m['sim_time']:.1f} s")
            failures += m["verdict"] != "pass"
        m = run(straight(scenario), NaiveHold, 0, engine=engine, runs_dir=args.runs_dir,
                record_every=5, name=f"proof-{name}-straight").metrics
        print(f"  control (straight through the walls): {m['verdict']}, collisions "
              f"{m['collisions']} (expected > 0)")
        failures += m["collisions"] == 0
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
