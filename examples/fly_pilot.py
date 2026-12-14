"""Fly a trained pilot through run() (docs/p3-spec.md, P3c).

    python examples/fly_pilot.py                         # models/pilot-course.json
    python examples/fly_pilot.py models/other.json --seed 7

Loads the saved policy (tools/load_policy.py), flies its course with the normal run()
pipeline and records a run folder in runs/ that the viewer replays. Exit code 0 only
if the run passes (all waypoints reached, no collision).
"""

import sys

import common  # also puts python/ on the import path

sys.path.insert(0, str(common.ROOT / "tools"))

from aeroweave import run
from load_policy import as_controller, load_policy

DEFAULT_POLICY = common.ROOT / "models" / "pilot-course.json"


def main():
    p = common.parser("Fly a trained pilot")
    p.add_argument("policy", nargs="?", default=str(DEFAULT_POLICY))
    p.add_argument("--scenario", help="default: the one the policy was trained on")
    args = p.parse_args()
    policy = load_policy(args.policy)
    scenario = args.scenario or str(common.ROOT / policy.scenario)
    print(f"pilot '{policy.name}' ({sum(len(b) * (len(w[0]) + 1) for w, b in policy.layers)} "
          f"weights) on {scenario}, seed {args.seed}")
    result = run(scenario, as_controller(policy), seed=args.seed,
                 engine=common.make_engine(args.engine), runs_dir=args.runs_dir)
    common.show(result)
    return 0 if result.verdict == "pass" else 1


if __name__ == "__main__":
    raise SystemExit(common.main(main))
