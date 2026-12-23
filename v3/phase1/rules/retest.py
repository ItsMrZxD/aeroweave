"""The traffic rule of Phase 0 flown again on engine model 4 (docs/model4.md,
end of section 9): "the higher drone climbs at 2 m/s", seeds 9201 to 9400, the same three
arms and the same crossings as the Phase 0 exam.

    python v3/phase1/rules/retest.py practice [--seeds 40]   (seeds from 90001 up)
    python v3/phase1/rules/retest.py final                   (once)

It survives if it loses at least 25 % fewer drones than no rule and the 95 % interval of
"fewer per seed" excludes 0. Bodies, pilots, seeds and this line were committed before any of
the seeds was flown. Results: build/v3/rules4/.
"""

import argparse
import json
import math
import sys
from datetime import datetime
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
PHASE0 = ROOT / "v3" / "phase0" / "rules"
sys.path.insert(0, str(PHASE0))
sys.path.insert(0, str(HERE))

import campaign  # noqa: E402
import stats  # noqa: E402
from rule import BOTH_TURN_RIGHT, Rule, sentence  # noqa: E402
from world import BODIES, SENSORS, make_world  # noqa: E402

OUT = ROOT / "build" / "v3" / "rules4"
FINAL_SEEDS = range(9201, 9401)
PRACTICE_FROM = 90001
G, RHO = 9.81, 1.225


def body4(kind):
    """The Phase 0 body of this kind for model 4. Speeds, tilt, mass, motor lags and thrust
    ratio stay. The rest is the engine's default camera quad (about 1 kg) scaled by size and
    weight: guesses by one rule for all, not tuned to any flight."""
    old = BODIES[kind]
    mass, radius = old["mass"], old["radius"]
    rotor, arm = 0.4 * radius, 0.6 * radius     # neighbouring propellers just clear
    d = 2.0 * rotor
    kt = 0.1 * RHO * d ** 4 / (4 * math.pi ** 2)            # CT 0.1, as the default
    km = 0.04 * RHO * d ** 5 / (8 * math.pi ** 3)           # CP 0.04
    share = mass * G / 4                                    # N each rotor holds in hover
    hover = math.sqrt(share / kt)
    default_share, default_hover = G / 4, math.sqrt(G / 4 / 5.3e-6)
    size, load = rotor / 0.1016, share / default_share
    keep = ("radius", "max_speed", "max_accel", "response_time", "max_tilt", "mass",
            "motor_tau_up", "motor_tau_down")
    return {
        **{key: old[key] for key in keep},
        "inertia": [round(mass * arm ** 2 * k, 9) for k in (0.242, 0.242, 0.415)],
        "rotors": {"layout": "x", "count": 4, "arm": arm, "radius": rotor},
        "thrust_coeff": kt, "torque_coeff": km,
        "rotor_inertia": 3.0e-5 * load * size ** 2,
        "max_rotor_speed": hover * math.sqrt(old["thrust_ratio"]),
        "min_rotor_speed": 0.15 * hover,
        "zero_thrust_pitch": 0.022 * size,
        "rotor_drag": 6.0e-5 * load * default_hover / hover,
        "translational_lift": 0.002 * load,
        "drag_area": [k * (radius / 0.2716) ** 2 for k in (0.01, 0.01, 0.03)],
        "skid_height": 0.3 * radius,
        "sensors": dict(SENSORS),
        "battery": {"capacity_wh": 100.0 * mass},   # there so that an arrival can be landed
    }


def make_world4(seed, tightness, stage, final=False):
    world = make_world(seed, tightness, stage, final)
    scenario = world.scenario
    scenario["model"] = 4
    scenario["drone_types"] = {kind: body4(kind) for kind in scenario["drone_types"]}
    return world


# campaign's worker processes start from this file too, so they get the same world.
campaign.make_world = make_world4


def _one(task):
    return campaign._one(task)


def judge(flights):
    lost = {name: campaign.lost_by_seed(f) for name, f in flights.items()}
    against = {name: stats.compare_counts(lost["none"], lost[name])
               for name in ("winner", "both_turn_right")}
    w = against["winner"]
    return {
        "survives": bool(w["reduction"] is not None and w["reduction"] >= 0.25
                         and w["fewer_per_seed_interval"][0] > 0),
        "against_none": against,
        "winner_against_both_turn_right": stats.compare_counts(lost["both_turn_right"],
                                                               lost["winner"]),
        "trips": {name: stats.trip_times(campaign.times_by_seed(flights["none"]),
                                         campaign.times_by_seed(flights[name]))
                  for name in ("winner", "both_turn_right")},
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("stage", choices=("practice", "final"))
    parser.add_argument("--seeds", type=int, default=40, help="how many (practice only)")
    parser.add_argument("--jobs", type=int, default=5)
    args = parser.parse_args(argv)
    OUT.mkdir(parents=True, exist_ok=True)
    final = args.stage == "final"
    if final:
        try:
            with open(HERE / "final.lock", "x", encoding="utf-8") as f:
                f.write(f"started {datetime.now().astimezone().isoformat()}\n")
        except FileExistsError:
            print("refused: the final run has been flown (final.lock)", file=sys.stderr)
            return 2
    seeds = FINAL_SEEDS if final else range(PRACTICE_FROM, PRACTICE_FROM + args.seeds)
    results = PHASE0 / "results"
    tightness = json.loads((results / "calibration.json").read_text(encoding="utf-8"))["tightness"]
    confirmed = json.loads((results / "confirm.json").read_text(encoding="utf-8"))
    winner = Rule(*confirmed["winner"]["rule"])
    arms = {"none": None, "winner": winner, "both_turn_right": BOTH_TURN_RIGHT}
    campaign._one = _one if args.jobs > 1 else campaign._one
    flights = campaign.fly_arms(args.stage, arms, seeds, tightness, "exam", args.jobs)
    data = {"stage": args.stage, "seeds": [seeds[0], seeds[-1]], "tightness": tightness,
            "when": datetime.now().astimezone().isoformat(timespec="seconds"),
            "winner": {"id": winner.id, "sentence": sentence(winner)},
            "bodies": {kind: body4(kind) for kind in BODIES},
            **judge(flights),
            "arms": {name: {**campaign.summary(f), "flights": f} for name, f in flights.items()}}
    campaign.save((HERE if final else OUT) / f"{args.stage}.json", data)
    print(f"\nrule: {winner.id}: {sentence(winner)}")
    for name, arm in data["arms"].items():
        print(f"{name:16s} lost {arm['lost']:4d} of {arm['drones']} (hit a drone "
              f"{arm['lost_hit_drone']}, the ground {arm['lost_hit_ground']}), "
              f"arrived {arm['arrived_share']:.1%}")
    for name, c in data["against_none"].items():
        if c["reduction"] is None:
            continue
        low, high = c["reduction_interval"]
        print(f"{name} against none: {c['reduction']:.1%} fewer lost [{low:.1%}, {high:.1%}], "
              f"trips {data['trips'][name]['ratio']:.3f} times")
    print("SURVIVES" if data["survives"] else "DOES NOT SURVIVE")
    return 0


if __name__ == "__main__":
    sys.exit(main())
