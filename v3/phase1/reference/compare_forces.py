"""aw_rotor_model against the reference's force law, at random states.

    python compare_forces.py

Pass mark 13 was judged with reference.py, not with the engine. This checks that
the engine works out the same force and torque: the sourced presets, and the racing
drone with the numbers fitted for that mark. Exit 1 if any differs by more than
one part in 10^9 of the largest value seen for that drone.
"""

import json
import random
import sys

import checks
import reference as ref
import run_engine

FITTED = checks.PRESET_FILE.parents[1] / "recordings" / "fitted.json"
KEYS = ("mass", "inertia", "thrust_coeff", "torque_coeff", "zero_thrust_pitch",
        "rotor_drag", "translational_lift", "drag_area")


def types():
    out = dict(checks.PRESETS)
    fitted = json.loads(FITTED.read_text(encoding="utf-8"))["neurobem"]["frozen"]["model4_fitted"]
    out["racing, fitted for mark 13"] = dict(checks.PRESETS["racing_5in"],
                                             **{k: fitted[k] for k in KEYS if k in fitted})
    return out


def states(top, count=2000):
    rng = random.Random(9)
    for _ in range(count):
        yield ([rng.uniform(-16, 16) for _ in range(3)], [rng.uniform(-12, 12) for _ in range(3)],
               [rng.uniform(0, top) for _ in range(4)])


def main():
    bad = 0
    for name, spec in types().items():
        t = ref.in_air(ref.drone_type(spec), ref.RHO)
        spec = {k: v for k, v in spec.items() if k != "battery"}
        scenario = {"format": 1, "name": "forces", "model": 4, "time_limit": 10,
                    "world": {"width": 40, "height": 40, "ceiling": 40},
                    "drone_types": {"q": spec},
                    "drones": [{"id": 0, "type": "q", "x": 20, "y": 20, "z": 20}]}
        largest, worst = [0.0, 0.0], [0.0, 0.0]
        world = run_engine.CEngine().create(scenario, seed=1)
        try:
            for v, w, speeds in states(t["max_rotor_speed"]):
                force, torque, _ = ref.rotor_model(t, v, w, speeds)
                torque = ref.add(torque, ref.rotor_terms(t, w, speeds, [0.0] * 4))
                got = world.rotor_model(0, v, w, speeds + [0.0] * 4)
                for k, pair in enumerate(((force, got[0]), (torque, got[1]))):
                    for a, b in zip(*pair):
                        largest[k] = max(largest[k], abs(a))
                        worst[k] = max(worst[k], abs(a - b))
        finally:
            world.close()
        ok = all(e <= 1e-9 * m for e, m in zip(worst, largest))
        bad += not ok
        print("%-28s force off by %.1e of %.3g N, torque by %.1e of %.3g N m  %s"
              % (name, worst[0], largest[0], worst[1], largest[1], "ok" if ok else "DIFFERS"))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
