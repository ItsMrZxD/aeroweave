"""Makes certificate2.json: the parameters and the numbers the shield flies with.

Floats are only used to find the numbers. They count because checker.py, with exact
fractions, accepts them.
"""

import argparse
import json
import math
from fractions import Fraction
from pathlib import Path

import checker

HERE = Path(__file__).resolve().parent
PARAMETERS = {"h": "1/200", "tau": "1/5", "d": "1/10", "A": "5", "V": "10", "n": "4",
              "W": "2", "E": "442/625", "E_axis": "1/2", "Ev": "1415/10000",
              "Ev_axis": "1/10", "D": "1/10", "eps": "1/1000000000",
              "slack": "1/1000000"}
PLAN_TICKS = 400
ASSUMPTIONS = [
    "Engine model 2, a velocity drone, with the tick, response time, drag, max_accel "
    "and max_speed below; n ticks per control step.",
    "The motor is at full strength and there are no faults.",
    "The wind vector is never longer than W. It may change at every tick.",
    "The position reading is within E of the truth (Euclidean; E_axis per axis is "
    "covered) and fresh at every control step.",
    "Anything else that pushes the drone is at most D, and each engine tick is within "
    "eps of exact arithmetic on velocity and on position.",
    "The drone starts at rest, with room for its first hold.",
    "All drones are shielded and share one book, which answers one request at a time.",
    "The shield's own floating-point error stays below slack.",
    "Ev is only used to raise an alarm; no claim rests on the speed reading.",
]


def down(x, parts):
    return Fraction(math.floor(x * parts), parts)


def up(x, parts):
    return Fraction(math.ceil(x * parts), parts)


def make(parameters=None):
    text = dict(PARAMETERS, **(parameters or {}))
    p = {name: Fraction(value) for name, value in text.items()}
    f = {name: float(value) for name, value in p.items()}
    h, tau, d, E = f["h"], f["tau"], f["d"], f["E"]
    c = tau - h
    eta = f["D"] * h + f["eps"]

    Z = up(eta * tau / h, 10 ** 6)
    lag = up(c * float(Z), 10 ** 6)
    grow = up(tau * eta + f["eps"], 10 ** 9)
    S = down(f["V"] - f["W"] - float(Z), 1000)
    motor = f["A"] - float(Z) * (1 / tau - d) - f["W"] * d      # what a command may use
    b = down(motor / (1 - tau * d) - 1e-4, 1000)

    # The holding gain q with the smallest disc.
    best = None
    for hundredths in range(5, 101, 5):
        q = hundredths / 100
        if 2 * q * c >= 1:
            continue
        u = (q * (2 * E + 2 * c * float(Z)) + float(grow) / h) / (1 - 2 * q * c)
        u = up(u + 1e-5, 10 ** 5)
        vh = float(u + Z)
        R = up(E + c * vh + float(grow) / (q * h) + 1e-6, 10 ** 5)
        disc = up(float(R) + c * vh + 1e-6, 10 ** 5)
        X0 = down(float(R - PLAN_TICKS * grow - p["slack"]) - 1e-9, 10 ** 6)
        if X0 < p["E"] + lag:
            continue
        if best is None or disc < best[0]:
            best = (disc, Fraction(hundredths, 100), u, R, X0)
    if best is None:
        raise SystemExit("no holding gain fits these parameters")
    disc, q, u, R, X0 = best

    chosen = {"Z": Z, "lag": lag, "grow": grow, "S": S, "b": b, "q": q, "u": u, "R": R,
              "disc": disc, "X0": X0, "N": PLAN_TICKS}
    numbers = dict(text, **{name: str(value) for name, value in chosen.items()})
    return {"format": checker.FORMAT, "assumptions": ASSUMPTIONS,
            "numbers": {name: numbers[name] for name in checker.NAMES}}


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", default=str(HERE / "certificate2.json"),
                    help="where to write (default: certificate2.json next to this file)")
    for name, value in PARAMETERS.items():
        ap.add_argument(f"--{name}", default=value, help=f"default {value}")
    args = ap.parse_args()
    certificate = make({name: getattr(args, name) for name in PARAMETERS})
    failed = {k: v for k, v in checker.check(certificate).items() if v}
    if failed:
        raise SystemExit(f"the checker rejects what was made: {failed}")
    Path(args.out).write_text(json.dumps(certificate, indent=2) + "\n", encoding="utf-8")
    for name in checker.CHOSEN:
        value = certificate["numbers"][name]
        print(f"{name:<6}{value:>16} = {float(Fraction(value)):.9g}")
    print(f"written: {args.out}")


if __name__ == "__main__":
    main()
