"""Makes certificate.json for the fence shield: the parameters, the largest braking
demand b and speed box B the lemmas allow, and a nearly smallest reserve R.

checker.py's own function is used to try candidates. That is safe: the result only
counts because the checker accepts it, however it was found.
"""

import argparse
import json
import math
from fractions import Fraction
from pathlib import Path

import checker

HERE = Path(__file__).resolve().parent
PARAMETERS = {"h": "1/200", "tau": "1/5", "d": "1/10", "A": "5", "V": "10", "n": "4",
              "W": "2", "E": "1/2", "Ev": "1/10", "eps": "1/1000000000",
              "sqrt2": "707107/500000",   # a little above; the checker squares it
              "slack": "1/1000000"}
ASSUMPTIONS = [
    "Engine model 2, a velocity drone, with the tick, response time, drag, max_accel "
    "and max_speed below; n ticks per control step.",
    "The motor is at full strength and there are no faults. Nothing else pushes or "
    "stops the drone (no contacts, empty battery or ground link).",
    "The wind vector is never longer than W. It may change at every tick.",
    "The position reading is within E and the velocity reading within Ev of the truth, "
    "per axis, and both are fresh at every control step.",
    "The drone starts at rest inside the fence, and the fence is at least min_width "
    "wide and high. It bounds the drone's centre.",
    "Each engine tick is within eps of exact arithmetic on velocity and position, and "
    "the shield's floating-point error stays below slack.",
]


def down(x, parts):
    return Fraction(math.floor(x * parts), parts)


def up(x, parts):
    return Fraction(math.ceil(x * parts), parts)


def smallest_beta(numbers, parts=100000, most=5):
    """The smallest beta (a multiple of 1/parts) that passes Lemma 3, or None.
    More beta only ever helps, so bisection is enough."""
    def passes(k):
        numbers["beta"] = str(Fraction(k, parts))
        cert = {"format": checker.FORMAT, "numbers": numbers}
        return not checker.check(cert)["Lemma 3"]

    low, high = 0, most * parts
    if not passes(high):
        return None
    while low < high:
        middle = (low + high) // 2
        if passes(middle):
            high = middle
        else:
            low = middle + 1
    return Fraction(low, parts)


def make(parameters=None):
    text = dict(PARAMETERS, **(parameters or {}))
    p = {name: Fraction(value) for name, value in text.items()}
    h, tau, d, n, eps = p["h"], p["tau"], p["d"], int(p["n"]), p["eps"]
    drift = eps / min(h / tau, d * h)
    B = down((p["V"] - p["W"]) / p["sqrt2"] - drift, 1000)
    b = down((p["A"] - p["V"] * d) / p["sqrt2"] - (p["Ev"] + drift + n * eps) / tau, 1000)
    rho = 1 - h / tau
    lost = (tau * b - p["Ev"]) * (1 - rho ** n) - n * eps   # speed shed in one step
    if lost <= 0 or B <= 0:
        raise SystemExit("these parameters leave no braking or no speed")
    least_alpha = n * h / (2 * lost)   # below this, (b) fails for large v

    numbers = dict(text, b=str(b), B=str(B), min_width="1000000", alpha="0", beta="0")
    best = None
    for margin in ("1/10000", "1/1000", "1/200", "1/50", "1/10"):
        alpha = up(least_alpha * (1 + Fraction(margin)), 100000)
        numbers["alpha"] = str(alpha)
        beta = smallest_beta(numbers)
        if beta is None:
            continue
        reserve = alpha * B * B + beta * B
        if best is None or reserve < best[0]:
            best = (reserve, alpha, beta)
    if best is None:
        raise SystemExit("no reserve passes Lemma 3")
    reserve, alpha, beta = best
    top = B + drift
    reach = (p["E"] + n * h * top + n * eps + alpha * top * top + beta * top
             + p["slack"])
    numbers.update(alpha=str(alpha), beta=str(beta), min_width=str(up(2 * reach, 100)))
    certificate = {"format": checker.FORMAT, "assumptions": ASSUMPTIONS,
                   "numbers": {name: numbers[name] for name in checker.NAMES}}
    return certificate, reserve


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", default=str(HERE / "certificate.json"),
                    help="where to write (default: certificate.json next to this file)")
    for name, value in PARAMETERS.items():
        ap.add_argument(f"--{name}", default=value, help=f"default {value}")
    args = ap.parse_args()
    certificate, reserve = make({name: getattr(args, name) for name in PARAMETERS})
    failed = {k: v for k, v in checker.check(certificate).items() if v}
    if failed:
        raise SystemExit(f"the checker rejects what was made: {failed}")
    Path(args.out).write_text(json.dumps(certificate, indent=2) + "\n", encoding="utf-8")
    numbers = certificate["numbers"]
    for name in ("b", "B", "alpha", "beta", "min_width"):
        print(f"{name:<10}{numbers[name]:>16} = {float(Fraction(numbers[name])):.6f}")
    print(f"R(B)      {float(reserve):.6f} m")
    print(f"written: {args.out}")


if __name__ == "__main__":
    main()
