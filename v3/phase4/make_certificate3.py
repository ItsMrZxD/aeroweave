"""Makes certificate3.json: the numbers the stage B shield flies with.

Floats are only used to find the numbers. They count because checker3.py, with exact
fractions, accepts them.
"""

import argparse
import json
import math
from fractions import Fraction
from pathlib import Path

import checker3

HERE = Path(__file__).resolve().parent
NORM = (51, 0.66)                                   # p, and r = 0.66 sqrt(p)
# (sine, th, lo, hi, ratio) of the levels, the calmest first. The first also has to
# hold everything a holding drone can do.
LEVELS = (("0.07", "0.14", "9.1", "10.55", "1.16"), ("0.15", "0.15", "9.2", "10.55", "1.16"),
          ("0.3", "0.22", "8.9", "11", "1.16"), ("0.45", "0.24", "8.7", "11.8", "1.18"),
          ("0.52", "0.32", "8.5", "12.4", "1.25"))
FIXED = {"h": "1/200", "tau": "1/5", "d": "1/10", "g": "981/100", "tau_up": "3/100",
         "tau_down": "3/50", "tilt_tau": "1/10", "A": "5", "V": "10", "max_tilt": "3/5",
         "thrust_ratio": "2", "n": "4", "W": "1", "E": "442/625", "E_axis": "1/2",
         "Ev": "1415/10000", "Ev_axis": "1/10", "eps": "1/100000000", "slack": "1/1000000",
         "round_x": "1/20000000", "share_error": "1/10000000000"}
GAIN, BX = "7/20", "1"         # holding gain (1/s), and the smallest bound on |X| held
HOLD_FOUND = ("sigma", "rho", "S", "u", "Zlim", "Zr", "Zb", "speed", "size", "tilt", "disc")
ASSUMPTIONS = [
    "Engine model 3, a velocity drone, with the tick, response time, drag, limits and "
    "lags below; n ticks per control step; vertical command 0.",
    "Motor at full strength, no faults, no gusts.",
    "The wind is level and never longer than W. It may change at every tick.",
    "The position reading is within E of the truth on the level (E_axis per axis is "
    "covered) and fresh at every control step.",
    "Nothing else pushes the drone, and each engine tick is within eps of exact arithmetic.",
    "The drone starts at rest, hovering, with room for its first hold, and stays clear of "
    "the ground, obstacle tops and the ceiling.",
    "All drones are shielded and share one book, which answers one request at a time.",
    "The shield's own floating-point error stays below slack.",
    "Claims are about level distance. Ev is only used to raise an alarm.",
]


def up(x, parts=10 ** 6):
    return Fraction(math.ceil(x * parts), parts)


def down(x, parts=10 ** 6):
    return Fraction(math.floor(x * parts), parts)


def sampled(p, x, lv):
    """The largest norm of one tick's derivative found in floats."""
    import random
    rng = random.Random(3)
    f = {name: float(value) for name, value in p.items()}
    k, a, h, d, pp, r = f["k"], float(x["a"]), f["h"], f["d"], f["p"], f["r"]
    l11 = math.sqrt(pp)
    l21 = r / l11
    l22 = math.sqrt(1 - l21 * l21)

    def gain(rows, size):
        """Largest |J z|/|z| by power iteration on S J S^-1, P = S^T S."""
        half = size // 2
        cols = []
        for j in range(size):
            z = [0.0] * size
            z[j] = 1.0
            y = z[half:]
            y = [value / l22 for value in y]                      # S^-1
            v = [(z[i] - l21 * y[i]) / l11 for i in range(half)]
            out = [sum(row[c] * value for c, value in enumerate(v + y)) for row in rows]
            cols.append([l11 * out[i] + l21 * out[half + i] for i in range(half)]
                        + [l22 * out[half + i] for i in range(half)])
        gram = [[sum(cols[i][m] * cols[j][m] for m in range(size)) for j in range(size)]
                for i in range(size)]
        z = [rng.random() + 0.1 for _ in range(size)]
        value = 0.0
        for _ in range(600):
            z = [sum(gram[i][j] * z[j] for j in range(size)) for i in range(size)]
            value = math.sqrt(sum(c * c for c in z))
            z = [c / value for c in z]
        return math.sqrt(value)

    best = 0.0
    ends = [tuple(float(v) for v in end) for end in checker3.vertices(p, lv)]
    for s, al, m, psi in ends:
        out, across = al * (1 - k), al * k * m * a
        best = max(best, gain([[1 - d * h - h * psi * across, h * psi * out],
                               [-across, out]], 2))
    for i in range(9):
        theta = float(lv["th"]) * i / 8
        beta = math.atan2(k * math.sin(theta), 1 - k + k * math.cos(theta))
        ct, st, cb, sb = math.cos(theta), math.sin(theta), math.cos(beta), math.sin(beta)
        for s, al, m, psi in ends:
            row_a = [-a * s * ct, -a * s * st, 1 - s, 0.0]
            factor = al * k * m * math.cos(theta - beta) * a
            row_b = [factor * st, -factor * ct, 0.0, al * (1 - k) * cb]
            keep = 1 - d * h
            best = max(best, gain(
                [[keep * cb + h * row_a[0], keep * sb + h * row_a[1], h * row_a[2], 0.0],
                 [-keep * sb + h * psi * row_b[0], keep * cb + h * psi * row_b[1], 0.0,
                  h * psi * row_b[3]], row_a, row_b], 4))
    return best


def level(p, x, values):
    """The bounds of one level (sine, th, lo, hi, ratio), found in floats, rounded up."""
    k, su, sd, g = (float(p[n]) for n in ("k", "su", "sd", "g"))
    lv = {name: Fraction(v) for name, v in zip(("sine", "th", "lo", "hi", "ratio"), values)}
    th, sine, ratio, hi = (float(lv[n]) for n in ("th", "sine", "ratio", "hi"))
    length = math.sqrt(1 - k * (1 - k) * th * th)
    chi = k * th / (1 - k)
    mu = max((1 + su * (ratio - 1)) / length - 1, su * (1 - 1 / ratio))
    nu = max((1 + (1 - sd) * (ratio - 1)) / length - 1, (1 - sd) * (1 - 1 / ratio))
    lv["cf"] = up(math.hypot((su - k) * sine + chi, hi / g * (mu + (1 + mu) * chi)) + 1e-6)
    lv["cw"] = up(math.hypot((su - k) * sine + su * th, k * (nu + (1 + nu) * th)) + 1e-6)
    lv["q"] = up(sampled(p, x, lv) + 0.001, 10 ** 5)
    lv["kick"] = up(math.sqrt(checker3.kick_squared(p, x, lv)) + 1e-7, 10 ** 7)
    lv["round"] = up(float(2 * (x["root_p"] + p["g"] / lv["lo"]) * p["eps"]) * 1.01, 10 ** 10)
    lv["cells"] = Fraction(max(8, math.ceil(th / 0.0018)))
    return lv


def holding(p, lv):
    """The numbers of the hold with calm level lv, and the level it would need."""
    hold = {name: Fraction(value) for name, value in (("gain", GAIN), ("BX", BX))}
    for name in HOLD_FOUND:
        hold[name] = Fraction(1)
    hold["Zlim"] = up((lv["kick"] + lv["round"]) / (1 - lv["q"]) + Fraction(1, 100), 1000)
    c = checker3.calm(p, [lv], hold)
    bx, m, creep = float(hold["BX"]), float(p["E"] + c["off"]), float(c["creep"])
    # A pull has to beat the creep of a step by the share it loses to the reading error.
    hold["sigma"] = up(1.1 * creep / math.sqrt(1 - (m / bx) ** 2), 10 ** 5)
    hold["rho"] = down(bx - creep - float(hold["sigma"]) - m - 1e-6)
    gain, step, sigma = float(hold["gain"]), float(p["n"] * p["h"]), float(hold["sigma"])
    keep, stretch = float(lv["q"]) ** int(p["n"]), float(c["root_p"] + p["d"])
    hold["S"], hold["Zb"] = up(sigma / (gain * step), 1000), Fraction(1, 5)
    for _ in range(40):                        # u, Zb, Zr and S depend on each other
        hold["u"] = up(gain * float(hold["S"] + hold["sigma"]) + 1e-5, 10 ** 5)
        own = float(checker3.nominal_creep(p, c, hold))
        hold["S"] = up(((1 - gain * step) * sigma + own) / (gain * step) + 1e-4, 1000)
        dt = gain * (step * float(hold["u"]) + own + sigma)
        hold["Zr"] = up(keep * (stretch * dt + 2e-4) / (1 - keep) * 1.02, 10 ** 5)
        hold["Zb"] = up(float(hold["Zr"]) + stretch * dt + 1e-4, 10 ** 5)
    zr = float(hold["Zr"])
    hold["speed"] = down(0.35 * zr / float(c["root_p"]), 10000)
    hold["size"] = down(0.3 * zr, 1000)
    hold["tilt"] = down(0.3 * zr / float(p["g"]), 10000)
    lag = (float(c["c"]) * float(hold["u"] + c["iv"] * hold["Zb"])
           + float((1 - p["k"]) * c["G"]) * float(p["d"] * hold["u"]
                                                  + c["kappa"] * c["iy"] * hold["Zb"]))
    hold["disc"] = up(bx + float(c["off"] + hold["S"] + hold["sigma"]) + lag + 1e-4, 1000)

    b = checker3.ball(p, c, hold["Zb"] + hold["Zlim"], hold["u"], p["W"])
    needed = (up(1.03 * float(max(b["tilt_f"], b["tilt_w"])), 1000),
              up(1.03 * float(b["angle"]), 1000), down(float(b["low"]) - 0.03, 100),
              up(float(b["high"]) + 0.03, 100), up(1 + 1.03 * float(b["gap"] / b["low"]), 1000))
    return hold, needed


def make():
    text = dict(FIXED)
    for name, tau in (("su", "tau_up"), ("sd", "tau_down"), ("k", "tilt_tau")):
        share = -math.expm1(-float(Fraction(text["h"])) / float(Fraction(text[tau])))
        text[name] = str(Fraction(round(share * 10 ** 11), 10 ** 11))
    pp, factor = NORM
    text["p"] = str(pp)
    text["r"] = str(Fraction(round(factor * math.sqrt(pp) * 1000), 1000))
    p = {name: Fraction(value) for name, value in text.items()}
    x = checker3.derived(p)

    shape = LEVELS[0]
    for _ in range(8):              # the calm level must hold what its own bounds allow
        lv = level(p, x, shape)
        hold, needed = holding(p, lv)
        fits = all(Fraction(have) >= want for have, want in zip((*shape[:2],), needed[:2]))
        fits = (fits and Fraction(shape[2]) <= needed[2] and Fraction(shape[3]) >= needed[3]
                and Fraction(shape[4]) >= needed[4])
        if fits:
            break
        shape = needed
    levels = [lv] + [level(p, x, values) for values in LEVELS[1:]]

    return {"format": checker3.FORMAT, "assumptions": ASSUMPTIONS,
            "numbers": {name: text[name] for name in checker3.NUMBERS},
            "levels": [{name: str(lv[name]) for name in checker3.LEVEL} for lv in levels],
            "hold": {name: str(hold[name]) for name in checker3.HOLD}}


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", default=str(HERE / "certificate3.json"),
                    help="where to write (default: certificate3.json next to this file)")
    args = ap.parse_args()
    certificate = make()
    for i, lv in enumerate(certificate["levels"]):
        print(f"level {i}: " + "  ".join(f"{n} {float(Fraction(v)):.6g}" for n, v in lv.items()))
    print("hold: " + "  ".join(f"{n} {float(Fraction(v)):.6g}"
                               for n, v in certificate["hold"].items()))
    failed = {k: v for k, v in checker3.check(certificate).items() if v}
    if failed:
        raise SystemExit(f"the checker rejects what was made: {failed}")
    Path(args.out).write_text(json.dumps(certificate, indent=2) + "\n", encoding="utf-8")
    print(f"written: {args.out}")


if __name__ == "__main__":
    main()
