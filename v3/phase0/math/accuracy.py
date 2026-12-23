"""Test 1 of Phase 0 (docs/how-it-was-checked.md): how far is pm:: from the true value?

Every result is compared with a reference computed with decimal at 100 digits.
The error is in ulp (the spacing of doubles at the true value). Also checks the
C99 special values. Exit 1 if an error is above 2 ulp or a special value is wrong.
"""
import argparse
import math
import random
import subprocess
import sys
from decimal import Decimal, getcontext

import exp_table
from run import HERE, ROOT, compile_program

getcontext().prec = 100
LIMIT = 2.0
TWO_ARGS = ("atan2", "hypot")
NAN, INF = float("nan"), float("inf")


# ---- Reference values ---------------------------------------------------------

def series_sin(r):
    term = total = r
    k = 1
    while True:
        term *= -r * r / ((2 * k) * (2 * k + 1))
        if total + term == total:
            return total
        total += term
        k += 1


def series_cos(r):
    term = total = Decimal(1)
    k = 1
    while True:
        term *= -r * r / ((2 * k - 1) * (2 * k))
        if total + term == total:
            return total
        total += term
        k += 1


def series_atan(t):
    """For |t| <= 1: halve the angle until the series is quick."""
    halvings = 0
    while abs(t) > Decimal("0.05"):
        t = t / (1 + (1 + t * t).sqrt())
        halvings += 1
    total = power = t
    n = 1
    while True:
        power *= -t * t
        n += 2
        if total + power / n == total:
            return total * 2 ** halvings
        total += power / n


PI = 16 * series_atan(Decimal(1) / 5) - 4 * series_atan(Decimal(1) / 239)  # Machin
HALF_PI = PI / 2


def reduce(x):
    """x = n pi/2 + r with |r| <= pi/4."""
    d = Decimal(x)
    n = int((d / HALF_PI).to_integral_value())
    return n, d - n * HALF_PI


def ref_sin(x):
    n, r = reduce(x)
    return (series_sin, series_cos)[n % 2](r) * (1 if n % 4 < 2 else -1)


def ref_cos(x):
    n, r = reduce(x)
    return (series_cos, series_sin)[n % 2](r) * (1 if n % 4 in (0, 3) else -1)


def ref_tan(x):
    n, r = reduce(x)
    if n % 2:
        return -series_cos(r) / series_sin(r)
    return series_sin(r) / series_cos(r)


def ref_atan2(y, x):
    """Finite arguments, not both zero."""
    dy, dx = Decimal(y), Decimal(x)
    sign = -1 if math.copysign(1.0, y) < 0 else 1
    if abs(dy) <= abs(dx):
        a = series_atan(dy / dx)
        return a if dx > 0 else a + sign * PI
    return sign * HALF_PI - series_atan(dx / dy)


REFERENCE = {
    "sin": ref_sin,
    "cos": ref_cos,
    "tan": ref_tan,
    "exp": lambda x: Decimal(x).exp(),
    "log": lambda x: Decimal(x).ln(),
    "atan2": ref_atan2,
    "hypot": lambda x, y: (Decimal(x) ** 2 + Decimal(y) ** 2).sqrt(),
}


def ulp_error(got, true):
    rounded = float(true)
    if math.isinf(rounded):
        return 0.0 if got == rounded else INF
    if true == 0:
        return 0.0 if got == 0.0 else INF
    if not math.isfinite(got):
        return INF
    spacing = math.ulp(rounded)
    # Just below a power of two the doubles are twice as close.
    if math.frexp(rounded)[0] in (0.5, -0.5) and abs(true) < abs(Decimal(rounded)) \
            and abs(rounded) > sys.float_info.min:
        spacing /= 2
    return float(abs(Decimal(got) - true) / Decimal(spacing))


# ---- Points to check ----------------------------------------------------------

def any_size(rng, low, high, signed=True):
    value = math.ldexp(1.0 + rng.random(), rng.randint(low, high))
    return -value if signed and rng.random() < 0.5 else value


def around(value, steps=2):
    """value and its neighbours."""
    result = [value]
    for direction in (INF, -INF):
        x = value
        for _ in range(steps):
            x = math.nextafter(x, direction)
            result.append(x)
    return result


def worst_multiples(count):
    """The doubles up to 1e5 that lie closest to a multiple of pi/2, relative to
    their size: where argument reduction is hardest."""
    scored = []
    for k in range(1, int(1e5 / float(HALF_PI)) + 1):
        true = k * HALF_PI
        near = float(true)
        scored.append((abs(Decimal(near) - true) / true, near))
    scored.sort()
    return [x for _, x in scored[:count]]


def trig_points(rng, n, hard):
    points = [rng.uniform(-math.pi, math.pi) for _ in range(n // 4)]
    points += [rng.uniform(-10, 10) for _ in range(n // 8)]
    points += [rng.uniform(-1e5, 1e5) for _ in range(n // 4)]
    points += [any_size(rng, -1074, 15) for _ in range(n // 8)]
    points += [x * rng.choice((1, -1)) for x in hard]
    for k in range(1, 33):
        points += around(k * math.pi / 4)
    for edge in (0.6744, math.pi / 4, 2.0 ** -27, 2.0 ** -28, 1e5):
        points += around(edge) + around(-edge)
    return [(x,) for x in points if abs(x) <= 1e5]


def exp_points(rng, n):
    points = [rng.uniform(-1, 1) for _ in range(n // 4)]
    points += [rng.uniform(-40, 40) for _ in range(n // 4)]
    points += [rng.uniform(-708, 709.78) for _ in range(n // 4)]
    points += [rng.uniform(-745.13, -708.39) for _ in range(n // 8)]  # subnormal results
    points += [any_size(rng, -60, -1) for _ in range(n // 8)]
    for _ in range(n // 32):  # where pm::exp changes table entry, and half way
        k = rng.randint(-137500, 131000)
        points += around(k * math.log(2) / 128, 1) + around((k + 0.5) * math.log(2) / 128, 1)
    for edge in (640.0, -640.0, 709.782712893384, -708.3964185322641, -745.1332191019411):
        points += around(edge)
    return [(x,) for x in points]


def log_points(rng, n):
    points = [any_size(rng, -1074, 1022, False) for _ in range(n // 4)]
    points += [rng.uniform(0.5, 2) for _ in range(n // 4)]
    points += [1 + rng.randint(1, 1 << 30) * 2.0 ** -52 for _ in range(n // 8)]
    points += [1 - rng.randint(1, 1 << 30) * 2.0 ** -53 for _ in range(n // 8)]
    points += [1 + rng.uniform(-1e-3, 1e-3) for _ in range(n // 8)]
    points += [rng.randint(1, 1 << 40) * 5e-324 for _ in range(n // 8)]
    for edge in (1.0, math.sqrt(2) / 2, math.sqrt(2), 2.0 ** -1022, 1024.0, sys.float_info.max):
        points += around(edge, 4)
    return [(x,) for x in points if 0 < x < INF]


def atan2_points(rng, n):
    points = [(rng.uniform(-100, 100), rng.uniform(-100, 100)) for _ in range(n // 4)]
    points += [(any_size(rng, -1074, 1022), any_size(rng, -1074, 1022)) for _ in range(n // 8)]
    for _ in range(n // 4):  # the places where atan changes method, all quadrants
        x = any_size(rng, -20, 20)
        ratio = rng.choice((7 / 16, 11 / 16, 1.0, 19 / 16, 39 / 16)) * rng.choice((1, -1))
        points.append((x * ratio * (1 + rng.uniform(-1e-9, 1e-9)), x))
    for _ in range(n // 8):  # very steep and very flat
        x = any_size(rng, -500, 500)
        y = x * any_size(rng, 55, 66) if rng.random() < 0.5 else x / any_size(rng, 55, 66)
        points.append((y, x))
    for _ in range(n // 4):  # near the x and y axes
        big = any_size(rng, -10, 10)
        small = big * any_size(rng, -40, -1)
        points.append((small, big) if rng.random() < 0.5 else (big, small))
    return points


def hypot_points(rng, n):
    points = [(rng.uniform(-100, 100), rng.uniform(-100, 100)) for _ in range(n // 4)]
    for low, high in ((-1074, -1000), (-520, -440), (480, 520), (1000, 1022), (-1, 1)):
        for _ in range(n // 8):
            x = any_size(rng, low, high)
            y = x * any_size(rng, -30, 0)
            points.append((x, y))
    points += [(any_size(rng, -1074, 1022), any_size(rng, -1074, 1022)) for _ in range(n // 8)]
    points += [(a * 5e-324, b * 5e-324) for a in range(1, 12) for b in range(1, 12)]
    return points


SPECIAL = [
    ("sin", (0.0,), 0.0), ("sin", (-0.0,), -0.0), ("sin", (INF,), NAN), ("sin", (-INF,), NAN),
    ("sin", (NAN,), NAN), ("cos", (0.0,), 1.0), ("cos", (-0.0,), 1.0), ("cos", (INF,), NAN),
    ("cos", (NAN,), NAN), ("tan", (0.0,), 0.0), ("tan", (-0.0,), -0.0), ("tan", (INF,), NAN),
    ("tan", (NAN,), NAN), ("exp", (0.0,), 1.0), ("exp", (-0.0,), 1.0), ("exp", (INF,), INF),
    ("exp", (-INF,), 0.0), ("exp", (NAN,), NAN), ("exp", (1000.0,), INF),
    ("exp", (-1000.0,), 0.0), ("log", (0.0,), -INF), ("log", (-0.0,), -INF),
    ("log", (1.0,), 0.0), ("log", (-1.0,), NAN), ("log", (INF,), INF), ("log", (-INF,), NAN),
    ("log", (NAN,), NAN),
    ("atan2", (0.0, 1.0), 0.0), ("atan2", (-0.0, 1.0), -0.0),
    ("atan2", (0.0, -1.0), math.pi), ("atan2", (-0.0, -1.0), -math.pi),
    ("atan2", (0.0, 0.0), 0.0), ("atan2", (-0.0, 0.0), -0.0),
    ("atan2", (0.0, -0.0), math.pi), ("atan2", (-0.0, -0.0), -math.pi),
    ("atan2", (1.0, 0.0), math.pi / 2), ("atan2", (-1.0, 0.0), -math.pi / 2),
    ("atan2", (1.0, -0.0), math.pi / 2), ("atan2", (-1.0, -0.0), -math.pi / 2),
    ("atan2", (INF, INF), math.pi / 4), ("atan2", (-INF, INF), -math.pi / 4),
    ("atan2", (INF, -INF), 3 * math.pi / 4), ("atan2", (-INF, -INF), -3 * math.pi / 4),
    ("atan2", (1.0, INF), 0.0), ("atan2", (-1.0, INF), -0.0),
    ("atan2", (1.0, -INF), math.pi), ("atan2", (-1.0, -INF), -math.pi),
    ("atan2", (INF, 1.0), math.pi / 2), ("atan2", (-INF, 1.0), -math.pi / 2),
    ("atan2", (NAN, 1.0), NAN), ("atan2", (1.0, NAN), NAN),
    ("hypot", (0.0, 0.0), 0.0), ("hypot", (-0.0, -0.0), 0.0), ("hypot", (3.0, -4.0), 5.0),
    ("hypot", (INF, NAN), INF), ("hypot", (NAN, -INF), INF), ("hypot", (NAN, 1.0), NAN),
    ("hypot", (1.0, NAN), NAN), ("hypot", (5e-324, 0.0), 5e-324),
    ("hypot", (sys.float_info.max, sys.float_info.max), INF),
]


# ---- Running ------------------------------------------------------------------

def same(a, b):
    """The same double, zero signs included; any NaN equals any NaN."""
    if math.isnan(a) or math.isnan(b):
        return math.isnan(a) and math.isnan(b)
    return a == b and math.copysign(1.0, a) == math.copysign(1.0, b)


def evaluate(program, calls):
    """pm's results for a list of (name, arguments), as hex floats both ways."""
    text = "".join("%s %s\n" % (name, " ".join(a.hex() for a in args)) for name, args in calls)
    done = subprocess.run([str(program), "eval"], input=text, capture_output=True, text=True,
                          check=True)
    lines = done.stdout.split("\n")[:-1]
    if len(lines) != len(calls):
        sys.exit("eval gave %d results for %d calls" % (len(lines), len(calls)))
    results = []
    for (name, args), line in zip(calls, lines):
        a, b, value = (float.fromhex(word) for word in line.split())
        # The program echoes what it read: a check on the way there and back.
        if not all(same(x, y) for x, y in zip(args, (a, b))):
            sys.exit("%s%r arrived as %r" % (name, args, (a, b)))
        results.append(value)
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--cxx", default="g++", help="C++ compiler (default: g++)")
    parser.add_argument("--points", type=int, default=8000,
                        help="about how many points per function (default and minimum: 8000)")
    args = parser.parse_args()
    if args.points < 8000:  # below this some functions would fall short of 2000
        parser.error("--points must be 8000 or more")

    program = compile_program(args.cxx, "fingerprint_accuracy", [HERE / "fingerprint.cpp"],
                              [HERE])
    rng = random.Random(20261221)
    n = args.points
    hard = worst_multiples(n // 8)
    points = {name: trig_points(rng, n, hard) for name in ("sin", "cos", "tan")}
    points.update(exp=exp_points(rng, n), log=log_points(rng, n),
                  atan2=atan2_points(rng, n), hypot=hypot_points(rng, n))

    failed = False
    print("%-6s %7s %10s  %s" % ("", "points", "max ulp", "worst at"))
    for name, list_ in points.items():
        got = evaluate(program, [(name, p) for p in list_])
        worst, where = 0.0, list_[0]
        for p, value in zip(list_, got):
            error = ulp_error(value, REFERENCE[name](*p))
            if error > worst:
                worst, where = error, p
        bad = worst > LIMIT or len(list_) < 2000
        failed = failed or bad
        print("%-6s %7d %10.4f  %s%s" % (name, len(list_), worst,
                                         ", ".join(x.hex() for x in where),
                                         "  FAIL" if bad else ""), flush=True)

    got = evaluate(program, [(name, p) for name, p, _ in SPECIAL])
    wrong = [(name, p, want, value) for (name, p, want), value in zip(SPECIAL, got)
             if not same(value, want)]
    for name, p, want, value in wrong:
        print("FAIL special: %s%r gave %r, C99 says %r" % (name, p, value, want))
    print("special values: %d checked, %d wrong" % (len(SPECIAL), len(wrong)))
    try:  # pm::exp's table against a fresh computation
        sys.argv = ["exp_table.py", "--check", str(ROOT / "core" / "src" / "pmath.h")]
        exp_table.main()
    except SystemExit as bad_table:
        print("FAIL", bad_table)
        failed = True
    if failed or wrong:
        sys.exit(1)
    print("all within %g ulp" % LIMIT)


if __name__ == "__main__":
    main()
