"""Checks the certificate of the fence shield (docs/how-it-was-checked.md).

All arithmetic is exact (fractions). Nothing of ours is imported, and nothing in the
certificate is believed except the parameters: every derived value is made here.

One side is checked, "x <= L" with speed v towards it. The other three are the same
with x and v negated or swapped for y: the engine rule and the box are symmetric.

Words used below, per axis:
  h tick, tau response time, d drag, A max acceleration, V max airspeed
  n ticks per control step, t command, w wind, v velocity, x position
  W wind bound, E position error bound, Ev velocity error bound
  eps  how far one real tick may be from exact arithmetic, on v and on x
  B    command and speed box, b braking demand, R(v) = alpha v^2 + beta v (v > 0)
"""

import json
import sys
from fractions import Fraction

FORMAT = "aeroweave-fence-certificate-1"
NAMES = ("h", "tau", "d", "A", "V", "n", "W", "E", "Ev", "eps", "sqrt2", "b", "B",
         "alpha", "beta", "slack", "min_width")
SECTIONS = ("Numbers", "Lemma 1", "Lemma 2", "Lemma 3", "Shield step")


def number(text):
    """A "p/q" or "p" string as an exact fraction. Anything else is refused."""
    if not isinstance(text, str):
        raise ValueError(f"not a string: {text!r}")
    top, slash, bottom = text.partition("/")
    return Fraction(int(top), int(bottom) if slash else 1)


def load(certificate):
    """The parameters of a certificate, as fractions."""
    if not isinstance(certificate, dict) or certificate.get("format") != FORMAT:
        raise ValueError(f'"format" must be {FORMAT!r}')
    numbers = certificate.get("numbers")
    if not isinstance(numbers, dict) or set(numbers) != set(NAMES):
        raise ValueError(f'"numbers" must hold exactly: {", ".join(NAMES)}')
    out = {}
    for name in NAMES:
        try:
            out[name] = number(numbers[name])
        except (ValueError, ZeroDivisionError) as e:
            raise ValueError(f"{name}: bad number {numbers[name]!r} ({e})") from None
    return out


def worst_of_quadratic(a2, a1, a0, lo, hi):
    """(largest value, where) of a2 x^2 + a1 x + a0 on [lo, hi], exactly.

    A quadratic takes its largest value at an end, or at its vertex when it opens
    downwards (a2 < 0) and the vertex lies inside."""
    places = [lo, hi]
    if a2 < 0:
        vertex = -a1 / (2 * a2)
        if lo < vertex < hi:
            places.append(vertex)
    return max(((a2 * x + a1) * x + a0, x) for x in places)


def lemma1(p, bad):
    """Speed box. One tick is  v' = m0 v + m1 t + m2 w  with  m1 = s h/tau,
    m2 = (1-s) d h,  m0 = 1 - m1 - m2  and 0 <= s <= 1. With h/tau <= 1 and d h <= 1
    all three are >= 0, so v' is a weighted mean. With rounding, m0 <= 1 - q where
    q = min(h/tau, d h), so |v| <= B + eps/q = top stays true for ever:
    (1-q) top + q B + eps = top. Then |v - w| <= sqrt2 top + W, so the airspeed cut
    (and, as |t| <= sqrt2 B, the command cut) never acts. Returns top."""
    h, tau, d = p["h"], p["tau"], p["d"]
    if h / tau > 1:
        bad.append("h/tau > 1: the tick overshoots the command")
    if d * h > 1:
        bad.append("d h > 1: drag overshoots")
    if p["sqrt2"] ** 2 < 2:
        bad.append("sqrt2 is below the square root of 2")
    if p["W"] > p["B"]:
        bad.append("wind W is larger than the box B")
    top = p["B"] + p["eps"] / min(h / tau, d * h)
    if p["sqrt2"] * top + p["W"] > p["V"]:
        bad.append(f"sqrt2 B + W = {float(p['sqrt2'] * top + p['W']):.6f} > V = "
                   f"{float(p['V'])}: the airspeed cut can act")
    return top


def lemma2(p, top, bad):
    """Braking is exact. A braking command (towards the upper side) is
    t = min(vm, max(vm - tau b, -Ev)) cut to the box, from a reading |vm - v| <= Ev.
    So t lies in [vm - tau b, vm] and |t - v| <= tau b + Ev before the cut, which
    adds at most top - B; an axis that holds its speed has less. Within the step,
    rounding adds at most n eps. So |D| <= A, s = 1, drag and wind cancel, the tick
    is v' = rho v + (1 - rho) t with rho = 1 - h/tau, and v_k = t + (v - t) rho^k."""
    c = p["tau"] * p["b"] - p["Ev"]
    if c <= 0:
        bad.append("c = tau b - Ev <= 0: the speed error hides the braking")
    if p["Ev"] >= p["B"]:
        bad.append("Ev >= B: the braking command does not fit the box")
    apart = p["b"] + (p["Ev"] + (top - p["B"]) + p["n"] * p["eps"]) / p["tau"]
    needed = p["sqrt2"] * apart + p["V"] * p["d"]
    if needed > p["A"]:
        bad.append(f"sqrt2 (b + Ev/tau) + V d = {float(needed):.6f} > A = "
                   f"{float(p['A'])}: the motor limit can act while braking")


def lemma3(p, top, bad):
    """The reserve. While braking, t <= max(vm - tau b, -Ev) <= max(v - c, -Ev) = T(v)
    (the cut to the box keeps this, as -B <= -Ev), so after k ticks
    v_k <= rho^k v + (1 - rho^k) T + k eps,  and the position has moved at most
    S_k = h (v_1 + ... + v_k) + k eps. For every v in [0, top]:
      (a) S_k <= R(v) for k = 1..n,        so x stays <= L inside the step;
      (b) S_n + R(v_n) <= R(v) if v_n >= 0, so x + R(v) <= L holds again after it.
    (R never falls as v grows, so the bound on v_n may stand in for v_n.)
    For v < 0, T = -Ev or v - c, so every v_j <= -min(c, Ev)(1 - rho) + j eps: the
    drone must move inwards, and then x stays <= L and R(v_n) = 0."""
    h, n, eps, Ev = p["h"], int(p["n"]), p["eps"], p["Ev"]
    alpha, beta = p["alpha"], p["beta"]
    if alpha < 0 or beta < 0:
        bad.append("alpha and beta must be >= 0")
        return
    rho = 1 - h / p["tau"]
    c = p["tau"] * p["b"] - Ev
    if min(c, Ev) * (1 - rho) * h < eps * (1 + n * h):
        bad.append("v < 0: rounding (eps) is larger than the margin min(c, Ev)(1-rho)h")

    # T(v) = slope v + shift on each piece of [0, top].
    split = c - Ev
    pieces = [(Fraction(0), min(split, top), 0, -Ev)] if split > 0 else []
    if split < top:
        pieces.append((max(split, Fraction(0)), top, 1, -c))

    for lo, hi, slope, shift in pieces:
        s1, s0 = Fraction(0), Fraction(0)  # S_k(v) = s1 v + s0
        for k in range(1, n + 1):
            keep = rho ** k
            v1 = keep + (1 - keep) * slope  # v_k = v1 v + v0
            v0 = (1 - keep) * shift + k * eps
            s1 += h * v1
            s0 += h * v0 + eps
            value, at = worst_of_quadratic(-alpha, s1 - beta, s0, lo, hi)
            if value > 0:
                bad.append(f"(a) k = {k}: S_k exceeds R by {float(value):.3g} m at "
                           f"v = {float(at):.3f}")
                return
        # Here k = n: v1, v0, s1, s0 are those of the whole step.
        if v1 <= 0:
            bad.append("v_n does not grow with v")
            return
        start = max(lo, -v0 / v1)  # where v_n >= 0
        if start > hi:
            continue
        value, at = worst_of_quadratic(
            alpha * (v1 * v1 - 1),
            s1 + 2 * alpha * v1 * v0 + beta * (v1 - 1),
            s0 + alpha * v0 * v0 + beta * v0,
            start, hi)
        if value > 0:
            bad.append(f"(b) S_n + R(v_n) exceeds R(v) by {float(value):.3g} m at "
                       f"v = {float(at):.3f}")
            return


def shield_step(p, top, bad):
    """The shield calls a side safe if
      xm + E + sum of max(u_k, 0) h + n eps + R(max(u_n, 0)) + slack <= L,
    u_k = min(vm + Ev + k (g + eps), top), g = (A + V d) h. One tick changes v by
    at most g (the motor gives at most A, drag at most V d), so v_k <= u_k and then
    x_k <= L and x_n + R(v_n) <= L whatever the command is. An unsafe side brakes
    (Lemmas 2 and 3) while the other axis holds its measured speed. That needs
    opposite sides never both unsafe: the fence is at least twice the largest
    reach of the test."""
    reserve = p["alpha"] * top * top + p["beta"] * top
    reach = p["E"] + p["n"] * p["h"] * top + p["n"] * p["eps"] + reserve + p["slack"]
    if p["min_width"] < 2 * reach:
        bad.append(f"min_width {float(p['min_width']):.3f} m < {float(2 * reach):.3f} m: "
                   "opposite sides could both be unsafe")


def check(certificate):
    """{section: [reasons it fails]}. All lists empty means the certificate holds."""
    out = {name: [] for name in SECTIONS}
    try:
        p = load(certificate)
        for name in NAMES:
            if name not in ("alpha", "beta") and p[name] <= 0:
                raise ValueError(f"{name} must be positive")
        if p["n"].denominator != 1 or p["n"] > 1000:
            raise ValueError("n must be a whole number of ticks, at most 1000")
    except ValueError as e:
        out["Numbers"].append(str(e))
        for name in SECTIONS[1:]:
            out[name].append("not checked: the numbers are unusable")
        return out
    top = lemma1(p, out["Lemma 1"])
    lemma2(p, top, out["Lemma 2"])
    lemma3(p, top, out["Lemma 3"])
    shield_step(p, top, out["Shield step"])
    return out


def theorem(p):
    """By induction over control steps. At the start v = 0 and x <= L, so
    x + R(v) <= L. A side the test calls safe holds after the step (Shield step). A
    side it calls unsafe brakes, and x + S_k(v) <= x + R(v) <= L at every tick, and
    x + S_n(v) + R(v_n) <= x + R(v) <= L after it (Lemma 3)."""
    f = {name: float(value) for name, value in p.items()}
    return f"""
Theorem. For every run, x + R(v) <= L at every control step on all four sides of the
fence, so the drone's centre is inside the fence at every tick, whatever the
controller asks. R(v) = {f['alpha']:.6f} v^2 + {f['beta']:.6f} v for v > 0, speed box
{f['B']} m/s per axis, fence at least {f['min_width']} m wide and high.
Assumptions:
- the engine rule of a model-2 velocity drone: tick {f['h']} s, response time
  {f['tau']} s, drag {f['d']}, max_accel {f['A']}, max_speed {f['V']}, {p['n']} ticks per step;
- motor at full strength, no faults, no other forces or contacts;
- wind of length <= {f['W']} m/s, free to change at every tick;
- position error <= {f['E']} m and velocity error <= {f['Ev']} m/s per axis, both
  readings fresh at every control step;
- the drone starts at rest inside the fence;
- each real tick is within {f['eps']} of exact arithmetic on v and x, and the
  shield's own floating-point error stays below {f['slack']} m."""


def main(argv):
    if len(argv) > 1 or argv[:1] in (["-h"], ["--help"]):
        print("usage: checker.py [certificate.json]   (exit 0 accepted, 1 rejected)")
        return 0 if argv[:1] in (["-h"], ["--help"]) else 1
    path = argv[0] if argv else __file__[:-len("checker.py")] + "certificate.json"
    try:
        with open(path, encoding="utf-8") as f:
            certificate = json.load(f)
    except (OSError, ValueError) as e:
        print(f"Numbers     FAILED  cannot read {path}: {e}")
        return 1
    results = check(certificate)
    for name in SECTIONS:
        print(f"{name:<12}" + ("ok" if not results[name]
                               else "FAILED  " + "; ".join(results[name])))
    if any(results.values()):
        print("Theorem     FAILED  the certificate is rejected")
        return 1
    print(theorem(load(certificate)))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
