"""Checks the certificate of the stage A shield (docs/shield.md).

All arithmetic is exact (fractions). Nothing of ours is imported, and nothing in the
certificate is believed except the parameters: every condition is recomputed here.
Exit code 0: accepted. 1: rejected, with the lemma and the reason.
The claim. A shielded drone's body never touches a wall, nor another shielded drone.
The engine rule (model 2, velocity drone, motor at full strength), per tick of h s:
    a  = (t - v)/tau + (v - w) d      cut to length A        (t command, w wind)
    v' = v + (a - (v - w) d) h        cut to airspeed V
    x' = x + v' h
While neither cut acts this is  v' = rho v + (1 - rho) t,  rho = 1 - h/tau,  and the
wind is gone from it. Reality adds e to v' (|e| <= eta = D h + eps: another push D,
rounding eps) and at most eps to x'. All lengths are Euclidean.
The shield flies a "nominal" copy (xbar, vbar) without e, with the commands it really
sent. With c = tau - h and X = (x - xbar) + c (v - vbar):
Lemma 1. v - vbar obeys u' = rho u + e, so from rest |v - vbar| <= Z for ever if
         Z >= eta/(1 - rho) = eta tau/h.
Lemma 2. A command is clean if neither cut can act. Then Lemma 1 holds for it.
Lemma 3. X' = X + tau e + (rounding of x), so |X| grows by at most grow a tick, and
         |x - xbar| <= |X| + c |v - vbar| <= |X| + lag  with lag >= c Z.
Lemma 4. Holding at xs with command -q (reading - xs) keeps x within disc of xs for ever.
Lemma 5. A new plan from a fresh reading starts with |X| <= E + lag. A plan may only
         start with |X| <= X0, and X0 is small enough for Lemma 4 at the end of it.
Braking. From any speed up to S the plan reaches the holding speed within N ticks.
Theorem. A plan's space is each nominal place widened by its radius and the body, and
the hold disc. By induction over control steps each drone is in the space of the plan
in hand: that plan can always be flown on (its commands are clean, Lemmas 2 and 4),
and a new one replaces it only if its space is free of walls and of all other spaces
in the book. That test and the book are the shield's (space.py), not proven here.
"""

import json
import sys
from fractions import Fraction

FORMAT = "aeroweave-shield-certificate-2"
GIVEN = ("h", "tau", "d", "A", "V", "n", "W", "E", "E_axis", "Ev", "Ev_axis", "D",
         "eps", "slack")
CHOSEN = ("Z", "lag", "grow", "S", "b", "q", "u", "R", "disc", "X0", "N")
NAMES = GIVEN + CHOSEN
SECTIONS = ("Numbers", "Lemma 1", "Lemma 2", "Lemma 3", "Lemma 4", "Lemma 5", "Braking")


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
        if out[name] <= 0:
            raise ValueError(f"{name} must be positive")
    for name in ("n", "N"):
        if out[name].denominator != 1 or out[name] > 100000:
            raise ValueError(f"{name} must be a whole number, at most 100000")
    return out


def need(bad, holds, text):
    if not holds:
        bad.append(text)


def numbers_section(p, bad):
    """E and Ev are Euclidean. They must cover the errors "per axis" they stand for:
    E^2 >= 2 E_axis^2 is E >= sqrt2 E_axis without ever taking a square root."""
    for name in ("E", "Ev"):
        need(bad, p[name] ** 2 >= 2 * p[name + "_axis"] ** 2,
             f"{name} is below sqrt2 times {name}_axis")


def lemma1(p, bad):
    """u' = rho u + e with 0 <= rho < 1: |u| <= Z gives |u'| <= rho Z + eta <= Z
    exactly when Z (1 - rho) >= eta. The drone starts at rest: u = 0."""
    h, tau = p["h"], p["tau"]
    need(bad, h <= tau, "h > tau: rho < 0, the tick overshoots the command")
    need(bad, p["Z"] * h >= (p["D"] * h + p["eps"]) * tau, "Z is below eta tau / h")


def lemma2(p, bad):
    """Clean. Nominal speed vbar, |vbar| <= S, command |t| <= S. The true speed is
    vbar + u with |u| <= Z, and |w| <= W. The demand is
        (t - vbar)/tau + vbar d  - u (1/tau - d) - w d,
    no longer than |(t - vbar)/tau + vbar d| + Z (1/tau - d) + W d.   (*)
    The first term is the length of something affine in vbar, and vbar moves on the
    segment from its start towards t, so its largest value is at one of those ends.
    The shield makes every new command satisfy (*) <= A at the start; at vbar = t
    it is |t| d <= S d, checked here. The airspeed: |vbar'| <= S (a mean of vbar
    and t), so |v' - w| <= S + Z + W <= V, and |t| <= S <= V.

    Braking commands, s = |vbar|: t = vbar - tau b vbar/s while s > tau b, else 0.
    Their length is below S. At the start of the step the first term is
        |b - s d|   for tau b <= s <= S   (affine in s: worst at an end),
        s (1/tau - d)  for s < tau b      (worst at s = tau b),
    and at the end (vbar = t) it is |t| d <= S d."""
    h, tau, d, A, W, Z = (p[k] for k in ("h", "tau", "d", "A", "W", "Z"))
    S, b = p["S"], p["b"]
    need(bad, d * tau <= 1, "d > 1/tau")
    need(bad, S + Z + W <= p["V"], "S + Z + W > V: the airspeed cut can act")
    extra = Z * (1 / tau - d) + W * d
    worst = max(abs(b - tau * b * d), abs(b - S * d), tau * b * (1 / tau - d), S * d)
    need(bad, worst + extra <= A,
         f"braking: demand {float(worst + extra):.6f} > A = {float(A)}: the motor limit acts")


def lemma3(p, bad):
    """dv = v - vbar, dx = x - xbar. One tick: dv' = rho dv + e, dx' = dx + h dv' + f
    with |f| <= eps. Then dx' + c dv' = dx + (h + c) dv' + f = dx + tau dv' + f
    = dx + tau rho dv + tau e + f, and tau rho = tau - h = c. So X' = X + tau e + f,
    |X' - X| <= tau eta + eps. (The spec leaves f out; it is counted here.)"""
    c = p["tau"] - p["h"]
    need(bad, c >= 0, "h > tau")
    need(bad, p["lag"] >= c * p["Z"], "lag is below c Z")
    eta = p["D"] * p["h"] + p["eps"]
    need(bad, p["grow"] >= p["tau"] * eta + p["eps"], "grow is below tau eta + eps")


def lemma4(p, bad):
    """Holding. Y = x + c v, so Y' = Y + h t + tau e + f: over j <= n ticks of one
    command, Y_j = Y + j h t + (at most j grow). The command is
    t = -q (xm - xs) with |xm - x| <= E, and x = Y - c v, so
        Y_j - xs = (1 - q j h)(Y - xs) + q j h (c v - (xm - x)) + (at most j grow).
    If |Y - xs| <= R, |v| <= vh = u + Z and q n h <= 1, this is at most
    (1 - q j h) R + q j h (c vh + E) + j grow <= R  by the first condition: R is kept.
    |t| <= q (|x - xs| + E) <= q (R + c vh + E) <= u, so |vbar| stays <= u (a mean of
    vbar and t) and |v| <= vh. So |x - xs| <= |Y - xs| + c |v| <= disc for ever.
    Clean: |(t - vbar)/tau + vbar d| <= u/tau + u (1/tau - d)."""
    h, tau, d, A, n, E, Z = (p[k] for k in ("h", "tau", "d", "A", "n", "E", "Z"))
    q, u, R, c = p["q"], p["u"], p["R"], tau - h
    vh = u + Z
    need(bad, q * n * h <= 1, "q n h > 1: holding overshoots")
    need(bad, R >= E + c * vh + p["grow"] / (q * h), "R is below E + c vh + grow/(q h)")
    need(bad, u >= q * (R + c * vh + E), "u is below the largest holding command")
    need(bad, p["disc"] >= R + c * vh, "disc is below R + c vh")
    need(bad, u <= p["S"], "u > S")
    demand = u / tau + u * (1 / tau - d) + Z * (1 / tau - d) + p["W"] * d
    need(bad, demand <= A, "holding: the motor limit can act")


def lemma5(p, bad):
    """A new plan from a fresh reading xm has xbar = xm, |x - xm| <= E and
    |v - vbar| <= Z (vbar is carried on), so |X| <= E + c Z <= E + lag <= X0. A plan
    from the nominal place keeps its |X| bound; the shield refuses it above X0.
    Any plan has at most N ticks until it holds, so there |X| <= X0 + N grow, and
    |Y - xs| = |X| for xs = xbar + c vbar. slack covers the shield's own floats."""
    need(bad, p["X0"] >= p["E"] + p["lag"], "X0 is below E + lag: no new plan can start")
    need(bad, p["X0"] + p["N"] * p["grow"] + p["slack"] <= p["R"],
         "X0 + N grow + slack > R: a long plan can end outside the hold")


def braking(p, bad):
    """The nominal speed stays on one line. One control step (n ticks) from speed s
    with a braking command t of length s - tau b leaves |vbar| = that length plus
    tau b rho^n: it falls by tau b (1 - rho^n). Once s <= tau b the command is 0 and
    s is multiplied by rho^n, until s <= u - slack and holding starts. From speed S,
    with one step of any clean command first, all of it must take at most N ticks.
    (While the command is 0, xbar + c vbar does not change: that point is xs.)"""
    tau, b, n, S, u = p["tau"], p["b"], int(p["n"]), p["S"], p["u"] - p["slack"]
    if not 0 < p["h"] <= tau or u <= 0:
        bad.append("no braking to count")
        return
    kept = (1 - p["h"] / tau) ** n
    fall = tau * b * (1 - kept)
    if fall <= 0:
        bad.append("braking does not slow the drone")
        return
    steps = 1 + max(0, -((tau * b - S) // fall))       # the first step, then ceil
    speed = tau * b
    while speed > u:
        speed *= kept
        steps += 1
        if steps * n > p["N"]:
            break
    need(bad, steps * n <= p["N"], f"a stop can take more than N = {p['N']} ticks")


CHECKS = (numbers_section, lemma1, lemma2, lemma3, lemma4, lemma5, braking)


def check(certificate):
    """{section: [reasons it fails]}. All lists empty means the certificate holds."""
    out = {name: [] for name in SECTIONS}
    try:
        p = load(certificate)
    except ValueError as e:
        out["Numbers"].append(str(e))
        for name in SECTIONS[1:]:
            out[name].append("not checked: the numbers are unusable")
        return out
    for name, section in zip(SECTIONS, CHECKS):
        section(p, out[name])
    return out


def theorem(p):
    f = {name: float(value) for name, value in p.items()}
    return f"""
Theorem. A shielded drone's body never touches a wall or another shielded drone.
Speeds up to {f['S']} m/s in any direction, braking at {f['b']} m/s^2, hold disc {f['disc']} m.
Assumptions:
- the engine rule of a model-2 velocity drone: tick {f['h']} s, response time {f['tau']} s,
  drag {f['d']}, max_accel {f['A']}, max_speed {f['V']}, {p['n']} ticks per control step;
- motor at full strength, no faults; wind of length <= {f['W']} m/s, free to jump every tick;
- position reading within {f['E']} m of the truth, fresh at every control step;
- any other push at most {f['D']} m/s^2; each tick within {f['eps']} of exact arithmetic;
  the drone starts at rest, with room for its first hold;
- all drones are shielded and share one book, one request at a time;
  the shield's own floating-point error stays below {f['slack']}, and its space test is right.
(The speed reading, error up to {f['Ev']} m/s, is only used to raise an alarm.)"""


def main(argv):
    if len(argv) > 1:
        print("usage: checker.py [certificate2.json]   (exit 0 accepted, 1 rejected)")
        return 1
    path = argv[0] if argv else __file__[:-len("checker.py")] + "certificate2.json"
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
