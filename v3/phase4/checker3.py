"""Checks the certificate of the stage B shield (docs/shield.md).

All arithmetic is exact (fractions). Nothing of ours is imported, and nothing in the
certificate is believed except the parameters: every condition is recomputed here.
Exit code 0: accepted. 1: rejected, with the section and the reason.

The engine rule (model 3, velocity drone), per tick of h s, w level, |w| <= W:
    fw = (t - v)/tau + (v - w) d + g      s = su if |fw| > |f| else sd
    |f'| = |f| + s (|fw| - |f|)           f'/|f'| = unit((1-k) f/|f| + k fw/|fw|)
    v' = v + (f' - g - (v - w) d) h       x' = x + v' h
while no limit acts. A small error (dv, df) at thrust f is measured as (dv, y), y = the
part of df along f plus g/|f| times the part across, in the norm P x I3, P = [[p,r],[r,1]].
The shield flies a nominal copy (w = 0) with the commands it really sent; Z bounds the
distance of the truth from it, and X = dx + c dv + (1-k) G df (level parts, truth minus
nominal; c = tau - h, G = tau h / k) bounds the place.
"""

import json
import sys
from fractions import Fraction

FORMAT = "aeroweave-shield-certificate-3"
NUMBERS = ("h", "tau", "d", "g", "tau_up", "tau_down", "tilt_tau", "A", "V", "max_tilt",
           "thrust_ratio", "n", "W", "E", "E_axis", "Ev", "Ev_axis", "eps", "slack",
           "round_x", "su", "sd", "k", "share_error", "p", "r")
LEVEL = ("sine", "th", "lo", "hi", "ratio", "cells", "q", "kick", "cf", "cw", "round")
HOLD = ("gain", "sigma", "rho", "BX", "S", "u", "Zlim", "Zr", "Zb", "speed", "size", "tilt",
        "disc")
SECTIONS = ("Numbers", "Shares", "Lemma B1", "Lemma B2", "Lemma B3", "Lemma B4", "Hold 1",
            "Hold 2", "Hold 3", "Hold 4", "Hold 5", "Hold 6", "Hold 7")
FINE = 10 ** 12


def number(text):
    """A "p/q" or "p" string as an exact fraction. Anything else is refused."""
    if not isinstance(text, str):
        raise ValueError(f"not a string: {text!r}")
    top, slash, bottom = text.partition("/")
    return Fraction(int(top), int(bottom) if slash else 1)


def group(data, names, what):
    if not isinstance(data, dict) or set(data) != set(names):
        raise ValueError(f"{what} must hold exactly: {', '.join(names)}")
    out = {}
    for name in names:
        try:
            out[name] = number(data[name])
        except (ValueError, ZeroDivisionError) as e:
            raise ValueError(f"{what} {name}: bad number {data[name]!r} ({e})") from None
        if out[name] <= 0:
            raise ValueError(f"{what} {name} must be positive")
    return out


def load(certificate):
    """(numbers, levels, hold) of a certificate, as fractions."""
    if not isinstance(certificate, dict) or certificate.get("format") != FORMAT:
        raise ValueError(f'"format" must be {FORMAT!r}')
    p = group(certificate.get("numbers"), NUMBERS, "numbers")
    raw = certificate.get("levels")
    if not isinstance(raw, list) or not 1 <= len(raw) <= 12:
        raise ValueError('"levels" must be a list of 1 to 12 levels, the calmest first')
    levels = [group(lv, LEVEL, f"level {i}") for i, lv in enumerate(raw)]
    hold = group(certificate.get("hold"), HOLD, "hold")
    for value in [p["n"]] + [lv["cells"] for lv in levels]:
        if value.denominator != 1 or value > 2000:
            raise ValueError("n and cells must be whole numbers, at most 2000")
    return p, levels, hold


def need(bad, holds, text):
    if not holds:
        bad.append(text)


def root(x, up):
    """A fraction not below (up) or not above the square root of x >= 0: Newton on
    whole numbers, then one unit of 1/FINE to be on the right side."""
    whole = x.numerator * FINE * FINE // x.denominator
    y = 1 << (whole.bit_length() + 1) // 2
    while True:
        z = (y + whole // y) // 2 if y else 0
        if z >= y:
            break
        y = z
    return Fraction(y + 1 if up else max(y - 1, 0), FINE)


def derived(p):
    """Numbers that follow from the parameters. iv, iy, root_p are rounded up:
    |dv| <= iv z and |y| <= iy z for an error of size z (diagonal of P^-1)."""
    det = p["p"] - p["r"] ** 2
    return {"c": p["tau"] - p["h"], "G": p["tau"] * p["h"] / p["k"],
            "a": 1 / p["tau"] - p["d"], "det": det, "iv": root(1 / det, True),
            "iy": root(p["p"] / det, True), "root_p": root(p["p"], True)}


# ---- Numbers and shares ---------------------------------------------------------------

def numbers_section(p, levels, hold, bad):
    for name in ("E", "Ev"):
        need(bad, p[name] ** 2 >= 2 * p[name + "_axis"] ** 2,
             f"{name} is below sqrt2 times {name}_axis")
    need(bad, p["h"] <= p["tau"] and p["d"] * p["tau"] <= 1, "h > tau or d > 1/tau")
    need(bad, p["p"] > p["r"] ** 2 and p["p"] <= 1000, "P is not positive definite, or p > 1000")


def shares_section(p, levels, hold, bad):
    """The engine uses 1 - exp(-h/tau_x). For 0 < z < 1 the series of exp(-z) alternates
    with falling terms, so cutting it errs by less than the next term. The certificate's
    share must be within share_error of it; eps must cover what that moves in a tick
    (|fw - f| <= 3 g, so 100 share_error is plenty)."""
    for name, tau in (("su", "tau_up"), ("sd", "tau_down"), ("k", "tilt_tau")):
        z = p["h"] / p[tau]
        if not 0 < z < 1:
            bad.append(f"h/{tau} is not below 1")
            continue
        total, term = Fraction(0), Fraction(1)
        for i in range(1, 16):
            total += term
            term *= -z / i
        need(bad, abs(1 - total - p[name]) + abs(term) <= p["share_error"],
             f"{name} is not within share_error of 1 - exp(-h/{tau})")
    need(bad, p["eps"] >= 100 * p["share_error"], "eps does not cover share_error")
    su, sd, k = p["su"], p["sd"], p["k"]
    need(bad, 0 < k < 1 and sd <= su < 1 and abs(sd - k) <= su - k and su > k,
         "the shares are not ordered as the bounds assume")


# ---- Lemma B1: contraction and the wind kick, level by level --------------------------

def definite(m):
    """Is the symmetric matrix positive definite? All pivots of elimination positive."""
    m = [row[:] for row in m]
    for c in range(len(m)):
        if m[c][c] <= 0:
            return False
        for i in range(c + 1, len(m)):
            f = m[i][c] / m[c][c]
            for j in range(c + 1, len(m)):
                m[i][j] -= f * m[c][j]
    return True


def shrinks(rows, weight, q):
    """Is |J z| <= q |z| in the norm "weight"? q^2 weight - J^T weight J > 0."""
    size = range(len(weight))
    wj = [[sum(weight[i][m] * rows[m][j] for m in size) for j in size] for i in size]
    return definite([[q * q * weight[i][j] - sum(rows[m][i] * wj[m][j] for m in size)
                      for j in size] for i in size])


def turn(t):
    """cos and sin of the angle whose tangent of the half is t."""
    return (1 - t * t) / (1 + t * t), 2 * t / (1 + t * t)


def vertices(p, lv):
    """The ends of s, 1/len, g/|fw|, |f'|/g in a level. len = |(1-k)u + k uw| and
    len^2 = 1 - 2k(1-k)(1 - cos) >= 1 - k(1-k) th^2."""
    k, g = p["k"], p["g"]
    lam = 1 / root(1 - k * (1 - k) * lv["th"] ** 2, False)
    return [(s, a, m, psi) for s in (p["sd"], p["su"]) for a in (Fraction(1), lam)
            for m in (g / lv["hi"], g / lv["lo"]) for psi in (lv["lo"] / g, lv["hi"] / g)]


def contraction(p, x, lv, bad, tag):
    """The derivative of one tick, in the plane of u = f/F and uw = fw/Fw, with the error
    given in the basis of u and the result in the basis of the new direction u' (the norm
    does not change under either turn). theta = angle(u, uw), beta = angle(u, u'):
      y'1 = (1-s) y1 + s (cos th, sin th).dfw,          dfw = -a dv
      y'2 = (1/len) ((1-k) cos(beta) y2 + k m cos(th-beta) (-sin th, cos th).dfw)
      dv' = (1-dh) R(-beta) dv + h (y'1, psi y'2)
    For fixed angles it is affine in each of s, 1/len, m, psi, so its norm is largest at
    their ends. theta runs through cells (tangent of the half in [t1, t2]); beta =
    atan(k sin / (1-k + k cos)) rises with theta and lies between k x - k x^3/6 - (kx)^3/3
    and k x/(1 - k x^2/2). Each cell is tested at its centre with q lowered by eps, which
    is the largest the derivative can differ inside the cell: every theta or beta term is
    a column times a row, and |col row| = |col|_P |row|_(P^-1).
    Across the plane: y'n = (1/len)((1-k) yn - k m a dvn), dvn' = (1-dh) dvn + h psi y'n."""
    h, d, k, a, g = p["h"], p["d"], p["k"], x["a"], p["g"]
    pp, r, su = p["p"], p["r"], p["su"]
    q, th, cells = lv["q"], lv["th"], int(lv["cells"])
    top = th / 2 + th ** 3 / 16                      # 2 atan(top) >= th, checked:
    if not (2 * (top - top ** 3 / 3) >= th and th <= Fraction(1, 2)):
        bad.append(f"{tag}: angle th is too wide")
        return
    zero = Fraction(0)
    big = [[pp, zero, r, zero], [zero, pp, zero, r], [r, zero, 1, zero], [zero, r, zero, 1]]
    small = [[pp, r], [r, Fraction(1)]]
    ends = vertices(p, lv)
    lam, m_top, psi_top = ends[-1][1], g / lv["lo"], lv["hi"] / g
    col_a = root(pp * h * h + 2 * r * h + 1, True)
    col_b = root(pp * (h * psi_top) ** 2 + 2 * r * h * psi_top + 1, True)

    def high(t):
        return k * t / (1 - k * t * t / 2)

    l_theta = col_a * a * su * x["iv"] + col_b * lam * k * m_top * a * x["iv"]
    l_beta = ((1 - d * h) * x["root_p"] * x["iv"]
              + col_b * lam * (k * m_top * a * x["iv"] * th + (1 - k) * high(th) * x["iy"]))

    for s, al, m, psi in ends:
        out = al * (1 - k)
        across = al * k * m * a
        rows = [[1 - d * h - h * psi * across, h * psi * out], [-across, out]]
        if not shrinks(rows, small, q):
            bad.append(f"{tag}: across the plane it does not shrink by q")
            return

    for i in range(cells):
        t1, t2 = top * i / cells, top * (i + 1) / cells
        tc = (t1 + t2) / 2
        ct, st = turn(tc)
        tb = k * tc
        cb, sb = turn(tb)
        x1, x2 = 2 * (t1 - t1 ** 3 / 3), 2 * t2
        d_beta = max(high(x2) - 2 * (tb - tb ** 3 / 3),
                     2 * tb - (k * x1 - k * x1 ** 3 / 6 - (k * x1) ** 3 / 3))
        margin = l_theta * (t2 - t1) + l_beta * d_beta + Fraction(1, 10 ** 8)
        low = q - margin                             # 1e-8 covers the rounding to FINE
        cd = ct * cb + st * sb
        for s, al, m, psi in ends:
            row_a = [-a * s * ct, -a * s * st, 1 - s, zero]
            f = al * k * m * cd * a
            row_b = [f * st, -f * ct, zero, al * (1 - k) * cb]
            keep = 1 - d * h
            rows = [[keep * cb + h * row_a[0], keep * sb + h * row_a[1], h * row_a[2], zero],
                    [-keep * sb + h * psi * row_b[0], keep * cb + h * psi * row_b[1],
                     zero, h * psi * row_b[3]],
                    row_a, row_b]
            rows = [[Fraction(round(v * FINE), FINE) for v in row] for row in rows]
            if low <= 0 or not shrinks(rows, big, low):
                bad.append(f"{tag}: cell {i} does not shrink by q = {float(q)} "
                           f"less the margin {float(margin):.2e}")
                return


def kick_squared(p, x, lv):
    """A change dw of the wind (level) moves dfw by -d dw and dv' by d h dw as well. In
    the parts dw = alpha uw + gamma (in the plane) + eta (across): alpha = uw.dw is at
    most sine W because dw is level. With delta = theta - beta in [0, th], c = cos delta,
    S = sin delta, A = 1 - psi km/len, km = k m/len:
      br (alpha): v (dh (c - s), dh S),   y (-ds, 0)
      bt (gamma): v (-dh S, dh c A),      y (0, -d c km)
      bn (eta):   v dh A,                 y -d km
    So |bt|^2 = c^2 |bn|^2 + p (dhS)^2; |br|^2 falls as c rises (c >= 1 - th^2/2); and
    <br, bt> = d^2 h S (p h (s - c psi km) + r (s - c km)). Then, with |alpha| <= sine W,
    |dw|^2 <= W^2: kick^2 <= W^2 (max(|bt|^2, |bn|^2) + 2 |<br,bt>| sine + |br|^2 sine^2)."""
    h, d, k, th = p["h"], p["d"], p["k"], lv["th"]
    pp, r = p["p"], p["r"]

    def norm2(v, y):
        return pp * v * v + 2 * r * v * y + y * y

    ends = vertices(p, lv)
    least = 1 - th * th / 2
    along = max(pp * (d * h) ** 2 * (1 - 2 * s * least + s * s)
                - 2 * r * d * d * h * s * (least - s) + (d * s) ** 2 for s, al, m, psi in ends)
    other = max(norm2(d * h * (1 - psi * al * k * m), -d * al * k * m)
                for s, al, m, psi in ends) + pp * (d * h * th) ** 2
    km = max(al * k * m for s, al, m, psi in ends)
    psi_top, su = lv["hi"] / p["g"], p["su"]
    cross = d * d * h * th * (pp * h * max(su, psi_top * km) + r * max(su, km))
    sine = lv["sine"]
    return p["W"] ** 2 * (other + 2 * cross * sine + along * sine ** 2)


def lemma_b1(p, levels, hold, bad):
    x = derived(p)
    if x["det"] <= 0:
        bad.append("no norm")
        return
    for i, lv in enumerate(levels):
        if not (lv["lo"] > 0 and lv["th"] > 0 and lv["q"] < 1):
            bad.append(f"level {i}: bad region or q >= 1")
            continue
        contraction(p, x, lv, bad, f"level {i}")
        need(bad, lv["kick"] ** 2 >= kick_squared(p, x, lv), f"level {i}: kick is too small")


# ---- Lemmas B2, B3, B4 ----------------------------------------------------------------

def lemma_b2(p, levels, hold, bad):
    """The tube: Z' <= q Z + kick + round. Each computed tick (truth and nominal) is
    within eps of the rule in v and in f; in the norm |(dv, y)| <= root(p) |dv| + |y| and
    |y| <= max(1, g/|f|) |df|. round_x is the same for X = dx + c dv + (1-k) G df."""
    x = derived(p)
    for i, lv in enumerate(levels):
        need(bad, lv["q"] < 1, f"level {i}: q >= 1")
        need(bad, lv["round"] >= 2 * (x["root_p"] + max(Fraction(1), p["g"] / lv["lo"]))
             * p["eps"], f"level {i}: round is below what eps moves")
    need(bad, p["round_x"] >= 2 * p["eps"] * (1 + x["c"] + (1 - p["k"]) * x["G"]),
         "round_x is below what eps moves")


def lemma_b3(p, levels, hold, bad):
    """X' - X = G rem, rem = df' - (1-k) df - k dfw, and the wind drops out. In a level
    |rem| <= cf |y| + cw |dfw| for level parts: chi = angle(u, u') <= k th/(1-k),
    mu, nu = largest ||f'|/(len |f|) - 1| and ||f'|/(len |fw|) - 1|."""
    su, sd, k, g = p["su"], p["sd"], p["k"], p["g"]
    for i, lv in enumerate(levels):
        th, sine, ratio = lv["th"], lv["sine"], lv["ratio"]
        low = 1 - k * (1 - k) * th ** 2
        if ratio < 1 or low <= 0:
            bad.append(f"level {i}: bad ratio or angle")
            continue
        length = root(low, False)
        chi = k * th / (1 - k)
        mu = max((1 + su * (ratio - 1)) / length - 1, su * (1 - 1 / ratio))
        nu = max((1 + (1 - sd) * (ratio - 1)) / length - 1, (1 - sd) * (1 - 1 / ratio))
        cf = ((su - k) * sine + chi) ** 2 + (lv["hi"] / g * (mu + (1 + mu) * chi)) ** 2
        cw = ((su - k) * sine + su * th) ** 2 + (k * (nu + (1 + nu) * th)) ** 2
        need(bad, lv["cf"] ** 2 >= cf, f"level {i}: cf is too small")
        need(bad, lv["cw"] ** 2 >= cw, f"level {i}: cw is too small")


def lemma_b4(p, levels, hold, bad):
    """Inside a level no tilt or thrust limit can act (sin x >= x - x^3/6). max_accel
    and airspeed depend on the flight: the shield checks them on every nominal tick."""
    tilt = p["max_tilt"] - p["max_tilt"] ** 3 / 6
    for i, lv in enumerate(levels):
        need(bad, lv["sine"] <= tilt, f"level {i}: sine can reach the tilt limit")
        need(bad, lv["hi"] <= p["thrust_ratio"] * p["g"], f"level {i}: hi can reach the motor")
        need(bad, lv["lo"] <= p["g"] <= lv["hi"], f"level {i}: hover is outside its sizes")


# ---- Holding --------------------------------------------------------------------------
# Each control step (n ticks) from the reading xm: if |xbar - xm| > rho the estimate
# xbar is moved by sigma towards xm (position only). Then, with Yb = xbar + c vbar +
# (1-k) G fbar and xs = Yb at the start, t = -gain (Yb - xs), and the nominal flies it.

def calm(p, levels, hold):
    """Shared bounds, all in the calmest level (level 0)."""
    x = derived(p)
    lv = levels[0]
    x["kappa"] = lv["hi"] / p["g"]                   # |df| <= kappa |y|
    x["off"] = (x["c"] * x["iv"] + (1 - p["k"]) * x["G"] * x["kappa"] * x["iy"]) * hold["Zlim"]
    x["creep"] = p["n"] * (x["G"] * (lv["cf"] * x["iy"] * hold["Zlim"]
                                     + lv["cw"] * (x["a"] * x["iv"] * hold["Zlim"]
                                                   + p["d"] * p["W"])) + p["round_x"])
    a, kap = x["a"], x["kappa"]
    x["mix"] = root((a * a + 2 * a * p["r"] * kap + p["p"] * kap * kap) / x["det"], True)
    return x


def ball(p, x, z, u, wind):
    """Everything within z of R_t = (v = t, f = g + d t), |t| <= u, wind <= "wind".
    R_t is a fixed point of the calm flight with command t. Returns the tilts (as sines)
    of f and fw, the angle between them, their smallest and largest size, and |fw - f|:
    fw - f = -a dv - df - d w, and a |dv| + kappa |y| <= mix z."""
    g, d = p["g"], p["d"]
    push = x["a"] * x["iv"] * z + d * wind
    gap = x["mix"] * z + d * wind
    low = g - max(x["kappa"] * x["iy"] * z, push)
    high = g + d * u + max(x["kappa"] * x["iy"] * z, push)
    if low <= gap:
        return None
    return {"tilt_f": d * u / g + x["iy"] * z / g, "tilt_w": (d * u + push) / low,
            "angle": gap / (low - gap), "low": low, "high": high, "gap": gap, "push": push}


def nominal_creep(p, x, hold):
    """|rem| of the nominal flight itself, absolute. With f' = |f'| u':
    rem = f' - (1-k) f - k fw = |f'| (1 - len) u' + (|fw| - |f|)((s-k) u + k(1-s)(u - uw)),
    and 1 - len <= k(1-k) angle^2. The nominal is within Zb of R_t and has no wind."""
    k = p["k"]
    b = ball(p, x, hold["Zb"], hold["u"], 0)
    if b is None:
        return None
    sine = max(b["tilt_f"], b["tilt_w"])
    rem = (b["high"] * k * (1 - k) * b["angle"] ** 2 * sine
           + b["gap"] * ((p["su"] - k) * sine + k * (1 - p["sd"]) * b["angle"]))
    return p["n"] * (x["G"] * rem + p["round_x"])


def hold_1(p, levels, hold, bad):
    """The pull shrinks |X|. xm - xbar = X + z with |z| <= E + off =: m, so for |X| = L > m
    the pull of sigma leaves at most sqrt(L^2 - 2 L sigma sqrt(1 - (m/L)^2) + sigma^2).
    With the band T = BX - creep - sigma: for L in [T, BX] that bound rises with L while
    L^2 - m^2 > sigma^2, so it is enough that at BX it is at most BX - creep (a whole
    control step's creep). Since sigma > creep it then also holds for any larger BX."""
    x = calm(p, levels, hold)
    bx, sigma, creep = hold["BX"], hold["sigma"], x["creep"]
    m = p["E"] + x["off"]
    band = bx - creep - sigma
    need(bad, sigma > creep, "a pull is not longer than the creep of a step")
    need(bad, band > m and band * band - m * m > sigma * sigma, "the band reaches E + off")
    left = bx * bx + sigma * sigma - (bx - creep) ** 2
    need(bad, bx > m and 4 * sigma * sigma * (bx * bx - m * m) >= left * left,
         "a pull at BX does not take off a step's creep")


def hold_2(p, levels, hold, bad):
    """Forced when needed: |X| > T gives |xbar - xm| >= |X| - E - off > rho. Below T a
    pull may or may not happen and costs at most sigma: T + sigma + creep = BX."""
    x = calm(p, levels, hold)
    need(bad, hold["rho"] <= hold["BX"] - x["creep"] - hold["sigma"] - p["E"] - x["off"],
         "rho is too wide: |X| can pass BX without a pull")
    need(bad, hold["BX"] >= p["E"] + x["off"], "BX is below E + off: no hold can start")


def hold_3(p, levels, hold, bad):
    need(bad, hold["rho"] >= hold["sigma"], "rho < sigma: a pull can jump past the reading")


def hold_4(p, levels, hold, bad):
    """Yb' = Yb + pull + n h t + (the nominal's own creep), so with the pull first:
    |Yb' - xs| <= (1 - gain n h)(S + sigma) + creep <= S, and |t| <= gain (S + sigma)."""
    x = calm(p, levels, hold)
    creep = nominal_creep(p, x, hold)
    if creep is None:
        bad.append("Zb is too wide")
        return
    gain, sigma, step = hold["gain"], hold["sigma"], p["n"] * p["h"]
    need(bad, gain * step <= 1, "gain n h > 1: holding overshoots")
    need(bad, gain * step * hold["S"] >= (1 - gain * step) * sigma + creep,
         "S is too small: Yb can leave it")
    need(bad, hold["u"] >= gain * (hold["S"] + sigma), "u is below the largest hold command")


def hold_5(p, levels, hold, bad):
    """Calm for ever. From one step to the next |dt| <= gain (n h u + creep + sigma) and
    d(R_t, R_t') <= (root p + d)|dt|. So: nominal within Zr of the last R_t, within
    Zb >= Zr + (root p + d)|dt| of the new one, and after n ticks of contraction within
    Zr again. The truth is within Zlim of the nominal (Zlim >= kick/(1-q)), and every
    state within Zb + Zlim of R_t, any wind up to W, is in level 0 and clean."""
    x = calm(p, levels, hold)
    lv = levels[0]
    creep = nominal_creep(p, x, hold)
    if creep is None:
        bad.append("Zb is too wide")
        return
    dt = hold["gain"] * (p["n"] * p["h"] * hold["u"] + creep + hold["sigma"])
    need(bad, hold["Zb"] >= hold["Zr"] + (x["root_p"] + p["d"]) * dt, "Zb < Zr + the change of t")
    need(bad, lv["q"] ** int(p["n"]) * hold["Zb"] + p["n"] * lv["round"] <= hold["Zr"],
         "the nominal does not come back within Zr")
    need(bad, hold["Zlim"] * (1 - lv["q"]) >= lv["kick"] + lv["round"],
         "Zlim is below kick / (1 - q)")
    b = ball(p, x, hold["Zb"] + hold["Zlim"], hold["u"], p["W"])
    if b is None:
        bad.append("the calm ball is too wide")
        return
    need(bad, max(b["tilt_f"], b["tilt_w"]) <= lv["sine"], "the calm ball tilts out of level 0")
    need(bad, b["angle"] <= lv["th"], "the calm ball: angle(f, fw) out of level 0")
    need(bad, lv["lo"] <= b["low"] and b["high"] <= lv["hi"], "the calm ball: sizes out of level 0")
    need(bad, 1 + b["gap"] / b["low"] <= lv["ratio"], "the calm ball: ratio out of level 0")
    need(bad, p["d"] * hold["u"] + b["push"] <= p["A"], "holding can reach max_accel")
    need(bad, hold["u"] + x["iv"] * (hold["Zb"] + hold["Zlim"]) + p["W"] <= p["V"],
         "holding can reach the airspeed limit")


def hold_6(p, levels, hold, bad):
    """A hold starts when |vbar| <= speed, ||fbar| - g| <= size, tilt <= tilt and Z <=
    Zlim. The path from R_0 to there is at most root(p) speed + size + g tilt long, so
    the nominal is within Zr of R_0 (last command 0), Yb - xs = 0 and Z <= Zlim."""
    x = derived(p)
    need(bad, x["root_p"] * hold["speed"] + hold["size"] + p["g"] * hold["tilt"] <= hold["Zr"],
         "the calm numbers allow a start outside Zr")


def hold_7(p, levels, hold, bad):
    """x - xs = (x - xbar) + (xbar - Yb) + (Yb - xs): at most |X| + off, c |vbar| + (1-k) G
    |fbar level|, and S + sigma. The disc is for BX; a longer plan adds what it has more."""
    x = calm(p, levels, hold)
    nominal = (x["c"] * (hold["u"] + x["iv"] * hold["Zb"])
               + (1 - p["k"]) * x["G"] * (p["d"] * hold["u"] + x["kappa"] * x["iy"] * hold["Zb"]))
    need(bad, hold["disc"] >= hold["BX"] + x["off"] + nominal + hold["S"] + hold["sigma"],
         "the disc does not cover BX + off + the nominal's lag + S + sigma")


CHECKS = (numbers_section, shares_section, lemma_b1, lemma_b2, lemma_b3, lemma_b4, hold_1,
          hold_2, hold_3, hold_4, hold_5, hold_6, hold_7)


def check(certificate, only=None):
    """{section: [reasons it fails]}. All lists empty means the certificate holds.
    "only" checks some sections (for tests of damaged certificates)."""
    out = {name: [] for name in SECTIONS}
    try:
        p, levels, hold = load(certificate)
    except ValueError as e:
        out["Numbers"].append(str(e))
        for name in SECTIONS[1:]:
            out[name].append("not checked: the numbers are unusable")
        return out
    for name, section in zip(SECTIONS, CHECKS):
        if only is None or name in only:
            try:
                section(p, levels, hold, out[name])
            except (ZeroDivisionError, ValueError, OverflowError) as e:
                out[name].append(f"cannot be computed: {e}")
    return out


def theorem(certificate):
    p, levels, hold = load(certificate)
    f = {name: float(value) for name, value in p.items()}
    q = {name: float(value) for name, value in hold.items()}
    return f"""
Theorem. A shielded drone's body never touches a wall or another shielded drone (level
distance). Holding disc {q['disc']} m, hold commands at most {q['u']} m/s.
Assumptions:
- the engine rule of a model-3 velocity drone: tick {f['h']} s, response time {f['tau']} s,
  drag {f['d']}, max_accel {f['A']}, max_speed {f['V']}, motor lags {f['tau_up']}/{f['tau_down']} s,
  attitude lag {f['tilt_tau']} s, max_tilt {f['max_tilt']}, thrust_ratio {f['thrust_ratio']}, {p['n']} ticks per step;
- motor at full strength, no faults, no gusts; level wind <= {f['W']} m/s, free to jump every tick;
- position reading within {f['E']} m level of the truth, fresh at every control step;
- no other push; each tick within {f['eps']} of exact arithmetic; the drone starts at rest,
  hovering, clear of the ground, tops and ceiling, and stays clear of them;
- all drones are shielded and share one book; the shield's own floating-point error stays
  below {f['slack']}, its space test is right, and it checks on every nominal tick that a level
  fits, that max_accel and airspeed cannot act, and every plan ends in a calm start.
(The speed reading, error up to {f['Ev']} m/s, is only used to raise an alarm.)"""


def main(argv):
    if len(argv) > 1:
        print("usage: checker3.py [certificate3.json]   (exit 0 accepted, 1 rejected)")
        return 1
    path = argv[0] if argv else __file__[:-len("checker3.py")] + "certificate3.json"
    try:
        with open(path, encoding="utf-8") as f:
            certificate = json.load(f)
    except (OSError, ValueError) as e:
        print(f"Numbers   FAILED  cannot read {path}: {e}")
        return 1
    results = check(certificate)
    for name in SECTIONS:
        print(f"{name:<10}" + ("ok" if not results[name]
                             else "FAILED  " + "; ".join(results[name])))
    if any(results.values()):
        print("Theorem   FAILED  the certificate is rejected")
        return 1
    print(theorem(certificate))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
