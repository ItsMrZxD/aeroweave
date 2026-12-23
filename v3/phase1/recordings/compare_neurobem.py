"""Forces of model 4 against the NeuroBEM recordings (pass mark 13).

    python compare_neurobem.py                  tables on the tuning flights
    python compare_neurobem.py --conventions    what the columns mean, from the data
    python compare_neurobem.py --rehearse       the final code path on validation
    python compare_neurobem.py --final          the authors' test segments, once

Needs fitted.json (fit.py) for everything but --conventions.
Columns: t 0, angular acceleration 1-3, body rates 4-6, quaternion x y z w 7-10,
specific force 11-13, velocity in body axes 14-16, position 17-19, motor speeds
20-23 (back right, front right, back left, front left), their derivatives 24-27.
"""

import argparse
import json
import math
import os
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))  # for python -I

import common as C  # noqa: E402

ref = C.ref

# Model 4 numbers rotors from the nose, counter-clockwise: front left, back left,
# back right, front right. These are the columns of motors 4, 3, 1, 2.
MOTORS = (23, 22, 20, 21)
DMOTORS = (27, 26, 24, 25)
# The recorded drone's front left rotor turns clockwise, model 4's rotor 0 does
# not. Forces do not care; the torques about z of the rotors are mirrored.

MODELS = ("zero", "thrust_only", "thrust_only_fitted", "model3_published",
          "model3_fitted", "model4_published", "model4_fitted")
LABELS = {"zero": "predict zero", "thrust_only": "thrust only, published kT",
          "thrust_only_fitted": "thrust only, kT fitted",
          "model3_published": "model 3 law, preset", "model3_fitted": "model 3 law, fitted",
          "model4_published": "model 4, preset", "model4_fitted": "model 4, fitted"}
TORQUE_MODELS = ("zero", "model4_published", "model4_fitted")

# the authors' own table, on their test set: Fxy, Fz, Mxy, Mz, F, M
AUTHORS = (("predict zero", 1.549, 13.618, 0.036, 0.006, 7.964, 0.029),
           ("quadratic rotors (Fit)", 1.536, 1.381, 0.104, 0.033, 1.486, 0.087),
           ("blade element momentum", 0.803, 1.265, 0.090, 0.017, 0.982, 0.074),
           ("polynomial fit", 0.453, 0.832, 0.027, 0.008, 0.606, 0.022),
           ("BEM + network", 0.204, 0.504, 0.014, 0.004, 0.335, 0.012))

SPEED_BINS = (2, 5, 8, 12, 16)          # m/s
FORCE_BINS = (7, 12, 17, 25, 35)        # specific force, m/s^2
LAGS = (-4, 0, 4, 8, 12)                # motor speeds taken this many samples later


def bin_of(x, edges):
    i = 0
    while i < len(edges) and x >= edges[i]:
        i += 1
    return i


def bin_name(i, edges):
    if i == 0:
        return "below %g" % edges[0]
    if i == len(edges):
        return "above %g" % edges[-1]
    return "%g to %g" % (edges[i - 1], edges[i])


def predict(models, law, row):
    """Force of every model, and torque where the model has one, for one sample."""
    mass = models["mass"]
    v, w = row[14:17], row[4:7]
    speeds = [row[i] for i in MOTORS]
    out = {"zero": ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0))}
    squares = sum(s * s for s in speeds)
    for name in ("thrust_only", "thrust_only_fitted"):
        out[name] = ((0.0, 0.0, models[name] * squares), None)
    for name in ("model3_published", "model3_fitted"):
        out[name] = (C.law3(mass, models[name][0], models[name][1], v, speeds), None)
    accel = [row[i] for i in DMOTORS]
    for name in ("model4_published", "model4_fitted"):
        t = models[name]
        force, torque, _ = ref.rotor_model(t, v, w, speeds)
        # the rotors' own momentum, then the mirrored spin directions
        own = ref.rotor_terms(t, w, speeds, accel)
        reaction = sum(s * t["torque_coeff"] * x * x
                       for s, x in zip(ref.spin_directions(t), speeds))
        torque = (torque[0] - own[0], torque[1] - own[1],
                  torque[2] + 2.0 * reaction - own[2])
        out[name] = (force, torque)
    return out


def measured(models, row):
    """m a, and J dw/dt + w x J w."""
    mass, J = models["mass"], models["inertia"]
    w = row[4:7]
    gyro = ref.cross(w, (J[0] * w[0], J[1] * w[1], J[2] * w[2]))
    return ([mass * row[11 + k] for k in range(3)],
            [J[k] * row[1 + k] + gyro[k] for k in range(3)])


def evaluate(job):
    """Error sums of one file."""
    path, models, final, detail = job
    _, rows = C.read_rows(path, final=final)
    law = C.Law4(models["model4_published"])
    res = {"file": Path(path).name,
           "force": {m: C.Errors() for m in MODELS},
           "torque": {m: C.Errors() for m in TORQUE_MODELS},
           "bins": {}, "clipped": 0}

    def binned(key):
        if key not in res["bins"]:
            res["bins"][key] = C.Errors()
        return res["bins"][key]

    for index, row in enumerate(rows):
        force, torque = measured(models, row)
        guess = predict(models, law, row)
        for name in MODELS:
            f = guess[name][0]
            res["force"][name].add(force[0] - f[0], force[1] - f[1], force[2] - f[2])
        for name in TORQUE_MODELS:
            m = guess[name][1]
            res["torque"][name].add(torque[0] - m[0], torque[1] - m[1], torque[2] - m[2])
        if not detail:
            continue
        v = row[14:17]
        speed = math.sqrt(v[0] ** 2 + v[1] ** 2 + v[2] ** 2)
        g = math.sqrt(row[11] ** 2 + row[12] ** 2 + row[13] ** 2)
        for name in ("model3_fitted", "model4_fitted"):
            f = guess[name][0]
            e = [force[k] - f[k] for k in range(3)]
            binned(("speed", name, bin_of(speed, SPEED_BINS))).add(*e)
            binned(("force", name, bin_of(g, FORCE_BINS))).add(*e)
        # signed leftovers of model 4 against the direction of flight
        f, m = guess["model4_fitted"]
        e = [force[k] - f[k] for k in range(3)]
        t = [torque[k] - m[k] for k in range(3)]
        binned(("along_x", bin_of(v[0], (-8, -3, 3, 8)))).add(e[0], e[2], t[1])
        binned(("along_y", bin_of(v[1], (-6, -2, 2, 6)))).add(e[1], e[2], t[0])
        binned(("along_z", bin_of(v[2], (-2, -0.5, 0.5, 2, 5)))).add(e[0], e[2], t[1])
        # motor speeds taken later or earlier, on samples every lag can reach
        if 12 <= index < len(rows) - 12:
            for lag in LAGS:
                speeds = [rows[index + lag][i] for i in MOTORS]
                t4 = models["model4_fitted"]
                f4 = ref.rotor_model(t4, v, row[4:7], speeds)[0]
                kt, drag = models["model3_fitted"]
                f3 = C.law3(models["mass"], kt, drag, v, speeds)
                binned(("lag", "model4_fitted", lag)).add(*[force[k] - f4[k] for k in range(3)])
                binned(("lag", "model3_fitted", lag)).add(*[force[k] - f3[k] for k in range(3)])
    return res


def run(files, models, final=False, detail=False):
    """Every sample of these files. Returns the merged sums and the per-file ones."""
    results = C.pool_map(evaluate, [(str(f), models, final, detail) for f in files])
    total = {"force": {m: C.Errors() for m in MODELS},
             "torque": {m: C.Errors() for m in TORQUE_MODELS}, "bins": {}}
    for r in results:
        for kind in ("force", "torque"):
            for name, errors in r[kind].items():
                total[kind][name].merge(errors)
        for key, errors in r["bins"].items():
            total["bins"].setdefault(key, C.Errors()).merge(errors)
    return total, results


def rows_of(total):
    out = {}
    for name in MODELS:
        f = total["force"][name].table()
        row = {"Fxy": f["xy"], "Fz": f["z"], "F": f["all"], "Fx": f["x"], "Fy": f["y"],
               "bias": f["bias"], "samples": f["n"]}
        if name in TORQUE_MODELS:
            m = total["torque"][name].table()
            row.update(Mxy=m["xy"], Mz=m["z"], M=m["all"])
        out[name] = row
    return out


def table(rows, authors=False, digits=3):
    lines = ["%-28s %7s %7s %7s %7s %7s %7s" % ("model", "Fxy N", "Fz N", "F N",
                                                 "Mxy Nm", "Mz Nm", "M Nm")]
    for name in MODELS:
        r = rows[name]
        torque = ("%7.4f %7.4f %7.4f" % (r["Mxy"], r["Mz"], r["M"])
                  if "M" in r else "      -       -       -")
        forces = " ".join("%7.*f" % (digits, r[k]) for k in ("Fxy", "Fz", "F"))
        lines.append("%-28s %s %s" % (LABELS[name], forces, torque))
    if authors:
        lines.append("the authors' published results on the same test segments:")
        for name, fxy, fz, mxy, mz, f, m in AUTHORS:
            lines.append("%-28s %7.3f %7.3f %7.3f %7.4f %7.4f %7.4f"
                         % (name, fxy, fz, f, mxy, mz, m))
    return "\n".join(lines)


def load_fitted(path=C.FITTED):
    fitted = json.loads(Path(path).read_text(encoding="utf-8"))
    now = C.probe(fitted["neurobem"]["frozen"]["model4_published"])
    if any(abs(a - b) > 1e-9 * (1.0 + abs(b)) for a, b in zip(now, fitted["neurobem"]["probe"])):
        raise SystemExit("reference.py no longer gives the forces that were fitted: "
                         "run fit.py again (before --final, never after)")
    return fitted


def verdict(rows):
    four, three = rows["model4_fitted"]["F"], rows["model3_fitted"]["F"]
    return ("pass mark 13: model 4 fitted %.3f N, model 3 fitted %.3f N: %s (%+.1f %%)"
            % (four, three, "lower, passes" if four < three else "not lower, FAILS",
               100.0 * (four / three - 1.0)))


# --------------------------------------------------------------------------
# The final run
# --------------------------------------------------------------------------

def final_run(files, models, out_dir, lock=None, final=True):
    """The one run on the exam segments. The lock is made, exclusively, before the
    first file is read: a second run is refused even if this one dies."""
    if lock is not None:
        try:
            with open(lock, "x", encoding="utf-8") as f:
                f.write("--final started %s\n" % time.strftime("%Y-%m-%d %H:%M:%S"))
        except FileExistsError:
            raise SystemExit("--final has been run already (%s). Refused." % lock)
    total, per_file = run(files, models, final=final)
    rows = rows_of(total)
    text = "\n".join([
        "NeuroBEM, %d segments, %d samples" % (len(files), rows["zero"]["samples"]),
        table(rows, authors=True), verdict(rows)])
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    store = {"segments": sorted(Path(f).name for f in files), "rows": rows,
             "per_segment_F": {r["file"]: {m: r["force"][m].table()["all"] for m in MODELS}
                               for r in per_file},
             "authors_Fxy_Fz_Mxy_Mz_F_M": {a[0]: a[1:] for a in AUTHORS},
             "frozen_models": models, "verdict": verdict(rows)}
    (out_dir / "final_neurobem.json").write_text(json.dumps(store, indent=1), encoding="utf-8")
    (out_dir / "final_neurobem.txt").write_text(text + "\n", encoding="utf-8")
    print(text)
    return rows


def exam_files():
    """Checked before the lock is made: the folder holds what the authors list."""
    if not C.EXAM.is_dir():
        raise SystemExit("no exam folder")
    files = sorted(C.EXAM.glob("*.csv"))
    names = {f.name for f in files}
    expected = C.test_segment_names()
    if names != expected:
        raise SystemExit("the exam folder has %d files, the authors list %d, %d match: "
                         "nothing run" % (len(names), len(expected), len(names & expected)))
    return files


# --------------------------------------------------------------------------
# Tuning flights
# --------------------------------------------------------------------------

def report(fitted):
    split = C.neurobem_split()
    part = fitted["neurobem"]["fit_part"]
    print("flights: %s" % {k: len({C.flight_of(f) for f in v}) for k, v in split.items()})
    print("segments: %s" % {k: len(v) for k, v in split.items()})

    total, _ = run(split["fit"], part)
    print("\nFIT flights, numbers fitted on them (%d samples)" % total["force"]["zero"].n)
    print(table(rows_of(total)))

    total, per_file = run(split["validation"], part, detail=True)
    rows = rows_of(total)
    print("\nVALIDATION flights, numbers from the fit flights (%d samples)" % rows["zero"]["samples"])
    print(table(rows))
    print("mean error (measured minus model), N, x y z:")
    for name in MODELS:
        print("  %-28s %+.3f %+.3f %+.3f" % ((LABELS[name],) + tuple(rows[name]["bias"])))
    by_flight = {}
    for r in per_file:
        pair = by_flight.setdefault(C.flight_of(r["file"]), [C.Errors(), C.Errors()])
        pair[0].merge(r["force"]["model4_fitted"])
        pair[1].merge(r["force"]["model3_fitted"])
    wins = sum(1 for a, b in by_flight.values() if a.table()["all"] < b.table()["all"])
    print("model 4 fitted is lower than model 3 fitted on %d of %d validation flights"
          % (wins, len(by_flight)))

    bins = total["bins"]
    for what, edges, unit in (("speed", SPEED_BINS, "speed m/s"),
                              ("force", FORCE_BINS, "specific force m/s^2")):
        print("\nby %-22s samples   model 3 F     Fxy      Fz   model 4 F     Fxy      Fz" % unit)
        for i in range(len(edges) + 1):
            if (what, "model4_fitted", i) not in bins:
                continue
            a = bins[(what, "model3_fitted", i)].table()
            b = bins[(what, "model4_fitted", i)].table()
            print("   %-22s %7d     %7.3f %7.3f %7.3f     %7.3f %7.3f %7.3f"
                  % (bin_name(i, edges), a["n"], a["all"], a["xy"], a["z"],
                     b["all"], b["xy"], b["z"]))
    for what, edges, names in (
            ("along_x", (-8, -3, 3, 8), ("u_x", "Fx N", "Fz N", "pitch Nm")),
            ("along_y", (-6, -2, 2, 6), ("u_y", "Fy N", "Fz N", "roll Nm")),
            ("along_z", (-2, -0.5, 0.5, 2, 5), ("u_z", "Fx N", "Fz N", "pitch Nm"))):
        print("\nmodel 4 mean leftover by %s: %8s %9s %9s %9s" % ((names[0], "samples") + names[1:]))
        for i in range(len(edges) + 1):
            if (what, i) not in bins:
                continue
            t = bins[(what, i)].table()
            print("   %-24s %8d %+9.3f %+9.3f %+9.4f"
                  % ((bin_name(i, edges), t["n"]) + tuple(t["bias"])))
    print("\nmotor speeds taken later (2.5 ms a sample), diagnostic only, F N:")
    for lag in LAGS:
        print("   %+3d samples  model 3 %.3f  model 4 %.3f"
              % (lag, bins[("lag", "model3_fitted", lag)].table()["all"],
                 bins[("lag", "model4_fitted", lag)].table()["all"]))

    total, _ = run(split["fit"] + split["validation"], fitted["neurobem"]["frozen"])
    print("\nFROZEN numbers on fit and validation flights together")
    print(table(rows_of(total)))
    print(verdict(rows_of(total)))


# --------------------------------------------------------------------------
# What the columns mean, asked of the data
# --------------------------------------------------------------------------

def convention_sums(path):
    """Residuals of each possible reading, on one file."""
    _, r = C.read_rows(path)
    sums, lags = {}, {}
    torque = [C.Normal(9) for _ in range(3)]
    J = (0.0025, 0.0021, 0.0043)

    def add(key, value):
        sums[key] = sums.get(key, 0.0) + value

    def square(a, b):
        return sum((x - y) ** 2 for x, y in zip(a, b))

    for p, c, n in zip(r, r[1:], r[2:]):
        dt = n[0] - p[0]
        if abs(dt - 0.005) > 1e-5:
            add("gaps", 1)
            continue
        add("n", 1)
        w, v, acc = c[4:7], c[14:17], c[11:14]
        q = (c[10], c[7], c[8], c[9])       # columns read as x y z w
        dp = [(n[17 + k] - p[17 + k]) / dt for k in range(3)]
        add("velocity is body axes, q xyzw", square(dp, ref.to_world(q, v)))
        add("velocity is world axes", square(dp, v))
        add("velocity is body axes, q wxyz", square(dp, ref.to_world(c[7:11], v)))
        add("velocity is body axes, q reversed", square(dp, ref.to_body(q, v)))
        for tag, order in (("xyzw", (10, 7, 8, 9)), ("wxyz", (7, 8, 9, 10))):
            a, b, m = ([x[i] for i in order] for x in (p, n, c))
            if sum(x * y for x, y in zip(a, b)) < 0.0:
                b = [-x for x in b]
            dq = [(y - x) / dt for x, y in zip(a, b)]
            rate = (0.0, w[0], w[1], w[2])
            add("dq: %s, body rates, body to world" % tag,
                square(dq, [0.5 * x for x in ref.q_mul(m, rate)]))
            add("dq: %s, world rates" % tag, square(dq, [0.5 * x for x in ref.q_mul(rate, m)]))
            add("dq: %s, world to body" % tag, square(dq, [-0.5 * x for x in ref.q_mul(rate, m)]))
        dv = [(n[14 + k] - p[14 + k]) / dt for k in range(3)]
        turn = ref.cross(w, v)
        down = ref.to_body(q, (0.0, 0.0, C.G))
        add("acc is specific force (dv + w x v + g)",
            square(acc, [dv[k] + turn[k] + down[k] for k in range(3)]))
        add("acc is kinematic (dv + w x v)", square(acc, [dv[k] + turn[k] for k in range(3)]))
        add("acc is dv only, plus g", square(acc, [dv[k] + down[k] for k in range(3)]))
        add("angular acceleration = d(rates)/dt",
            square(c[1:4], [(n[4 + k] - p[4 + k]) / dt for k in range(3)]))
        add("angular acceleration = 0", square(c[1:4], (0, 0, 0)))
        add("dmot = d(mot)/dt", square(c[24:28], [(n[20 + k] - p[20 + k]) / dt for k in range(4)]))
        if math.sqrt(sum(x * x for x in v)) < 0.15 and math.sqrt(sum(x * x for x in w)) < 0.15:
            add("hover_n", 1)
            add("hover_acc", math.sqrt(sum(x * x for x in acc)))
            add("hover_z", acc[2])
            add("hover_thrust", 1.563e-6 * sum(s * s for s in c[20:24]) / 0.772)
        gyro = ref.cross(w, (J[0] * w[0], J[1] * w[1], J[2] * w[2]))
        x = ([s * s * 1e-6 for s in c[20:24]] + [s * 1e-4 for s in c[24:28]] + [1.0])
        for k in range(3):
            torque[k].row(range(9), x, J[k] * c[1 + k] + gyro[k])

    # time alignment: changes over 0.1 s (slow drag and inflow drop out), with the
    # motor side read some samples later
    W = [x[20:24] for x in r]
    signals = {
        "z force": ([0.772 * x[13] for x in r], [sum(s * s for s in m) for m in W]),
        "roll torque": ([J[0] * x[1] for x in r], [-m[0] ** 2 - m[1] ** 2 + m[2] ** 2 + m[3] ** 2 for m in W]),
        "pitch torque": ([J[1] * x[2] for x in r], [m[0] ** 2 - m[1] ** 2 + m[2] ** 2 - m[3] ** 2 for m in W]),
    }
    for name, (a, b) in signals.items():
        a = [y - x for x, y in zip(a, a[40:])]
        b = [y - x for x, y in zip(b, b[40:])]
        inner = range(40, len(a) - 40)
        aa = sum(a[i] * a[i] for i in inner)
        for lag in range(-24, 25, 2):
            ab = sum(a[i] * b[i + lag] for i in inner)
            bb = sum(b[i + lag] ** 2 for i in inner)
            lags[(name, lag)] = (ab, aa, bb)
    return sums, torque, lags


def conventions():
    files = [str(f) for f in sorted(C.NEUROBEM.glob("*.csv"))][::4]
    sums, lags = {}, {}
    torque = [C.Normal(9) for _ in range(3)]
    for s, t, l in C.pool_map(convention_sums, files):
        for key, value in s.items():
            sums[key] = sums.get(key, 0.0) + value
        for a, b in zip(torque, t):
            a.merge(b)
        for key, value in l.items():
            lags[key] = [x + y for x, y in zip(lags.get(key, (0.0, 0.0, 0.0)), value)]
    n = sums["n"]
    print("every 4th tuning file: %d files, %d samples, %d skipped at gaps in t"
          % (len(files), n, sums.get("gaps", 0)))
    for key, value in sums.items():
        if key not in ("n", "gaps") and not key.startswith("hover"):
            print("  RMS residual %8.4f  %s" % (math.sqrt(value / n), key))
    h = sums["hover_n"]
    print("hover (|v| and |w| < 0.15): %d samples, |acc| %.3f, acc z %.3f, kT sum W^2 / m %.3f"
          % (h, sums["hover_acc"] / h, sums["hover_z"] / h, sums["hover_thrust"] / h))
    print("\ntorque = sum a_i W_i^2 + sum b_i dW_i + c, motors in file order (BR FR BL FL)")
    for k, axis in enumerate("xyz"):
        normal = torque[k]
        x = C.gauss([list(normal.a[i]) + [normal.b[i]] for i in range(9)])
        print("  %s  a x1e-6: %s   b x1e-4: %s   c %.4f" % (
            axis, " ".join("%+.4f" % v for v in x[:4]),
            " ".join("%+.4f" % v for v in x[4:8]), x[8]))
    print("\ncorrelation of 0.1 s changes, motors read L samples (2.5 ms) later")
    for name in ("z force", "roll torque", "pitch torque"):
        r = {lag: lags[(name, lag)][0] / math.sqrt(lags[(name, lag)][1] * lags[(name, lag)][2])
             for lag in range(-24, 25, 2)}
        best = max(r, key=r.get)
        ab, aa, bb = lags[(name, best)]
        print("  %-13s best L %+d (r %.3f), at 0 r %.3f, slope %.3g to %.3g"
              % (name, best, r[best], r[0], ab / bb, aa / ab))


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--conventions", action="store_true")
    mode.add_argument("--rehearse", action="store_true")
    mode.add_argument("--final", action="store_true")
    args = parser.parse_args()
    started = time.time()
    if args.conventions:
        conventions()
    elif args.final:
        lock = C.HERE / "final.lock"
        if lock.exists():
            raise SystemExit("--final has been run already (%s). Refused." % lock)
        fitted = load_fitted()
        final_run(exam_files(), fitted["neurobem"]["frozen"], C.HERE, lock=lock)
    elif args.rehearse:
        fitted = load_fitted()
        print("REHEARSAL on validation flights, not the exam")
        final_run(C.neurobem_split()["validation"], fitted["neurobem"]["frozen"],
                  C.OUT / "rehearsal", final=False)
    else:
        report(load_fitted())
    print("(%.0f s)" % (time.time() - started))


if __name__ == "__main__":
    main()
