"""Fit model 4's seven numbers and model 3's two on the tuning flights, and write
fitted.json. Both recording sets, the same rules (notes.md). Every sample.

    python fit.py             fit and write fitted.json
    python fit.py --hold-p    a check, writes nothing: p kept at its published value
"""

import json
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))  # for python -I

import common as C  # noqa: E402

ref = C.ref

PRESET = {"neurobem": "racing_5in", "nano": "palm_crazyflie21_brushless"}
# columns of v, w, specific force, and the motors in model 4's order
# (front left, back left, back right, front right)
MOTORS = {"neurobem": (23, 22, 20, 21), "nano": (17, 16, 15, 14)}


def samples(data, path):
    """(body velocity, body rates, rotor speeds, specific force) of one file."""
    _, rows = C.read_rows(path)
    motors = MOTORS[data]
    for r in rows:
        if data == "neurobem":
            yield r[14:17], r[4:7], [r[i] for i in motors], r[11:14]
        else:
            q = (r[7], r[4], r[5], r[6])
            yield ref.to_body(q, r[8:11]), r[11:14], [r[i] for i in motors], r[18:21]


def sums_of(job):
    """The least-squares sums of one file. theta: the model 4 numbers used to
    decide which rotors are cut off at zero thrust (None on the first round)."""
    data, path, t, theta = job
    law = C.Law4(t)
    mass = t["mass"]
    four, three, thrust = C.Normal(7), C.Normal(2), C.Normal(1)
    clipped = 0
    for v, w, speeds, acc in samples(data, path):
        fx, fy, fz = mass * acc[0], mass * acc[1], mass * acc[2]
        x, y, z, cut = law.rows(v, w, speeds, theta)
        clipped += cut
        four.row(law.X, x, fx)
        four.row(law.Y, y, fy)
        four.row(law.Z, z, fz)
        squares = sum(s * s for s in speeds)
        three.row((1,), (-mass * v[0],), fx)
        three.row((1,), (-mass * v[1],), fy)
        three.row((0, 1), (squares, -mass * v[2]), fz)
        thrust.row((), (), fx)
        thrust.row((), (), fy)
        thrust.row((0,), (squares,), fz)
    return four, three, thrust, clipped


def solve(data, files, t):
    """Two rounds: the second leaves out the rotors the first round cuts off."""
    theta, info = None, {}
    for _ in range(2):
        total = [C.Normal(7), C.Normal(2), C.Normal(1)]
        clipped = 0
        for part in C.pool_map(sums_of, [(data, f, t, theta) for f in files]):
            for a, b in zip(total, part[:3]):
                a.merge(b)
            clipped += part[3]
        theta = total[0].solve()
        info = {"model4": theta, "model3": total[1].solve(), "thrust": total[2].solve()[0],
                "rotor_samples_cut_off": clipped, "samples": total[0].n // 3}
    return info


def standard_errors(data, files, t, theta):
    """How far each number moves from flight to flight: refitted leaving one
    flight out at a time (jackknife). Samples are far from independent, so the
    textbook least-squares errors would be much too small."""
    flights = {}
    jobs = [(data, f, t, theta) for f in files]
    for f, part in zip(files, C.pool_map(sums_of, jobs)):
        flight = C.flight_of(f) if data == "neurobem" else Path(f).stem
        flights.setdefault(flight, []).append(part[0])
    names = sorted(flights)
    fits = []
    for left_out in names:
        total = C.Normal(7)
        for name in names:
            if name != left_out:
                for part in flights[name]:
                    total.merge(part)
        fits.append(total.solve())
    k = len(names)
    out = []
    for i in range(7):
        mean = sum(x[i] for x in fits) / k
        out.append(math.sqrt((k - 1) / k * sum((x[i] - mean) ** 2 for x in fits)))
    return out


def as_models(t, law, info):
    """The numbers as the compare scripts read them."""
    theta = info["model4"]
    return {"mass": t["mass"], "inertia": t["inertia"],
            "thrust_only": t["thrust_coeff"], "thrust_only_fitted": info["thrust"],
            "model3_published": [t["thrust_coeff"], 0.1], "model3_fitted": info["model3"],
            "model4_published": t, "model4_fitted": law.type_with(t, theta)}


def numbers(t):
    return {key: t[key] for key in ("thrust_coeff", "zero_thrust_pitch", "rotor_drag",
                                    "translational_lift", "drag_area")}


def held_p_sums(job):
    """Sums for six numbers: p at its published value, so the axial term is part
    of kT's column and column 1 stays empty."""
    path, t = job
    law = C.Law4(t)
    p, mass = t["zero_thrust_pitch"], t["mass"]
    normal = C.Normal(7)
    for v, w, speeds, acc in samples("neurobem", path):
        x, y, z, _ = law.rows(v, w, speeds)
        normal.row(law.X, x, mass * acc[0])
        normal.row(law.Y, y, mass * acc[1])
        normal.row((0, 2, 6), (z[0] + z[1] / p, z[2], z[3]), mass * acc[2])
    return normal


def hold_p():
    t = C.preset_type(PRESET["neurobem"])
    split = C.neurobem_split()
    total = {}
    for part in ("fit", "validation"):
        total[part] = C.Normal(7)
        for normal in C.pool_map(held_p_sums, [(f, t) for f in split[part]]):
            total[part].merge(normal)
    x = total["fit"].solve()
    print("p held at %g: kT %.4g, kh/W_hover %.4g, kd %.4g, Cx Cy Cz %.4g %.4g %.4g"
          % (t["zero_thrust_pitch"], x[0], x[2], x[3], x[4], x[5], x[6]))
    print("validation F %.4f N" % math.sqrt(total["validation"].cost(x) / total["validation"].n))


def main():
    if "--hold-p" in sys.argv:
        hold_p()
        return
    for lock in ("final.lock", "final_nano.lock"):
        if (C.HERE / lock).exists():
            raise SystemExit("%s exists: the numbers are not changed after a final run" % lock)
    started = time.time()
    splits = {"neurobem": C.neurobem_split(), "nano": C.nano_split()}
    out = {"how": "python fit.py: least squares on m * recorded specific force, every sample, "
                  "seven numbers for model 4 and two for model 3, none below zero. fit_part is "
                  "fitted on the fit flights (for validation), frozen on fit and validation "
                  "flights together. Rules in notes.md.",
           "made": time.strftime("%Y-%m-%d %H:%M"),
           "reference_py_sha256": C.sha256(C.HERE.parent / "reference" / "reference.py"),
           "judged": {"model4": "model4_fitted", "model3": "model3_fitted"}}
    for data, split in splits.items():
        t = C.preset_type(PRESET[data])
        law = C.Law4(t)
        part = solve(data, split["fit"], t)
        every = solve(data, split["fit"] + split["validation"], t)
        spread = standard_errors(data, split["fit"] + split["validation"], t, every["model4"])
        entry = {"preset": PRESET[data],
                 "files": {k: sorted(Path(f).name for f in v) for k, v in split.items()},
                 "samples_fit": part["samples"], "samples_frozen": every["samples"],
                 "rotor_samples_cut_off": every["rotor_samples_cut_off"],
                 "law4_names": law.NAMES, "law4_fit_part": part["model4"],
                 "law4_frozen": every["model4"], "law4_jackknife_error": spread,
                 "fit_part": as_models(t, law, part), "frozen": as_models(t, law, every),
                 "probe": C.probe(t)}
        out[data] = entry
        print("\n%s (%s): %d fit samples, %d with validation, %d rotor samples cut off"
              % (data, PRESET[data], part["samples"], every["samples"],
                 every["rotor_samples_cut_off"]))
        published = numbers(t)
        a, b = numbers(entry["fit_part"]["model4_fitted"]), numbers(entry["frozen"]["model4_fitted"])
        for key in published:
            print("  %-20s published %-28s fit part %-36s frozen %s"
                  % (key, show(published[key]), show(a[key]), show(b[key])))
        print("  law numbers, frozen +- jackknife: " + ", ".join(
            "%s %.4g +- %.2g" % x for x in zip(law.NAMES, every["model4"], spread)))
        print("  model 3 (kT, drag 1/s): published %s, fit part %s, frozen %s"
              % (show(entry["frozen"]["model3_published"]), show(part["model3"]),
                 show(every["model3"])))
        print("  thrust only kT: fit part %.4g, frozen %.4g" % (part["thrust"], every["thrust"]))
    C.FITTED.write_text(json.dumps(out, indent=1), encoding="utf-8")
    print("\nwrote %s (%.0f s)" % (C.FITTED, time.time() - started))


def show(value):
    if isinstance(value, (list, tuple)):
        return "[%s]" % ", ".join("%.4g" % v for v in value)
    return "%.4g" % value


if __name__ == "__main__":
    main()
