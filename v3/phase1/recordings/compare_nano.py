"""The same comparison on the nano-drone benchmark (not part of pass mark 13).

    python compare_nano.py                  forces and 0.5 s prediction, train flights
    python compare_nano.py --final          the reserved test flights (melon), once

Needs fitted.json (fit.py). Columns: t 0, position 1-3, quaternion x y z w 4-7,
velocity 8-10 (world), body rates 11-13, motor speeds 14-17 (front right, back
right, back left, front left), specific force 18-20 (body).
"""

import argparse
import json
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))  # for python -I

import common as C  # noqa: E402
import compare_neurobem as N  # noqa: E402

ref = C.ref

MOTORS = (17, 16, 15, 14)  # model 4's order: front left, back left, back right, front right
HORIZONS = (1, 10, 50)     # steps of 10 ms, as the authors score them
SUBSTEPS = 2

# name: (force law, where the angular acceleration comes from)
RUNS = (("stay as you are", None, None),
        ("thrust only, rates held", "thrust_only", "held"),
        ("model 3 law preset, rates held", "model3_published", "held"),
        ("model 3 law fitted, rates held", "model3_fitted", "held"),
        ("model 4 preset, rates held", "model4_published", "held"),
        ("model 4 fitted, rates held", "model4_fitted", "held"),
        ("model 3 law fitted, model 4 torques", "model3_fitted", "model4_fitted"),
        ("model 4 preset", "model4_published", "model4_published"),
        ("model 4 fitted", "model4_fitted", "model4_fitted"))

# the authors' table (their test set): position, velocity, attitude, rates at 1, 10, 50
AUTHORS = (("stay as you are", (0.0143, 0.143, 0.680), (0.033, 0.318, 1.475),
            (0.0071, 0.069, 0.304), (0.080, 0.360, 0.884)),
           ("physics", (0.0013, 0.0126, 0.127), (0.008, 0.057, 0.578),
            (0.0011, 0.021, 0.254), (0.080, 0.360, 0.884)),
           ("physics + network (h=50)", (None, None, 0.112), (None, None, 0.556),
            (None, None, 0.231), (None, None, 0.598)))


def measured(models, row, before, after):
    """Force m a; torque J dw/dt + w x J w with dw/dt by central difference."""
    J, w = models["inertia"], row[11:14]
    gyro = ref.cross(w, (J[0] * w[0], J[1] * w[1], J[2] * w[2]))
    dt = after[0] - before[0]
    return ([models["mass"] * row[18 + k] for k in range(3)],
            [J[k] * (after[11 + k] - before[11 + k]) / dt + gyro[k] for k in range(3)])


def as_neurobem(row):
    """The row laid out as compare_neurobem.predict expects it, so that both sets
    go through the very same force laws."""
    q = (row[7], row[4], row[5], row[6])
    out = [0.0] * 29
    out[4:7] = row[11:14]
    out[14:17] = ref.to_body(q, row[8:11])
    for column, source in zip(N.MOTORS, MOTORS):
        out[column] = row[source]
    return out


def law_force(models, law, q, vel, w, speeds, squares):
    """One force law on a predicted state, body axes."""
    if law == "thrust_only":
        return (0.0, 0.0, models["thrust_only"] * squares)
    v = ref.to_body(q, vel)
    if law.startswith("model3"):
        return C.law3(models["mass"], models[law][0], models[law][1], v, speeds)
    return ref.rotor_model(models[law], v, w, speeds)[0]


def predict_state(models, law, turn, rows, start, sums, name):
    """From the true state at `start`, up to 50 steps on the recorded motor
    speeds (the mean of the step's two samples). Adds the errors at HORIZONS."""
    row = rows[start]
    pos, vel = tuple(row[1:4]), tuple(row[8:11])
    q = ref.q_unit((row[7], row[4], row[5], row[6]))
    w = tuple(row[11:14])
    mass = models["mass"]
    h = 0.01 / SUBSTEPS
    for step in range(1, HORIZONS[-1] + 1):
        if law is not None:
            a, b = rows[start + step - 1], rows[start + step]
            speeds = [0.5 * (a[i] + b[i]) for i in MOTORS]
            squares = sum(s * s for s in speeds)
            for k in range(SUBSTEPS):
                force = law_force(models, law, q, vel, w, speeds, squares)
                accel = ref.to_world(q, [f / mass for f in force])
                accel = (accel[0], accel[1], accel[2] - C.G)
                new = ref.add(vel, ref.scale(accel, h))
                pos = ref.add(pos, ref.scale(ref.add(vel, new), 0.5 * h))
                if turn == "held":
                    q = ref.q_unit(ref.q_mul(q, ref.q_from_rate(w, h)))
                else:
                    t = models[turn]
                    _, torque, _ = ref.rotor_model(t, ref.to_body(q, vel), w, speeds)
                    # mirrored spin directions, as in compare_neurobem
                    spins = ref.spin_directions(t)
                    reaction = sum(s * t["torque_coeff"] * x * x for s, x in zip(spins, speeds))
                    torque = (torque[0], torque[1], torque[2] + 2.0 * reaction)
                    before = -ref.rotor_momentum(t, [a[i] for i in MOTORS])
                    after = -ref.rotor_momentum(t, [b[i] for i in MOTORS])
                    part = 1.0 / SUBSTEPS
                    change = after - before
                    q, w = ref.rotate_step(q, w, torque, t["inertia"], h,
                                           before + change * k * part,
                                           before + change * (k + 1) * part)
                vel = new
        if step in HORIZONS:
            true = rows[start + step]
            q_true = ref.q_unit((true[7], true[4], true[5], true[6]))
            dot = abs(sum(x * y for x, y in zip(q, q_true)))
            total = sums[(name, step)]
            total[0] += math.dist(pos, true[1:4])
            total[1] += math.dist(vel, true[8:11])
            total[2] += 2.0 * math.acos(min(dot, 1.0))
            total[3] += math.dist(w, true[11:14])
            total[4] += 1


def evaluate(job):
    path, models, final, runs, stride = job
    _, rows = C.read_rows(path, final=final)
    force = {m: C.Errors() for m in N.MODELS}
    torque = {m: C.Errors() for m in N.TORQUE_MODELS}
    law4 = C.Law4(models["model4_published"])
    for before, row, after in zip(rows, rows[1:], rows[2:]):
        f, m = measured(models, row, before, after)
        guess = N.predict(models, law4, as_neurobem(row))
        for name in N.MODELS:
            g = guess[name][0]
            force[name].add(f[0] - g[0], f[1] - g[1], f[2] - g[2])
        for name in N.TORQUE_MODELS:
            g = guess[name][1]
            torque[name].add(m[0] - g[0], m[1] - g[1], m[2] - g[2])
    sums = {(name, h): [0.0] * 4 + [0] for name, _, _ in runs for h in HORIZONS}
    for start in range(0, len(rows) - HORIZONS[-1], stride):
        for name, law, turn in runs:
            predict_state(models, law, turn, rows, start, sums, name)
    return force, torque, sums


def run(files, models, final=False, runs=RUNS, stride=1):
    total = {"force": {m: C.Errors() for m in N.MODELS},
             "torque": {m: C.Errors() for m in N.TORQUE_MODELS}}
    sums = {}
    for force, torque, part in C.pool_map(evaluate, [(str(f), models, final, runs, stride)
                                                     for f in files]):
        for name, errors in force.items():
            total["force"][name].merge(errors)
        for name, errors in torque.items():
            total["torque"][name].merge(errors)
        for key, values in part.items():
            sums[key] = [a + b for a, b in zip(sums.get(key, [0] * 5), values)]
    horizons = {name: {h: [sums[(name, h)][k] / max(sums[(name, h)][4], 1) for k in range(4)]
                       for h in HORIZONS} for name, _, _ in runs}
    starts = sums[(runs[0][0], 1)][4]
    return N.rows_of(total), horizons, starts


def show(rows, horizons, starts, authors=False):
    lines = [N.table(rows, digits=4), "", "prediction from %d start times, mean error at 10 / 100 / 500 ms"
             % starts,
             "%-37s %-23s %-23s %-23s %s" % ("", "position m", "velocity m/s",
                                             "attitude rad", "rates rad/s")]

    def line(name, groups):
        cells = [" ".join("%7s" % ("-" if x is None else "%.4f" % x) for x in g) for g in groups]
        return "%-37s %s" % (name, "  ".join(cells))

    for name, values in horizons.items():
        lines.append(line(name, [[values[h][k] for h in HORIZONS] for k in range(4)]))
    if authors:
        lines.append("the authors' published results on the same test flights:")
        lines.extend(line(a[0], a[1:]) for a in AUTHORS)
    return "\n".join(lines)


def final_run(files, models, out_dir, lock=None, final=True):
    if lock is not None:
        try:
            with open(lock, "x", encoding="utf-8") as f:
                f.write("--final started %s\n" % time.strftime("%Y-%m-%d %H:%M:%S"))
        except FileExistsError:
            raise SystemExit("--final has been run already (%s). Refused." % lock)
    rows, horizons, starts = run(files, models, final=final)
    text = "nano-drone benchmark, %d flights\n%s" % (len(files),
                                                     show(rows, horizons, starts, authors=True))
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    store = {"flights": sorted(Path(f).name for f in files), "forces": rows,
             "prediction_pos_vel_att_rates": horizons, "start_times": starts,
             "authors": AUTHORS, "frozen_models": models}
    (out_dir / "final_nano.json").write_text(json.dumps(store, indent=1), encoding="utf-8")
    (out_dir / "final_nano.txt").write_text(text + "\n", encoding="utf-8")
    print(text)
    return rows, horizons


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--final", action="store_true")
    args = parser.parse_args()
    started = time.time()
    fitted = N.load_fitted()["nano"]
    if args.final:
        lock = C.HERE / "final_nano.lock"
        if lock.exists():
            raise SystemExit("--final has been run already (%s). Refused." % lock)
        files = sorted(C.NANO_TEST.glob("*.csv"))
        if len(files) != 3:
            raise SystemExit("expected the 3 test flights, found %d: nothing run" % len(files))
        final_run(files, fitted["frozen"], C.HERE, lock=lock)
    else:
        split = C.nano_split()
        print("\nVALIDATION flights (run 4), numbers from runs 1 to 3")
        print(show(*run(split["validation"], fitted["fit_part"])))
        print("\nFROZEN numbers, all train flights (forces only matter here; every start time)")
        print(show(*run(split["fit"] + split["validation"], fitted["frozen"], stride=5)))
    print("(%.0f s)" % (time.time() - started))


if __name__ == "__main__":
    main()
