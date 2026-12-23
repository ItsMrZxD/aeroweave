"""What the recording scripts share: where the data is, which files are reserved,
reading them, sums for errors and least squares, and the force laws.

The recordings carry no licence. Nothing here writes a sample of them anywhere:
only sums, errors and fitted numbers leave this process.

All scripts also run with `python -I` (the data is downloaded, untrusted text),
so they add their own folders to the import path by hand.
"""

import hashlib
import json
import math
import multiprocessing
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
for folder in (HERE, HERE.parent / "reference"):
    if str(folder) not in sys.path:
        sys.path.insert(0, str(folder))

import reference as ref  # noqa: E402  the physics under test

DATA = REPO / "build" / "v3" / "recordings"
OUT = REPO / "build" / "v3" / "recordings_out"
NEUROBEM = DATA / "neurobem" / "tuning"
EXAM = DATA / "neurobem" / "exam"
NANO_TRAIN = DATA / "nano" / "train"
NANO_TEST = DATA / "nano" / "test"
TESTSET = DATA / "neurobem" / "zip" / "testset.txt"
PRESETS = HERE.parent / "presets" / "presets.json"
FITTED = HERE / "fitted.json"

G = 9.81
RHO = 1.225
WORKERS = 4  # plus this process: 5, others are using the PC


# --------------------------------------------------------------------------
# The exam files
# --------------------------------------------------------------------------

def test_segment_names():
    """The names the authors list as their test set (not the files themselves)."""
    if not TESTSET.is_file():
        return set()
    return {"merged_%s.csv" % line.strip()
            for line in TESTSET.read_text().split() if line.strip()}


def is_reserved(path):
    """True for a NeuroBEM exam segment or a nano-drone test flight, wherever it
    has been put: by folder, and for NeuroBEM also by name."""
    path = Path(path).resolve()
    folders = [p.lower() for p in path.parts[:-1]]
    if "exam" in folders or ("nano" in folders and "test" in folders):
        return True
    return path.name in test_segment_names()


def guard(path, final=False):
    if is_reserved(path) and not final:
        raise PermissionError("reserved for --final, not opened: %s" % path)
    return path


def flight_of(name):
    """merged_2021-02-03-13-43-38_seg_1.csv -> 2021-02-03-13-43-38"""
    return Path(name).stem.replace("merged_", "").split("_seg_")[0]


# --------------------------------------------------------------------------
# The split. Written down before any fitting (notes.md, "The split").
# --------------------------------------------------------------------------

def neurobem_split():
    """Flights with a segment in the authors' test set are left out altogether
    (amendment 4: tuning may use only the other flights). The rest, sorted by
    name and numbered from 0: number % 3 == 2 validates, the others fit."""
    files = sorted(NEUROBEM.glob("*.csv"))
    shared = {flight_of(n) for n in test_segment_names()}
    flights = sorted({flight_of(f.name) for f in files} - shared)
    validation = set(flights[2::3])
    out = {"fit": [], "validation": [], "left_out": []}
    for f in files:
        flight = flight_of(f.name)
        key = ("left_out" if flight in shared
               else "validation" if flight in validation else "fit")
        out[key].append(str(f))
    return out


def nano_split():
    """Run 4 of each manoeuvre validates, runs 1 to 3 fit. A file is a flight."""
    files = sorted(NANO_TRAIN.glob("*.csv"))
    return {"fit": [str(f) for f in files if not f.stem.endswith("run4")],
            "validation": [str(f) for f in files if f.stem.endswith("run4")]}


def read_rows(path, final=False):
    """All samples of one file as lists of floats, after the header line."""
    guard(path, final)
    with open(path, "r", encoding="ascii") as f:
        header = f.readline().strip().split(",")
        rows = [list(map(float, line.split(","))) for line in f if line.strip()]
    return header, rows


def pool_map(function, jobs, workers=WORKERS):
    if workers <= 1 or len(jobs) <= 1:
        return [function(j) for j in jobs]
    with multiprocessing.Pool(min(workers, len(jobs))) as pool:
        return pool.map(function, jobs, chunksize=1)


# --------------------------------------------------------------------------
# Error sums
# --------------------------------------------------------------------------

class Errors:
    """Sums of an error vector, per axis."""

    def __init__(self):
        self.n = 0
        self.sq = [0.0, 0.0, 0.0]
        self.sum = [0.0, 0.0, 0.0]

    def add(self, ex, ey, ez):
        self.n += 1
        self.sq[0] += ex * ex
        self.sq[1] += ey * ey
        self.sq[2] += ez * ez
        self.sum[0] += ex
        self.sum[1] += ey
        self.sum[2] += ez

    def merge(self, other):
        self.n += other.n
        for i in range(3):
            self.sq[i] += other.sq[i]
            self.sum[i] += other.sum[i]

    def table(self):
        """The authors' columns: per-axis RMS of x and y together, z, and all
        three axes together; and the mean error (bias) per axis."""
        n = max(self.n, 1)
        return {"xy": math.sqrt((self.sq[0] + self.sq[1]) / (2 * n)),
                "z": math.sqrt(self.sq[2] / n),
                "all": math.sqrt(sum(self.sq) / (3 * n)),
                "x": math.sqrt(self.sq[0] / n),
                "y": math.sqrt(self.sq[1] / n),
                "bias": [s / n for s in self.sum],
                "n": self.n}


# --------------------------------------------------------------------------
# Least squares with sums, parameters not below zero
# --------------------------------------------------------------------------

class Normal:
    """X'X, X'y and y'y for rows that each touch a few of the parameters."""

    def __init__(self, size):
        self.a = [[0.0] * size for _ in range(size)]
        self.b = [0.0] * size
        self.yy = 0.0
        self.n = 0

    def row(self, columns, values, y):
        a, b = self.a, self.b
        for i, vi in zip(columns, values):
            line = a[i]
            for j, vj in zip(columns, values):
                line[j] += vi * vj
            b[i] += vi * y
        self.yy += y * y
        self.n += 1

    def merge(self, other):
        for i in range(len(self.b)):
            for j in range(len(self.b)):
                self.a[i][j] += other.a[i][j]
            self.b[i] += other.b[i]
        self.yy += other.yy
        self.n += other.n

    def cost(self, x):
        """Sum of squared residuals at x."""
        size = len(x)
        return (self.yy - 2.0 * sum(self.b[i] * x[i] for i in range(size))
                + sum(x[i] * self.a[i][j] * x[j]
                      for i in range(size) for j in range(size)))

    def solve(self):
        """The best x with every entry >= 0. With so few parameters every set of
        entries held at zero can simply be tried."""
        size = len(self.b)
        # columns differ by many orders of magnitude: solve in scaled units
        scale = [math.sqrt(self.a[i][i]) or 1.0 for i in range(size)]
        best, best_gain = [0.0] * size, 0.0
        for mask in range(1, 1 << size):
            free = [i for i in range(size) if mask >> i & 1]
            m = [[self.a[i][j] / scale[i] / scale[j] for j in free]
                 + [self.b[i] / scale[i]] for i in free]
            z = gauss(m)
            if z is None or min(z) < 0.0:
                continue
            gain = sum(z[k] * self.b[i] / scale[i] for k, i in enumerate(free))
            if gain > best_gain:
                best_gain = gain
                best = [0.0] * size
                for k, i in enumerate(free):
                    best[i] = z[k] / scale[i]
        return best


def gauss(m):
    """Solve the augmented matrix m in place; None if it is singular."""
    n = len(m)
    for c in range(n):
        p = max(range(c, n), key=lambda r: abs(m[r][c]))
        if abs(m[p][c]) < 1e-12:
            return None
        m[c], m[p] = m[p], m[c]
        for r in range(c + 1, n):
            f = m[r][c] / m[c][c]
            for k in range(c, n + 1):
                m[r][k] -= f * m[c][k]
    x = [0.0] * n
    for r in range(n - 1, -1, -1):
        x[r] = (m[r][n] - sum(m[r][k] * x[k] for k in range(r + 1, n))) / m[r][r]
    return x


# --------------------------------------------------------------------------
# The drone types and the force laws
# --------------------------------------------------------------------------

def preset_type(name):
    """A preset as the reference reads a drone type."""
    params = json.loads(PRESETS.read_text(encoding="utf-8"))["presets"][name]["params"]
    changes, rotors = {}, {"layout": "x"}
    for key, entry in params.items():
        value = entry["value"]
        if key in ("arm", "radius"):
            rotors[key] = value
        elif key == "rotor_count":
            rotors["count"] = value
        elif not key.startswith("battery."):
            changes[key] = value
    changes["rotors"] = rotors
    return ref.drone_type(changes)


class Law4:
    """Model 4's force, split into seven numbers times seven known quantities:
    kT, kT/p, kh/W_hover, kd, Cx, Cy, Cz. Everything that multiplies them depends
    only on the sample, because v0 does not depend on any of them."""

    NAMES = ("kT", "kT_over_p", "kh_over_whover", "kd", "Cx", "Cy", "Cz")

    def __init__(self, t):
        self.mass = t["mass"]
        self.hubs = [(h[0], h[1]) for h in ref.rotor_positions(t)]
        self.v0 = ref.hover_downwash(t, RHO, G)

    def rows(self, v, w, speeds, theta=None):
        """The regressors of the x, y and z force. With theta given, a rotor whose
        thrust would be below zero is left out of z, as the model cuts it off."""
        vx, vy, vz = v
        wx, wy, wz = w
        four = 4.0 * self.v0 * self.v0
        squares = axial = lift = wux = wuy = 0.0
        clipped = 0
        for (hx, hy), s in zip(self.hubs, speeds):
            ux = vx - wz * hy
            uy = vy + wz * hx
            uz = vz + wx * hy - wy * hx
            level = ux * ux + uy * uy
            f = level / (1.0 + level / four)
            wux += s * ux
            wuy += s * uy
            if theta and (theta[0] * s * s - theta[1] * s * uz + theta[2] * s * f) < 0.0:
                clipped += 1
                continue
            squares += s * s
            axial += s * uz
            lift += s * f
        q = -0.5 * RHO * math.sqrt(vx * vx + vy * vy + vz * vz)
        return ((-wux, q * vx), (-wuy, q * vy),
                (squares, -axial, lift, q * vz), clipped)

    X, Y, Z = (3, 4), (3, 5), (0, 1, 2, 6)  # which numbers each axis uses

    def type_with(self, t, theta):
        """The same drone with these seven numbers, for the reference's model."""
        out = dict(t)
        out["thrust_coeff"] = theta[0]
        out["zero_thrust_pitch"] = theta[0] / max(theta[1], theta[0] * 1e-6)
        out["rotor_drag"] = theta[3]
        out["drag_area"] = [theta[4], theta[5], theta[6]]
        w_hover = math.sqrt(t["mass"] * G / (len(self.hubs) * theta[0]))
        out["translational_lift"] = theta[2] * w_hover
        return out


def law3(mass, kt, drag, v, speeds):
    """Model 3's force law given motor speeds (amendment 4)."""
    k = -drag * mass
    return (k * v[0], k * v[1], kt * sum(s * s for s in speeds) + k * v[2])


def probe(t):
    """The reference's force and torque on a few fixed states. Stored with the
    fitted numbers, so a later change to the physics cannot go unnoticed."""
    out = []
    for v, w, s in (((0, 0, 0), (0, 0, 0), (1000, 1000, 1000, 1000)),
                    ((9, -4, 3), (2, -3, 1), (900, 1200, 1500, 700)),
                    ((-15, 7, -6), (-6, 5, -4), (2000, 300, 1100, 1700))):
        force, torque, _ = ref.rotor_model(t, v, w, s)
        out.extend(force)
        out.extend(torque)
    return out


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()
