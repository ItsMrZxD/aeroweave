"""Tracker: detections in, steady tracks out (docs/p4c-spec.md, P4c).

Follows what the sensors report, so that a protected zone can be watched: one
confirmed track per drone through noise and short gaps, none for false alarms.
Pure Python, online, no random numbers: the same detections give the same tracks.

Limit: under heavy clutter (more than ~0.3 false alarms per sensor per step) a few
false tracks can confirm close to a sensor, where the short range makes the
converted covariance small enough that random alarms gate together. Because confirmed
tracks are matched before tentative ones, a confirmed ghost in that regime can also
capture a real intruder's detection and starve its track, not merely add a spurious
one (review 2, docs/review-2-response.md P5). Clutter-density gating (PDA) is the real
remedy and is out of scope here; P4d's classifier and P4e's false-track metric deal
with it downstream.

    tracker = Tracker([sensor_from(s) for s in scenario["sensors"]])
    tracker.step(t, detections)        # every control step, also an empty one
    -> the confirmed tracks

It reads a Detection's sensor, bearing, elevation and range, never `drone` or
`false` (those are for scoring).

Filter: constant velocity Kalman filter (Sarkka, "Bayesian Filtering and
Smoothing", ch. 4), state [position..., velocity...]. Two ways to use a polar
detection (TrackerConfig.measurement):
    "convert" (default)  to a Cartesian position with covariance J R_polar J^T
    "ekf"                keep it polar and linearise at each update (ch. 5)

Several sensors are taken one after another within a step, so a track can have
one detection from each of them, and two sensors on one drone give one track.
Within a sensor's detections, confirmed tracks are matched before tentative
ones, so a new, uncertain track cannot take a steady track's detection.
"""

import math
from dataclasses import dataclass, field, replace
from operator import mul

from .sensors_defense import Sensor, cfar

TENTATIVE, CONFIRMED, DELETED = "tentative", "confirmed", "deleted"

# Chi-square 99 % points for 2 and 3 degrees of freedom.
GATES = {2: 9.21, 3: 11.34}
MIN_ANGLE_SIGMA = 1e-3      # rad: a sensor without noise still gets a covariance
MIN_RANGE_SIGMA = 0.05      # m
_MIN_DISTANCE = 1e-3        # m


@dataclass
class TrackerConfig:
    dt: float = 0.02                # s, used when t does not advance
    dim: int = 3                    # 3 on model 3, 2 on models 1 and 2
    process_noise: float = 2.0      # q, acceleration noise density, m^2/s^3
    angle_noise: float = 0.02       # rad, for a sensor given as a pose only
    range_noise: float = 0.5        # m, the same
    gate: float = None              # squared Mahalanobis distance; None: GATES[dim]
    n_confirm: int = 4              # confirmed after this many steps with a hit
    m_window: int = 6               # ... within this many steps
    max_coast: int = 25             # steps a confirmed track lives without a hit
    measurement: str = "convert"    # "convert" | "ekf"
    init_speed_sigma: float = 10.0  # m/s, how unknown a new track's velocity is
    record_nis: bool = False        # keep each update's NIS (y^T S^-1 y) for a
    #                                 consistency check; off by default, no cost


@dataclass
class Track:
    id: int                         # None until confirmed, then it never changes
    state: list                     # [x, y, (z,) vx, vy, (vz)]
    cov: list                       # covariance, list of rows
    status: str                     # "tentative" | "confirmed" | "deleted"
    hits: int                       # detections associated, total
    misses: int                     # steps in a row without one
    age: int                        # steps since it was made
    last_t: float
    window: list = field(default_factory=list)  # hit or not, last m_window steps
    serial: int = 0                 # order of creation, for tie-breaks

    @property
    def position(self):
        return tuple(self.state[:len(self.state) // 2])

    @property
    def velocity(self):
        return tuple(self.state[len(self.state) // 2:])


# --- small matrices (lists of rows) ---------------------------------------------

def _matmul(a, b):
    columns = list(zip(*b))
    return [[sum(map(mul, row, column)) for column in columns] for row in a]


def _transpose(a):
    return [list(column) for column in zip(*a)]


def _add(a, b):
    return [[x + y for x, y in zip(r, s)] for r, s in zip(a, b)]


def _scale(a, k):
    return [[x * k for x in row] for row in a]


def _diag(values):
    return [[v if i == j else 0.0 for j in range(len(values))]
            for i, v in enumerate(values)]


def _inverse(a):
    """Of a 2x2 or 3x3 matrix, by the adjugate."""
    if len(a) == 2:
        (p, q), (r, s) = a
        det = p * s - q * r
        return [[s / det, -q / det], [-r / det, p / det]]
    (p, q, r), (s, t, u), (v, w, x) = a
    c0, c1, c2 = t * x - u * w, u * v - s * x, s * w - t * v
    det = p * c0 + q * c1 + r * c2
    return [[c0 / det, (r * w - q * x) / det, (q * u - r * t) / det],
            [c1 / det, (p * x - r * v) / det, (r * s - p * u) / det],
            [c2 / det, (q * v - p * w) / det, (p * t - q * s) / det]]


# --- assignment -----------------------------------------------------------------

def _hungarian(cost):
    """Rectangular assignment of rows to columns with the least total cost
    (Kuhn-Munkres with potentials, O(n^3)). math.inf marks a pair that is not
    allowed; as many allowed pairs as possible are made. -> [(row, col)] in row
    order. Deterministic: on a tie the earlier row and column win."""
    rows = len(cost)
    cols = len(cost[0]) if rows else 0
    if not rows or not cols:
        return []
    # Dearer than any set of allowed pairs; also pads the matrix to square.
    big = 2.0 * sum(abs(c) for row in cost for c in row if c != math.inf) + 1.0
    n = max(rows, cols)
    a = [[cost[i][j] if i < rows and j < cols and cost[i][j] != math.inf else big
          for j in range(n)] for i in range(n)]
    # 1-based: row 0 / column 0 are the algorithm's start marker.
    u, v = [0.0] * (n + 1), [0.0] * (n + 1)
    owner, way = [0] * (n + 1), [0] * (n + 1)
    for i in range(1, n + 1):
        owner[0] = i
        j0 = 0
        slack = [math.inf] * (n + 1)
        used = [False] * (n + 1)
        while owner[j0]:
            used[j0] = True
            i0, delta, j1 = owner[j0], math.inf, 0
            for j in range(1, n + 1):
                if used[j]:
                    continue
                reduced = a[i0 - 1][j - 1] - u[i0] - v[j]
                if reduced < slack[j]:
                    slack[j], way[j] = reduced, j0
                if slack[j] < delta:
                    delta, j1 = slack[j], j
            for j in range(n + 1):
                if used[j]:
                    u[owner[j]] += delta
                    v[j] -= delta
                else:
                    slack[j] -= delta
            j0 = j1
        while j0:
            owner[j0] = owner[way[j0]]
            j0 = way[j0]
    return sorted((owner[j] - 1, j - 1) for j in range(1, cols + 1)
                  if owner[j] <= rows and cost[owner[j] - 1][j - 1] != math.inf)


# --- measurements ---------------------------------------------------------------

@dataclass
class _Measurement:
    origin: tuple       # the sensor's position
    position: list      # the detection as a Cartesian position
    position_cov: list
    polar: list         # [range, bearing, (elevation)]
    polar_cov: list


def _convert(origin, distance, bearing, elevation, range_sigma, angle_sigma, dim):
    """(position, covariance) of a polar detection. The covariance is the
    linearisation R = J diag(range, angle, angle sigmas squared) J^T, with J the
    Jacobian of
        p = origin + r (cos el cos az, cos el sin az, sin el)
    by (r, az, el):
        [cos el cos az,  -r cos el sin az,  -r sin el cos az]
        [cos el sin az,   r cos el cos az,  -r sin el sin az]
        [sin el,          0,                 r cos el       ]
    In 2D el is 0 and the last row and column go."""
    el = elevation if dim == 3 else 0.0
    ce, se = math.cos(el), math.sin(el)
    ca, sa = math.cos(bearing), math.sin(bearing)
    unit = (ce * ca, ce * sa, se)
    jacobian = [[ce * ca, -distance * ce * sa, -distance * se * ca],
                [ce * sa, distance * ce * ca, -distance * se * sa],
                [se, 0.0, distance * ce]]
    jacobian = [row[:dim] for row in jacobian[:dim]]
    variances = [range_sigma ** 2, angle_sigma ** 2, angle_sigma ** 2][:dim]
    cov = _matmul(_matmul(jacobian, _diag(variances)), _transpose(jacobian))
    for k in range(dim):        # straight up, J loses a direction
        cov[k][k] += MIN_RANGE_SIGMA ** 2
    return [origin[k] + distance * unit[k] for k in range(dim)], cov


def _polar_of(position, origin):
    """h(x): ([range, bearing, (elevation)], its Jacobian by the position)."""
    rel = [p - o for p, o in zip(position, origin)]
    dx, dy = rel[0], rel[1]
    flat = max(math.hypot(dx, dy), _MIN_DISTANCE)
    distance = max(math.hypot(*rel), _MIN_DISTANCE)
    values = [distance, math.atan2(dy, dx)]
    rows = [[c / distance for c in rel], [-dy / flat ** 2, dx / flat ** 2]]
    if len(rel) == 3:
        dz = rel[2]
        values.append(math.atan2(dz, math.hypot(dx, dy)))
        rows[1].append(0.0)
        rows.append([-dx * dz / (distance ** 2 * flat),
                     -dy * dz / (distance ** 2 * flat), flat / distance ** 2])
    return values, rows


# --- the tracker ----------------------------------------------------------------

class Tracker:
    """`sensors`: Sensors, or {sensor_id: Sensor or its (x, y, z)}. A Sensor
    brings its own noise (and cfar curve); a bare position uses the config's.
    `tracks` holds every live track, tentative ones too."""

    def __init__(self, sensors, config=None):
        self.config = c = config or TrackerConfig()
        if c.dim not in (2, 3):
            raise ValueError(f"dim must be 2 or 3, not {c.dim!r}")
        if c.measurement not in ("convert", "ekf"):
            raise ValueError(f"measurement must be 'convert' or 'ekf', "
                             f"not {c.measurement!r}")
        if not 1 <= c.n_confirm <= c.m_window:
            raise ValueError("need 1 <= n_confirm <= m_window")
        self.gate = GATES[c.dim] if c.gate is None else c.gate
        if not isinstance(sensors, dict):
            sensors = {s.id: s for s in sensors}
        self.sensors = dict(sensors)
        self._order = {sensor_id: i for i, sensor_id in enumerate(self.sensors)}
        self.reset()

    def reset(self):
        self.tracks = []
        self._t = None
        self._made = 0
        self._next_id = 1
        # (nis, dof, status) per Kalman update when config.record_nis is on.
        # nis = y^T S^-1 y is the squared Mahalanobis distance of the innovation;
        # dof is the measurement dimension. For a consistent filter each nis is a
        # chi-square(dof) draw, so the mean over N updates lies near dof.
        self.nis_log = []

    def step(self, t, detections):
        """Take one step's detections. -> the confirmed tracks, copies, by id."""
        c = self.config
        if self._t is not None and t < self._t:
            raise ValueError(f"time went back: {t} after {self._t}")
        groups = {}
        for d in detections:
            if d.sensor not in self._order:
                raise ValueError(f"detection from unknown sensor {d.sensor!r}")
            groups.setdefault(self._order[d.sensor], []).append(self._measure(d))
        dt = c.dt if self._t is None or t == self._t else t - self._t
        self._t = t
        for track in self.tracks:
            self._predict(track, dt)
            track.last_t = t
            track.age += 1
            track.window = (track.window + [False])[-c.m_window:]
        for order in sorted(groups):
            self._associate(t, groups[order])
        for track in self.tracks:
            track.misses = 0 if track.window[-1] else track.misses + 1
            if track.status == TENTATIVE:
                if sum(track.window) >= c.n_confirm:
                    track.status = CONFIRMED
                    track.id = self._next_id
                    self._next_id += 1
                elif track.age + 1 >= c.m_window:
                    track.status = DELETED
            elif track.misses > c.max_coast:
                track.status = DELETED
        self.tracks = [k for k in self.tracks if k.status != DELETED]
        return tuple(
            replace(k, state=list(k.state), cov=[list(row) for row in k.cov],
                    window=list(k.window))
            for k in sorted((k for k in self.tracks if k.status == CONFIRMED),
                            key=lambda k: k.id))

    def run(self, detections_by_step):
        """Start afresh and step through [(t, detections), ...] in time order.
        -> [(t, confirmed tracks), ...]"""
        self.reset()
        return [(t, self.step(t, detections)) for t, detections in detections_by_step]

    # --- inside -----------------------------------------------------------------

    def _measure(self, d):
        c = self.config
        sensor = self.sensors[d.sensor]
        range_sigma, angle_sigma = c.range_noise, c.angle_noise
        if isinstance(sensor, Sensor):
            origin = (sensor.x, sensor.y, sensor.z)
            scale = (cfar(d.range, sensor)[1]
                     if sensor.detection == "cfar" else 1.0)
            range_sigma = sensor.range_noise * scale
            angle_sigma = sensor.angle_noise * scale
        else:
            origin = tuple(sensor)
        origin = origin[:c.dim]
        range_sigma = max(range_sigma, MIN_RANGE_SIGMA)
        angle_sigma = max(angle_sigma, MIN_ANGLE_SIGMA)
        position, cov = _convert(origin, d.range, d.bearing, d.elevation,
                                 range_sigma, angle_sigma, c.dim)
        polar = [d.range, d.bearing, d.elevation][:c.dim]
        variances = [range_sigma ** 2, angle_sigma ** 2, angle_sigma ** 2]
        return _Measurement(origin, position, cov, polar, _diag(variances[:c.dim]))

    def _predict(self, track, dt):
        """x = F x, P = F P F^T + Q, with white-noise acceleration for Q."""
        dim, q = self.config.dim, self.config.process_noise
        n = 2 * dim
        f = [[1.0 if i == j else dt if j == i + dim else 0.0 for j in range(n)]
             for i in range(n)]
        noise = [[0.0] * n for _ in range(n)]
        for k in range(dim):
            noise[k][k] = q * dt ** 3 / 3
            noise[k][k + dim] = noise[k + dim][k] = q * dt ** 2 / 2
            noise[k + dim][k + dim] = q * dt
        track.state = [sum(a * x for a, x in zip(row, track.state)) for row in f]
        track.cov = _add(_matmul(_matmul(f, track.cov), _transpose(f)), noise)

    def _innovation(self, track, m):
        """(innovation y, H, S, S^-1, squared Mahalanobis distance)."""
        dim = self.config.dim
        position = track.state[:dim]
        if self.config.measurement == "ekf":
            expected, jacobian = _polar_of(position, m.origin)
            y = [z - e for z, e in zip(m.polar, expected)]
            y[1:] = [math.remainder(a, 2 * math.pi) for a in y[1:]]
            h = [row + [0.0] * dim for row in jacobian]
            noise = m.polar_cov
        else:
            y = [z - x for z, x in zip(m.position, position)]
            h = [[1.0 if j == i else 0.0 for j in range(2 * dim)] for i in range(dim)]
            noise = m.position_cov
        s = _add(_matmul(_matmul(h, track.cov), _transpose(h)), noise)
        inverse = _inverse(s)
        distance = sum(a * sum(b * x for b, x in zip(row, y))
                       for a, row in zip(y, inverse))
        return y, h, s, inverse, distance

    def _update(self, track, m):
        """K = P H^T S^-1, x = x + K y, P = P - K S K^T."""
        y, h, s, inverse, nis = self._innovation(track, m)
        if self.config.record_nis:
            self.nis_log.append((nis, len(y), track.status))
        gain = _matmul(_matmul(track.cov, _transpose(h)), inverse)
        track.state = [x + sum(k * v for k, v in zip(row, y))
                       for x, row in zip(track.state, gain)]
        cov = _add(track.cov, _scale(_matmul(_matmul(gain, s), _transpose(gain)), -1.0))
        track.cov = _scale(_add(cov, _transpose(cov)), 0.5)     # keep it symmetric
        track.hits += 1
        track.window[-1] = True

    def _associate(self, t, measurements):
        """Match one sensor's measurements to the tracks; the rest make new ones."""
        free = list(range(len(measurements)))
        # Both lists are made before any update, in order of creation.
        for status in (CONFIRMED, TENTATIVE):
            tracks = [k for k in self.tracks if k.status == status]
            if not tracks or not free:
                continue
            cost = []
            for track in tracks:
                distances = [self._innovation(track, measurements[j])[4] for j in free]
                cost.append([d if d <= self.gate else math.inf for d in distances])
            taken = set()
            for i, j in _hungarian(cost):
                self._update(tracks[i], measurements[free[j]])
                taken.add(free[j])
            free = [j for j in free if j not in taken]
        for j in free:
            self._new_track(t, measurements[j])

    def _new_track(self, t, m):
        dim = self.config.dim
        cov = [[0.0] * (2 * dim) for _ in range(2 * dim)]
        for i in range(dim):
            cov[i][:dim] = m.position_cov[i]
            cov[i + dim][i + dim] = self.config.init_speed_sigma ** 2
        self.tracks.append(Track(
            None, list(m.position) + [0.0] * dim, cov, TENTATIVE, hits=1, misses=0,
            age=0, last_t=t, window=[True], serial=self._made))
        self._made += 1
