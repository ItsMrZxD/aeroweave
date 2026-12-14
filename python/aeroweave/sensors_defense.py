"""Detection sensors: ground posts that watch for drones (docs/p4b-spec.md, P4b).

Sensors protect a zone by detecting drones and do nothing else. Each control step
they read the true states and give a noisy list of Detections: no team, no truth
position, and sometimes a miss or a false alarm. Pure Python above the engine.

    field = SensorField(scenario, seed)
    run(scenario, controller, seed, hooks=[field])
    field.detections

TeamRunner does this by itself for a scenario with "sensors", and writes
detections.jsonl to the run folder.

A Detection's `drone` and `false` say what was really there. They are for scoring;
a tracker or a defender must not read them.

Angles in radians, 0 = +x, counter-clockwise; elevation 0 = level. On models 1
and 2 height is ignored: elevation is 0 and obstacles have no top.

Two detection modes:
    "flat" (default)  a visible drone is missed with miss_prob; angle_noise and
                      range_noise are the error sigmas.
    "cfar"            detection probability and error come from the distance, see
                      cfar(); angle_noise and range_noise are the sigmas at SNR 1.
In both, false alarms come at false_alarm_rate per step (Poisson).
"""

import json
import math
from dataclasses import dataclass, fields

from .runner import _rng
from .scenario import load_scenario
from .types import DRONE_ACTIVE
from .worldfile import resolve_scenario, voxel_grid


@dataclass(frozen=True)
class Sensor:
    id: object
    type: str                       # "radar" | "camera" | "acoustic"
    x: float
    y: float
    z: float = 0.0
    bearing: float = 0.0            # azimuth the field of view centres on
    elevation: float = 0.0          # elevation it centres on (model 3)
    range: float = 0.0              # m, nothing further away is detected
    fov_az: float = math.pi         # azimuth half-angle (pi = all round)
    fov_el: float = math.pi / 2     # elevation half-angle (model 3)
    angle_noise: float = 0.0        # rad, Gaussian sigma on azimuth and elevation
    range_noise: float = 0.0        # m, Gaussian sigma on range
    miss_prob: float = 0.0          # flat mode
    false_alarm_rate: float = 0.0   # mean false alarms per step
    occlusion: bool = False         # needs a clear line of sight
    detection: str = "flat"         # "flat" | "cfar"
    # cfar mode only
    rcs: float = 0.03               # m^2, assumed radar cross section (radar)
    snr_ref: float = 20.0           # SNR (power ratio) at range_ref
    range_ref: float = 5000.0       # m
    pfa: float = 1e-4               # CFAR false-alarm probability per cell


# What "type" fills in when a scenario leaves it out. Noise, misses and false
# alarms are 0 unless the scenario says otherwise. The cfar constants give, with
# pfa 1e-4, a detection probability of about 0.64 at range_ref, 0.97 at half of it
# and 0.02 at twice it for radar: the 5-10 km (radar) and 500 m (acoustic) reach
# of P43. P43's RF reach (2 km) has no sensor type here.
TYPE_DEFAULTS = {
    "radar": {"range": 8000.0, "fov_az": math.pi, "fov_el": math.pi / 2,
              "snr_ref": 20.0, "range_ref": 5000.0},
    "camera": {"range": 400.0, "fov_az": math.radians(30), "fov_el": math.radians(20),
               "snr_ref": 20.0, "range_ref": 250.0},
    "acoustic": {"range": 500.0, "fov_az": math.pi, "fov_el": math.pi / 2,
                 "snr_ref": 20.0, "range_ref": 300.0},
}
REFERENCE_RCS = 0.03    # m^2, a mini-UAV (P43: 0.01-0.05)
_SNR_FLOOR = 1e-12
_MIN_DISTANCE = 1e-3    # m


@dataclass(frozen=True)
class Detection:
    t: float
    sensor: object
    drone: object           # the drone's id, None for a false alarm
    bearing: float          # measured azimuth, world frame
    elevation: float        # measured elevation (0.0 on models 1 and 2)
    range: float            # measured distance from the sensor, m
    false: bool             # True: a false alarm


def sensor_from(entry):
    """A Sensor from one entry of a scenario's "sensors"."""
    values = dict(TYPE_DEFAULTS[entry["type"]])
    known = {f.name for f in fields(Sensor)}
    values.update({k: v for k, v in entry.items() if k in known})
    for key, value in entry.get("fov", {}).items():
        if key in ("az", "el"):
            values[f"fov_{key}"] = value
    return Sensor(**values)


def cfar(distance, sensor):
    """(detection probability, error scale) at this distance (P43).

    SNR falls with distance: radar by the radar equation,
        SNR = snr_ref * (range_ref / distance)^4 * (rcs / 0.03)
    camera and acoustic, which hear or see one way only, by spherical spreading,
        SNR = snr_ref * (range_ref / distance)^2
    (no attenuation term). A Swerling-I target against a CA-CFAR threshold gives
        pd = pfa ^ (1 / (1 + SNR))
    and the measurement error scales as 1 / sqrt(SNR).

    This is a CFAR-*inspired* detection curve, not a validated radar model: there is no
    clutter reference-cell estimation, no aspect-dependent RCS and no integration time
    (review 2, docs/review-2-response.md P8). It gives a plausible, monotone range ->
    detection relationship for experiments, not a calibrated sensor.
    """
    ratio = sensor.range_ref / max(distance, _MIN_DISTANCE)
    if sensor.type == "radar":
        snr = sensor.snr_ref * ratio ** 4 * (sensor.rcs / REFERENCE_RCS)
    else:
        snr = sensor.snr_ref * ratio ** 2
    return (sensor.pfa ** (1.0 / (1.0 + snr)),
            1.0 / math.sqrt(max(snr, _SNR_FLOOR)))


# --- line of sight --------------------------------------------------------------

_END_MARGIN = 0.01      # m: left off each end, so touching a wall does not block


def _footprint(shape):
    if shape["type"] == "rect":
        x, y, w, h = shape["x"], shape["y"], shape["w"], shape["h"]
        return ((x, y), (x + w, y), (x + w, y + h), (x, y + h))
    return tuple((p[0], p[1]) for p in shape["points"])


def _inside(x, y, points):
    """Even-odd rule."""
    inside = False
    px, py = points[-1]
    for qx, qy in points:
        if (py > y) != (qy > y) and x < px + (y - py) * (qx - px) / (qy - py):
            inside = not inside
        px, py = qx, qy
    return inside


class _Geometry:
    """What can block a line of sight: the obstacle prisms and the voxel grid."""

    def __init__(self, scenario):
        self.tall = scenario.get("model") == 3
        self.prisms = [(_footprint(o), o.get("z0", 0.0), o.get("z1", math.inf))
                       for o in scenario.get("obstacles", [])]
        self.voxels = voxel_grid(scenario) if self.tall else None

    def clear(self, a, b):
        """True if nothing is in the way from a to b, both (x, y, z)."""
        d = [b[k] - a[k] for k in range(3)]
        if not self.tall:
            d[2] = 0.0
        length = math.hypot(*d)
        if length <= 2 * _END_MARGIN:
            return True
        if any(self._through(a, d, length, *prism) for prism in self.prisms):
            return False
        return self.voxels is None or not self._through_voxels(a, b, d, length)

    def _through(self, a, d, length, points, z0, z1):
        """Does a + u*d pass through this prism? Exact: no sampling."""
        lo = _END_MARGIN / length
        hi = 1.0 - lo
        if self.tall:       # keep the part that is between z0 and z1
            if d[2] == 0.0:
                if not z0 <= a[2] <= z1:
                    return False
            else:
                u0, u1 = sorted(((z0 - a[2]) / d[2], (z1 - a[2]) / d[2]))
                lo, hi = max(lo, u0), min(hi, u1)
        if lo >= hi:
            return False
        # Cut the segment where it crosses an edge; a piece is in or out whole.
        cuts = [lo, hi]
        px, py = points[-1]
        for qx, qy in points:
            ex, ey = qx - px, qy - py
            across = d[0] * ey - d[1] * ex
            if across != 0.0:
                wx, wy = px - a[0], py - a[1]
                u = (wx * ey - wy * ex) / across
                v = (wx * d[1] - wy * d[0]) / across
                if 0.0 <= v <= 1.0 and lo < u < hi:
                    cuts.append(u)
            px, py = qx, qy
        cuts.sort()
        return any(_inside(a[0] + d[0] * (u + w) / 2, a[1] + d[1] * (u + w) / 2, points)
                   for u, w in zip(cuts, cuts[1:]) if w > u)

    def _through_voxels(self, a, b, d, length):
        """Samples every cell/2 or closer; the cells of the two ends do not count.
        A corner clipped by less than that can be missed (an Amanatides-Woo walk
        would find it, if that ever matters)."""
        origin, cell, shape, bits = self.voxels
        lo, hi = 0.0, 1.0
        for k in range(3):      # only the part inside the grid's box
            low, high = origin[k], origin[k] + shape[k] * cell
            if d[k] == 0.0:
                if not low <= a[k] <= high:
                    return False
                continue
            u0, u1 = sorted(((low - a[k]) / d[k], (high - a[k]) / d[k]))
            lo, hi = max(lo, u0), min(hi, u1)
        if lo > hi:
            return False

        def cell_of(p):
            return tuple(math.floor((p[k] - origin[k]) / cell) for k in range(3))

        ends = (cell_of(a), cell_of(b))
        n = max(1, math.ceil((hi - lo) * length / (cell / 2)))
        for i in range(n + 1):
            u = lo + (hi - lo) * i / n
            at = cell_of([a[k] + d[k] * u for k in range(3)])
            if at in ends or not all(0 <= at[k] < shape[k] for k in range(3)):
                continue
            bit = (at[0] * shape[1] + at[1]) * shape[2] + at[2]
            if bits[bit >> 3] >> (bit & 7) & 1:
                return True
        return False


def clear_los(a, b, scenario):
    """True if the straight line from a to b, (x, y, z), is clear of the scenario's
    obstacles and voxels. The same answer every time."""
    return _Geometry(resolve_scenario(scenario)).clear(a, b)


# --- sensing --------------------------------------------------------------------

def _wrap(angle):
    """To -pi..pi."""
    return math.remainder(angle, 2 * math.pi)


def _poisson(mean, rng):
    """Knuth's method; for the small means a step has."""
    limit = math.exp(-mean)
    k = 0
    product = rng.random()
    while product > limit:
        k += 1
        product *= rng.random()
    return k


class SensorField:
    """A run hook: all of a scenario's sensors. `detections` is in time order."""

    name = "sensors"

    def __init__(self, scenario, seed):
        scenario = resolve_scenario(load_scenario(scenario))
        self.seed = seed
        self.tall = scenario.get("model") == 3
        self.sensors = tuple(sensor_from(s) for s in scenario.get("sensors", []))
        self.geometry = _Geometry(scenario)
        self.reset(None)

    def reset(self, info):
        self.detections = []
        # One stream per sensor, so adding a sensor does not change the others.
        self._rngs = [_rng(self.seed, ("sensor", s.id)) for s in self.sensors]

    def after_step(self, t, truth, events):
        self.detections.extend(self.detect(t, truth))

    def detect(self, t, truth):
        """This step's detections, in sensor then target order. after_step appends
        them to self.detections; a defender (defender.py) calls this directly to feed
        its tracker. Each sensor's RNG advances once per call, so a fixed seed gives
        byte-identical detections."""
        out = []
        targets = sorted((s for s in truth if s.status == DRONE_ACTIVE),
                         key=lambda s: s.drone_id)
        for sensor, rng in zip(self.sensors, self._rngs):
            for target in targets:
                self._look(t, sensor, rng, target, out)
            for _ in range(_poisson(sensor.false_alarm_rate, rng)):
                self._false_alarm(t, sensor, rng, out)
        return out

    def _look(self, t, sensor, rng, target, out):
        dx, dy = target.x - sensor.x, target.y - sensor.y
        dz = target.z - sensor.z if self.tall else 0.0
        distance = math.hypot(dx, dy, dz)
        if distance > sensor.range:
            return
        azimuth = math.atan2(dy, dx)
        if abs(_wrap(azimuth - sensor.bearing)) > sensor.fov_az:
            return
        elevation = math.atan2(dz, math.hypot(dx, dy))
        if self.tall and abs(elevation - sensor.elevation) > sensor.fov_el:
            return
        if sensor.occlusion and not self.geometry.clear(
                (sensor.x, sensor.y, sensor.z), (target.x, target.y, target.z)):
            return
        chance, scale = 1.0 - sensor.miss_prob, 1.0
        if sensor.detection == "cfar":
            chance, scale = cfar(distance, sensor)
        # The same four draws for every visible drone, hit or miss.
        hit = rng.random() < chance
        errors = [rng.gauss(0.0, 1.0) for _ in range(3)]
        if not hit:
            return
        angle = sensor.angle_noise * scale
        out.append(Detection(
            t, sensor.id, target.drone_id, _wrap(azimuth + angle * errors[0]),
            elevation + angle * errors[1] if self.tall else 0.0,
            distance + sensor.range_noise * scale * errors[2], False))

    def _false_alarm(self, t, sensor, rng, out):
        azimuth = _wrap(sensor.bearing + rng.uniform(-sensor.fov_az, sensor.fov_az))
        elevation = rng.uniform(max(sensor.elevation - sensor.fov_el, -math.pi / 2),
                                min(sensor.elevation + sensor.fov_el, math.pi / 2))
        distance = sensor.range * (1.0 - rng.random())      # (0, range]
        out.append(Detection(
            t, sensor.id, None, azimuth, elevation if self.tall else 0.0, distance,
            True))

    def metrics(self):
        per_sensor = []
        for sensor in self.sensors:
            mine = [d for d in self.detections if d.sensor == sensor.id]
            false = sum(d.false for d in mine)
            per_sensor.append({"sensor": sensor.id, "true": len(mine) - false,
                               "false": false})
        false = sum(d.false for d in self.detections)
        return {"detections": len(self.detections),
                "true": len(self.detections) - false,
                "false": false,
                "per_sensor": per_sensor,
                "targets_seen": sorted({d.drone for d in self.detections
                                        if not d.false})}


def write_detections(path, detections):
    """One compact JSON object per Detection and line."""
    with open(path, "w", encoding="utf-8", newline="\n") as f:
        for d in detections:
            f.write(json.dumps(
                {"t": d.t, "sensor": d.sensor, "drone": d.drone, "bearing": d.bearing,
                 "elevation": d.elevation, "range": d.range, "false": d.false},
                separators=(",", ":")) + "\n")
