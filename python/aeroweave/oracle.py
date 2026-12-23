"""Temporal-logic oracles over a run (docs/guide.md).

A requirement is an STL formula over signals sampled from a run. Every operator
gives a verdict (True or False) and a signed robustness margin: how far the run
was from breaking the requirement (negative: how far beyond it). Pure Python over
recorded frames or truth(), with no random numbers: the same run gives the same
numbers.

    trace = Trace.from_run(result.path)
    for r in check_specs(load_specs("specs/flight-safety.json"), trace):
        print(r.id, r.passed, r.robustness, r.violation_time)

Time is discrete: a formula is looked at only at the recorded samples, so with
record_every above 1 something between two samples goes unseen. An interval [a, b]
is in seconds from the sample it is judged at; b None is "to the end of the run".
A window with no sample in it (past the end) makes "always" true (robustness inf)
and "eventually" and "until" false (-inf). SpecResult.complete is False when the
run was too short for the formula's bounded times to settle the verdict, so the
verdict says less.

"until" is left U[a,b] right: right holds at some sample in the window, and left
holds at every sample from now up to, not including, that one.

A drone counts in a signal while it is active, and in the one sample where it
stops being active (the sample that shows the crash or the empty battery). A
signal with no drone to measure has the value that cannot break a limit on it.
"""

import json
import math
from bisect import bisect_left, bisect_right
from collections import deque
from dataclasses import dataclass, field
from pathlib import Path

from .models import is_3d
from .scenario import load_scenario
from .teams import roles_of, zones_of, Zone
from .types import DRONE_ACTIVE, FAULT_NAMES

SPEC_FORMAT = 1
_EPS = 1e-6                     # s, step times such as 0.9999999999999999
_TEMPORAL = ("always", "eventually", "until")
_COMPARE = {
    "<": (lambda v, c: v < c, -1), "<=": (lambda v, c: v <= c, -1),
    ">": (lambda v, c: v > c, 1), ">=": (lambda v, c: v >= c, 1),
}


class SignalUnavailable(ValueError):
    """The run does not hold what a signal needs (no tracks, no battery, 2D)."""


# --- formulas -------------------------------------------------------------------

@dataclass(frozen=True)
class Formula:
    """One node of a formula. Make them with pred(), not_(), and_(), or_(),
    implies(), always(), eventually(), until() or parse_formula()."""

    op: str                     # a comparison, "not", "and", "or", "implies", ...
    args: tuple = ()            # the sub-formulas
    signal: str = ""            # a comparison's signal
    params: str = "{}"          # its parameters, as canonical JSON
    value: float = 0.0          # its threshold
    a: float = 0.0              # a temporal operator's interval [a, b]
    b: float | None = None

    def to_dict(self):
        if self.op in _COMPARE:
            params = json.loads(self.params)
            signal = {"name": self.signal, **params} if params else self.signal
            return {"op": self.op, "signal": signal, "value": self.value}
        out = {"op": self.op}
        if self.op in ("not", "always", "eventually"):
            out["arg"] = self.args[0].to_dict()
        elif self.op in ("implies", "until"):
            out["left"], out["right"] = (p.to_dict() for p in self.args)
        else:
            out["args"] = [p.to_dict() for p in self.args]
        if self.op in _TEMPORAL and (self.a or self.b is not None):
            out["interval"] = [self.a, self.b]
        return out

    @property
    def horizon(self):
        """How many seconds past "now" the bounded intervals reach."""
        own = 0.0
        if self.op in _TEMPORAL:
            own = self.b if self.b is not None else self.a
        return own + max((p.horizon for p in self.args), default=0.0)


def _finite(value, what):
    if isinstance(value, bool) or not isinstance(value, (int, float)) \
            or not math.isfinite(value):
        raise ValueError(f"{what} must be a finite number, got {value!r}")
    return float(value)


def _formulas(args):
    for p in args:
        if not isinstance(p, Formula):
            raise TypeError(f"not a formula: {p!r}")
    return tuple(args)


def pred(signal, op, value, **params):
    """signal op value, for example pred("speed", "<=", 5.0, drones="defender")."""
    if op not in _COMPARE:
        raise ValueError(f"unknown comparison {op!r}; use {', '.join(_COMPARE)}")
    if not isinstance(signal, str) or not signal:
        raise ValueError(f"a signal is a name, got {signal!r}")
    if isinstance(params.get("ok"), Formula):
        params["ok"] = params["ok"].to_dict()
    return Formula(op, signal=signal, value=_finite(value, "a threshold"),
                   params=json.dumps(params, sort_keys=True, allow_nan=False))


def not_(arg):
    return Formula("not", _formulas((arg,)))


def and_(*args):
    if not args:
        raise ValueError('"and" needs at least one formula')
    return Formula("and", _formulas(args))


def or_(*args):
    if not args:
        raise ValueError('"or" needs at least one formula')
    return Formula("or", _formulas(args))


def implies(left, right):
    return Formula("implies", _formulas((left, right)))


def _temporal(op, args, a, b):
    a = _finite(a, "an interval start")
    if b is not None:
        b = _finite(b, "an interval end")
    if a < 0 or (b is not None and b < a):
        raise ValueError(f"an interval needs 0 <= a <= b, got [{a}, {b}]")
    return Formula(op, _formulas(args), a=a, b=b)


def always(arg, a=0.0, b=None):
    return _temporal("always", (arg,), a, b)


def eventually(arg, a=0.0, b=None):
    return _temporal("eventually", (arg,), a, b)


def until(left, right, a=0.0, b=None):
    return _temporal("until", (left, right), a, b)


def parse_formula(data):
    """The formula of its JSON form (Formula.to_dict())."""
    if not isinstance(data, dict) or "op" not in data:
        raise ValueError(f'a formula is an object with "op", got {data!r}')
    op = data["op"]
    if op in _COMPARE:
        keys = ("signal", "value")
    elif op in ("not", "always", "eventually"):
        keys = ("arg",)
    elif op in ("implies", "until"):
        keys = ("left", "right")
    elif op in ("and", "or"):
        keys = ("args",)
    else:
        raise ValueError(f"unknown operator {op!r}")
    optional = ("interval",) if op in _TEMPORAL else ()
    missing = [k for k in keys if k not in data]
    unknown = [k for k in data if k not in ("op", *keys, *optional)]
    if missing or unknown:
        raise ValueError(f'"{op}": missing {missing}, unknown {unknown}')
    if op in _COMPARE:
        signal, params = data["signal"], {}
        if isinstance(signal, dict):
            params = {k: v for k, v in signal.items() if k != "name"}
            signal = signal.get("name")
        if "ok" in params:
            params["ok"] = parse_formula(params["ok"])
        return pred(signal, op, data["value"], **params)
    if op in ("and", "or"):
        return (and_ if op == "and" else or_)(*map(parse_formula, data["args"]))
    args = [parse_formula(data[k]) for k in keys]
    if op in ("not", "implies"):
        return (not_ if op == "not" else implies)(*args)
    interval = data.get("interval", [0.0, None])
    if not isinstance(interval, (list, tuple)) or len(interval) != 2:
        raise ValueError(f'"interval" is [a, b] (b may be null), got {interval!r}')
    return _temporal(op, args, *interval)


# --- requirements ---------------------------------------------------------------

@dataclass(frozen=True)
class Spec:
    """A named requirement: `requirement` is the human-readable id that evidence
    traces back to, `formula` what is checked."""

    id: str
    requirement: str
    formula: Formula
    description: str = ""

    def __post_init__(self):
        for name in ("id", "requirement"):
            if not isinstance(getattr(self, name), str) or not getattr(self, name):
                raise ValueError(f'a spec needs a text "{name}"')
        _formulas((self.formula,))

    def to_dict(self):
        out = {"id": self.id, "requirement": self.requirement,
               "stl": self.formula.to_dict()}
        if self.description:
            out["description"] = self.description
        return out


def load_specs(source):
    """Specs from a specs/*.json file, its content (a dict or a list of spec
    objects), or a list of Specs. -> [Spec, ...]; ids must differ."""
    if isinstance(source, (str, Path)):
        source = json.loads(Path(source).read_text(encoding="utf-8-sig"))
    if isinstance(source, dict):
        if source.get("format") != SPEC_FORMAT or set(source) - {"format", "specs"}:
            raise ValueError(f'a spec file is {{"format": {SPEC_FORMAT}, "specs": [...]}}')
        source = source.get("specs", [])
    specs = []
    for item in source:
        if not isinstance(item, Spec):
            unknown = set(item) - {"id", "requirement", "description", "stl"}
            if unknown or "stl" not in item:
                raise ValueError(f'spec {item.get("id")!r}: needs "stl", '
                                 f"unknown {sorted(unknown)}")
            item = Spec(item.get("id"), item.get("requirement"),
                        parse_formula(item["stl"]), item.get("description", ""))
        if any(item.id == other.id for other in specs):
            raise ValueError(f"two specs are called {item.id!r}")
        specs.append(item)
    return specs


# --- the trace ------------------------------------------------------------------

@dataclass(frozen=True)
class _Drone:
    status: int
    pos: tuple                  # (x, y, z); z 0 on models 1 and 2
    vel: tuple
    heading: float
    battery: float | None


@dataclass
class Trace:
    """What the signals read: a run's samples, events and tracks. Make one with
    from_run(), from_truth() or from_signals()."""

    times: list
    drones: list = field(default_factory=list)   # per sample: {drone id: _Drone}
    scenario: dict = field(default_factory=dict)
    events: list = field(default_factory=list)   # dicts, as in events.jsonl
    tracks: list | None = None                   # [(t, {id: (x, y, z)})]
    signals: dict = field(default_factory=dict)  # ready-made: {name: [values]}

    def __post_init__(self):
        if not self.times:
            raise ValueError("a trace needs at least one sample")
        if any(b < a for a, b in zip(self.times, self.times[1:])):
            raise ValueError("sample times must not go back")
        for name, values in self.signals.items():
            if len(values) != len(self.times):
                raise ValueError(f"signal {name!r}: {len(values)} values for "
                                 f"{len(self.times)} samples")
        self._cache = {}

    @property
    def duration(self):
        return self.times[-1] - self.times[0]

    @property
    def three_d(self):
        return is_3d(self.scenario)

    @classmethod
    def from_signals(cls, times, signals):
        """Hand-built signals: {name: one value per time}."""
        return cls(list(times), signals={k: list(v) for k, v in signals.items()})

    @classmethod
    def from_truth(cls, samples, scenario=None, events=(), tracks=None):
        """samples: [(t, world.truth()), ...]. events: Events or events.jsonl
        dicts. tracks: [(t, Tracker tracks), ...], as Tracker.run() gives."""
        scenario = load_scenario(scenario) if scenario is not None else {}
        times = [t for t, _ in samples]
        drones = [{s.drone_id: _Drone(s.status, (s.x, s.y, s.z), (s.vx, s.vy, s.vz),
                                      s.heading, s.battery) for s in truth}
                  for _, truth in samples]
        lines = []
        for e in events:
            if not isinstance(e, dict):
                line = {"t": e.time, "type": e.name, "drone": e.drone_id}
                if e.name in ("fault", "fault_end"):
                    line["fault"] = FAULT_NAMES.get(int(e.value), "unknown")
                e = line
            lines.append(e)
        if tracks is not None:
            tracks = [(t, {k.id: _xyz(k.position) for k in found})
                      for t, found in tracks]
        return cls(times, drones, scenario, lines, tracks)

    @classmethod
    def from_run(cls, path):
        """A recorded run folder. tracks.jsonl is read if the run has one."""
        path = Path(path)
        scenario = json.loads((path / "scenario.json").read_text(encoding="utf-8"))
        meta = json.loads((path / "meta.json").read_text(encoding="utf-8"))
        three_d = meta.get("dims") == 3
        times, drones = [], []
        for frame in _lines(path / "frames.jsonl"):
            sample = {}
            for row in frame["truth"]:
                if three_d:     # id status x y z vx vy vz heading tilt (battery)
                    sample[row[0]] = _Drone(row[1], tuple(row[2:5]), tuple(row[5:8]),
                                            row[8], row[10] if len(row) > 10 else None)
                else:           # id status x y vx vy heading (battery)
                    sample[row[0]] = _Drone(row[1], (row[2], row[3], 0.0),
                                            (row[4], row[5], 0.0), row[6],
                                            row[7] if len(row) > 7 else None)
            times.append(frame["t"])
            drones.append(sample)
        tracks = None
        if (path / "tracks.jsonl").exists():
            tracks = [(row["t"], {k["id"]: (k["x"], k["y"], k["z"])
                                  for k in row["tracks"]})
                      for row in _lines(path / "tracks.jsonl")]
        return cls(times, drones, scenario, _lines(path / "events.jsonl"), tracks)

    def signal(self, name, params="{}"):
        """One value per sample. params: the parameters as JSON or a dict."""
        if isinstance(params, dict):
            params = json.dumps(params, sort_keys=True)
        key = (name, params)
        if key not in self._cache:
            self._cache[key] = self._compute(name, json.loads(params))
        return self._cache[key]

    def _compute(self, name, params):
        if name in self.signals:
            if params:
                raise ValueError(f"signal {name!r} is ready-made and takes no parameters")
            values = self.signals[name]
        else:
            function = SIGNALS.get(name)
            if function is None:
                raise ValueError(f"unknown signal {name!r}; there are "
                                 f"{', '.join(sorted({*SIGNALS, *self.signals}))}")
            if not self.drones:
                raise SignalUnavailable(f"signal {name!r} needs a run's drones")
            try:
                values = function(self, **params)
            except TypeError as e:
                raise ValueError(f"signal {name!r}: bad parameters {params}: {e}") from None
        if any(math.isnan(v) for v in values):
            raise ValueError(f"signal {name!r} has a value that is not a number")
        return values

    # --- helpers for the signals ------------------------------------------------

    def ids(self, selector=None):
        """Drone ids: None = all, an id, a list of ids, or a team role."""
        known = sorted({i for sample in self.drones for i in sample})
        if selector is None:
            return known
        if isinstance(selector, str):
            found = [i for i, role in roles_of(self.scenario).items() if role == selector]
        else:
            found = [selector] if type(selector) is int else list(selector)
        unknown = [i for i in found if i not in known]
        if unknown or not found:       # a typo must not pass for lack of drones
            raise ValueError(f"no drone for {selector!r} in this run")
        return sorted(found)

    def present(self, selector=None):
        """Per sample: [(id, _Drone), ...] of the drones that count there."""
        ids = self.ids(selector)
        out, before = [], {}
        for sample in self.drones:
            out.append([(i, sample[i]) for i in ids
                        if i in sample and (sample[i].status == DRONE_ACTIVE
                                            or before.get(i) == DRONE_ACTIVE)])
            before = {i: d.status for i, d in sample.items()}
        return out


def _xyz(position):
    return (position[0], position[1], position[2] if len(position) > 2 else 0.0)


def _lines(path):
    with open(path, encoding="utf-8") as f:
        return [json.loads(line) for line in f if line.strip()]


# --- signals --------------------------------------------------------------------

def zone_distance(zone, x, y, z=None):
    """Signed distance (m) to a zone: negative inside (how deep), positive outside.
    z None: only the ground plan. <= 0 exactly where zone.contains() is True."""
    if zone.shape == "disc":
        flat = math.hypot(x - zone.x, y - zone.y) - zone.r
    else:
        dx = max(zone.x - x, x - (zone.x + zone.w))
        dy = max(zone.y - y, y - (zone.y + zone.h))
        flat = (math.hypot(max(dx, 0.0), max(dy, 0.0)) if dx > 0 or dy > 0
                else max(dx, dy))
    if z is None:
        return flat
    high = max(zone.z0 - z, z - zone.z1)
    if flat <= 0 and high <= 0:
        return max(flat, high)
    return math.hypot(max(flat, 0.0), max(high, 0.0))


def _zones(trace, selector):
    """None: every zone of the scenario; a zone id, a zone object as in a scenario
    (for a fence the scenario does not have), or a list of these."""
    declared = {z.id: z for z in zones_of(trace.scenario)}
    if selector is None:
        items = list(declared)
    else:
        items = selector if isinstance(selector, list) else [selector]
    found = []
    for item in items:
        if isinstance(item, dict):
            ceiling = trace.scenario.get("world", {}).get("ceiling", math.inf)
            found.append(Zone(item.get("id", "inline"), item["shape"], item["x"],
                              item["y"], item.get("z0", 0.0), item.get("z1", ceiling),
                              item.get("w", 0.0), item.get("h", 0.0), item.get("r", 0.0)))
        elif item in declared:
            found.append(declared[item])
        else:
            raise ValueError(f"there is no zone {item!r} in the scenario")
    if not found:
        raise ValueError("there are no zones to measure")
    return found


def _separation(trace, drones=None):
    """Least distance between two of the drones (m)."""
    out = []
    for sample in trace.present(drones):
        out.append(min((math.dist(a.pos, b.pos) for k, (_, a) in enumerate(sample)
                        for _, b in sample[k + 1:]), default=math.inf))
    return out


def _distance_to(trace, zone, drone):
    return zone_distance(zone, drone.pos[0], drone.pos[1],
                         drone.pos[2] if trace.three_d else None)


def _zone_clearance(trace, zones=None, drones=None):
    """Keep out: how far the nearest drone is outside every zone (negative inside)."""
    chosen = _zones(trace, zones)
    return [min((_distance_to(trace, z, d) for _, d in sample for z in chosen),
                default=math.inf) for sample in trace.present(drones)]


def _geofence_margin(trace, zones=None, drones=None):
    """Stay in: how far inside a zone the drone nearest to leaving all of them is
    (negative outside)."""
    chosen = _zones(trace, zones)
    return [min((max(-_distance_to(trace, z, d) for z in chosen) for _, d in sample),
                default=math.inf) for sample in trace.present(drones)]


def _altitude_margin(trace, lo, hi, drones=None):
    """How far inside the height band lo..hi (m), 3D models."""
    if not trace.three_d:
        raise SignalUnavailable("altitude needs a 3D run (model 3 or 4)")
    return [min((min(d.pos[2] - lo, hi - d.pos[2]) for _, d in sample),
                default=math.inf) for sample in trace.present(drones)]


def _speed(trace, drones=None):
    """Fastest drone (m/s)."""
    return [max((math.hypot(*d.vel) for _, d in sample), default=0.0)
            for sample in trace.present(drones)]


def _turn_rate(trace, drones=None, min_speed=0.0):
    """Fastest change of heading since the sample before (rad/s). A drone slower
    than min_speed is left out: a velocity drone's heading follows its direction
    of movement, which near a hover can swing at once."""
    out, before, last = [], {}, None
    for t, sample in zip(trace.times, trace.present(drones)):
        rate = 0.0
        if last is not None and t > last:
            for i, d in sample:
                if i in before and math.hypot(*d.vel) >= min_speed:
                    turn = math.remainder(d.heading - before[i], math.tau)
                    rate = max(rate, abs(turn) / (t - last))
        out.append(rate)
        before, last = {i: d.heading for i, d in sample}, t
    return out


def _battery(trace, drones=None):
    """Lowest battery (0..1)."""
    out = []
    for sample in trace.present(drones):
        if any(d.battery is None for _, d in sample):
            raise SignalUnavailable("this run records no battery")
        out.append(min((d.battery for _, d in sample), default=math.inf))
    return out


def _fault_events(trace, fault, drones):
    ids = None if drones is None else set(trace.ids(drones))
    if fault is not None and fault not in FAULT_NAMES.values():
        raise ValueError(f"unknown fault {fault!r}")
    return [e for e in trace.events
            if e["type"] in ("fault", "fault_end")
            and (fault is None or e.get("fault") == fault)
            and (ids is None or e["drone"] in ids)]


def _fault_active(trace, fault=None, drones=None):
    """1 while such a fault is on, else 0."""
    events = _fault_events(trace, fault, drones)
    out, on, k = [], set(), 0
    for t in trace.times:
        while k < len(events) and events[k]["t"] <= t + _EPS:
            key = (events[k]["drone"], events[k].get("fault"))
            (on.add if events[k]["type"] == "fault" else on.discard)(key)
            k += 1
        out.append(1.0 if on else 0.0)
    return out


def _recovery_time(trace, ok, fault=None, drones=None):
    """Seconds since the last such fault ended without `ok` (a formula) having held
    since; 0 while a fault is on, after recovery, and before any fault."""
    good = evaluate(parse_formula(ok), trace)[0]
    out, was_on, ended = [], False, None
    for t, on, fine in zip(trace.times, _fault_active(trace, fault, drones), good):
        if on:
            ended = None
        elif was_on:
            ended = t
        was_on = bool(on)
        if fine:
            ended = None
        out.append(0.0 if ended is None else t - ended)
    return out


def _tracked(trace, drones, gate):
    """Per sample: {drone id: (distance, track id) of its nearest track, or None
    if none is within gate}."""
    if trace.tracks is None:
        raise SignalUnavailable("this run has no tracker output (tracks.jsonl)")
    stamps = [t for t, _ in trace.tracks]
    for t, sample in zip(trace.times, trace.present(drones)):
        k = bisect_right(stamps, t + _EPS) - 1
        found = trace.tracks[k][1] if k >= 0 else {}
        out = {}
        for i, d in sample:
            if d.status != DRONE_ACTIVE:
                continue
            best = min(((math.dist(d.pos, p), n) for n, p in found.items()),
                       default=None)
            out[i] = best if best is not None and best[0] <= gate else None
        yield t, out


def _track_error(trace, drones=None, cap=1000.0):
    """Worst distance from a flying drone to its nearest confirmed track (m), at
    most cap (also when there is no track at all); 0 with no drone flying."""
    return [max((cap if near is None else near[0] for near in found.values()),
                default=0.0) for _, found in _tracked(trace, drones, cap)]


def _track_gap(trace, drones=None, gate=3.0):
    """Track continuity: the longest time (s) a flying drone has now been without
    a track within gate, counted only after it has had one."""
    out, seen = [], {}
    for t, found in _tracked(trace, drones, gate):
        for i, near in found.items():
            if near is not None:
                seen[i] = t
        out.append(max((t - seen[i] for i in found if i in seen), default=0.0))
    return out


def _id_switches(trace, drones=None, gate=3.0):
    """How many times so far a drone's nearest track changed its id."""
    out, ids, count = [], {}, 0
    for _, found in _tracked(trace, drones, gate):
        for i, near in found.items():
            if near is not None:
                count += i in ids and ids[i] != near[1]
                ids[i] = near[1]
        out.append(float(count))
    return out


def _waypoints_reached(trace, drones=None):
    """Waypoints reached so far (mission progress)."""
    ids = set(trace.ids(drones))
    times = sorted(e["t"] for e in trace.events
                   if e["type"] == "goal_reached" and e["drone"] in ids)
    return [float(bisect_right(times, t + _EPS)) for t in trace.times]


SIGNALS = {
    "separation": _separation, "zone_clearance": _zone_clearance,
    "geofence_margin": _geofence_margin, "altitude_margin": _altitude_margin,
    "speed": _speed, "turn_rate": _turn_rate, "battery": _battery,
    "fault_active": _fault_active, "recovery_time": _recovery_time,
    "track_error": _track_error, "track_gap": _track_gap, "id_switches": _id_switches,
    "waypoints_reached": _waypoints_reached,
}


# --- the monitor ----------------------------------------------------------------

def _windows(times, a, b):
    """Per sample i, the samples [lo, hi) of [t_i + a, t_i + b]."""
    n = len(times)
    lo = [bisect_left(times, t + a - _EPS) for t in times]
    hi = [n if b is None else bisect_right(times, t + b + _EPS) for t in times]
    return lo, hi


def _sliding(values, lo, hi, pick, empty):
    """pick (min or max) of values[lo[i]:hi[i]] for every i, in one pass: both
    bounds only move forward."""
    queue, pushed, out = deque(), 0, []
    for start, stop in zip(lo, hi):
        while pushed < stop:
            v = values[pushed]
            while queue and pick(v, values[queue[-1]]) == v:
                queue.pop()
            queue.append(pushed)
            pushed += 1
        while queue and queue[0] < start:
            queue.popleft()
        out.append(values[queue[0]] if queue and start < stop else empty)
    return out


def _until(left, right, lo, hi, bottom, top, unbounded):
    """max over j in the window of min(right[j], min of left[i:j])."""
    n = len(left)
    if unbounded:
        out, later = [None] * n, bottom
        for i in range(n - 1, -1, -1):
            out[i] = later = max(right[i], min(left[i], later))
        return out
    out = []
    for i in range(n):
        best, held = bottom, top
        for j in range(i, hi[i]):
            if j >= lo[i]:
                best = max(best, min(right[j], held))
            held = min(held, left[j])
            if j >= lo[i] and held <= best:
                break                   # nothing later can do better
        out.append(best)
    return out


def evaluate(formula, trace):
    """-> (verdict at each sample, robustness at each sample)."""
    op = formula.op
    if op in _COMPARE:
        holds, sign = _COMPARE[op]
        values = trace.signal(formula.signal, formula.params)
        return ([holds(v, formula.value) for v in values],
                [sign * (v - formula.value) for v in values])
    parts = [evaluate(p, trace) for p in formula.args]
    if op == "implies":
        (ls, lr), rest = parts[0], parts[1:]
        parts = [([not s for s in ls], [-r for r in lr]), *rest]
        op = "or"
    if op == "not":
        sat, rho = parts[0]
        return [not s for s in sat], [-r for r in rho]
    if op in ("and", "or"):
        pick = min if op == "and" else max
        return ([pick(row) for row in zip(*(p[0] for p in parts))],
                [pick(row) for row in zip(*(p[1] for p in parts))])
    lo, hi = _windows(trace.times, formula.a, formula.b)
    if op == "until":
        unbounded = formula.a == 0 and formula.b is None
        (ls, lr), (rs, rr) = parts
        return (_until(ls, rs, lo, hi, False, True, unbounded),
                _until(lr, rr, lo, hi, -math.inf, math.inf, unbounded))
    sat, rho = parts[0]
    pick, empty = (min, True) if op == "always" else (max, False)
    return (_sliding(sat, lo, hi, pick, empty),
            _sliding(rho, lo, hi, pick, math.inf if empty else -math.inf))


@dataclass(frozen=True)
class SpecResult:
    """One spec against one run."""

    id: str
    requirement: str
    passed: bool
    robustness: float               # at the run's first sample
    violation_time: float | None    # None if passed (see _violation)
    complete: bool                  # False: the run is shorter than the intervals
    times: tuple = field(repr=False, default=())
    margin: tuple = field(repr=False, default=())   # robustness over time

    def to_dict(self):
        """Without the timeline; inf and -inf as text, so that it is strict JSON."""
        r = self.robustness
        return {"id": self.id, "requirement": self.requirement, "passed": self.passed,
                "robustness": r if math.isfinite(r) else str(r),
                "violation_time": self.violation_time, "complete": self.complete}


def _violation(formula, trace):
    """When a failed formula went wrong: for "always", the first sample of its
    window where the argument is false (for an obligation such as always(fault
    implies eventually ...), when it was raised); "and": the earliest of its failed
    parts; "eventually": the deadline, the window's last sample; else the start."""
    if formula.op == "and":
        return min(_violation(p, trace) for p in formula.args
                   if not evaluate(p, trace)[0][0])
    if formula.op in ("always", "eventually"):
        lo, hi = _windows(trace.times, formula.a, formula.b)
        if formula.op == "always":
            sat = evaluate(formula.args[0], trace)[0]
            return next((trace.times[j] for j in range(lo[0], hi[0]) if not sat[j]),
                        trace.times[0])
        if hi[0] > lo[0]:
            return trace.times[hi[0] - 1]
    return trace.times[0]


def _complete(formula, passed, trace):
    """True if the run was long enough for the verdict to be final: it covers the
    formula's bounded times, or it already holds what decides it (something seen
    that "eventually" or "until" asked for, or that "always" forbids)."""
    if trace.duration >= formula.horizon - _EPS:
        return True
    nested = any(p.horizon for p in formula.args)
    decided = (formula.op in ("eventually", "until") and passed
               or formula.op == "always" and not passed)
    return decided and not nested


def check_spec(spec, trace):
    """A SpecResult: the spec judged at the run's first sample. `margin` is the
    body's robustness at every sample for an "always" spec (how close each moment
    came), else the formula's own."""
    sat, rho = evaluate(spec.formula, trace)
    margin = rho
    if spec.formula.op == "always":
        margin = evaluate(spec.formula.args[0], trace)[1]
    passed = bool(sat[0])
    return SpecResult(
        spec.id, spec.requirement, passed, float(rho[0]),
        None if passed else _violation(spec.formula, trace),
        _complete(spec.formula, passed, trace),
        tuple(trace.times), tuple(margin))


def check_specs(specs, trace):
    """check_spec() for every spec (anything load_specs() takes)."""
    return [check_spec(s, trace) for s in load_specs(specs)]
