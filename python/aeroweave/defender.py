"""The built-in reference defender (docs/p4d-spec.md, P4d).

A team of defender drones protects a zone: the scenario's sensors detect incoming
drones, a tracker turns the detections into tracks, the defender decides which
tracks are threats, assigns a responder to each, and flies it out to tag the
intruder (come within the capture radius) before it reaches the zone. Everything is
abstract -- a "tag" is just closeness, there are no weapons -- and pure Python over
the engine. No truth in the decision: the sensors read truth exactly as real posts
would, and the logic works off tracks.

    defender = TeamDefender()
    TeamRunner({"defender": defender.factory,
                "intruder": StraightApproach,
                "traffic":  Passerby}).run(scenario, seed, hooks=[defender])

TeamDefender is one shared object that is both the brain and the maker of the
bodies. As a run hook it senses and decides in after_step; defender.factory makes
the per-drone responder controllers, which share this same object. Each control
step a responder reports its own observation and reads its assigned intercept point
from the brain; one step later the brain folds the newest detections into its
tracker and recomputes the assignments. That one-step lag is honest sensing delay,
not a cheat -- a responder never sees truth.

Classification is a hand-tuned baseline (heading / closing / corridor / engage
range), the thing a user's own defender is measured against. It is deliberately
simple and makes mistakes both ways; P4e scores them. In particular a harmless
drone that skims the edge of the engage range can be misread as a threat for a few
steps, because a far track's velocity is too noisy to extrapolate -- the engage
range and the persistence count keep that rare, not impossible.

Modeling boundary (review 2, docs/review-2-response.md P3): the brain is a single
shared coordinator. It fuses the ground sensors' detections and each responder's own
reported observation with no inter-node link model -- no message loss, latency or
jamming between a sensor or a responder and the brain. Sensing delay (one step) and
sensor degradation (a jammed post) are modelled; the command-and-control link is not.
So bench robustness under a jammed *sensor* does not speak to a distributed defender
losing *coordination* under a jammed link -- that would need the telemetry routed
through the engine radio model, which is future work.
"""

import json
import math
from dataclasses import dataclass, field

from .command import Command
from .controller import DroneController
from .scenario import load_scenario
from .sensors_defense import SensorField
from .teams import zones_of
from .tracker import Tracker, TrackerConfig, _hungarian
from .types import EV_DRONE_LOST, OBS_POSITION
from .worldfile import resolve_scenario

_EPS = 1e-9
_FRIENDLY_RADIUS = 3.0  # m: a track this near a responder's own reported position is
#                         that responder (the sensors see friendly drones too), so it
#                         is never a threat. Above the capture radius, so a real
#                         intruder is only mistaken for a friend once it is as good as
#                         tagged, which the referee settles by geometry anyway.
# Limit (review 2 P2): this is proximity only, not identity. An intruder that shadows a
# responder within _FRIENDLY_RADIUS is suppressed; the gap is the band between the
# capture radius and _FRIENDLY_RADIUS, where it is dropped but not yet tagged. A robust
# IFF would match identity + kinematics over several steps and never suppress a track
# whose predicted path enters the zone; that is future work.


@dataclass
class DefenderConfig:
    """How the built-in defender decides. Read from a scenario's "defense" block,
    else these defaults."""

    approach_angle: float = math.radians(60)   # a track is a threat only if its
    min_closing: float = 0.5                    # velocity points within this of the
    corridor: float = 0.0                       # zone and closes faster than this;
    #                                             corridor > 0 also needs its closest
    #                                             approach within that of the zone.
    engage_range: float = 50.0                  # and only once it is this near the
    #                                             zone -- a far track's velocity is too
    #                                             noisy to extrapolate (0 = no limit)
    threat_persist: int = 8     # a track must look like a threat this many steps
    #                             running before it is engaged, so a passer-by whose
    #                             noisy early track dips toward the zone is not chased
    stickiness: float = 0.75    # a responder's current target costs this much of the
    #                             usual, so it does not swap on noise (0..1, 1 = off)
    battery_floor: float = 0.1  # a responder below this hands its target over
    patrol_speed: float = 0.0   # unassigned responders hold position (0) ...


@dataclass
class _Body:
    """What a responder last reported about itself (from its own obs, not truth)."""

    x: float
    y: float
    z: float
    vx: float
    vy: float
    vz: float
    battery: float
    max_speed: float
    home: tuple = None


def _configs(scenario):
    """(DefenderConfig, TrackerConfig) from the scenario's "defense" block."""
    block = scenario.get("defense", {})
    dim = 3 if scenario.get("model") == 3 else 2
    cfg = DefenderConfig()
    for key in ("classify", "assign"):
        for name, value in block.get(key, {}).items():
            if hasattr(cfg, name):
                setattr(cfg, name, value)
    track = TrackerConfig(dim=dim)
    for name, value in block.get("tracker", {}).items():
        if hasattr(track, name):
            setattr(track, name, value)
    track.dim = dim
    return cfg, track


class TeamDefender:
    """The shared brain and a factory for responder controllers. Pass the same
    object to TeamRunner as the "defender" factory *and* in hooks=[...]."""

    name = "defender"

    def __init__(self, config=None):
        self._given = config          # overrides the scenario's "defense" block
        self.tall = True
        self.zones = ()
        self.tracks = ()
        self.targets = {}             # responder id -> intercept point, or None
        self.bodies = {}              # responder id -> _Body
        self.assignment = {}          # responder id -> the track id it chases
        self.lost = set()
        self._streak = {}             # track id -> consecutive steps it looked a threat
        # For tests and the example: the most threats seen at once, whether any
        # responder was ever sent out, and whether two ever shared one track.
        self.max_threats = 0
        self.ever_assigned = False
        self.double_assigned = False
        self.track_log = []           # (t, ((id, (x,y,z)), ...)) per step, for scoring

    # --- the bodies -------------------------------------------------------------

    def factory(self):
        return _Responder(self)

    def register(self, drone_id, max_speed):
        self.bodies.setdefault(drone_id, _Body(0, 0, 0, 0, 0, 0, 1.0, max_speed))
        self.targets.setdefault(drone_id, None)

    def report(self, drone_id, obs):
        body = self.bodies[drone_id]
        body.x, body.y, body.z = obs.x, obs.y, obs.z
        body.vx, body.vy, body.vz = obs.vx, obs.vy, obs.vz
        body.battery = obs.battery
        if body.home is None:
            body.home = (obs.x, obs.y, obs.z)

    # --- the brain (a run hook) -------------------------------------------------

    def reset(self, info):
        scenario = resolve_scenario(load_scenario(info["scenario"]))
        seed = info.get("seed", 0)
        self.tall = scenario.get("model") == 3
        self.zones = zones_of(scenario)
        self.config, trackcfg = _configs(scenario)
        if self._given is not None:
            self.config = self._given
        self.field = SensorField(scenario, seed)
        self.tracker = Tracker(self.field.sensors, trackcfg)
        self.tracks = ()
        self.targets = {i: None for i in self.bodies}
        self.assignment = {}
        self.lost = set()
        self._streak = {}
        self.max_threats = 0
        self.ever_assigned = False
        self.double_assigned = False
        self.track_log = []

    def after_step(self, t, truth, events):
        for e in events:
            if e.type == EV_DRONE_LOST and e.drone_id in self.bodies:
                self._drop(e.drone_id)
        detections = self.field.detect(t, truth)
        self.tracks = self.tracker.step(t, detections)
        live = {tr.id for tr in self.tracks}
        self._streak = {i: n for i, n in self._streak.items() if i in live}
        threats = []
        for tr in self.tracks:
            threat = self._is_threat(tr) and not self._is_friendly(tr)
            self._streak[tr.id] = self._streak.get(tr.id, 0) + 1 if threat else 0
            if self._streak[tr.id] >= self.config.threat_persist:
                threats.append(tr)
        threats.sort(key=self._time_to_zone)
        self.max_threats = max(self.max_threats, len(threats))
        self._assign(threats)
        if self.assignment:
            self.ever_assigned = True
        chased = list(self.assignment.values())
        if len(chased) != len(set(chased)):
            self.double_assigned = True
        engaged = set(self.assignment.values())
        self.track_log.append(
            (t, tuple((tr.id, tuple(tr.position), tr.id in engaged)
                      for tr in self.tracks)))

    def _drop(self, drone_id):
        self.lost.add(drone_id)
        self.bodies.pop(drone_id, None)
        self.targets.pop(drone_id, None)
        self.assignment.pop(drone_id, None)

    def metrics(self):
        """Goes to metrics.json under hooks.defender."""
        confirmed = {i for _, tracks in self.track_log for i, _, _ in tracks}
        return {"max_threats": self.max_threats,
                "ever_assigned": self.ever_assigned,
                "confirmed_tracks": len(confirmed)}

    def write_run_files(self, path):
        """Called by TeamRunner at the end of a recorded run: the confirmed-track
        log as tracks.jsonl, one compact line per step, for scoring (P4e) and the
        viewer (P4f)."""
        with open(path / "tracks.jsonl", "w", encoding="utf-8", newline="\n") as f:
            for t, tracks in self.track_log:
                row = {"t": t, "tracks": [
                    {"id": i, "x": p[0], "y": p[1], "z": p[2] if len(p) > 2 else 0.0,
                     "engaged": e}
                    for i, p, e in tracks]}
                f.write(json.dumps(row, separators=(",", ":")) + "\n")

    # --- classify / rank --------------------------------------------------------

    def _nearest_zone(self, position):
        """(zone, distance to its centre, its effective radius) or (None, ...)."""
        best = (None, math.inf, 0.0)
        for zone in self.zones:
            cx, cy, cz = zone.centre
            d = self._dist(position, (cx, cy, cz))
            if d < best[1]:
                radius = zone.r if zone.shape == "disc" else min(zone.w, zone.h) / 2
                best = (zone, d, radius)
        return best

    def _is_threat(self, track):
        """Heading toward the nearest zone, closing, and (if a corridor is set)
        aimed inside it. Uses the track's kinematics only -- never truth."""
        p, v = track.position, track.velocity
        zone, dist, radius = self._nearest_zone(p)
        if zone is None:
            return False
        if dist <= radius:
            return True
        if self.config.engage_range > 0 and dist - radius > self.config.engage_range:
            return False
        to_zone = self._to(p, zone.centre)
        speed = math.hypot(*v)
        if speed < _EPS:
            return False
        toward = sum(a * b for a, b in zip(v, to_zone)) / dist   # closing speed
        if toward < self.config.min_closing:
            return False
        cos = max(-1.0, min(1.0, toward / speed))
        if math.acos(cos) > self.config.approach_angle:
            return False
        if self.config.corridor > 0:
            miss = self._closest_approach(p, v, zone.centre)
            if miss > self.config.corridor + radius:
                return False
        return True

    def _is_friendly(self, track):
        """A track sitting on a responder's own reported position is that responder,
        not a threat (the ground sensors see friendly drones too)."""
        p = track.position
        return any(self._dist(p, (b.x, b.y, b.z)) < _FRIENDLY_RADIUS
                   for b in self.bodies.values())

    def _time_to_zone(self, track):
        """Seconds until the track reaches the nearest zone boundary, at its closing
        speed (floored). Smaller = sooner = handled first."""
        p, v = track.position, track.velocity
        zone, dist, radius = self._nearest_zone(p)
        to_zone = self._to(p, zone.centre)
        norm = math.hypot(*to_zone) or 1.0
        toward = max(sum(a * b for a, b in zip(v, to_zone)) / norm, 0.1)
        return max(dist - radius, 0.0) / toward

    def _closest_approach(self, p, v, centre):
        """How near the track passes the zone centre if it holds its velocity."""
        rel = self._to(p, centre)           # centre - p
        speed2 = sum(x * x for x in v)
        if speed2 < _EPS:
            return math.hypot(*rel)
        tau = max(sum(a * b for a, b in zip(rel, v)) / speed2, 0.0)
        point = [p[k] + v[k] * tau for k in range(len(v))]
        return self._dist(point, centre)

    # --- assign / intercept -----------------------------------------------------

    def _assign(self, threats):
        """One responder per threat (Hungarian on time-to-intercept), the rest
        hold. Keeps a responder on its current track when the cost is close."""
        ready = [i for i in sorted(self.bodies)
                 if self.bodies[i].battery >= self.config.battery_floor]
        if not ready or not threats:
            self.assignment = {}
            for i in self.bodies:
                self.targets[i] = None
            return
        cost, points = [], []
        for i in ready:
            body = self.bodies[i]
            row, prow = [], []
            for track in threats:
                point, tau = self._intercept(body, track)
                if tau is None:
                    row.append(math.inf)
                    prow.append(None)
                else:
                    if self.assignment.get(i) == track.id:
                        tau *= self.config.stickiness
                    row.append(tau)
                    prow.append(point)
            cost.append(row)
            points.append(prow)
        pairs = _hungarian(cost)
        assignment, targets = {}, {i: None for i in self.bodies}
        for r, c in pairs:
            if points[r][c] is None:
                continue
            i = ready[r]
            assignment[i] = threats[c].id
            targets[i] = points[r][c]
        self.assignment = assignment
        self.targets = targets

    def _intercept(self, body, track):
        """(intercept point, time) for a responder at body chasing a track at
        constant velocity, solving |p + v*tau| = speed*tau. None if it cannot
        catch it, in which case aim straight at the track's current position."""
        p_r = (body.x, body.y, body.z)[: self._dim]
        p_t, v_t = track.position, track.velocity
        rel = [p_t[k] - p_r[k] for k in range(self._dim)]
        a = sum(x * x for x in v_t) - body.max_speed ** 2
        b = 2 * sum(rel[k] * v_t[k] for k in range(self._dim))
        c = sum(x * x for x in rel)
        tau = None
        if abs(a) < _EPS:
            if b < -_EPS:
                tau = -c / b
        else:
            disc = b * b - 4 * a * c
            if disc >= 0:
                root = math.sqrt(disc)
                roots = sorted(r for r in ((-b - root) / (2 * a),
                                           (-b + root) / (2 * a)) if r > _EPS)
                tau = roots[0] if roots else None
        if tau is None:
            return tuple(p_t), None
        return tuple(p_t[k] + v_t[k] * tau for k in range(self._dim)), tau

    @property
    def _dim(self):
        return 3 if self.tall else 2

    # --- little vector helpers --------------------------------------------------

    def _to(self, a, b):
        return [b[k] - a[k] for k in range(self._dim)]

    def _dist(self, a, b):
        return math.hypot(*[a[k] - b[k] for k in range(self._dim)])


_SEPARATION = 3.0       # m: push away from a neighbour closer than this
_SEPARATION_GAIN = 1.0


class _Responder(DroneController):
    """One defender drone. Flies at the intercept point the brain gives it, with a
    small push off the nearest neighbour so responders do not collide. Reads only
    its own observation and the shared assignment -- never truth."""

    def __init__(self, coordinator):
        self.coord = coordinator
        self.id = None
        self.max_speed = 10.0

    def reset(self, drone_id, info):
        self.id = drone_id
        self.max_speed = info.get("drone_type", {}).get("max_speed", 10.0)
        self.coord.register(drone_id, self.max_speed)

    def step(self, obs):
        self.coord.report(self.id, obs)
        target = self.coord.targets.get(self.id)
        if target is None or not obs.flags & OBS_POSITION:
            return Command.hold()
        tall = self.coord.tall
        dx, dy = target[0] - obs.x, target[1] - obs.y
        dz = (target[2] - obs.z) if tall and len(target) > 2 else 0.0
        dist = math.hypot(dx, dy, dz)
        if dist < _EPS:
            return Command.hold()
        s = self.max_speed
        vx, vy, vz = dx / dist * s, dy / dist * s, (dz / dist * s if tall else 0.0)
        vx, vy, vz = self._separate(obs, vx, vy, vz, tall)
        return Command.velocity(vx, vy, vz)

    def _separate(self, obs, vx, vy, vz, tall):
        """Nudge away from the nearest neighbour inside _SEPARATION, then keep the
        command within max_speed."""
        near, best = None, _SEPARATION
        for n in obs.neighbours:
            gap = math.hypot(n.dx, n.dy, n.dz if tall else 0.0)
            if gap < best:
                near, best = n, gap
        if near is not None and best > _EPS:
            push = _SEPARATION_GAIN * self.max_speed * (1 - best / _SEPARATION) / best
            vx -= near.dx * push
            vy -= near.dy * push
            if tall:
                vz -= near.dz * push
        speed = math.hypot(vx, vy, vz)
        if speed > self.max_speed:
            k = self.max_speed / speed
            vx, vy, vz = vx * k, vy * k, vz * k
        return vx, vy, vz

    def on_lost(self, reason, t=None):
        self.coord._drop(self.id)
