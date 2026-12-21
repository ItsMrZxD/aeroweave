"""Why did it fail? (docs/m6-spec.md section 5)

For one failure, look back over the black box of the failed drone and check
every factor: was something going on that could explain it? The first flagged
factor (JSON key "primary") is the first one present, in PRIORITY order. It is
correlational: a factor says what was going on, not that it caused the failure,
and only the order of the list picks the first. (counterfactual.py tests what
changes a failure.) How much a factor says shows
when it is compared with normal flight: the black box checks the same factors in
windows of other drones that ended at the same moment without a failure.
"wind" and "degraded_sensors" are context: never the first flagged factor.

Sensor errors count only if they last: the error vectors are averaged over
ROLLING seconds, so white noise cancels out while a drifting or biased reading
stays. A mean needs at least half the readings a full ROLLING would hold.
Noise that is far larger than the sensor's own is the exception: it also cancels
out of the mean, so gps_noisy looks at the spread of the errors instead.
"""

import math
from collections import Counter, deque
from typing import NamedTuple

from .types import (CMD_TURN, CMD_VELOCITY, DRONE_ACTIVE, FAULT_NAMES, HIT_DRONE,
                    HIT_EDGE, HIT_OBSTACLE, LINK_RADIO, LINK_UPLINK, OBS_POSITION,
                    OUT_DELIVERED, OUT_RECEIVER_GONE)

# Every factor, in the order explanations list them.
FACTORS = ("controller_error", "drone_failure", "battery_empty", "fault_active",
           "missed_neighbour", "neighbour_error", "gps_error", "gps_noisy",
           "messages_lost", "stale_ground_info", "command_not_followed", "wind",
           "degraded_sensors", "budget_overrun", "saw_it_coming", "static_obstacle")
CONTEXT = ("wind", "degraded_sensors")       # never the first flagged factor
PRIORITY = ("controller_error", "drone_failure", "battery_empty", "missed_neighbour",
            "gps_error", "gps_noisy", "neighbour_error", "messages_lost",
            "stale_ground_info", "command_not_followed", "budget_overrun",
            "fault_active", "saw_it_coming", "static_obstacle")
UNEXPLAINED = "unexplained"
CAUSES = PRIORITY + (UNEXPLAINED,)

SENSOR_ERROR = 1.0         # m, a mean reading error this large is wrong
SENSOR_SIGMAS = 2.0        # ... unless this many standard deviations is more
ROLLING = 1.0              # s, sensor errors are averaged over this long
NOISY = 2.0                # times the nominal GPS noise: a spread this large is noisy
NOISY_FLOOR = 0.1          # m, ... and it is at least this large
NOISY_READINGS = 5         # fewer readings than this say nothing about a spread
NO_POSITION = 1.0          # s without a fresh position
GROUND_AGE = 1.0           # s, older ground information is stale
COMMAND_ERROR = 1.0        # m/s (turn drones also rad/s), mean
STRONG_WIND = 2.0          # m/s
CRITICAL = 2.0             # s to contact below which seeing a drone matters
MISSED = 2                 # critical steps it went unseen
SEEN_SHARE = 0.5           # of the steps in range the drone it hit was observed
SEEN = 0.25                # s it was observed, at least
LOOK_BACK = 1.0            # s before a static hit in which a beam could report it
NEAR = 3.0                 # m, ... with a reading no longer than this
ON_IT = 0.5                # m, ... that ends this close to it, or
ON_SIGMAS = 3.0            # ... within this many standard deviations of noise
_EPSILON = 1e-9


class Failure(NamedTuple):
    t: float
    drone: int               # -1: the fleet controller
    event: str               # "collision", "drone_lost" or "controller_error"
    other: int = -1          # the drone it hit
    what: int | None = None  # collision: HIT_*
    reason: str | None = None     # drone_lost: "crash", "battery", "failure"
    message: str | None = None    # controller_error


class Factor(NamedTuple):
    present: bool
    value: object
    detail: str


class RangeFinder(NamedTuple):
    """The range finder of a drone type (the engine's defaults if not said)."""

    beams: int
    fov: float
    max_range: float
    noise: float


class DroneSpec(NamedTuple):
    """What the scenario says about one drone (the engine's defaults if not)."""

    turns: bool
    max_speed: float
    min_speed: float
    max_turn_rate: float
    position_noise: float
    neighbour_range: float
    neighbour_noise: float
    position_rate: float | None = None      # Hz, None = every control step
    degraded: tuple = ()     # "name=value" of the sensor settings that degrade it
    finder: RangeFinder | None = None

    @classmethod
    def of(cls, kind, control_hz=50):
        sensors = kind.get("sensors", {})
        found = [(name, sensors.get(name, 0)) for name in
                 ("neighbour_miss", "position_drift", "velocity_bias", "heading_drift")]
        found = [(name, value) for name, value in found if value > 0]
        rate = sensors.get("position_rate")
        if rate is not None and rate < control_hz - _EPSILON:
            found.append(("position_rate", rate))
        finder = sensors.get("range", {})
        ranger = None if "range" not in sensors else RangeFinder(
            int(finder.get("beams", 16)), finder.get("fov", 6.2832),
            finder.get("max_range", 20.0), finder.get("noise", 0.05))
        found += [(name, finder[name]) for name in ("p_short", "p_max", "p_rand")
                  if finder.get(name, 0) > 0]
        return cls(kind.get("commands") == "turn", kind.get("max_speed", 10.0),
                   kind.get("min_speed", 0.0), kind.get("max_turn_rate", 1.0),
                   sensors.get("position_noise", 0.5),
                   sensors.get("neighbour_range", 0.0),
                   sensors.get("neighbour_noise", 0.3), rate,
                   tuple(f"{name}={value:g}" for name, value in found), ranger)


class Scene:
    """What explaining needs to know about a run."""

    def __init__(self, scenario, control_dt, window):
        types = scenario.get("drone_types", {})
        control_hz = scenario.get("control_hz", 50)
        self.drones = {d["id"]: DroneSpec.of(types.get(d.get("type"), {}), control_hz)
                       for d in sorted(scenario.get("drones", []), key=lambda d: d["id"])}
        wind = scenario.get("wind", {})
        self.steady = wind.get("steady", (0.0, 0.0))
        self.zones = wind.get("zones", [])
        world = scenario.get("world", {})
        self.width, self.height = world.get("width"), world.get("height")
        self.obstacles = scenario.get("obstacles", [])
        self.dt = control_dt
        self.window = window

    def wind(self, x, y):
        """Steady plus zone wind at a place (m/s). Python does not see gusts."""
        wx, wy = self.steady[0], self.steady[1]      # model 3 may add a vertical part
        for zone in self.zones:
            if _inside(zone["shape"], x, y):
                wx += zone["wind"][0]
                wy += zone["wind"][1]
        return wx, wy


def _inside(shape, x, y):
    if shape["type"] == "rect":
        return (shape["x"] <= x <= shape["x"] + shape["w"]
                and shape["y"] <= y <= shape["y"] + shape["h"])
    inside = False
    points = shape["points"]
    for (ax, ay), (bx, by) in zip(points, points[1:] + points[:1]):
        if (ay > y) != (by > y) and x < ax + (y - ay) * (bx - ax) / (by - ay):
            inside = not inside
    return inside


def _outline(shape):
    """The corners of a rect or polygon, in order."""
    if shape["type"] == "rect":
        x, y, w, h = (shape[k] for k in ("x", "y", "w", "h"))
        return [(x, y), (x + w, y), (x + w, y + h), (x, y + h)]
    return [tuple(point) for point in shape["points"]]


def _segment_distance(x, y, a, b):
    ax, ay = a
    dx, dy = b[0] - ax, b[1] - ay
    length = dx * dx + dy * dy
    along = _clamp(((x - ax) * dx + (y - ay) * dy) / length, 0.0, 1.0) if length else 0.0
    return math.hypot(x - ax - along * dx, y - ay - along * dy)


def _edge_distance(shape, x, y):
    """From a place to the outline of a shape."""
    points = _outline(shape)
    return min(_segment_distance(x, y, a, b)
               for a, b in zip(points, points[1:] + points[:1]))


class _Case(NamedTuple):
    failure: Failure
    scene: Scene
    spec: DroneSpec | None
    history: list      # the Steps the drone began flying, oldest first
    window: list       # those in the explain window
    recent: list       # all Steps in the window (the other drone in a collision)

    @property
    def hit(self):
        """The drone it hit, or -1."""
        f = self.failure
        return f.other if f.event == "collision" and f.what == HIT_DRONE else -1


def _controller_error(case):
    f = case.failure
    if f.event != "controller_error":
        return Factor(False, None, "")
    return Factor(True, f.message, f"the controller raised {f.message}")


def _drone_failure(case):
    present = case.failure.reason == "failure"
    return Factor(present, None, "a drone_failure fault stopped it" if present else "")


def _battery_empty(case):
    present = case.failure.reason == "battery"
    return Factor(present, None, "its battery was empty" if present else "")


def _fault_active(case):
    # Any kind: gps_jump (a GPS fault, gps_error measures it) and range_burst too.
    found = {}                     # drone id -> fault names seen in the window
    for i in dict.fromkeys((case.failure.drone, case.hit)):
        names = {name for step in case.recent for name in step.faults.get(i, ())}
        if names:
            found[i] = sorted(names, key=_fault_order)
    names = sorted({n for each in found.values() for n in each}, key=_fault_order)
    detail = "; ".join(f"{', '.join(each)} on drone {i}" for i, each in found.items())
    return Factor(bool(names), names, detail)


def _fault_order(name):
    order = list(FAULT_NAMES.values())
    return order.index(name) if name in order else len(order)


def _seen(step, me_id, other_id):
    """Is other_id in range of me_id at this step, and does it report it?

    (None, False) if it is not flying, or there are no observations.
    """
    obs = step.obs.get(me_id)
    other = step.truth.get(other_id)
    if obs is None or other is None or other.status != DRONE_ACTIVE:
        return None, False
    me = step.truth[me_id]
    distance = math.hypot(other.x - me.x, other.y - me.y)
    return distance, any(n.other_id == other_id for n in obs.neighbours)


def _time_to_contact(me, other):
    """Seconds until two States touch at the speed they close in now, or None if
    they are not closing in."""
    dx, dy = other.x - me.x, other.y - me.y
    distance = math.hypot(dx, dy)
    if distance <= 0.0:
        return 0.0
    closing = -(dx * (other.vx - me.vx) + dy * (other.vy - me.vy)) / distance
    if closing <= 0.0:
        return None
    return max(0.0, distance - me.radius - other.radius) / closing


def _threat(case):
    """The drone that matters: the one it hit, else the one that came closest to
    contact (smallest time to contact) in the window. -1 if none closed in."""
    if case.hit >= 0:
        return case.hit
    me_id = case.failure.drone
    best, who = math.inf, -1
    hypot = math.hypot
    for step in case.window:
        me = step.truth[me_id]
        x, y, vx, vy, radius = me.x, me.y, me.vx, me.vy, me.radius
        for i, other in step.truth.items():
            if i == me_id or other.status != DRONE_ACTIVE:
                continue
            # _time_to_contact(me, other), written out: a swarm asks it for every
            # drone at every step.
            dx, dy = other.x - x, other.y - y
            distance = hypot(dx, dy)
            if distance <= 0.0:
                left = 0.0
            else:
                closing = -(dx * (other.vx - vx) + dy * (other.vy - vy)) / distance
                if closing <= 0.0:
                    continue
                left = max(0.0, distance - radius - other.radius) / closing
            if left < best or (left == best and i < who):
                best, who = left, i
    return who


def _missed_neighbour(case):
    spec, me_id = case.spec, case.failure.drone
    critical = missed = gap = longest = 0
    name = -1
    if spec and spec.neighbour_range > 0:
        name = _threat(case)
        for step in case.window:
            distance, seen = _seen(step, me_id, name)
            left = (None if distance is None else
                    _time_to_contact(step.truth[me_id], step.truth[name]))
            if (left is None or left >= CRITICAL
                    or distance > spec.neighbour_range - _EPSILON):
                gap = 0
                continue
            critical += 1
            gap = 0 if seen else gap + 1
            missed += not seen
            longest = max(longest, gap)
    value = {"missed": missed, "critical": critical, "longest_gap": longest}
    if missed < MISSED:
        return Factor(False, value, "")
    hit = " (the drone it hit)" if name == case.hit else ""
    return Factor(True, value,
                  f"it did not see drone {name}{hit} at {missed} of the {critical} steps "
                  f"in which they were less than {CRITICAL:.0f} s from contact (longest "
                  f"gap {longest} step{'s' if longest != 1 else ''})")


class _Mean:
    """The mean of the 2D errors of the last ROLLING seconds."""

    def __init__(self, rate):
        self.need = max(1, math.ceil(rate * ROLLING / 2 - _EPSILON))
        self.samples = deque()
        self.x = self.y = 0.0

    def add(self, t, x, y):
        """Take in one error; return the size of the mean error, 0 if too few."""
        samples = self.samples
        samples.append((t, x, y))
        self.x += x
        self.y += y
        while samples[0][0] <= t - ROLLING + 1e-6:
            _t, old_x, old_y = samples.popleft()
            self.x -= old_x
            self.y -= old_y
        if len(samples) < self.need:
            return 0.0
        return math.hypot(self.x, self.y) / len(samples)


def _since(case):
    """(start of the window, the drone's steps that can count towards a mean in it)."""
    start = case.failure.t - case.scene.window - _EPSILON
    return start, [s for s in case.history if s.t >= start - ROLLING]


def _neighbour_error(case):
    spec, me_id = case.spec, case.failure.drone
    worst, who = 0.0, -1
    if spec:
        start, steps = _since(case)
        means = {}                 # other id -> _Mean
        for step in steps:
            obs = step.obs.get(me_id)
            if obs is None:
                continue
            me = step.truth[me_id]
            for n in obs.neighbours:
                other = step.truth.get(n.other_id)
                if other is None:
                    continue
                mean = means.get(n.other_id)
                if mean is None:
                    mean = means[n.other_id] = _Mean(1.0 / case.scene.dt)
                # Against where it really was, seen from where this drone really was.
                size = mean.add(step.t, n.dx - (other.x - me.x), n.dy - (other.y - me.y))
                if size > worst and step.t >= start:
                    worst, who = size, n.other_id
    limit = spec and max(SENSOR_ERROR, SENSOR_SIGMAS * spec.neighbour_noise)
    if who < 0 or worst <= limit:
        return Factor(False, worst, "")
    return Factor(True, worst, f"it saw drone {who} {worst:.1f} m from where it was, "
                               f"on average over {ROLLING:.0f} s")


def _gps_error(case):
    spec, me_id = case.spec, case.failure.drone
    worst = gap = 0.0
    if spec and case.window:
        start = case.window[0].t
        last = case.history[0].t       # when it last had a fresh position
        rate = 1.0 / case.scene.dt
        mean = _Mean(min(rate, spec.position_rate or rate))
        for step in case.history:
            obs = step.obs.get(me_id)
            if obs is None:
                continue
            fresh = obs.flags & OBS_POSITION
            if fresh:
                last = step.t
            size = 0.0
            if fresh and step.t >= start - ROLLING:
                me = step.truth[me_id]
                size = mean.add(step.t, obs.x - me.x, obs.y - me.y)
            if step.t >= start:
                gap = max(gap, step.t - last)
                worst = max(worst, size)
    said = []
    if spec and worst > max(SENSOR_ERROR, SENSOR_SIGMAS * spec.position_noise):
        said.append(f"its position readings were off by {worst:.1f} m on average over "
                    f"{ROLLING:.0f} s")
    if gap > NO_POSITION + _EPSILON:
        said.append(f"it had no fresh position for {gap:.1f} s")
    return Factor(bool(said), {"error": worst, "gap": gap}, " and ".join(said))


class _Spread:
    """The standard deviation per axis of the 2D errors of the last ROLLING seconds."""

    def __init__(self, rate):
        self.need = max(NOISY_READINGS, math.ceil(rate * ROLLING / 2 - _EPSILON))
        self.samples = deque()

    def add(self, t, x, y):
        """Take in one error; return the standard deviation, 0 if too few."""
        samples = self.samples
        samples.append((t, x, y))
        while samples[0][0] <= t - ROLLING + 1e-6:
            samples.popleft()
        count = len(samples)
        if count < self.need:
            return 0.0
        total = 0.0
        _t, xs, ys = zip(*samples)
        for values in (xs, ys):
            mean = sum(values) / count
            total += sum([(v - mean) ** 2 for v in values])
        return math.sqrt(total / (2 * count))


def _gps_noisy(case):
    spec, me_id = case.spec, case.failure.drone
    worst = 0.0
    if spec:
        start, steps = _since(case)
        rate = 1.0 / case.scene.dt
        spread = _Spread(min(rate, spec.position_rate or rate))
        for step in steps:
            obs = step.obs.get(me_id)
            if obs is None or not obs.flags & OBS_POSITION:
                continue
            me = step.truth[me_id]
            size = spread.add(step.t, obs.x - me.x, obs.y - me.y)
            if step.t >= start:
                worst = max(worst, size)
    present = bool(spec) and worst > max(NOISY_FLOOR, NOISY * spec.position_noise)
    detail = (f"its position readings scattered by {worst:.1f} m (standard deviation "
              f"over {ROLLING:.0f} s, nominal {spec.position_noise:g} m)"
              if present else "")
    return Factor(present, worst, detail)


def _messages_lost(case):
    me_id = case.failure.drone
    outcomes, causes = Counter(), Counter()
    if me_id >= 0:
        for step in case.window:
            for o in step.involving(me_id):
                # A receiver that is gone is what a failure leads to, not a cause.
                if (o.to_id == me_id and o.link in (LINK_RADIO, LINK_UPLINK)
                        and o.outcome not in (OUT_DELIVERED, OUT_RECEIVER_GONE)):
                    outcomes[o.outcome_name] += 1
                    causes.update(o.causes)
    if not outcomes:
        return Factor(False, {}, "")
    value = {"by_outcome": dict(sorted(outcomes.items())),
             "by_cause": dict(sorted(causes.items()))}
    kinds = ", ".join(f"{n} {name}" for name, n in value["by_outcome"].items())
    total = sum(outcomes.values())
    return Factor(True, value, f"{total} message{'s' if total != 1 else ''} to it "
                               f"did not arrive ({kinds})")


def _stale_ground_info(case):
    me_id = case.failure.drone
    oldest = 0.0
    if me_id >= 0:
        for step in case.window:
            if step.ground is not None:
                age = step.ground.get(me_id)
                # Never heard of: as old as the run.
                oldest = max(oldest, step.t if age is None else age)
    if oldest <= GROUND_AGE + _EPSILON:
        return Factor(False, oldest, "")
    return Factor(True, oldest, "the ground station's information about it was up to "
                                f"{oldest:.1f} s old")


def _clamp(value, low, high):
    return min(max(value, low), high)


def _command_not_followed(case):
    spec, me_id, dt = case.spec, case.failure.drone, case.scene.dt
    speed_error = rate_error = 0.0
    count = 0
    if spec:
        for step in case.window:
            # The step it was lost in does not count: a wreck has no speed.
            after = step.after and step.after.get(me_id)
            command = step.asked.get(me_id)
            if after is None or after.status != DRONE_ACTIVE or command is None:
                continue
            if command.kind == CMD_VELOCITY and not spec.turns:
                vx, vy = command.a, command.b
                length = math.hypot(vx, vy)
                if length > spec.max_speed:
                    vx, vy = vx * spec.max_speed / length, vy * spec.max_speed / length
                speed_error += math.hypot(vx - after.vx, vy - after.vy)
            elif command.kind == CMD_TURN and spec.turns:
                speed = _clamp(command.a, spec.min_speed, spec.max_speed)
                rate = _clamp(command.b, -spec.max_turn_rate, spec.max_turn_rate)
                turned = math.remainder(after.heading - step.truth[me_id].heading,
                                        math.tau)
                speed_error += abs(speed - math.hypot(after.vx, after.vy))
                rate_error += abs(rate - turned / dt)
            else:
                continue
            count += 1
    if count:
        speed_error /= count
        rate_error /= count
    present = max(speed_error, rate_error) > COMMAND_ERROR
    if spec and spec.turns:
        value = {"speed": speed_error, "turn_rate": rate_error}
        detail = (f"it was off its command by {speed_error:.1f} m/s and "
                  f"{rate_error:.1f} rad/s on average")
    else:
        value = speed_error
        detail = f"it was {speed_error:.1f} m/s off its command on average"
    return Factor(present, value, detail if present else "")


def _wind(case):
    me_id = case.failure.drone
    strongest = 0.0
    if case.spec:
        for step in case.window:
            me = step.truth[me_id]
            strongest = max(strongest, math.hypot(*case.scene.wind(me.x, me.y)))
    present = strongest > STRONG_WIND
    return Factor(present, strongest,
                  f"it flew in {strongest:.1f} m/s of wind" if present else "")


def _degraded_sensors(case):
    """Context: sensor settings of its type that make it see worse all the time."""
    found = list(case.spec.degraded) if case.spec else []
    return Factor(bool(found), found,
                  f"its sensors are degraded: {', '.join(found)}" if found else "")


def _budget_overrun(case):
    count = sum(step.overrun for step in case.window)
    detail = (f"the controller went over its compute budget {count} "
              f"time{'s' if count != 1 else ''}")
    return Factor(count > 0, count, detail if count else "")


def _hit_object(case):
    """How far a place is from the static thing that was hit, as a function of
    (x, y); None if the scenario does not say where it is.

    The collision does not say which obstacle or wall: it is the one nearest to
    where the drone ended up.
    """
    scene, me_id = case.scene, case.failure.drone
    if not case.history:
        return None
    last = case.history[-1]
    me = (last.after or {}).get(me_id) or last.truth[me_id]
    if case.failure.what == HIT_OBSTACLE:
        things = [lambda x, y, shape=shape: _edge_distance(shape, x, y)
                  for shape in scene.obstacles]
    elif scene.width is not None and scene.height is not None:
        things = [lambda x, y: abs(x), lambda x, y: abs(scene.width - x),
                  lambda x, y: abs(y), lambda x, y: abs(scene.height - y)]
    else:
        things = []
    return min(things, key=lambda distance: distance(me.x, me.y), default=None)


def _beam_saw(case):
    """Did a range beam report the hit object from nearby shortly before the hit?
    None if the black box has no readings, or the object cannot be placed."""
    finder = case.spec and case.spec.finder
    distance = _hit_object(case)
    if finder is None or distance is None:
        return None
    me_id = case.failure.drone
    close = max(ON_IT, ON_SIGMAS * finder.noise)
    seen = None
    for step in case.history:
        obs = step.obs.get(me_id)
        if obs is None or not obs.ranges or step.t < case.failure.t - LOOK_BACK - _EPSILON:
            continue
        seen = False
        me = step.truth[me_id]
        for beam, reading in enumerate(obs.ranges):
            # None: a dead beam. A reading of max_range means nothing was hit.
            if reading is None or reading > NEAR or reading >= finder.max_range:
                continue
            angle = me.heading + finder.fov * ((beam + 0.5) / finder.beams - 0.5)
            if distance(me.x + reading * math.cos(angle),
                        me.y + reading * math.sin(angle)) <= close:
                return True
    return seen


def _static_obstacle(case):
    f = case.failure
    if f.event != "collision" or f.what not in (HIT_OBSTACLE, HIT_EDGE):
        return Factor(False, None, "")
    edge = f.what == HIT_EDGE
    has_finder = bool(case.spec and case.spec.finder)
    seen = _beam_saw(case)
    # info["scenario"], which reset() gets, holds the world size and every obstacle.
    listed = case.scene.width is not None if edge else bool(case.scene.obstacles)
    if not has_finder:
        ranger = "no range finder"
    elif seen is None:
        ranger = "no range readings to check"
    else:
        ranger = (f"its range finder {'reported' if seen else 'did not report'} it "
                  f"within {NEAR:.0f} m in the last {LOOK_BACK:.0f} s")
    known = ("world size" if edge else "obstacle") + (
        ' is in the scenario, which reset() gets as info["scenario"]' if listed
        else " is not in the scenario")
    thing = "the world edge" if edge else "an obstacle"
    could = " it could have known about" if listed or seen else ""
    value = {"hit": "edge" if edge else "obstacle", "range_finder": has_finder,
             "seen": seen, "in_scenario": listed}
    return Factor(True, value, f"it flew into {thing}{could} ({ranger}; {known})")


def _saw_it_coming(case, factors):
    """The algorithm had the information and still failed."""
    spec, me_id, hit = case.spec, case.failure.drone, case.hit
    in_range = count = 0
    if spec and hit >= 0:
        for step in case.window:
            distance, seen = _seen(step, me_id, hit)
            if distance is not None and distance <= spec.neighbour_range - _EPSILON:
                in_range += 1
                count += seen
    seconds = count * case.scene.dt
    present = (in_range > 0 and count >= SEEN_SHARE * in_range
               and seconds >= SEEN - _EPSILON
               and not any(f.present for name, f in factors.items()
                           if name not in CONTEXT))
    return Factor(present, seconds, f"it had seen drone {hit} for {seconds:.1f} s and "
                                    "still hit it" if present else "")


_CHECKS = {
    "controller_error": _controller_error,
    "drone_failure": _drone_failure,
    "battery_empty": _battery_empty,
    "fault_active": _fault_active,
    "missed_neighbour": _missed_neighbour,
    "neighbour_error": _neighbour_error,
    "gps_error": _gps_error,
    "gps_noisy": _gps_noisy,
    "messages_lost": _messages_lost,
    "stale_ground_info": _stale_ground_info,
    "command_not_followed": _command_not_followed,
    "wind": _wind,
    "degraded_sensors": _degraded_sensors,
    "budget_overrun": _budget_overrun,
    "static_obstacle": _static_obstacle,
}


def primary_cause(present):
    """The first flagged factor: the first of PRIORITY among the present ones."""
    return next((name for name in PRIORITY if name in present), UNEXPLAINED)


def _headline(f):
    who = f"Drone {f.drone}"
    if f.event == "controller_error":
        who = (f"Drone {f.drone}'s controller" if f.drone >= 0
               else "The fleet controller")
        what = "raised an error"
    elif f.event == "collision":
        what = {HIT_DRONE: f"hit drone {f.other}", HIT_OBSTACLE: "hit an obstacle",
                HIT_EDGE: "hit the world edge"}.get(f.what, "collided")
    else:
        what = {"battery": "ran out of battery", "failure": "failed",
                "crash": "crashed"}.get(f.reason, "was lost")
    return f"{who} {what} at {f.t:.2f} s"


def _sentence(failure, primary, factors):
    if primary == UNEXPLAINED:
        why = "none of the checked factors was present"
    elif primary == "controller_error":
        why = " ".join(str(failure.message).split())[:200].rstrip(".")
    elif primary == "fault_active":
        why = f"a fault was active: {factors[primary].detail}"
    else:
        why = factors[primary].detail
    faults = factors["fault_active"]
    if faults.present and primary not in ("fault_active", "drone_failure"):
        why += f" ({', '.join(faults.value)} fault active)"
    if primary != UNEXPLAINED:
        why = f"first flagged factor: {why}"
    return f"{_headline(failure)}; {why}."


def check(failure, steps, scene):
    """{factor: Factor} for the failure.

    steps: the black box's Steps, oldest first, up to the one the failure is in.
    A window of normal flight is checked the same way, as a Failure with the
    event "normal".
    """
    start = failure.t - scene.window - _EPSILON
    recent = [s for s in steps if start <= s.t <= failure.t + _EPSILON]
    history = [s for s in steps
               if s.t <= failure.t + _EPSILON and s.flying(failure.drone)]
    case = _Case(failure, scene, scene.drones.get(failure.drone), history,
                 [s for s in history if s.t >= start], recent)
    factors = {name: look(case) for name, look in _CHECKS.items()}
    factors["saw_it_coming"] = _saw_it_coming(case, factors)
    return factors


def present(factors):
    """The names of the factors that are present, in FACTORS order."""
    return [name for name in FACTORS if factors[name].present]


def explain(failure, steps, scene):
    """One entry of explanations.json. See check() for the arguments."""
    factors = check(failure, steps, scene)
    primary = primary_cause({name for name, f in factors.items() if f.present})
    return {
        "t": failure.t, "drone": failure.drone, "event": failure.event,
        "other": failure.other, "primary": primary, "correlational": True,
        "factors": [{"name": name, **factors[name]._asdict()} for name in FACTORS],
        "summary": _sentence(failure, primary, factors),
    }


def cause_counts(failures):
    """{first flagged factor: how many failures}, in priority order."""
    counts = Counter(f["primary"] for f in failures)
    return {name: counts[name] for name in CAUSES if counts[name]}
