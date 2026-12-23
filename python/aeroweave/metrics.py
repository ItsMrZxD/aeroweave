"""Measurements taken while a run goes on."""

import math
from collections import Counter
from operator import itemgetter

from .types import (CAUSE_NAMES, CMD_NONE, DRONE_ACTIVE, LINK_DOWNLINK, LINK_RADIO,
                    LINK_UPLINK, OUT_DELIVERED, OUT_LOST, OUT_OUT_OF_RANGE, OUTCOME_NAMES)

DEFAULT_SENSE_RADIUS = 5.0     # m, coverage
SMOOTH_MIN_SPEED = 0.5         # m/s, slower steps do not count towards path_smoothness
SMOOTH_MIN_PATH = 1.0          # m a drone must fly to have a path_smoothness

# These depend on how fast the PC is, so determinism checks leave them out.
WALL_CLOCK_METRICS = ("controller_ms_mean", "controller_ms_max", "wall_time_s",
                      "realtime_factor")


def deterministic(metrics, compute_budget_ms=None):
    """The metrics that the same run always gives again.

    With a compute budget, budget_overruns depends on the PC too.
    """
    skip = set(WALL_CLOCK_METRICS)
    if compute_budget_ms is not None:
        skip.add("budget_overruns")
    return {key: value for key, value in metrics.items() if key not in skip}


class Flight:
    """Path length, smoothness and speed from the true state, once per control step.

    A step counts for a drone's path if it was active when the step began (so
    the step it crashed in counts), and for the mean speed if it is still active
    after it.

    three_d (models 3 and 4): the path length is the length in 3D. The speed stays
    the horizontal speed.
    """

    def __init__(self, three_d=False):
        self.three_d = three_d
        self._last = None      # drone id -> (x, y, heading, active, z)
        self._paths = {}       # drone id -> [length, length at speed, turned]
        self._speed_sum = 0.0
        self._speed_count = 0

    def add(self, truth):
        before = self._last
        now = {}
        for s in truth:
            active = s.status == DRONE_ACTIVE
            now[s.drone_id] = (s.x, s.y, s.heading, active, s.z)
            path = self._paths.setdefault(s.drone_id, [0.0, 0.0, 0.0])
            if before is None:
                continue       # the starting state is not a step
            speed = math.hypot(s.vx, s.vy)
            if active:
                self._speed_sum += speed
                self._speed_count += 1
            old = before.get(s.drone_id)
            if old is None or not old[3]:
                continue
            if self.three_d:
                length = math.hypot(s.x - old[0], s.y - old[1], s.z - old[4])
            else:
                length = math.hypot(s.x - old[0], s.y - old[1])
            path[0] += length
            if speed >= SMOOTH_MIN_SPEED:
                path[1] += length
                path[2] += abs(math.remainder(s.heading - old[2], math.tau))
        self._last = now

    def metrics(self):
        total = sum(path[0] for path in self._paths.values())
        bends = [turned / length for _all, length, turned in self._paths.values()
                 if length >= SMOOTH_MIN_PATH]
        return {
            "path_length_total": total,
            "path_length_mean": total / len(self._paths) if self._paths else 0.0,
            "path_smoothness": sum(bends) / len(bends) if bends else None,
            "mean_speed": (self._speed_sum / self._speed_count
                           if self._speed_count else None),
        }


class Altitude:
    """Height of the active drones (models 3 and 4), counted once per control step, the
    starting state included. Both values are None until a drone has been counted.
    """

    def __init__(self):
        self._highest = None
        self._sum = 0.0
        self._count = 0

    def add(self, truth):
        for s in truth:
            if s.status == DRONE_ACTIVE:
                self._sum += s.z
                self._count += 1
                if self._highest is None or s.z > self._highest:
                    self._highest = s.z

    def metrics(self):
        return {
            "max_altitude": self._highest,
            "mean_altitude": self._sum / self._count if self._count else None,
        }


class AgeOfInformation:
    """How old the newest radio information is, over all (receiver, sender) pairs.

    After every step, each pair that has had a message so far adds one sample:
    now minus the send time of the newest message the receiver has from that
    sender.
    """

    def __init__(self):
        self._newest = {}          # (receiver, sender) -> send time
        self._sum_newest = 0.0     # kept up to date, so a sample costs nothing
        self._age_sum = 0.0
        self._count = 0

    def delivered(self, receiver, sender, sent_at):
        pair = (receiver, sender)
        old = self._newest.get(pair)
        if old is None:
            self._newest[pair] = sent_at
            self._sum_newest += sent_at
        elif sent_at > old:        # a delayed message may arrive after a newer one
            self._newest[pair] = sent_at
            self._sum_newest += sent_at - old

    def sample(self, now):
        """Once per control step, after its deliveries."""
        pairs = len(self._newest)
        if pairs:
            self._age_sum += pairs * now - self._sum_newest
            self._count += pairs

    @property
    def mean(self):
        """Seconds, or None if no message ever arrived."""
        return self._age_sum / self._count if self._count else None


class Separation:
    """Smallest gap between two drones (centre distance minus both radii) so far.

    Fed the true state once per control step, and, where the engine measures it,
    the closest approach over every physics tick of the step (add_ticks). The
    smaller of the two counts, so a pass between two samples is not missed.

    In add(), a drone counts if it was active at the previous call or is now, so
    the two drones of a collision (crashed during the step) are measured too,
    while older wrecks are not.

    three_d (models 3 and 4): the centre distance is the one in 3D.
    """

    def __init__(self, three_d=False):
        self.three_d = three_d
        self.smallest = math.inf
        self._active = set()

    def add_ticks(self, gaps):
        """World.min_separation() of the last step: per drone, None = no other."""
        for gap in gaps:
            if gap is not None and gap < self.smallest:
                self.smallest = gap

    def add(self, truth):
        before = self._active
        now = {s.drone_id for s in truth if s.status == DRONE_ACTIVE}
        self._active = now
        # Sorted sweep along x: stop as soon as no later drone can be closer.
        drones = sorted((s.x, s.y, s.radius, s.z) for s in truth
                        if s.drone_id in now or s.drone_id in before)
        if len(drones) < 2:
            return
        widest = max(d[2] for d in drones)
        best = self.smallest
        three_d = self.three_d
        for i, (x, y, radius, z) in enumerate(drones):
            reach = x + radius + widest
            for j in range(i + 1, len(drones)):
                other_x, other_y, other_radius, other_z = drones[j]
                if other_x - reach >= best:
                    break
                if three_d:
                    gap = (math.hypot(other_x - x, other_y - y, other_z - z)
                           - radius - other_radius)
                else:
                    gap = math.hypot(other_x - x, other_y - y) - radius - other_radius
                if gap < best:
                    best = gap
        self.smallest = best

    @property
    def value(self):
        """The smallest gap in metres, or None if two drones were never compared."""
        return None if math.isinf(self.smallest) else self.smallest


class Coverage:
    """Share of an area that active drones have been close to (mission.coverage).

    The area is cut into cells (the last row and column may be smaller). A cell is
    covered once its centre has been within sense_radius of an active drone.
    Fed the true state once per control step.
    """

    def __init__(self, area, cell, sense_radius=DEFAULT_SENSE_RADIUS):
        x, y = float(area["x"]), float(area["y"])
        w, h, cell = float(area["w"]), float(area["h"]), float(cell)
        if not (w > 0 and h > 0 and cell > 0 and sense_radius > 0):
            raise ValueError("coverage: area w and h, cell and sense_radius must be > 0")
        self.sense_radius = float(sense_radius)
        self._x, self._y, self._cell = x, y, cell
        self._xs = self._centres(x, w, cell)
        self._ys = self._centres(y, h, cell)
        self.total = len(self._xs) * len(self._ys)
        self._covered = set()          # (column, row)
        self.time_90 = None

    @classmethod
    def from_scenario(cls, scenario):
        """A Coverage for the scenario's mission, or None if it has none."""
        spec = scenario.get("mission", {}).get("coverage")
        if spec is None:
            return None
        try:
            return cls(spec["area"], spec["cell"],
                       spec.get("sense_radius", DEFAULT_SENSE_RADIUS))
        except (KeyError, TypeError) as e:
            raise ValueError(f"mission.coverage: {type(e).__name__}: {e}") from None

    @staticmethod
    def _centres(start, length, cell):
        count = max(1, math.ceil(length / cell - 1e-9))
        end = start + length
        return [(start + i * cell + min(start + (i + 1) * cell, end)) / 2
                for i in range(count)]

    def _span(self, centres, start, low, high):
        """Indices of the cells whose centre can lie between low and high."""
        first = max(0, int((low - start) / self._cell) - 1)
        last = min(len(centres), int((high - start) / self._cell) + 2)
        return range(first, max(first, last))

    def add(self, time, truth):
        if len(self._covered) < self.total:
            reach = self.sense_radius
            for s in truth:
                if s.status != DRONE_ACTIVE:
                    continue
                rows = self._span(self._ys, self._y, s.y - reach, s.y + reach)
                for i in self._span(self._xs, self._x, s.x - reach, s.x + reach):
                    dx = self._xs[i] - s.x
                    for j in rows:
                        if math.hypot(dx, self._ys[j] - s.y) <= reach:
                            self._covered.add((i, j))
        if self.time_90 is None and 10 * len(self._covered) >= 9 * self.total:
            self.time_90 = time

    @property
    def share(self):
        return len(self._covered) / self.total


class LinkOutcomes:
    """Counts the engine's radio outcomes, one per receiver and message.

    Messages still on their way when the run ends have no outcome yet.

    detail: the world's outcome detail level (World.set_outcome_detail). At
    "no_out_of_range", also hand over World.out_of_range_counts(). At "off"
    there is nothing to count: radio() and delivery_rate() give None.
    """

    _KEY = itemgetter(2, 6, 7)     # link, outcome, cause

    def __init__(self, detail="all"):
        self.detail = detail
        self._counts = Counter()
        self._unlisted = 0         # radio, out of range, only counted

    def add(self, outcomes):
        self._counts.update(map(self._KEY, outcomes))

    def set_unlisted(self, out_of_range_counts):
        """The world's out_of_range_counts(). They are cumulative, so each call
        replaces the one before."""
        self._unlisted = sum(out_of_range_counts)

    def delivery_rate(self, link):
        """Share of this link's outcomes that were delivered, or None if none."""
        if self.detail == "off":
            return None
        total = self._unlisted if link == LINK_RADIO else 0
        delivered = 0
        for (of, outcome, _cause), count in self._counts.items():
            if of == link:
                total += count
                if outcome == OUT_DELIVERED:
                    delivered += count
        return delivered / total if total else None

    def radio(self):
        """The "radio" metric: drone-to-drone outcomes by kind and cause."""
        if self.detail == "off":
            return None
        by_outcome = dict.fromkeys(OUTCOME_NAMES, 0)
        by_cause = dict.fromkeys(CAUSE_NAMES, 0)
        for (link, outcome, cause), count in self._counts.items():
            if link != LINK_RADIO:
                continue
            by_outcome[outcome] = by_outcome.get(outcome, 0) + count
            if outcome == OUT_LOST:
                for bit in by_cause:
                    if cause & bit:
                        by_cause[bit] += count
        by_outcome[OUT_OUT_OF_RANGE] += self._unlisted
        return {
            "sent": sum(by_outcome.values()),
            **{name: by_outcome[code] for code, name in OUTCOME_NAMES.items()},
            "lost_by_cause": {name: by_cause[bit] for bit, name in CAUSE_NAMES.items()},
            "delivery_rate": self.delivery_rate(LINK_RADIO),
        }


class GroundLink:
    """How the ground-station link did.

    The delivery rates come from the engine's radio outcomes (None if it reports
    none). The sent counts and the age are seen from the runner: every active
    drone's observation is sent each control step, and those made too late to
    arrive before the run ended are not counted.
    """

    def __init__(self, control_dt, delay):
        self.dt = control_dt
        self.delay = delay
        self.observations = []     # newest Obs of each drone heard from
        self._senders = []         # per sense: how many drones sent
        self._commands = 0
        self._age_sum = 0.0
        self._age_count = 0

    def look(self, active, ground):
        """Once per sense. active: ids flying now. ground: the GroundObs list."""
        self._senders.append(len(active))
        self.observations = []
        for obs, age in ground:
            if age < 0:
                continue
            self.observations.append(obs)
            if obs.drone_id in active:
                self._age_sum += age
                self._age_count += 1

    def sent(self, commands):
        """The {drone_id: Command} handed to step_ground."""
        # CMD_NONE changes nothing, so the engine does not send it.
        self._commands += sum(c.kind != CMD_NONE for c in commands.values())

    def metrics(self, outcomes):
        """outcomes: the run's LinkOutcomes."""
        # An observation needs the delay plus up to one step to show up.
        last = len(self._senders) - 2 - math.ceil(self.delay / self.dt - 1e-6)
        return {
            "uplink_sent": self._commands,
            "uplink_delivery_rate": outcomes.delivery_rate(LINK_UPLINK),
            "downlink_sent": sum(self._senders[:max(0, last + 1)]),
            "downlink_delivery_rate": outcomes.delivery_rate(LINK_DOWNLINK),
            "mean_obs_age": (self._age_sum / self._age_count
                             if self._age_count else None),
        }
