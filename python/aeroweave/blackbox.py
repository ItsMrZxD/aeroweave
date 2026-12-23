"""Black-box flight recorder (docs/design.md).

The last blackbox_seconds of control steps are kept for every drone. When
something goes wrong with a drone, its buffer runs on for AFTER more seconds
(if it is still flying) and is then written to blackbox/. The same buffers feed
the failure explanations (explain.py), also when nothing is written.

All drones share one list of Steps, which only holds what the runner has at
hand anyway; one drone's lines are put together when they are written. A drone
has an entry for every step it began flying. A second trigger while a drone's
file is still waiting goes into that file; the index lists each file once, under
its first trigger.

Files are written for the first max_files failures of a run only (budget
overruns that trigger have their own count of the same size). Every failure is
explained, with or without a file.

To compare with, windows of normal flight are checked for the same factors,
matched in time: for each failure at t, up to MATCHED other drones that were
flying then and had no failure from t minus the explain window until t + AFTER,
over the same window. If there is none, a random window of the run stands in
("matched": false), one of FALLBACK picked evenly from all (drone, time) pairs
with a whole window gone by and no failure near it. The run's seed decides
which. Each says the failure it is for (its number in the list, from 0).

Entry (one JSON line): what holds at time t, when the controller looked, and
what happened in the control step that began then:

    t         s
    truth     {status, x, y, vx, vy, heading, battery}
    obs       the drone's own sensor readings (also in ground-link runs), or
              null: {flags, fresh, x, y, vx, vy, heading, battery,
              neighbours: [[id, dx, dy, dvx, dvy, heading]],
              ranges: [m, -1 = dead beam], messages: [msg_id]}
    cmd       [kind, a, b] sent to this drone this step, or null
    send      to_id of each message in that command
    notes     {key: value}
    radio     outcomes finalised this step with this drone as sender or receiver:
              [sent, done, link, msg_id, from_id, to_id, outcome, [causes]]
    faults    names of the faults active on it
    others    [[id, x, y, vx, vy, heading]] true state of the other flying drones
              within 1.5 x its neighbour range (20 m without one)
    ground_age  only in ground-link runs: age (s) of the newest observation the
              station had of this drone when the controller looked, null = none

On the 3D models (3 and 4) each part also holds the third dimension, added after
the 2D fields: truth gets z, vz, tilt; obs gets z, vz, altitude; a neighbour row
gets dz, dvz after its heading; an "others" row gets z, vz after its heading. On
model 4 cmd is [kind, a, b, c, d]. Models 1 and 2 write exactly what is listed
above.
"""

import math
import random
from collections import deque
from itertools import islice

from . import explain
from .command import Command
from .models import is_3d, model_of
from .types import (CMD_NONE, CMD_TURN, DRONE_ACTIVE, EV_COLLISION, EV_DRONE_LOST,
                    EV_FAULT, EV_FAULT_END, FAULT_NAMES, LOST_NAMES)

AFTER = 1.0           # s a drone's buffer runs on after a trigger
OTHERS_RADIUS = 20.0  # m, for a drone without a neighbour sensor
_FRESH_ORDER = ("position", "velocity", "heading", "battery")
MATCHED = 3           # windows of normal flight per failure, at most
FALLBACK = 5          # random windows kept for failures without a matched one


class Step:
    """One control step, for all drones."""

    __slots__ = ("t", "truth", "obs", "commands", "asked", "notes", "after",
                 "outcomes", "faults", "ground", "overrun", "_involving")

    def __init__(self, t, truth, obs, commands, asked, notes, after, outcomes, faults,
                 ground, overrun):
        self.t = t
        self.truth = truth          # id -> State at t
        self.obs = obs              # id -> Obs the drone's own sensors made at t
        self.commands = commands    # id -> Command sent in this step
        self.asked = asked          # id -> the Command the controller wants flown
        self.notes = notes          # id -> {key: value}
        self.after = after          # id -> State after the step, None if none taken
        self.outcomes = outcomes    # RadioOutcomes finalised in this step
        self.faults = faults        # id -> fault names active in this step
        self.ground = ground        # id -> ground obs age; None = no ground link
        self.overrun = overrun      # the controller was over its compute budget
        self._involving = None

    def flying(self, drone_id):
        state = self.truth.get(drone_id)
        return state is not None and state.status == DRONE_ACTIVE

    def involving(self, drone_id):
        """The outcomes with this drone as sender or receiver."""
        if self._involving is None:
            found = self._involving = {}
            for o in self.outcomes:
                found.setdefault(o.from_id, []).append(o)
                if o.to_id != o.from_id:
                    found.setdefault(o.to_id, []).append(o)
        return self._involving.get(drone_id, ())


class _Sample:
    """Up to `size` of the candidates offered, each as likely as any other.

    make() is only called for candidates that get in, at least for a while
    (reservoir sampling, Li's algorithm L, so most are skipped without a draw).
    """

    def __init__(self, size, seed):
        self.size = size
        self.rng = random.Random(seed)
        self.items = []
        self._seen = 0
        self._next = None      # number of the next candidate to take, once full
        self._w = 1.0

    def offer(self, candidates, make):
        first = self._seen
        self._seen += len(candidates)
        for number, candidate in enumerate(candidates, first):
            if len(self.items) == self.size:
                break
            self.items.append(make(candidate))
            if len(self.items) == self.size:
                self._next = number
                self._skip()
        while self._next is not None and self._next < self._seen:
            self.items[self.rng.randrange(self.size)] = make(
                candidates[self._next - first])
            self._skip()

    def _skip(self):
        # 1 - random() is never 0, so the logarithms exist.
        self._w *= math.exp(math.log(1.0 - self.rng.random()) / self.size)
        self._w = min(self._w, 1.0 - 1e-12)
        self._next += 1 + math.floor(math.log(1.0 - self.rng.random())
                                     / math.log1p(-self._w))


class BlackBox:
    """The buffers of one run, its triggers and its failure explanations.

    output: the run's Recorder (or NullRecorder).
    skip_overruns: budget overruns throw commands away, so they are triggers.
    """

    def __init__(self, scenario, control_dt, seconds, window, output,
                 skip_overruns=False, max_files=10, seed=0):
        self.scene = explain.Scene(scenario, control_dt, window)
        self.output = output
        self._three_d = is_3d(scenario)
        self._four = model_of(scenario) == 4     # commands of four numbers
        self.skip_overruns = skip_overruns
        self._written = max(1, round(seconds / control_dt))     # steps in a file
        # The explanations may look further back than a file does: the window, a
        # second before it for the rolling means, and the time a window of normal
        # flight waits to be sure no failure follows.
        # (Both kinds of normal window are checked that much later.)
        looked = math.ceil((window + explain.ROLLING + AFTER) / control_dt) + 3
        self.steps = deque(maxlen=max(self._written, looked))
        self.max_files = max_files
        self._filed = 0             # failures that have had their file
        self._overrun_files = 0
        self._random = _Sample(FALLBACK, seed)
        self._choice = random.Random(seed)
        self._waiting = deque()     # (failure number, Failure, step number) to match
        self._matched = []          # windows of normal flight found for failures
        self._unmatched = []        # numbers of the failures that found none
        self._count = self._decided = 0     # steps taken in, and offered as random
        self._failed = {}           # drone id (-1: all) -> times of its failures
        self.normal_windows = []    # set by finish()
        self.failures = []          # explanations, in the order things happened
        self.index = []             # of the files written
        self._pending = {}          # drone id -> (time, event) of its first trigger
        self._faults = {}           # drone id -> set of active fault codes
        self._fault_names = {}      # drone id -> names, replaced when they change
        self._asked = {i: Command(CMD_TURN, drone.min_speed, 0.0) if drone.turns
                       else Command.velocity(0.0, 0.0)
                       for i, drone in self.scene.drones.items()}

    def step(self, t, now, truth, obs, commands, notes, after, outcomes, events,
             ground=None, overrun=False, error=None):
        """Take in one control step.

        t, truth, obs: before the step. now, after: time and truth after it
        (after None: the step was not taken). commands: what was sent.
        error: (drone id or -1, message) if the controller failed in it.
        """
        asked = self._asked
        changed = {i: c for i, c in commands.items() if c.kind != CMD_NONE}
        if changed:
            asked = self._asked = {**asked, **changed}
        step = Step(t, {s.drone_id: s for s in truth}, {o.drone_id: o for o in obs},
                    commands, asked, notes,
                    None if after is None else {s.drone_id: s for s in after},
                    outcomes, self._active_faults(events), ground, overrun)
        self.steps.append(step)
        self._count += 1

        found = self.failures_of(t, events, error)
        if overrun and self.skip_overruns:
            for i in step.truth:
                if (step.flying(i) and i not in self._pending
                        and self._overrun_files < self.max_files):
                    self._overrun_files += 1
                    self._trigger(i, t, "budget_overrun")
        for failure in found:
            # Both drones of a crash are failures of their own.
            if self._filed < self.max_files:
                self._trigger(failure.drone, failure.t, failure.event)
            self._filed += 1
            self._failed.setdefault(failure.drone, []).append(failure.t)
            self._waiting.append((len(self.failures), failure, self._count - 1))
            self.failures.append(explain.explain(failure, self.steps, self.scene))
        self._match(now)
        self._offer_random(now)

        flying = ({s.drone_id for s in after if s.status == DRONE_ACTIVE}
                  if after is not None else set())
        for i, (first, _event) in list(self._pending.items()):
            if i not in flying or now >= first + AFTER - 1e-9:
                self._write(i)

    def finish(self):
        """At the end of the run: write what is still waiting and the index, and
        settle the windows of normal flight."""
        self._match(math.inf)
        self._offer_random(math.inf)
        stand_ins = [{**self._choice.choice(self._random.items), "matched": False,
                      "for_failure": number}
                     for number in self._unmatched if self._random.items]
        self.normal_windows = sorted(self._matched + stand_ins,
                                     key=lambda w: (w["for_failure"], w["drone"]))
        for i in list(self._pending):
            self._write(i)
        if self.index:
            self.output.write_blackbox_index(
                sorted(self.index, key=lambda e: (e["t"], e["drone"])))

    def _match(self, now):
        """Windows of other drones for the failures that are AFTER seconds old."""
        while self._waiting and now >= self._waiting[0][1].t + AFTER - 1e-9:
            number, failure, step_number = self._waiting.popleft()
            at = step_number - (self._count - len(self.steps))
            step = self.steps[at]
            others = [i for i in step.truth
                      if i != failure.drone and step.flying(i) and not self._spoilt(
                          i, failure.t - self.scene.window, failure.t + AFTER)]
            if not others:
                self._unmatched.append(number)
                continue
            for i in sorted(self._choice.sample(others, min(MATCHED, len(others)))):
                self._matched.append({**self._check_normal(i, at, failure.t),
                                      "matched": True, "for_failure": number})

    def _offer_random(self, now):
        """Offer the steps that no failure can any longer spoil as normal flight."""
        window, dt = self.scene.window, self.scene.dt
        first = self._count - len(self.steps)       # number of the oldest step kept
        while self._decided < self._count:
            at = self._decided - first
            step = self.steps[at]
            end = step.t + dt                       # of the window: with this step
            if now < end + AFTER - 1e-9:
                return
            self._decided += 1
            if end < window - 1e-9:
                continue
            drones = [i for i in step.truth
                      if step.flying(i) and not self._spoilt(i, end - window,
                                                             end + AFTER)]
            self._random.offer(drones, lambda i: self._check_normal(i, at, end))

    def _spoilt(self, drone_id, start, end):
        return any(start - 1e-9 <= t <= end + 1e-9
                   for i in (drone_id, -1) for t in self._failed.get(i, ()))

    def _check_normal(self, drone_id, at, end):
        steps = list(islice(self.steps, at + 1))
        factors = explain.check(explain.Failure(end, drone_id, "normal"), steps,
                                self.scene)
        return {"drone": drone_id, "t": end, "factors": explain.present(factors)}

    def _active_faults(self, events):
        """id -> names of the faults active in the step these events came from."""
        ended, started = [], []
        for event in events:
            if event.type == EV_FAULT:
                started.append((event.drone_id, int(event.value)))
            elif event.type == EV_FAULT_END:
                ended.append((event.drone_id, int(event.value)))
        if not started and not ended:
            return self._fault_names
        for drone_id, code in ended:
            self._faults.get(drone_id, set()).discard(code)
        for drone_id, code in started:
            self._faults.setdefault(drone_id, set()).add(code)
        self._fault_names = {
            i: tuple(FAULT_NAMES.get(code, "unknown") for code in sorted(codes))
            for i, codes in self._faults.items() if codes}
        return self._fault_names

    @staticmethod
    def failures_of(t, events, error):
        """The Failures in one step. A crash is told by its collision, so the
        drone_lost that comes with it is not a second failure."""
        found = []
        hit = {e.drone_id for e in events if e.type == EV_COLLISION}
        for e in events:
            if e.type == EV_COLLISION:
                found.append(explain.Failure(e.time, e.drone_id, "collision",
                                             e.other_id, what=int(e.value)))
            elif e.type == EV_DRONE_LOST:
                reason = LOST_NAMES.get(int(e.value), "unknown")
                if reason != "crash" or e.drone_id not in hit:
                    found.append(explain.Failure(e.time, e.drone_id, "drone_lost",
                                                 reason=reason))
        if error is not None:
            found.append(explain.Failure(t, error[0], "controller_error",
                                         message=error[1]))
        return found

    def _trigger(self, drone_id, t, event):
        # A fleet controller's error (-1) is no drone's; a second trigger while a
        # drone's file is waiting goes into that file.
        if drone_id in self.scene.drones and drone_id not in self._pending:
            self._pending[drone_id] = (t, event)

    def _write(self, drone_id):
        t, event = self._pending.pop(drone_id)
        if self.output.path is None:
            return
        steps = list(self.steps)[-self._written:]
        lines = [self._entry(step, drone_id) for step in steps if step.flying(drone_id)]
        name = f"d{drone_id}_t{t:.2f}.jsonl"
        self.output.write_blackbox(name, lines)
        self.index.append({"drone": drone_id, "t": t, "event": event, "file": name})

    def _entry(self, step, drone_id):
        me = step.truth[drone_id]
        obs = step.obs.get(drone_id)
        command = step.commands.get(drone_id)
        reach = 1.5 * self.scene.drones[drone_id].neighbour_range or OTHERS_RADIUS
        cmd = None
        if command is not None:
            cmd = [command.kind, float(command.a), float(command.b)]
            if self._four:
                cmd += [float(command.c), float(command.d)]
        entry = {
            "t": step.t,
            "truth": {"status": me.status, "x": me.x, "y": me.y, "vx": me.vx,
                      "vy": me.vy, "heading": me.heading, "battery": me.battery},
            "obs": None if obs is None else _obs(obs, self._three_d),
            "cmd": cmd,
            "send": [] if command is None else [to for to, _data in command.messages],
            "notes": step.notes.get(drone_id, {}),
            "radio": [[o.sent, o.done, o.link_name, o.msg_id, o.from_id, o.to_id,
                       o.outcome_name, list(o.causes)]
                      for o in step.involving(drone_id)],
            "faults": list(step.faults.get(drone_id, ())),
            "others": [[i, s.x, s.y, s.vx, s.vy, s.heading]
                       for i, s in step.truth.items()
                       if i != drone_id and s.status == DRONE_ACTIVE
                       and math.hypot(s.x - me.x, s.y - me.y) <= reach],
        }
        if self._three_d:
            entry["truth"].update(z=me.z, vz=me.vz, tilt=me.tilt)
            for row in entry["others"]:
                other = step.truth[row[0]]
                row += (other.z, other.vz)
        if step.ground is not None:
            entry["ground_age"] = step.ground.get(drone_id)
        return entry


def _obs(obs, three_d=False):
    fresh = obs.fresh
    order = _FRESH_ORDER + ("altitude",) if three_d else _FRESH_ORDER
    seen = {
        "flags": obs.flags,
        "fresh": [name for name in order if name in fresh],
        "x": obs.x, "y": obs.y, "vx": obs.vx, "vy": obs.vy,
        "heading": obs.heading, "battery": obs.battery,
        # The six 2D fields by name: a Neighbour also has the model 3 ones.
        "neighbours": [[n.other_id, n.dx, n.dy, n.dvx, n.dvy, n.heading]
                       for n in obs.neighbours],
        "ranges": [-1 if d is None else d for d in obs.ranges],
        "messages": [m.msg_id for m in obs.messages],
    }
    if three_d:
        seen.update(z=obs.z, vz=obs.vz, altitude=obs.altitude)
        for row, n in zip(seen["neighbours"], obs.neighbours):
            row += [n.dz, n.dvz]
    return seen
