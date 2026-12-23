"""What changes a failure? Replay it (docs/design.md).

While a run goes on, the runner keeps a ring of checkpoints: the engine's
snapshot, the controllers and hooks, the messages under way and the state of the
global random generator. After the run, every failure (the first max_failures) is
flown again in memory from a checkpoint at least `lookback` seconds before it.
First once exactly as it was, which must fail the same way, or nothing more is
done.

One exact replay per condition cannot tell conditions apart: in a crowded flight
any change a few seconds before a crash moves the paths enough to avoid that very
crash. So each condition - the baseline (nothing switched off) and each test
(one source of trouble switched off in the engine; all random draws still
happen) - is flown `replicas` times with tiny random jitter added to what the
controller observes. Replica number n gets the same jitter in every condition,
so the replicas are paired. The outcome of a replica: did the drone fail
(collision or drone lost) within SAME seconds of the original time?

    p_base   share of the baseline replicas in which it did
    p_fail   the same for a test
    effect   p_base - p_fail
    ci_low, ci_high   95% interval of the effect (Newcombe, paired proportions)
    p_exact  exact McNemar test of "the test changes nothing"

A test qualifies (it is listed in "proven", shown as "effective") if ci_low is
above 0 and the effect is at least PROVEN. The verdict: "fragile" if p_base is
below FRAGILE (tiny changes avoid the failure: mostly bad luck), else
"caused_by: <the qualifying single tests>" (shown as "intervention effect"),
else "combination" if only all_perfect qualifies, else "inconclusive" if the
interval of all_perfect includes 0, else "algorithm". For each test, "prevented"
and "new_failure" report its exact replay without jitter, for reference only.

The effects are also measured from the checkpoints the `horizons` seconds before
the failure ("horizons": how they change with how early the source is switched
off). Replays are most of the cost, so only the horizon at `lookback` runs every
test; the others run the baseline, all_perfect and the HORIZON_TESTS single tests
with the largest effect in the main result ("tests_run" says which). Being picked
for their effect there, those lean high. If there is no checkpoint old enough (a failure in the first seconds, or a
ring that is shorter than the lookback), the oldest one there is is used.

A controller with get_state() and set_state() is checkpointed through them (and
replayed on the same object, which gets its last state back afterwards); any
other one, and the hooks, must be deep-copyable. Before the first replay, a
round trip checks that a restored controller gives the same commands again.
Without that, or with an engine that cannot snapshot and override, the run has no
counterfactuals and says why.
"""

import copy
import math
import random
import struct
from collections import Counter, deque
from hashlib import blake2b
from statistics import NormalDist
from typing import Any, NamedTuple

try:        # what NormalDist.inv_cdf() calls, without the call around it
    from statistics import _normal_dist_inv_cdf as _inverse_normal
except ImportError:
    def _inverse_normal(p, mu, sigma):
        return NormalDist(mu, sigma).inv_cdf(p)

from .blackbox import BlackBox
from .controller import DroneController, FleetController
from .engine import EngineError
from .explain import Failure
from .hooks import Hooks
from .models import model_of
from .stats import mcnemar_exact, newcombe_paired
from .types import DRONE_ACTIVE, Neighbour

AFTER = 1.0       # s a replay goes on after the failure's time
SAME = 1.0        # s: this close to the original time it is the same failure
PROVEN = 0.5      # a test qualifies with an effect at least this (and ci_low > 0)
FRAGILE = 0.5     # below this p_base a failure is mostly bad luck
REPLICAS = 30     # jittered replays per condition
HORIZONS = (1.0, 3.0, 6.0)   # s before a failure the effects are also measured from
HORIZON_TESTS = 2  # single tests a horizon other than the lookback runs
ROUND_TRIP = 5    # control steps the check of a restored controller flies
JITTER = 0.01             # m and m/s, std dev of the jitter on the observations
HEADING_JITTER = 0.001    # rad, ditto on the heading
_EPSILON = 1e-9
_ERR_INVALID_ARG = -1

# (test, the overrides it switches on, what the scenario needs for it to run,
# applied to every drone instead of the ones in the failure)
_TESTS = (
    ("perfect_neighbours", ("perfect_neighbours",), "neighbour_sensor", False),
    ("perfect_gps", ("perfect_position",), None, False),
    ("perfect_velocity_heading", ("perfect_velocity", "perfect_heading"), None, False),
    ("perfect_range", ("perfect_range",), "range_finder", False),
    # Messages it did not get were sent by others.
    ("perfect_radio", ("perfect_radio",), "radio", True),
    ("perfect_ground_link", ("perfect_ground_link",), "ground_link", False),
    ("no_faults", ("no_faults",), "faults", True),
    ("no_wind", ("no_wind",), "wind", False),
    ("no_downwash", ("no_downwash",), "downwash", False),     # model 4: it feels none
)
ALL_PERFECT = "all_perfect"      # every test that applies, at once: the upper bound
TEST_NAMES = tuple(name for name, *_rest in _TESTS) + (ALL_PERFECT,)
# Besides "caused_by: <tests>".
VERDICTS = ("algorithm", "combination", "fragile", "inconclusive")
_OUTCOMES = ("collision", "drone_lost")      # what counts as failing in a replica
_PACK = struct.Struct("<qqq")
_UNPACK = struct.Struct("<5Q")
_TO_UNIT = 2.0 ** -52     # 52 random bits, plus a half, to a number in (0, 1)


def scenario_has(scenario):
    """What a (loaded, accepted) scenario has that a test can switch off."""
    types = scenario.get("drone_types", {})
    used = [types.get(d.get("type"), {}) for d in scenario.get("drones", [])]
    sensors = [kind.get("sensors", {}) for kind in used]
    wind = scenario.get("wind", {})
    found = {
        "neighbour_sensor": any(s.get("neighbour_range", 0) > 0 for s in sensors),
        "range_finder": any("range" in s for s in sensors),
        "radio": any("radio" in kind for kind in used),
        "ground_link": "ground" in scenario,
        "faults": bool(scenario.get("faults")),
        "wind": (any(wind.get("steady", ())) or wind.get("gust_strength", 0) > 0
                 or bool(wind.get("zones")) or bool(wind.get("waves"))),
        "downwash": model_of(scenario) == 4 and len(scenario.get("drones", [])) > 1,
    }
    return {name for name, present in found.items() if present}


def tests_for(has, involved):
    """[(test, ((override, drone id), ...))] for a failure of the involved drones.

    has: what scenario_has() found. Drone id -1 means every drone.
    """
    tests = []
    for name, overrides, needs, everyone in _TESTS:
        if needs is not None and needs not in has:
            continue
        drones = (-1,) if everyone or -1 in involved else sorted(set(involved))
        tests.append((name, tuple((o, i) for o in overrides for i in drones)))
    every = dict.fromkeys(pair for _name, pairs in tests for pair in pairs)
    tests.append((ALL_PERFECT, tuple(every)))
    return tests


def paired_effect(base, test):
    """{effect, ci_low, ci_high, p_exact} of a test, from whether each replica
    failed in the baseline and in the test (replica n at place n in both).
    """
    both = sum(b and t for b, t in zip(base, test))
    only_base, only_test = sum(base) - both, sum(test) - both
    low, high = newcombe_paired(both, only_base, only_test,
                                len(base) - both - only_base - only_test)
    return {"effect": (only_base - only_test) / len(base), "ci_low": low,
            "ci_high": high, "p_exact": mcnemar_exact(only_base, only_test)}


def qualifies(found):
    """Does a paired_effect() put its test among the "proven" (effective) ones?"""
    return found["ci_low"] > 0 and found["effect"] >= PROVEN


def verdict(proven, p_base, all_perfect=None):
    """The verdict, from the names of the qualifying tests, the share of baseline
    replicas that failed and the (ci_low, ci_high) of all_perfect's effect."""
    if p_base < FRAGILE:
        return "fragile"
    single = [name for name in proven if name != ALL_PERFECT]
    if single:
        return f"caused_by: {', '.join(single)}"
    if ALL_PERFECT in proven:
        return "combination"
    if all_perfect is not None and all_perfect[0] <= 0 <= all_perfect[1]:
        return "inconclusive"
    return "algorithm"


class Jitter:
    """Tiny noise on the observations of one replica of one failure.

    Each value depends only on (run seed, failure, replica) and on the step, the
    observing drone and the drone observed - not on how many drones are seen - so
    two conditions get the same jitter wherever they observe the same thing.
    """

    def __init__(self, seed, failure, replica):
        self.name = f"{seed}/{failure}/{replica}"
        key = random.Random(self.name).getrandbits(256).to_bytes(32, "little")
        # Copied for every draw: cheaper than keying a new hash each time.
        self._hash = blake2b(key=key, digest_size=_UNPACK.size)

    def __call__(self, step, observations):
        # Half the time of a replay goes in here, once per drone seen per step, so
        # the draws are written out instead of calling a function for each.
        pack, unpack, copy_of_hash = _PACK.pack, _UNPACK.unpack, self._hash.copy
        inverse, unit, sigma = _inverse_normal, _TO_UNIT, JITTER
        shaken = []
        for o in observations:
            if not o.flags:              # out of play: it reads nothing
                shaken.append(o)
                continue
            i = o.drone_id
            near = []
            for other, dx, dy, dvx, dvy, heading, dz, dvz in o.neighbours:
                digest = copy_of_hash()
                digest.update(pack(step, i, other))
                a, b, c, d, _unused = unpack(digest.digest())
                near.append(Neighbour(
                    other,
                    dx + inverse(((a >> 12) + 0.5) * unit, 0.0, sigma),
                    dy + inverse(((b >> 12) + 0.5) * unit, 0.0, sigma),
                    dvx + inverse(((c >> 12) + 0.5) * unit, 0.0, sigma),
                    dvy + inverse(((d >> 12) + 0.5) * unit, 0.0, sigma),
                    heading, dz, dvz))       # heights stay exact
            digest = copy_of_hash()
            digest.update(pack(step, i, i))
            a, b, c, d, e = unpack(digest.digest())
            # What dataclasses.replace() gives, without going over all the fields.
            fresh = object.__new__(type(o))
            fresh.__dict__.update(
                o.__dict__,
                x=o.x + inverse(((a >> 12) + 0.5) * unit, 0.0, sigma),
                y=o.y + inverse(((b >> 12) + 0.5) * unit, 0.0, sigma),
                vx=o.vx + inverse(((c >> 12) + 0.5) * unit, 0.0, sigma),
                vy=o.vy + inverse(((d >> 12) + 0.5) * unit, 0.0, sigma),
                heading=o.heading + inverse(((e >> 12) + 0.5) * unit, 0.0,
                                            HEADING_JITTER),
                neighbours=tuple(near))
            shaken.append(fresh)
        return shaken


def proven_causes(failures):
    """{test, or one of VERDICTS: how many failures}.

    A failure with several proven single tests counts for each of them.
    """
    counts = Counter()
    for failure in failures:
        found = failure.get("counterfactual")
        if not found or not found["baseline_reproduced"]:
            continue
        if found["verdict"] in VERDICTS:
            counts[found["verdict"]] += 1
        else:
            counts.update(name for name in found["proven"] if name != ALL_PERFECT)
    return {name: counts[name] for name in TEST_NAMES + VERDICTS if counts[name]}


class _Checkpoint(NamedTuple):
    t: float
    step: int              # control steps done
    world: bytes           # the engine's snapshot
    random: Any            # state of the global generator
    copies: tuple          # (driver, hook objects, radio inbox), deep copies
    radio: Any             # the rest of what the runner's radio holds
    states: tuple          # (controller, its get_state()) of those that have one;
                           # the copy of the driver holds these controllers themselves


class _CannotCopy(Exception):
    pass


def _has_state(controller):
    """Does it have both get_state() and set_state() of its own?"""
    for name in ("get_state", "set_state"):
        method = getattr(controller, name, None)
        if not callable(method):
            return False
        function = getattr(method, "__func__", method)
        if any(function is getattr(base, name, None)
               for base in (DroneController, FleetController)):
            return False
    return True


def _controllers(driver):
    """The user's controller objects a driver of the runner holds."""
    if driver.is_fleet:
        return [driver.controller]
    return list(driver.controllers.values())


def _get_state(controller):
    try:
        return copy.deepcopy(controller.get_state())
    except Exception as e:
        raise _CannotCopy("get_state() of the controller failed "
                          f"({type(e).__name__}: {e})") from e


def _set_state(controller, state):
    try:
        controller.set_state(copy.deepcopy(state))
    except Exception as e:
        raise _CannotCopy("set_state() of the controller failed "
                          f"({type(e).__name__}: {e})") from e


def _latest(ring, t):
    """The newest checkpoint at or before t, else the oldest; None if there is none."""
    old = [c for c in ring if c.t <= t + _EPSILON]
    return old[-1] if old else ring[0] if ring else None


def _matches(found, drone, event, other, t, within):
    """Is the Failure `found` this failure?"""
    return (found.drone == drone and found.event == event
            and (event != "collision" or found.other == other)
            and abs(found.t - t) <= within + _EPSILON)


class Counterfactuals:
    """The checkpoints of one run, and the replays made from them.

    controller_failure: what the runner's driver raises when the controller fails.
    seed: the run's, for the jitter.
    horizons: seconds before a failure the effects are also measured from, None =
    HORIZONS. The ring holds `keep` checkpoints for the main replays, and as many
    more as the longest horizon needs.
    warning: why there are no counterfactuals for this run, or None.
    """

    def __init__(self, world, scenario, control_dt, controller_failure, every=1.0,
                 keep=8, lookback=3.0, max_failures=5, replicas=REPLICAS, seed=0,
                 horizons=None):
        self.replicas = replicas
        self.seed = seed
        self.world = world
        self.scenario = scenario
        self.dt = control_dt
        self.controller_failure = controller_failure
        self.interval = max(1, round(every / control_dt))      # steps
        self.horizons = HORIZONS if horizons is None else tuple(horizons)
        needed = (math.ceil(max(self.horizons) / (self.interval * control_dt) - _EPSILON)
                  + 2 if self.horizons else 0)
        self.keep = keep
        self.ring = deque(maxlen=max(keep, needed))
        self.lookback = lookback
        self.max_failures = max_failures
        # Per failure, in order: (its main checkpoint, one per horizon).
        self.pinned = []
        self.overruns = set()    # steps whose commands the compute budget threw away
        self.warning = None
        if not world.has_overrides:
            self._give_up("this engine has no overrides")

    def _give_up(self, why):
        self.warning = f"counterfactuals off: {why}"
        self.ring.clear()
        self.pinned.clear()

    def _copy(self, things, view, shared=()):
        # The world, and a hook's view of it, are shared: restore() rewinds them.
        # shared: controllers, which set_state() rewinds.
        memo = {id(self.world): self.world, id(view): view}
        memo.update((id(controller), controller) for controller in shared)
        try:
            return copy.deepcopy(things, memo)
        except Exception as e:
            raise _CannotCopy("the controller or a hook cannot be deep-copied "
                              f"({type(e).__name__}: {e})") from e

    def take(self, step, driver, hooks, radio):
        """Before every control step: keep a checkpoint if one is due."""
        if self.warning or step % self.interval:
            return
        try:
            self._view = hooks.view
            generator = random.getstate()
            own = [c for c in _controllers(driver) if _has_state(c)]
            states = tuple((c, _get_state(c)) for c in own)
            copies = self._copy((driver, hooks.hooks, radio.inbox), hooks.view, own)
            self.ring.append(_Checkpoint(self.world.time(), step, self.world.snapshot(),
                                         generator, copies, radio.checkpoint(), states))
            random.setstate(generator)       # whatever the copying drew
            self._radio = type(radio)
        except (_CannotCopy, EngineError) as e:
            self._give_up(str(e))

    def pin(self, failures):
        """After every step: hold on to the checkpoints of new failures."""
        while not self.warning and len(self.pinned) < min(len(failures),
                                                          self.max_failures):
            t = failures[len(self.pinned)]["t"]
            main = _latest(list(self.ring)[-self.keep:], t - self.lookback)
            self.pinned.append((main, tuple(_latest(self.ring, t - h)
                                            for h in self.horizons)))

    def analyse(self, failures, faults_seen=False):
        """Add "counterfactual" to the explanations of the pinned failures.

        faults_seen: the run had faults, which hooks may have injected.
        """
        has = scenario_has(self.scenario) | ({"faults"} if faults_seen else set())
        flown = {}               # (checkpoint, overrides, end) -> Failures
        # No checkpoint: the controller failed before the first step.
        todo = [(index, failure, *pins) for index, (failure, pins)
                in enumerate(zip(failures, self.pinned)) if pins[0] is not None]
        if not todo:
            return
        state = random.getstate()
        at_end = []              # (controller, its state at the end of the run)
        try:
            first = todo[0][2]
            at_end = [(c, _get_state(c)) for c, _state in first.states]
            self._round_trip(first)
            for index, failure, main, earlier in todo:
                failure["counterfactual"] = self._examine(index, failure, main, earlier,
                                                          has, flown)
        except _CannotCopy as e:
            self._give_up(str(e))
            for failure in failures:
                failure.pop("counterfactual", None)
        finally:
            for controller, own in at_end:
                try:
                    _set_state(controller, own)
                except _CannotCopy:
                    pass         # the warning says what is wrong with it
            random.setstate(state)

    def _restore(self, checkpoint):
        """(driver, hook objects, radio inbox) as they were at a checkpoint."""
        copies = self._copy(checkpoint.copies, self._view,
                            [c for c, _state in checkpoint.states])
        for controller, state in checkpoint.states:
            _set_state(controller, state)
        return copies

    def _round_trip(self, checkpoint):
        """Fly a few steps from a checkpoint, restore it again, and ask the
        controller the same: raise _CannotCopy if it answers differently."""
        trace = []      # [generator state, observations, answer, events] per step
        self._replay(checkpoint, (), checkpoint.t + ROUND_TRIP * self.dt, trace=trace)
        driver = self._restore(checkpoint)[0]
        for generator, observations, said, events in trace:
            random.setstate(generator)
            try:
                again = driver.step(observations)
            except self.controller_failure as e:
                again = e.message
            if again != said:
                raise _CannotCopy("a restored controller gives other commands for the "
                                  "same observations (does get_state() hold everything "
                                  "that changes?)")
            if isinstance(again, str):
                break
            driver.take_notes()
            try:
                driver.on_events(events)    # what it was told after the step
            except self.controller_failure:
                break

    def _examine(self, index, failure, main, earlier, has, flown):
        drone, event, other, t = (failure[k] for k in ("drone", "event", "other", "t"))
        involved = (drone, other) if event == "collision" and other >= 0 else (drone,)
        tests = tests_for(has, involved)
        shaken = {}              # (checkpoint, overrides) -> did each replica fail

        def fly(checkpoint, overrides):          # exactly, without jitter
            key = checkpoint.step, frozenset(overrides), t
            if key not in flown:
                flown[key] = self._replay(checkpoint, overrides, t + AFTER)
            return flown[key]

        outcomes = _OUTCOMES + (event,)      # (for a controller error, that too)

        def failed(checkpoint, overrides):
            """For each jittered replica: does the drone fail then?"""
            key = checkpoint.step, frozenset(overrides)
            if key not in shaken:
                shaken[key] = []
                for replica in range(self.replicas):
                    replayed = self._replay(checkpoint, overrides, t + AFTER,
                                            Jitter(self.seed, index, replica))
                    shaken[key].append(any(
                        f.drone == drone and f.event in outcomes
                        and abs(f.t - t) <= SAME + _EPSILON for f in replayed))
            return shaken[key]

        def reproduced(checkpoint):              # within one control step
            return any(_matches(f, drone, event, other, t, self.dt)
                       for f in fly(checkpoint, ()))

        found = {
            "checkpoint_t": main.t,
            "baseline_reproduced": reproduced(main),
            "p_base": None, "tests": [], "proven": [], "verdict": None,
            "horizons": [],
        }
        if not found["baseline_reproduced"]:
            return found
        baseline = fly(main, ())
        base = failed(main, ())
        found["p_base"] = sum(base) / self.replicas
        all_perfect = None
        for name, overrides in tests:
            replayed = fly(main, overrides)
            prevented = not any(
                _matches(f, drone, event, other, t, SAME) for f in replayed)
            # A failure of this drone that the unchanged replay did not have.
            instead = prevented and any(
                f.drone == drone and not any(
                    _matches(f, b.drone, b.event, b.other, b.t, SAME) for b in baseline)
                for f in replayed)
            test = failed(main, overrides)
            effect = paired_effect(base, test)
            found["tests"].append({
                "name": name, "p_fail": sum(test) / self.replicas, **effect,
                "replicas": self.replicas, "prevented": prevented,
                "new_failure": instead})
            if qualifies(effect):
                found["proven"].append(name)
            if name == ALL_PERFECT:
                all_perfect = effect["ci_low"], effect["ci_high"]
        found["verdict"] = verdict(found["proven"], found["p_base"], all_perfect)
        # The largest effects first; equal ones stay in their usual order.
        singles = sorted((t for t in found["tests"] if t["name"] != ALL_PERFECT),
                         key=lambda t: -t["effect"])
        chosen = {t["name"] for t in singles[:HORIZON_TESTS]} | {ALL_PERFECT}
        for lookback, checkpoint in zip(self.horizons, earlier):
            full = abs(lookback - self.lookback) <= _EPSILON
            entry = {"lookback": lookback, "checkpoint_t": checkpoint.t,
                     "p_base": None, "tests_run": [], "tests": []}
            # If the unchanged replay from here goes another way, there is nothing
            # to compare with.
            if reproduced(checkpoint):
                base = failed(checkpoint, ())
                entry["p_base"] = sum(base) / self.replicas
                entry["tests"] = [
                    {"name": name,
                     "effect": paired_effect(base, failed(checkpoint, overrides))["effect"]}
                    for name, overrides in tests if full or name in chosen]
                entry["tests_run"] = [t["name"] for t in entry["tests"]]
            found["horizons"].append(entry)
        return found

    def _replay(self, checkpoint, overrides, end, jitter=None, trace=None):
        """Fly on from a checkpoint until `end`; return the Failures on the way.

        The same steps in the same order as the runner's loop, without records.
        trace: a list to note each controller step in, for _round_trip().
        """
        world = self.world
        world.restore(checkpoint.world)
        for kind, drone_id in overrides:
            world.override(kind, drone_id, True)
        driver, hook_objects, inbox = self._restore(checkpoint)
        random.setstate(checkpoint.random)
        hooks = Hooks(hook_objects, world)
        radio = self._radio.resume(world, checkpoint.radio, inbox)
        ground = (self.scenario.get("ground") is not None and world.has_ground_link
                  and driver.is_fleet)
        step = checkpoint.step
        flying = {s.drone_id: s.status == DRONE_ACTIVE for s in world.truth()}
        failures = []
        while not world.done() and world.time() < end - _EPSILON:
            hooks.before_step(world.time())
            now = world.time()
            try:
                if ground:
                    obs = [o for o, age in world.ground_observations() if age >= 0]
                else:
                    obs = radio.attach(world.observations())
                if jitter:
                    obs = jitter(step, obs)
                if trace is not None:
                    trace.append([random.getstate(), copy.deepcopy(obs), None, []])
                commands = driver.step(obs)
                driver.take_notes()
                if trace is not None:
                    trace[-1][2] = copy.deepcopy(commands)
                if step in self.overruns:
                    commands = {}
                try:
                    radio.send(commands, flying, now)
                    if ground:
                        world.step_ground(commands)
                    else:
                        world.step(commands)
                except EngineError as e:
                    if e.code != _ERR_INVALID_ARG:
                        raise
                    raise self.controller_failure(-1, e) from e
            except self.controller_failure as e:
                if trace:
                    trace[-1][2] = e.message
                failures.append(Failure(world.time(), e.drone_id, "controller_error",
                                        message=e.message))
                break
            radio.collect()
            step += 1
            truth = world.truth()
            events = world.events()
            world.radio_outcomes()               # not needed, but they pile up
            flying = {s.drone_id: s.status == DRONE_ACTIVE for s in truth}
            failures += BlackBox.failures_of(now, events, None)
            hooks.after_step(world.time(), truth, events)
            if trace:
                trace[-1][3] = events
            try:
                driver.on_events(events)
            except self.controller_failure as e:
                failures.append(Failure(world.time(), e.drone_id, "controller_error",
                                        message=e.message))
                break
        return failures
