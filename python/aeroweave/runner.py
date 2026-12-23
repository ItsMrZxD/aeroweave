"""The simulation loop (docs/design.md section 3). The runner owns it."""

import _thread
import copy
import json
import math
import platform
import random
import signal
import subprocess
import threading
import time
import traceback
from collections import Counter
from contextlib import contextmanager, nullcontext
from dataclasses import asdict, dataclass, field, replace
from datetime import datetime
from pathlib import Path

from .blackbox import BlackBox
from .cengine import CEngine
from .command import Command
from .controller import DroneController, FleetController
from .counterfactual import Counterfactuals, proven_causes
from .engine import EngineError
from .explain import cause_counts
from .hooks import Hooks
from .metrics import (AgeOfInformation, Altitude, Coverage, Flight, GroundLink,
                      LinkOutcomes, Separation)
from .models import is_3d, model_of
from .recorder import FORMAT_VERSION, NullRecorder, Recorder, default_run_name
from .scenario import load_scenario, scenario_hash, validate_scenario
from .worldfile import resolve_scenario, world_for_viewer
from .types import (DRONE_ACTIVE, DRONE_LANDED, EV_COLLISION, EV_DRONE_LOST, EV_END,
                    EV_FAULT, EV_GOAL_REACHED, FAULT_NAMES, HIT_DRONE, HIT_EDGE,
                    HIT_GROUND, HIT_OBSTACLE, LOST_NAMES, Message)

_REPO = Path(__file__).resolve().parents[2]
_END_REASONS = {1: "time_limit", 2: "mission_done", 3: "no_drones"}
_ERR_INVALID_ARG = -1
BUDGET_MODES = ("log", "skip")
RANDOM_WARNING = ("controller used the global random module; replays and seeds are "
                  "not reliable; use info['rng']")


@dataclass(frozen=True)
class DroneOutcome:
    """What became of one drone in a run."""

    state: str                  # "active", "landed" (battery), "crashed" (it hit
                                # something) or "lost" (it failed in the air)
    lost_at: float | None       # s, None if it was never lost
    lost_cause: str | None      # "crash", "battery", "failure" or None
    hit: str | None             # what it crashed into: "drone <id>", "obstacle",
                                # "ground" (3D models) or "edge" (an edge does not
                                # stop a drone); None
    waypoints_done: int
    waypoints_total: int


@dataclass(frozen=True)
class RunResult:
    path: Path                  # the run folder, None with record=False
    metrics: dict
    verdict: str                # "pass", "fail" or "error"
    error: str | None = None    # what the controller raised, if verdict is "error"
    failures: tuple = ()        # one explanation per failure, as in explanations.json
    normal_windows: tuple = ()  # factors in windows of normal flight, ditto
    warnings: tuple = ()        # as in explanations.json: what could not be done
    drones: dict = field(default_factory=dict)  # {drone_id: DroneOutcome}


class _ControllerFailure(Exception):
    def __init__(self, drone_id, error):
        super().__init__(str(error))
        self.drone_id = drone_id      # -1 for a fleet controller
        self.message = f"{type(error).__name__}: {error}"
        self.traceback = "".join(traceback.format_exception(error))


class _RunTimeout(BaseException):
    """The run took too long. Not an Exception, so a controller's
    "except Exception" does not swallow it."""


class _Watchdog:
    """Ends a flight that passes its wall-clock limit (run(..., timeout_s=...)).

    Armed (as a context manager) around the flight loop only. A timer thread
    interrupts the main thread. The interrupt only raises inside user_code() (the
    controller and hooks), so the runner's own records are never cut in half;
    elsewhere it is noticed at the next check(). It cannot break out of a C call
    (a long sleep, a lock, native code): the run ends when that call returns.
    """

    def __init__(self, seconds):
        self.message = f"timeout after {seconds:g} s"
        self.fired = False
        self._handled = False
        self._inside = False
        self._stopped = False
        self._lock = threading.Lock()
        self._timer = threading.Timer(seconds, self._fire)
        self._timer.daemon = True

    def __enter__(self):
        self._previous = signal.signal(signal.SIGINT, self._signalled)
        self._timer.start()
        return self

    def __exit__(self, *exc):
        self._timer.cancel()
        with self._lock:
            self._stopped = True
        while self.fired and not self._handled:
            time.sleep(0.001)          # our interrupt must not reach the caller
        signal.signal(signal.SIGINT, signal.default_int_handler
                      if self._previous is None else self._previous)
        return False

    def _fire(self):
        with self._lock:
            if not self._stopped:
                self.fired = True
                _thread.interrupt_main()

    def _signalled(self, number, frame):
        if self.fired and not self._handled:
            self._handled = True
            if self._inside:
                raise _RunTimeout
        elif callable(self._previous):         # a real Ctrl+C
            self._previous(number, frame)
        elif self._previous != signal.SIG_IGN:
            raise KeyboardInterrupt

    def check(self):
        if self.fired:
            raise _RunTimeout

    @contextmanager
    def user_code(self):
        """Around code that may hang."""
        self._inside = True
        try:
            self.check()
            yield
        finally:
            self._inside = False
        self.check()


class _NoWatchdog:
    """For a run without a time limit."""

    fired = False

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        return False

    def check(self):
        pass

    def user_code(self):
        return nullcontext()


def _rng(seed, drone_id):
    """A controller's own generator. A text seed gives the same one everywhere."""
    return random.Random(f"aeroweave/{seed}/{drone_id}")


def _checked(command, four=False):
    """four: model 4, where all four numbers are used; other models ignore d, and
    models 1 and 2 ignore c."""
    if not isinstance(command, Command):
        raise TypeError(f"expected a Command, got {type(command).__name__}")
    if not (math.isfinite(command.a) and math.isfinite(command.b)
            and (not four or math.isfinite(command.c) and math.isfinite(command.d))):
        raise ValueError(f"command values must be finite: {command}")
    return command


class _Fleet:
    """Drives one FleetController."""

    is_fleet = True
    four = False           # a model 4 world: check all four command numbers

    def __init__(self, controller):
        self.controller = controller
        self.name = type(controller).__name__

    def reset(self, scenario, control_dt, infos, seed):
        try:
            drones = {i: {**info, "rng": _rng(seed, i)} for i, info in infos.items()}
            self.controller.reset({"scenario": copy.deepcopy(scenario), "seed": seed,
                                   "control_dt": control_dt, "drones": drones,
                                   "rng": _rng(seed, "fleet")})
        except Exception as e:
            raise _ControllerFailure(-1, e) from e

    def step(self, observations):
        try:
            commands = self.controller.step({o.drone_id: o for o in observations})
            if not isinstance(commands, dict):
                raise TypeError("FleetController.step must return a dict, got "
                                f"{type(commands).__name__}")
            return {i: _checked(c, self.four) for i, c in commands.items()}
        except Exception as e:
            raise _ControllerFailure(-1, e) from e

    def on_events(self, events):
        """After every step, with its events. A fleet sees lost drones in its Obs."""

    def take_notes(self):
        """{drone_id: {key: value}} noted since the last call."""
        return self.controller._take_notes() or {}


class _PerDrone:
    """Drives one DroneController per drone."""

    is_fleet = False
    four = False           # as in _Fleet

    def __init__(self, factory, drone_ids):
        self.controllers = {}
        for i in drone_ids:
            controller = factory()
            if not isinstance(controller, DroneController):
                raise TypeError("controller factory must make DroneController objects, got "
                                f"{type(controller).__name__}")
            self.controllers[i] = controller
        self.name = type(self.controllers[drone_ids[0]]).__name__
        self.lost = set()      # drones that on_lost() has been called for

    def reset(self, scenario, control_dt, infos, seed):
        for i, controller in self.controllers.items():
            try:
                controller.reset(i, {**infos[i], "rng": _rng(seed, i)})
            except Exception as e:
                raise _ControllerFailure(i, e) from e

    def step(self, observations):
        commands = {}
        for o in observations:
            # Out of play: not stepped, so it commands and sends nothing.
            if not o.flags or o.drone_id in self.lost:
                continue
            try:
                commands[o.drone_id] = _checked(self.controllers[o.drone_id].step(o),
                                                self.four)
            except Exception as e:
                raise _ControllerFailure(o.drone_id, e) from e
        return commands

    def on_events(self, events):
        """After every step: tell the controllers of the drones it lost."""
        for event in events:
            i = event.drone_id
            if event.type != EV_DRONE_LOST or i in self.lost or i not in self.controllers:
                continue
            self.lost.add(i)
            try:
                self.controllers[i].on_lost(
                    LOST_NAMES.get(int(event.value), "unknown"), event.time)
            except Exception as e:
                raise _ControllerFailure(i, e) from e

    def take_notes(self):
        taken = ((i, c._take_notes()) for i, c in self.controllers.items())
        return {i: notes for i, notes in taken if notes}


class _Radio:
    """Carries message payloads around the engine, which only sees envelopes."""

    def __init__(self, world, keep_payloads=False):
        self.world = world
        # Radio-delay faults make one message reach its receivers on different
        # steps; then payloads must stay until the run ends.
        self.keep_payloads = keep_payloads
        self.payloads = {}     # msg_id -> JSON text
        self.heard = set()     # msg_ids that reached at least one drone
        self.inbox = {}        # drone id -> [Message] for its next observation
        self.next_id = 1
        self.sent = 0
        self.delivered = 0
        self.sent_at = {}      # msg_id -> time it was sent
        self.age = AgeOfInformation()

    def checkpoint(self):
        """What a replay needs to carry on from here (inbox is copied apart)."""
        return (self.next_id, self.keep_payloads, dict(self.payloads),
                {i: self.sent_at[i] for i in self.payloads})

    @classmethod
    def resume(cls, world, checkpoint, inbox):
        """A radio that carries on from a checkpoint(). Its counts start at 0."""
        next_id, keep_payloads, payloads, sent_at = checkpoint
        radio = cls(world, keep_payloads)
        radio.next_id, radio.inbox = next_id, inbox
        radio.payloads, radio.sent_at = dict(payloads), dict(sent_at)
        return radio

    @property
    def lost(self):
        """Messages no drone received (including any still on the way at the end)."""
        return self.sent - len(self.heard)

    def send(self, commands, flying, now=0.0):
        """Queue the messages in these commands. A wreck's radio stays silent."""
        envelopes = []
        for drone_id, command in sorted(commands.items()):
            if not command.messages or flying.get(drone_id) is False:
                continue
            for to_id, data in command.messages:
                envelopes.append((self.next_id, drone_id, to_id))
                self.payloads[self.next_id] = json.dumps(data)
                self.sent_at[self.next_id] = now
                self.next_id += 1
        if envelopes:
            self.world.send(envelopes)
            self.sent += len(envelopes)

    def collect(self):
        """Fetch what the engine delivered during the last step."""
        self.inbox = {}
        arrived = self.world.received()
        for msg_id, from_id, receiver in arrived:
            # Each receiver gets its own copy of the data.
            message = Message(msg_id, from_id, json.loads(self.payloads[msg_id]))
            self.inbox.setdefault(receiver, []).append(message)
            self.age.delivered(receiver, from_id, self.sent_at[msg_id])
        for envelope in arrived:
            self.heard.add(envelope[0])
            if not self.keep_payloads:
                # Without delay faults everyone gets a message on the same step.
                self.payloads.pop(envelope[0], None)
        self.delivered += len(arrived)

    def attach(self, observations):
        if not self.inbox:
            return observations
        return [replace(o, messages=tuple(self.inbox[o.drone_id]))
                if o.drone_id in self.inbox else o for o in observations]


def _drone_infos(scenario, control_dt, seed):
    waypoints = scenario.get("mission", {}).get("waypoints", [])
    infos = {}
    for drone in sorted(scenario.get("drones", []), key=lambda d: d["id"]):
        i = drone["id"]
        infos[i] = copy.deepcopy({
            "scenario": scenario,
            "seed": seed,
            "control_dt": control_dt,
            "drone_id": i,
            "drone_type": scenario["drone_types"][drone["type"]],
            "waypoints": [(w["x"], w["y"], w.get("radius", 1.0))
                          for w in waypoints if w["drone"] == i],
        })
    return infos


def _drone_outcomes(scenario, truth, events):
    """{drone_id: DroneOutcome} from the last true states and all the run's events."""
    lost = {}              # drone id -> its EV_DRONE_LOST
    hit = {}               # drone id -> what it ran into
    done = Counter()
    for event in events:
        i = event.drone_id
        if event.type == EV_DRONE_LOST:
            lost[i] = event
        elif event.type == EV_GOAL_REACHED:
            done[i] += 1
        elif event.type == EV_COLLISION:
            what = int(event.value)
            # The first drone or obstacle counts; an edge only if nothing else.
            if what == HIT_EDGE:
                hit.setdefault(i, "edge")
            elif (what in (HIT_DRONE, HIT_OBSTACLE, HIT_GROUND)
                  and hit.get(i) in (None, "edge")):
                hit[i] = (f"drone {event.other_id}" if what == HIT_DRONE
                          else "obstacle" if what == HIT_OBSTACLE else "ground")
    total = Counter(w["drone"] for w in scenario.get("mission", {}).get("waypoints", []))
    outcomes = {}
    for s in truth:
        i = s.drone_id
        cause = LOST_NAMES.get(int(lost[i].value)) if i in lost else None
        if s.status == DRONE_ACTIVE:
            state = "active"
        elif s.status == DRONE_LANDED:
            state = "landed"
        else:
            state = "lost" if cause == "failure" else "crashed"
        outcomes[i] = DroneOutcome(state, lost[i].time if i in lost else None, cause,
                                   hit.get(i), done[i], total[i])
    return outcomes


def _track_separation(world):
    """Ask the engine to measure the closest approach on every physics tick. False
    if it cannot (ToyEngine, older engines): then only the samples count."""
    switch = getattr(world, "track_separation", None)
    if switch is None:
        return False
    try:
        switch(True)
    except EngineError:
        return False
    return True


def _wrap(controller, drone_ids):
    if isinstance(controller, _PerDrone):      # ready made, e.g. by teams.TeamRunner
        return controller
    if isinstance(controller, FleetController):
        return _Fleet(controller)
    if isinstance(controller, DroneController) or not callable(controller):
        raise TypeError("controller must be a FleetController instance, "
                        "or a DroneController class or factory")
    return _PerDrone(controller, drone_ids)


def _delays_can_differ(scenario, hooks):
    return bool(hooks) or any(f.get("fault") == "radio_delay"
                              for f in scenario.get("faults", []))


def _git_commit():
    try:
        done = subprocess.run(["git", "rev-parse", "HEAD"], cwd=_REPO,
                              capture_output=True, text=True, timeout=10)
    except (OSError, subprocess.SubprocessError):
        return None
    return done.stdout.strip() if done.returncode == 0 else None


def _judge(rules, reached, total, collisions):
    failed = []
    if rules.get("all_waypoints", True) and reached < total:
        failed.append(f"all_waypoints: reached {reached} of {total}")
    limit = rules.get("max_collisions", 0)
    if collisions > limit:
        failed.append(f"max_collisions: {collisions} collisions, limit {limit}")
    return failed


def run(scenario, controller, seed=0, *, engine=None, cheat=False, runs_dir="runs",
        record_obs=False, name=None, record_every=1, record_ranges=False, hooks=(),
        record=True, compute_budget_ms=None, budget_mode="log", record_notes=False,
        blackbox_seconds=5.0, explain_window=3.0, blackbox_max_files=10,
        counterfactual=False, checkpoint_every=1.0, checkpoint_keep=10,
        cf_lookback=3.0, cf_max_failures=5, cf_replicas=30,
        cf_horizons=(1.0, 3.0, 6.0), timeout_s=None):
    """Run one scenario with one controller and one seed, and record it.

    scenario:     path to a scenario file, or a dict; an unknown key raises
                  ScenarioError (scenario.py)
    controller:   a FleetController instance, or a DroneController class/factory
    name:         run folder name, instead of the dated default
    record_every: write every Nth frame (the first and last are always written);
                  events and metrics still cover every step
    record_ranges: add the range-finder readings to the frames (like record_obs,
                  frame N+1 holds what was read in the state of frame N)
    hooks:        experiment hooks, see hooks.py
    record:       False writes nothing to disk (the result's path is None)
    compute_budget_ms: time one controller step may take, None = no limit
    budget_mode:  "log" counts the steps over the budget (metrics, events);
                  "skip" also throws their commands and messages away, which
                  makes the run depend on how fast the PC is
    record_notes: add the controller's notes to the frames (like record_obs,
                  frame N+1 holds what was noted in the state of frame N)
    blackbox_seconds: how much of each drone's black box is kept (blackbox.py)
    explain_window: how far back a failure explanation looks, s (explain.py)
    blackbox_max_files: only the first this many failures get a black-box file
                  (all are explained)
    counterfactual: after the run, replay failures with sources of trouble
                  switched off, to prove what caused them (counterfactual.py).
                  The controller and hooks must be deep-copyable
    checkpoint_every, checkpoint_keep: how often (s) a checkpoint is kept while
                  the run goes on, and how many of them
    cf_lookback:  a replay starts at least this long (s) before its failure
    cf_max_failures: only the first this many failures are replayed
    cf_replicas:  jittered replays per failure and condition
    cf_horizons:  the effects are also measured from the checkpoints this long (s)
                  before each failure; () for none, None for the default of
                  counterfactual.py
    timeout_s:    wall-clock limit on the flight (controller and hook resets and
                  steps), None = no limit. A flight over it ends with verdict
                  "error" and error "timeout after N s", and is marked
                  reproducible: false. Making the controller, hook metrics(), the
                  explanations and the replays are not limited. A C call (a long
                  sleep, native code) is not broken off: the run ends when it
                  returns. Needs the main thread

    A DroneController is not stepped once its drone is out of play; its on_lost()
    is called instead (controller.py).

    A FleetController on a scenario with "ground" talks to the drones over the
    ground-station link (if the engine models one): its commands may be lost or
    late, and it sees each drone's newest received Obs, with .age. Drones never
    heard from are left out. Radio messages are not passed down that link.
    """
    if type(record_every) is not int or record_every < 1:
        raise ValueError(f"record_every must be a whole number >= 1, got {record_every!r}")
    if compute_budget_ms is not None and not (
            type(compute_budget_ms) in (int, float) and compute_budget_ms >= 0):
        raise ValueError("compute_budget_ms must be None or a number >= 0, "
                         f"got {compute_budget_ms!r}")
    if budget_mode not in BUDGET_MODES:
        raise ValueError(f'budget_mode must be "log" or "skip", got {budget_mode!r}')
    for key, value in (("blackbox_seconds", blackbox_seconds),
                       ("explain_window", explain_window),
                       ("checkpoint_every", checkpoint_every)):
        if not (type(value) in (int, float) and 0 < value < math.inf):
            raise ValueError(f"{key} must be a number > 0, got {value!r}")
    if type(blackbox_max_files) is not int or blackbox_max_files < 0:
        raise ValueError("blackbox_max_files must be a whole number >= 0, "
                         f"got {blackbox_max_files!r}")
    if type(checkpoint_keep) is not int or checkpoint_keep < 1:
        raise ValueError(f"checkpoint_keep must be a whole number >= 1, got "
                         f"{checkpoint_keep!r}")
    if not (type(cf_lookback) in (int, float) and 0 <= cf_lookback < math.inf):
        raise ValueError(f"cf_lookback must be a number >= 0, got {cf_lookback!r}")
    if type(cf_max_failures) is not int or cf_max_failures < 0:
        raise ValueError("cf_max_failures must be a whole number >= 0, "
                         f"got {cf_max_failures!r}")
    if type(cf_replicas) is not int or cf_replicas < 1:
        raise ValueError(f"cf_replicas must be a whole number >= 1, got {cf_replicas!r}")
    if cf_horizons is not None:
        if not (isinstance(cf_horizons, (list, tuple))
                and all(type(h) in (int, float) and 0 < h < math.inf
                        for h in cf_horizons)):
            raise ValueError("cf_horizons must be a list of numbers > 0, "
                             f"got {cf_horizons!r}")
        cf_horizons = tuple(cf_horizons)
    if timeout_s is not None:
        if not (type(timeout_s) in (int, float)
                and 0 < timeout_s <= threading.TIMEOUT_MAX):
            raise ValueError(f"timeout_s must be None or a number > 0, got {timeout_s!r}")
        if threading.current_thread() is not threading.main_thread():
            raise ValueError("timeout_s only works on the main thread")
    scenario = resolve_scenario(load_scenario(scenario))   # a world.file is applied
    validate_scenario(scenario)
    if engine is None:
        engine = CEngine()
    watchdog = _NoWatchdog() if timeout_s is None else _Watchdog(timeout_s)

    with engine.create(scenario, seed=seed, cheat=cheat) as world:
        # The engine has accepted the scenario, so its keys can be trusted now.
        control_dt = 1.0 / scenario.get("control_hz", 50)
        infos = _drone_infos(scenario, control_dt, seed)
        driver = _wrap(controller, list(infos))
        driver.four = model_of(world) == 4
        coverage = Coverage.from_scenario(scenario)
        link = None
        ground = scenario.get("ground")
        if ground is not None and world.has_ground_link and isinstance(driver, _Fleet):
            link = GroundLink(control_dt, ground.get("delay", 0.0))
        hooks = Hooks(hooks, world)
        battery = any("battery" in kind
                      for kind in scenario.get("drone_types", {}).values())
        if record:
            folder = name or default_run_name(scenario.get("name", "scenario"),
                                              driver.name, seed)
            output = Recorder(runs_dir, folder, battery=battery,
                              dims=3 if is_3d(world) else 2)
        else:
            output = NullRecorder()
            record_ranges = False

        with output as recorder:
            meta = {}
            if record:
                meta.update({
                    "scenario": scenario,
                    "scenario_sha256": scenario_hash(scenario),
                    # "skip" throws commands away by the clock.
                    "reproducible": budget_mode != "skip",
                    "seed": seed,
                    "controller": driver.name,
                    "cheat": bool(cheat),
                    "engine": {"name": engine.name, "version": engine.version(),
                               "api_version": engine.api_version(),
                               "build_info": engine.build_info()},
                    "git_commit": _git_commit(),
                    "python": platform.python_version(),
                    "start_time": datetime.now().astimezone().isoformat(timespec="seconds"),
                    "record_every": record_every,
                })
                if hasattr(world, "model_version"):
                    meta["model"] = world.model_version()
                    if is_3d(world):
                        meta["dims"] = 3       # models 1 and 2 leave it out
                recorder.write_meta(meta)
                recorder.write_scenario(scenario)
                world_file = world_for_viewer(scenario)
                if world_file is not None:
                    recorder.write_world(world_file)
            box = BlackBox(scenario, control_dt, blackbox_seconds, explain_window,
                           recorder, skip_overruns=budget_mode == "skip",
                           max_files=blackbox_max_files, seed=seed)
            replays = None
            if counterfactual:
                replays = Counterfactuals(world, scenario, control_dt, _ControllerFailure,
                                          checkpoint_every, checkpoint_keep, cf_lookback,
                                          cf_max_failures, cf_replicas, seed,
                                          horizons=cf_horizons)
            metrics, error, drones, used_random = _loop(
                world, driver, recorder, scenario, control_dt, infos, record_obs,
                record_every, record_ranges, coverage, link, hooks, battery,
                compute_budget_ms, budget_mode, seed, box, record_notes, replays,
                watchdog)
            box.finish()
            explanations = {"format": 1, "window": explain_window,
                            "failures": box.failures,
                            "normal_windows": box.normal_windows}
            warnings = [RANDOM_WARNING] if used_random else []
            if getattr(box, "explain_error", None):
                warnings.append(box.explain_error)
            if replays:
                # The run is over, so the replays may use its world.
                replays.analyse(box.failures, bool(metrics["faults"]))
                if replays.warning:
                    warnings.append(replays.warning)
                else:
                    metrics["proven_causes"] = proven_causes(box.failures)
            if warnings:
                explanations["warnings"] = warnings
            if record and watchdog.fired:
                meta["reproducible"] = False
                recorder.write_meta(meta)
            recorder.write_explanations(explanations)
            recorder.write_metrics(metrics)
            if record:
                recorder._write_json("drones.json", {
                    "format": FORMAT_VERSION,
                    "drones": {i: asdict(d) for i, d in drones.items()}})

    return RunResult(recorder.path, metrics, metrics["verdict"], error,
                     tuple(box.failures), tuple(box.normal_windows),
                     tuple(explanations.get("warnings", ())), drones)


def _loop(world, driver, recorder, scenario, control_dt, infos, record_obs, record_every,
          record_ranges, coverage, link, hooks, battery, budget_ms, budget_mode, seed,
          box, record_notes, replays, watchdog):
    steps = 0
    collisions = 0
    drones_lost = 0
    waypoint_times = []
    end_reason = None
    controller_ms = []
    failure = None
    three_d = is_3d(world)
    # Attitude and rotors are only there to be recorded.
    with_body = model_of(world) == 4 and recorder.path is not None
    ticks = _track_separation(world)
    separation = Separation(three_d)
    flight = Flight(three_d)
    altitude = Altitude() if three_d else None
    ground_crashes = 0
    last_truth = []
    drone_events = []  # what _drone_outcomes() needs
    overruns = 0
    radio = _Radio(world, _delays_can_differ(scenario, hooks))
    faults = Counter()
    lost_by = Counter(dict.fromkeys(LOST_NAMES.values(), 0))
    battery_min = 1.0
    flying = {}        # drone id -> still active, as of the last step
    unwritten = None   # the newest frame, if record_every skipped it
    tally = LinkOutcomes()
    outcomes = []      # finalised but not yet in the black box
    used_random = False    # the controller drew from the global generator
    timed_out = False

    def record(commands, obs, ranges, notes):
        nonlocal collisions, drones_lost, end_reason, flying, unwritten, battery_min
        nonlocal last_truth, ground_crashes
        truth = last_truth = world.truth()
        separation.add(truth)
        if ticks:
            separation.add_ticks(world.min_separation())
        flight.add(truth)
        if altitude:
            altitude.add(truth)
        new = world.radio_outcomes()
        tally.add(new)
        outcomes.extend(new)
        flying = {s.drone_id: s.status == DRONE_ACTIVE for s in truth}
        battery_min = min(battery_min, min((s.battery for s in truth), default=1.0))
        if coverage:
            coverage.add(world.time(), truth)
        if link:
            link.look([i for i, active in flying.items() if active],
                      world.ground_observations())
        frame = (world.time(), truth, commands, obs if record_obs else None, ranges,
                 notes if record_notes else None)
        if with_body:
            frame += (world.truth4(),)
        if steps % record_every == 0:
            recorder.write_frame(*frame)
            unwritten = None
        else:
            unwritten = frame
        events = world.events()
        for event in events:
            recorder.write_event(event)
            if event.type in (EV_COLLISION, EV_DRONE_LOST, EV_GOAL_REACHED):
                drone_events.append(event)
            if event.type == EV_COLLISION:
                collisions += 1
                if int(event.value) == HIT_GROUND:
                    ground_crashes += 1
            elif event.type == EV_DRONE_LOST:
                drones_lost += 1
                lost_by[LOST_NAMES.get(int(event.value), "unknown")] += 1
            elif event.type == EV_FAULT:
                faults[FAULT_NAMES.get(int(event.value), "unknown")] += 1
            elif event.type == EV_GOAL_REACHED:
                waypoint_times.append(event.time)
            elif event.type == EV_END:
                end_reason = _END_REASONS.get(int(event.value))
        return truth, events

    start = time.perf_counter()
    record({}, [], {} if record_ranges else None, {})
    # The step under way, for the black box if the controller fails in it.
    now, own, ground_age, over = world.time(), [], None, False
    commands, notes = {}, None
    try:
        with watchdog:                 # timeout_s covers this block, no more
            if hooks:
                with watchdog.user_code():
                    hooks.reset({"scenario": copy.deepcopy(scenario), "seed": seed,
                                 "control_dt": control_dt,
                                 "drones": copy.deepcopy(infos)})
            with watchdog.user_code():
                driver.reset(scenario, control_dt, infos, seed)
            driver.take_notes()            # notes belong to steps
            while not world.done():
                watchdog.check()
                if replays:
                    replays.take(steps, driver, hooks, radio)
                with watchdog.user_code():
                    hooks.before_step(world.time())
                now, over, commands, notes = world.time(), False, {}, None
                before_step = last_truth
                if link:
                    obs = link.observations
                    own = radio.attach(world.observations())
                    ground_age = {o.drone_id: o.age for o in obs}
                else:
                    obs = own = radio.attach(world.observations())
                ranges = world.ranges() if record_ranges else None
                generator = None if used_random else random.getstate()
                try:
                    with watchdog.user_code():
                        before = time.perf_counter()
                        commands = driver.step(obs)
                        elapsed = (time.perf_counter() - before) * 1000.0
                finally:
                    if generator is not None:
                        used_random = random.getstate() != generator
                controller_ms.append(elapsed)
                notes = driver.take_notes()
                if budget_ms is not None and elapsed > budget_ms:
                    over = True
                    overruns += 1
                    recorder.write_budget_overrun(world.time(), elapsed)
                    if budget_mode == "skip":
                        commands = {}      # drones keep their last command
                        if replays:
                            replays.overruns.add(steps)
                try:
                    radio.send(commands, flying, now)
                    if link:
                        world.step_ground(commands)
                        link.sent(commands)
                    else:
                        world.step(commands)
                except EngineError as e:
                    # A command or message the engine refuses (unknown drone,
                    # wrong kind, no radio).
                    if e.code != _ERR_INVALID_ARG:
                        raise
                    raise _ControllerFailure(-1, e) from e
                radio.collect()
                steps += 1
                truth, events = record(commands, obs, ranges, notes)
                box.step(now, world.time(), before_step, own, commands, notes, truth,
                         outcomes, events, ground_age, over)
                if replays:
                    replays.pin(box.failures)
                outcomes = []
                radio.age.sample(world.time())
                with watchdog.user_code():
                    hooks.after_step(world.time(), truth, events)
                commands, notes = {}, None     # that step is on record
                with watchdog.user_code():
                    driver.on_events(events)
            watchdog.check()
    except _RunTimeout:
        timed_out = True
    except _ControllerFailure as e:
        failure = e
        end_reason = "controller_error"
        recorder.write_controller_error(world.time(), e.drone_id, e.message, e.traceback)
        if notes is None:
            notes = driver.take_notes()
        try:
            box.step(world.time(), world.time(), last_truth, own, commands, notes, None,
                     outcomes, [], ground_age, over, error=(e.drone_id, e.message))
        except Exception as explain_error:
            # The run already ends as a controller error; a second failure while
            # explaining it must not turn that into a crash of the whole run.
            box.explain_error = (f"the controller error could not be explained: "
                                 f"{type(explain_error).__name__}: {explain_error}")
        if replays:
            replays.pin(box.failures)
    if unwritten:
        recorder.write_frame(*unwritten)
    wall = time.perf_counter() - start

    if timed_out:
        end_reason = "timeout"

    sim_time = world.time()
    reached = len(waypoint_times)
    total = len(scenario.get("mission", {}).get("waypoints", []))
    if failure or timed_out:
        verdict, failed = "error", []
    else:
        failed = _judge(scenario.get("pass", {}), reached, total, collisions)
        verdict = "fail" if failed else "pass"

    task = None
    if coverage:
        task = coverage.share
    elif total:
        task = reached / total

    metrics = {
        "format": FORMAT_VERSION,
        "sim_time": sim_time,
        "steps": steps,
        "waypoints_reached": reached,
        "waypoints_total": total,
        "waypoint_times": waypoint_times,
        "collisions": collisions,
        "drones_lost": drones_lost,
        "min_separation": separation.value,
        "messages_sent": radio.sent,
        "messages_delivered": radio.delivered,
        "end_reason": end_reason,
        "controller_ms_mean": sum(controller_ms) / len(controller_ms) if controller_ms else 0.0,
        "controller_ms_max": max(controller_ms, default=0.0),
        "wall_time_s": wall,
        "realtime_factor": sim_time / wall if wall > 0 else 0.0,
        "verdict": verdict,
        "failed_rules": failed,
        "faults": dict(sorted(faults.items())),
        "drones_lost_by": dict(lost_by),
        "battery_min": battery_min,
        "messages_lost": radio.lost,
        "success": verdict == "pass",
        "task_completion": task,
        "time_to_finish": sim_time if end_reason == "mission_done" else None,
        **flight.metrics(),
        "battery_used": sum(1.0 - s.battery for s in last_truth) if battery else None,
        "aoi_mean": radio.age.mean,
        "budget_overruns": overruns,
        "failure_causes": cause_counts(box.failures),
    }
    if three_d:
        metrics["ground_crashes"] = ground_crashes
        metrics.update(altitude.metrics())
    if world.has_radio_outcomes and radio.sent:
        metrics["radio"] = tally.radio()
    if link:
        metrics["ground_link"] = link.metrics(tally)
    if coverage:
        metrics["coverage"] = coverage.share
        metrics["coverage_time_90"] = coverage.time_90
    if hooks:
        metrics["hooks"] = hooks.metrics()
    error = failure.message if failure else None
    if timed_out:
        error = watchdog.message
    return (metrics, error, _drone_outcomes(scenario, last_truth, drone_events),
            used_random)
