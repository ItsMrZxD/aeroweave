"""A training environment for one drone of a 3D scenario, model 3 or 4
(docs/guide.md).

The Gymnasium shape (reset / step / observation_space / action_space), in plain
Python: no gymnasium, numpy or torch needed. A learning agent trains here, then
flies as an ordinary controller through PolicyController.

    env = AeroEnv("scenarios/3d/wall-hop.json", seed=1)
    obs, info = env.reset()
    obs, reward, terminated, truncated, info = env.step((1.0, 0.0, 0.0))

The observation is a flat tuple of floats, always the same length and order:

    own      x, y, z, vx, vy, vz, heading, altitude, tilt          (9)
    goal     unit direction (3) to the current waypoint, distance (m)  (4)
    ranges   one distance per range beam, m (a dead beam reads max_range)
    neighbours  the nearest k others: dx, dy, dz, dvx, dvy, dvz each (6 * k),
             nearest first, padded with zeros
    imu      ax, ay, az (m/s^2), roll_rate, pitch_rate, yaw_rate (rad/s) in the
             heading frame (x forward, y left, z up; see aeroweave.h)   (6)
             only when the drone type has "imu": true. On model 4 they are body
             rates and specific force in the body axes, gravity included.

Own values are the drone's noisy sensor readings. tilt is always 0.0: the engine
reports no attitude reading (the IMU gives turn rates, not an angle); the slot is
kept so the layout is stable. The
goal is measured from the drone's own (noisy) position; its z is the waypoint's z,
or the drone's own height for a waypoint without one. The goal is the first
waypoint until the drone's own noisy position is within its radius, then the next,
and so on; it stays on the last one (all zeros only if the drone has no waypoint).
`observe` picks the groups ("own", "goal", "ranges",
"neighbours", "imu"), in that fixed order whatever order is given. Left out, it
means every group the drone has: "imu" is in only for a drone type with "imu":
true, so without an IMU the vector is exactly the one above without that group.
Asking for "imu" on a drone type without one is an error.

Actions: "velocity" is a Box (vx, vy, vz) m/s, clamped to the drone type's
max_speed (each horizontal axis) and max_climb / max_descent, sent as
Command.velocity (the engine caps the horizontal speed as a whole). "discrete" is
a Discrete(7): hold, +x, -x, +y, -y, up, down, at half the limits.

Episodes: terminated when the drone crashes, is lost or has reached all its
waypoints; truncated at the scenario's time limit. The other drones of the scenario
hold still. reset(seed) is exactly repeatable; reset() with no seed starts the next
episode (seed, seed + 1, ...).
"""

import importlib.util
import math
import random
from datetime import datetime

from . import types as _t
from .cengine import CEngine
from .command import Command
from .controller import DroneController
from .models import is_3d, model_of
from .recorder import Recorder, default_run_name
from .scenario import load_scenario, scenario_hash, validate_scenario
from .worldfile import resolve_scenario, world_for_viewer

OBS_GROUPS = ("own", "goal", "ranges", "neighbours", "imu")
OWN_SIZE = 9
GOAL_SIZE = 4
NEIGHBOUR_SIZE = 6
IMU_SIZE = 6
DISCRETE_MOVES = ((0, 0, 0), (1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0),
                  (0, 0, 1), (0, 0, -1))
DISCRETE_SHARE = 0.5          # of the limits
DEFAULT_MAX_SPEED, DEFAULT_MAX_CLIMB, DEFAULT_MAX_DESCENT = 10.0, 3.0, 2.0
DEFAULT_MAX_RANGE = 20.0

_END_REASONS = {1: "time_limit", 2: "mission_done", 3: "no_drones"}


# --- spaces --------------------------------------------------------------------

class Box:
    """A box of floats: low <= x <= high in every place. low / high: a number or
    one number per place. shape: (n,), taken from low/high if left out."""

    def __init__(self, low, high, shape=None):
        if shape is None:
            for bound in (low, high):
                if not isinstance(bound, (int, float)):
                    shape = (len(bound),)
                    break
            else:
                raise ValueError("Box needs a shape when low and high are numbers")
        shape = tuple(shape)
        if len(shape) != 1 or shape[0] < 0:
            raise ValueError(f"Box shape must be (n,), got {shape!r}")
        self.shape = shape
        self.low = self._bound(low, shape[0])
        self.high = self._bound(high, shape[0])
        if any(lo > hi for lo, hi in zip(self.low, self.high)):
            raise ValueError("Box low must not be above high")

    @staticmethod
    def _bound(value, n):
        if isinstance(value, (int, float)):
            return (float(value),) * n
        value = tuple(float(v) for v in value)
        if len(value) != n:
            raise ValueError(f"Box bound has {len(value)} numbers, shape needs {n}")
        return value

    def sample(self, rng=None):
        """A random point, from a random.Random (default: the global one). A place
        with an infinite bound is drawn from a standard normal, clipped."""
        rng = rng or random
        point = []
        for lo, hi in zip(self.low, self.high):
            if math.isfinite(lo) and math.isfinite(hi):
                point.append(rng.uniform(lo, hi))
            else:
                point.append(min(max(rng.gauss(0.0, 1.0), lo), hi))
        return tuple(point)

    def contains(self, x):
        try:
            values = tuple(x)
        except TypeError:
            return False
        return (len(values) == self.shape[0]
                and all(isinstance(v, (int, float)) and not isinstance(v, bool)
                        and lo <= v <= hi
                        for v, lo, hi in zip(values, self.low, self.high)))

    def __repr__(self):
        return f"Box(shape={self.shape})"


class Discrete:
    """The whole numbers 0 .. n-1."""

    def __init__(self, n):
        if type(n) is not int or n < 1:
            raise ValueError(f"Discrete needs a whole number n >= 1, got {n!r}")
        self.n = n
        self.shape = ()

    def sample(self, rng=None):
        return (rng or random).randrange(self.n)

    def contains(self, x):
        return isinstance(x, int) and not isinstance(x, bool) and 0 <= x < self.n

    def __repr__(self):
        return f"Discrete({self.n})"


# --- the pieces the env and PolicyController share -------------------------------

def _drone_limits(drone_type):
    return (drone_type.get("max_speed", DEFAULT_MAX_SPEED),
            drone_type.get("max_climb", DEFAULT_MAX_CLIMB),
            drone_type.get("max_descent", DEFAULT_MAX_DESCENT))


def _beam_count(drone_type):
    """How many range readings an Obs of this drone type holds (core/src/scenario.h)."""
    sensor = drone_type.get("sensors", {}).get("range")
    if not sensor or not sensor.get("beams", 0):
        return 0
    rows = max(len(drone_type.get("range_rows", [0])), 1)
    return (int(sensor["beams"]) * rows + (1 if drone_type.get("range_down") else 0)
            + (1 if drone_type.get("range_up") else 0))


def _max_range(drone_type):
    return drone_type.get("sensors", {}).get("range", {}).get("max_range",
                                                              DEFAULT_MAX_RANGE)


def _check_groups(observe, has_imu=False):
    default = observe is None
    observe = (OBS_GROUPS if has_imu else OBS_GROUPS[:-1]) if default else tuple(observe)
    unknown = [g for g in observe if g not in OBS_GROUPS]
    if unknown or not observe:
        raise ValueError(f"observe must be some of {OBS_GROUPS}, got {observe!r}")
    if "imu" in observe and not has_imu:
        raise ValueError('observe asks for "imu" but the drone type has no "imu": true')
    return tuple(g for g in OBS_GROUPS if g in observe)


class _Spec:
    """What goes into the observation and how an action becomes a Command."""

    def __init__(self, drone_type, observe, k_neighbours, action):
        if type(k_neighbours) is not int or k_neighbours < 0:
            raise ValueError(f"k_neighbours must be a whole number >= 0, got {k_neighbours!r}")
        if action not in ("velocity", "discrete"):
            raise ValueError(f'action must be "velocity" or "discrete", got {action!r}')
        self.groups = _check_groups(observe, drone_type.get("imu") is True)
        self.k = k_neighbours
        self.action = action
        self.beams = _beam_count(drone_type)
        self.max_range = _max_range(drone_type)
        self.max_speed, self.max_climb, self.max_descent = _drone_limits(drone_type)
        self.size = (OWN_SIZE * ("own" in self.groups)
                     + GOAL_SIZE * ("goal" in self.groups)
                     + self.beams * ("ranges" in self.groups)
                     + NEIGHBOUR_SIZE * self.k * ("neighbours" in self.groups)
                     + IMU_SIZE * ("imu" in self.groups))

    def observation_space(self):
        return Box(-math.inf, math.inf, (self.size,))

    def action_space(self):
        if self.action == "discrete":
            return Discrete(len(DISCRETE_MOVES))
        ms = self.max_speed
        return Box((-ms, -ms, -self.max_descent), (ms, ms, self.max_climb))

    def vector(self, obs, waypoint, tilt=0.0):
        """The observation tuple. waypoint: (x, y, z or None, radius) or None."""
        v = []
        if "own" in self.groups:
            v += [obs.x, obs.y, obs.z, obs.vx, obs.vy, obs.vz, obs.heading,
                  obs.altitude, tilt]
        if "goal" in self.groups:
            v += self._goal(obs, waypoint)
        if "ranges" in self.groups:
            beams = [self.max_range if d is None else d for d in obs.ranges]
            beams = (beams + [self.max_range] * self.beams)[:self.beams]
            v += beams
        if "neighbours" in self.groups:
            near = sorted(obs.neighbours,
                          key=lambda n: (n.dx * n.dx + n.dy * n.dy + n.dz * n.dz,
                                         n.other_id))[:self.k]
            for n in near:
                v += [n.dx, n.dy, n.dz, n.dvx, n.dvy, n.dvz]
            v += [0.0] * (NEIGHBOUR_SIZE * (self.k - len(near)))
        if "imu" in self.groups:
            v += [obs.ax, obs.ay, obs.az, obs.roll_rate, obs.pitch_rate, obs.yaw_rate]
        return tuple(float(x) for x in v)

    @staticmethod
    def _goal(obs, waypoint):
        if waypoint is None:
            return [0.0, 0.0, 0.0, 0.0]
        gx, gy, gz, _radius = waypoint
        dx, dy = gx - obs.x, gy - obs.y
        dz = 0.0 if gz is None else gz - obs.z
        dist = math.sqrt(dx * dx + dy * dy + dz * dz)
        if dist < 1e-9:
            return [0.0, 0.0, 0.0, 0.0]
        return [dx / dist, dy / dist, dz / dist, dist]

    def command(self, action):
        """A Command from an action (a vector, or a number for the discrete mode)."""
        if self.action == "discrete":
            if not isinstance(action, int) or isinstance(action, bool) \
                    or not 0 <= action < len(DISCRETE_MOVES):
                raise ValueError(f"discrete action must be 0..{len(DISCRETE_MOVES) - 1}, "
                                 f"got {action!r}")
            mx, my, mz = DISCRETE_MOVES[action]
            return Command.velocity(
                mx * self.max_speed * DISCRETE_SHARE, my * self.max_speed * DISCRETE_SHARE,
                mz * (self.max_climb if mz > 0 else self.max_descent) * DISCRETE_SHARE)
        try:
            vx, vy, vz = (float(a) for a in action)
        except (TypeError, ValueError):
            raise ValueError(f"action must be 3 numbers (vx, vy, vz), got {action!r}") from None
        if not all(math.isfinite(a) for a in (vx, vy, vz)):
            raise ValueError(f"action values must be finite, got {action!r}")
        ms = self.max_speed
        return Command.velocity(min(max(vx, -ms), ms), min(max(vy, -ms), ms),
                                min(max(vz, -self.max_descent), self.max_climb))


def _waypoints(scenario, drone_id):
    """[(x, y, z or None, radius)] of one drone, in order."""
    return [(w["x"], w["y"], w.get("z"), w.get("radius", 1.0))
            for w in scenario.get("mission", {}).get("waypoints", [])
            if w["drone"] == drone_id]


class _Goals:
    """Which waypoint the policy is shown as its goal. The drone cannot see the
    engine's goal events, so this moves on when the drone's own (noisy) position is
    within a waypoint's radius, and stays on the last waypoint. AeroEnv and
    PolicyController both use it, so a policy sees the same goal in both."""

    def __init__(self, waypoints):
        self.waypoints = waypoints
        self.index = 0

    def current(self, obs):
        while self.index < len(self.waypoints) - 1:
            gx, gy, gz, radius = self.waypoints[self.index]
            d = math.hypot(gx - obs.x, gy - obs.y)
            if gz is not None:
                d = math.hypot(d, gz - obs.z)
            if d > radius:
                break
            self.index += 1
        return self.waypoints[self.index] if self.waypoints else None


def default_reward(info):
    """The default reward of one step, from the step's info (see AeroEnv.step).

    progress shaping (metres closer to the goal) + a bonus per waypoint reached
    - a big penalty for crashing - a small cost for every step of time."""
    return (PROGRESS_GAIN * info["progress"] + REACH_BONUS * info["reached"]
            - (CRASH_PENALTY if info["crashed"] else 0.0) - STEP_COST)


PROGRESS_GAIN = 1.0       # per metre closer to the current waypoint
REACH_BONUS = 50.0        # per waypoint reached
CRASH_PENALTY = 100.0     # once, on the step it is lost
STEP_COST = 0.01          # per control step


# --- the environment -------------------------------------------------------------

class AeroEnv:
    """One drone of a 3D scenario as a training environment (module text above).

    scenario: a path or a dict. drone: which drone is learning; the others hold.
    reward: reward(info) -> float, default default_reward. info holds: obs (the
    drone's Obs), truth (its State), events (this step's), time, dt, reached
    (waypoints reached this step), waypoints_reached, waypoints_total,
    goal_distance (m, true, after the step), progress (m closer to the goal it
    had when the step began), crashed (it went out of play this step), terminated,
    truncated.
    action: "velocity" or "discrete". observe, k_neighbours: see the module text.
    render_mode: "run" keeps the episode so that render() can write a run folder
    (for the viewer) into runs_dir; None keeps nothing.
    engine: an Engine (default CEngine); it must have the scenario's 3D model.
    """

    metadata = {"render_modes": ["run"]}

    def __init__(self, scenario, *, seed=0, drone=0, reward=None, action="velocity",
                 observe=None, k_neighbours=3, render_mode=None, runs_dir="runs",
                 engine=None):
        if render_mode not in (None, "run"):
            raise ValueError(f'render_mode must be None or "run", got {render_mode!r}')
        if type(seed) is not int:
            raise ValueError(f"seed must be a whole number, got {seed!r}")
        scenario = resolve_scenario(load_scenario(scenario))
        validate_scenario(scenario)
        if not is_3d(scenario):
            raise ValueError("AeroEnv needs a 3D scenario (\"model\": 3 or 4)")
        spec = next((d for d in scenario.get("drones", []) if d["id"] == drone), None)
        if spec is None:
            raise ValueError(f"the scenario has no drone {drone!r}")
        self.scenario = scenario
        self.drone = drone
        self.seed = seed
        self.render_mode = render_mode
        self.runs_dir = runs_dir
        self.reward_fn = reward or default_reward
        self._engine = engine or CEngine()
        self._waypoints = _waypoints(scenario, drone)
        self._spec = _Spec(scenario["drone_types"][spec["type"]], observe, k_neighbours,
                           action)
        self.observation_space = self._spec.observation_space()
        self.action_space = self._spec.action_space()
        self.dt = 1.0 / scenario.get("control_hz", 50)
        self._others = [d["id"] for d in scenario["drones"] if d["id"] != drone]
        self._world = None
        self._episodes = 0
        self._ended = True
        self._log = None

    # -- the Gymnasium shape ------------------------------------------------------

    def reset(self, seed=None):
        """Start an episode: (observation, info). seed: this episode's seed; without
        one the episodes go seed, seed + 1, ... from the constructor's seed."""
        if seed is None:
            seed = self.seed + self._episodes
        elif type(seed) is not int:
            raise ValueError(f"seed must be a whole number, got {seed!r}")
        self._episodes += 1
        self._close_world()
        self._world = self._engine.create(self.scenario, seed=seed)
        self._episode_seed = seed
        self._held = {i: Command.hold() for i in self._others}
        self._next = 0
        self._shown = _Goals(self._waypoints)
        self._steps = 0
        self._collisions = 0
        self._end_reason = None
        self._ended = False
        self._log = {"frames": [], "events": []} if self.render_mode else None
        truth_all = self._world.truth()
        self._note(self._world.time(), truth_all, {}, [])
        truth = next(s for s in truth_all if s.drone_id == self.drone)
        obs = self._obs()
        return (self._spec.vector(obs, self._shown.current(obs), self._tilt(obs)),
                {"obs": obs, "truth": truth, "events": [], "seed": seed,
                 "metrics": self._metrics()})

    def step(self, action):
        """Advance one control step: (observation, reward, terminated, truncated, info).

        info: the keys listed at the class, plus "metrics" (steps, sim_time,
        waypoints_reached / _total, collisions, end_reason)."""
        if self._ended:
            raise RuntimeError("the episode is over: call reset()")
        command = self._spec.command(action)
        before = self._state()
        goal_before = self._goal()
        commands = {self.drone: command, **self._held}
        self._world.step(commands)
        self._steps += 1
        events = self._world.events()
        reached = 0
        for e in events:
            if e.type == _t.EV_GOAL_REACHED and e.drone_id == self.drone:
                reached += 1
            elif e.type == _t.EV_COLLISION and self.drone in (e.drone_id, e.other_id):
                self._collisions += 1
            elif e.type == _t.EV_END:
                self._end_reason = _END_REASONS.get(int(e.value))
        self._next += reached
        truth_all = self._world.truth()
        self._note(self._world.time(), truth_all, commands, events)
        truth = next(s for s in truth_all if s.drone_id == self.drone)
        crashed = truth.status != _t.DRONE_ACTIVE
        finished = bool(self._waypoints) and self._next >= len(self._waypoints)
        terminated = crashed or finished
        truncated = self._world.done() and not terminated
        self._ended = terminated or truncated
        # Progress: how much closer the drone got to the waypoint it was flying to.
        progress = 0.0
        if goal_before is not None:
            progress = self._distance(before, goal_before) - self._distance(truth, goal_before)
        obs = self._obs()
        info = {"obs": obs, "truth": truth, "events": events, "time": self._world.time(),
                "dt": self.dt, "reached": reached, "waypoints_reached": self._next,
                "waypoints_total": len(self._waypoints), "progress": progress,
                "goal_distance": (self._distance(truth, self._goal())
                                  if self._goal() is not None else 0.0),
                "crashed": crashed, "terminated": terminated, "truncated": truncated}
        reward = float(self.reward_fn(info))
        info["metrics"] = self._metrics()
        return (self._spec.vector(obs, self._shown.current(obs), self._tilt(obs)), reward,
                terminated, truncated, info)

    def render(self):
        """Write this episode so far as a run folder the viewer can replay; returns
        its path. Needs render_mode="run" (otherwise returns None)."""
        if self._log is None or self._world is None:
            return None
        scenario = self.scenario
        battery = any("battery" in k for k in scenario.get("drone_types", {}).values())
        name = default_run_name(scenario.get("name", "scenario"), "aeroenv",
                                self._episode_seed)
        model = model_of(scenario)
        with Recorder(self.runs_dir, name, battery=battery, dims=3) as rec:
            rec.write_meta({
                "scenario": scenario, "scenario_sha256": scenario_hash(scenario),
                "reproducible": True, "seed": self._episode_seed, "controller": "AeroEnv",
                "cheat": False,
                "engine": {"name": self._engine.name, "version": self._engine.version(),
                           "api_version": self._engine.api_version(),
                           "build_info": self._engine.build_info()},
                "start_time": datetime.now().astimezone().isoformat(timespec="seconds"),
                "record_every": 1, "model": model, "dims": 3})
            rec.write_scenario(scenario)
            world_file = world_for_viewer(scenario)
            if world_file is not None:
                rec.write_world(world_file)
            for frame in self._log["frames"]:
                rec.write_frame(*frame)
            for event in self._log["events"]:
                rec.write_event(event)
            rec.write_metrics({"format": 1, "env": True, **self._metrics()})
        return rec.path

    def close(self):
        self._close_world()
        self._ended = True

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()
        return False

    # -- inside -------------------------------------------------------------------

    def _close_world(self):
        if self._world is not None:
            self._world.close()
            self._world = None

    def _state(self):
        return next(s for s in self._world.truth() if s.drone_id == self.drone)

    def _obs(self):
        return next(o for o in self._world.observations() if o.drone_id == self.drone)

    @staticmethod
    def _tilt(obs):
        return getattr(obs, "tilt", 0.0)      # the engine's Obs has none

    def _goal(self):
        """The waypoint being flown to, or None."""
        return self._waypoints[self._next] if self._next < len(self._waypoints) else None

    @staticmethod
    def _distance(state, waypoint):
        gx, gy, gz, _radius = waypoint
        d = math.hypot(gx - state.x, gy - state.y)
        return d if gz is None else math.hypot(d, gz - state.z)

    def _note(self, time, truth, commands, events):
        if self._log is not None:
            frame = (time, truth, dict(commands))
            if model_of(self.scenario) == 4:     # obs, ranges, notes: none
                frame += (None, None, None, self._world.truth4())
            self._log["frames"].append(frame)
            self._log["events"].extend(events)

    def _metrics(self):
        return {"steps": self._steps, "sim_time": self._world.time(),
                "waypoints_reached": self._next, "waypoints_total": len(self._waypoints),
                "collisions": self._collisions, "end_reason": self._end_reason}


# --- a policy as a controller ----------------------------------------------------

class PolicyController(DroneController):
    """Flies a policy in the normal pipeline: run(scenario, lambda: PolicyController(p)).

    policy(observation_vector) -> action, exactly what it gets and returns in AeroEnv
    (same observe / k_neighbours / action arguments give the same vector and the same
    command): the goal is tracked the same way in both (see _Goals).
    """

    def __init__(self, policy, *, observe=None, k_neighbours=3, action="velocity"):
        if not callable(policy):
            raise TypeError("policy must be callable")
        self.policy = policy
        self._args = (observe, k_neighbours, action)

    def reset(self, drone_id, info):
        self._spec = _Spec(info["drone_type"], *self._args)
        self._goals = _Goals(_waypoints(info["scenario"], drone_id))

    def step(self, obs):
        goal = self._goals.current(obs)
        return self._spec.command(
            self.policy(self._spec.vector(obs, goal, getattr(obs, "tilt", 0.0))))

    def get_state(self):
        return self._goals.index

    def set_state(self, state):
        self._goals.index = state


# --- optional Gymnasium compatibility --------------------------------------------

_gym_class = None


def _make_gym_class():
    """GymAeroEnv, a real gymnasium.Env around AeroEnv. Needs gymnasium (which has
    numpy); raises ImportError without it."""
    global _gym_class
    if _gym_class is not None:
        return _gym_class
    import gymnasium
    import numpy as np
    from gymnasium import spaces

    def convert(space):
        if isinstance(space, Discrete):
            return spaces.Discrete(space.n)
        return spaces.Box(low=np.array(space.low, dtype=np.float32),
                          high=np.array(space.high, dtype=np.float32), dtype=np.float32)

    class GymAeroEnv(gymnasium.Env):
        """AeroEnv as a gymnasium.Env: float32 arrays in and out."""

        metadata = {"render_modes": ["run"]}

        def __init__(self, scenario, **kwargs):
            self.render_mode = kwargs.get("render_mode")
            self._env = AeroEnv(scenario, **kwargs)
            self.observation_space = convert(self._env.observation_space)
            self.action_space = convert(self._env.action_space)

        def reset(self, *, seed=None, options=None):
            super().reset(seed=seed)
            obs, info = self._env.reset(seed=seed)
            return np.asarray(obs, dtype=np.float32), info

        def step(self, action):
            if not isinstance(self._env.action_space, Discrete):
                action = [float(a) for a in action]
            else:
                action = int(action)
            obs, reward, terminated, truncated, info = self._env.step(action)
            return np.asarray(obs, dtype=np.float32), reward, terminated, truncated, info

        def render(self):
            return self._env.render()

        def close(self):
            self._env.close()

    _gym_class = GymAeroEnv
    return GymAeroEnv


def gymnasium_env(scenario, **kwargs):
    """An AeroEnv as a gymnasium.Env. Raises ImportError if gymnasium is missing."""
    return _make_gym_class()(scenario, **kwargs)


def register_gymnasium():
    """Register "AeroWeave-v0" with gymnasium (gymnasium.make("AeroWeave-v0",
    scenario=...)). True if done, False if gymnasium is not installed."""
    try:
        import gymnasium
        cls = _make_gym_class()
    except ImportError:
        return False
    if "AeroWeave-v0" not in gymnasium.registry:
        gymnasium.register(id="AeroWeave-v0", entry_point=cls)
    return True


try:
    if importlib.util.find_spec("gymnasium") is not None:
        register_gymnasium()
except Exception:      # a broken gymnasium must never break AEROWEAVE
    pass
