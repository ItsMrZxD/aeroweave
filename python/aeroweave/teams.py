"""Teams, protected zones and the team-aware runner (docs/guide.md).

Everything here is abstract and sits above the engine: an intruder "gets through"
when its true position is inside a protected zone, and is "tagged" when a defender
comes within the capture radius. Both are plain geometry on World.truth(), with no
random numbers. Nothing else is modelled.

    result = TeamRunner({"defender": MyDefender, "intruder": StraightApproach,
                         "traffic": Passerby}).run("scenarios/defense/hello.json")
    result.got_through, result.tagged

A tagged intruder is out of play: with the next step the runner empties its battery
(the engine's own "battery_drain" fault), so it is set down where it is, stops
flying and cannot collide with anything. So an intruder's drone type needs a
"battery" block with a hover_drain above 0. The run folder is the usual one; events.jsonl also holds the
"zone_breach" and "tag" events, and metrics.json the summary under
hooks.defense.

A scenario with "sensors" (sensors_defense.py) also gets detections.jsonl in the
run folder, and counts under hooks.sensors.
"""

import json
import math
from dataclasses import dataclass

from .byo import attacker_factories
from .controller import DroneController
from .models import is_3d, model_of
from .runner import RunResult, _ControllerFailure, _PerDrone, _rng, run
from .scenario import TEAM_ROLES, ScenarioError, load_scenario
from .sensors_defense import SensorField, write_detections
from .types import DRONE_ACTIVE, EV_TAG, EV_ZONE_BREACH, Event
from .worldfile import resolve_scenario

ROLES = TEAM_ROLES                  # ("defender", "intruder", "traffic")
NEUTRAL = "neutral"                 # a drone without a "team"
DEFAULT_CAPTURE_RADIUS = 2.0        # m, centre to centre
_GROUND_STRENGTH = 1e9              # battery_drain: empty within one step


@dataclass(frozen=True)
class Zone:
    """A protected zone: a "box" (corner x, y and size w, h) or a "disc" (centre
    x, y and radius r) with a height band z0..z1. The edge counts as inside."""

    id: object
    shape: str
    x: float
    y: float
    z0: float = 0.0
    z1: float = math.inf
    w: float = 0.0
    h: float = 0.0
    r: float = 0.0

    def contains(self, x, y, z=None):
        """z None: only the ground plan is looked at (models 1 and 2)."""
        if z is not None and not self.z0 <= z <= self.z1:
            return False
        if self.shape == "disc":
            return math.hypot(x - self.x, y - self.y) <= self.r
        return self.x <= x <= self.x + self.w and self.y <= y <= self.y + self.h

    @property
    def centre(self):
        """(x, y, z): the middle of the zone."""
        z = self.z0 if math.isinf(self.z1) else (self.z0 + self.z1) / 2
        if self.shape == "disc":
            return (self.x, self.y, z)
        return (self.x + self.w / 2, self.y + self.h / 2, z)


def zones_of(scenario):
    """The scenario's zones, in file order. z1 left out: up to the ceiling."""
    ceiling = scenario.get("world", {}).get("ceiling", math.inf)
    return tuple(
        Zone(z["id"], z["shape"], z["x"], z["y"], z.get("z0", 0.0),
             z.get("z1", ceiling), z.get("w", 0.0), z.get("h", 0.0), z.get("r", 0.0))
        for z in scenario.get("zones", []))


def roles_of(scenario):
    """{drone_id: "defender" | "intruder" | "traffic" | None}"""
    return {d["id"]: d.get("team")
            for d in sorted(scenario.get("drones", []), key=lambda d: d["id"])}


def capture_radius_of(scenario, drone_id):
    """A defender's capture radius (m): the scenario's "capture_radius", else its
    drone type's, else DEFAULT_CAPTURE_RADIUS."""
    if "capture_radius" in scenario:
        return scenario["capture_radius"]
    kind = next(d["type"] for d in scenario["drones"] if d["id"] == drone_id)
    return scenario["drone_types"][kind].get("capture_radius", DEFAULT_CAPTURE_RADIUS)


class _Referee:
    """A run hook that judges breaches and tags from the true states."""

    name = "defense"

    def __init__(self, scenario):
        self.zones = zones_of(scenario)
        self.tall = is_3d(scenario)
        roles = roles_of(scenario)
        self.intruders = [i for i, role in roles.items() if role == "intruder"]
        self.defenders = {i: capture_radius_of(scenario, i)
                          for i, role in roles.items() if role == "defender"}
        # "capture" (default): a tag removes the intruder only, the defender flies on
        # (an abstract non-destructive stop: net, jammer, directed energy). "kamikaze":
        # the intercepting defender is spent too, both set down (1-for-1 attrition).
        self.kamikaze = scenario.get("intercept") == "kamikaze"
        self.reset(None)

    def reset(self, info):
        self.events = []
        self.breached = {}      # intruder id -> its EV_ZONE_BREACH
        self.tagged = {}        # intruder id -> its EV_TAG
        self._ground = []       # tagged, to be set down with the next step
        self.spent = set()      # defenders consumed by a kamikaze intercept

    def before_step(self, t, world_view):
        for i in self._ground:
            world_view.inject("battery_drain", i, strength=_GROUND_STRENGTH)
        self._ground = []

    def after_step(self, t, truth, events):
        states = {s.drone_id: s for s in truth if s.status == DRONE_ACTIVE}
        for i in self.intruders:
            s = states.get(i)
            # Live: flying, not tagged, not through yet.
            if s is None or i in self.tagged or i in self.breached:
                continue
            # Reaching a zone comes first: a tag in the same step is too late.
            for k, zone in enumerate(self.zones):
                if zone.contains(s.x, s.y, s.z if self.tall else None):
                    self.breached[i] = Event(t, EV_ZONE_BREACH, i, -1, float(k))
                    self.events.append(self.breached[i])
                    break
            else:
                self._tag(t, s, states)

    def _tag(self, t, intruder, states):
        for i, radius in self.defenders.items():       # lowest id first
            if i in self.spent:                        # a kamikaze defender is gone
                continue
            d = states.get(i)
            if d is None:
                continue
            gap = math.dist((d.x, d.y, d.z), (intruder.x, intruder.y, intruder.z))
            if gap <= radius:
                event = Event(t, EV_TAG, intruder.drone_id, i, gap)
                self.tagged[intruder.drone_id] = event
                self.events.append(event)
                self._ground.append(intruder.drone_id)
                if self.kamikaze:                      # the defender is spent too
                    self.spent.add(i)
                    self._ground.append(i)
                return

    def line(self, event):
        """One event as a line of events.jsonl."""
        line = {"t": event.time, "type": event.name, "drone": event.drone_id,
                "other": event.other_id, "value": event.value}
        if event.type == EV_ZONE_BREACH:
            line["zone"] = self.zones[int(event.value)].id
        return line

    def metrics(self):
        return {
            "intruders": list(self.intruders),
            "got_through": sorted(self.breached),
            "tagged": sorted(self.tagged),
            "breaches": [{"drone": e.drone_id, "zone": self.zones[int(e.value)].id,
                          "t": e.time} for e in self.breached.values()],
            "tags": [{"drone": e.drone_id, "by": e.other_id, "t": e.time,
                      "distance": e.value} for e in self.tagged.values()],
            "spent_defenders": sorted(self.spent),
        }


def _for_defender(info, roles):
    """A defender is not told who else flies: its info holds only the defenders'
    own drones and waypoints."""
    scenario = dict(info["scenario"])
    scenario.pop("attackers", None)
    ours = {i for i, role in roles.items() if role == "defender"}
    scenario["drones"] = [d for d in scenario["drones"] if d["id"] in ours]
    if "mission" in scenario:
        mission = scenario["mission"] = dict(scenario["mission"])
        mission["waypoints"] = [w for w in mission.get("waypoints", [])
                                if w["drone"] in ours]
    return {**info, "scenario": scenario}


class _TeamDriver(_PerDrone):
    """The runner's per-drone driver, with a controller factory per drone."""

    def __init__(self, factories, roles):
        self.roles = roles
        self.controllers = {}
        for i, factory in factories.items():
            controller = factory()
            if not isinstance(controller, DroneController):
                raise TypeError("a team controller factory must make DroneController "
                                f"objects, got {type(controller).__name__}")
            self.controllers[i] = controller
        self.name = "TeamRunner"
        self.lost = set()

    def reset(self, scenario, control_dt, infos, seed):
        for i, controller in self.controllers.items():
            info = infos[i]
            if self.roles[i] == "defender":
                info = _for_defender(info, self.roles)
            try:
                controller.reset(i, {**info, "rng": _rng(seed, i)})
            except Exception as e:
                raise _ControllerFailure(i, e) from e


@dataclass(frozen=True)
class TeamResult:
    run: RunResult
    events: tuple           # of Event: EV_ZONE_BREACH and EV_TAG, in time order
    got_through: tuple      # ids of the intruders that reached a zone
    tagged: dict            # {intruder id: id of the defender that tagged it}


def _add_events(path, lines):
    """Merge the defense lines into events.jsonl by time, after the engine's."""
    with open(path, encoding="utf-8") as f:
        merged = f.read().splitlines()
    times = [json.loads(line)["t"] for line in merged]
    at = 0
    for line in lines:                  # already in time order
        while at < len(times) and times[at] <= line["t"]:
            at += 1
        merged.insert(at, json.dumps(line, separators=(",", ":")))
        times.insert(at, line["t"])
        at += 1
    with open(path, "w", encoding="utf-8", newline="\n") as f:
        f.writelines(line + "\n" for line in merged)


class TeamRunner:
    """Runs a scenario with a controller per role.

    controllers: {key: factory}. A key is a role ("defender", "intruder",
    "traffic"), "neutral" (drones without a team), or a drone id, which comes
    before its role. A factory is a DroneController class or a function that makes
    one; it is called once per drone, for every run.
    """

    def __init__(self, controllers):
        for key, factory in controllers.items():
            if type(key) is not int and key not in (*ROLES, NEUTRAL):
                raise ValueError(f"unknown controller key {key!r}; use a drone id, "
                                 f"{', '.join(ROLES)} or {NEUTRAL}")
            if isinstance(factory, DroneController) or not callable(factory):
                raise TypeError(f"{key!r}: give a DroneController class or factory")
        self.controllers = dict(controllers)

    def _with_attackers(self, scenario, attackers):
        """self.controllers, over the factories of the scenario's "attackers"
        block. An entry whose key the caller gave is not loaded at all."""
        block = scenario.get("attackers")
        if attackers is False or not block:
            return self.controllers
        unused = {k: v for k, v in block.items()
                  if (int(k) if k.isdigit() else k) not in self.controllers}
        found = attacker_factories(
            {"drones": scenario.get("drones", []), "attackers": unused},
            allow_code=attackers == "allow")
        return {**found, **self.controllers}

    def _factories(self, roles, controllers):
        for key in controllers:
            if type(key) is int and key not in roles:
                raise ValueError(f"there is no drone {key} in the scenario")
        factories = {}
        for i, role in roles.items():
            factory = controllers.get(i, controllers.get(role or NEUTRAL))
            if factory is None:
                raise ValueError(f"no controller for drone {i} (team {role or NEUTRAL})")
            factories[i] = factory
        return factories

    def run(self, scenario, seed=0, *, hooks=(), attackers="policy-only", **options):
        """Like runner.run(), which gets every other argument. Returns a TeamResult.

        attackers: what to do with the scenario's "attackers" block (byo.py).
        "policy-only" loads policy files and refuses "code" entries, "allow" also
        imports "code" entries, False ignores the block. A controller given to
        TeamRunner replaces the block's entry of the same key; then, as always, a
        drone id comes before its role. Paths and modules are looked up from the
        working folder; for other folders call attacker_factories() yourself."""
        if attackers is not False and attackers not in ("policy-only", "allow"):
            raise ValueError('attackers must be "policy-only", "allow" or False, '
                             f"got {attackers!r}")
        resolved = resolve_scenario(load_scenario(scenario))
        roles = roles_of(resolved)
        # The key that makes a battery drain: model 4 has its own kind of battery.
        drains = "capacity_wh" if model_of(resolved) == 4 else "hover_drain"
        for d in resolved.get("drones", []):
            battery = resolved["drone_types"].get(d.get("type"), {}).get("battery", {})
            if d.get("team") == "intruder" and not battery.get(drains, 0) > 0:
                raise ScenarioError(
                    f'drone type "{d.get("type")}" flies an intruder and needs a '
                    f'"battery" with "{drains}" above 0, so that a tag can set it down')
        referee = _Referee(resolved)
        controllers = self._with_attackers(resolved, attackers)
        driver = _TeamDriver(self._factories(roles, controllers), roles)
        field = SensorField(resolved, seed) if resolved.get("sensors") else None
        watching = [referee] if field is None else [referee, field]
        result = run(scenario, driver, seed, hooks=[*watching, *hooks], **options)
        if result.path is not None and field is not None:
            write_detections(result.path / "detections.jsonl", field.detections)
        if result.path is not None:
            for hook in hooks:          # e.g. TeamDefender writes tracks.jsonl
                if hasattr(hook, "write_run_files"):
                    hook.write_run_files(result.path)
        if result.path is not None and referee.events:
            _add_events(result.path / "events.jsonl",
                        [referee.line(e) for e in referee.events])
        return TeamResult(result, tuple(referee.events), tuple(sorted(referee.breached)),
                          {i: e.other_id for i, e in sorted(referee.tagged.items())})
