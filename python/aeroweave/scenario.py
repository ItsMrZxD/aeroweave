"""Loading and checking scenarios.

The engine ignores keys it does not know, so a misspelled key would silently run
another experiment. Here every key is checked against the keys of the formal rules
(docs/design.md,
core/src/scenario.cpp,
mission.coverage and pass in Python); types and signs are checked where that is cheap. Whether a value makes
sense, and whether anything required is missing, is the engine's job.

Comment keys are allowed in every object, with any content: note, description,
tags, found_by and every key that starts with "_".
"""

import copy
import difflib
import hashlib
import json
import math
import re
from pathlib import Path

from .engine import EngineError
from .types import FAULT_CODES

COMMENT_KEYS = ("note", "description", "tags", "found_by")
_SCENARIO_ERROR = -3                    # the engine's code for a bad scenario
_SIGNS = ("world", "drone_types", "drones")     # what only a scenario has


class ScenarioError(EngineError, ValueError):
    """A scenario with an unknown key, or a value of the wrong kind."""

    def __init__(self, message):
        super().__init__(f"scenario: {message}", _SCENARIO_ERROR)


def load_scenario(path_or_dict):
    """Read a scenario JSON file, or copy a scenario dict.

    A scenario (anything with "world", "drone_types" or "drones") is checked with
    validate_scenario(); other JSON is returned as it is.
    """
    if isinstance(path_or_dict, dict):
        scenario = copy.deepcopy(path_or_dict)
    else:
        scenario = json.loads(Path(path_or_dict).read_text(encoding="utf-8-sig"))
    if isinstance(scenario, dict) and any(key in scenario for key in _SIGNS):
        validate_scenario(scenario)
        block = scenario.get("attackers")
        if isinstance(block, dict):     # a file's keys are text; a dict's drone ids may be numbers
            scenario["attackers"] = {str(k): v for k, v in block.items()}
    return scenario


def validate_scenario(scenario):
    """Raise ScenarioError for an unknown key or a value of the wrong kind."""
    _SCENARIO(scenario, "")
    _check_model_keys(scenario)


def validate_world_file(world):
    """Raise ScenarioError for an unknown key or a value of the wrong kind in a world
    file's JSON (worlds/<name>.json, docs/guide.md). Sizes and the voxel bits are
    checked further by worldfile.load_world_file()."""
    _WORLD_FILE(world, "")


def scenario_hash(scenario):
    """sha256 of the scenario as canonical JSON: sorted keys, no spaces."""
    text = json.dumps(scenario, sort_keys=True, separators=(",", ":"))
    return hashlib.sha256(text.encode("utf-8")).hexdigest()


# --- the checks: each is check(value, path) -------------------------------------

def _fail(path, what):
    raise ScenarioError(f"{path or 'the top level'} {what}")


def _join(path, key):
    return f"{path}.{key}" if path else str(key)


def _is_comment(key):
    return isinstance(key, str) and (key in COMMENT_KEYS or key.startswith("_"))


def _number(value, path):
    if (isinstance(value, bool) or not isinstance(value, (int, float))
            or (isinstance(value, float) and not math.isfinite(value))):
        _fail(path, f"must be a number, got {value!r}")


def _positive_or_zero(value, path):
    _number(value, path)
    if value < 0:
        _fail(path, f"must not be negative, got {value!r}")


_PHYSICS_DT = 1.0 / 200                   # s, the engine's fixed tick (kDt): keep in sync
_MIN_RESPONSE_TIME = 4 * _PHYSICS_DT      # 0.02 s


def _response_time(value, path):
    """response_time drives an explicit-Euler velocity relaxation in the engine
    (world.cpp / world3.cpp) with pole 1 - dt/response_time. Below dt it oscillates
    and below dt/2 it diverges, so a value this small would make a scenario's own
    dynamics unstable rather than model anything. Require at least 4 ticks of margin."""
    _number(value, path)
    if value < _MIN_RESPONSE_TIME:
        _fail(path, f"must be at least {_MIN_RESPONSE_TIME:g} s (4x the "
                    f"{_PHYSICS_DT * 1000:g} ms physics tick); a smaller response_time "
                    f"makes the velocity update unstable, got {value!r}")


def _text(value, path):
    if not isinstance(value, str):
        _fail(path, f"must be text, got {value!r}")


def _scenario_name(value, path):
    """The engine's rule: a-z, 0-9 and '-', not empty."""
    if not isinstance(value, str) or not re.fullmatch(r"[a-z0-9-]+", value):
        _fail(path, f"may only use a-z, 0-9 and '-', and must not be empty, got {value!r}")


def _flag(value, path):
    if not isinstance(value, bool):
        _fail(path, f"must be true or false, got {value!r}")


def _one_of(what, names):
    def check(value, path):
        if not isinstance(value, str) or value not in names:
            hint = (difflib.get_close_matches(value, names, 1)
                    if isinstance(value, str) else [])
            meant = f' (did you mean "{hint[0]}"?)' if hint else ""
            _fail(path, f"{value!r} is not a known {what}{meant}; known: "
                        f"{', '.join(names)}")
    return check


def _pair(value, path):
    if not isinstance(value, (list, tuple)) or len(value) != 2:
        _fail(path, f"must be [x, y], got {value!r}")
    for k, item in enumerate(value):
        _number(item, f"{path}[{k}]")


def _wind(value, path):
    if not isinstance(value, (list, tuple)) or len(value) not in (2, 3):
        _fail(path, f"must be [x, y] or [x, y, z], got {value!r}")
    for k, item in enumerate(value):
        _number(item, f"{path}[{k}]")


def _list(item_check):
    def check(value, path):
        if not isinstance(value, (list, tuple)):
            _fail(path, "must be an array")
        for k, item in enumerate(value):
            item_check(item, f"{path}[{k}]")
    return check


def _object(**fields):
    def check(value, path):
        if not isinstance(value, dict):
            _fail(path, "must be an object")
        for key, item in value.items():
            if key in fields:
                fields[key](item, _join(path, key))
            elif not _is_comment(key):
                known = [*fields, *COMMENT_KEYS]
                hint = difflib.get_close_matches(str(key), known, 1)
                meant = (f'did you mean "{hint[0]}"?' if hint
                         else f"known keys: {', '.join(fields)}")
                _fail(_join(path, key), f"is not a known key ({meant})")
    return check


_HEIGHTS = {"z0": _number, "z1": _number}       # model 3
_RECT = _object(type=_text, x=_number, y=_number, w=_positive_or_zero,
                h=_positive_or_zero, **_HEIGHTS)
_POLYGON = _object(type=_text, points=_list(_pair), **_HEIGHTS)
_ANY_SHAPE = _object(type=_one_of("shape type", ("rect", "polygon")), x=_number,
                     y=_number, w=_positive_or_zero, h=_positive_or_zero,
                     points=_list(_pair), **_HEIGHTS)


def _shape(value, path):
    kind = value.get("type") if isinstance(value, dict) else None
    check = {"rect": _RECT, "polygon": _POLYGON}.get(
        kind if isinstance(kind, str) else None, _ANY_SHAPE)
    check(value, path)


def _pair_or_number(value, path):
    """rotors.arm: one length, or [x, y] for a frame that is not square."""
    if isinstance(value, (list, tuple)):
        _pair(value, path)
    else:
        _positive_or_zero(value, path)


def _sizes(value, path):
    """[x, y, z] of an inertia or a drag area: none negative."""
    if not isinstance(value, (list, tuple)) or len(value) != 3:
        _fail(path, f"must be [x, y, z], got {value!r}")
    for k, item in enumerate(value):
        _positive_or_zero(item, f"{path}[{k}]")


def _sizes_any(value, path):
    """[x, y, z] of any sign."""
    if not isinstance(value, (list, tuple)) or len(value) != 3:
        _fail(path, f"must be [x, y, z], got {value!r}")
    for k, item in enumerate(value):
        _number(item, f"{path}[{k}]")


_ROTORS = _object(count=_positive_or_zero, arm=_pair_or_number, radius=_positive_or_zero,
                  layout=_one_of("rotor layout", ("x",)))

_RANGE = _object(
    beams=_positive_or_zero, fov=_positive_or_zero, max_range=_positive_or_zero,
    noise=_positive_or_zero, p_short=_positive_or_zero, p_max=_positive_or_zero,
    p_rand=_positive_or_zero)

_SENSORS = _object(
    position_noise=_positive_or_zero, velocity_noise=_positive_or_zero,
    heading_noise=_positive_or_zero, neighbour_range=_positive_or_zero,
    neighbour_noise=_positive_or_zero, neighbour_miss=_positive_or_zero,
    position_rate=_positive_or_zero, position_drift=_positive_or_zero,
    position_drift_time=_positive_or_zero, velocity_bias=_positive_or_zero,
    heading_drift=_positive_or_zero, range=_RANGE,
    position_noise_z=_positive_or_zero, position_drift_z=_positive_or_zero)

_DRONE_TYPE = _object(
    commands=_one_of("kind of command", ("velocity", "turn")),
    radius=_positive_or_zero, max_speed=_positive_or_zero,
    max_accel=_positive_or_zero, response_time=_response_time,
    drag=_positive_or_zero, min_speed=_positive_or_zero,
    max_turn_rate=_positive_or_zero, max_bank=_positive_or_zero, sensors=_SENSORS,
    # model 3 drains; model 4 has a battery of its own kind (section 7)
    battery=_object(hover_drain=_positive_or_zero, speed_drain=_positive_or_zero,
                    capacity_wh=_positive_or_zero, cells=_positive_or_zero,
                    resistance=_positive_or_zero, idle_power=_positive_or_zero,
                    efficiency=_positive_or_zero),
    radio=_object(range=_positive_or_zero, loss=_positive_or_zero,
                  delay=_positive_or_zero),
    # model 3 only
    mass=_positive_or_zero, thrust_ratio=_positive_or_zero, max_tilt=_positive_or_zero,
    max_climb=_positive_or_zero, max_descent=_positive_or_zero,
    crash_speed=_positive_or_zero, motor_tau_up=_positive_or_zero,
    motor_tau_down=_positive_or_zero, tilt_tau=_positive_or_zero,
    baro_noise=_positive_or_zero, baro_drift=_positive_or_zero,
    range_rows=_list(_number), range_down=_flag, range_up=_flag,
    imu=_flag, imu_accel_noise=_positive_or_zero, imu_gyro_noise=_positive_or_zero,
    # model 4 only (docs/model4.md section 2)
    inertia=_sizes, rotors=_ROTORS, thrust_coeff=_positive_or_zero,
    torque_coeff=_positive_or_zero, rotor_inertia=_positive_or_zero,
    max_rotor_speed=_positive_or_zero, min_rotor_speed=_positive_or_zero,
    zero_thrust_pitch=_positive_or_zero, rotor_drag=_positive_or_zero,
    translational_lift=_positive_or_zero, drag_area=_sizes,
    skid_height=_positive_or_zero, yaw=_one_of("yaw mode", ("travel", "hold")),
    k_rate=_positive_or_zero, k_att=_positive_or_zero, kv=_positive_or_zero,
    # defense (docs/guide.md), read by teams.py only
    capture_radius=_positive_or_zero)


_WAVE = _object(k=_sizes_any, e=_sizes_any, amp=_number, phase=_number, omega=_number)


def _drone_types(value, path):
    # The keys are the user's own type names.
    if not isinstance(value, dict):
        _fail(path, "must be an object")
    for name, kind in value.items():
        if isinstance(kind, dict) or not _is_comment(name):
            _DRONE_TYPE(kind, _join(path, name))


def _model(value, path):
    if isinstance(value, bool) or value not in (1, 2, 3, 4):
        _fail(path, f"must be 1, 2, 3 or 4, got {value!r}")


# Keys only model 4 has, and keys it has no use for (the engine says the same).
_TYPE_KEYS_4 = (
    "inertia", "rotors", "thrust_coeff", "torque_coeff", "rotor_inertia",
    "max_rotor_speed", "min_rotor_speed", "zero_thrust_pitch", "rotor_drag",
    "translational_lift", "drag_area", "skid_height", "yaw", "k_rate", "k_att", "kv")
_BATTERY_KEYS_4 = ("capacity_wh", "cells", "resistance", "idle_power", "efficiency")
_WIND_KEYS_4 = ("roughness", "gust_length", "waves")
_FAULTS_4 = ("rotor_failure", "rotor_damage")        # "beam" is the rotor
_NOT_ON_4 = ("drag", "thrust_ratio", "tilt_tau", "min_speed", "max_turn_rate",
             "max_bank")


def _check_model_keys(scenario):
    """Model 4 keys on another model, or the other way round. Only when the
    scenario says which model it is: a benchmark may set it later."""
    if "model" not in scenario:
        return
    four = scenario["model"] == 4
    if not four:
        for key in ("substeps", "air_density"):
            if key in scenario:
                _fail(key, 'needs "model": 4')
        for key in _WIND_KEYS_4:
            if key in scenario.get("wind", {}):
                _fail(f"wind.{key}", 'needs "model": 4')
        for k, fault in enumerate(scenario.get("faults", ())):
            if fault.get("fault") in _FAULTS_4:
                _fail(f"faults[{k}].fault", f'{fault["fault"]} needs "model": 4')
    for name, kind in scenario.get("drone_types", {}).items():
        if not isinstance(kind, dict):
            continue
        path = f"drone_types.{name}"
        for key in (_NOT_ON_4 if four else _TYPE_KEYS_4):
            if key in kind:
                _fail(f"{path}.{key}", 'does not apply to "model": 4' if four
                      else 'needs "model": 4')
        if not four:
            for key in _BATTERY_KEYS_4:
                if key in kind.get("battery", {}):
                    _fail(f"{path}.battery.{key}", 'needs "model": 4')
        if four:
            if kind.get("commands") == "turn":
                _fail(f"{path}.commands", "model 4 has no turn-command drones")
            for key in ("hover_drain", "speed_drain"):
                if key in kind.get("battery", {}):
                    _fail(f"{path}.battery.{key}", 'does not apply to "model": 4')


def _target(value, path):
    if isinstance(value, str):
        _one_of("drone (an id, or a word)", ("all", "any"))(value, path)
    else:
        _positive_or_zero(value, path)


_FAULT = _object(
    fault=_one_of("fault", tuple(FAULT_CODES)),
    drone=_target, at=_positive_or_zero,
    chance_per_s=_positive_or_zero, duration=_positive_or_zero, strength=_number,
    beam=_positive_or_zero)

# --- defense (docs/guide.md): only teams.py reads these, the engine skips them ---

TEAM_ROLES = ("defender", "intruder", "traffic")
_ZONE_KEYS = {"box": ("w", "h"), "disc": ("r",)}


def _positive(value, path):
    _number(value, path)
    if value <= 0:
        _fail(path, f"must be above 0, got {value!r}")


def _zone_id(value, path):
    if isinstance(value, str) and value:
        return
    if isinstance(value, bool) or not isinstance(value, int) or value < 0:
        _fail(path, f"must be text or a whole number >= 0, got {value!r}")


_ZONE = _object(id=_zone_id, shape=_one_of("zone shape", tuple(_ZONE_KEYS)),
                x=_number, y=_number, w=_positive, h=_positive, r=_positive,
                z0=_number, z1=_number)


def _zones(value, path):
    _list(_ZONE)(value, path)
    seen = set()
    for k, zone in enumerate(value):
        where = f"{path}[{k}]"
        shape = zone.get("shape")
        for key in ("id", "shape", "x", "y", *_ZONE_KEYS.get(shape, ())):
            if key not in zone:
                _fail(where, f'needs "{key}"')
        for other, keys in _ZONE_KEYS.items():
            for key in keys:
                if other != shape and key in zone:
                    _fail(_join(where, key), f'does not go with shape "{shape}"')
        if "z1" in zone and zone["z1"] <= zone.get("z0", 0):
            _fail(_join(where, "z1"), "must be above z0")
        if zone["id"] in seen:
            _fail(_join(where, "id"), f"{zone['id']!r} is used twice")
        seen.add(zone["id"])


# Ground posts that detect drones (docs/guide.md), read by sensors_defense.py.
_SENSOR_POST = _object(
    id=_zone_id, type=_one_of("sensor type", ("radar", "camera", "acoustic")),
    x=_number, y=_number, z=_number, bearing=_number, elevation=_number,
    range=_positive, fov=_object(az=_positive, el=_positive),
    angle_noise=_positive_or_zero, range_noise=_positive_or_zero,
    miss_prob=_positive_or_zero, false_alarm_rate=_positive_or_zero,
    occlusion=_flag, detection=_one_of("detection mode", ("flat", "cfar")),
    rcs=_positive, snr_ref=_positive, range_ref=_positive, pfa=_positive)


def _sensor_posts(value, path):
    _list(_SENSOR_POST)(value, path)
    seen = set()
    for k, sensor in enumerate(value):
        where = f"{path}[{k}]"
        for key in ("id", "type", "x", "y", "range"):
            if key not in sensor:
                _fail(where, f'needs "{key}"')
        if sensor["id"] in seen:
            _fail(_join(where, "id"), f"{sensor['id']!r} is used twice")
        seen.add(sensor["id"])


# Tunables for the built-in defender and its tracker (docs/guide.md), read by
# defender.py only. Optional throughout; absent keys take defender.py's defaults.
_DEFENSE = _object(
    classify=_object(approach_angle=_positive_or_zero, min_closing=_positive_or_zero,
                     corridor=_positive_or_zero, threat_persist=_positive_or_zero,
                     engage_range=_positive_or_zero),
    assign=_object(stickiness=_positive_or_zero, battery_floor=_positive_or_zero,
                   patrol_speed=_positive_or_zero),
    tracker=_object(dt=_positive_or_zero, process_noise=_positive_or_zero,
                    angle_noise=_positive_or_zero, range_noise=_positive_or_zero,
                    gate=_positive_or_zero, n_confirm=_positive, m_window=_positive,
                    max_coast=_positive, init_speed_sigma=_positive_or_zero,
                    measurement=_one_of("measurement mode", ("convert", "ekf"))))


# --- bring your own intruder controller (docs/guide.md), read by byo.py ---
# Only the shapes are checked: nothing is imported or opened here.

def _filled_text(value, path):
    if not isinstance(value, str) or not value:
        _fail(path, f"must be text that is not empty, got {value!r}")


def _any_object(value, path):
    if not isinstance(value, dict):
        _fail(path, "must be an object")


_ATTACKER = _object(code=_filled_text, policy=_filled_text, args=_any_object)


def check_attackers(value, path):
    """{"intruder" or a drone id: {"code" or "policy", "args" with "code"}}"""
    _any_object(value, path)
    seen = set()
    for key, item in value.items():
        if _is_comment(key):
            continue
        where = _join(path, key)
        if key != "intruder":
            text = str(key) if type(key) is int else key
            if not isinstance(text, str) or not re.fullmatch(r"0|[1-9][0-9]*", text):
                _fail(where, 'is not a known key (use "intruder" or a drone id)')
            if text in seen:
                _fail(where, "names a drone that is already named")
            seen.add(text)
        _ATTACKER(item, where)
        if ("code" in item) == ("policy" in item):
            _fail(where, 'needs exactly one of "code" and "policy"')
        if "args" in item and "policy" in item:
            _fail(_join(where, "args"), 'does not go with "policy"')


_SCENARIO = _object(
    format=_number,
    name=_scenario_name,
    model=_model,
    # "file" points at a world file (docs/guide.md, worldfile.py): its size and
    # collision geometry fill in what is left out here.
    world=_object(file=_text, width=_positive_or_zero, height=_positive_or_zero,
                  ceiling=_positive_or_zero),
    start_altitude=_positive_or_zero,
    control_hz=_positive_or_zero,
    time_limit=_positive_or_zero,
    substeps=_positive_or_zero,             # this and the next: model 4
    air_density=_positive_or_zero,
    drone_types=_drone_types,
    drones=_list(_object(id=_positive_or_zero, type=_text, x=_number, y=_number,
                         heading=_number, z=_number,
                         team=_one_of("team", TEAM_ROLES))),
    teams=_object(**{role: _object() for role in TEAM_ROLES}),
    zones=_zones,
    capture_radius=_positive,
    intercept=_one_of("intercept mode", ("capture", "kamikaze")),
    sensors=_sensor_posts,
    defense=_DEFENSE,
    attackers=check_attackers,
    mission=_object(
        waypoints=_list(_object(drone=_positive_or_zero, x=_number, y=_number,
                                radius=_positive_or_zero, z=_number)),
        coverage=_object(
            area=_object(x=_number, y=_number, w=_positive_or_zero,
                         h=_positive_or_zero),
            cell=_positive_or_zero, sense_radius=_positive_or_zero)),
    obstacles=_list(_shape),
    collisions=_one_of("collision rule", ("crash", "ignore")),
    wind=_object(steady=_wind, gust_strength=_positive_or_zero,
                 gust_time=_positive_or_zero,
                 zones=_list(_object(shape=_shape, wind=_wind, **_HEIGHTS)),
                 roughness=_positive_or_zero, gust_length=_positive_or_zero,
                 waves=_list(_WAVE)),             # the last three: model 4
    radio_zones=_list(_object(shape=_shape, loss=_positive_or_zero, **_HEIGHTS)),
    ground=_object(x=_number, y=_number, z=_number, range=_positive_or_zero,
                   loss=_positive_or_zero, delay=_positive_or_zero),
    faults=_list(_FAULT),
    end=_object(on_mission_done=_flag),
    # "pass" is a Python word.
    **{"pass": _object(all_waypoints=_flag, max_collisions=_positive_or_zero)},
)


# --- world files (worlds/<name>.json) -------------------------------------------

def _anything(value, path):
    pass


def _whole(value, path):
    if isinstance(value, bool) or not isinstance(value, int) or value < 1:
        _fail(path, f"must be a whole number >= 1, got {value!r}")


def _triple(value, path):
    if not isinstance(value, (list, tuple)) or len(value) != 3:
        _fail(path, f"must be [x, y, z], got {value!r}")
    for k, item in enumerate(value):
        _number(item, f"{path}[{k}]")


_MESH = _object(name=_text, file=_text, transform=_anything,
                vertices=_list(_number), indices=_list(_number), color=_list(_number))

_WORLD_FILE = _object(
    format=_number,
    name=_text,
    size=_object(width=_positive_or_zero, height=_positive_or_zero,
                 ceiling=_positive_or_zero),
    visual=_object(meshes=_list(_MESH)),
    collision=_object(
        prisms=_list(_shape),
        voxels=_object(origin=_triple, cell=_positive_or_zero, nx=_whole, ny=_whole,
                       nz=_whole, bits=_text)),
)
