"""The crossing: drone bodies, layouts and the scenario made from a seed.

Everything random here comes from random.Random seeded with the seed alone, so
every arm (no rule or any rule) gets the same starts, kinds, noise and wind.
The exam-only kind and layouts are refused outside the exam stage.
"""

import math
import random
from typing import NamedTuple

STAGES = ("calibrate", "screen", "confirm", "exam")
DISCOVERY_KINDS = ("straight", "orca", "stopper")
EXAM_ONLY_KINDS = ("pusher",)
EXAM_KINDS = DISCOVERY_KINDS + EXAM_ONLY_KINDS
DISCOVERY_LAYOUT = "four-90"
EXAM_LAYOUTS = ("three-120", "two-60")
# Where each stream starts, degrees round the centre.
STREAMS = {"four-90": (0, 90, 180, 270), "three-120": (0, 120, 240), "two-60": (0, 60)}
DRONES = {"four-90": 12, "three-120": 14, "two-60": 14}

SEEDS = {"calibrate": range(1, 41), "screen": range(1001, 1021),
         "confirm": range(2001, 2061), "exam": range(9001, 9201)}

SIZE = 220.0            # m, square world; the farthest start is 96 m from the centre
CENTRE = SIZE / 2
CEILING = 60.0          # m, far above the traffic so that climbing is free
CRUISE_HEIGHT = 20.0    # m, middle of the start height band
MIN_GAP = 4.0           # m between any two starts
GOAL_RADIUS = 2.0       # m, reached on level distance only
TIME_LIMIT = 90.0       # s; the slowest body needs about 33 s for the longest trip
BATTERY_DRAIN = 1e-4    # per s; only there so that an arrived drone can be landed

# Each body with the reason for it. All are small civil multicopters.
BODIES = {
    # A mid-size camera drone, the ordinary case.
    "straight": {"radius": 0.3, "max_speed": 8.0, "max_accel": 5.0, "response_time": 0.25,
                 "thrust_ratio": 2.0, "max_tilt": 0.6, "mass": 1.5,
                 "motor_tau_up": 0.04, "motor_tau_down": 0.07, "tilt_tau": 0.12},
    # A small light quad: quick to tilt and to change speed.
    "orca": {"radius": 0.2, "max_speed": 10.0, "max_accel": 8.0, "response_time": 0.15,
             "thrust_ratio": 2.8, "max_tilt": 0.8, "mass": 0.6,
             "motor_tau_up": 0.02, "motor_tau_down": 0.04, "tilt_tau": 0.06},
    # A loaded delivery or spraying drone: big, weak for its weight, slow to respond.
    "stopper": {"radius": 0.5, "max_speed": 6.0, "max_accel": 3.0, "response_time": 0.5,
                "thrust_ratio": 1.6, "max_tilt": 0.45, "mass": 6.0,
                "motor_tau_up": 0.08, "motor_tau_down": 0.12, "tilt_tau": 0.25},
    # A heavy long-range drone: fast, but its weight makes it change speed late.
    "pusher": {"radius": 0.45, "max_speed": 14.0, "max_accel": 4.0, "response_time": 0.35,
               "thrust_ratio": 1.8, "max_tilt": 0.7, "mass": 4.0,
               "motor_tau_up": 0.06, "motor_tau_down": 0.1, "tilt_tau": 0.18},
}
SENSORS = {"position_noise": 0.3, "velocity_noise": 0.1, "heading_noise": 0.02,
           "neighbour_range": 25.0, "neighbour_noise": 0.3}
WIND = {"gust_strength": 0.5, "gust_time": 4.0}


class Tightness(NamedTuple):
    """How crowded the crossing is. Every level stays inside the ranges of the
    spec (40 to 90 m out, up to 6 m off axis, 18 to 22 m high)."""

    lateral: float      # m, largest distance off the stream's axis
    height: float       # m, half width of the height band round 20 m
    near: float         # m, closest start to the centre
    far: float          # m, farthest start


# Loosest first. Level 0 is the full ranges of the spec. Calibration picks one;
# a tighter level narrows where drones start, so that more of them reach the
# centre at the same height and time. Each stays long enough for the exam's
# seven drones to a stream.
LADDER = (
    Tightness(6.0, 2.0, 40.0, 90.0),
    Tightness(4.0, 1.5, 40.0, 85.0),
    Tightness(3.0, 1.0, 40.0, 80.0),
    Tightness(2.0, 0.75, 40.0, 78.0),
)


class ExamOnly(RuntimeError):
    """Something from the exam was asked for outside the exam."""


class World(NamedTuple):
    scenario: dict
    kinds: tuple        # kind of drone i, by id
    layout: str
    seed: int


def check_allowed(stage, layout, kinds, seed, final=False):
    """Raise ExamOnly if this flight must not happen at this stage."""
    if stage not in STAGES:
        raise ValueError(f"unknown stage {stage!r}")
    if stage != "exam":
        if layout in EXAM_LAYOUTS:
            raise ExamOnly(f"layout {layout} is for the exam only, not {stage}")
        held_back = sorted(set(kinds) & set(EXAM_ONLY_KINDS))
        if held_back:
            raise ExamOnly(f"{held_back[0]} is for the exam only, not {stage}")
    elif seed in SEEDS["exam"] and not final:
        raise ExamOnly(f"seed {seed} is an exam seed; only exam --final may fly it")


def layout_of(seed, stage):
    """Discovery always flies four streams. The exam alternates by seed, so each
    of its two layouts gets exactly half of a run of seeds."""
    if stage != "exam":
        return DISCOVERY_LAYOUT
    return EXAM_LAYOUTS[0] if seed % 2 else EXAM_LAYOUTS[1]


def _dealt(rng, items, count):
    """Round robin, then shuffled: every item occurs, as evenly as it can."""
    dealt = [items[i % len(items)] for i in range(count)]
    rng.shuffle(dealt)
    return dealt


def _starts(rng, angles, tight):
    """[(x, y, z)] at least MIN_GAP apart, one per entry of angles."""
    for _ in range(100):                     # start over if a stream fills up badly
        placed = []
        for angle in angles:
            a = math.radians(angle)
            for _ in range(200):
                out = rng.uniform(tight.near, tight.far)
                off = rng.uniform(-tight.lateral, tight.lateral)
                point = (round(CENTRE + out * math.cos(a) - off * math.sin(a), 3),
                         round(CENTRE + out * math.sin(a) + off * math.cos(a), 3),
                         round(CRUISE_HEIGHT + rng.uniform(-tight.height, tight.height), 3))
                if all(math.dist(point, other) >= MIN_GAP for other in placed):
                    placed.append(point)
                    break
            else:
                break                        # no room for this one
        if len(placed) == len(angles):
            return placed
    raise RuntimeError(f"no room for the starts with {tight}")


def drone_type(kind):
    return {**BODIES[kind], "sensors": dict(SENSORS),
            "battery": {"hover_drain": BATTERY_DRAIN}}


def make_world(seed, tightness, stage, final=False):
    """The crossing of one seed. tightness: a Tightness (or its four numbers)."""
    tight = Tightness(*tightness)
    layout = layout_of(seed, stage)
    pool = EXAM_KINDS if stage == "exam" else DISCOVERY_KINDS
    count = DRONES[layout]
    rng = random.Random(f"aeroweave-rules/{layout}/{seed}")
    kinds = _dealt(rng, pool, count)
    check_allowed(stage, layout, kinds, seed, final)
    angles = _dealt(rng, STREAMS[layout], count)
    drones, waypoints = [], []
    for i, (x, y, z) in enumerate(_starts(rng, angles, tight)):
        gx, gy = round(SIZE - x, 3), round(SIZE - y, 3)      # mirrored through the centre
        drones.append({"id": i, "type": kinds[i], "x": x, "y": y, "z": z,
                       "heading": round(math.atan2(gy - y, gx - x), 4)})
        waypoints.append({"drone": i, "x": gx, "y": gy, "radius": GOAL_RADIUS})
    scenario = {
        "format": 1, "name": "rules-crossing", "model": 3,
        "world": {"width": SIZE, "height": SIZE, "ceiling": CEILING},
        "control_hz": 50, "time_limit": TIME_LIMIT, "collisions": "crash",
        "wind": dict(WIND),
        "drone_types": {kind: drone_type(kind) for kind in pool},
        "drones": drones,
        "mission": {"waypoints": waypoints},
        "end": {"on_mission_done": True},
    }
    return World(scenario, tuple(kinds), layout, seed)
