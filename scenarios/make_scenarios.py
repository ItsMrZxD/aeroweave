"""Write the scenario files next to this script, and the benchmark set in
benchmark/. Same output every time.

    python scenarios/make_scenarios.py

The benchmark bench-1 is frozen: once benchmark/bench-1.json exists, this script
refuses to write anything that would change it. Changes need a bench-2.
"""

import hashlib
import json
import math
import random
from pathlib import Path

FOLDER = Path(__file__).resolve().parent


def _quad(**changes):
    kind = {"commands": "velocity", "radius": 0.3, "max_speed": 8, "max_accel": 4,
            "response_time": 0.2, "drag": 0.1,
            "sensors": {"position_noise": 0.5, "velocity_noise": 0.1,
                        "heading_noise": 0.02}}
    sensors = changes.pop("sensors", {})
    kind.update(changes)
    kind["sensors"].update(sensors)
    return kind


def _tags(mission, planning, world):
    """What a scenario tests, for the experiment reports. The engine ignores it."""
    return {"mission": mission, "planning": planning, "world": world}


def _drone(i, kind, x, y, heading=0.0):
    return {"id": i, "type": kind, "x": round(x, 2), "y": round(y, 2),
            "heading": round(heading, 3)}


def _waypoint(i, x, y, radius):
    return {"drone": i, "x": round(x, 2), "y": round(y, 2), "radius": radius}


def swarm_crossing():
    """Two blocks of 10 drones swap sides, every path through the middle."""
    rng = random.Random(1001)
    width, height = 60, 40
    drones, waypoints = [], []
    for k in range(10):
        # Block on the left: 2 columns of 5. The right block is its point mirror
        # with its own jitter, so nothing is perfectly symmetric.
        column, row = k // 5, k % 5
        for side in (0, 1):
            i = k + 10 * side
            x = 6 + 4 * column + rng.uniform(-0.5, 0.5)
            y = 8 + 6 * row + rng.uniform(-0.8, 0.8)
            if side:
                x, y = width - x, height - y
            drones.append(_drone(i, "quad", x, y, math.pi if side else 0.0))
            # Goal: the mirrored place on the other side.
            waypoints.append(_waypoint(i, width - x + rng.uniform(-0.3, 0.3),
                                       height - y + rng.uniform(-0.3, 0.3), 1.5))
    drones.sort(key=lambda d: d["id"])
    waypoints.sort(key=lambda w: w["drone"])
    return {
        "format": 1, "name": "swarm-crossing",
        "tags": _tags("path", "online", "dynamic"),
        "world": {"width": width, "height": height},
        "control_hz": 50, "time_limit": 40,
        "drone_types": {"quad": _quad(max_speed=4, max_accel=8,
                                      sensors={"neighbour_range": 8})},
        "drones": drones,
        "mission": {"waypoints": waypoints},
        "end": {"on_mission_done": True},
        "pass": {"all_waypoints": True, "max_collisions": 0},
    }


def flock_20():
    """20 drones scattered in one corner fly to one shared goal area."""
    rng = random.Random(2002)
    places = []
    while len(places) < 20:
        x, y = rng.uniform(4, 30), rng.uniform(4, 30)
        if all(math.hypot(x - a, y - b) >= 2.5 for a, b in places):
            places.append((x, y))
    kind = _quad(max_speed=6, max_accel=6, sensors={"neighbour_range": 10})
    kind["radio"] = {"range": 20}
    return {
        "format": 1, "name": "flock-20",
        "tags": _tags("distribution", "online", "dynamic"),
        "world": {"width": 100, "height": 100},
        "control_hz": 50, "time_limit": 60,
        "drone_types": {"quad": kind},
        "drones": [_drone(i, "quad", x, y) for i, (x, y) in enumerate(places)],
        "mission": {"waypoints": [_waypoint(i, 75, 75, 6.0) for i in range(20)]},
        "end": {"on_mission_done": True},
        "pass": {"all_waypoints": True, "max_collisions": 0},
    }


def formation_turn_6():
    """6 fixed-wing style drones that should end up flying as one group."""
    rng = random.Random(3003)
    # The world is big because the group flies on for 60 s at 5 m/s.
    size = 800
    places = []
    while len(places) < 6:
        x = size / 2 + rng.uniform(-15, 15)
        y = size / 2 + rng.uniform(-15, 15)
        if all(math.hypot(x - a, y - b) >= 8 for a, b in places):
            places.append((x, y))
    return {
        "format": 1, "name": "formation-turn-6",
        "tags": _tags("formation", "online", "dynamic"),
        "world": {"width": size, "height": size},
        "control_hz": 50, "time_limit": 60,
        "drone_types": {"wing": {
            "commands": "turn", "radius": 0.5, "min_speed": 4, "max_speed": 6,
            "max_accel": 4, "response_time": 0.5, "max_turn_rate": 1.0,
            "sensors": {"position_noise": 0.5, "velocity_noise": 0.1,
                        "heading_noise": 0.02, "neighbour_range": 30}}},
        "drones": [_drone(i, "wing", x, y, rng.uniform(-1.0, 1.0))
                   for i, (x, y) in enumerate(places)],
        "mission": {"waypoints": []},
        "collisions": "crash",
        "pass": {"all_waypoints": True, "max_collisions": 0},
    }


def obstacle_slalom():
    """One drone weaves between obstacles; straight legs between waypoints are clear."""
    return {
        "format": 1, "name": "obstacle-slalom",
        "tags": _tags("path", "offline", "static"),
        "world": {"width": 80, "height": 50},
        "control_hz": 50, "time_limit": 60,
        "drone_types": {"quad": _quad(max_speed=6, max_accel=6)},
        "drones": [_drone(0, "quad", 6, 10)],
        "obstacles": [
            {"type": "rect", "x": 23, "y": 0, "w": 6, "h": 26},
            {"type": "rect", "x": 4, "y": 28, "w": 8, "h": 6},
            {"type": "rect", "x": 62, "y": 8, "w": 10, "h": 8},
            # An L shape (not convex) hanging from the top edge.
            {"type": "polygon", "points": [[40, 24], [52, 24], [52, 50], [46, 50],
                                           [46, 30], [40, 30]]},
        ],
        "mission": {"waypoints": [
            _waypoint(0, 26, 38, 3.0),
            _waypoint(0, 46, 10, 3.0),
            _waypoint(0, 72, 36, 3.0),
        ]},
        "end": {"on_mission_done": True},
        "pass": {"all_waypoints": True, "max_collisions": 0},
    }


def _rect(x, y, w, h):
    return {"type": "rect", "x": x, "y": y, "w": w, "h": h}


def windy_crossing():
    """swarm-crossing in wind, with a GPS that drifts."""
    scenario = swarm_crossing()
    scenario["name"] = "windy-crossing"
    scenario["drone_types"]["quad"]["sensors"]["position_drift"] = 0.5
    scenario["wind"] = {"steady": [3, -1], "gust_strength": 1.5, "gust_time": 4.0}
    return scenario


def faults_flock():
    """flock-20 on batteries, with GPS dropouts, bad radio and one drone failing."""
    scenario = flock_20()
    scenario["name"] = "faults-flock"
    scenario["drone_types"]["quad"]["battery"] = {"hover_drain": 0.004,
                                                  "speed_drain": 0.0002}
    scenario["faults"] = [
        {"chance_per_s": 0.02, "drone": "all", "fault": "gps_dropout", "duration": 2.0},
        {"at": 8.0, "drone": "all", "fault": "radio_loss", "strength": 0.5,
         "duration": 10.0},
        {"at": 12.0, "drone": "any", "fault": "drone_failure"},
    ]
    # The failed drone can no longer reach the goal.
    scenario["pass"] = {"all_waypoints": False, "max_collisions": 0}
    return scenario


def coverage_8():
    """8 drones start in a corner and have to see a whole area; part of it is jammed."""
    kind = _quad(max_speed=3, max_accel=4, sensors={"neighbour_range": 15})
    kind["radio"] = {"range": 25}
    starts = [(x, y) for y in (7, 10) for x in (7, 10, 13, 16)]
    return {
        "format": 1, "name": "coverage-8",
        "tags": _tags("coverage", "online", "dynamic"),
        "world": {"width": 42, "height": 36},
        "control_hz": 50, "time_limit": 60,
        "drone_types": {"quad": kind},
        "drones": [_drone(i, "quad", x, y) for i, (x, y) in enumerate(starts)],
        "mission": {"waypoints": [],
                    "coverage": {"area": {"x": 5, "y": 5, "w": 32, "h": 26},
                                 "cell": 2.0, "sense_radius": 5.0}},
        "radio_zones": [{"shape": _rect(24, 18, 13, 13), "loss": 0.8}],
        "pass": {"all_waypoints": True, "max_collisions": 0},
    }


def ground_fleet():
    """6 drones fly out from a ground station; every other one is sent beyond its range."""
    kind = _quad(max_speed=5, max_accel=5)
    drones, waypoints = [], []
    for i in range(6):
        # Each drone flies outward along its own ray, so paths never cross.
        angle = math.radians(10 + 14 * i)
        far = 95 if i % 2 else 45
        drones.append(_drone(i, "quad", 14 * math.cos(angle), 14 * math.sin(angle),
                             angle))
        waypoints.append(_waypoint(i, far * math.cos(angle), far * math.sin(angle), 3.0))
        if i % 2:      # and back again, which a drone out of range never hears
            waypoints.append(_waypoint(i, 30 * math.cos(angle), 30 * math.sin(angle), 3.0))
    return {
        "format": 1, "name": "ground-fleet",
        "tags": _tags("path", "online", "static"),
        "world": {"width": 120, "height": 120},
        "control_hz": 50, "time_limit": 45,
        "drone_types": {"quad": kind},
        "drones": drones,
        "mission": {"waypoints": waypoints},
        "ground": {"x": 0, "y": 0, "range": 70, "loss": 0.05, "delay": 0.1},
        "pass": {"all_waypoints": True, "max_collisions": 0},
    }


def range_maze():
    """One drone with a range finder, two goals behind walls."""
    kind = _quad(max_speed=2, max_accel=4,
                 sensors={"position_noise": 0.1, "velocity_noise": 0.05,
                          "heading_noise": 0.01,
                          "range": {"beams": 16, "fov": 6.2832, "max_range": 20,
                                    "noise": 0.05, "p_short": 0.02, "p_max": 0.02,
                                    "p_rand": 0.01}})
    return {
        "format": 1, "name": "range-maze",
        "tags": _tags("path", "online", "static"),
        "world": {"width": 60, "height": 40},
        "control_hz": 20, "time_limit": 120,
        "drone_types": {"quad": kind},
        "drones": [_drone(0, "quad", 6, 8)],
        "obstacles": [
            _rect(18, 0, 3, 28),      # wall from the bottom: pass above it
            _rect(38, 12, 3, 28),     # wall from the top: pass below it
            _rect(7, 20, 5, 4),
            _rect(48, 16, 5, 5),
        ],
        "mission": {"waypoints": [
            _waypoint(0, 29, 32, 2.0),
            _waypoint(0, 53, 7, 2.0),
        ]},
        "end": {"on_mission_done": True},
        "pass": {"all_waypoints": True, "max_collisions": 0},
    }


SCENARIOS = (swarm_crossing, flock_20, formation_turn_6, obstacle_slalom,
             windy_crossing, faults_flock, coverage_8, ground_fleet, range_maze)


# --- bench-1 ------------------------------------------------------------------
# Frozen. These builders reuse the scenarios above: a change there that reaches a
# benchmark file is refused by write_benchmark.

BENCH_SEEDS = list(range(1, 21))
BENCH_MODEL = 1          # the engine model it was frozen with
# By whether the scenario has obstacles (a maze for a range finder is made of them).
BENCH_OBSTACLES = ("b06-corridor.json", "b07-slalom.json", "b08-maze-range.json")


def _renamed(scenario, name, **changes):
    scenario = {"format": scenario.pop("format"), "name": name,
                "tags": scenario.pop("tags"),
                **{k: v for k, v in scenario.items() if k != "name"}}
    scenario.update(changes)
    return scenario


def b01_crossing():
    return _renamed(swarm_crossing(), "b01-crossing-20")


def b02_crossing_windy():
    scenario = _renamed(swarm_crossing(), "b02-crossing-windy")
    scenario["drone_types"]["quad"]["sensors"]["position_drift"] = 0.5
    scenario["wind"] = {"steady": [3, -1], "gust_strength": 1.5, "gust_time": 4.0}
    return scenario


def b03_crossing_faults():
    scenario = _renamed(swarm_crossing(), "b03-crossing-faults")
    kind = scenario["drone_types"]["quad"]
    kind["sensors"]["neighbour_miss"] = 0.3
    kind["radio"] = {"range": 20, "loss": 0.3}
    scenario["faults"] = [
        {"chance_per_s": 0.02, "drone": "all", "fault": "gps_dropout", "duration": 2.0},
        {"at": 5.0, "drone": "all", "fault": "radio_loss", "strength": 0.7,
         "duration": 10.0},
        {"at": 6.0, "drone": "any", "fault": "drone_failure"},
    ]
    # The failed drone cannot reach its goal.
    scenario["pass"] = {"all_waypoints": False, "max_collisions": 0}
    return scenario


def _four_way(name, columns, rows, spacing, size, time_limit, seed):
    """A block of drones on each of four sides; every path goes through the centre."""
    rng = random.Random(seed)
    base = swarm_crossing()
    first = size / 2 - spacing * (rows - 1) / 2
    drones, waypoints = [], []
    for side in range(4):
        angle = side * math.pi / 2
        # Whole numbers, so the turned blocks are exact.
        cos, sin = round(math.cos(angle)), round(math.sin(angle))
        for k in range(columns * rows):
            i = side * columns * rows + k
            # The left side's place, turned about the centre to this side.
            dx = 6 + spacing * (k // rows) + rng.uniform(-0.5, 0.5) - size / 2
            dy = first + spacing * (k % rows) + rng.uniform(-0.5, 0.5) - size / 2
            x = size / 2 + cos * dx - sin * dy
            y = size / 2 + sin * dx + cos * dy
            drones.append(_drone(i, "quad", x, y, math.remainder(angle, math.tau)))
            waypoints.append(_waypoint(i, size - x + rng.uniform(-0.3, 0.3),
                                       size - y + rng.uniform(-0.3, 0.3), 1.5))
    return {
        "format": 1, "name": name, "tags": _tags("path", "online", "dynamic"),
        "world": {"width": size, "height": size},
        "control_hz": 50, "time_limit": time_limit,
        "drone_types": base["drone_types"],
        "drones": drones,
        "mission": {"waypoints": waypoints},
        "end": {"on_mission_done": True},
        "pass": {"all_waypoints": True, "max_collisions": 0},
    }


def b04_four_way():
    return _four_way("b04-four-way-40", 2, 5, 5, 60, 60, 4004)


def b05_crossing_100():
    return _four_way("b05-crossing-100", 5, 5, 4, 80, 60, 5005)


def b06_corridor():
    """Two groups of 8 swap sides through one gap in a wall."""
    rng = random.Random(6006)
    width, height = 60, 40
    drones, waypoints = [], []
    for k in range(8):
        column, row = k // 4, k % 4
        for side in (0, 1):
            i = k + 8 * side
            x = 6 + 4 * column + rng.uniform(-0.5, 0.5)
            y = 14 + 4 * row + rng.uniform(-0.5, 0.5)
            if side:
                x, y = width - x, height - y
            drones.append(_drone(i, "quad", x, y, math.pi if side else 0.0))
            waypoints.append(_waypoint(i, width - x + rng.uniform(-0.3, 0.3),
                                       height - y + rng.uniform(-0.3, 0.3), 1.5))
    drones.sort(key=lambda d: d["id"])
    waypoints.sort(key=lambda w: w["drone"])
    return {
        "format": 1, "name": "b06-corridor", "tags": _tags("path", "online", "dynamic"),
        "world": {"width": width, "height": height},
        "control_hz": 50, "time_limit": 60,
        "drone_types": swarm_crossing()["drone_types"],
        "drones": drones,
        # A wall across the middle with a 6 m gap.
        "obstacles": [_rect(28, 0, 4, 17), _rect(28, 23, 4, 17)],
        "mission": {"waypoints": waypoints},
        "end": {"on_mission_done": True},
        "pass": {"all_waypoints": True, "max_collisions": 0},
    }


def b07_slalom():
    return _renamed(obstacle_slalom(), "b07-slalom")


def b08_maze_range():
    return _renamed(range_maze(), "b08-maze-range")


def b09_flock_goal():
    return _renamed(flock_20(), "b09-flock-goal-20")


def b10_coverage():
    return _renamed(coverage_8(), "b10-coverage-8")


def b11_ground_fleet():
    return _renamed(ground_fleet(), "b11-ground-fleet")


BENCHMARK = (
    (b01_crossing, "2 x 10 drones crossing: avoiding each other"),
    (b02_crossing_windy, "the crossing in steady wind and gusts, with GPS drift"),
    (b03_crossing_faults, "the crossing with GPS dropouts, missed neighbours, radio "
                          "loss and one drone failure"),
    (b04_four_way, "4 x 10 drones crossing through the centre"),
    (b05_crossing_100, "4 x 25 drones crossing: scale"),
    (b06_corridor, "2 x 8 drones through a narrow gap: obstacles and other drones"),
    (b07_slalom, "one drone, obstacles, 3 waypoints"),
    (b08_maze_range, "one drone with a range finder in a maze"),
    (b09_flock_goal, "20 drones to one shared goal area"),
    (b10_coverage, "area coverage with a jamming zone"),
    (b11_ground_fleet, "a fleet on the ground link, part of the area out of range"),
)


def _text(scenario):
    """JSON with each drone, waypoint and obstacle on its own line."""
    def one(value):
        return json.dumps(value)

    def listing(items, indent):
        if not items:
            return "[]"
        inner = ",\n".join(f"{indent}  {one(item)}" for item in items)
        return f"[\n{inner}\n{indent}]"

    parts = []
    for key, value in scenario.items():
        if key in ("drones", "obstacles", "faults", "radio_zones"):
            body = listing(value, "  ")
        elif key == "mission":
            inner = [f'"waypoints": {listing(value["waypoints"], "    ")}']
            inner += [f"{one(k)}: {one(v)}" for k, v in value.items() if k != "waypoints"]
            body = "{\n    " + ",\n    ".join(inner) + "\n  }"
        elif key == "drone_types":
            body = json.dumps(value, indent=2).replace("\n", "\n  ")
        else:
            body = one(value)
        parts.append(f"  {one(key)}: {body}")
    return "{\n" + ",\n".join(parts) + "\n}\n"


def write(folder=FOLDER):
    paths = []
    for make in SCENARIOS:
        scenario = make()
        path = Path(folder) / f"{scenario['name']}.json"
        path.write_text(_text(scenario), encoding="utf-8", newline="\n")
        paths.append(path)
    return paths


def write_benchmark(folder=FOLDER / "benchmark"):
    """Write bench-1. Refuses (ValueError) to change an existing bench-1."""
    folder = Path(folder)
    files, entries, hashes = {}, [], {}
    for make, focus in BENCHMARK:
        scenario = make()
        file = f"{scenario['name']}.json"
        files[file] = _text(scenario)
        entries.append({"file": file, "tags": scenario["tags"], "focus": focus})
        hashes[file] = hashlib.sha256(files[file].encode()).hexdigest()

    index = folder / "bench-1.json"
    if index.exists():
        old = json.loads(index.read_text(encoding="utf-8"))
        changed = sorted(f for f in set(old["hashes"]) | set(hashes)
                         if old["hashes"].get(f) != hashes.get(f))
        if changed or old["seeds"] != BENCH_SEEDS:
            raise ValueError("bench-1 is frozen, but this script would change "
                             f"{', '.join(changed) or 'its seeds'}. Make a bench-2.")

    tiers = {"open-air": [f for f in hashes if f not in BENCH_OBSTACLES],
             "obstacles": list(BENCH_OBSTACLES)}
    groups = ",\n".join(f"    {json.dumps(t)}: {json.dumps(f)}" for t, f in tiers.items())
    lines = ",\n".join(f"    {json.dumps(entry)}" for entry in entries)
    sums = ",\n".join(f"    {json.dumps(f)}: {json.dumps(h)}" for f, h in hashes.items())
    files["bench-1.json"] = (
        '{\n  "name": "bench-1",\n'
        f'  "model": {BENCH_MODEL},\n'
        f'  "seeds": {json.dumps(BENCH_SEEDS)},\n'
        f'  "scenarios": [\n{lines}\n  ],\n'
        f'  "tiers": {{\n{groups}\n  }},\n'
        f'  "hashes": {{\n{sums}\n  }}\n}}\n')

    folder.mkdir(parents=True, exist_ok=True)
    paths = []
    for file, text in files.items():
        path = folder / file
        path.write_text(text, encoding="utf-8", newline="\n")
        paths.append(path)
    return paths


if __name__ == "__main__":
    for written in write() + write_benchmark():
        print(written)
