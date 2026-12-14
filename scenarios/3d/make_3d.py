"""Write the model 3 (3D) scenario files next to this script. Same output every time.

    python scenarios/3d/make_3d.py

crossing-3d is the v1 swarm-crossing (scenarios/swarm-crossing.json) on model 3, its
20 drones spread over 4 altitude layers 3 m apart. wall-hop has one drone and a low
wall to get over. tower-field has tall towers, a floating slab and a low block.
"""

import json
import sys
from pathlib import Path

FOLDER = Path(__file__).resolve().parent
sys.path.insert(0, str(FOLDER.parent))

from make_scenarios import _text      # one drone, waypoint or obstacle per line

LAYERS = (4.0, 7.0, 10.0, 13.0)       # m, 3 m apart
RADIUS = 0.3


def crossing_3d():
    """swarm-crossing on model 3. Drone i flies in layer i % 4, start and goal."""
    base = json.loads((FOLDER.parent / "swarm-crossing.json").read_text(encoding="utf-8"))
    layer = {d["id"]: LAYERS[d["id"] % len(LAYERS)] for d in base["drones"]}
    scenario = {"format": 1, "name": "crossing-3d", "model": 3}
    scenario["tags"] = base["tags"]
    scenario["world"] = {**base["world"], "ceiling": 20}
    for key in ("control_hz", "time_limit", "drone_types"):
        scenario[key] = base[key]
    scenario["drones"] = [{**d, "z": layer[d["id"]]} for d in base["drones"]]
    scenario["mission"] = {"waypoints": [{**w, "z": layer[w["drone"]]}
                                         for w in base["mission"]["waypoints"]]}
    scenario["end"] = base["end"]
    scenario["pass"] = base["pass"]
    return scenario


def _wall_quad(**changes):
    kind = {"commands": "velocity", "radius": RADIUS, "max_speed": 8, "max_accel": 4,
            "response_time": 0.2, "drag": 0.1,
            "sensors": {"position_noise": 0.3, "velocity_noise": 0.1,
                        "heading_noise": 0.02},
            "baro_noise": 0.1, "battery": {"hover_drain": 0.01}}
    kind.update(changes)
    return kind


def wall_hop():
    """A wall 45 m long, from the south edge up to y = 45, 4 m high, across the way
    from the start (5, 20) to the goal (55, 20). Going round is a detour of ~25 m
    past its north end; going over needs a climb to 6 m. The goal is on the ground."""
    return {
        "format": 1, "name": "wall-hop", "model": 3,
        "tags": {"mission": "path", "planning": "online", "world": "static"},
        "world": {"width": 60, "height": 60, "ceiling": 20},
        "control_hz": 50, "time_limit": 60,
        "obstacles": [{"type": "rect", "x": 28, "y": 0, "w": 1.5, "h": 45, "z1": 4}],
        "drone_types": {"quad": _wall_quad()},
        "drones": [{"id": 0, "type": "quad", "x": 5, "y": 20, "z": 2, "heading": 0.0}],
        "mission": {"waypoints": [{"drone": 0, "x": 55, "y": 20, "z": 0, "radius": 1.5}]},
        "end": {"on_mission_done": True},
        "pass": {"all_waypoints": True, "max_collisions": 0},
    }


def tower_field():
    """Tall towers (25 m, the ceiling is 30), a slab 6-8 m up to fly under and a low
    block (3 m) to fly over. Three drones fly straight lines that thread them."""
    towers = [(18, 16), (18, 33), (58, 16), (58, 33), (38, 40), (38, 5), (70, 40)]
    obstacles = [{"type": "rect", "x": x, "y": y, "w": 3, "h": 3, "z1": 25}
                 for x, y in towers]
    obstacles.append({"type": "rect", "x": 30, "y": 20, "w": 14, "h": 10,
                      "z0": 6, "z1": 8})                       # fly under
    obstacles.append({"type": "rect", "x": 46, "y": 6, "w": 8, "h": 8, "z1": 3})  # over
    lanes = ((10, 8.0), (25, 3.0), (45, 15.0))     # (y, z) of the three drones
    return {
        "format": 1, "name": "tower-field", "model": 3,
        "tags": {"mission": "path", "planning": "online", "world": "static"},
        "world": {"width": 80, "height": 50, "ceiling": 30},
        "control_hz": 50, "time_limit": 40,
        "obstacles": obstacles,
        "drone_types": {"quad": _wall_quad(sensors={
            "position_noise": 0.3, "velocity_noise": 0.1, "heading_noise": 0.02,
            "neighbour_range": 10})},
        "drones": [{"id": i, "type": "quad", "x": 5, "y": y, "z": z, "heading": 0.0}
                   for i, (y, z) in enumerate(lanes)],
        "mission": {"waypoints": [{"drone": i, "x": 75, "y": y, "z": z, "radius": 1.5}
                                  for i, (y, z) in enumerate(lanes)]},
        "end": {"on_mission_done": True},
        "pass": {"all_waypoints": True, "max_collisions": 0},
    }


SCENARIOS = (crossing_3d, wall_hop, tower_field)


def write(folder=FOLDER):
    paths = []
    for make in SCENARIOS:
        scenario = make()
        path = Path(folder) / f"{scenario['name']}.json"
        path.write_text(_text(scenario), encoding="utf-8", newline="\n")
        paths.append(path)
    return paths


if __name__ == "__main__":
    for written in write():
        print(written)
