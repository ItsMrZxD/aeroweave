"""Write rrt-forest.json next to this script. Same output every time.

    python scenarios/make_rrt_forest.py

A dense field of rectangles and polygons: 3 drones, far waypoints, no straight
way through. For examples/rrt.py (offline path planning in a static world).
"""

import json
import math
import random
from pathlib import Path

FOLDER = Path(__file__).resolve().parent

WIDTH, HEIGHT = 80, 60
OBSTACLES = 52
GAP = 2.6          # m between obstacle bounding boxes: always room to pass
KEEP_FREE = 3.0    # m around every start and waypoint
WAYPOINT_RADIUS = 1.5
# Per drone: start, then its waypoints. Each stays mostly in its own band, so
# the test is about the obstacles, not about drones meeting each other.
ROUTES = (
    ((4, 10), (40, 6), (76, 14), (52, 8)),
    ((4, 30), (38, 34), (76, 28), (54, 32)),
    ((4, 50), (42, 54), (76, 46), (50, 52)),
)


def _shape(rng):
    """(obstacle, bounding box) of a random rectangle or convex polygon."""
    cx, cy = rng.uniform(0, WIDTH), rng.uniform(0, HEIGHT)
    if rng.random() < 0.5:
        w, h = round(rng.uniform(2, 6), 1), round(rng.uniform(2, 6), 1)
        x = round(min(max(cx - w / 2, 0), WIDTH - w), 1)
        y = round(min(max(cy - h / 2, 0), HEIGHT - h), 1)
        return {"type": "rect", "x": x, "y": y, "w": w, "h": h}, (x, y, x + w, y + h)
    # Corners on a circle, in angle order: always convex and never self-crossing.
    corners = rng.randint(3, 6)
    radius = rng.uniform(1.8, 3.8)
    turn = rng.uniform(0, math.tau)
    points = []
    for k in range(corners):
        angle = turn + math.tau * (k + rng.uniform(-0.2, 0.2)) / corners
        points.append([round(min(max(cx + radius * math.cos(angle), 0), WIDTH), 1),
                       round(min(max(cy + radius * math.sin(angle), 0), HEIGHT), 1)])
    xs, ys = [p[0] for p in points], [p[1] for p in points]
    return {"type": "polygon", "points": points}, (min(xs), min(ys), max(xs), max(ys))


def _apart(a, b, gap):
    return a[0] - b[2] >= gap or b[0] - a[2] >= gap or a[1] - b[3] >= gap or b[1] - a[3] >= gap


def rrt_forest():
    rng = random.Random(5005)
    keep = [(x, y, x, y) for route in ROUTES for x, y in route]
    obstacles, boxes = [], []
    for _ in range(100000):
        if len(obstacles) == OBSTACLES:
            break
        obstacle, box = _shape(rng)
        if box[2] - box[0] < 1 or box[3] - box[1] < 1:
            continue          # squashed flat against the world edge
        if (all(_apart(box, other, GAP) for other in boxes)
                and all(_apart(box, place, KEEP_FREE) for place in keep)):
            obstacles.append(obstacle)
            boxes.append(box)
    return {
        "format": 1, "name": "rrt-forest",
        "tags": {"mission": "path", "planning": "offline", "world": "static"},
        "world": {"width": WIDTH, "height": HEIGHT},
        "control_hz": 50, "time_limit": 120,
        "drone_types": {"quad": {
            "commands": "velocity", "radius": 0.3, "max_speed": 5, "max_accel": 8,
            "response_time": 0.2, "drag": 0.1,
            "sensors": {"position_noise": 0.15, "velocity_noise": 0.05,
                        "heading_noise": 0.02}}},
        "drones": [{"id": i, "type": "quad", "x": route[0][0], "y": route[0][1],
                    "heading": 0.0} for i, route in enumerate(ROUTES)],
        "obstacles": obstacles,
        "mission": {"waypoints": [
            {"drone": i, "x": x, "y": y, "radius": WAYPOINT_RADIUS}
            for i, route in enumerate(ROUTES) for x, y in route[1:]]},
        "end": {"on_mission_done": True},
        "pass": {"all_waypoints": True, "max_collisions": 0},
    }


def _text(scenario):
    """JSON with each drone, waypoint and obstacle on its own line."""
    def listing(items, indent):
        inner = ",\n".join(f"{indent}  {json.dumps(item)}" for item in items)
        return f"[\n{inner}\n{indent}]"

    parts = []
    for key, value in scenario.items():
        if key in ("drones", "obstacles"):
            body = listing(value, "  ")
        elif key == "mission":
            body = f'{{\n    "waypoints": {listing(value["waypoints"], "    ")}\n  }}'
        else:
            body = json.dumps(value)
        parts.append(f"  {json.dumps(key)}: {body}")
    return "{\n" + ",\n".join(parts) + "\n}\n"


def write(folder=FOLDER):
    scenario = rrt_forest()
    path = Path(folder) / f"{scenario['name']}.json"
    path.write_text(_text(scenario), encoding="utf-8", newline="\n")
    return path


if __name__ == "__main__":
    path = write()
    print(f"wrote {path} ({len(rrt_forest()['obstacles'])} obstacles)")
