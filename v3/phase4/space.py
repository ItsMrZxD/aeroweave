"""Geometry of the stage A shield: walls, spaces and the book.

A space is a list of capsules (ax, ay, bx, by, r): all points within r of the segment
a-b. A disc is a capsule with a = b. The radius is where a drone's centre can be; the
body is added by the tests. All tests are strict: "free" means more room than needed.

Walls are the four sides of a fence and convex polygons. Book holds one space per
drone. Book.blocked is the only question the shield asks before it takes a new plan.
"""

import math

FAR = math.inf


def point_segment(px, py, ax, ay, bx, by):
    """(distance, closest point x, y) from a point to the segment a-b."""
    dx, dy = bx - ax, by - ay
    long2 = dx * dx + dy * dy
    s = ((px - ax) * dx + (py - ay) * dy) / long2 if long2 > 0.0 else 0.0
    s = 0.0 if s < 0.0 else 1.0 if s > 1.0 else s
    qx, qy = ax + s * dx, ay + s * dy
    return math.hypot(px - qx, py - qy), qx, qy


def cross(ax, ay, bx, by, px, py):
    return (bx - ax) * (py - ay) - (by - ay) * (px - ax)


def segments(ax, ay, bx, by, cx, cy, dx, dy):
    """(distance, point on a-b, point on c-d) between two segments."""
    s, t = cross(ax, ay, bx, by, cx, cy), cross(ax, ay, bx, by, dx, dy)
    u, v = cross(cx, cy, dx, dy, ax, ay), cross(cx, cy, dx, dy, bx, by)
    if s * t < 0.0 and u * v < 0.0:            # they cross
        k = u / (u - v)
        at = (ax + k * (bx - ax), ay + k * (by - ay))
        return 0.0, at, at
    best = None
    for p, a, b, mine in (((ax, ay), (cx, cy), (dx, dy), True),
                          ((bx, by), (cx, cy), (dx, dy), True),
                          ((cx, cy), (ax, ay), (bx, by), False),
                          ((dx, dy), (ax, ay), (bx, by), False)):
        far, qx, qy = point_segment(p[0], p[1], a[0], a[1], b[0], b[1])
        if best is None or far < best[0]:
            best = (far, p, (qx, qy)) if mine else (far, (qx, qy), p)
    return best


def towards(a, b, fallback=(1.0, 0.0)):
    """The unit vector from a to b."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    long = math.hypot(dx, dy)
    return (dx / long, dy / long) if long > 0.0 else fallback


class Polygon:
    """A convex obstacle."""

    def __init__(self, points):
        pts = [(float(x), float(y)) for x, y in points]
        n = len(pts)
        if n < 3:
            raise ValueError("a polygon needs at least 3 points")
        turns = [cross(*pts[i], *pts[(i + 1) % n], *pts[(i + 2) % n]) for i in range(n)]
        if all(t <= 0.0 for t in turns):
            pts.reverse()
        elif not all(t >= 0.0 for t in turns):
            raise ValueError("the shield only knows convex obstacles")
        self.points = pts
        self.edges = [(pts[i], pts[(i + 1) % n]) for i in range(n)]
        xs, ys = [p[0] for p in pts], [p[1] for p in pts]
        self.box = (min(xs), min(ys), max(xs), max(ys))
        self.centre = (sum(xs) / n, sum(ys) / n)

    def inside(self, x, y):
        return all(cross(*a, *b, x, y) >= 0.0 for a, b in self.edges)

    def closest(self, ax, ay, bx, by):
        """(distance, point on the segment, point on the polygon); 0 if they overlap."""
        for p in ((ax, ay), (bx, by)):
            if self.inside(*p):
                return 0.0, p, p
        return min((segments(ax, ay, bx, by, *a, *b) for a, b in self.edges),
                   key=lambda found: found[0])


def rect_points(x, y, w, h):
    return [(x, y), (x + w, y), (x + w, y + h), (x, y + h)]


def obstacle_points(obstacle):
    """The corners of a scenario obstacle ("rect" or "polygon")."""
    if obstacle["type"] == "rect":
        return rect_points(obstacle["x"], obstacle["y"], obstacle["w"], obstacle["h"])
    return obstacle["points"]


class Walls:
    """fence = (x_min, y_min, x_max, y_max), polygons = lists of corners."""

    def __init__(self, fence, polygons=()):
        self.fence = tuple(float(v) for v in fence)
        self.polygons = [Polygon(points) for points in polygons]

    def blocked(self, capsule, body):
        """None if there is room, else the unit vector from the space to the wall."""
        ax, ay, bx, by, r = capsule
        need = r + body
        x0, y0, x1, y1 = self.fence
        if not min(ax, bx) - x0 > need:
            return (-1.0, 0.0)
        if not x1 - max(ax, bx) > need:
            return (1.0, 0.0)
        if not min(ay, by) - y0 > need:
            return (0.0, -1.0)
        if not y1 - max(ay, by) > need:
            return (0.0, 1.0)
        for polygon in self.polygons:
            lo_x, lo_y, hi_x, hi_y = polygon.box
            if (min(ax, bx) - need > hi_x or max(ax, bx) + need < lo_x
                    or min(ay, by) - need > hi_y or max(ay, by) + need < lo_y):
                continue
            far, mine, theirs = polygon.closest(ax, ay, bx, by)
            if not far > need:
                return towards(mine, theirs, towards((ax, ay), polygon.centre))
        return None

    def distance(self, x, y):
        """From a point to the nearest wall, and the unit vector towards it."""
        x0, y0, x1, y1 = self.fence
        best = min(((x - x0, (-1.0, 0.0)), (x1 - x, (1.0, 0.0)),
                    (y - y0, (0.0, -1.0)), (y1 - y, (0.0, 1.0))), key=lambda f: f[0])
        for polygon in self.polygons:
            far, mine, theirs = polygon.closest(x, y, x, y)
            if far < best[0]:
                best = (far, towards(mine, theirs, towards((x, y), polygon.centre)))
        return best


def walls_of(scenario):
    """The Walls of a scenario: the world's edges and every rect and polygon obstacle.
    With a "z0" or "z1" too: the shields keep clear of an obstacle at every height."""
    world = scenario["world"]
    return Walls((0.0, 0.0, world["width"], world["height"]),
                 [obstacle_points(o) for o in scenario.get("obstacles", ())])


# Faults that touch neither the motor nor the position reading.
HARMLESS = ("radio_loss", "radio_delay", "range_burst", "compass_drift")


def breaches(kind, scenario, walls, strongest):
    """What in a scenario visibly breaks a shield's assumptions, as sentences. It can't see
    everything: sensors wrapped by the caller and faults injected by hooks stay the
    user's promise."""
    wrong = []
    sensors = kind.get("sensors", {})
    if sensors.get("position_noise", 0.5) > 0 or sensors.get("position_drift", 0) > 0:
        wrong.append("the position reading's error has no bound (set position_noise and "
                     "position_drift to 0, or bound it yourself)")
    for fault in scenario.get("faults", ()):
        if fault.get("fault") not in HARMLESS:
            wrong.append(f"the fault {fault.get('fault')}")
    wind = scenario.get("wind", {})
    if wind.get("gust_strength", 0) > 0:
        wrong.append("gusts have no bound")
    steady = list(wind.get("steady", (0.0, 0.0)))[:2]
    winds = [steady] + [[a + b for a, b in zip(steady, zone.get("wind", (0.0, 0.0)))]
                        for zone in wind.get("zones", ())]
    worst = max(math.hypot(*w) for w in winds)
    if worst > strongest:
        wrong.append(f"wind of {worst:.3g} m/s, at most {strongest:g} is covered")
    world, (x0, y0, x1, y1) = scenario.get("world"), walls.fence
    if world and (x0 < 0 or y0 < 0 or x1 > world["width"] or y1 > world["height"]):
        wrong.append("the fence reaches beyond the world")
    known = {frozenset(polygon.points) for polygon in walls.polygons}
    missing = sum(frozenset((float(x), float(y)) for x, y in obstacle_points(o)) not in known
                  for o in scenario.get("obstacles", ()))
    if missing:
        wrong.append(f"{missing} obstacles of the scenario are not in the book's walls")
    return wrong


class Book:
    """The reserved space of every drone of one world."""

    def __init__(self, walls):
        self.walls = walls
        self.held = {}          # drone id -> (space, body radius, box around both)

    @staticmethod
    def box(space, body):
        return (min(min(c[0], c[2]) - c[4] for c in space) - body,
                min(min(c[1], c[3]) - c[4] for c in space) - body,
                max(max(c[0], c[2]) + c[4] for c in space) + body,
                max(max(c[1], c[3]) + c[4] for c in space) + body)

    def put(self, drone_id, body, space):
        self.held[drone_id] = (space, body, self.box(space, body))

    def blocked(self, drone_id, body, space):
        """None if the space is free of walls and of every other drone's space, else
        the unit vector from the space towards what is in the way."""
        for capsule in space:
            found = self.walls.blocked(capsule, body)
            if found:
                return found
        lo_x, lo_y, hi_x, hi_y = self.box(space, body)
        for other, (theirs, their_body, (ax, ay, bx, by)) in self.held.items():
            if other != drone_id and lo_x <= bx and hi_x >= ax and lo_y <= by and hi_y >= ay:
                found = self.meet(space, body, theirs, their_body)
                if found:
                    return found
        return None

    @staticmethod
    def meet(space, body, theirs, their_body):
        for ax, ay, bx, by, r in space:
            for cx, cy, dx, dy, s in theirs:
                need = r + body + s + their_body
                if (min(ax, bx) - max(cx, dx) > need or min(cx, dx) - max(ax, bx) > need
                        or min(ay, by) - max(cy, dy) > need
                        or min(cy, dy) - max(ay, by) > need):
                    continue
                far, mine, other = segments(ax, ay, bx, by, cx, cy, dx, dy)
                if not far > need:
                    return towards(mine, other, towards((ax, ay), (cx, cy)))
        return None
