"""ORCA collision avoidance (van den Berg, Guy, Lin, Manocha 2011).

Each drone picks the velocity closest to the one it would like (straight to its
waypoint) that stays inside one half-plane per neighbour and per nearby obstacle
edge. The half-planes and the three linear programs follow the RVO2 library's
Agent.cpp. Neighbours and the drone's own state come from its own sensors. The
obstacles do not: they are read from info["scenario"]["obstacles"], a known map,
as in RVO2. Orca(obstacles=False) ignores them.

Obstacle half-planes come first and are never relaxed for the sake of a
neighbour. There is no path planning: a drone whose straight line is blocked can
come to rest in front of the obstacle. World edges get no half-planes, because in
AEROWEAVE they are walls that stop a drone, never crash edges.

    python examples/orca.py [scenario] [--seed N] [--cheat] [--engine toy]

Settings (below): TIME_HORIZON and TIME_HORIZON_OBST, how far ahead collisions
with drones and obstacles are ruled out; MARGIN, extra room around each pair to
cover sensor noise and the time a drone needs to change velocity (OBSTACLE_MARGIN
is one drone's half of it); GAIN, preferred speed per metre to the waypoint.
"""

import math
import sys
from typing import NamedTuple

import common  # also puts python/ on the import path

from aeroweave import OBS_POSITION, Command, DroneController, run

TIME_HORIZON = 2.0   # s
MARGIN = 1.0         # m, added to the sum of the two radii
# On engine model 3 (the 3D quad) a drone must tilt before it can change its
# velocity, so it cannot dodge as instantly as the 2D models. ORCA reserves more
# room between drones to cover that lag. Models 1 and 2 keep MARGIN, so their
# runs stay byte-identical.
MARGIN_MODEL3 = 2.0  # m (clean over seeds 1-5; the safe band is 1.5-2.75 m,
                     # below it drones clip, above ~3 m they gridlock crossing)
TIME_HORIZON_OBST = 2.0          # s
OBSTACLE_MARGIN = MARGIN / 2     # m, added to the drone's radius for obstacles
GAIN = 1.0           # 1/s
EPSILON = 1e-5

# A line is (px, py, dx, dy): a point on it and its unit direction. Velocities
# allowed by the line are on its left: det(direction, point - v) <= 0.


def _det(ax, ay, bx, by):
    return ax * by - ay * bx


def orca_line(velocity, position, relative_velocity, combined_radius,
              time_horizon, time_step):
    """The half-plane one neighbour allows.

    position: neighbour minus own. relative_velocity: own minus neighbour.
    u is the smallest change to the relative velocity that leaves the velocity
    obstacle (the velocities that collide within the time horizon); this drone
    takes half of it, the neighbour is assumed to take the other half.
    """
    px, py = position
    vx, vy = relative_velocity
    dist_sq = px * px + py * py
    radius_sq = combined_radius * combined_radius

    if dist_sq > radius_sq:
        # w: from the centre of the cut-off circle to the relative velocity.
        wx, wy = vx - px / time_horizon, vy - py / time_horizon
        w_sq = wx * wx + wy * wy
        dot = wx * px + wy * py
        if dot < 0.0 and dot * dot > radius_sq * w_sq:
            # Nearest edge is the cut-off circle.
            w = math.sqrt(w_sq)
            ux, uy = wx / w, wy / w
            direction = (uy, -ux)
            push = combined_radius / time_horizon - w
            u = (push * ux, push * uy)
        else:
            # Nearest edge is one of the two legs (tangents) of the cone.
            leg = math.sqrt(dist_sq - radius_sq)
            if _det(px, py, wx, wy) > 0.0:
                direction = ((px * leg - py * combined_radius) / dist_sq,
                             (px * combined_radius + py * leg) / dist_sq)
            else:
                direction = (-(px * leg + py * combined_radius) / dist_sq,
                             -(-px * combined_radius + py * leg) / dist_sq)
            along = vx * direction[0] + vy * direction[1]
            u = (along * direction[0] - vx, along * direction[1] - vy)
    else:
        # Already overlapping: get out within one time step.
        wx, wy = vx - px / time_step, vy - py / time_step
        w = math.hypot(wx, wy)
        ux, uy = (wx / w, wy / w) if w > 0.0 else (1.0, 0.0)
        direction = (uy, -ux)
        push = combined_radius / time_step - w
        u = (push * ux, push * uy)

    return (velocity[0] + 0.5 * u[0], velocity[1] + 0.5 * u[1], *direction)


class Vertex(NamedTuple):
    """A corner of an obstacle and the edge that leaves it."""

    x: float
    y: float
    ux: float        # unit direction to the next corner
    uy: float
    convex: bool


def obstacle_polygon(points):
    """The corners as a tuple of Vertex, counter-clockwise. Repeated corners are
    dropped; () if fewer than two are left."""
    corners = []
    for x, y in points:
        if not corners or (x, y) != corners[-1]:
            corners.append((x, y))
    if len(corners) > 1 and corners[0] == corners[-1]:
        corners.pop()
    count = len(corners)
    if count < 2:
        return ()
    if sum(_det(*corners[i - 1], *corners[i]) for i in range(count)) < 0.0:
        corners.reverse()
    vertices = []
    for i, (x, y) in enumerate(corners):
        px, py = corners[i - 1]
        nx, ny = corners[(i + 1) % count]
        length = math.hypot(nx - x, ny - y)
        convex = count == 2 or _det(x - px, y - py, nx - px, ny - py) >= 0.0
        vertices.append(Vertex(x, y, (nx - x) / length, (ny - y) / length, convex))
    return tuple(vertices)


def known_obstacles(scenario):
    """The scenario's obstacles, each as obstacle_polygon() makes them."""
    polygons = []
    for shape in scenario.get("obstacles", []):
        if shape["type"] == "rect":
            x, y, w, h = (shape[key] for key in ("x", "y", "w", "h"))
            points = ((x, y), (x + w, y), (x + w, y + h), (x, y + h))
        else:
            points = shape["points"]
        polygon = obstacle_polygon(points)
        if polygon:
            polygons.append(polygon)
    return polygons


def obstacle_neighbours(obstacles, position, reach):
    """[(polygon, index of the edge's first corner)] for the edges closer than
    `reach` that face the position (it is on their outer side), closest first."""
    x, y = position
    found = []
    for number, polygon in enumerate(obstacles):
        for i, a in enumerate(polygon):
            b = polygon[(i + 1) % len(polygon)]
            ex, ey = b.x - a.x, b.y - a.y
            if _det(ex, ey, x - a.x, y - a.y) >= 0.0:
                continue
            s = min(max(((x - a.x) * ex + (y - a.y) * ey) / (ex * ex + ey * ey), 0.0), 1.0)
            dist_sq = (x - a.x - s * ex) ** 2 + (y - a.y - s * ey) ** 2
            if dist_sq < reach * reach:
                found.append((dist_sq, number, i))
    return [(obstacles[number], i) for _, number, i in sorted(found)]


def _legs(px, py, dist_sq, radius):
    """(left, right): directions of the two tangents from here to the circle of
    `radius` round the corner at (px, py)."""
    leg = math.sqrt(max(dist_sq - radius * radius, 0.0))
    return (((px * leg - py * radius) / dist_sq, (px * radius + py * leg) / dist_sq),
            ((px * leg + py * radius) / dist_sq, (-px * radius + py * leg) / dist_sq))


def _cutoff_line(cutoff, direction, push):
    """The line along `direction`, `push` to the left of the point `cutoff`."""
    dx, dy = direction
    return (cutoff[0] - push * dy, cutoff[1] + push * dx, dx, dy)


def obstacle_line(lines, polygon, i, position, velocity, radius, time_horizon):
    """The half-plane that the edge from corner i allows, or None if it adds none.

    The obstacle part of RVO2's computeNewVelocity. `lines` are the obstacle lines
    made so far. The drone takes all of the avoiding: an obstacle does not move.
    """
    inv = 1.0 / time_horizon
    first, second = i, (i + 1) % len(polygon)
    v1, v2 = polygon[first], polygon[second]
    x1, y1 = v1.x - position[0], v1.y - position[1]
    x2, y2 = v2.x - position[0], v2.y - position[1]

    # Already ruled out by an earlier obstacle line?
    for qx, qy, ex, ey in lines:
        if (_det(inv * x1 - qx, inv * y1 - qy, ex, ey) - inv * radius >= -EPSILON
                and _det(inv * x2 - qx, inv * y2 - qy, ex, ey) - inv * radius >= -EPSILON):
            return None

    dist_sq1 = x1 * x1 + y1 * y1
    dist_sq2 = x2 * x2 + y2 * y2
    radius_sq = radius * radius
    ex, ey = v2.x - v1.x, v2.y - v1.y
    s = (-x1 * ex - y1 * ey) / (ex * ex + ey * ey)
    dist_sq_line = (-x1 - s * ex) ** 2 + (-y1 - s * ey) ** 2

    # Touching already: only forbid going further in.
    if s < 0.0 and dist_sq1 <= radius_sq:                    # the first corner
        if v1.convex and dist_sq1 > 0.0:
            d = math.sqrt(dist_sq1)
            return (0.0, 0.0, -y1 / d, x1 / d)
        return None
    if s > 1.0 and dist_sq2 <= radius_sq:                    # the second corner
        # Unless the next edge takes care of it.
        if v2.convex and dist_sq2 > 0.0 and _det(x2, y2, v2.ux, v2.uy) >= 0.0:
            d = math.sqrt(dist_sq2)
            return (0.0, 0.0, -y2 / d, x2 / d)
        return None
    if 0.0 <= s < 1.0 and dist_sq_line <= radius_sq:         # the edge itself
        return (0.0, 0.0, -v1.ux, -v1.uy)

    # The two legs of the velocity obstacle. Seen at a slant, one corner makes both.
    if s < 0.0 and dist_sq_line <= radius_sq:
        if not v1.convex:
            return None
        second = first
        left, right = _legs(x1, y1, dist_sq1, radius)
    elif s > 1.0 and dist_sq_line <= radius_sq:
        if not v2.convex:
            return None
        first = second
        left, right = _legs(x2, y2, dist_sq2, radius)
    else:
        # A leg from a non-convex corner extends the cut-off line.
        left = _legs(x1, y1, dist_sq1, radius)[0] if v1.convex else (-v1.ux, -v1.uy)
        right = _legs(x2, y2, dist_sq2, radius)[1] if v2.convex else (v1.ux, v1.uy)
    v1, v2 = polygon[first], polygon[second]
    before = polygon[first - 1]

    # A leg may not point into the neighbouring edge: that edge's cut-off line
    # takes its place, and projecting on such a "foreign" leg adds nothing.
    left_foreign = v1.convex and _det(*left, -before.ux, -before.uy) >= 0.0
    if left_foreign:
        left = (-before.ux, -before.uy)
    right_foreign = v2.convex and _det(*right, v2.ux, v2.uy) <= 0.0
    if right_foreign:
        right = (v2.ux, v2.uy)

    left_cut = (inv * (v1.x - position[0]), inv * (v1.y - position[1]))
    right_cut = (inv * (v2.x - position[0]), inv * (v2.y - position[1]))
    cx, cy = right_cut[0] - left_cut[0], right_cut[1] - left_cut[1]
    lx, ly = velocity[0] - left_cut[0], velocity[1] - left_cut[1]
    rx, ry = velocity[0] - right_cut[0], velocity[1] - right_cut[1]
    one_corner = first == second
    t = 0.5 if one_corner else (lx * cx + ly * cy) / (cx * cx + cy * cy)
    t_left = lx * left[0] + ly * left[1]
    t_right = rx * right[0] + ry * right[1]
    push = radius * inv

    # On one of the cut-off circles.
    on_left = (t < 0.0 and t_left < 0.0) or (one_corner and t_left < 0.0 and t_right < 0.0)
    if on_left or (t > 1.0 and t_right < 0.0):
        (wx, wy), (ox, oy) = ((lx, ly), left_cut) if on_left else ((rx, ry), right_cut)
        w = math.hypot(wx, wy)
        ux, uy = wx / w, wy / w
        return (ox + push * ux, oy + push * uy, uy, -ux)

    # Otherwise the cut-off line or a leg, whichever is closest to the velocity.
    to_cut = (math.inf if t < 0.0 or t > 1.0 or one_corner
              else (lx - t * cx) ** 2 + (ly - t * cy) ** 2)
    to_left = (math.inf if t_left < 0.0
               else (lx - t_left * left[0]) ** 2 + (ly - t_left * left[1]) ** 2)
    to_right = (math.inf if t_right < 0.0
                else (rx - t_right * right[0]) ** 2 + (ry - t_right * right[1]) ** 2)
    if to_cut <= to_left and to_cut <= to_right:
        return _cutoff_line(left_cut, (-v1.ux, -v1.uy), push)
    if to_left <= to_right:
        return None if left_foreign else _cutoff_line(left_cut, left, push)
    return None if right_foreign else _cutoff_line(right_cut, (-right[0], -right[1]), push)


def obstacle_lines(obstacles, position, velocity, radius, time_horizon, max_speed):
    """The half-planes the obstacles allow (known_obstacles() gives `obstacles`)."""
    lines = []
    reach = time_horizon * max_speed + radius
    for polygon, i in obstacle_neighbours(obstacles, position, reach):
        line = obstacle_line(lines, polygon, i, position, velocity, radius, time_horizon)
        if line is not None:
            lines.append(line)
    return lines


def linear_program1(lines, number, radius, wanted, direction_only):
    """Best velocity on line `number`, inside the speed circle and all earlier
    lines. None if there is none."""
    px, py, dx, dy = lines[number]
    dot = px * dx + py * dy
    discriminant = dot * dot + radius * radius - (px * px + py * py)
    if discriminant < 0.0:
        return None           # the line misses the speed circle
    root = math.sqrt(discriminant)
    left, right = -dot - root, -dot + root    # allowed range of point + t * direction

    for i in range(number):
        qx, qy, ex, ey = lines[i]
        denominator = _det(dx, dy, ex, ey)
        numerator = _det(ex, ey, px - qx, py - qy)
        if abs(denominator) <= EPSILON:       # parallel lines
            if numerator < 0.0:
                return None
            continue
        t = numerator / denominator
        if denominator >= 0.0:
            right = min(right, t)
        else:
            left = max(left, t)
        if left > right:
            return None

    if direction_only:                        # go as far as possible towards `wanted`
        t = right if wanted[0] * dx + wanted[1] * dy > 0.0 else left
    else:                                     # closest point to `wanted`
        t = min(max(dx * (wanted[0] - px) + dy * (wanted[1] - py), left), right)
    return (px + t * dx, py + t * dy)


def linear_program2(lines, radius, wanted, direction_only):
    """Add the lines one at a time. Returns (number, velocity): len(lines) if all
    could be satisfied, else the first line that could not and the best so far."""
    wx, wy = wanted
    if direction_only:                        # `wanted` is a unit direction
        result = (wx * radius, wy * radius)
    elif wx * wx + wy * wy > radius * radius:
        length = math.hypot(wx, wy)
        result = (wx / length * radius, wy / length * radius)
    else:
        result = wanted

    for i, (px, py, dx, dy) in enumerate(lines):
        if _det(dx, dy, px - result[0], py - result[1]) > 0.0:
            # The current best breaks line i, so the new best lies on line i.
            better = linear_program1(lines, i, radius, wanted, direction_only)
            if better is None:
                return i, result
            result = better
    return len(lines), result


def linear_program3(lines, begin, radius, result, fixed=0):
    """No velocity satisfies every line: pick the one whose worst violation is
    smallest (the paper's 3D linear program, solved as 2D ones). The first `fixed`
    lines (obstacles) are never relaxed."""
    distance = 0.0
    for i in range(begin, len(lines)):
        px, py, dx, dy = lines[i]
        if _det(dx, dy, px - result[0], py - result[1]) <= distance:
            continue
        # The fixed lines as they are, then the other earlier lines, replaced by
        # "violated no more than line i".
        projected = lines[:fixed]
        for qx, qy, ex, ey in lines[fixed:i]:
            determinant = _det(dx, dy, ex, ey)
            if abs(determinant) <= EPSILON:
                if dx * ex + dy * ey > 0.0:
                    continue                  # same direction
                point = (0.5 * (px + qx), 0.5 * (py + qy))
            else:
                t = _det(ex, ey, px - qx, py - qy) / determinant
                point = (px + t * dx, py + t * dy)
            length = math.hypot(ex - dx, ey - dy)
            projected.append((*point, (ex - dx) / length, (ey - dy) / length))
        number, better = linear_program2(projected, radius, (-dy, dx), True)
        if number >= len(projected):          # a failure here is only rounding
            result = better
        distance = _det(dx, dy, px - result[0], py - result[1])
    return result


def solve_checked(lines, max_speed, wanted, fixed=0):
    """(velocity, infeasible): infeasible if no velocity satisfies every line.
    The first `fixed` lines are obstacle lines (linear_program3)."""
    number, velocity = linear_program2(lines, max_speed, wanted, False)
    if number < len(lines):
        return linear_program3(lines, number, max_speed, velocity, fixed), True
    return velocity, False


def solve(lines, max_speed, wanted):
    return solve_checked(lines, max_speed, wanted)[0]


class Orca(DroneController):
    def __init__(self, obstacles=True):
        self.use_obstacles = obstacles

    def reset(self, drone_id, info):
        self.waypoints = list(info["waypoints"])
        kind = info["drone_type"]
        self.max_speed = kind.get("max_speed", 10.0)
        # Neighbours are assumed to be the same size as this drone. The 3D quad
        # (models 3 and 4) gets more room because of its tilt lag; 1 and 2 keep MARGIN.
        model = info.get("scenario", {}).get("model", 2)
        margin = MARGIN_MODEL3 if model in (3, 4) else MARGIN
        self.combined_radius = 2 * kind.get("radius", 0.3) + margin
        self.obstacle_radius = kind.get("radius", 0.3) + OBSTACLE_MARGIN
        self.obstacles = (known_obstacles(info.get("scenario", {}))
                          if self.use_obstacles else [])
        self.dt = info["control_dt"]
        self.next = 0

    def preferred(self, obs):
        if not self.waypoints:
            return (0.0, 0.0)
        # After the last waypoint it stays the goal: the drone waits there but
        # still gets out of other drones' way and comes back.
        while True:
            x, y, radius = self.waypoints[self.next]
            if (self.next + 1 >= len(self.waypoints)
                    or math.hypot(x - obs.x, y - obs.y) > radius):
                break
            self.next += 1
        vx, vy = GAIN * (x - obs.x), GAIN * (y - obs.y)
        speed = math.hypot(vx, vy)
        if speed > self.max_speed:
            vx, vy = vx * self.max_speed / speed, vy * self.max_speed / speed
        return (vx, vy)

    def choose(self, position, velocity, neighbour_lines, wanted):
        """(velocity, infeasible) with the obstacle lines put in front. Notes how
        many lines there were."""
        walls = obstacle_lines(self.obstacles, position, velocity, self.obstacle_radius,
                               TIME_HORIZON_OBST, self.max_speed)
        lines = walls + neighbour_lines
        self.note("half_planes", len(lines))
        if self.obstacles:
            self.note("obstacle_lines", len(walls))
        return solve_checked(lines, self.max_speed, wanted, len(walls))

    def step(self, obs):
        if not obs.flags & OBS_POSITION:
            return Command.hold()
        own = (obs.vx, obs.vy)
        # Closest first, as in RVO2: it matters when not all can be satisfied.
        near = sorted(obs.neighbours, key=lambda n: (n.dx * n.dx + n.dy * n.dy, n.other_id))
        lines = [orca_line(own, (n.dx, n.dy), (-n.dvx, -n.dvy), self.combined_radius,
                           TIME_HORIZON, self.dt) for n in near]
        wanted = self.preferred(obs)
        chosen, infeasible = self.choose((obs.x, obs.y), own, lines, wanted)
        # For the black box and the recording: what it had to decide with.
        self.note("preferred", wanted)
        self.note("chosen", chosen)
        self.note("infeasible", infeasible)
        self.note("nearest", math.hypot(near[0].dx, near[0].dy) if near else None)
        return Command.velocity(*chosen)


def main(argv=None):
    args = common.parser("ORCA collision avoidance.",
                         "swarm-crossing.json").parse_args(argv)

    def work():
        result = run(args.scenario, Orca, args.seed, cheat=args.cheat,
                     engine=common.make_engine(args.engine), runs_dir=args.runs_dir)
        common.show(result)
        return 0 if result.verdict == "pass" else 1

    return common.main(work)


if __name__ == "__main__":
    sys.exit(main())
