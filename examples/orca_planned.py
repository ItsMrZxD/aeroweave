"""ORCA with a global path round the known obstacles (follow-up to the M7 search).

A failure search found that OrcaRobust fails whenever one box sits in an open
crossing: its preferred velocity points straight at the goal, so a drone can stall
behind the box (no path planning), and drones crowd against the box and crash;
with position noise a drone also creeps into a wall, because the RVO2 obstacle
lines only forbid going further in and never push away. This version adds two
things to the preferred velocity (the ORCA lines are untouched):

  1. A global path. At reset it builds a visibility graph from the known map
     (info["scenario"]["obstacles"]): the corners of each obstacle, moved outwards
     by the drone radius plus a margin. In flight the preferred velocity points at
     the next vertex of the shortest path (Dijkstra) that the drone's own position
     estimate can see. It replans when that vertex is no longer visible, when the
     goal changes, and at most once a second otherwise. Speed is GAIN times the
     remaining path length, capped, so it is the straight-line speed when the goal
     is in sight.
  2. A push away from walls. When the estimated distance to an obstacle is below
     the drone radius plus a margin, a component pointing away from it is added to
     the preferred velocity, growing the closer the drone is.

With no obstacles nothing changes: the commands equal OrcaRobust's, bit for bit.

    python examples/orca_planned.py [scenario] [--seed N] [--cheat]

Settings (below): PLAN_MARGIN, room kept round obstacles on top of the drone's
obstacle radius when planning; PUSH_MARGIN and PUSH_GAIN, where and how hard the
wall pushes back; REPLAN, longest time between plans (s); REACH, how close a path
vertex counts as reached (m).
"""

import heapq
import math
import sys

import common  # also puts python/ on the import path

from aeroweave import run
from orca import GAIN
from orca_robust import OrcaRobust

PLAN_MARGIN = 0.7     # m, added to the obstacle radius (radius + 0.5) for the path
PUSH_MARGIN = 0.5     # m, added to the obstacle radius for the wall push
PUSH_GAIN = 2.0       # 1/s, push speed per metre inside the push distance
REPLAN = 1.0          # s
REACH = 0.3           # m
NODE_SLACK = 1.02     # path vertices sit this much further out than the clearance
VISIBLE_SLACK = 0.98  # a segment is clear if it keeps this much of the clearance
BEVEL = 0.1           # corners sharper than this (1 + cos of the turn) are bevelled


def _segment_distance_sq(px, py, ax, ay, bx, by):
    ex, ey = bx - ax, by - ay
    length_sq = ex * ex + ey * ey
    s = 0.0 if length_sq == 0.0 else min(max(((px - ax) * ex + (py - ay) * ey) / length_sq,
                                             0.0), 1.0)
    return (px - ax - s * ex) ** 2 + (py - ay - s * ey) ** 2


def _cross(ax, ay, bx, by):
    return ax * by - ay * bx


def _segments_cross(a, b, c, d):
    """True if segment ab properly crosses segment cd."""
    d1 = _cross(b[0] - a[0], b[1] - a[1], c[0] - a[0], c[1] - a[1])
    d2 = _cross(b[0] - a[0], b[1] - a[1], d[0] - a[0], d[1] - a[1])
    d3 = _cross(d[0] - c[0], d[1] - c[1], a[0] - c[0], a[1] - c[1])
    d4 = _cross(d[0] - c[0], d[1] - c[1], b[0] - c[0], b[1] - c[1])
    return d1 * d2 < 0.0 and d3 * d4 < 0.0


def _inside(polygon, x, y):
    if len(polygon) < 3:
        return False
    inside = False
    for i, a in enumerate(polygon):
        b = polygon[(i + 1) % len(polygon)]
        if (a.y > y) != (b.y > y) and x < a.x + (y - a.y) * (b.x - a.x) / (b.y - a.y):
            inside = not inside
    return inside


def nearest_obstacle(obstacles, position):
    """(distance, (ux, uy)): to the closest obstacle boundary, and the unit vector
    pointing away from it. Inside an obstacle the distance is 0 and the vector is
    the outward normal of the closest edge. (inf, (0, 0)) without obstacles."""
    x, y = position
    best = (math.inf, 0.0, 0.0, 0.0, 0.0)
    for polygon in obstacles:
        for i, a in enumerate(polygon):
            b = polygon[(i + 1) % len(polygon)]
            ex, ey = b.x - a.x, b.y - a.y
            s = min(max(((x - a.x) * ex + (y - a.y) * ey) / (ex * ex + ey * ey), 0.0), 1.0)
            dx, dy = x - (a.x + s * ex), y - (a.y + s * ey)
            dist = math.hypot(dx, dy)
            if dist < best[0]:
                best = (dist, dx, dy, a.uy, -a.ux)
    dist, dx, dy, nx, ny = best
    if dist == math.inf:
        return math.inf, (0.0, 0.0)
    if dist == 0.0 or any(_inside(p, x, y) for p in obstacles):
        return 0.0, (nx, ny)
    return dist, (dx / dist, dy / dist)


class Planner:
    """Shortest paths round obstacles that are `clearance` wider on every side.

    obstacles: as known_obstacles() makes them. world: (width, height) or None;
    path vertices outside it are dropped. Only corners that stick out can be on a
    shortest path, so only those make vertices; the graph between them is built
    once, start and goal are joined to it for each path.
    """

    def __init__(self, obstacles, clearance, world=None):
        self.obstacles = obstacles
        self.clearance = clearance
        self.edges = [(a, polygon[(i + 1) % len(polygon)])
                      for polygon in obstacles for i, a in enumerate(polygon)]
        self.nodes = [p for p in self._corners(world)
                      if self._clearance_at(p) >= clearance * VISIBLE_SLACK]
        self.links = [[] for _ in self.nodes]
        for i, p in enumerate(self.nodes):
            for j in range(i):
                q = self.nodes[j]
                if self.visible(p, q):
                    d = math.dist(p, q)
                    self.links[i].append((j, d))
                    self.links[j].append((i, d))
        self._goals = {}

    def _corners(self, world):
        d = self.clearance * NODE_SLACK
        found = []
        for polygon in self.obstacles:
            for i, v in enumerate(polygon):
                before = polygon[i - 1]
                if not v.convex:
                    continue
                n0, n1 = (before.uy, -before.ux), (v.uy, -v.ux)
                turn = 1.0 + n0[0] * n1[0] + n0[1] * n1[1]
                if turn < BEVEL:
                    # Too sharp for one mitre point: two corners of a bevel.
                    found.append((v.x + d * (n0[0] + before.ux), v.y + d * (n0[1] + before.uy)))
                    found.append((v.x + d * (n1[0] - v.ux), v.y + d * (n1[1] - v.uy)))
                else:
                    found.append((v.x + d * (n0[0] + n1[0]) / turn,
                                  v.y + d * (n0[1] + n1[1]) / turn))
        if world is not None:
            found = [p for p in found if 0.0 <= p[0] <= world[0] and 0.0 <= p[1] <= world[1]]
        return found

    def _clearance_at(self, p):
        if any(_inside(polygon, *p) for polygon in self.obstacles):
            return 0.0
        return min((math.sqrt(_segment_distance_sq(*p, a.x, a.y, b.x, b.y))
                    for a, b in self.edges), default=math.inf)

    def visible(self, p, q):
        """True if the segment pq keeps the clearance to every obstacle. Near an
        obstacle already (p or q closer than the clearance) it only has to keep
        that distance, so a drone pushed into the margin can still get out."""
        limit = min(self.clearance, self._clearance_at(p), self._clearance_at(q))
        limit_sq = (limit * VISIBLE_SLACK) ** 2
        for a, b in self.edges:
            if _segments_cross(p, q, (a.x, a.y), (b.x, b.y)):
                return False
            if limit_sq > 0.0 and min(
                    _segment_distance_sq(p[0], p[1], a.x, a.y, b.x, b.y),
                    _segment_distance_sq(q[0], q[1], a.x, a.y, b.x, b.y),
                    _segment_distance_sq(a.x, a.y, *p, *q),
                    _segment_distance_sq(b.x, b.y, *p, *q)) < limit_sq:
                return False
        return True

    def _goal_links(self, goal):
        links = self._goals.get(goal)
        if links is None:
            links = {i for i, p in enumerate(self.nodes) if self.visible(p, goal)}
            self._goals[goal] = links
        return links

    def path(self, start, goal):
        """[start, ..., goal], or None if there is no way. A straight line when
        the goal is in sight."""
        start, goal = tuple(start), tuple(goal)
        if self.visible(start, goal):
            return [start, goal]
        count = len(self.nodes)
        dist = [math.inf] * (count + 1)     # the last entry is the goal
        back = [None] * (count + 1)
        queue = []
        for i, p in enumerate(self.nodes):
            if self.visible(start, p):
                dist[i] = math.dist(start, p)
                heapq.heappush(queue, (dist[i], i))
        goal_links = self._goal_links(goal)
        while queue:
            d, i = heapq.heappop(queue)
            if d > dist[i]:
                continue
            if i == count:
                break
            steps = list(self.links[i])
            if i in goal_links:
                steps.append((count, math.dist(self.nodes[i], goal)))
            for j, w in steps:
                if d + w < dist[j]:
                    dist[j], back[j] = d + w, i
                    heapq.heappush(queue, (dist[j], j))
        if dist[count] == math.inf:
            return None
        route = [goal]
        i = back[count]
        while i is not None:
            route.append(self.nodes[i])
            i = back[i]
        route.append(start)
        return route[::-1]


def path_length(points):
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))


class OrcaPlanned(OrcaRobust):
    def __init__(self, dead_reckoning=True, smoothing=True, memory=True,
                 obstacles=True, planning=True, pushing=True):
        super().__init__(dead_reckoning, smoothing, memory, obstacles)
        self.use_planning = planning
        self.use_pushing = pushing

    def reset(self, drone_id, info):
        super().reset(drone_id, info)
        self.planner = None
        if self.obstacles and self.use_planning:
            world = info.get("scenario", {}).get("world")
            self.planner = Planner(self.obstacles, self.obstacle_radius + PLAN_MARGIN,
                                   (world["width"], world["height"]) if world else None)
        self.route = []          # vertices still to go, the goal last
        self.route_goal = None
        self.planned_at = -math.inf
        self.clock = 0.0

    def _plan(self, pos, goal):
        self.planned_at = self.clock
        self.route_goal = goal
        found = self.planner.path(pos, goal)
        self.route = found[1:] if found else [goal]

    def _route(self, pos, goal):
        """The vertices still to go from the position estimate, the goal last."""
        planner = self.planner
        if (goal != self.route_goal or not self.route
                or self.clock - self.planned_at >= REPLAN):
            self._plan(pos, goal)
        else:
            while len(self.route) > 1 and (math.dist(pos, self.route[0]) < REACH
                                           or planner.visible(pos, self.route[1])):
                self.route.pop(0)
            if not planner.visible(pos, self.route[0]):
                self._plan(pos, goal)
        return self.route

    def _push(self, pos):
        distance, (ux, uy) = nearest_obstacle(self.obstacles, pos)
        reach = self.obstacle_radius + PUSH_MARGIN
        if distance >= reach:
            return (0.0, 0.0)
        speed = PUSH_GAIN * (reach - distance)
        return (ux * speed, uy * speed)

    def preferred(self, obs):
        wanted = super().preferred(obs)       # also moves on to the next waypoint
        if not self.obstacles or not self.waypoints:
            return wanted
        self.clock += self.dt
        pos = (obs.x, obs.y)
        if self.planner is not None:
            goal = tuple(self.waypoints[self.next][:2])
            route = self._route(pos, goal)
            self.note("path_vertices", len(route))
            if len(route) > 1:
                remaining = math.dist(pos, route[0]) + path_length(route)
                tx, ty = route[0][0] - pos[0], route[0][1] - pos[1]
                length = math.hypot(tx, ty)
                speed = min(self.max_speed, GAIN * remaining)
                wanted = ((tx / length * speed, ty / length * speed) if length > 0.0
                          else (0.0, 0.0))
        if self.use_pushing:
            px, py = self._push(pos)
            if px or py:
                vx, vy = wanted[0] + px, wanted[1] + py
                speed = math.hypot(vx, vy)
                if speed > self.max_speed:
                    vx, vy = vx * self.max_speed / speed, vy * self.max_speed / speed
                wanted = (vx, vy)
        return wanted


def main(argv=None):
    args = common.parser("ORCA with a global path round obstacles and a wall push.",
                         "swarm-crossing.json").parse_args(argv)

    def work():
        result = run(args.scenario, OrcaPlanned, args.seed, cheat=args.cheat,
                     engine=common.make_engine(args.engine), runs_dir=args.runs_dir)
        common.show(result)
        return 0 if result.verdict == "pass" else 1

    return common.main(work)


if __name__ == "__main__":
    sys.exit(main())
