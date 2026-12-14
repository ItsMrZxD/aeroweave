"""Place a model in a world, voxelize it, and write the world file and a scenario
(docs/p2-spec.md, P2c). Standard library only."""

import json
import math
import re
import time
from collections import deque
from pathlib import Path

from . import voxelize
from .readers import ImportFailure, Model

FORMAT = 1


# --- placing ---------------------------------------------------------------------

def prism_triangles(poly, z0, z1):
    """The surface of a convex prism, outward facing (the visual mesh of a wall)."""
    area = sum(poly[i][0] * poly[(i + 1) % len(poly)][1]
               - poly[(i + 1) % len(poly)][0] * poly[i][1] for i in range(len(poly)))
    if area < 0:
        poly = poly[::-1]
    out = []
    for i in range(1, len(poly) - 1):
        out.append(((*poly[0], z1), (*poly[i], z1), (*poly[i + 1], z1)))        # top
        out.append(((*poly[0], z0), (*poly[i + 1], z0), (*poly[i], z0)))        # bottom
    for i in range(len(poly)):
        (ax, ay), (bx, by) = poly[i], poly[(i + 1) % len(poly)]
        out.append(((ax, ay, z0), (bx, by, z0), (bx, by, z1)))
        out.append(((ax, ay, z0), (bx, by, z1), (ax, ay, z1)))
    return out


def _bbox(points):
    xs, ys, zs = zip(*points)
    return (min(xs), min(ys), min(zs)), (max(xs), max(ys), max(zs))


def place(model, up=None, rotate=0.0, scale=1.0, fit=False, size=None, margin=3.0,
          ground="min"):
    """Move `model` into the world: turn the file's up axis to z, rotate about z by
    `rotate` degrees, scale (or `fit` into size = (width, height[, ceiling])), put
    the ground at z = 0 (ground "min": the lowest point; "zero": as it is; a number:
    that model height) and the model `margin` metres from the world's corner (centred
    if the margin does not fit). Returns (triangles, prisms, (width, height,
    ceiling), notes); the size is `size` or what the model needs."""
    up = up or model.up
    if up not in ("y", "z"):
        raise ImportFailure(f"--up must be y or z, got {up!r}")
    angle = math.radians(rotate)
    c, s = math.cos(angle), math.sin(angle)

    def spin(x, y, z, k=1.0):
        return ((x * c - y * s) * k, (x * s + y * c) * k, z * k)

    tris = [tuple(spin(*((x, -z, y) if up == "y" else (x, y, z))) for x, y, z in t)
            for t in model.triangles]
    prisms = [([spin(x, y, 0)[:2] for x, y in poly], z0, z1)
              for poly, z0, z1 in model.prisms]
    points = [p for t in tris for p in t] + [(x, y, z) for poly, z0, z1 in prisms
                                             for x, y in poly for z in (z0, z1)]
    if not points:
        raise ImportFailure("the model has no geometry")
    lo, hi = _bbox(points)
    notes = []
    if fit:
        if size is None:
            raise ImportFailure("--fit needs --size")
        k = min((size[0] - 2 * margin) / max(hi[0] - lo[0], 1e-9),
                (size[1] - 2 * margin) / max(hi[1] - lo[1], 1e-9))
        if len(size) > 2:
            k = min(k, (size[2] - 1.0) / max(hi[2] - lo[2], 1e-9))
        if k <= 0:
            raise ImportFailure("--size is too small for the margin")
        scale = k
        notes.append(f"fitted: scale {scale:.4g}")
    if scale <= 0:
        raise ImportFailure("--scale must be above 0")
    tris = [tuple((x * scale, y * scale, z * scale) for x, y, z in t) for t in tris]
    prisms = [([(x * scale, y * scale) for x, y in poly], z0 * scale, z1 * scale)
              for poly, z0, z1 in prisms]
    lo, hi = tuple(v * scale for v in lo), tuple(v * scale for v in hi)
    width_needed = hi[0] - lo[0]
    depth_needed = hi[1] - lo[1]
    if size is None:
        shift = [margin - lo[0], margin - lo[1]]
        world = (width_needed + 2 * margin, depth_needed + 2 * margin)
    else:
        world = (float(size[0]), float(size[1]))
        if width_needed > world[0] + 1e-9 or depth_needed > world[1] + 1e-9:
            raise ImportFailure(
                f"the model is {width_needed:.1f} x {depth_needed:.1f} m but the world is "
                f"{world[0]:g} x {world[1]:g} m: use --fit, a smaller --scale or a "
                "bigger --size")
        shift = [margin - lo[0] if width_needed + 2 * margin <= world[0]
                 else (world[0] - width_needed) / 2 - lo[0],
                 margin - lo[1] if depth_needed + 2 * margin <= world[1]
                 else (world[1] - depth_needed) / 2 - lo[1]]
    if ground == "min":
        lift = -lo[2]
    elif ground == "zero":
        lift = 0.0
    else:
        try:
            lift = -float(ground)
        except (TypeError, ValueError):
            raise ImportFailure(f"--ground must be min, zero or a number, got {ground!r}")
    dx, dy = shift

    def move(x, y, z):
        return (x + dx, y + dy, z + lift)

    tris = [tuple(move(*p) for p in t) for t in tris]
    prisms = [([(x + dx, y + dy) for x, y in poly], z0 + lift, z1 + lift)
              for poly, z0, z1 in prisms]
    top = hi[2] + lift
    ceiling = float(size[2]) if size is not None and len(size) > 2 else max(12.0,
                                                                          math.ceil(top + 8))
    return tris, prisms, (world[0], world[1], ceiling), notes


# --- building the world file -----------------------------------------------------

def _mesh_arrays(triangles, digits=4):
    index, vertices, indices = {}, [], []
    for tri in triangles:
        for p in tri:
            key = (round(p[0], digits), round(p[1], digits), round(p[2], digits))
            n = index.get(key)
            if n is None:
                n = index[key] = len(vertices) // 3
                vertices.extend(key)
            indices.append(n)
    return vertices, indices


def build_world(model, name, cell=0.5, up=None, rotate=0.0, scale=1.0, fit=False,
                size=None, margin=3.0, ground="min", fill=False, visual=True,
                max_cells=voxelize.DEFAULT_MAX_CELLS, source=None):
    """(world dict, report dict): the world file for `model`. See place() for the
    placing options. fill: also make enclosed space solid. visual: keep the surface
    as the visual mesh. Raises ImportFailure."""
    if cell <= 0:
        raise ImportFailure("--cell must be above 0")
    started = time.perf_counter()
    tris, prisms, world_size, notes = place(model, up, rotate, scale, fit, size, margin,
                                            ground)
    width, height, ceiling = world_size
    points = [p for t in tris for p in t] + [(x, y, z) for poly, z0, z1 in prisms
                                             for x, y in poly for z in (z0, z1)]
    lo, hi = _bbox(points)
    if lo[0] < -1e-6 or lo[1] < -1e-6 or hi[0] > width + 1e-6 or hi[1] > height + 1e-6:
        raise ImportFailure("the placed model reaches outside the world (internal)")
    if hi[2] > ceiling:
        notes.append(f"the model is {hi[2]:.1f} m high, above the ceiling {ceiling:g}: "
                     "the part above is cut off")
    glo = tuple(max(0.0, v) for v in lo)
    ghi = (min(hi[0], width), min(hi[1], height), min(hi[2], ceiling))
    if ghi[2] <= glo[2]:
        raise ImportFailure("nothing of the model is between the ground and the ceiling")
    grid = voxelize.grid_for(glo, ghi, cell, max_cells)
    tested = voxelize.add_triangles(grid, tris)
    voxelize.add_prisms(grid, prisms)
    filled = voxelize.fill_enclosed(grid) if fill else 0
    solid = grid.count()
    if solid == 0:
        raise ImportFailure("the voxel grid came out empty (cell size too big for this "
                            "model?)")
    packed = grid.pack()
    import base64
    nx, ny, nz = grid.shape
    world = {
        "format": FORMAT,
        "name": name,
        "size": {"width": round(width, 6), "height": round(height, 6),
                 "ceiling": ceiling},
        "collision": {"voxels": {
            "origin": [round(v, 9) for v in grid.origin], "cell": cell,
            "nx": nx, "ny": ny, "nz": nz,
            "bits": base64.b64encode(packed).decode("ascii")}},
    }
    if visual:
        surface = tris + [t for poly, z0, z1 in prisms for t in prism_triangles(poly, z0, z1)]
        vertices, indices = _mesh_arrays(surface)
        world["visual"] = {"meshes": [{"name": name, "vertices": vertices,
                                       "indices": indices}]}
    world["_import"] = {"source": source, "cell": cell, "filled": bool(fill),
                        "tool": "tools/import_world.py"}
    report = {
        "triangles": len(tris), "prisms": len(prisms), "world": world_size,
        "model_box": (lo, hi), "grid": grid.shape, "cells": grid.cells, "solid": solid,
        "filled": filled, "packed_bytes": len(packed), "tested": tested,
        "seconds": time.perf_counter() - started, "notes": notes + model.notes,
        "visual_vertices": len(world["visual"]["meshes"][0]["vertices"]) // 3
        if visual else 0,
    }
    return world, report, grid


def write_world(path, world):
    """Write the world file; returns its size in bytes."""
    text = json.dumps(world, separators=(",", ":")) + "\n"
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    Path(path).write_text(text, encoding="utf-8")
    return len(text.encode("utf-8"))


def report_text(report, file_bytes=None):
    nx, ny, nz = report["grid"]
    w, h, c = report["world"]
    lines = [
        f"model:   {report['triangles']} triangles, {report['prisms']} prisms",
        f"world:   {w:g} x {h:g} m, ceiling {c:g} m",
        f"grid:    {nx} x {ny} x {nz} = {report['cells']:,} cells, "
        f"{report['solid']:,} solid ({100.0 * report['solid'] / report['cells']:.1f} %)"
        + (f", {report['filled']:,} of them filled in" if report["filled"] else ""),
        f"memory:  {report['packed_bytes']:,} bytes packed "
        f"({report['cells'] / 1e6:.2f} MB while building)",
        f"visual:  {report['visual_vertices']:,} vertices",
        f"time:    {report['seconds']:.2f} s",
    ]
    if file_bytes is not None:
        lines.append(f"file:    {file_bytes:,} bytes")
    lines += [f"note:    {n}" for n in report["notes"]]
    return "\n".join(lines)


# --- a scenario to fly in the new world ------------------------------------------

DRONE_TYPE = {"commands": "velocity", "radius": 0.3, "max_speed": 5, "max_accel": 4,
              "response_time": 0.2, "drag": 0.1,
              "sensors": {"position_noise": 0.1, "velocity_noise": 0.05,
                          "heading_noise": 0.02},
              "baro_noise": 0.05}


def _free_map(grid, world_size, altitude, radius, clearance):
    """(nx, ny, free bytearray, origin index shift): a top-down map of where a drone
    at `altitude` can be: not within `clearance` of a solid cell in its height band
    or of the world's edge. One map cell per grid cell, from the world corner."""
    cell = grid.cell
    nx = int(math.ceil(world_size[0] / cell - 1e-9))
    ny = int(math.ceil(world_size[1] / cell - 1e-9))
    gx, gy, gz = grid.shape
    shift_x = int(round(grid.origin[0] / cell))
    shift_y = int(round(grid.origin[1] / cell))
    band_lo = altitude - radius - 0.15
    band_hi = altitude + radius + 0.15
    k0 = max(0, int(math.floor((band_lo - grid.origin[2]) / cell)))
    k1 = min(gz - 1, int(math.floor((band_hi - grid.origin[2]) / cell)))
    blocked = bytearray(nx * ny)
    solid = grid.solid
    for ix in range(gx):
        for iy in range(gy):
            base = (ix * gy + iy) * gz
            if k0 <= k1 and 1 in solid[base + k0: base + k1 + 1]:
                mx, my = ix + shift_x, iy + shift_y
                if 0 <= mx < nx and 0 <= my < ny:
                    blocked[mx * ny + my] = 1
    reach = int(math.ceil(clearance / cell))
    free = bytearray(b"\x01") * (nx * ny)
    for mx in range(nx):
        for my in range(ny):
            if (mx < reach or my < reach or mx >= nx - reach or my >= ny - reach):
                free[mx * ny + my] = 0
            if blocked[mx * ny + my]:
                for jx in range(max(0, mx - reach), min(nx, mx + reach + 1)):
                    for jy in range(max(0, my - reach), min(ny, my + reach + 1)):
                        free[jx * ny + jy] = 0
    return nx, ny, free


def _bfs(nx, ny, free, source, eight=False):
    steps = ((1, 0), (-1, 0), (0, 1), (0, -1))
    if eight:
        steps += ((1, 1), (1, -1), (-1, 1), (-1, -1))
    dist = {source: 0}
    parent = {source: None}
    queue = deque([source])
    while queue:
        cx, cy = queue.popleft()
        for dx, dy in steps:
            x, y = cx + dx, cy + dy
            if not (0 <= x < nx and 0 <= y < ny) or not free[x * ny + y] or (x, y) in dist:
                continue
            if dx and dy and not (free[(cx + dx) * ny + cy] and free[cx * ny + cy + dy]):
                continue                                  # no cutting corners
            dist[(x, y)] = dist[(cx, cy)] + 1
            parent[(x, y)] = (cx, cy)
            queue.append((x, y))
    return dist, parent


def _farthest(dist):
    return max(dist, key=lambda p: (dist[p], p))


def _clear(nx, ny, free, a, b, cell):
    ax, ay, bx, by = a[0], a[1], b[0], b[1]
    length = math.hypot(bx - ax, by - ay)
    steps = max(1, int(length * 2))
    for i in range(steps + 1):
        t = i / steps
        x, y = int(round(ax + (bx - ax) * t)), int(round(ay + (by - ay) * t))
        if not (0 <= x < nx and 0 <= y < ny) or not free[x * ny + y]:
            return False
    return True


def _pull(nx, ny, free, path, cell):
    """Fewest corners on the cell path, still seeing each other (string pulling)."""
    out, i = [path[0]], 0
    while i < len(path) - 1:
        j = len(path) - 1
        while j > i + 1 and not _clear(nx, ny, free, path[i], path[j], cell):
            j -= 1
        out.append(path[j])
        i = j
    return out


def make_scenario(world, grid, scenario_name, world_path, altitude=1.5, clearance=0.9,
                  drones=1, radius=0.3, start=None, goal=None):
    """A scenario that flies the world: spawn points at one end of its largest open
    area at `altitude`, waypoints along a route to the far end (or from `start` to
    `goal`, each an (x, y) in metres: the nearest open place is used). The route is
    planned on a top-down map with `clearance` metres of room round every wall."""
    if not re.fullmatch(r"[a-z0-9-]+", scenario_name):
        raise ImportFailure(f"scenario name {scenario_name!r}: use a-z, 0-9 and '-'")
    size = world["size"]
    cell = grid.cell
    world_size = (size["width"], size["height"], size["ceiling"])
    if altitude + radius >= world_size[2]:
        raise ImportFailure(f"--altitude {altitude} is not below the ceiling")
    nx, ny, free = _free_map(grid, world_size, altitude, radius, clearance)
    cells = [(x, y) for x in range(nx) for y in range(ny) if free[x * ny + y]]
    if not cells:
        raise ImportFailure("no open space at that altitude: every place is within "
                            f"{clearance} m of a wall (try a smaller --clearance or "
                            "another --altitude)")
    seen, best = set(), []
    for cell_xy in cells:                                 # the largest open area
        if cell_xy in seen:
            continue
        dist, _ = _bfs(nx, ny, free, cell_xy)
        seen.update(dist)
        if len(dist) > len(best):
            best = list(dist)
    if start is None and goal is None:
        dist0, _ = _bfs(nx, ny, free, best[0])
        a = _farthest(dist0)
        dist_a, _ = _bfs(nx, ny, free, a)
        b = _farthest(dist_a)
    else:
        open_area = set(best)

        def nearest(point, what):
            if point is None:
                raise ImportFailure("give both --start and --goal, or neither")
            x, y = point[0] / cell - 0.5, point[1] / cell - 0.5
            found = min(open_area, key=lambda c: (c[0] - x) ** 2 + (c[1] - y) ** 2)
            if math.hypot(found[0] - x, found[1] - y) * cell > 3.0:
                raise ImportFailure(f"--{what} {point[0]:g} {point[1]:g} is more than 3 m "
                                    "from open space the drones can reach")
            return found
        a, b = nearest(start, "start"), nearest(goal, "goal")

    def spread(origin, how_many, apart=1.3):
        near, _ = _bfs(nx, ny, free, origin)
        chosen = []
        for point in sorted(near, key=lambda p: (near[p], p)):
            if all(math.hypot(point[0] - q[0], point[1] - q[1]) * cell >= apart
                   for q in chosen):
                chosen.append(point)
                if len(chosen) == how_many:
                    return chosen
        raise ImportFailure(f"no room for {how_many} drones at one end of the open area")

    starts, goals = spread(a, drones), spread(b, drones)

    def xy(point):
        return [round((point[0] + 0.5) * cell, 3), round((point[1] + 0.5) * cell, 3)]

    waypoints, length = [], 0.0
    for i, (start, goal) in enumerate(zip(starts, goals)):
        dist, parent = _bfs(nx, ny, free, goal, eight=True)
        if start not in dist:
            raise ImportFailure("a start and its goal are not connected (internal)")
        path, p = [], start
        while p is not None:
            path.append(p)
            p = parent[p]
        path = _pull(nx, ny, free, path, cell)
        length = max(length, sum(math.hypot(q[0] - p[0], q[1] - p[1]) * cell
                                 for p, q in zip(path, path[1:])))
        for point in path[1:]:
            x, y = xy(point)
            waypoints.append({"drone": i, "x": x, "y": y, "z": altitude, "radius": 1.0})
    scenario = {
        "format": 1, "name": scenario_name, "model": 3,
        "tags": {"mission": "path", "world": "imported"},
        "world": {"file": world_path, "ceiling": world_size[2]},
        "control_hz": 50,
        "time_limit": round(length / 2.0 + 30, 1),
        "drone_types": {"quad": DRONE_TYPE},
        "drones": [dict(id=i, type="quad", x=xy(s)[0], y=xy(s)[1], z=altitude, heading=0)
                   for i, s in enumerate(starts)],
        "mission": {"waypoints": waypoints},
        "end": {"on_mission_done": True},
        "pass": {"all_waypoints": True, "max_collisions": 0},
        "_import": {"note": "spawns and route planned by tools/import_world.py",
                    "altitude": altitude, "clearance": clearance},
    }
    return scenario
