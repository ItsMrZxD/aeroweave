"""Rasterise triangles and prisms into a voxel occupancy grid (docs/p2-spec.md, P2c).

Cell (i, j, k) covers origin + (i, j, k) * cell, half-open: a surface exactly on the
boundary between two cells belongs to the upper one only. A cell is solid where a
triangle passes through it (exact triangle-box test, Akenine-Moller) or a prism's
footprint overlaps it; prisms are filled solid from z0 to z1. `fill_enclosed` also
makes empty cells solid that cannot be reached from outside the grid (closed solids).

Pure standard library: fine for rooms and small buildings; a mesh of 100k triangles
takes minutes. The grid is checked against `max_cells` BEFORE anything is allocated.
"""

import math
from collections import deque

from .readers import ImportFailure

DEFAULT_MAX_CELLS = 40_000_000       # 40 MB of working bytes, 5 MB packed


class Grid:
    """origin (x, y, z), cell (m), shape (nx, ny, nz), solid: bytearray of 0/1 with
    index (ix * ny + iy) * nz + iz (the engine's bit order)."""

    def __init__(self, origin, cell, shape):
        self.origin, self.cell, self.shape = tuple(origin), cell, tuple(shape)
        nx, ny, nz = shape
        self.solid = bytearray(nx * ny * nz)

    @property
    def cells(self):
        nx, ny, nz = self.shape
        return nx * ny * nz

    def count(self):
        return self.solid.count(1)

    def pack(self):
        """The packed bits (engine.pack_voxels order): bit n of byte n // 8 is cell n
        (least significant first)."""
        n = len(self.solid)
        padded = bytes(self.solid) + bytes(-n % 8)
        value = 0
        for j in range(8):
            value |= int.from_bytes(padded[j::8], "little") << j
        return value.to_bytes(len(padded) // 8, "little")


def grid_for(points_min, points_max, cell, max_cells=DEFAULT_MAX_CELLS):
    """A Grid (empty) that covers the box, its origin on a multiple of `cell`.
    Raises ImportFailure, saying how big it would be, if it is over max_cells."""
    origin = tuple(math.floor(lo / cell + 1e-9) * cell for lo in points_min)
    shape = tuple(max(1, int(math.floor((hi - o) / cell - 1e-9)) + 1)
                  for hi, o in zip(points_max, origin))
    cells = shape[0] * shape[1] * shape[2]
    if cells > max_cells:
        raise ImportFailure(
            f"the grid would be {shape[0]} x {shape[1]} x {shape[2]} = {cells:,} cells "
            f"({cells / 1e6:.0f} MB to build, {cells / 8e6:.1f} MB packed), over the "
            f"limit of {max_cells:,}. Use a bigger --cell, a smaller model, or raise "
            "--max-cells if you mean it.")
    return Grid(origin, cell, shape)


def _range(lo, hi, origin, cell, n):
    """Cell indices (first, last) a [lo, hi] interval touches, clamped, or None."""
    first = int(math.floor((lo - origin) / cell))
    last = int(math.floor((hi - origin) / cell))
    if last < 0 or first >= n:
        return None
    return max(first, 0), min(last, n - 1)


def _solid_range(lo, hi, origin, cell, n, delta):
    """_range() for a solid: cells it overlaps by more than a touch."""
    lo, hi = lo + delta, hi - delta
    if lo > hi:
        lo = hi = (lo + hi) / 2
    return _range(lo, hi, origin, cell, n)


def add_triangles(grid, triangles):
    """Mark the cells every triangle passes through. Returns how many cells were
    tested (a progress/cost figure)."""
    (ox, oy, oz), cell = grid.origin, grid.cell
    nx, ny, nz = grid.shape
    solid = grid.solid
    delta = cell * 1e-6
    half = cell / 2.0 - delta / 2             # the box is [lo - d/2, hi - 3d/2]
    tested = 0
    for tri in triangles:
        (ax, ay, az), (bx, by, bz), (cx, cy, cz) = tri
        rx = _range(min(ax, bx, cx), max(ax, bx, cx), ox, cell, nx)
        ry = _range(min(ay, by, cy), max(ay, by, cy), oy, cell, ny)
        rz = _range(min(az, bz, cz), max(az, bz, cz), oz, cell, nz)
        if rx is None or ry is None or rz is None:
            continue
        if rx[0] == rx[1] and ry[0] == ry[1] and rz[0] == rz[1]:
            solid[(rx[0] * ny + ry[0]) * nz + rz[0]] = 1
            continue
        e0 = (bx - ax, by - ay, bz - az)
        e1 = (cx - bx, cy - by, cz - bz)
        e2 = (ax - cx, ay - cy, az - cz)
        normal = (e0[1] * e1[2] - e0[2] * e1[1], e0[2] * e1[0] - e0[0] * e1[2],
                  e0[0] * e1[1] - e0[1] * e1[0])
        # the nine edge x axis directions, as (axis vector, which two vertices span it)
        axes = []
        for e in (e0, e1, e2):
            axes.append((0.0, -e[2], e[1]))          # e x X
            axes.append((e[2], 0.0, -e[0]))          # e x Y
            axes.append((-e[1], e[0], 0.0))          # e x Z
        axes = [a for a in axes if a[0] or a[1] or a[2]]
        plane_r = half * (abs(normal[0]) + abs(normal[1]) + abs(normal[2]))
        for ix in range(rx[0], rx[1] + 1):
            mx = ox + (ix + 0.5) * cell - delta
            for iy in range(ry[0], ry[1] + 1):
                my = oy + (iy + 0.5) * cell - delta
                base = (ix * ny + iy) * nz
                for iz in range(rz[0], rz[1] + 1):
                    if solid[base + iz]:
                        continue
                    mz = oz + (iz + 0.5) * cell - delta
                    tested += 1
                    # vertices relative to the box centre
                    p0 = (ax - mx, ay - my, az - mz)
                    p1 = (bx - mx, by - my, bz - mz)
                    p2 = (cx - mx, cy - my, cz - mz)
                    # triangle plane against the box
                    if abs(normal[0] * p0[0] + normal[1] * p0[1]
                           + normal[2] * p0[2]) > plane_r:
                        continue
                    ok = True
                    for a in axes:
                        d0 = a[0] * p0[0] + a[1] * p0[1] + a[2] * p0[2]
                        d1 = a[0] * p1[0] + a[1] * p1[1] + a[2] * p1[2]
                        d2 = a[0] * p2[0] + a[1] * p2[1] + a[2] * p2[2]
                        r = half * (abs(a[0]) + abs(a[1]) + abs(a[2]))
                        if min(d0, d1, d2) > r or max(d0, d1, d2) < -r:
                            ok = False
                            break
                    if ok:
                        solid[base + iz] = 1
    return tested


def _polygon_overlaps_square(poly, x0, y0, x1, y1):
    """Convex polygon (counter-clockwise or not) against the square [x0,x1] x [y0,y1]."""
    if (max(p[0] for p in poly) < x0 or min(p[0] for p in poly) > x1
            or max(p[1] for p in poly) < y0 or min(p[1] for p in poly) > y1):
        return False
    corners = ((x0, y0), (x1, y0), (x1, y1), (x0, y1))
    n = len(poly)
    for i in range(n):
        ax, ay = poly[i]
        bx, by = poly[(i + 1) % n]
        nx_, ny_ = ay - by, bx - ax                  # edge normal
        if not (nx_ or ny_):
            continue
        low = min(nx_ * px + ny_ * py for px, py in poly)
        high = max(nx_ * px + ny_ * py for px, py in poly)
        sq = [nx_ * px + ny_ * py for px, py in corners]
        if min(sq) > high or max(sq) < low:
            return False
    return True


def add_prisms(grid, prisms):
    """Fill the cells under each prism's footprint, from its z0 to z1 (convex
    footprints; a concave shape: split it)."""
    (ox, oy, oz), cell = grid.origin, grid.cell
    nx, ny, nz = grid.shape
    solid = grid.solid
    delta = cell * 1e-6
    for poly, z0, z1 in prisms:
        rx = _solid_range(min(p[0] for p in poly), max(p[0] for p in poly), ox, cell,
                          nx, delta)
        ry = _solid_range(min(p[1] for p in poly), max(p[1] for p in poly), oy, cell,
                          ny, delta)
        rz = _solid_range(z0, z1, oz, cell, nz, delta)
        if rx is None or ry is None or rz is None:
            continue
        for ix in range(rx[0], rx[1] + 1):
            for iy in range(ry[0], ry[1] + 1):
                x0, y0 = ox + ix * cell, oy + iy * cell
                if _polygon_overlaps_square(poly, x0 + delta, y0 + delta,
                                            x0 + cell - delta, y0 + cell - delta):
                    base = (ix * ny + iy) * nz
                    solid[base + rz[0]: base + rz[1] + 1] = b"\x01" * (rz[1] - rz[0] + 1)


def fill_enclosed(grid):
    """Make every empty cell solid that cannot be reached from outside the grid
    through empty cells (6-connected). Returns how many cells it filled."""
    nx, ny, nz = grid.shape
    solid = grid.solid
    outside = bytearray(len(solid))
    queue = deque()

    def seed(ix, iy, iz):
        n = (ix * ny + iy) * nz + iz
        if not solid[n] and not outside[n]:
            outside[n] = 1
            queue.append((ix, iy, iz))

    for ix in range(nx):
        for iy in range(ny):
            seed(ix, iy, 0)
            seed(ix, iy, nz - 1)
    for ix in range(nx):
        for iz in range(nz):
            seed(ix, 0, iz)
            seed(ix, ny - 1, iz)
    for iy in range(ny):
        for iz in range(nz):
            seed(0, iy, iz)
            seed(nx - 1, iy, iz)
    while queue:
        ix, iy, iz = queue.popleft()
        for dx, dy, dz in ((1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0),
                           (0, 0, 1), (0, 0, -1)):
            jx, jy, jz = ix + dx, iy + dy, iz + dz
            if 0 <= jx < nx and 0 <= jy < ny and 0 <= jz < nz:
                seed(jx, jy, jz)
    filled = 0
    for n in range(len(solid)):
        if not solid[n] and not outside[n]:
            solid[n] = 1
            filled += 1
    return filled
