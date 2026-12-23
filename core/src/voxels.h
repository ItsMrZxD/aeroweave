// A voxel occupancy grid (model 3): solid / empty cells on a regular grid, beside
// the obstacle prisms. Rules: docs/guide.md.
//
// Cell (ix, iy, iz) covers [origin + i * cell, origin + (i + 1) * cell] on each axis.
// Bit number ((ix * ny + iy) * nz + iz), row-major x -> y -> z (z runs fastest), is
// bit (n % 8) of byte (n / 8), least significant bit first. 1 = solid.
#ifndef AW_VOXELS_H
#define AW_VOXELS_H

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

#include "vec2.h"

namespace aw {

struct VoxelGrid {
    double ox = 0.0, oy = 0.0, oz = 0.0;  // the corner of cell (0, 0, 0), m
    double cell = 1.0;                    // m
    int nx = 0, ny = 0, nz = 0;
    std::vector<uint8_t> bits;  // packed, see above

    bool empty() const { return bits.empty(); }
    size_t cells() const {
        return static_cast<size_t>(nx) * static_cast<size_t>(ny) * static_cast<size_t>(nz);
    }
    // False outside the grid.
    bool solid(int ix, int iy, int iz) const {
        if (ix < 0 || iy < 0 || iz < 0 || ix >= nx || iy >= ny || iz >= nz) return false;
        const size_t n =
            (static_cast<size_t>(ix) * static_cast<size_t>(ny) + static_cast<size_t>(iy)) *
                static_cast<size_t>(nz) +
            static_cast<size_t>(iz);
        return (bits[n >> 3] >> (n & 7)) & 1u;
    }
};

namespace voxel_detail {

// The index of the cell holding `v` on an axis, clamped to 0..n-1.
inline int cell_of(double v, double origin, double cell, int n) {
    const double t = std::floor((v - origin) / cell);
    if (!(t > 0.0)) return 0;
    if (t >= n) return n - 1;
    return static_cast<int>(t);
}

// Calls body(ix, iy) for every column whose square comes within r of p (touching
// counts, as for obstacles), until it returns true. Returns whether one did.
template <class Body>
bool for_columns(const VoxelGrid& g, Vec2 p, double r, Body body) {
    if (p.x + r < g.ox || p.y + r < g.oy || p.x - r > g.ox + g.nx * g.cell ||
        p.y - r > g.oy + g.ny * g.cell) {
        return false;
    }
    const int x0 = cell_of(p.x - r, g.ox, g.cell, g.nx);
    const int x1 = cell_of(p.x + r, g.ox, g.cell, g.nx);
    const int y0 = cell_of(p.y - r, g.oy, g.cell, g.ny);
    const int y1 = cell_of(p.y + r, g.oy, g.cell, g.ny);
    for (int ix = x0; ix <= x1; ++ix) {
        const double lx = g.ox + ix * g.cell;
        const double dx = p.x - std::clamp(p.x, lx, lx + g.cell);
        for (int iy = y0; iy <= y1; ++iy) {
            const double ly = g.oy + iy * g.cell;
            const double dy = p.y - std::clamp(p.y, ly, ly + g.cell);
            if (dx * dx + dy * dy <= r * r && body(ix, iy)) return true;
        }
    }
    return false;
}

}  // namespace voxel_detail

// True if a drone (vertical cylinder, radius r, half-height r, centre c) touches a
// solid cell. Same rule as a prism: the footprint disc touches the cell's square
// and the heights overlap, where touching a top (within `slack`) is resting on
// it and does not count.
inline bool voxels_touch(const VoxelGrid& g, Vec3 c, double r, double slack) {
    const double low = c.z - r;
    const double high = c.z + r;
    if (low >= g.oz + g.nz * g.cell - slack || high < g.oz) return false;
    // Cells with top above low + slack, and bottom at or below high.
    const int z0 = voxel_detail::cell_of(low + slack, g.oz, g.cell, g.nz);
    const int z1 = voxel_detail::cell_of(high, g.oz, g.cell, g.nz);
    return voxel_detail::for_columns(g, {c.x, c.y}, r, [&](int ix, int iy) {
        for (int iz = z0; iz <= z1; ++iz) {
            if (g.solid(ix, iy, iz)) return true;
        }
        return false;
    });
}

// The highest top of a solid cell under the footprint disc at p (radius r) that
// lies in [least - slack, bound + slack]; -infinity if there is none. A drone
// whose bottom came down from `bound` onto it rests there.
inline double voxel_top_below(const VoxelGrid& g, Vec2 p, double r, double bound, double least,
                              double slack) {
    double best = -std::numeric_limits<double>::infinity();
    // Cell k has its top at oz + (k + 1) * cell.
    const double up = std::floor((bound + slack - g.oz) / g.cell) - 1.0;
    if (up < 0.0) return best;
    const int start = static_cast<int>(std::min(up, static_cast<double>(g.nz - 1)));
    voxel_detail::for_columns(g, p, r, [&](int ix, int iy) {
        for (int iz = start; iz >= 0; --iz) {
            const double top = g.oz + (iz + 1) * g.cell;
            if (top < least - slack) break;
            if (g.solid(ix, iy, iz)) {
                best = std::max(best, top);
                break;
            }
        }
        return false;
    });
    return best;
}

// The highest top of a solid cell under the point (x, y) that is at most `bound`
// and has no solid cell on it; -infinity if there is none.
inline double voxel_top_at(const VoxelGrid& g, double x, double y, double bound) {
    const double none = -std::numeric_limits<double>::infinity();
    if (x < g.ox || y < g.oy || x > g.ox + g.nx * g.cell || y > g.oy + g.ny * g.cell) {
        return none;
    }
    const double up = std::floor((bound - g.oz) / g.cell) - 1.0;
    if (up < 0.0) return none;
    const int ix = voxel_detail::cell_of(x, g.ox, g.cell, g.nx);
    const int iy = voxel_detail::cell_of(y, g.oy, g.cell, g.ny);
    for (int iz = static_cast<int>(std::min(up, static_cast<double>(g.nz - 1))); iz >= 0; --iz) {
        if (g.solid(ix, iy, iz) && !g.solid(ix, iy, iz + 1)) return g.oz + (iz + 1) * g.cell;
    }
    return none;
}

// The top of the solid cells stacked on cell (ix, iy, iz), which is solid.
inline double stack_top(const VoxelGrid& g, int ix, int iy, int iz) {
    while (g.solid(ix, iy, iz + 1)) ++iz;
    return g.oz + (iz + 1) * g.cell;
}

// The solid cells against a ball (centre c, radius r), by the rules of
// ball_touches: body(n, depth) for each, n out of the cell. A face with a solid
// cell on it is not free.
template <class Body>
void ball_voxels(const VoxelGrid& g, Vec3 c, double r, Body body) {
    const double from[3] = {c.x, c.y, c.z};
    const double low[3] = {g.ox, g.oy, g.oz};
    const int count[3] = {g.nx, g.ny, g.nz};
    int first[3], last[3], here[3];
    bool inside = true;
    for (int a = 0; a < 3; ++a) {
        if (from[a] + r < low[a] || from[a] - r > low[a] + count[a] * g.cell) return;
        first[a] = voxel_detail::cell_of(from[a] - r, low[a], g.cell, count[a]);
        last[a] = voxel_detail::cell_of(from[a] + r, low[a], g.cell, count[a]);
        here[a] = voxel_detail::cell_of(from[a], low[a], g.cell, count[a]);
        inside = inside && from[a] >= low[a] && from[a] <= low[a] + count[a] * g.cell;
    }
    if (inside && g.solid(here[0], here[1], here[2])) {  // out by the nearest free face
        if (!(stack_top(g, here[0], here[1], here[2]) > c.z + 0.01)) return;
        double best = std::numeric_limits<double>::infinity();
        double n[3] = {};
        for (int a = 0; a < 3; ++a) {
            for (const int step : {1, -1}) {
                int at[3] = {here[0], here[1], here[2]};
                while (g.solid(at[0], at[1], at[2])) at[a] += step;
                const double face = low[a] + (at[a] + (step < 0 ? 1 : 0)) * g.cell;
                if (a == 2 && at[a] < 0 && !(g.oz > 0.0)) continue;  // the ground
                const double far = std::fabs(face - from[a]);
                if (far < best) {
                    best = far;
                    n[0] = n[1] = n[2] = 0.0;
                    n[a] = step;
                }
            }
        }
        body(Vec3{n[0], n[1], n[2]}, best + r);
        return;
    }
    for (int ix = first[0]; ix <= last[0]; ++ix) {
        for (int iy = first[1]; iy <= last[1]; ++iy) {
            for (int iz = first[2]; iz <= last[2]; ++iz) {
                if (!g.solid(ix, iy, iz)) continue;
                const int at[3] = {ix, iy, iz};
                double d[3];
                bool free_face = true;
                for (int a = 0; a < 3; ++a) {
                    const double start = low[a] + at[a] * g.cell;
                    d[a] = from[a] - std::clamp(from[a], start, start + g.cell);
                    if (d[a] != 0.0) {  // the cell on that side is nearer
                        int next[3] = {ix, iy, iz};
                        next[a] += d[a] > 0.0 ? 1 : -1;
                        free_face = free_face && !g.solid(next[0], next[1], next[2]);
                    }
                }
                if (!free_face) continue;
                const double far = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
                if (!(far < r) || !(stack_top(g, ix, iy, iz) > c.z + 0.01)) continue;
                // far = 0 only for a centre exactly on a face: any way out will do.
                body(far > 1e-12 ? Vec3{d[0] / far, d[1] / far, d[2] / far} : Vec3{0.0, 0.0, 1.0},
                     r - far);
            }
        }
    }
}

// From p in the direction d (length 1) to the first solid cell, by grid traversal
// (Amanatides and Woo). Returns the distance to it, 0 if p is inside a solid cell,
// or `limit` if no cell comes closer.
inline double ray_voxels(const VoxelGrid& g, Vec3 p, Vec3 d, double limit) {
    const double from[3] = {p.x, p.y, p.z};
    const double step[3] = {d.x, d.y, d.z};
    const double low[3] = {g.ox, g.oy, g.oz};
    const int n[3] = {g.nx, g.ny, g.nz};

    // The part of the ray inside the grid's box.
    double enter = 0.0;
    double leave = limit;
    for (int axis = 0; axis < 3; ++axis) {
        const double high = low[axis] + n[axis] * g.cell;
        if (step[axis] == 0.0) {
            if (from[axis] < low[axis] || from[axis] > high) return limit;
            continue;
        }
        double t0 = (low[axis] - from[axis]) / step[axis];
        double t1 = (high - from[axis]) / step[axis];
        if (t0 > t1) std::swap(t0, t1);
        enter = std::max(enter, t0);
        leave = std::min(leave, t1);
    }
    if (!(enter <= leave)) return limit;

    int at[3];
    int move[3];
    double next[3];   // the distance at which the ray leaves the cell on each axis
    double apart[3];  // the distance between two cell borders on each axis
    for (int axis = 0; axis < 3; ++axis) {
        const double here = from[axis] + enter * step[axis];
        at[axis] = voxel_detail::cell_of(here, low[axis], g.cell, n[axis]);
        move[axis] = step[axis] > 0.0 ? 1 : -1;
        if (step[axis] == 0.0) {
            next[axis] = std::numeric_limits<double>::infinity();
            apart[axis] = next[axis];
        } else {
            const double border = low[axis] + (at[axis] + (step[axis] > 0.0 ? 1 : 0)) * g.cell;
            next[axis] = (border - from[axis]) / step[axis];
            apart[axis] = g.cell / std::fabs(step[axis]);
        }
    }

    double t = enter;
    for (;;) {
        if (g.solid(at[0], at[1], at[2])) return t;
        int axis = 0;
        if (next[1] < next[axis]) axis = 1;
        if (next[2] < next[axis]) axis = 2;
        t = next[axis];
        if (!(t <= leave)) return limit;
        at[axis] += move[axis];
        if (at[axis] < 0 || at[axis] >= n[axis]) return limit;
        next[axis] += apart[axis];
    }
}

}  // namespace aw

#endif  // AW_VOXELS_H
