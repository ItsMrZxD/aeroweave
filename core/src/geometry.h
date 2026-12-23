// Obstacles and the "does this disk touch it" tests.
#ifndef AW_GEOMETRY_H
#define AW_GEOMETRY_H

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>
#include <vector>

#include "vec2.h"

namespace aw {

struct Obstacle {
    bool rect = true;
    // The rectangle itself, or the bounding box of a polygon.
    double min_x = 0.0, min_y = 0.0;
    double max_x = 0.0, max_y = 0.0;
    std::vector<Vec2> points;  // polygon corners, in order (empty for a rectangle)
    // The heights it covers (model 3). Models 1 and 2 never set them.
    double z0 = -std::numeric_limits<double>::infinity();
    double z1 = std::numeric_limits<double>::infinity();
};

// True if the height z is within the shape's heights.
inline bool in_height(const Obstacle& o, double z) { return z >= o.z0 && z <= o.z1; }

// Squared distance from p to the segment a-b.
inline double segment_distance2(Vec2 p, Vec2 a, Vec2 b) {
    const Vec2 ab = b - a;
    const Vec2 ap = p - a;
    const double len2 = ab.x * ab.x + ab.y * ab.y;
    double t = len2 > 0.0 ? (ap.x * ab.x + ap.y * ab.y) / len2 : 0.0;
    t = std::clamp(t, 0.0, 1.0);
    const Vec2 d = ap - ab * t;
    return d.x * d.x + d.y * d.y;
}

// Even-odd rule: works for any simple polygon, convex or not.
inline bool inside_polygon(Vec2 p, const std::vector<Vec2>& points) {
    bool inside = false;
    for (size_t i = 0, j = points.size() - 1; i < points.size(); j = i++) {
        const Vec2 a = points[i];
        const Vec2 b = points[j];
        if ((a.y > p.y) != (b.y > p.y) &&
            p.x < a.x + (p.y - a.y) / (b.y - a.y) * (b.x - a.x)) {
            inside = !inside;
        }
    }
    return inside;
}

// True if the disk touches or overlaps the obstacle.
inline bool disk_touches(const Obstacle& o, Vec2 p, double r) {
    if (p.x + r < o.min_x || p.x - r > o.max_x || p.y + r < o.min_y || p.y - r > o.max_y) {
        return false;
    }
    if (o.rect) {
        const double dx = p.x - std::clamp(p.x, o.min_x, o.max_x);
        const double dy = p.y - std::clamp(p.y, o.min_y, o.max_y);
        return dx * dx + dy * dy <= r * r;
    }
    if (inside_polygon(p, o.points)) return true;
    for (size_t i = 0, j = o.points.size() - 1; i < o.points.size(); j = i++) {
        if (segment_distance2(p, o.points[j], o.points[i]) <= r * r) return true;
    }
    return false;
}

// True if the point is in the shape (the edge of a rectangle counts).
inline bool inside_shape(const Obstacle& o, Vec2 p) {
    if (p.x < o.min_x || p.x > o.max_x || p.y < o.min_y || p.y > o.max_y) return false;
    return o.rect || inside_polygon(p, o.points);
}

// True if the shape's bounding box comes within r of p along both axes.
inline bool box_near(const Obstacle& o, Vec2 p, double r) {
    return !(p.x + r < o.min_x || p.x - r > o.max_x || p.y + r < o.min_y || p.y - r > o.max_y);
}

// Rays go from p in the direction d (length 1). Each returns the distance to the
// first hit, 0 if p is already inside, or `limit` if there is no closer one.
inline double ray_shape(const Obstacle& o, Vec2 p, Vec2 d, double limit) {
    if (inside_shape(o, p)) return 0.0;
    if (o.rect) {  // slabs: the ray is inside between `enter` and `leave`
        double enter = 0.0;
        double leave = limit;
        const double from[2] = {p.x, p.y};
        const double step[2] = {d.x, d.y};
        const double low[2] = {o.min_x, o.min_y};
        const double high[2] = {o.max_x, o.max_y};
        for (int axis = 0; axis < 2; ++axis) {
            if (step[axis] == 0.0) {
                if (from[axis] < low[axis] || from[axis] > high[axis]) return limit;
                continue;
            }
            double t0 = (low[axis] - from[axis]) / step[axis];
            double t1 = (high[axis] - from[axis]) / step[axis];
            if (t0 > t1) std::swap(t0, t1);
            enter = std::max(enter, t0);
            leave = std::min(leave, t1);
        }
        return enter <= leave ? enter : limit;
    }
    double best = limit;
    for (size_t i = 0, j = o.points.size() - 1; i < o.points.size(); j = i++) {
        const Vec2 edge = o.points[i] - o.points[j];
        const double den = d.x * edge.y - d.y * edge.x;
        if (den == 0.0) continue;  // parallel: the neighbouring edges catch it
        const Vec2 a = o.points[j] - p;
        const double t = (a.x * edge.y - a.y * edge.x) / den;
        const double u = (a.x * d.y - a.y * d.x) / den;
        // The slack keeps a ray from slipping between two edges at a corner.
        if (t >= 0.0 && t < best && u >= -1e-12 && u <= 1.0 + 1e-12) best = t;
    }
    return best;
}

inline double ray_disk(Vec2 centre, double r, Vec2 p, Vec2 d, double limit) {
    const Vec2 c = centre - p;
    if (c.x * c.x + c.y * c.y <= r * r) return 0.0;
    const double along = c.x * d.x + c.y * d.y;
    if (along <= 0.0) return limit;
    const double side = c.x * d.y - c.y * d.x;
    const double half2 = r * r - side * side;
    if (half2 < 0.0) return limit;
    return std::min(limit, along - std::sqrt(half2));
}

/* ---- A ball against a shape (model 4, amendment 25) ----------------------- */

// The nearest point q of the shape's outline to p, and the outward normal of
// the edge it is on. Returns the distance.
inline double outline_point(const Obstacle& o, Vec2 p, Vec2& q, Vec2& out) {
    const Vec2 box[4] = {{o.min_x, o.min_y}, {o.max_x, o.min_y},
                         {o.max_x, o.max_y}, {o.min_x, o.max_y}};
    const Vec2* at = o.rect ? box : o.points.data();
    const size_t n = o.rect ? 4 : o.points.size();
    double turn = 0.0;  // above 0: the corners go counter-clockwise
    for (size_t i = 0, j = n - 1; i < n; j = i++) turn += at[j].x * at[i].y - at[i].x * at[j].y;
    double best = std::numeric_limits<double>::infinity();
    for (size_t i = 0, j = n - 1; i < n; j = i++) {
        const Vec2 ab = at[i] - at[j];
        const Vec2 ap = p - at[j];
        const double len2 = ab.x * ab.x + ab.y * ab.y;
        if (!(len2 > 0.0)) continue;
        const double t = std::clamp((ap.x * ab.x + ap.y * ab.y) / len2, 0.0, 1.0);
        const Vec2 d = ap - ab * t;
        const double far = d.x * d.x + d.y * d.y;
        if (far < best) {
            best = far;
            q = at[j] + ab * t;
            const double scale = (turn > 0.0 ? 1.0 : -1.0) / std::sqrt(len2);
            out = {ab.y * scale, -ab.x * scale};
        }
    }
    return std::sqrt(best);
}

// True if the ball (centre c, radius r) is in the shape and the shape's top is
// more than 1 cm above the centre (a lower one is met by the contact points).
// n points out of the shape, depth is how far the ball must move along it.
inline bool ball_touches(const Obstacle& o, Vec3 c, double r, Vec3& n, double& depth) {
    if (!(o.z1 > c.z + 0.01)) return false;
    if (c.x + r < o.min_x || c.x - r > o.max_x || c.y + r < o.min_y || c.y - r > o.max_y ||
        c.z + r < o.z0) {
        return false;
    }
    Vec2 q, out;
    const double side = outline_point(o, {c.x, c.y}, q, out);
    const bool within = inside_shape(o, {c.x, c.y});
    if (within && c.z >= o.z0) {  // the centre is inside: the nearest free face
        depth = side;
        n = {out.x, out.y, 0.0};
        if (o.z1 - c.z < depth) {
            depth = o.z1 - c.z;
            n = {0.0, 0.0, 1.0};
        }
        if (o.z0 > 0.0 && c.z - o.z0 < depth) {
            depth = c.z - o.z0;
            n = {0.0, 0.0, -1.0};
        }
        depth += r;
        return true;
    }
    const double dx = within ? 0.0 : c.x - q.x;
    const double dy = within ? 0.0 : c.y - q.y;
    const double dz = std::min(c.z - o.z0, 0.0);
    const double far = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (!(far < r)) return false;
    if (far > 1e-12) {
        n = {dx / far, dy / far, dz / far};
    } else {
        n = {out.x, out.y, 0.0};
    }
    depth = r - far;
    return true;
}

// True if two drone disks overlap (just touching does not count).
inline bool disks_overlap(Vec2 a, double ra, Vec2 b, double rb) {
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    const double r = ra + rb;
    return dx * dx + dy * dy < r * r;
}

/* ---- 3D rays (model 3) ---------------------------------------------------
   From p in the direction d (length 1), with the same returns as above. A ray
   with d.z = 0 gives exactly what the 2D test gives, if the heights match. */

// The shape pulled up from z0 to z1: its sides, top and bottom.
inline double ray_prism(const Obstacle& o, Vec3 p, Vec3 d, double limit) {
    if (d.z == 0.0 && !in_height(o, p.z)) return limit;
    const Vec2 here{p.x, p.y};
    if (inside_shape(o, here) && in_height(o, p.z)) return 0.0;
    if (o.rect) {  // slabs
        double enter = 0.0;
        double leave = limit;
        const double from[3] = {p.x, p.y, p.z};
        const double step[3] = {d.x, d.y, d.z};
        const double low[3] = {o.min_x, o.min_y, o.z0};
        const double high[3] = {o.max_x, o.max_y, o.z1};
        for (int axis = 0; axis < 3; ++axis) {
            if (step[axis] == 0.0) {
                if (from[axis] < low[axis] || from[axis] > high[axis]) return limit;
                continue;
            }
            double t0 = (low[axis] - from[axis]) / step[axis];
            double t1 = (high[axis] - from[axis]) / step[axis];
            if (t0 > t1) std::swap(t0, t1);
            enter = std::max(enter, t0);
            leave = std::min(leave, t1);
        }
        return enter <= leave ? enter : limit;
    }
    double best = limit;
    for (size_t i = 0, j = o.points.size() - 1; i < o.points.size(); j = i++) {  // sides
        const Vec2 edge = o.points[i] - o.points[j];
        const double den = d.x * edge.y - d.y * edge.x;
        if (den == 0.0) continue;
        const Vec2 a = o.points[j] - here;
        const double t = (a.x * edge.y - a.y * edge.x) / den;
        const double u = (a.x * d.y - a.y * d.x) / den;
        if (t >= 0.0 && t < best && u >= -1e-12 && u <= 1.0 + 1e-12 &&
            in_height(o, p.z + t * d.z)) {
            best = t;
        }
    }
    if (d.z != 0.0) {  // bottom and top
        for (const double face : {o.z0, o.z1}) {
            const double t = (face - p.z) / d.z;
            if (t >= 0.0 && t < best && inside_shape(o, {p.x + t * d.x, p.y + t * d.y})) {
                best = t;
            }
        }
    }
    return best;
}

// A drone: a vertical cylinder with radius r and half-height r.
inline double ray_cylinder(Vec3 centre, double r, Vec3 p, Vec3 d, double limit) {
    const Vec2 c{centre.x - p.x, centre.y - p.y};
    const double rise = p.z - centre.z;
    if (d.z == 0.0) {
        if (std::fabs(rise) > r) return limit;
        return ray_disk({centre.x, centre.y}, r, {p.x, p.y}, {d.x, d.y}, limit);
    }
    if (c.x * c.x + c.y * c.y <= r * r && std::fabs(rise) <= r) return 0.0;
    double best = limit;
    const double a = d.x * d.x + d.y * d.y;
    if (a > 0.0) {  // the side
        const double along = c.x * d.x + c.y * d.y;
        const double side = c.x * d.y - c.y * d.x;
        const double disc = a * r * r - side * side;
        if (disc >= 0.0) {
            const double t = (along - std::sqrt(disc)) / a;
            if (t >= 0.0 && t < best && std::fabs(rise + t * d.z) <= r) best = t;
        }
    }
    for (const double face : {centre.z - r, centre.z + r}) {  // bottom and top
        const double t = (face - p.z) / d.z;
        const double dx = t * d.x - c.x;
        const double dy = t * d.y - c.y;
        if (t >= 0.0 && t < best && dx * dx + dy * dy <= r * r) best = t;
    }
    return best;
}

}  // namespace aw

#endif  // AW_GEOMETRY_H
