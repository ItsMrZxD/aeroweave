// Small 2D vector math.
#ifndef AW_VEC2_H
#define AW_VEC2_H

#include <algorithm>
#include <cmath>

namespace aw {

struct Vec2 {
    double x = 0.0;
    double y = 0.0;
};

// A point or direction in 3D (model 3).
struct Vec3 {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

inline Vec2 operator+(Vec2 a, Vec2 b) { return {a.x + b.x, a.y + b.y}; }
inline Vec2 operator-(Vec2 a, Vec2 b) { return {a.x - b.x, a.y - b.y}; }
inline Vec2 operator*(Vec2 v, double s) { return {v.x * s, v.y * s}; }
inline Vec2 operator/(Vec2 v, double s) { return {v.x / s, v.y / s}; }

// Not sqrt(x*x + y*y): that overflows for huge (but finite) velocity commands.
inline double length(Vec2 v) {
    const double big = std::max(std::fabs(v.x), std::fabs(v.y));
    if (big == 0.0) return 0.0;
    const Vec2 u = v / big;
    return big * std::sqrt(u.x * u.x + u.y * u.y);
}

// v scaled down so that its length is at most `limit`.
inline Vec2 clamp_length(Vec2 v, double limit) {
    const double big = std::max(std::fabs(v.x), std::fabs(v.y));
    if (big == 0.0) return v;
    const Vec2 u = v / big;
    const double n = std::sqrt(u.x * u.x + u.y * u.y);
    if (big * n <= limit) return v;
    return (u / n) * limit;
}

}  // namespace aw

#endif  // AW_VEC2_H
