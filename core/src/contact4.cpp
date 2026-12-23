// Contact on engine model 4 (docs/model4.md section 6, amendments 16,
// 20 and 24 to 26). The ground and the tops of obstacles are met by points (a
// foot under each rotor hub and the rotor tips), in every substep, by impulses.
#include <algorithm>
#include <cmath>
#include <limits>

#include "geometry.h"
#include "world.h"

namespace aw {
namespace {

const double kTopSlack = 0.01;    // m: a point this far under a top still lands on it
const double kNear = 0.02;        // m, spare for the one test per tick
const double kTouch = 0.001;      // m: this close to a surface is touching it
const double kBounce = 0.3;
const double kBounceSpeed = 0.2;  // m/s, slower than this does not bounce
const double kFriction = 0.5;
const double kRestSpeed = 0.05;   // m/s
const double kRestRate = 0.5;     // rad/s
const double kRestThrust = 0.999; // of the weight
const int64_t kApart = kPhysicsHz / 10;  // ticks without touching between two events
const int kMostAgainst = 32;      // things one drone can bump into in one tick

double dot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
Vec3 cross(Vec3 a, Vec3 b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
Vec3 each(Vec3 m, Vec3 v) { return {m.x * v.x, m.y * v.y, m.z * v.z}; }
Vec3 minus(Vec3 v) { return {-v.x, -v.y, -v.z}; }

// The point of a drone where a bump acts.
struct Side {
    double* vx;
    double* vy;
    double* vz;
    double* rate;
    const model4::Airframe* a = nullptr;
    model4::Mat r;
    Vec3 point;  // body axes, from the centre

    // To the edge of the rotor disc, as far towards `way` as the disc goes.
    void aim(Vec3 way, double radius) {
        const Vec3 b = r.to_body(way);
        const double len = std::sqrt(b.x * b.x + b.y * b.y);
        point = len > 1e-9 ? Vec3{b.x * radius / len, b.y * radius / len, 0.0} : Vec3{};
    }
    Vec3 speed() const {
        const Vec3 turned = r.to_world(cross({rate[0], rate[1], rate[2]}, point));
        return {*vx + turned.x, *vy + turned.y, *vz + turned.z};
    }
    void push(Vec3 u, double j) const {
        *vx += u.x * j / a->mass;
        *vy += u.y * j / a->mass;
        *vz += u.z * j / a->mass;
        const Vec3 turn = cross(point, r.to_body(u));
        rate[0] += a->inverse_inertia.x * turn.x * j;
        rate[1] += a->inverse_inertia.y * turn.y * j;
        rate[2] += a->inverse_inertia.z * turn.z * j;
    }
    // The speed an impulse of size 1 along u gives the point along u.
    double give(Vec3 u) const {
        const Vec3 turn = cross(point, r.to_body(u));
        return 1.0 / a->mass + dot(turn, each(a->inverse_inertia, turn));
    }
};

struct Against {  // something that does not move, touching a drone
    Vec3 n;       // out of it
    double depth;
    int32_t what;
    int64_t other;
    double closing;
};

}  // namespace

// Bumps (amendment 25), once per tick after everyone moved.
void World::bump4() {
    for (size_t i = 0; i < drone_count(); ++i) {
        if (moving4(i)) bump_world4(i);
    }
    if (scenario_.collisions_crash) bump_drones4();
}

bool World::new_bump(size_t i, int32_t what, int64_t other) {
    const int32_t drone = static_cast<int32_t>(i);
    for (Bump& b : state_.bumps) {
        if (b.drone != drone || b.what != what || b.other != other) continue;
        const bool fresh = state_.tick - b.tick > kApart;
        b.tick = state_.tick;
        return fresh;
    }
    for (Bump& b : state_.bumps) {  // reuse an old one
        if (state_.tick - b.tick <= kApart) continue;
        b = {drone, what, other, state_.tick};
        return true;
    }
    state_.bumps.push_back({drone, what, other, state_.tick});
    return true;
}

// Edges, the ceiling, obstacles and solid cells.
void World::bump_world4(size_t i) {
    WorldState& s = state_;
    const DroneType& type = type_of(i);
    const bool live = active(i);
    const bool solid = scenario_.collisions_crash;
    const double radius = type.radius;

    // The ceiling is a height limit, not a thing.
    if (s.z[i] > scenario_.ceiling) {
        s.z[i] = scenario_.ceiling;
        s.vz[i] = std::min(s.vz[i], 0.0);
        if (live && !(s.wall_contact[i] & kWallCeiling)) {
            emit(AW_EV_COLLISION, scenario_.drones[i].id, -1, kHitEdge);
        }
        s.wall_contact[i] |= kWallCeiling;
    } else if (s.z[i] < scenario_.ceiling) {
        s.wall_contact[i] &= static_cast<uint8_t>(~kWallCeiling);
    }

    Against found[kMostAgainst];
    int count = 0;
    const auto add = [&](Vec3 n, double depth, int32_t what, int64_t other) {
        if (count < kMostAgainst) found[count++] = {n, depth, what, other, 0.0};
    };
    const double x = s.x[i], y = s.y[i];
    const double right = scenario_.width - radius, back = scenario_.height - radius;
    if (x < radius) add({1.0, 0.0, 0.0}, radius - x, kHitEdge, 0);
    if (x > right) add({-1.0, 0.0, 0.0}, x - right, kHitEdge, 1);
    if (y < radius) add({0.0, 1.0, 0.0}, radius - y, kHitEdge, 2);
    if (y > back) add({0.0, -1.0, 0.0}, y - back, kHitEdge, 3);
    if (solid) {
        const Vec3 centre = position(i);
        for (size_t k = 0; k < scenario_.obstacles.size(); ++k) {
            Vec3 n;
            double depth = 0.0;
            if (ball_touches(scenario_.obstacles[k], centre, radius, n, depth)) {
                add(n, depth, kHitObstacle, static_cast<int64_t>(k));
            }
        }
        if (!voxels_.empty()) {
            ball_voxels(voxels_, centre, radius,
                        [&](Vec3 n, double depth) { add(n, depth, kHitObstacle, -1); });
        }
    }
    if (count == 0) return;

    Body4& b = s.body[i];
    b.flags = (b.flags | kTouching) & ~kResidualWaiting;
    Side side{&s.vx[i], &s.vy[i], &s.vz[i], b.rate, &frames_[scenario_.drones[i].type],
              model4::matrix({b.q[0], b.q[1], b.q[2], b.q[3]}), {}};

    // All closing speeds are judged before any impulse.
    bool lost = false, fast = false;
    for (int k = 0; k < count; ++k) {
        side.aim(minus(found[k].n), radius);
        found[k].closing = -dot(side.speed(), found[k].n);
    }
    if (live) {
        for (int k = 0; k < count; ++k) {
            const Against& c = found[k];
            const bool hard = solid && c.closing > type.crash_speed;
            const bool fresh = new_bump(i, c.what, c.other);
            bool said = false;  // two cells are one thing
            for (int m = 0; m < k; ++m) {
                said = said || (found[m].what == c.what && found[m].other == c.other);
            }
            if ((fresh || hard || s.failed[i]) && !said) {
                emit(AW_EV_COLLISION, scenario_.drones[i].id, -1, c.what);
            }
            fast = fast || hard;
            lost = lost || hard || s.failed[i];
        }
    }
    if (lost) lose(i, fast ? AW_LOST_CRASH : AW_LOST_FAILURE);

    for (int k = 0; k < count; ++k) {
        const Vec3 n = found[k].n;
        side.aim(minus(n), radius);
        const double closing = -dot(side.speed(), n);
        if (!(closing > 0.0)) continue;
        const double j = (1.0 + (closing > kBounceSpeed ? kBounce : 0.0)) * closing / side.give(n);
        side.push(n, j);
        // Friction, against the sliding left there.
        const Vec3 v = side.speed();
        const double along = dot(v, n);
        const Vec3 slip{v.x - n.x * along, v.y - n.y * along, v.z - n.z * along};
        const double slide = std::sqrt(dot(slip, slip));
        if (!(slide > 1e-12)) continue;
        const Vec3 against{-slip.x / slide, -slip.y / slide, -slip.z / slide};
        side.push(against, std::min(slide / side.give(against), kFriction * j));
    }
    Vec3 moved;  // out along the normals
    for (int k = 0; k < count; ++k) {
        const Vec3 n = found[k].n;
        const double left = found[k].depth - dot(moved, n);
        if (!(left > 0.0)) continue;
        moved = {moved.x + n.x * left, moved.y + n.y * left, moved.z + n.z * left};
    }
    s.x[i] += moved.x;
    s.y[i] += moved.y;
    s.z[i] += moved.z;
}

// Drones against drones. Wrecks do not touch them.
void World::bump_drones4() {
    WorldState& s = state_;
    if (drone_count() < 2) return;
    build_grid(2.0 * max_radius_);
    pairs4_.clear();
    for (size_t i = 0; i < drone_count(); ++i) {
        if (!active(i)) continue;
        const double r = type_of(i).radius;
        grid_.visit(s.x[i], s.y[i], r + max_radius_, [&](size_t j) {
            if (j <= i) return;
            const double dx = s.x[i] - s.x[j], dy = s.y[i] - s.y[j], dz = s.z[i] - s.z[j];
            const double far = std::sqrt(dx * dx + dy * dy + dz * dz);
            const double gap = far - r - type_of(j).radius;
            if (!(gap < 0.0)) return;
            Pair4 p{{s.x[i] + s.x[j], s.y[i] + s.y[j], s.z[i] + s.z[j]}, {1.0, 0.0, 0.0}, -gap, i, j};
            if (far > 1e-12) {
                p.n[0] = dx / far;
                p.n[1] = dy / far;
                p.n[2] = dz / far;
            }
            pairs4_.push_back(p);
        });
    }
    if (pairs4_.empty()) return;
    // By place, not by id: swapped ids give the same flights.
    std::sort(pairs4_.begin(), pairs4_.end(), [](const Pair4& a, const Pair4& b) {
        for (int k = 0; k < 3; ++k) {
            if (a.at[k] != b.at[k]) return a.at[k] < b.at[k];
        }
        return a.i != b.i ? a.i < b.i : a.j < b.j;
    });

    const auto side_of = [&](size_t i) {
        Body4& b = s.body[i];
        return Side{&s.vx[i], &s.vy[i], &s.vz[i], b.rate, &frames_[scenario_.drones[i].type],
                    model4::matrix({b.q[0], b.q[1], b.q[2], b.q[3]}), {}};
    };
    const auto aim = [&](Side& a, Side& b, const Pair4& p) {
        const Vec3 n{p.n[0], p.n[1], p.n[2]};
        a.aim(minus(n), type_of(p.i).radius);
        b.aim(n, type_of(p.j).radius);
    };
    // How fast the two touching points close.
    const auto closing = [&](const Side& a, const Side& b, const Pair4& p) {
        const Vec3 u = a.speed(), v = b.speed();
        return -dot({u.x - v.x, u.y - v.y, u.z - v.z}, {p.n[0], p.n[1], p.n[2]});
    };

    hit4_.clear();
    for (const Pair4& p : pairs4_) {  // judged for all pairs before any impulse
        Side a = side_of(p.i), b = side_of(p.j);
        aim(a, b, p);
        const double c = closing(a, b, p);
        hit4_.push_back({p.i, p.j, c > type_of(p.i).crash_speed});
        hit4_.push_back({p.j, p.i, c > type_of(p.j).crash_speed});
        for (const size_t i : {p.i, p.j}) {
            s.body[i].flags = (s.body[i].flags | kTouching) & ~kResidualWaiting;
        }
    }
    std::sort(hit4_.begin(), hit4_.end(), [](const Hit4& a, const Hit4& b) {
        return a.i != b.i ? a.i < b.i : a.other < b.other;
    });
    // Per drone in id order: a collision per other drone, then lost, once.
    bool fast = false;
    for (size_t k = 0; k < hit4_.size(); ++k) {
        const Hit4& h = hit4_[k];
        const bool fresh = new_bump(h.i, kHitDrone, static_cast<int64_t>(h.other));
        if (fresh || h.fast || s.failed[h.i]) {
            emit(AW_EV_COLLISION, scenario_.drones[h.i].id, scenario_.drones[h.other].id,
                 kHitDrone);
        }
        fast = fast || h.fast;
        if (k + 1 == hit4_.size() || hit4_[k + 1].i != h.i) {
            if (fast || s.failed[h.i]) lose(h.i, fast ? AW_LOST_CRASH : AW_LOST_FAILURE);
            fast = false;
        }
    }

    for (const Pair4& p : pairs4_) {
        Side a = side_of(p.i), b = side_of(p.j);
        aim(a, b, p);
        const Vec3 n{p.n[0], p.n[1], p.n[2]};
        const double c = closing(a, b, p);
        if (c > 0.0) {
            const double j = (1.0 + (c > kBounceSpeed ? kBounce : 0.0)) * c / (a.give(n) + b.give(n));
            a.push(n, j);
            b.push(minus(n), j);
            const Vec3 u = a.speed(), v = b.speed();
            const Vec3 rel{u.x - v.x, u.y - v.y, u.z - v.z};
            const double along = dot(rel, n);
            const Vec3 slip{rel.x - n.x * along, rel.y - n.y * along, rel.z - n.z * along};
            const double slide = std::sqrt(dot(slip, slip));
            if (slide > 1e-12) {
                const Vec3 against{-slip.x / slide, -slip.y / slide, -slip.z / slide};
                const double most = slide / (a.give(against) + b.give(against));
                const double jt = std::min(most, kFriction * j);
                a.push(against, jt);
                b.push(minus(against), jt);
            }
        }
        // Each moves out by the other's share of the mass.
        const double mi = a.a->mass, mj = b.a->mass;
        const double di = p.overlap * mj / (mi + mj), dj = p.overlap * mi / (mi + mj);
        s.x[p.i] += n.x * di;
        s.y[p.i] += n.y * di;
        s.z[p.i] += n.z * di;
        s.x[p.j] -= n.x * dj;
        s.y[p.j] -= n.y * dj;
        s.z[p.j] -= n.z * dj;
    }
}

void World::stand4(size_t i) {
    WorldState& s = state_;
    const model4::Airframe& a = frames_[scenario_.drones[i].type];
    const Body4& b = s.body[i];
    const model4::Mat r = model4::matrix({b.q[0], b.q[1], b.q[2], b.q[3]});
    near_obstacles_.clear();
    if (scenario_.collisions_crash) {
        for (const Obstacle& o : scenario_.obstacles) near_obstacles_.push_back(&o);
    }
    // Tops above the asked height are not stood on: the drone is beside them.
    const double asked = scenario_.drones[i].z + kTopSlack;
    double z = s.z[i];
    for (int p = 0; p < a.rotors; ++p) {  // the feet
        const Vec3 at = r.to_world(a.point[p]);
        z = std::max(z, surface4(s.x[i] + at.x, s.y[i] + at.y, asked) - at.z);
    }
    s.z[i] = z;
}

double World::surface4(double x, double y, double bound) const {
    double top = 0.0;
    for (const Obstacle* o : near_obstacles_) {
        if (o->z1 > top && o->z1 <= bound && inside_shape(*o, {x, y})) top = o->z1;
    }
    if (!voxels_.empty() && scenario_.collisions_crash) {
        top = std::max(top, voxel_top_at(voxels_, x, y, bound));
    }
    return top;
}

bool World::near_surface4(size_t i) {
    const WorldState& s = state_;
    const double reach = frames_[scenario_.drones[i].type].point_reach;
    const double low = s.z[i] - reach - std::max(-s.vz[i], 0.0) * kDt - kNear;
    bool near = low <= 0.0;
    near_obstacles_.clear();  // surface4 reads it
    if (!scenario_.collisions_crash || (scenario_.obstacles.empty() && voxels_.empty())) {
        return near;
    }
    const Vec2 p{s.x[i], s.y[i]};
    const double side = reach + (std::fabs(s.vx[i]) + std::fabs(s.vy[i])) * kDt + kNear;
    const double high = s.z[i] + reach + std::max(s.vz[i], 0.0) * kDt + kNear;
    for (const Obstacle& o : scenario_.obstacles) {
        if (o.z1 >= low && o.z1 <= high && box_near(o, p, side)) near_obstacles_.push_back(&o);
    }
    near = near || !near_obstacles_.empty();
    if (!near && !voxels_.empty()) {
        near = voxel_top_below(voxels_, p, side, high, low, kRestSlack) >
               -std::numeric_limits<double>::infinity();
    }
    return near;
}

// After a substep's motion: impulses at the points that are under a surface and
// move into it, then the drone is lifted until the deepest one is on it
// (amendment 16), and the rest rule (amendment 20).
[[gnu::noinline]] Contact4 World::contact4(size_t i, const model4::Mat& r, Vec3& rate,
                                           const double* start_z, double thrust) {
    WorldState& s = state_;
    const model4::Airframe& a = frames_[scenario_.drones[i].type];
    const int n = 2 * a.rotors;
    Contact4 out;

    Vec3 arm[2 * kMaxRotors];  // the points from the centre, world axes
    double gap[2 * kMaxRotors], top[2 * kMaxRotors];
    double deepest = 0.0;
    for (int p = 0; p < n; ++p) {
        arm[p] = r.to_world(a.point[p]);
        const double x = s.x[i] + arm[p].x, y = s.y[i] + arm[p].y;
        top[p] = surface4(x, y, start_z[p] + kTopSlack);
        gap[p] = s.z[i] + arm[p].z - top[p];
        if (gap[p] < 0.0) {
            out.deep = true;
            deepest = std::max(deepest, -gap[p]);
        }
    }

    if (out.deep) {
        // How fast a point rises or sinks.
        const auto climb = [&](int p) {
            const Vec3 spin = r.to_world(rate);
            return s.vz[i] + spin.x * arm[p].y - spin.y * arm[p].x;
        };
        // An impulse of size j along the world direction u at point p.
        const auto push = [&](int p, Vec3 u, double j) {
            s.vx[i] += u.x * j / a.mass;
            s.vy[i] += u.y * j / a.mass;
            s.vz[i] += u.z * j / a.mass;
            const Vec3 turn = cross(a.point[p], r.to_body(u));
            rate.x += a.inverse_inertia.x * turn.x * j;
            rate.y += a.inverse_inertia.y * turn.y * j;
            rate.z += a.inverse_inertia.z * turn.z * j;
        };
        // The speed an impulse of size 1 along u gives that point along u.
        const auto give = [&](int p, Vec3 u) {
            const Vec3 turn = cross(a.point[p], r.to_body(u));
            return 1.0 / a.mass + dot(turn, each(a.inverse_inertia, turn));
        };

        for (int p = 0; p < n; ++p) {
            if (gap[p] >= 0.0) continue;
            const double into = -climb(p);
            if (into > out.fastest) {
                out.fastest = into;
                out.on_top = top[p] > 0.0;
            }
        }
        const double bounce = -s.vz[i] > kBounceSpeed ? kBounce : 0.0;
        const Vec3 up{0.0, 0.0, 1.0};
        for (int pass = 0; pass < 2; ++pass) {
            for (int p = 0; p < n; ++p) {
                if (gap[p] >= 0.0) continue;
                const double vn = climb(p);
                if (!(vn < 0.0)) continue;
                const double j = -(1.0 + bounce) * vn / give(p, up);
                push(p, up, j);
                // Friction, against the sliding left there.
                const Vec3 spin = r.to_world(rate);
                const Vec3 turned = cross(spin, arm[p]);
                const double sx = s.vx[i] + turned.x, sy = s.vy[i] + turned.y;
                const double slide = std::sqrt(sx * sx + sy * sy);
                if (!(slide > 1e-12)) continue;
                const Vec3 back{-sx / slide, -sy / slide, 0.0};
                push(p, back, std::min(slide / give(p, back), kFriction * j));
            }
        }
        s.z[i] += deepest;
    }

    bool feet = true, tips = true;
    bool down[2 * kMaxRotors];
    for (int p = 0; p < n; ++p) {
        const bool on = down[p] = gap[p] + deepest <= kTouch;
        out.touching = out.touching || on;
        (p < a.rotors ? feet : tips) &= on;
    }
    // On its side: the centre is between the points it lies on (amendment 31).
    const auto between = [&] {
        int count = 0;
        for (int p = 0; p < n; ++p) {
            if (!down[p]) continue;
            ++count;
            bool left = false, right = false;
            for (int o = 0; o < n; ++o) {
                if (!down[o]) continue;
                const double side = arm[p].x * arm[o].y - arm[p].y * arm[o].x;
                left = left || side > 0.0;
                right = right || side < 0.0;
            }
            if (!left || !right) return false;
        }
        return count >= 3;
    };
    if (out.touching && s.vx[i] * s.vx[i] + s.vy[i] * s.vy[i] + s.vz[i] * s.vz[i] <
                              kRestSpeed * kRestSpeed &&
        dot(rate, rate) < kRestRate * kRestRate && thrust < kRestThrust * a.mass * kGravity &&
        (feet || tips || between())) {
        s.vx[i] = s.vy[i] = s.vz[i] = 0.0;
        rate = {};
        out.rest = true;
    }
    return out;
}

}  // namespace aw
