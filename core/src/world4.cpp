// Engine model 4: a rigid body, four to eight rotors, a flight controller and the
// air around them (docs/model4.md sections 1 to 5, with the amendments of
// section 11). Everything it shares with model 3 (heights, obstacles, sensors,
// radio, faults) is in world.cpp and world3.cpp, contact in contact4.cpp.
//
// Every tick, first for all drones at once (look4), so their order cannot matter:
// the wind at each centre, the downwash of each on the others and what is below
// each rotor. Then per drone (move4): the force estimate takes in the last tick,
// the velocity loop runs once, and per substep
//   1. attitude, rates and mixer, from the state at the start of the substep,
//   2. the motors move to their commands (the lag, exact),
//   3. forces with the mean of the rotor speeds before and after: velocity, then
//      position,
//   4. rotation: the angular momentum of body and rotors changes by the torque,
//      and the torque estimate takes in how that differed from what was expected.
// Settled by amendment 10: rotor 0 (the first one left of the nose) turns
// counter-clockwise seen from above; the wanted collective is the wanted force
// along the drone's own z axis; the motor lag in the gains is motor_tau_up.
// Choices the text still leaves open, so that a second version can match:
//   - the aerodynamic force the velocity loop cancels is taken once per tick, at
//     that tick's attitude and rotor speeds, without the body rates;
//   - the tumbling drag is part of the expected torque (amendment 21 says which
//     rotor terms are);
//   - the wind field is taken at the time the tick starts; the thrust that blows a
//     wake is that of the last substep before it.
#include <algorithm>
#include <cmath>
#include <cstring>

#include "geometry.h"
#include "pmath.h"
#include "rng.h"
#include "vec2.h"
#include "world.h"

namespace aw {
namespace {

const double kTwoPi = 6.283185307179586476925286766559;
const double kYawWeight = 0.4;      // tilt comes before yaw
const double kYawTravel = 1.0;      // m/s of commanded level speed, above: face it
const double kYawSlew = 2.0;        // rad/s
const double kNominalVoltage = 3.8; // V per cell; reported without a battery block
const double kNominalAir = 1.225;   // kg/m^3, where the rotor coefficients hold
const double kLn2 = 0.6931471805599453;
const int    kWaves = 48, kTriples = 16;
const size_t kPoints = kMaxRotors + 1;  // per drone in wake_: the hubs, the centre

// The open voltage of one cell at this charge (section 7).
double open_voltage(double charge) {
    const double at[5] = {0.0, 0.1, 0.4, 0.8, 1.0};
    const double volts[5] = {3.0, 3.5, 3.75, 3.95, 4.2};
    int k = 1;
    while (k < 4 && charge > at[k]) ++k;
    const double share = std::clamp((charge - at[k - 1]) / (at[k] - at[k - 1]), 0.0, 1.0);
    return volts[k - 1] + share * (volts[k] - volts[k - 1]);
}

// Two doubles side by side (SSE2 on x86-64, plain doubles elsewhere): the same
// IEEE operations lane by lane, so the same bits as one at a time.
typedef double Pair __attribute__((vector_size(16)));

// cos(x), from + - * alone, so the same everywhere, and much faster than
// pm::cos: the wind field takes dozens per drone and tick. Within 1e-12 up to
// |x| of a million.
inline Pair wave_cos(Pair x) {
    const double shift = 0x1.8p52;  // adding and taking it away rounds to a whole number
    const Pair turns = (x * 0x1.45f306dc9c883p-3 + shift) - shift;  // x / 2 pi
    // 2 pi in two parts; the first has 33 bits, so turns x it is exact.
    const Pair r = (x - turns * 0x1.921fb54400000p+2) - turns * 0x1.0b4611a626331p-32;
    const Pair a = r < 0.0 ? -r : r;
    const Pair far = a - 0x1.921fb54442d18p+0;  // past a quarter turn: fold back
    const Pair b = far > 0.0 ? 0x1.921fb54442d18p+1 - a : a;
    const Pair z = b * b;
    const Pair p =
        1.0 +
        z * (-1.0 / 2 +
             z * (1.0 / 24 +
                  z * (-1.0 / 720 +
                       z * (1.0 / 40320 +
                            z * (-1.0 / 3628800 +
                                 z * (1.0 / 479001600 +
                                      z * (-1.0 / 87178291200.0 +
                                           z * (1.0 / 20922789888000.0))))))));
    return far > 0.0 ? -p : p;
}

inline Pair pair_at(const std::vector<double>& v, size_t j) {
    Pair p;
    std::memcpy(&p, v.data() + j, sizeof(p));
    return p;
}

// The share of the Dryden energy spectrum, (L k)^4 / (1 + (L k)^2)^3, below L k = x.
double energy_below(double x) {
    const double q = 1.0 + x * x;
    return 4.0 / (3.0 * kTwoPi) *
           (3.0 * pm::atan2(x, 1.0) - x * (5.0 * x * x + 3.0) / (q * q));
}

Vec3 add(Vec3 a, Vec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
double dot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
Vec3 cross(Vec3 a, Vec3 b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
// Only for numbers of an ordinary size.
double size(Vec3 v) { return std::sqrt(dot(v, v)); }

// Each component of v times the matching one of m.
Vec3 each(Vec3 m, Vec3 v) { return {m.x * v.x, m.y * v.y, m.z * v.z}; }

}  // namespace

namespace model4 {

Mat matrix(Quat q) {
    const double xx = q.x * q.x, yy = q.y * q.y, zz = q.z * q.z;
    const double xy = q.x * q.y, xz = q.x * q.z, yz = q.y * q.z;
    const double wx = q.w * q.x, wy = q.w * q.y, wz = q.w * q.z;
    Mat m;
    m.x = {1.0 - 2.0 * (yy + zz), 2.0 * (xy + wz), 2.0 * (xz - wy)};
    m.y = {2.0 * (xy - wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz + wx)};
    m.z = {2.0 * (xz + wy), 2.0 * (yz - wx), 1.0 - 2.0 * (xx + yy)};
    return m;
}

Quat multiply(Quat a, Quat b) {
    return {a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
            a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
            a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
            a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}

Quat normalized(Quat q) {
    const double k = 1.0 / std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    return {q.w * k, q.x * k, q.y * k, q.z * k};
}

Quat yaw_quat(double yaw) { return {pm::cos(0.5 * yaw), 0.0, 0.0, pm::sin(0.5 * yaw)}; }

Quat turn_quat(Vec3 rate, double h) {
    // (half the angle) squared. A substep turns little: then sin(x) / x and
    // cos(x) come from their series, which end below the last bit.
    const double x2 = 0.25 * h * h * dot(rate, rate);
    double s, c;
    if (x2 < 0.01) {
        s = 0.5 * h *
            (1.0 + x2 * (-1.0 / 6 + x2 * (1.0 / 120 + x2 * (-1.0 / 5040 + x2 / 362880))));
        c = 1.0 + x2 * (-1.0 / 2 + x2 * (1.0 / 24 + x2 * (-1.0 / 720 + x2 / 40320)));
    } else {
        const double speed = size(rate);
        const double half = 0.5 * speed * h;
        s = pm::sin(half) / speed;
        c = pm::cos(half);
    }
    return {c, s * rate.x, s * rate.y, s * rate.z};
}

Airframe make_airframe(const DroneType& type, double air_density, double h) {
    const Frame4& k = type.frame;
    Airframe a;
    a.rotors = k.rotors;
    a.mass = type.mass;
    double xx = 0.0, yy = 0.0;
    for (int i = 0; i < a.rotors; ++i) {
        const double angle = (i + 0.5) * kTwoPi / a.rotors;
        const double c = pm::cos(angle), s = pm::sin(angle);
        if (k.arm_x > 0.0) {  // 4 rotors: the two lever arms as given
            a.x[i] = c > 0.0 ? k.arm_x : -k.arm_x;
            a.y[i] = s > 0.0 ? k.arm_y : -k.arm_y;
        } else {
            a.x[i] = k.arm * c;
            a.y[i] = k.arm * s;
        }
        a.spin[i] = i % 2 == 0 ? 1.0 : -1.0;
        xx += a.x[i] * a.x[i];
        yy += a.y[i] * a.y[i];
    }
    // The pseudo-inverse of the ideal allocation: its rows are at right angles to
    // each other for these layouts, so each is just divided by its length.
    for (int i = 0; i < a.rotors; ++i) {
        a.mix_x[i] = a.y[i] / yy;
        a.mix_y[i] = -a.x[i] / xx;
        a.mix_z[i] = -a.spin[i] / (a.rotors * (k.torque_coeff / k.thrust_coeff));
    }
    const double thin = air_density / kNominalAir;
    a.inertia = {k.inertia[0], k.inertia[1], k.inertia[2]};
    a.inverse_inertia = {1.0 / k.inertia[0], 1.0 / k.inertia[1], 1.0 / k.inertia[2]};
    a.kt = k.thrust_coeff * thin;
    a.km = k.torque_coeff * thin;
    a.jr = k.rotor_inertia;
    a.per_kt = a.kt > 0.0 ? 1.0 / a.kt : 0.0;
    a.inflow = a.kt / k.zero_thrust_pitch;
    a.drag = k.rotor_drag * thin;
    a.hover = std::sqrt(a.mass * kGravity / (a.rotors * a.kt));  // infinity in no air
    a.lift = k.translational_lift * thin / a.hover;
    const double discs = a.rotors * 0.5 * kTwoPi * k.rotor_radius * k.rotor_radius;
    a.lift_fade = air_density * discs / (2.0 * a.mass * kGravity);
    a.body_drag = {0.5 * air_density * k.drag_area[0], 0.5 * air_density * k.drag_area[1],
                   0.5 * air_density * k.drag_area[2]};
    const double reach = k.arm + k.rotor_radius;
    a.tumble = 0.5 * air_density * (reach * reach * reach * reach * reach);
    a.min_speed = k.min_rotor_speed;
    a.max_speed = k.max_rotor_speed;
    a.share_up = 1.0 - pm::exp(-h / type.motor_tau_up);
    a.share_down = 1.0 - pm::exp(-h / type.motor_tau_down);

    const double tau = type.motor_tau_up;
    a.k_rate = k.k_rate > 0.0 ? k.k_rate : 1.0 / (2.5 * tau);
    a.k_att = k.k_att > 0.0 ? k.k_att : a.k_rate / 3.0;
    a.kv = k.kv > 0.0 ? k.kv : std::min(1.0 / type.response_time, a.k_att / 1.5);
    a.tan_max_tilt = pm::tan(type.max_tilt);
    a.torque_share = a.share_up;  // T_t = motor_tau_up
    a.force_share = 1.0 - pm::exp(-kDt * a.k_att);
    for (int i = 0; i < a.rotors; ++i) {
        a.roll_arm += 0.5 * std::fabs(a.y[i]);
        a.pitch_arm += 0.5 * std::fabs(a.x[i]);
    }
    a.reach = k.arm;
    for (int i = 0; i < a.rotors; ++i) {
        const double out = 1.0 + k.rotor_radius / std::sqrt(a.x[i] * a.x[i] + a.y[i] * a.y[i]);
        a.point[i] = {a.x[i], a.y[i], -k.skid_height};
        a.point[a.rotors + i] = {a.x[i] * out, a.y[i] * out, 0.0};
    }
    for (int i = 0; i < 2 * a.rotors; ++i) {
        a.point_reach = std::max(a.point_reach, size(a.point[i]));
    }
    a.rotor_radius = k.rotor_radius;
    a.disc_area = discs;
    a.jet = std::sqrt(4.0 * discs / kTwoPi);
    return a;
}

Wrench rotors(const Airframe& a, Vec3 u, Vec3 rate, const double* speed, const RotorAir* air,
              Wrench* clean) {
    Wrench out, plain;
    for (int i = 0; i < a.rotors; ++i) {
        const double x = a.x[i], y = a.y[i], w = speed[i];
        // The hub's velocity through the air: the body's, plus rate x hub.
        const double ux = u.x - air[i].extra.x - rate.z * y;
        const double uy = u.y - air[i].extra.y + rate.z * x;
        const double uz = u.z - air[i].extra.z + rate.x * y - rate.y * x;
        const double level2 = ux * ux + uy * uy;
        const double spun = a.kt * w * w;
        const double lift = a.lift * w * level2 / (1.0 + level2 * a.lift_fade);
        double thrust = air[i].ground * spun - a.inflow * w * uz + lift;
        thrust = std::max(thrust, 0.0) * air[i].health;
        const double fx = -a.drag * w * ux;
        const double fy = -a.drag * w * uy;
        out.force = add(out.force, {fx, fy, thrust});
        out.torque.x += y * thrust;
        out.torque.y -= x * thrust;
        out.torque.z += x * fy - y * fx - a.spin[i] * a.km * w * w * air[i].health;
        out.thrust += thrust;
        if (!clean) continue;
        // The same rotor with nothing from outside: what its owner expects.
        double cx = ux, cy = uy, plain_thrust;
        if (air[i].extra.x == 0.0 && air[i].extra.y == 0.0 && air[i].extra.z == 0.0) {
            plain_thrust = spun - a.inflow * w * uz + lift;
        } else {
            cx = u.x - rate.z * y;
            cy = u.y + rate.z * x;
            const double cz = u.z + rate.x * y - rate.y * x;
            const double still2 = cx * cx + cy * cy;
            plain_thrust = spun - a.inflow * w * cz +
                           a.lift * w * still2 / (1.0 + still2 * a.lift_fade);
        }
        plain_thrust = std::max(plain_thrust, 0.0);
        const double px = -a.drag * w * cx;
        const double py = -a.drag * w * cy;
        plain.force = add(plain.force, {px, py, plain_thrust});
        plain.torque.x += y * plain_thrust;
        plain.torque.y -= x * plain_thrust;
        plain.torque.z += x * py - y * px - a.spin[i] * a.km * w * w;
        plain.thrust += plain_thrust;
    }
    if (clean) *clean = plain;
    return out;
}

Vec3 body_drag(const Airframe& a, Vec3 u) {
    const double speed = size(u);
    return {-a.body_drag.x * speed * u.x, -a.body_drag.y * speed * u.y,
            -a.body_drag.z * speed * u.z};
}

Vec3 tumble_drag(const Airframe& a, Vec3 rate) {
    const double k = -a.tumble * size(rate);
    return {k * rate.x, k * rate.y, k * rate.z};
}

double rotor_momentum(const Airframe& a, const double* speed) {
    double total = 0.0;
    for (int i = 0; i < a.rotors; ++i) total += a.spin[i] * speed[i];
    return a.jr * total;
}

void mix(const Airframe& a, double collective, Vec3 torque, double lo, double hi,
         double* thrust) {
    const int n = a.rotors;
    double tilt[kMaxRotors], yaw[kMaxRotors];  // the roll-pitch and yaw parts
    double base = collective / n;
    bool fits = true;
    for (int i = 0; i < n; ++i) {
        tilt[i] = a.mix_x[i] * torque.x + a.mix_y[i] * torque.y;
        yaw[i] = a.mix_z[i] * torque.z;
        thrust[i] = base + tilt[i] + yaw[i];
        fits = fits && thrust[i] >= lo && thrust[i] <= hi;
    }
    if (fits) return;

    // 1. The largest share of the yaw part that keeps every rotor in range.
    double least = 0.0, most = 1.0;
    bool possible = true;
    for (int i = 0; i < n; ++i) {
        const double rest = base + tilt[i];
        if (yaw[i] > 0.0) {
            least = std::max(least, (lo - rest) / yaw[i]);
            most = std::min(most, (hi - rest) / yaw[i]);
        } else if (yaw[i] < 0.0) {
            least = std::max(least, (hi - rest) / yaw[i]);
            most = std::min(most, (lo - rest) / yaw[i]);
        } else if (rest < lo || rest > hi) {
            possible = false;
        }
    }
    double share = most;

    // 2. No share of it fits: drop yaw and move the collective.
    // 3. Still too wide: shrink roll and pitch.
    double scale = 1.0;
    if (!possible || least > most) {
        share = 0.0;
        double low = tilt[0], high = tilt[0];
        for (int i = 1; i < n; ++i) {
            low = std::min(low, tilt[i]);
            high = std::max(high, tilt[i]);
        }
        if (high - low > hi - lo) {
            scale = (hi - lo) / (high - low);
            low *= scale;
            high *= scale;
        }
        base = std::min(std::max(base, lo - low), hi - high);
    }
    for (int i = 0; i < n; ++i) {
        thrust[i] = std::min(std::max(base + scale * tilt[i] + share * yaw[i], lo), hi);
    }
}

void rotate(const Airframe& a, Quat& q, Mat& at, Vec3& rate, double rotors0, double rotors1,
            Vec3 torque, double h) {
    // Angular momentum of body and rotors, in the world.
    const Mat now = at;
    Vec3 body = each(a.inertia, rate);
    body.z += rotors0;
    const Vec3 momentum = add(now.to_world(body),
                              now.to_world({torque.x * h, torque.y * h, torque.z * h}));
    // The body rate that goes with it at an attitude.
    const auto rate_at = [&](const Mat& frame) {
        Vec3 m = frame.to_body(momentum);
        m.z -= rotors1;
        return each(a.inverse_inertia, m);
    };
    // Turn by the rate at the middle of the substep.
    const Quat half = multiply(q, turn_quat(rate_at(now), 0.5 * h));  // unit to rounding
    q = normalized(multiply(q, turn_quat(rate_at(matrix(half)), h)));
    at = matrix(q);
    rate = rate_at(at);
}

Quat attitude_for(Vec3 axis, double sin_yaw, double cos_yaw) {
    // y = axis x heading (amendment 10); x completes the frame.
    Vec3 y = cross(axis, {cos_yaw, sin_yaw, 0.0});
    const double n = size(y);
    y = {y.x / n, y.y / n, y.z / n};
    const Vec3 x = cross(y, axis);
    // The matrix with these columns, as a quaternion (the largest part first).
    const double m00 = x.x, m10 = x.y, m20 = x.z;
    const double m01 = y.x, m11 = y.y, m21 = y.z;
    const double m02 = axis.x, m12 = axis.y, m22 = axis.z;
    Quat q;
    if (m00 + m11 + m22 > 0.0) {
        const double s = 2.0 * std::sqrt(1.0 + m00 + m11 + m22);
        q = {0.25 * s, (m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s};
    } else if (m00 > m11 && m00 > m22) {
        const double s = 2.0 * std::sqrt(1.0 + m00 - m11 - m22);
        q = {(m21 - m12) / s, 0.25 * s, (m01 + m10) / s, (m02 + m20) / s};
    } else if (m11 > m22) {
        const double s = 2.0 * std::sqrt(1.0 - m00 + m11 - m22);
        q = {(m02 - m20) / s, (m01 + m10) / s, 0.25 * s, (m12 + m21) / s};
    } else {
        const double s = 2.0 * std::sqrt(1.0 - m00 - m11 + m22);
        q = {(m10 - m01) / s, (m02 + m20) / s, (m12 + m21) / s, 0.25 * s};
    }
    return normalized(q);
}

Vec3 rates_towards(Quat q, const Mat& at, Vec3 axis, Quat wanted, double k_att) {
    // The wanted thrust axis as the drone sees it, and the shortest turn there.
    const Vec3 e = at.to_body(axis);
    Quat tilt{0.0, 1.0, 0.0, 0.0};  // exactly upside down: any half turn will do
    if (1.0 + e.z > 1e-9) tilt = normalized({1.0 + e.z, -e.y, e.x, 0.0});
    // What is left after it is a turn about the wanted axis: the yaw part. Only
    // the w and z of conj(q tilt) wanted are needed, the others are nothing.
    const Quat t = multiply(q, tilt);
    double w = t.w * wanted.w + t.x * wanted.x + t.y * wanted.y + t.z * wanted.z;
    double z = t.w * wanted.z - t.x * wanted.y + t.y * wanted.x - t.z * wanted.w;
    if (w < 0.0) {
        w = -w;
        z = -z;
    }
    const double half = kYawWeight * pm::atan2(z, w);
    const double c = pm::cos(half), s = pm::sin(half);
    // tilt (its z is 0) times that turn.
    Quat error{tilt.w * c, tilt.x * c + tilt.y * s, tilt.y * c - tilt.x * s, tilt.w * s};
    if (error.w < 0.0) error = {-error.w, -error.x, -error.y, -error.z};  // the shorter way

    const double gain = 2.0 * k_att;
    return {std::min(std::max(gain * error.x, -kMaxRate), kMaxRate),
            std::min(std::max(gain * error.y, -kMaxRate), kMaxRate),
            std::min(std::max(gain * error.z, -kMaxYawRate), kMaxYawRate)};
}

bool make_wake(const Airframe& a, double thrust, double air_density, Vec3 centre, Vec3 up,
               Vec3 wind_past, Wake& out) {
    if (!(thrust > 0.0) || !(air_density > 0.0)) return false;
    const double speed = 2.0 * std::sqrt(thrust / (2.0 * air_density * a.disc_area));
    const Vec3 down{-up.x, -up.y, -up.z};
    const Vec3 way = add({down.x * speed, down.y * speed, down.z * speed}, wind_past);
    const double n = size(way);
    if (!(n > 0.0)) return false;
    out = {centre, {way.x / n, way.y / n, way.z / n}, down, speed, a.jet};
    return true;
}

Vec3 wake_at(const Wake& w, Vec3 p) {
    const Vec3 d{p.x - w.from.x, p.y - w.from.y, p.z - w.from.z};
    const double s = dot(d, w.axis);
    if (!(s > 0.0 && s < kWakeEnd * w.jet)) return {};
    if (!(w.from.z + s * w.axis.z > 0.0)) return {};  // it stopped at the ground
    const double wide = std::max(0.5 * w.jet, 0.1 * s);
    const double q = std::max(dot(d, d) - s * s, 0.0) / (wide * wide);
    if (q > kWakeCut) return {};
    double speed = w.speed * std::min(1.0, 6.0 * w.jet / s) * pm::exp(-kLn2 * q);
    const double far = (s - 40.0 * w.jet) / ((kWakeEnd - 40.0) * w.jet);
    if (far > 0.0) speed *= 1.0 - far * far * (3.0 - 2.0 * far);  // ends smoothly
    return {w.down.x * speed, w.down.y * speed, w.down.z * speed};
}

double ground_effect(double height, double rotor_radius) {
    const double q = rotor_radius / (4.0 * std::max(height, 0.5 * rotor_radius));
    return 1.0 / (1.0 - q * q);
}

double wind_profile(double z, double z0) {
    if (!(z0 > 0.0)) return 1.0;
    return pm::log((std::max(z, 0.0) + z0) / z0) / pm::log((10.0 + z0) / z0);
}

std::vector<Wave> draw_waves(uint64_t seed, double sigma, double length, double time) {
    double wave_number[kWaves];
    for (int j = 0; j < kWaves; ++j) {
        const double share = (j + 0.5) / kWaves;
        double low = 0.0, high = 1e4;
        for (int step = 0; step < 100; ++step) {
            const double mid = 0.5 * (low + high);
            (energy_below(mid) < share ? low : high) = mid;
        }
        wave_number[j] = low / length;
    }
    const Maths portable{true};
    const double amp = sigma * std::sqrt(6.0 / kWaves);
    std::vector<Wave> out(kWaves);
    for (int t = 0; t < kTriples; ++t) {
        // A rotation at random (Shoemake), its columns the three directions.
        const double u1 = uniform_keyed(seed, kStreamTurbulence, t, 0, 0, 0);
        const double u2 = kTwoPi * uniform_keyed(seed, kStreamTurbulence, t, 0, 0, 1);
        const double u3 = kTwoPi * uniform_keyed(seed, kStreamTurbulence, t, 0, 0, 2);
        const double r1 = std::sqrt(std::max(1.0 - u1, 0.0)), r2 = std::sqrt(u1);
        const Mat m = matrix({r2 * pm::cos(u3), r1 * pm::sin(u2), r1 * pm::cos(u2),
                              r2 * pm::sin(u3)});
        const Vec3 axis[3] = {m.x, m.y, m.z};
        for (int p = 0; p < 3; ++p) {
            const int j = t + kTriples * p;  // one long, one middling, one short wave
            Wave& w = out[static_cast<size_t>(j)];
            const double k = wave_number[j];
            w.k = {axis[p].x * k, axis[p].y * k, axis[p].z * k};
            w.e = axis[(p + 1) % 3];
            w.amp = amp;
            w.phase = kTwoPi * uniform_keyed(seed, kStreamTurbulence, j, 1, 0, 0);
            w.omega = gaussian_pair_keyed(seed, kStreamTurbulence, j, 1, 0, 1, portable).x / time;
        }
    }
    return out;
}

Ripples prepare_waves(const std::vector<Wave>& waves, Vec3 mean) {
    Ripples out;
    out.count = waves.size() + waves.size() % 2;
    for (std::vector<double>* v : {&out.kx, &out.ky, &out.kz, &out.ax, &out.ay, &out.az,
                                   &out.rate, &out.phase}) {
        v->assign(out.count, 0.0);
    }
    for (size_t j = 0; j < waves.size(); ++j) {
        const Wave& w = waves[j];
        out.kx[j] = w.k.x;
        out.ky[j] = w.k.y;
        out.kz[j] = w.k.z;
        out.ax[j] = w.e.x * w.amp;
        out.ay[j] = w.e.y * w.amp;
        out.az[j] = w.e.z * w.amp;
        out.rate[j] = w.omega - dot(w.k, mean);
        out.phase[j] = w.phase;
    }
    return out;
}

Vec3 turbulence(const Ripples& r, const double* tau, Vec3 p) {
    Pair x{}, y{}, z{};
    for (size_t j = 0; j < r.count; j += 2) {
        Pair now;
        std::memcpy(&now, tau + j, sizeof(now));
        const Pair c = wave_cos(pair_at(r.kx, j) * p.x + pair_at(r.ky, j) * p.y +
                                pair_at(r.kz, j) * p.z + now);
        x += pair_at(r.ax, j) * c;
        y += pair_at(r.ay, j) * c;
        z += pair_at(r.az, j) * c;
    }
    return {x[0] + x[1], y[0] + y[1], z[0] + z[1]};
}

}  // namespace model4

using model4::Airframe;
using model4::Mat;
using model4::Quat;

void World::start4() {
    WorldState& s = state_;
    const double h = kDt / scenario_.substeps;
    for (const DroneType& type : scenario_.types) {
        frames_.push_back(model4::make_airframe(type, scenario_.air_density, h));
    }
    s.body.assign(drone_count(), Body4{});
    for (size_t i = 0; i < drone_count(); ++i) {
        const Airframe& a = frames_[scenario_.drones[i].type];
        Body4& b = s.body[i];
        s.heading[i] = std::remainder(s.heading[i], kTwoPi);
        const Quat q = model4::yaw_quat(s.heading[i]);
        b.q[0] = q.w;
        b.q[3] = q.z;
        b.yaw = s.heading[i];
        // Already hovering.
        for (int k = 0; k < a.rotors; ++k) {
            b.rotor[k] = std::min(std::max(a.hover, a.min_speed), a.max_speed);
        }
    }
    const size_t n = drone_count();
    air_.assign(n, Vec3{});
    wake_.assign(n * kPoints, Vec3{});
    in_wake_.assign(n, 0);
    under_.assign(n * kMaxRotors, 0.0);
    wake_at_.assign(n, 0);
    for (size_t i = 0; i < n; ++i) {
        stand4(i);
        battery4(i, false);
    }
    make_waves4();
}

void World::make_waves4() {
    const Wind& wind = scenario_.wind;
    ripple_seed_ = state_.seed;
    const Vec3 mean{wind.steady.x, wind.steady.y, wind.steady_z};
    // Waves given in the scenario stand in for drawn ones.
    if (!wind.waves.empty()) {
        ripples_ = model4::prepare_waves(wind.waves, mean);
    } else if (wind.gust_strength > 0.0) {
        ripples_ = model4::prepare_waves(
            model4::draw_waves(state_.seed, wind.gust_strength, wind.gust_length,
                               wind.gust_time),
            mean);
    }
    ripple_now_.resize(ripples_.count);
    for (size_t j = 0; j < ripples_.count; ++j) {
        ripple_now_[j] = ripples_.rate[j] * time() + ripples_.phase[j];
    }
}

// The steady wind follows the log profile, zones are added as before, and one
// field of waves moves through it all.
Vec3 World::wind4(size_t i) const {
    const Wind& wind = scenario_.wind;
    if (!wind.on || overridden(i, AW_OVR_NO_WIND)) return {};
    const Vec3 p = position(i);
    const double share = model4::wind_profile(p.z, wind.roughness);
    Vec3 total{wind.steady.x * share, wind.steady.y * share, wind.steady_z * share};
    for (const WindZone& zone : wind.zones) {
        if (inside_shape(zone.shape, {p.x, p.y}) && in_height(zone.shape, p.z)) {
            total = add(total, {zone.wind.x, zone.wind.y, zone.wind_z});
        }
    }
    if (ripples_.count == 0) return total;
    return add(total, model4::turbulence(ripples_, ripple_now_.data(), p));
}

// What each drone finds around it at the start of a tick, before any has moved.
void World::look4() {
    const WorldState& s = state_;
    const size_t n = drone_count();
    const double start = static_cast<double>(s.tick - 1) * kDt;
    for (size_t j = 0; j < ripples_.count; ++j) {
        ripple_now_[j] = ripples_.rate[j] * start + ripples_.phase[j];
    }
    for (size_t i = 0; i < n; ++i) {
        if (moving4(i)) air_[i] = wind4(i);
    }
    downwash4();

    // The ground, or the highest top, under each hub (for the ground effect).
    if (scenario_.obstacles.empty() && voxels_.empty()) return;  // under_ stays 0
    for (size_t i = 0; i < n; ++i) {
        if (!moving4(i)) continue;
        const Airframe& a = frames_[scenario_.drones[i].type];
        const Body4& b = s.body[i];
        const Mat r = model4::matrix({b.q[0], b.q[1], b.q[2], b.q[3]});
        near_obstacles_.clear();
        for (const Obstacle& o : scenario_.obstacles) {
            if (box_near(o, {s.x[i], s.y[i]}, a.reach)) near_obstacles_.push_back(&o);
        }
        for (int m = 0; m < a.rotors; ++m) {
            const Vec3 hub = add(position(i), r.to_world({a.x[m], a.y[m], 0.0}));
            double top = 0.0;
            for (const Obstacle* o : near_obstacles_) {
                if (o->z1 <= hub.z && o->z1 > top && inside_shape(*o, {hub.x, hub.y})) {
                    top = o->z1;
                }
            }
            if (!voxels_.empty()) {
                top = std::max(top, voxel_top_below(voxels_, {hub.x, hub.y}, 0.0, hub.z,
                                                    -std::numeric_limits<double>::infinity(),
                                                    kRestSlack));
            }
            under_[i * kMaxRotors + static_cast<size_t>(m)] = top;
        }
    }
}

// The air every drone's rotors and centre get from the others' wakes. The
// wakes are added in the order of where they start, so ids do not matter.
void World::downwash4() {
    const WorldState& s = state_;
    const size_t n = drone_count();
    for (size_t i = 0; i < n; ++i) {
        if (!in_wake_[i]) continue;
        in_wake_[i] = 0;
        std::fill_n(wake_.begin() + static_cast<std::ptrdiff_t>(i * kPoints), kPoints, Vec3{});
    }
    if (n < 2) return;

    wakes_.clear();
    wake_by_.clear();
    double longest = 0.0;  // the largest reach of a drone
    for (size_t i = 0; i < n; ++i) {
        wake_at_[i] = active(i) && !overridden(i, AW_OVR_NO_DOWNWASH) ? 1 : 0;
        if (!active(i)) continue;
        const Airframe& a = frames_[scenario_.drones[i].type];
        longest = std::max(longest, a.reach);
        const Body4& b = s.body[i];
        const Vec3 per_kg{s.thrust_x[i], s.thrust_y[i], s.thrust_z[i]};
        model4::Wake wake;
        if (model4::make_wake(a, size(per_kg) * a.mass, scenario_.air_density, position(i),
                              model4::matrix({b.q[0], b.q[1], b.q[2], b.q[3]}).z,
                              {air_[i].x - s.vx[i], air_[i].y - s.vy[i], air_[i].z - s.vz[i]},
                              wake)) {
            wakes_.push_back(wake);
            wake_by_.push_back(static_cast<uint32_t>(i));
        }
    }
    if (wakes_.empty()) return;

    // By position. The order hardly changes from tick to tick, so it is kept
    // and put right by insertion.
    if (wake_order_.size() != wakes_.size()) {
        wake_order_.resize(wakes_.size());
        for (size_t k = 0; k < wake_order_.size(); ++k) wake_order_[k] = static_cast<uint32_t>(k);
    }
    const auto before = [this](uint32_t p, uint32_t q) {
        const Vec3 a = wakes_[p].from, b = wakes_[q].from;
        if (a.x != b.x) return a.x < b.x;
        if (a.y != b.y) return a.y < b.y;
        if (a.z != b.z) return a.z < b.z;
        return p < q;
    };
    for (size_t k = 1; k < wake_order_.size(); ++k) {
        const uint32_t moving = wake_order_[k];
        size_t at = k;
        for (; at > 0 && before(moving, wake_order_[at - 1]); --at) {
            wake_order_[at] = wake_order_[at - 1];
        }
        wake_order_[at] = moving;
    }

    wake_grid_.build(scenario_.width, scenario_.height, 4.0, s.x, s.y, wake_at_, 1);
    const double widths = std::sqrt(model4::kWakeCut);
    for (const uint32_t k : wake_order_) {
        const model4::Wake& w = wakes_[k];
        const size_t source = wake_by_[k];
        const double length = model4::kWakeEnd * w.jet;
        // How far to the side it still counts, and the box around the whole jet.
        const double side = widths * std::max(0.5 * w.jet, 0.1 * length) + longest;
        const double ax = w.axis.x * length, ay = w.axis.y * length;
        const double half = 0.5 * std::max(std::fabs(ax), std::fabs(ay)) + side;
        wake_grid_.visit(w.from.x + 0.5 * ax, w.from.y + 0.5 * ay, half, [&](size_t j) {
            if (j == source) return;
            const Airframe& a = frames_[scenario_.drones[j].type];
            // Is any of this drone near enough the jet?
            const Vec3 d{s.x[j] - w.from.x, s.y[j] - w.from.y, s.z[j] - w.from.z};
            const double along = dot(d, w.axis);
            if (along + a.reach <= 0.0 || along - a.reach >= length) return;
            const double near =
                widths * std::max(0.5 * w.jet, 0.1 * (along + a.reach)) + a.reach;
            if (dot(d, d) - along * along > near * near) return;

            Vec3* const air = &wake_[j * kPoints];
            const Body4& b = s.body[j];
            const Mat r = model4::matrix({b.q[0], b.q[1], b.q[2], b.q[3]});
            for (int m = 0; m < a.rotors; ++m) {
                air[m] = add(air[m], model4::wake_at(w, add(position(j),
                                                            r.to_world({a.x[m], a.y[m], 0.0}))));
            }
            air[kMaxRotors] = add(air[kMaxRotors], model4::wake_at(w, position(j)));
            in_wake_[j] = 1;
        });
    }
}

// The battery, once per tick (amendment 27): the power the rotors take at their
// speeds now, the pack's voltage under it, and the charge that leaves it. A
// wreck takes nothing. drain: false only reads it, at the start.
void World::battery4(size_t i, bool drain) {
    WorldState& s = state_;
    const Frame4& f = type_of(i).frame;
    const Airframe& a = frames_[scenario_.drones[i].type];
    Body4& b = s.body[i];

    double power = 0.0;
    if (active(i)) {
        for (int m = 0; m < a.rotors; ++m) {
            power += a.km * b.rotor[m] * b.rotor[m] * b.rotor[m] * effects_[i].rotor_health[m];
        }
        power = power / f.efficiency + f.idle_power;
    }
    b.power = power;
    if (!f.battery) {
        b.voltage = kNominalVoltage;
        return;
    }
    const double open = f.cells * open_voltage(s.battery[i]);
    const double left = open * open - 4.0 * f.resistance * power;
    // It cannot give that much: half the open voltage.
    b.voltage = left >= 0.0 ? 0.5 * (open + std::sqrt(left)) : 0.5 * open;
    if (!drain || !active(i)) return;

    const double current = left >= 0.0 ? power / b.voltage : b.voltage / f.resistance;
    s.battery[i] -= open * current * kDt * effects_[i].battery / (f.capacity_wh * 3600.0);
    if (s.battery[i] > 0.0) return;

    s.battery[i] = 0.0;
    b.power = 0.0;
    b.voltage = f.cells * open_voltage(0.0);
    lose(i, AW_LOST_BATTERY);  // it falls from here
}

// A weak motor gives `strength` times the thrust, so sqrt of it times the speed.
// The top speed goes with the pack's voltage, at most 1.1 times (section 7).
double World::rotor_limit(size_t i) const {
    const Frame4& f = type_of(i).frame;
    double top = frames_[scenario_.drones[i].type].max_speed;
    if (f.battery) {
        top *= std::min(state_.body[i].voltage / (kNominalVoltage * f.cells), 1.1);
    }
    return top * std::sqrt(effects_[i].motor);
}

// The aerodynamic force on the drone as its controller works it out (amendment
// 6): body drag, rotor drag, axial inflow and forward lift, from its own numbers,
// true velocity and the true wind, never a wake. World axes, N.
Vec3 World::own_air_force4(size_t i, Vec3 wind) const {
    const WorldState& s = state_;
    const Airframe& a = frames_[scenario_.drones[i].type];
    const Body4& b = s.body[i];
    const Mat r = model4::matrix({b.q[0], b.q[1], b.q[2], b.q[3]});
    const Vec3 u = r.to_body({s.vx[i] - wind.x, s.vy[i] - wind.y, s.vz[i] - wind.z});
    const model4::RotorAir still[kMaxRotors];
    Vec3 force = model4::rotors(a, u, {}, b.rotor, still).force;
    for (int k = 0; k < a.rotors; ++k) force.z -= a.kt * b.rotor[k] * b.rotor[k];
    return r.to_world(add(force, model4::body_drag(a, u)));
}

World::Plan4 World::plan4(size_t i, Vec3 wind) {
    WorldState& s = state_;
    const DroneType& type = type_of(i);
    const Airframe& a = frames_[scenario_.drones[i].type];
    Body4& b = s.body[i];
    Plan4 p;

    if (b.kind == AW_CMD_VELOCITY) {
        // 1. The velocity loop: the command is a velocity over the ground.
        const Vec2 level_set = clamp_length({s.cmd_a[i], s.cmd_b[i]}, type.max_speed);
        const double up_set = std::clamp(s.cmd_c[i], -type.max_descent, type.max_climb);
        const Vec2 level_error = level_set - Vec2{s.vx[i], s.vy[i]};
        const double up_error = up_set - s.vz[i];

        // max_accel limits the response to the error; the drone's own drag and
        // the estimated disturbance are cancelled outside it.
        const Vec3 air = own_air_force4(i, wind);
        Vec2 side = clamp_length(level_error * a.kv, type.max_accel) -
                    Vec2{(air.x + b.force_est[0]) / a.mass, (air.y + b.force_est[1]) / a.mass};
        double up = a.kv * up_error + kGravity - (air.z + b.force_est[2]) / a.mass;
        up = std::max(up, 0.0);  // it cannot push itself down
        // Height comes first, as on model 3: the level part gives way to the
        // tilt limit and then to the thrust limit.
        side = clamp_length(side, up * a.tan_max_tilt);
        const double most = a.rotors * a.kt * a.max_speed * a.max_speed / a.mass;
        if (up >= most) {
            up = most;
            side = {};
        } else {
            side = clamp_length(side, std::sqrt(most * most - up * up));
        }
        p.force = {a.mass * side.x, a.mass * side.y, a.mass * up};
        const double n = size(p.force);
        if (n > 0.0) p.axis = {p.force.x / n, p.force.y / n, p.force.z / n};

        // 2. Yaw: face where it is told to go, if that is fast enough to say.
        if (!type.frame.hold_yaw && length(level_set) > kYawTravel) {
            const double turn =
                std::remainder(pm::atan2(level_set.y, level_set.x) - b.yaw, kTwoPi);
            b.yaw = std::remainder(
                b.yaw + std::clamp(turn, -kYawSlew * kDt, kYawSlew * kDt), kTwoPi);
        }
    } else {
        if (b.kind == AW_CMD_ATTITUDE) {
            // roll, pitch (their tilt cut to max_tilt), yaw rate, thrust.
            const Vec2 lean = clamp_length({s.cmd_a[i], s.cmd_b[i]}, type.max_tilt);
            const double rate = std::clamp(s.cmd_c[i], -model4::kMaxYawRate, model4::kMaxYawRate);
            b.yaw = std::remainder(b.yaw + rate * kDt, kTwoPi);
            const double sr = pm::sin(lean.x), cr = pm::cos(lean.x);
            const double sp = pm::sin(lean.y), cp = pm::cos(lean.y);
            const double forward = sp * cr, left = -sr;
            const double sy = pm::sin(b.yaw), cy = pm::cos(b.yaw);
            p.axis = {cy * forward - sy * left, sy * forward + cy * left, cp * cr};
            p.thrust = std::clamp(b.cmd_d, 0.0, 1.0) * a.rotors * a.kt * a.max_speed * a.max_speed;
        } else {
            b.yaw = s.heading[i];  // nobody holds it: keep it for the way back
        }
    }
    p.wanted = model4::attitude_for(p.axis, pm::sin(b.yaw), pm::cos(b.yaw));
    return p;
}

// Everything it calls is inlined (flatten): it runs for every drone and tick.
[[gnu::flatten]] void World::move4(size_t i) {
    WorldState& s = state_;
    const Airframe& a = frames_[scenario_.drones[i].type];
    Body4& b = s.body[i];
    before_[i] = position(i);

    const Vec3 wind = air_[i];  // at the drone's centre, taken once per tick
    bool powered = active(i) && !s.failed[i];
    const double top = rotor_limit(i);
    const double bottom = std::min(a.min_speed, top);
    const double thrust_low = a.kt * bottom * bottom, thrust_high = a.kt * top * top;

    // The force estimate takes in what the last tick showed, unless the drone
    // was touching something then.
    if (powered && (b.flags & kResidualWaiting)) {
        Vec3 est{b.force_est[0], b.force_est[1], b.force_est[2]};
        est.x += a.force_share * (b.residual[0] - est.x);
        est.y += a.force_share * (b.residual[1] - est.y);
        est.z += a.force_share * (b.residual[2] - est.z);
        const double most = type_of(i).max_accel * a.mass, n = size(est);
        if (n > most) est = {est.x * most / n, est.y * most / n, est.z * most / n};
        b.force_est[0] = est.x;
        b.force_est[1] = est.y;
        b.force_est[2] = est.z;
    }
    b.flags &= ~(kResidualWaiting | kTouching);
    Vec3 torque_est{b.torque_est[0], b.torque_est[1], b.torque_est[2]};
    // The most torque the rotors can give about each axis, to limit its estimate.
    // From the full top speed: only the mixer knows the present one (amendment 28).
    const double idle = std::min(a.min_speed, a.max_speed);
    const double spread = a.kt * a.max_speed * a.max_speed - a.kt * idle * idle;
    const Vec3 torque_most{spread * a.roll_arm, spread * a.pitch_arm,
                           a.kt > 0.0 ? spread * 0.5 * a.rotors * (a.km / a.kt) : 0.0};
    Plan4 plan;
    if (powered) plan = plan4(i, wind);

    // What the others' downwash brings, world axes, fixed for the tick.
    const bool waked = in_wake_[i] != 0;
    const Vec3* const wake = &wake_[i * kPoints];
    const Vec3 centre_wake = waked ? wake[kMaxRotors] : Vec3{};
    b.wake = waked ? size(centre_wake) : 0.0;
    model4::RotorAir around[kMaxRotors];
    const double* const under = &under_[i * kMaxRotors];

    Quat q{b.q[0], b.q[1], b.q[2], b.q[3]};
    Vec3 w{b.rate[0], b.rate[1], b.rate[2]};
    const double h = kDt / scenario_.substeps;
    const Vec3 v_start{s.vx[i], s.vy[i], s.vz[i]};
    Vec3 expected{};  // the force it expects of itself, world, summed over substeps
    double thrust = 0.0;
    Mat r = model4::matrix(q);
    // Ground and tops (section 6): one test for the tick, then every substep.
    const bool near = near_surface4(i);
    double start_z[2 * kMaxRotors];  // of the contact points, as a substep begins
    bool held = false;  // it touched something: the estimates stand still
    for (int k = 0; k < scenario_.substeps; ++k) {
        if (near) {
            for (int p = 0; p < 2 * a.rotors; ++p) {
                const Vec3 at = a.point[p];
                start_z[p] = s.z[i] + r.x.z * at.x + r.y.z * at.y + r.z.z * at.z;
            }
        }
        const Vec3 u = r.to_body({s.vx[i] - wind.x, s.vy[i] - wind.y, s.vz[i] - wind.z});

        // 1. What the motors are told.
        double target[kMaxRotors] = {};  // motors off
        if (powered && b.kind == AW_CMD_MOTORS) {
            const double level[4] = {s.cmd_a[i], s.cmd_b[i], s.cmd_c[i], b.cmd_d};
            for (int m = 0; m < 4; ++m) {  // 4 rotors: the step checked it
                target[m] = bottom + std::clamp(level[m], 0.0, 1.0) * (top - bottom);
            }
        } else if (powered) {
            Vec3 want;
            double collective = 0.0;
            if (b.kind == AW_CMD_RATES) {
                want = {std::clamp(s.cmd_a[i], -model4::kMaxRate, model4::kMaxRate),
                        std::clamp(s.cmd_b[i], -model4::kMaxRate, model4::kMaxRate),
                        std::clamp(s.cmd_c[i], -model4::kMaxYawRate, model4::kMaxYawRate)};
                collective =
                    std::clamp(b.cmd_d, 0.0, 1.0) * a.rotors * a.kt * a.max_speed * a.max_speed;
            } else {
                want = model4::rates_towards(q, r, plan.axis, plan.wanted, a.k_att);
                collective = b.kind == AW_CMD_VELOCITY ? std::max(dot(plan.force, r.z), 0.0)
                                                       : plan.thrust;
            }
            const Vec3 spin_up{a.k_rate * (want.x - w.x), a.k_rate * (want.y - w.y),
                               a.k_rate * (want.z - w.z)};
            Vec3 torque = add(each(a.inertia, spin_up), cross(w, each(a.inertia, w)));
            torque = {torque.x - torque_est.x, torque.y - torque_est.y,
                      torque.z - torque_est.z};
            double share[kMaxRotors];
            model4::mix(a, collective, torque, thrust_low, thrust_high, share);
            for (int m = 0; m < a.rotors; ++m) {
                const double speed = a.kt > 0.0 ? std::sqrt(share[m] * a.per_kt) : bottom;  // no air
                target[m] = std::clamp(speed, bottom, top);
            }
        }

        for (int m = 0; m < a.rotors; ++m) {
            if (effects_[i].rotor_off[m]) target[m] = 0.0;  // it runs down
        }

        // 2. The motors. The forces below use the mean of before and after.
        const double spun = model4::rotor_momentum(a, b.rotor);
        double mean[kMaxRotors];
        for (int m = 0; m < a.rotors; ++m) {
            const double gap = target[m] - b.rotor[m];
            const double step = gap * (gap > 0.0 ? a.share_up : a.share_down);
            mean[m] = b.rotor[m] + 0.5 * step;
            b.rotor[m] += step;
        }

        // 3. Force, then velocity, then position.
        for (int m = 0; m < a.rotors; ++m) {
            const double height = s.z[i] + r.x.z * a.x[m] + r.y.z * a.y[m] - under[m];
            around[m].ground = model4::ground_effect(height, a.rotor_radius);
            if (waked) around[m].extra = r.to_body(wake[m]);
            around[m].health = effects_[i].rotor_health[m];
        }
        model4::Wrench clean;
        const model4::Wrench wrench = model4::rotors(a, u, w, mean, around, &clean);
        // In one substep drag can at most stop it (only absurd types come near).
        const auto drag_at = [&](Vec3 through) {
            Vec3 drag = model4::body_drag(a, through);
            const double pull2 = dot(drag, drag) * h * h;
            const double stop2 = dot(through, through) * a.mass * a.mass;
            if (pull2 > stop2) {
                const double k = std::sqrt(stop2 / pull2);
                drag = {drag.x * k, drag.y * k, drag.z * k};
            }
            return drag;
        };
        const Vec3 drag_still = drag_at(u);
        Vec3 drag = drag_still;
        if (waked) {  // the body feels the wake at its centre
            const Vec3 blown = r.to_body(centre_wake);
            drag = drag_at({u.x - blown.x, u.y - blown.y, u.z - blown.z});
        }
        const Vec3 force = r.to_world(add(wrench.force, drag));
        expected = add(expected, r.to_world(add(clean.force, drag_still)));
        s.vx[i] += force.x / a.mass * h;
        s.vy[i] += force.y / a.mass * h;
        s.vz[i] += (force.z / a.mass - kGravity) * h;
        s.x[i] += s.vx[i] * h;
        s.y[i] += s.vy[i] * h;
        s.z[i] += s.vz[i] * h;

        // 4. Rotation.
        Vec3 damp = model4::tumble_drag(a, w);
        const Vec3 most{a.inertia.x * std::fabs(w.x) / h, a.inertia.y * std::fabs(w.y) / h,
                        a.inertia.z * std::fabs(w.z) / h};
        damp = {std::clamp(damp.x, -most.x, most.x), std::clamp(damp.y, -most.y, most.y),
                std::clamp(damp.z, -most.z, most.z)};
        const Vec3 old = w;
        model4::rotate(a, q, r, w, spun, model4::rotor_momentum(a, b.rotor),
                       add(wrench.torque, damp), h);
        thrust = wrench.thrust;

        if (near) {
            const Contact4 hit = contact4(i, r, w, start_z, wrench.thrust);
            held = held || hit.touching;
            // Too fast is a crash; a dead drone is lost at its first touch. The
            // motors are off from the next substep on (amendment 24).
            if (hit.deep && active(i)) {
                const bool fast = hit.fastest > type_of(i).crash_speed;
                if (fast) {
                    emit(AW_EV_COLLISION, scenario_.drones[i].id, -1,
                         hit.on_top ? kHitObstacle : kHitGround);
                }
                if (fast || s.failed[i]) {
                    lose(i, fast ? AW_LOST_CRASH : AW_LOST_FAILURE);
                    powered = false;
                }
            }
            if (hit.rest && !active(i)) {  // a wreck that lies still stays so
                b.flags |= kResting;
                b.wake = 0.0;
                std::fill(std::begin(b.rotor), std::end(b.rotor), 0.0);
                thrust = 0.0;
                break;
            }
        }

        // The torque estimate: what turned it, less what it expected to.
        if (powered && !held) {
            const Vec3 did = add(each(a.inertia, {(w.x - old.x) / h, (w.y - old.y) / h,
                                                  (w.z - old.z) / h}),
                                 cross(old, each(a.inertia, old)));
            // Amendment 21: with the torque of speeding the rotors up, and their
            // gyroscopic one at the rate the substep began with.
            const double speeding = model4::rotor_momentum(a, b.rotor);  // after
            const Vec3 spinning{0.0, 0.0, 0.5 * (spun + speeding)};     // of the mean speeds
            Vec3 meant = add(clean.torque, damp);
            meant = add(meant, cross(spinning, old));
            meant.z -= (speeding - spun) / h;
            torque_est.x += a.torque_share * (did.x - meant.x - torque_est.x);
            torque_est.y += a.torque_share * (did.y - meant.y - torque_est.y);
            torque_est.z += a.torque_share * (did.z - meant.z - torque_est.z);
            torque_est = {std::clamp(torque_est.x, -torque_most.x, torque_most.x),
                          std::clamp(torque_est.y, -torque_most.y, torque_most.y),
                          std::clamp(torque_est.z, -torque_most.z, torque_most.z)};
        }
    }
    b.q[0] = q.w;
    b.q[1] = q.x;
    b.q[2] = q.y;
    b.q[3] = q.z;
    b.rate[0] = w.x;
    b.rate[1] = w.y;
    b.rate[2] = w.z;
    b.torque_est[0] = torque_est.x;
    b.torque_est[1] = torque_est.y;
    b.torque_est[2] = torque_est.z;
    if (held) b.flags |= kTouching;
    if (powered && !held) {
        const double parts = scenario_.substeps;
        b.residual[0] = a.mass * (s.vx[i] - v_start.x) / kDt - expected.x / parts;
        b.residual[1] = a.mass * (s.vy[i] - v_start.y) / kDt - expected.y / parts;
        b.residual[2] = a.mass * (s.vz[i] - v_start.z) / kDt + a.mass * kGravity -
                        expected.z / parts;
        b.flags |= kResidualWaiting;
    }

    s.thrust_x[i] = r.z.x * thrust / a.mass;  // per kg, world
    s.thrust_y[i] = r.z.y * thrust / a.mass;
    s.thrust_z[i] = r.z.z * thrust / a.mass;
    // Heading: where the nose points. Straight up or down, it keeps the last one.
    if (r.x.x * r.x.x + r.x.y * r.x.y > 1e-12) s.heading[i] = pm::atan2(r.x.y, r.x.x);
}

// The IMU of model 4 (section 8): the specific force over the last control step,
// what the velocity gained less what gravity gave, in the body axes as they are
// now, and the body rates.
void World::sense_imu4(size_t i) {
    WorldState& s = state_;
    ImuState& m = s.imu[i];
    if (active(i)) {
        const double step_time = scenario_.ticks_per_step * kDt;
        Vec3 felt{0.0, 0.0, kGravity};  // at step 0 it sits
        if (s.step_count > 0) {
            felt = add(felt, {(s.vx[i] - m.prev_vx) / step_time,
                              (s.vy[i] - m.prev_vy) / step_time,
                              (s.vz[i] - m.prev_vz) / step_time});
        }
        const Body4& b = s.body[i];
        const Vec3 f = model4::matrix({b.q[0], b.q[1], b.q[2], b.q[3]}).to_body(felt);
        m.ax = f.x;
        m.ay = f.y;
        m.az = f.z;
        m.roll_rate = b.rate[0];
        m.pitch_rate = b.rate[1];
        m.yaw_rate = b.rate[2];
    } else {
        m.ax = m.ay = m.az = m.roll_rate = m.pitch_rate = m.yaw_rate = 0.0;
    }
    m.prev_vx = s.vx[i];
    m.prev_vy = s.vy[i];
    m.prev_vz = s.vz[i];
    add_imu_noise(i);
}

// The tilt is the body's, motors running or not; thrust as a share of the most
// the rotors give at full voltage.
void World::truth3_of4(size_t i, aw_state3& out) const {
    const WorldState& s = state_;
    const Airframe& a = frames_[scenario_.drones[i].type];
    const Body4& b = s.body[i];
    const Mat r = model4::matrix({b.q[0], b.q[1], b.q[2], b.q[3]});
    out.tilt = pm::atan2(pm::hypot(r.z.x, r.z.y), r.z.z);
    const Vec3 per_kg{s.thrust_x[i], s.thrust_y[i], s.thrust_z[i]};
    const double most = a.rotors * a.kt * a.max_speed * a.max_speed;
    out.thrust = most > 0.0 ? std::min(1.0, size(per_kg) * a.mass / most) : 0.0;
}

void World::truth4(aw_state4* out) const {
    for (size_t i = 0; i < drone_count(); ++i) {
        aw_state4 t{};
        t.drone_id = scenario_.drones[i].id;
        t.status = state_.status[i];
        if (model4()) {
            const Body4& b = state_.body[i];
            t.qw = b.q[0];
            t.qx = b.q[1];
            t.qy = b.q[2];
            t.qz = b.q[3];
            t.wx = b.rate[0];
            t.wy = b.rate[1];
            t.wz = b.rate[2];
            double* const speed[kMaxRotors] = {&t.rotor0, &t.rotor1, &t.rotor2, &t.rotor3,
                                               &t.rotor4, &t.rotor5, &t.rotor6, &t.rotor7};
            for (int k = 0; k < kMaxRotors; ++k) *speed[k] = b.rotor[k];
            t.voltage = b.voltage;
            t.power = b.power;
            t.wake = b.wake;
        }
        out[i] = t;
    }
}

int World::rotor_model(int32_t drone_id, const double* airspeed, const double* rates,
                       const double* rotor_speeds, double* force, double* torque,
                       std::string& error) const {
    if (!model4()) {
        error = "aw_rotor_model: the world is not on model 4";
        return AW_ERR_INVALID_ARG;
    }
    const size_t i = index_of(drone_id);
    if (i == drone_count()) {
        error = "aw_rotor_model: unknown drone id " + std::to_string(drone_id);
        return AW_ERR_INVALID_ARG;
    }
    if (!airspeed || !rates || !rotor_speeds || !force || !torque) {
        error = "aw_rotor_model: a pointer is NULL";
        return AW_ERR_INVALID_ARG;
    }
    const Airframe& a = frames_[scenario_.drones[i].type];
    bool fine = true;
    for (int k = 0; k < 3; ++k) {
        fine = fine && std::isfinite(airspeed[k]) && std::isfinite(rates[k]);
    }
    for (int k = 0; k < a.rotors; ++k) {
        fine = fine && std::isfinite(rotor_speeds[k]) && rotor_speeds[k] >= 0.0;
    }
    if (!fine) {
        error = "aw_rotor_model: values must be finite, rotor speeds 0 or more";
        return AW_ERR_INVALID_ARG;
    }
    const Vec3 u{airspeed[0], airspeed[1], airspeed[2]};
    const Vec3 w{rates[0], rates[1], rates[2]};
    const model4::RotorAir around[kMaxRotors];
    const model4::Wrench wrench = model4::rotors(a, u, w, rotor_speeds, around);
    const Vec3 f = add(wrench.force, model4::body_drag(a, u));
    // With the gyroscopic torque of the spinning rotors; not the torque of
    // speeding them up, which needs how fast they change.
    const Vec3 gyro = cross({0.0, 0.0, model4::rotor_momentum(a, rotor_speeds)}, w);
    const Vec3 t = add(add(wrench.torque, model4::tumble_drag(a, w)), gyro);
    force[0] = f.x;
    force[1] = f.y;
    force[2] = f.z;
    torque[0] = t.x;
    torque[1] = t.y;
    torque[2] = t.z;
    return AW_OK;
}

}  // namespace aw
