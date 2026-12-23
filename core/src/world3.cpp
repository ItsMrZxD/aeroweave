// Engine model 3: flight in 3D, the ground and obstacle tops, and the height
// parts of the sensors. Everything shared with models 1 and 2 is in world.cpp.
// Rules: docs/design.md.
//
// Per physics tick: move3 (here), battery, walls and ceiling, touch_surfaces
// (here), then obstacles, drones and the rest as on every model.
#include <algorithm>
#include <cmath>
#include <limits>

#include "geometry.h"
#include "vec2.h"
#include "world.h"

namespace aw {
namespace {

// A drone on a surface stays put while its thrust is less than this share of its
// weight. Below 1 because the lag only closes in on hover thrust.
const double kHoverShare = 0.999;

// The share of the way to its target a first-order lag goes in one tick. Model 3
// only, like lagged_thrust below, so the system's maths.
double lag_share(double tau) {
    return tau > 0.0 ? 1.0 - Maths{}.exp(-kDt / tau) : 1.0;
}

double norm(Vec3 v, const Maths& m) { return m.hypot(m.hypot(v.x, v.y), v.z); }

// What the motors and the attitude loop make of the wanted thrust: its size
// follows as a first-order lag, and so does its direction.
Vec3 lagged_thrust(const DroneType& type, Vec3 now, Vec3 wanted) {
    const Maths m{};
    const double size_now = norm(now, m);
    const double size_wanted = norm(wanted, m);
    const double tau = size_wanted > size_now ? type.motor_tau_up : type.motor_tau_down;
    if (!(tau > 0.0) && !(type.tilt_tau > 0.0)) return wanted;  // no lag at all

    const double size = size_now + (size_wanted - size_now) * lag_share(tau);
    const Vec3 from = size_now > 0.0
                          ? Vec3{now.x / size_now, now.y / size_now, now.z / size_now}
                          : Vec3{0.0, 0.0, 1.0};
    const Vec3 to = size_wanted > 0.0 ? Vec3{wanted.x / size_wanted, wanted.y / size_wanted,
                                             wanted.z / size_wanted}
                                      : from;
    const double share = lag_share(type.tilt_tau);
    Vec3 dir{from.x + (to.x - from.x) * share, from.y + (to.y - from.y) * share,
             from.z + (to.z - from.z) * share};
    const double length_now = norm(dir, m);  // both point up, so it is never 0
    dir = {dir.x / length_now, dir.y / length_now, dir.z / length_now};
    return {dir.x * size, dir.y * size, dir.z * size};
}

}  // namespace

double World::wind_up_at(size_t i) const {
    if (!scenario_.wind.on || overridden(i, AW_OVR_NO_WIND)) return 0.0;
    const Vec2 p{state_.x[i], state_.y[i]};
    double total = scenario_.wind.steady_z;
    for (const WindZone& zone : scenario_.wind.zones) {
        if (inside_shape(zone.shape, p) && in_height(zone.shape, state_.z[i])) {
            total += zone.wind_z;
        }
    }
    return total;  // gusts stay horizontal
}

void World::move3(size_t i) {
    before_[i] = position(i);
    if (state_.failed[i]) {
        fall(i);
    } else if (type_of(i).turn) {
        fly_turn3(i);
    } else {
        fly_multicopter(i);
    }
}

// A point mass with a thrust vector. Semi-implicit Euler.
void World::fly_multicopter(size_t i) {
    WorldState& s = state_;
    const DroneType& type = type_of(i);

    const Vec2 wind = scenario_.wind.on ? wind_at(i) : Vec2{};
    const double wind_up = wind_up_at(i);
    Vec2 v{s.vx[i], s.vy[i]};
    const Vec2 air = v - wind;
    const double air_up = s.vz[i] - wind_up;

    // 1. The wanted acceleration, as on model 2: the command is a velocity over
    // the ground, and the flight controller cancels the drag.
    const Vec2 target = clamp_length({s.cmd_a[i], s.cmd_b[i]}, type.max_speed);
    const double target_up = std::clamp(s.cmd_c[i], -type.max_descent, type.max_climb);
    Vec2 a = (target - v) / type.response_time + air * type.drag;
    a = clamp_length(a, type.max_accel);
    double a_up = (target_up - s.vz[i]) / type.response_time + air_up * type.drag;
    a_up = std::clamp(a_up, -type.max_accel, type.max_accel);

    // 2. The thrust for it, per kg. Altitude comes first: the level part gives
    // way to the tilt limit and then to the thrust limit.
    double up = std::max(a_up + kGravity, 0.0);  // it cannot push itself down
    Vec2 side = clamp_length(a, up * math_.tan(type.max_tilt));
    const double most = type.thrust_ratio * effects_[i].motor * kGravity;
    if (up >= most) {
        up = most;
        side = {};
    } else {
        side = clamp_length(side, std::sqrt(most * most - up * up));
    }

    // 3. The motors and the tilt take a moment.
    const Vec3 f = lagged_thrust(type, {s.thrust_x[i], s.thrust_y[i], s.thrust_z[i]},
                                 {side.x, side.y, up});
    s.thrust_x[i] = f.x;
    s.thrust_y[i] = f.y;
    s.thrust_z[i] = f.z;

    // 4. What really happens: thrust, gravity and drag.
    v = v + (Vec2{f.x, f.y} - air * type.drag) * kDt;
    const Vec2 through = clamp_length(v - wind, type.max_speed);
    v = wind + through;
    air2_[i] = through.x * through.x + through.y * through.y;
    s.vx[i] = v.x;
    s.vy[i] = v.y;
    s.vz[i] += (f.z - kGravity - air_up * type.drag) * kDt;
    s.x[i] += v.x * kDt;
    s.y[i] += v.y * kDt;
    s.z[i] += s.vz[i] * kDt;
    if (length(v) > kHeadingMinSpeed) s.heading[i] = math_.atan2(v.y, v.x);
}

// Fixed-wing style: level flight as on models 1 and 2, and a climb rate through
// the air.
void World::fly_turn3(size_t i) {
    WorldState& s = state_;
    const DroneType& type = type_of(i);
    const double wind_up = wind_up_at(i);  // where it is now, before moving
    move_turn_drone(i);

    const double target = std::clamp(s.cmd_c[i], -type.max_descent, type.max_climb);
    const double max_accel = type.max_accel * effects_[i].motor;
    double climb = s.vz[i] - wind_up;
    climb += std::clamp((target - climb) / type.response_time, -max_accel, max_accel) * kDt;
    s.vz[i] = climb + wind_up;
    s.z[i] += s.vz[i] * kDt;
}

// No thrust: gravity and drag.
void World::fall(size_t i) {
    WorldState& s = state_;
    const DroneType& type = type_of(i);
    const Vec2 wind = scenario_.wind.on ? wind_at(i) : Vec2{};
    const double air_up = s.vz[i] - wind_up_at(i);
    Vec2 v{s.vx[i], s.vy[i]};
    v = v - (v - wind) * (type.drag * kDt);
    s.vx[i] = v.x;
    s.vy[i] = v.y;
    s.vz[i] += (-kGravity - air_up * type.drag) * kDt;
    s.x[i] += v.x * kDt;
    s.y[i] += v.y * kDt;
    s.z[i] += s.vz[i] * kDt;
}

void World::cut_motors(size_t i) {
    WorldState& s = state_;
    s.failed[i] = 1;  // model 4: its motors are told to stop, and run down
    s.speed[i] = 0.0;
    s.thrust_x[i] = 0.0;
    s.thrust_y[i] = 0.0;
    s.thrust_z[i] = 0.0;
}

// The ground, and (with collisions on) the tops of obstacles: a fast arrival is
// a crash, a soft one rests there.
void World::touch_surfaces(size_t i) {
    WorldState& s = state_;
    const DroneType& type = type_of(i);
    const double r = type.radius;

    // The highest top it came down onto in this tick.
    double level = 0.0;
    int surface = kHitGround;
    if (scenario_.collisions_crash && s.vz[i] <= 0.0) {
        const Vec2 p{s.x[i], s.y[i]};
        for (const Obstacle& o : scenario_.obstacles) {
            if (before_[i].z - r >= o.z1 - kRestSlack && s.z[i] - r <= o.z1 + kRestSlack &&
                o.z1 + r > level && disk_touches(o, p, r)) {
                level = o.z1 + r;
                surface = kHitObstacle;
            }
        }
    }
    if (scenario_.collisions_crash && s.vz[i] <= 0.0 && !voxels_.empty()) {
        const Vec2 p{s.x[i], s.y[i]};
        const double top = voxel_top_below(voxels_, p, r, before_[i].z - r, s.z[i] - r, kRestSlack);
        if (top + r > level) {  // -infinity if there is none
            level = top + r;
            surface = kHitObstacle;
        }
    }
    if (surface == kHitGround && !(s.z[i] <= 0.0)) return;

    const bool hard = -s.vz[i] > type.crash_speed;
    s.z[i] = level;
    if (hard) {
        emit(AW_EV_COLLISION, scenario_.drones[i].id, -1, surface);
        lose(i, AW_LOST_CRASH);
        return;
    }
    if (s.failed[i]) {  // it came down gently, but it will not fly again
        lose(i, AW_LOST_FAILURE);
        return;
    }
    s.vz[i] = std::max(s.vz[i], 0.0);
    const double thrust = norm({s.thrust_x[i], s.thrust_y[i], s.thrust_z[i]}, math_);
    if (!type.turn && thrust < kHoverShare * kGravity) {  // standing on it
        s.x[i] = before_[i].x;
        s.y[i] = before_[i].y;
        s.vx[i] = 0.0;
        s.vy[i] = 0.0;
    }
}

double World::surface_below(size_t i) const {
    const double r = type_of(i).radius;
    const Vec2 p{state_.x[i], state_.y[i]};
    double level = 0.0;
    if (scenario_.collisions_crash) {
        for (const Obstacle& o : scenario_.obstacles) {
            if (state_.z[i] - r >= o.z1 - kRestSlack && o.z1 + r > level &&
                disk_touches(o, p, r)) {
                level = o.z1 + r;
            }
        }
        if (!voxels_.empty()) {
            const double top = voxel_top_below(voxels_, p, r, state_.z[i] - r,
                                               -std::numeric_limits<double>::infinity(),
                                               kRestSlack);
            level = std::max(level, top + r);
        }
    }
    return level;
}

// The grid is attached after the world exists, so the first range readings (made
// when the world was built) are made again, from fresh beam streams: the world
// ends up exactly as if the grid had been there from the start.
int World::set_voxels(double ox, double oy, double oz, double cell, int nx, int ny, int nz,
                      const void* bits, int nbytes, std::string& error) {
    constexpr size_t kMaxCells = size_t{1} << 28;  // 32 MiB of bits
    if (!three_d()) {
        error = "aw_set_voxels: the world is not on model 3 or 4";
        return AW_ERR_INVALID_ARG;
    }
    if (state_.tick != 0 || state_.step_count != 0) {
        error = "aw_set_voxels: only before the first step";
        return AW_ERR_INVALID_ARG;
    }
    if (!std::isfinite(ox) || !std::isfinite(oy) || !std::isfinite(oz) ||
        !(cell > 0.0) || !std::isfinite(cell)) {
        error = "aw_set_voxels: origin must be finite and cell above 0";
        return AW_ERR_INVALID_ARG;
    }
    if (nx < 1 || ny < 1 || nz < 1) {
        error = "aw_set_voxels: nx, ny and nz must be at least 1";
        return AW_ERR_INVALID_ARG;
    }
    const size_t cells = static_cast<size_t>(nx) * static_cast<size_t>(ny) * static_cast<size_t>(nz);
    if (cells > kMaxCells) {
        error = "aw_set_voxels: more than 2^28 cells";
        return AW_ERR_INVALID_ARG;
    }
    if (nbytes < 0 || static_cast<size_t>(nbytes) != (cells + 7) / 8 || !bits) {
        error = "aw_set_voxels: bits must hold exactly ceil(nx*ny*nz / 8) bytes";
        return AW_ERR_INVALID_ARG;
    }

    VoxelGrid grid;
    grid.ox = ox;
    grid.oy = oy;
    grid.oz = oz;
    grid.cell = cell;
    grid.nx = nx;
    grid.ny = ny;
    grid.nz = nz;
    const uint8_t* raw = static_cast<const uint8_t*>(bits);
    grid.bits.assign(raw, raw + nbytes);
    for (size_t i = 0; i < drone_count(); ++i) {  // as for obstacles
        bool inside = false;
        if (model4()) {
            ball_voxels(grid, position(i), type_of(i).radius,
                        [&](Vec3, double) { inside = true; });
        } else {
            inside = voxels_touch(grid, position(i), type_of(i).radius, kRestSlack);
        }
        if (inside) {
            error = "aw_set_voxels: drone " + std::to_string(scenario_.drones[i].id) +
                    " starts inside a solid cell";
            return AW_ERR_INVALID_ARG;
        }
    }

    voxels_ = std::move(grid);
    for (size_t i = 0; i < drone_count(); ++i) {
        state_.rng_range[i] = Rng(stream_seed(state_.seed, scenario_.drones[i].id, kStreamRange));
    }
    if (model4()) {  // a drone may now have a foot under a top
        for (size_t i = 0; i < drone_count(); ++i) {
            const double was = state_.z[i];
            stand4(i);
            state_.obs_z[i] += state_.z[i] - was;
            state_.obs_altitude[i] += state_.z[i] - was;
        }
        sense_neighbours();
    }
    sense_ranges3();
    return AW_OK;
}

// The height readings: GPS z, the vertical velocity and the barometer. sense()
// has filled them with the truth. Every draw is keyed.
void World::sense_height(size_t i, bool fresh) {
    WorldState& s = state_;
    const DroneType& type = type_of(i);
    const Effects& fx = effects_[i];
    const int32_t id = scenario_.drones[i].id;
    const double step_time = scenario_.ticks_per_step * kDt;
    const auto draw = [&](int stream) {
        return gaussian_pair_keyed(s.seed, stream, id, 0, s.step_count, 0, math_).x;
    };

    if (s.step_count > 0) {  // the slow errors: no time has passed at step 0
        if (type.position_drift_z > 0.0) {  // Gauss-Markov
            const double time = type.position_drift_time;
            const double kick = type.position_drift_z * std::sqrt(2.0 * step_time / time);
            s.drift_z[i] +=
                -s.drift_z[i] / time * step_time + kick * draw(kStreamHeightDrift);
        }
        if (type.baro_drift > 0.0) {  // random walk
            s.baro_error[i] += type.baro_drift * std::sqrt(step_time) * draw(kStreamBaroDrift);
        }
        s.baro_error[i] += fx.baro_rate * step_time;
    }

    const bool perfect = overridden(i, AW_OVR_PERFECT_ALTITUDE);
    if (fresh && !perfect && !overridden(i, AW_OVR_PERFECT_POSITION)) {
        s.obs_z[i] += draw(kStreamHeightNoise) * (type.position_noise_z * fx.gps_noise);
        s.obs_z[i] += s.drift_z[i];
    }
    if (!overridden(i, AW_OVR_PERFECT_VELOCITY)) {
        s.obs_vz[i] += draw(kStreamClimbNoise) * type.velocity_noise;
        s.obs_vz[i] += s.bias_z[i];
    }
    if (!perfect) {
        s.obs_altitude[i] += draw(kStreamBaro) * type.baro_noise;
        s.obs_altitude[i] += s.baro_error[i];
    }
}

// The IMU: the kinematic acceleration of the last control step (change of the true
// velocity over it, no gravity) in the heading frame (x forward, y left, z up), and
// the turn rates of that frame's yaw and of the thrust vector's lean (roll, pitch)
// over the step. Truth plus keyed noise (none in cheat mode). Nothing has happened
// at step 0, so the readings are 0 then. The noise never feeds into the next step.
void World::sense_imu(size_t i) {
    WorldState& s = state_;
    ImuState& m = s.imu[i];
    const double step_time = scenario_.ticks_per_step * kDt;
    if (model4()) {
        sense_imu4(i);
        return;
    }
    double sn = 0.0, c = 0.0;
    math_.sincos(s.heading[i], sn, c);

    // The lean of the thrust vector, in the heading frame (a turn drone has none).
    double roll = 0.0, pitch = 0.0;
    if (norm({s.thrust_x[i], s.thrust_y[i], s.thrust_z[i]}, math_) > 0.0) {
        const double forward = s.thrust_x[i] * c + s.thrust_y[i] * sn;
        const double left = -s.thrust_x[i] * sn + s.thrust_y[i] * c;
        roll = math_.atan2(-left, s.thrust_z[i]);
        pitch = math_.atan2(forward, s.thrust_z[i]);
    }

    if (s.step_count > 0 && active(i)) {
        const double wx = (s.vx[i] - m.prev_vx) / step_time;
        const double wy = (s.vy[i] - m.prev_vy) / step_time;
        m.ax = wx * c + wy * sn;
        m.ay = -wx * sn + wy * c;
        m.az = (s.vz[i] - m.prev_vz) / step_time;
        m.roll_rate = (roll - m.prev_roll) / step_time;
        m.pitch_rate = (pitch - m.prev_pitch) / step_time;
        m.yaw_rate = std::remainder(s.heading[i] - m.prev_heading, 2.0 * kPi) / step_time;
    } else {
        m.ax = m.ay = m.az = m.roll_rate = m.pitch_rate = m.yaw_rate = 0.0;
    }
    m.prev_vx = s.vx[i];
    m.prev_vy = s.vy[i];
    m.prev_vz = s.vz[i];
    m.prev_heading = s.heading[i];
    m.prev_roll = roll;
    m.prev_pitch = pitch;

    add_imu_noise(i);
}

// Truth plus keyed noise (none in cheat mode). The noise never feeds into the
// next step.
void World::add_imu_noise(size_t i) {
    WorldState& s = state_;
    ImuState& m = s.imu[i];
    const DroneType& type = type_of(i);
    if (!cheat_ && s.step_count > 0 && active(i) &&
        (type.imu_accel_noise > 0.0 || type.imu_gyro_noise > 0.0)) {
        const int32_t id = scenario_.drones[i].id;
        const auto pair = [&](int stream, int k) {
            return gaussian_pair_keyed(s.seed, stream, id, 0, s.step_count, k, math_);
        };
        const Vec2 a01 = pair(kStreamImuAccel, 0);
        const Vec2 a2 = pair(kStreamImuAccel, 1);
        const Vec2 g01 = pair(kStreamImuGyro, 0);
        const Vec2 g2 = pair(kStreamImuGyro, 1);
        m.ax += a01.x * type.imu_accel_noise;
        m.ay += a01.y * type.imu_accel_noise;
        m.az += a2.x * type.imu_accel_noise;
        m.roll_rate += g01.x * type.imu_gyro_noise;
        m.pitch_rate += g01.y * type.imu_gyro_noise;
        m.yaw_rate += g2.x * type.imu_gyro_noise;
    }
}

// The range finder in 3D: rows of the level fan, each tilted by its elevation,
// then one beam down and one up. The beam model is that of sense_ranges. The
// first level row draws from the drone's stream, beams in order, as the 2D fan
// does; every other beam has keyed draws, so adding rows shifts nothing.
void World::sense_ranges3() {
    WorldState& s = state_;
    s.ranges.clear();
    if (!(max_beam_range_ > 0.0)) return;
    build_grid(max_beam_range_ + max_radius_);

    for (size_t i = 0; i < drone_count(); ++i) {
        const DroneType& type = type_of(i);
        const RangeFinder& f = type.range;
        if (!active(i) || f.beams == 0) continue;
        const Vec3 p = position(i);
        const Vec2 here{p.x, p.y};
        const int32_t id = scenario_.drones[i].id;
        find_near(i, f.max_range + max_radius_, true);
        near_obstacles_.clear();
        for (const Obstacle& o : scenario_.obstacles) {
            if (box_near(o, here, f.max_range)) near_obstacles_.push_back(&o);
        }
        const std::vector<int32_t>& dead = dead_beams_[i];
        const bool exact = overridden(i, AW_OVR_PERFECT_RANGE);
        const auto level_row = std::find(type.range_rows.begin(), type.range_rows.end(), 0.0);
        const int stream_row = static_cast<int>(level_row - type.range_rows.begin());
        const int in_rows = type.row_beams();

        for (int beam = 0; beam < type.all_beams(); ++beam) {
            aw_range r{};
            r.drone_id = id;
            r.beam = beam;
            const int row = beam / f.beams;
            Vec3 d;
            if (beam < in_rows) {
                r.angle = -0.5 * f.fov + (beam % f.beams + 0.5) * f.fov / f.beams;
                const double angle = s.heading[i] + r.angle;
                const double elevation = type.range_rows[static_cast<size_t>(row)];
                double rise = 0.0, flat = 0.0, sine = 0.0, cosine = 0.0;
                math_.sincos(elevation, rise, flat);
                math_.sincos(angle, sine, cosine);
                d = {flat * cosine, flat * sine, rise};
            } else {
                const bool down = type.range_down && beam == in_rows;
                d = {0.0, 0.0, down ? -1.0 : 1.0};
            }

            // The first hit: the world's six sides, obstacles, other drones.
            double hit = f.max_range;
            if (d.x > 0.0) hit = std::min(hit, (scenario_.width - p.x) / d.x);
            if (d.x < 0.0) hit = std::min(hit, -p.x / d.x);
            if (d.y > 0.0) hit = std::min(hit, (scenario_.height - p.y) / d.y);
            if (d.y < 0.0) hit = std::min(hit, -p.y / d.y);
            if (d.z > 0.0) hit = std::min(hit, (scenario_.ceiling - p.z) / d.z);
            if (d.z < 0.0) hit = std::min(hit, -p.z / d.z);
            hit = std::max(hit, 0.0);
            for (const Obstacle* o : near_obstacles_) hit = ray_prism(*o, p, d, hit);
            if (!voxels_.empty()) hit = ray_voxels(voxels_, p, d, hit);
            for (const size_t j : near_) {
                hit = ray_cylinder(position(j), type_of(j).radius, p, d, hit);
            }

            r.distance = hit;
            if (!cheat_) {
                const bool keyed = beam >= in_rows || row != stream_row;
                const uint64_t key =
                    keyed ? keyed_base(s.seed, kStreamRangeRows, id, beam, s.step_count) : 0;
                Rng& rng = s.rng_range[i];
                const auto uniform = [&](int k) {
                    return keyed ? unit_interval(keyed_draw(key, k)) : rng.uniform();
                };
                const double u = uniform(0);
                if (u <= f.p_short) {
                    r.distance = uniform(1) * hit;
                } else if (u <= f.p_short + f.p_max) {
                    r.distance = f.max_range;
                } else if (u <= f.p_short + f.p_max + f.p_rand) {
                    r.distance = uniform(1) * f.max_range;
                } else {
                    const double n = keyed ? gaussian_pair_from(keyed_draw(key, 2), math_).x
                                           : rng.gaussian_pair(math_).x;
                    r.distance = std::clamp(hit + n * f.noise, 0.0, f.max_range);
                }
            }
            for (const Burst& b : bursts_[i]) {  // a ghost obstacle on three beams
                if (b.beam >= type.all_beams()) continue;
                if (b.beam >= in_rows) {  // the down or up beam: only that one
                    if (b.beam == beam) r.distance = b.strength * hit;
                } else if (beam < in_rows && b.beam / f.beams == row) {  // round its row
                    const int after = (beam % f.beams - b.beam % f.beams + f.beams) % f.beams;
                    if (after <= 1 || after == f.beams - 1) r.distance = b.strength * hit;
                }
            }
            if (std::find(dead.begin(), dead.end(), beam) != dead.end()) r.distance = -1.0;
            if (exact) r.distance = hit;  // the draws above are thrown away
            s.ranges.push_back(r);
        }
    }
}

}  // namespace aw
