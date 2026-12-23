// World stepping: physics v1, walls, collisions, waypoints, end conditions,
// sensors. Radio is in radio.cpp, snapshots in snapshot.cpp.
// Rules: docs/design.md. Faults are in faults.cpp.
#include "world.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <type_traits>
#include <utility>

#include "geometry.h"
#include "vec2.h"

namespace aw {
namespace {

const double kBankMinSpeed = 0.1;   // m/s, slower counts as this fast

// Angle in (-pi, pi].
double wrap_angle(double a) {
    a = std::remainder(a, 2.0 * kPi);
    return a <= -kPi ? a + 2.0 * kPi : a;
}

// One axis of the wall rule. `low` and `high` are the lowest and highest allowed
// centre positions. A set bit in `contact` means the drone has not left that edge
// since it was reported. Returns how many edges were touched just now (0 or 1).
int wall_axis(double& pos, double& vel, double low, double high, uint8_t low_bit,
              uint8_t high_bit, uint8_t& contact) {
    int new_touches = 0;
    if (pos < low) {
        pos = low;
        if (vel < 0.0) vel = 0.0;
        if (!(contact & low_bit)) ++new_touches;
        contact |= low_bit;
    } else if (pos > low) {
        contact &= static_cast<uint8_t>(~low_bit);  // left the edge
    }
    if (pos > high) {
        pos = high;
        if (vel > 0.0) vel = 0.0;
        if (!(contact & high_bit)) ++new_touches;
        contact |= high_bit;
    } else if (pos < high) {
        contact &= static_cast<uint8_t>(~high_bit);
    }
    return new_touches;
}

// The 2D part of a 3D observation.
aw_obs flat(const aw_obs3& o) {
    aw_obs out{};
    out.drone_id = o.drone_id;
    out.flags = o.flags & ~AW_OBS_ALTITUDE;
    out.x = o.x;
    out.y = o.y;
    out.vx = o.vx;
    out.vy = o.vy;
    out.heading = o.heading;
    out.battery = o.battery;
    return out;
}

// A command as the engine keeps it: kind AW_CMD_NONE, _VELOCITY or _TURN, with
// c = 0 unless it is a 3D one in a 3D world. Other kinds are left as they are;
// the model 4 ones (5 to 7) keep all four numbers.
aw_command3 as_command3(const aw_command& c, bool) {
    return {c.drone_id, c.kind, c.a, c.b, 0.0, 0.0};
}

aw_command3 as_command3(const aw_command3& c, bool three_d) {
    aw_command3 out{c.drone_id, c.kind, c.a, c.b, 0.0, 0.0};
    if (c.kind == AW_CMD_VELOCITY3) out.kind = AW_CMD_VELOCITY;
    if (c.kind == AW_CMD_TURN3) out.kind = AW_CMD_TURN;
    if (three_d && (c.kind == AW_CMD_VELOCITY3 || c.kind == AW_CMD_TURN3)) out.c = c.c;
    if (c.kind >= AW_CMD_ATTITUDE && c.kind <= AW_CMD_MOTORS) {
        out.c = c.c;
        out.d = c.d;
    }
    return out;
}

}  // namespace

World::World(Scenario scenario, uint64_t seed, bool cheat)
    : scenario_(std::move(scenario)), cheat_(cheat), math_{scenario_.model == 4} {
    const size_t n = drone_count();
    WorldState& s = state_;
    s.seed = seed;
    air2_.assign(n, 0.0);
    msg_no_.assign(n, 0);
    s.vx.assign(n, 0.0);
    s.vy.assign(n, 0.0);
    s.speed.assign(n, 0.0);
    s.cmd_a.assign(n, 0.0);
    s.cmd_b.assign(n, 0.0);
    s.gust_x.assign(n, 0.0);
    s.gust_y.assign(n, 0.0);
    s.drift_x.assign(n, 0.0);
    s.drift_y.assign(n, 0.0);
    s.bias_x.assign(n, 0.0);
    s.bias_y.assign(n, 0.0);
    s.compass_error.assign(n, 0.0);
    s.position_fresh.assign(n, 0);
    s.overrides.assign(n, 0);
    before_.assign(n, Vec3{});
    for (std::vector<double>* v :
         {&s.z, &s.vz, &s.cmd_c, &s.thrust_x, &s.thrust_y, &s.thrust_z, &s.obs_z, &s.obs_vz,
          &s.obs_altitude, &s.drift_z, &s.bias_z, &s.baro_error}) {
        v->assign(n, 0.0);
    }
    s.failed.assign(n, 0);
    s.imu.assign(n, ImuState{});
    s.out_of_range.assign(n, 0);
    s.rng_faults = Rng(stream_seed(seed, -1, kStreamFaults));
    effects_.assign(n, Effects{});
    dead_beams_.assign(n, {});
    bursts_.assign(n, {});
    for (size_t i = 0; i < n; ++i) {
        const DroneSpec& d = scenario_.drones[i];
        const DroneType& type = type_of(i);
        s.x.push_back(d.x);
        s.y.push_back(d.y);
        s.heading.push_back(d.heading);
        s.z[i] = d.z;
        if (three_d() && !type.turn) s.thrust_z[i] = kGravity;  // hovering
        if (type.turn) {  // already flying, straight ahead at the lowest speed
            s.heading[i] = wrap_angle(d.heading);
            s.speed[i] = type.min_speed;
            s.cmd_a[i] = type.min_speed;
            double sine = 0.0, cosine = 0.0;
            math_.sincos(s.heading[i], sine, cosine);
            s.vx[i] = type.min_speed * cosine;
            s.vy[i] = type.min_speed * sine;
            if (scenario_.wind.on) {
                const Vec2 wind = wind_at(i);
                s.vx[i] += wind.x;
                s.vy[i] += wind.y;
                if (three_d()) s.vz[i] = wind_up_at(i);
            }
        }
        s.rng_position.emplace_back(stream_seed(seed, d.id, kStreamPosition));
        s.rng_velocity.emplace_back(stream_seed(seed, d.id, kStreamVelocity));
        s.rng_heading.emplace_back(stream_seed(seed, d.id, kStreamHeading));
        s.rng_neighbour.emplace_back(stream_seed(seed, d.id, kStreamNeighbour));
        s.rng_radio.emplace_back(stream_seed(seed, d.id, kStreamRadio));
        s.rng_gust.emplace_back(stream_seed(seed, d.id, kStreamGust));
        s.rng_drift.emplace_back(stream_seed(seed, d.id, kStreamDrift));
        s.rng_range.emplace_back(stream_seed(seed, d.id, kStreamRange));
        s.rng_ground.emplace_back(stream_seed(seed, d.id, kStreamGround));
        if (type.velocity_bias > 0.0 && !cheat_) {
            const Vec2 bias = s.rng_drift[i].gaussian_pair(math_) * type.velocity_bias;
            s.bias_x[i] = bias.x;
            s.bias_y[i] = bias.y;
        }
        if (three_d() && type.velocity_bias > 0.0 && !cheat_) {
            s.bias_z[i] = gaussian_pair_keyed(seed, kStreamClimbBias, d.id, 0, 0, 0, math_).x *
                          type.velocity_bias;
        }
        if (type.range.beams > 0) {
            max_beam_range_ = std::max(max_beam_range_, type.range.max_range);
        }
        if (three_d() && type.imu) any_imu_ = true;
        max_radius_ = std::max(max_radius_, type.radius);
        max_neighbour_range_ = std::max(max_neighbour_range_, type.neighbour_range);
        max_radio_range_ = std::max(max_radio_range_, type.radio_range);
    }
    s.battery.assign(n, 1.0);
    s.status.assign(n, AW_DRONE_ACTIVE);
    s.wall_contact.assign(n, 0);
    s.next_waypoint.assign(n, 0);
    s.obs_x.assign(n, 0.0);
    s.obs_y.assign(n, 0.0);
    s.obs_vx.assign(n, 0.0);
    s.obs_vy.assign(n, 0.0);
    s.obs_heading.assign(n, 0.0);
    s.ground_obs.assign(n, aw_obs3{});
    for (size_t i = 0; i < n; ++i) s.ground_obs[i].drone_id = scenario_.drones[i].id;
    s.ground_made.assign(n, -1);
    if (model4()) start4();
    sense();  // readings for step 0
}

size_t World::index_of(int32_t id) const {
    const auto it = std::lower_bound(
        scenario_.drones.begin(), scenario_.drones.end(), id,
        [](const DroneSpec& d, int32_t wanted) { return d.id < wanted; });
    if (it == scenario_.drones.end() || it->id != id) return drone_count();
    return static_cast<size_t>(it - scenario_.drones.begin());
}

int World::set_override(int kind, int32_t drone_id, bool on, std::string& error) {
    if (kind < AW_OVR_PERFECT_NEIGHBOURS || kind > AW_OVR_NO_DOWNWASH) {
        error = "aw_override: unknown override kind " + std::to_string(kind);
        return AW_ERR_INVALID_ARG;
    }
    size_t first = 0;
    size_t last = drone_count();
    if (drone_id != -1) {
        first = index_of(drone_id);
        if (first == drone_count()) {
            error = "aw_override: unknown drone id " + std::to_string(drone_id);
            return AW_ERR_INVALID_ARG;
        }
        last = first + 1;
    }
    const uint32_t bit = 1u << kind;
    for (size_t i = first; i < last; ++i) {
        if (on) {
            state_.overrides[i] |= bit;
        } else {
            state_.overrides[i] &= ~bit;
        }
    }
    return AW_OK;
}

template <class Command>
int World::run_step(const char* fn, const Command* cmds, int n, bool ground,
                    std::string& error) {
    if (done()) {
        error = std::string(fn) + ": world is done";
        return AW_ERR_INVALID_ARG;
    }
    if (n < 0 || (n > 0 && !cmds)) {
        error = std::string(fn) + ": bad command list";
        return AW_ERR_INVALID_ARG;
    }

    // Check every command before applying any, so an error changes nothing.
    std::vector<size_t> target(static_cast<size_t>(std::min<size_t>(n, drone_count())));
    std::vector<uint8_t> seen(drone_count(), 0);
    for (int c = 0; c < n; ++c) {
        const Command& cmd = cmds[c];
        const std::string who =
            std::string(fn) + ": drone " + std::to_string(cmd.drone_id);

        const size_t i = index_of(cmd.drone_id);
        if (i == drone_count()) {
            error = who + ": unknown drone id";
            return AW_ERR_INVALID_ARG;
        }
        if (seen[i]) {
            error = who + ": two commands in one step";
            return AW_ERR_INVALID_ARG;
        }
        seen[i] = 1;

        const bool turn = type_of(i).turn;
        // The 3D kinds only exist in aw_command3.
        const int32_t last_kind =
            std::is_same_v<Command, aw_command3> ? AW_CMD_MOTORS : AW_CMD_TURN;
        const bool known = cmd.kind >= AW_CMD_NONE && cmd.kind <= last_kind;
        const aw_command3 plain = as_command3(cmd, three_d());
        const int32_t kind = known ? plain.kind : cmd.kind;
        if (kind == AW_CMD_TURN && !turn) {
            error = who + ": turn command sent to a velocity drone";
            return AW_ERR_INVALID_ARG;
        }
        if (kind == AW_CMD_VELOCITY && turn) {
            error = who + ": velocity command sent to a turn drone";
            return AW_ERR_INVALID_ARG;
        }
        if (!known) {
            error = who + ": unknown command kind " + std::to_string(cmd.kind);
            return AW_ERR_INVALID_ARG;
        }
        if (kind >= AW_CMD_ATTITUDE) {
            if (!model4()) {
                error = who + ": attitude, rates and motor commands need \"model\": 4";
                return AW_ERR_INVALID_ARG;
            }
            if (kind == AW_CMD_MOTORS && type_of(i).frame.rotors != 4) {
                error = who + ": motor commands are for drones with 4 rotors";
                return AW_ERR_INVALID_ARG;
            }
        }
        if (kind != AW_CMD_NONE && !(std::isfinite(plain.a) && std::isfinite(plain.b) &&
                                     std::isfinite(plain.c) && std::isfinite(plain.d))) {
            error = who + ": command is not a finite number";
            return AW_ERR_INVALID_ARG;
        }
        // No drone appears twice, so c stays below the drone count here.
        target[static_cast<size_t>(c)] = i;
    }

    update_faults();
    for (int c = 0; c < n; ++c) {
        if (cmds[c].kind == AW_CMD_NONE) continue;
        const size_t i = target[static_cast<size_t>(c)];
        const aw_command3 cmd = as_command3(cmds[c], three_d());
        if (ground) {
            send_uplink(cmd, i);
        } else {
            state_.cmd_a[i] = cmd.a;
            state_.cmd_b[i] = cmd.b;
            state_.cmd_c[i] = cmd.c;
            if (model4()) {
                state_.body[i].kind = cmd.kind;
                state_.body[i].cmd_d = cmd.d;
            }
        }
    }

    if (track_) std::fill(gap_.begin(), gap_.end(), std::numeric_limits<double>::infinity());
    send_outbox();
    for (int t = 0; t < scenario_.ticks_per_step && !done(); ++t) tick();
    ++state_.step_count;
    sense();
    return AW_OK;
}

int World::step(const aw_command* cmds, int n, std::string& error) {
    return run_step("aw_step", cmds, n, false, error);
}

int World::step_ground(const aw_command* cmds, int n, std::string& error) {
    if (!scenario_.ground.on) {
        error = "aw_step_ground: the scenario has no \"ground\"";
        return AW_ERR_INVALID_ARG;
    }
    return run_step("aw_step_ground", cmds, n, true, error);
}

int World::step3(const aw_command3* cmds, int n, std::string& error) {
    return run_step("aw_step3", cmds, n, false, error);
}

int World::step_ground3(const aw_command3* cmds, int n, std::string& error) {
    if (!scenario_.ground.on) {
        error = "aw_step_ground3: the scenario has no \"ground\"";
        return AW_ERR_INVALID_ARG;
    }
    return run_step("aw_step_ground3", cmds, n, true, error);
}

// The order of the phases is fixed (docs/design.md).
void World::tick() {
    ++state_.tick;
    apply_uplink();
    if (track_) {
        for (size_t i = 0; i < drone_count(); ++i) gap_in_[i] = active(i) ? 1 : 0;
    }
    if (model4()) {
        look4();
        for (size_t i = 0; i < drone_count(); ++i) battery4(i, true);
    }
    for (size_t i = 0; i < drone_count(); ++i) {
        if (model4()) {  // wrecks fly on until they lie still
            if (moving4(i)) move4(i);
            continue;
        }
        if (!active(i)) continue;
        if (scenario_.wind.gust_strength > 0.0) update_gust(i);
        if (three_d()) {
            move3(i);
        } else if (type_of(i).turn) {
            move_turn_drone(i);
        } else {
            move_velocity_drone(i);
        }
    }
    for (size_t i = 0; i < drone_count(); ++i) {
        if (active(i)) drain_battery(i);
    }
    if (model4()) bump4();
    for (size_t i = 0; i < drone_count(); ++i) {
        if (active(i) && !model4()) hit_walls(i);
    }
    if (three_d() && !model4()) {
        for (size_t i = 0; i < drone_count(); ++i) {
            if (active(i)) touch_surfaces(i);
        }
    }
    if (scenario_.collisions_crash && !model4()) {
        if (!scenario_.obstacles.empty() || !voxels_.empty()) {
            for (size_t i = 0; i < drone_count(); ++i) {
                if (active(i)) hit_obstacles(i);
            }
        }
        hit_drones();
    }
    for (size_t i = 0; i < drone_count(); ++i) {
        if (active(i)) check_waypoint(i);
    }
    // Where the drones that moved ended up, the two of a collision included. One
    // that ran out of battery was set down somewhere else: not a close pass.
    if (track_) {
        for (size_t i = 0; i < drone_count(); ++i) {
            if (state_.status[i] == AW_DRONE_LANDED && !model4()) gap_in_[i] = 0;
        }
        measure_gaps();
    }
    deliver_radio();
    deliver_downlink();
    check_end();
}

Vec2 World::wind_at(size_t i) const {
    if (overridden(i, AW_OVR_NO_WIND)) return {};
    const Wind& wind = scenario_.wind;
    const Vec2 p{state_.x[i], state_.y[i]};
    Vec2 total = wind.steady;
    for (const WindZone& zone : wind.zones) {
        if (inside_shape(zone.shape, p) && in_height(zone.shape, state_.z[i])) {
            total = total + zone.wind;
        }
    }
    return total + Vec2{state_.gust_x[i], state_.gust_y[i]};
}

// Ornstein-Uhlenbeck, per axis.
void World::update_gust(size_t i) {
    WorldState& s = state_;
    const double time = scenario_.wind.gust_time;
    const double kick = scenario_.wind.gust_strength * std::sqrt(2.0 * kDt / time);
    const Vec2 n = s.rng_gust[i].gaussian_pair(math_);
    s.gust_x[i] += -s.gust_x[i] / time * kDt + kick * n.x;
    s.gust_y[i] += -s.gust_y[i] / time * kDt + kick * n.y;
}

// Semi-implicit Euler.
void World::move_velocity_drone(size_t i) {
    WorldState& s = state_;
    const DroneType& type = type_of(i);

    const double motor = effects_[i].motor;
    const Vec2 target = clamp_length({s.cmd_a[i], s.cmd_b[i]}, type.max_speed * motor);
    Vec2 v{s.vx[i], s.vy[i]};
    if (model2()) {
        // The command is a velocity over the ground. The flight controller
        // cancels the drag through the air; thrust and airspeed are limited.
        const Vec2 wind = scenario_.wind.on ? wind_at(i) : Vec2{};
        Vec2 air = v - wind;
        Vec2 a = (target - v) / type.response_time + air * type.drag;
        a = clamp_length(a, type.max_accel * motor);
        v = v + (a - air * type.drag) * kDt;
        air = clamp_length(v - wind, type.max_speed);
        v = wind + air;
        air2_[i] = air.x * air.x + air.y * air.y;
    } else {
        // The flight controller also cancels drag.
        Vec2 a = (target - v) / type.response_time + v * type.drag;
        a = clamp_length(a, type.max_accel * motor);
        // Drag acts on the velocity through the air.
        const Vec2 air = scenario_.wind.on ? v - wind_at(i) : v;
        v = v + (a - air * type.drag) * kDt;
        v = clamp_length(v, type.max_speed);
    }

    s.vx[i] = v.x;
    s.vy[i] = v.y;
    s.x[i] += v.x * kDt;
    s.y[i] += v.y * kDt;
    if (length(v) > kHeadingMinSpeed) s.heading[i] = math_.atan2(v.y, v.x);
}

// Fixed-wing style: a speed and a heading, no drag.
void World::move_turn_drone(size_t i) {
    WorldState& s = state_;
    const DroneType& type = type_of(i);

    // A weak motor lowers the top speed, below min_speed if it has to.
    const double motor = effects_[i].motor;
    const double top = type.max_speed * motor;
    const double bottom = std::min(type.min_speed, top);
    const double target = std::clamp(s.cmd_a[i], bottom, top);
    const double max_accel = type.max_accel * motor;
    const double accel = std::clamp((target - s.speed[i]) / type.response_time,
                                    -max_accel, max_accel);
    // The clamp only matters if response_time is shorter than a tick (overshoot).
    // A speed below min_speed (after a weak motor) comes back gradually.
    s.speed[i] = std::clamp(s.speed[i] + accel * kDt, std::min(bottom, s.speed[i]),
                            type.max_speed);
    double limit = type.max_turn_rate;
    if (type.max_bank > 0.0) {  // a coordinated turn: faster means wider
        limit = std::min(limit, kGravity * math_.tan(type.max_bank) /
                                    std::max(s.speed[i], kBankMinSpeed));
    }
    const double rate = std::clamp(s.cmd_b[i], -limit, limit);
    s.heading[i] = wrap_angle(s.heading[i] + rate * kDt);

    double sine = 0.0, cosine = 0.0;
    math_.sincos(s.heading[i], sine, cosine);
    s.vx[i] = s.speed[i] * cosine;
    s.vy[i] = s.speed[i] * sine;
    if (scenario_.wind.on) {  // the speed is through the air
        const Vec2 wind = wind_at(i);
        s.vx[i] += wind.x;
        s.vy[i] += wind.y;
    }
    s.x[i] += s.vx[i] * kDt;
    s.y[i] += s.vy[i] * kDt;
}

void World::drain_battery(size_t i) {
    WorldState& s = state_;
    const DroneType& type = type_of(i);
    if (!(type.hover_drain > 0.0 || type.speed_drain > 0.0)) return;

    double rate = 0.0;
    if (three_d() && !type.turn) {
        // By the thrust: hovering costs hover_drain, as on model 2.
        const double load =
            math_.hypot(math_.hypot(s.thrust_x[i], s.thrust_y[i]), s.thrust_z[i]) / kGravity;
        rate = type.hover_drain * (load * std::sqrt(load));  // load^1.5
    } else {
        // Model 1 drains by the speed over the ground, model 2 (and a turn drone
        // on model 3) by the speed through the air (for a turn drone that is its
        // own speed).
        const double speed2 = !keyed_model() ? s.vx[i] * s.vx[i] + s.vy[i] * s.vy[i]
                              : type.turn    ? s.speed[i] * s.speed[i]
                                             : air2_[i];
        rate = type.hover_drain + type.speed_drain * speed2;
    }
    s.battery[i] -= rate * effects_[i].battery * kDt;
    if (s.battery[i] > 0.0) return;

    s.battery[i] = 0.0;
    // It lands inside the world (the wall phase comes after this one).
    s.x[i] = std::clamp(s.x[i], type.radius, scenario_.width - type.radius);
    s.y[i] = std::clamp(s.y[i], type.radius, scenario_.height - type.radius);
    if (three_d()) s.z[i] = surface_below(i);
    lose(i, AW_LOST_BATTERY);
}

// World edges are walls.
void World::hit_walls(size_t i) {
    WorldState& s = state_;
    const DroneType& type = type_of(i);
    const double r = type.radius;
    // A turn drone only has its position clamped: speed and heading stay.
    double unused_x = 0.0;
    double unused_y = 0.0;
    double& vx = type.turn ? unused_x : s.vx[i];
    double& vy = type.turn ? unused_y : s.vy[i];
    int new_touches = wall_axis(s.x[i], vx, r, scenario_.width - r, kWallLeft, kWallRight,
                                s.wall_contact[i]);
    new_touches += wall_axis(s.y[i], vy, r, scenario_.height - r, kWallBottom, kWallTop,
                             s.wall_contact[i]);
    if (three_d()) {  // the ceiling counts as an edge
        double& vz = type.turn ? unused_x : s.vz[i];
        new_touches += wall_axis(s.z[i], vz, -std::numeric_limits<double>::infinity(),
                                 scenario_.ceiling, 0, kWallCeiling, s.wall_contact[i]);
    }
    // One event per edge, so a corner hit gives two.
    for (int k = 0; k < new_touches; ++k) {
        emit(AW_EV_COLLISION, scenario_.drones[i].id, -1, kHitEdge);
    }
}

void World::hit_obstacles(size_t i) {
    const Vec2 p{state_.x[i], state_.y[i]};
    const double r = type_of(i).radius;
    for (const Obstacle& o : scenario_.obstacles) {
        if (!disk_touches(o, p, r)) continue;
        if (three_d() && !heights_overlap(o, state_.z[i], r)) continue;
        const int32_t id = scenario_.drones[i].id;
        emit(AW_EV_COLLISION, id, -1, kHitObstacle);
        lose(i, AW_LOST_CRASH);
        return;  // one event, however many obstacles it touches
    }
    if (!voxels_.empty() && voxels_touch(voxels_, position(i), r, kRestSlack)) {
        emit(AW_EV_COLLISION, scenario_.drones[i].id, -1, kHitObstacle);
        lose(i, AW_LOST_CRASH);
    }
}

// All overlapping pairs are found first, so a drone that crashes into one drone
// still counts for the others it overlaps on the same tick.
void World::hit_drones() {
    WorldState& s = state_;
    if (drone_count() < 2) return;
    build_grid(2.0 * max_radius_);

    // Both directions of each pair: (drone, the drone it overlaps).
    hits_.clear();
    for (size_t i = 0; i < drone_count(); ++i) {
        if (!active(i)) continue;
        const Vec2 p{s.x[i], s.y[i]};
        const double r = type_of(i).radius;
        grid_.visit(p.x, p.y, r + max_radius_, [&](size_t j) {
            if (j <= i) return;
            if (!disks_overlap(p, r, {s.x[j], s.y[j]}, type_of(j).radius)) return;
            if (three_d() && !(std::fabs(s.z[j] - s.z[i]) < r + type_of(j).radius)) return;
            hits_.emplace_back(i, j);
            hits_.emplace_back(j, i);
        });
    }
    std::sort(hits_.begin(), hits_.end());

    // Per drone in id order: one collision per other drone, then lost, once.
    for (size_t k = 0; k < hits_.size(); ++k) {
        const size_t i = hits_[k].first;
        const int32_t id = scenario_.drones[i].id;
        emit(AW_EV_COLLISION, id, scenario_.drones[hits_[k].second].id, kHitDrone);
        if (k + 1 == hits_.size() || hits_[k + 1].first != i) {
            lose(i, AW_LOST_CRASH);
        }
    }
}

void World::lose(size_t i, int reason) {
    emit(AW_EV_DRONE_LOST, scenario_.drones[i].id, -1, static_cast<double>(reason));
    crash(i);
    if (reason == AW_LOST_BATTERY) state_.status[i] = AW_DRONE_LANDED;
}

// The drone stops where it is. On model 4 it keeps its motion: the wreck falls
// and tumbles (amendment 26).
void World::crash(size_t i) {
    state_.status[i] = AW_DRONE_CRASHED;
    if (model4()) return;
    state_.vx[i] = 0.0;
    state_.vy[i] = 0.0;
    state_.speed[i] = 0.0;
    state_.vz[i] = 0.0;
    state_.thrust_x[i] = 0.0;
    state_.thrust_y[i] = 0.0;
    state_.thrust_z[i] = 0.0;
}

void World::track_separation(bool on) {
    if (on == track_) return;
    track_ = on;
    if (!on) return;
    const size_t n = drone_count();
    gap_.assign(n, std::numeric_limits<double>::infinity());
    gap_in_.assign(n, 0);
    for (size_t i = 0; i < n; ++i) gap_in_[i] = active(i) ? 1 : 0;
    gap_near_.assign(n, static_cast<uint32_t>(n));
    measure_gaps();
}

// The smallest gap (centre distance minus both radii) from every drone in gap_in_
// to another of them, kept in gap_ if it is the smallest yet. With more than a
// few drones a grid finds the ones close enough to matter, starting from last
// tick's closest drone: usually a handful of distances per drone, never more
// than all pairs. Only square roots, so no maths library.
void World::measure_gaps() {
    const WorldState& s = state_;
    const size_t n = drone_count();
    const bool high = three_d();
    size_t in = 0;
    for (size_t i = 0; i < n; ++i) in += gap_in_[i] != 0;
    if (in < 2) return;

    const auto gap = [&](size_t i, size_t j) {
        const double dx = s.x[j] - s.x[i];
        const double dy = s.y[j] - s.y[i];
        const double dz = high ? s.z[j] - s.z[i] : 0.0;
        return std::sqrt(dx * dx + dy * dy + dz * dz) - type_of(i).radius - type_of(j).radius;
    };
    const size_t kFew = 32;  // up to here all pairs are cheaper than a grid
    if (n <= kFew) {
        for (size_t i = 0; i < n; ++i) {
            if (!gap_in_[i]) continue;
            for (size_t j = i + 1; j < n; ++j) {
                if (!gap_in_[j]) continue;
                const double g = gap(i, j);
                gap_[i] = std::min(gap_[i], g);
                gap_[j] = std::min(gap_[j], g);
            }
        }
        return;
    }

    const double cell = 4.0 * max_radius_;
    gap_grid_.build(scenario_.width, scenario_.height, cell, s.x, s.y, gap_in_, 1);
    for (size_t i = 0; i < n; ++i) {
        if (!gap_in_[i]) continue;
        double best = std::numeric_limits<double>::infinity();
        size_t nearest = n;
        const size_t last = gap_near_[i];
        if (last < n && last != i && gap_in_[last]) {
            best = gap(i, last);
            nearest = last;
        }
        // A drone closer than `best` has its centre within this of ours.
        const double pad = type_of(i).radius + max_radius_;
        double reach = nearest < n ? std::max(best + pad, 0.0) : cell;
        // Further than this and everything has been looked at, wherever it is (a
        // drone may be placed outside the world, until the walls move it in).
        const double all = scenario_.width + scenario_.height + std::fabs(s.x[i]) +
                           std::fabs(s.y[i]);
        for (;;) {
            gap_grid_.visit(s.x[i], s.y[i], reach, [&](size_t j) {
                if (j == i) return;
                const double g = gap(i, j);
                if (g < best || (g == best && j < nearest)) {
                    best = g;
                    nearest = j;
                }
            });
            if (best + pad <= reach || reach > all) break;
            reach = nearest < n ? best + pad : 2.0 * reach;
        }
        gap_near_[i] = static_cast<uint32_t>(nearest);
        gap_[i] = std::min(gap_[i], best);
    }
}

void World::build_grid(double min_cell) {
    grid_.build(scenario_.width, scenario_.height, min_cell, state_.x, state_.y, state_.status,
                AW_DRONE_ACTIVE);
}

void World::find_near(size_t i, double range, bool flat) {
    const WorldState& s = state_;
    near_.clear();
    grid_.visit(s.x[i], s.y[i], range, [&](size_t j) {
        if (j == i) return;
        const double far =
            flat ? math_.hypot(s.x[j] - s.x[i], s.y[j] - s.y[i]) : distance(i, j);
        if (far <= range) near_.push_back(j);
    });
    std::sort(near_.begin(), near_.end());  // id order, whatever the grid did
}

void World::check_waypoint(size_t i) {
    const DroneSpec& drone = scenario_.drones[i];
    const size_t next = state_.next_waypoint[i];
    if (next >= drone.waypoints.size()) return;

    const Waypoint& w = drone.waypoints[next];
    double far = length({w.x - state_.x[i], w.y - state_.y[i]});
    if (w.has_z) far = math_.hypot(far, w.z - state_.z[i]);  // 3D only
    if (far > w.radius) return;

    emit(AW_EV_GOAL_REACHED, drone.id, -1, static_cast<double>(next));
    state_.next_waypoint[i] = next + 1;
}

// If several conditions hold on the same tick: mission done, then no drones,
// then time limit.
void World::check_end() {
    bool any_waypoints = false;
    bool all_reached = true;
    bool any_active = false;
    for (size_t i = 0; i < drone_count(); ++i) {
        const size_t count = scenario_.drones[i].waypoints.size();
        if (count > 0) any_waypoints = true;
        if (state_.next_waypoint[i] < count) all_reached = false;
        if (state_.status[i] == AW_DRONE_ACTIVE) any_active = true;
    }

    int reason = kEndNone;
    if (scenario_.end_on_mission_done && any_waypoints && all_reached) {
        reason = kEndMissionDone;
    } else if (!any_active) {
        reason = kEndNoDrones;
    } else if (state_.tick >= scenario_.time_limit_ticks) {
        reason = kEndTimeLimit;
    }
    if (reason == kEndNone) return;

    state_.end_reason = reason;
    emit(AW_EV_END, -1, -1, static_cast<double>(reason));
}

// New sensor readings. Called once per control step, so reading them twice
// gives the same values. A sensor that is on makes its draws whether or not the
// reading is used, so a fault does not shift the noise that comes after it.
void World::sense() {
    WorldState& s = state_;
    const double step_time = scenario_.ticks_per_step * kDt;
    for (size_t i = 0; i < drone_count(); ++i) {
        const DroneType& type = type_of(i);
        const Effects& fx = effects_[i];
        // No position flag: the last reading is kept.
        const bool exact = overridden(i, AW_OVR_PERFECT_POSITION);
        const bool fresh =
            exact || (s.step_count % type.position_period == 0 && !fx.gps_dropout);
        s.position_fresh[i] = fresh ? 1 : 0;
        if (fresh) {
            s.obs_x[i] = s.x[i];
            s.obs_y[i] = s.y[i];
        }
        s.obs_vx[i] = s.vx[i];
        s.obs_vy[i] = s.vy[i];
        s.obs_heading[i] = s.heading[i];
        if (three_d()) {
            if (fresh) s.obs_z[i] = s.z[i];
            s.obs_vz[i] = s.vz[i];
            s.obs_altitude[i] = s.z[i];
        }
        if (three_d() && type.imu) sense_imu(i);  // exact in cheat mode, noisy otherwise
        if (cheat_) continue;

        const Vec2 p = s.rng_position[i].gaussian_pair(math_);
        const Vec2 v = s.rng_velocity[i].gaussian_pair(math_);
        const Vec2 h = s.rng_heading[i].gaussian_pair(math_);  // second value unused
        if (s.step_count > 0) {  // the slow errors: no time has passed at step 0
            if (type.position_drift > 0.0) {  // Gauss-Markov
                const double time = type.position_drift_time;
                const double kick = type.position_drift * std::sqrt(2.0 * step_time / time);
                const Vec2 n = s.rng_drift[i].gaussian_pair(math_);
                s.drift_x[i] += -s.drift_x[i] / time * step_time + kick * n.x;
                s.drift_y[i] += -s.drift_y[i] / time * step_time + kick * n.y;
            }
            if (type.heading_drift > 0.0) {  // random walk
                const Vec2 n = s.rng_drift[i].gaussian_pair(math_);  // second value unused
                s.compass_error[i] += type.heading_drift * std::sqrt(step_time) * n.x;
            }
            s.compass_error[i] += fx.compass_rate * step_time;
        }

        // The slow errors above go on evolving under an override; only the
        // readings leave them out.
        if (fresh && !exact) {
            if (fx.jump_x != 0.0 || fx.jump_y != 0.0) {
                s.obs_x[i] += fx.jump_x;
                s.obs_y[i] += fx.jump_y;
            }
            s.obs_x[i] += p.x * (type.position_noise * fx.gps_noise);
            s.obs_y[i] += p.y * (type.position_noise * fx.gps_noise);
            if (type.position_drift > 0.0) {
                s.obs_x[i] += s.drift_x[i];
                s.obs_y[i] += s.drift_y[i];
            }
        }
        if (!overridden(i, AW_OVR_PERFECT_VELOCITY)) {
            s.obs_vx[i] += v.x * type.velocity_noise;
            s.obs_vy[i] += v.y * type.velocity_noise;
            if (type.velocity_bias > 0.0) {
                s.obs_vx[i] += s.bias_x[i];
                s.obs_vy[i] += s.bias_y[i];
            }
        }
        if (!overridden(i, AW_OVR_PERFECT_HEADING)) {
            s.obs_heading[i] += h.x * type.heading_noise;
            if (s.compass_error[i] != 0.0) {
                s.obs_heading[i] = wrap_angle(s.obs_heading[i] + s.compass_error[i]);
            }
        }
        if (three_d()) sense_height(i, fresh);
    }
    sense_neighbours();
    if (three_d()) {
        sense_ranges3();
    } else {
        sense_ranges();
    }
    send_downlink();
}

// Range finder: the beam model (docs/design.md). Drones that are out of
// play have no readings. Draws: per drone, beams in order.
void World::sense_ranges() {
    WorldState& s = state_;
    s.ranges.clear();
    if (!(max_beam_range_ > 0.0)) return;
    build_grid(max_beam_range_ + max_radius_);

    for (size_t i = 0; i < drone_count(); ++i) {
        const RangeFinder& f = type_of(i).range;
        if (!active(i) || f.beams == 0) continue;
        const Vec2 p{s.x[i], s.y[i]};
        find_near(i, f.max_range + max_radius_);
        near_obstacles_.clear();
        for (const Obstacle& o : scenario_.obstacles) {
            if (box_near(o, p, f.max_range)) near_obstacles_.push_back(&o);
        }
        const std::vector<int32_t>& dead = dead_beams_[i];
        const bool exact = overridden(i, AW_OVR_PERFECT_RANGE);

        for (int beam = 0; beam < f.beams; ++beam) {
            aw_range r{};
            r.drone_id = scenario_.drones[i].id;
            r.beam = beam;
            r.angle = -0.5 * f.fov + (beam + 0.5) * f.fov / f.beams;
            const double angle = s.heading[i] + r.angle;
            Vec2 d{};
            math_.sincos(angle, d.y, d.x);

            // The first hit: world edges, obstacles, other drones.
            double hit = f.max_range;
            if (d.x > 0.0) hit = std::min(hit, (scenario_.width - p.x) / d.x);
            if (d.x < 0.0) hit = std::min(hit, -p.x / d.x);
            if (d.y > 0.0) hit = std::min(hit, (scenario_.height - p.y) / d.y);
            if (d.y < 0.0) hit = std::min(hit, -p.y / d.y);
            hit = std::max(hit, 0.0);
            for (const Obstacle* o : near_obstacles_) hit = ray_shape(*o, p, d, hit);
            for (const size_t j : near_) {
                hit = ray_disk({s.x[j], s.y[j]}, type_of(j).radius, p, d, hit);
            }

            r.distance = hit;
            if (!cheat_) {
                Rng& rng = s.rng_range[i];
                const double u = rng.uniform();
                if (u <= f.p_short) {
                    r.distance = rng.uniform() * hit;
                } else if (u <= f.p_short + f.p_max) {
                    r.distance = f.max_range;
                } else if (u <= f.p_short + f.p_max + f.p_rand) {
                    r.distance = rng.uniform() * f.max_range;
                } else {
                    r.distance = std::clamp(hit + rng.gaussian_pair(math_).x * f.noise, 0.0,
                                            f.max_range);
                }
            }
            for (const Burst& b : bursts_[i]) {  // a ghost obstacle on three beams
                if (b.beam >= f.beams) continue;
                const int after = (beam - b.beam + f.beams) % f.beams;
                if (after <= 1 || after == f.beams - 1) r.distance = b.strength * hit;
            }
            if (std::find(dead.begin(), dead.end(), beam) != dead.end()) r.distance = -1.0;
            if (exact) r.distance = hit;  // the draws above are thrown away
            s.ranges.push_back(r);
        }
    }
}

// Model 1 draws from the observer's stream in a fixed order: per observer, per
// drone in range in id order, the miss draw first, then (if seen) the noise.
// Model 2 draws are keyed by (observer id, other id, step).
void World::sense_neighbours() {
    WorldState& s = state_;
    s.neighbours.clear();
    s.neighbour_z.clear();
    if (!(max_neighbour_range_ > 0.0)) return;
    build_grid(max_neighbour_range_);

    for (size_t i = 0; i < drone_count(); ++i) {
        const DroneType& type = type_of(i);
        if (!active(i) || !(type.neighbour_range > 0.0)) continue;
        find_near(i, type.neighbour_range);
        const bool exact = overridden(i, AW_OVR_PERFECT_NEIGHBOURS);
        for (const size_t j : near_) {
            aw_neighbour n{};
            n.observer_id = scenario_.drones[i].id;
            n.other_id = scenario_.drones[j].id;
            n.dx = s.x[j] - s.x[i];
            n.dy = s.y[j] - s.y[i];
            n.dvx = s.vx[j] - s.vx[i];
            n.dvy = s.vy[j] - s.vy[i];
            n.heading = s.heading[j];
            Vec2 up{s.z[j] - s.z[i], s.vz[j] - s.vz[i]};  // dz, dvz (model 3)
            if (!cheat_ && keyed_model()) {
                const uint64_t key = keyed_base(s.seed, kStreamNeighbour, n.observer_id,
                                                n.other_id, s.step_count);
                const bool miss = type.neighbour_miss > 0.0 &&
                                  unit_interval(keyed_draw(key, 0)) <= type.neighbour_miss;
                if (miss && !exact) continue;
                if (!exact) {
                    const Vec2 p = gaussian_pair_from(keyed_draw(key, 1), math_);
                    const Vec2 v = gaussian_pair_from(keyed_draw(key, 2), math_);
                    const Vec2 h = gaussian_pair_from(keyed_draw(key, 3), math_);  // one used
                    n.dx += p.x * type.neighbour_noise;
                    n.dy += p.y * type.neighbour_noise;
                    n.dvx += v.x * type.velocity_noise;
                    n.dvy += v.y * type.velocity_noise;
                    n.heading += h.x * type.heading_noise;
                    if (three_d()) {
                        const Vec2 q = gaussian_pair_keyed(s.seed, kStreamNeighbourZ,
                                                           n.observer_id, n.other_id,
                                                           s.step_count, 0, math_);
                        up.x += q.x * type.neighbour_noise;
                        up.y += q.y * type.velocity_noise;
                    }
                }
            } else if (!cheat_) {
                Rng& rng = s.rng_neighbour[i];
                // The same draws with or without an override.
                const bool miss = rng.uniform() <= type.neighbour_miss;
                if (miss && !exact) continue;
                if (!miss) {
                    const Vec2 p = rng.gaussian_pair(math_);
                    const Vec2 v = rng.gaussian_pair(math_);
                    const Vec2 h = rng.gaussian_pair(math_);  // second value unused
                    if (!exact) {
                        n.dx += p.x * type.neighbour_noise;
                        n.dy += p.y * type.neighbour_noise;
                        n.dvx += v.x * type.velocity_noise;
                        n.dvy += v.y * type.velocity_noise;
                        n.heading += h.x * type.heading_noise;
                    }
                }
            }
            s.neighbours.push_back(n);
            if (three_d()) s.neighbour_z.push_back(up);
        }
    }
}

aw_obs3 World::observation(size_t i) const {
    const WorldState& s = state_;
    aw_obs3 o{};
    o.drone_id = scenario_.drones[i].id;
    if (s.status[i] == AW_DRONE_ACTIVE) {
        o.flags = AW_OBS_VELOCITY | AW_OBS_HEADING | AW_OBS_BATTERY;
        if (s.position_fresh[i]) o.flags |= AW_OBS_POSITION;
        if (three_d()) o.flags |= AW_OBS_ALTITUDE;
        o.x = s.obs_x[i];
        o.y = s.obs_y[i];
        o.z = s.obs_z[i];
        o.vx = s.obs_vx[i];
        o.vy = s.obs_vy[i];
        o.vz = s.obs_vz[i];
        o.heading = s.obs_heading[i];
        o.battery = s.battery[i];
        o.altitude = s.obs_altitude[i];
    }
    return o;
}

void World::observations(aw_obs* out) const {
    for (size_t i = 0; i < drone_count(); ++i) out[i] = flat(observation(i));
}

void World::observations3(aw_obs3* out) const {
    for (size_t i = 0; i < drone_count(); ++i) out[i] = observation(i);
}

void World::ground_observations(aw_ground_obs* out) const {
    const WorldState& s = state_;
    for (size_t i = 0; i < drone_count(); ++i) {
        aw_ground_obs g{};
        g.obs = flat(s.ground_obs[i]);
        g.age = s.ground_made[i] < 0
                    ? -1.0
                    : static_cast<double>(s.tick - s.ground_made[i]) * kDt;
        out[i] = g;
    }
}

void World::ground_observations3(aw_ground_obs3* out) const {
    const WorldState& s = state_;
    for (size_t i = 0; i < drone_count(); ++i) {
        aw_ground_obs3 g{};
        g.obs = s.ground_obs[i];
        g.age = s.ground_made[i] < 0
                    ? -1.0
                    : static_cast<double>(s.tick - s.ground_made[i]) * kDt;
        out[i] = g;
    }
}

void World::truth(aw_state* out) const {
    const WorldState& s = state_;
    for (size_t i = 0; i < drone_count(); ++i) {
        aw_state t{};
        t.drone_id = scenario_.drones[i].id;
        t.status = s.status[i];
        t.x = s.x[i];
        t.y = s.y[i];
        t.vx = s.vx[i];
        t.vy = s.vy[i];
        t.heading = s.heading[i];
        t.radius = type_of(i).radius;
        t.battery = s.battery[i];
        out[i] = t;
    }
}

void World::truth3(aw_state3* out) const {
    const WorldState& s = state_;
    for (size_t i = 0; i < drone_count(); ++i) {
        const DroneType& type = type_of(i);
        aw_state3 t{};
        t.drone_id = scenario_.drones[i].id;
        t.status = s.status[i];
        t.x = s.x[i];
        t.y = s.y[i];
        t.z = s.z[i];
        t.vx = s.vx[i];
        t.vy = s.vy[i];
        t.vz = s.vz[i];
        t.heading = s.heading[i];
        const double flat_thrust = math_.hypot(s.thrust_x[i], s.thrust_y[i]);
        const double thrust = math_.hypot(flat_thrust, s.thrust_z[i]);
        if (model4()) {
            truth3_of4(i, t);
        } else if (thrust > 0.0) {  // never on models 1 and 2, or for a turn drone
            t.tilt = math_.atan2(flat_thrust, s.thrust_z[i]);
            t.thrust = std::min(1.0, thrust / (type.thrust_ratio * kGravity));
        }
        t.radius = type.radius;
        t.battery = s.battery[i];
        out[i] = t;
    }
}

void World::neighbours3(aw_neighbour3* out) const {
    const WorldState& s = state_;
    for (size_t k = 0; k < s.neighbours.size(); ++k) {
        const aw_neighbour& n = s.neighbours[k];
        const Vec2 up = k < s.neighbour_z.size() ? s.neighbour_z[k] : Vec2{};
        out[k] = {n.observer_id, n.other_id, n.dx,  n.dy,     up.x,
                  n.dvx,         n.dvy,      up.y, n.heading};
    }
}

void World::ranges3(aw_range3* out) const {
    for (size_t k = 0; k < state_.ranges.size(); ++k) {
        const aw_range& r = state_.ranges[k];
        double elevation = 0.0;
        if (three_d()) {
            const DroneType& type = type_of(index_of(r.drone_id));
            if (r.beam < type.row_beams()) {
                elevation = type.range_rows[static_cast<size_t>(r.beam / type.range.beams)];
            } else {
                const bool down = type.range_down && r.beam == type.row_beams();
                elevation = down ? -kPi / 2.0 : kPi / 2.0;
            }
        }
        out[k] = {r.drone_id, r.beam, r.angle, elevation, r.distance};
    }
}

void World::imu3(aw_imu_reading3* out) const {
    for (size_t i = 0; i < drone_count(); ++i) {
        aw_imu_reading3 r{};
        r.drone_id = scenario_.drones[i].id;
        if (three_d() && type_of(i).imu && state_.status[i] == AW_DRONE_ACTIVE) {
            const ImuState& m = state_.imu[i];
            r.flags = AW_IMU_PRESENT | (model4() ? AW_IMU_SPECIFIC_FORCE : 0);
            r.ax = m.ax;
            r.ay = m.ay;
            r.az = m.az;
            r.roll_rate = m.roll_rate;
            r.pitch_rate = m.pitch_rate;
            r.yaw_rate = m.yaw_rate;
        }
        out[i] = r;
    }
}

int World::events(aw_event* out, int max) {
    int count = 0;
    while (count < max && !state_.events.empty()) {
        out[count++] = state_.events.front();
        state_.events.pop_front();
    }
    return count;
}

void World::emit(int32_t type, int32_t drone_id, int32_t other_id, double value) {
    aw_event e{};
    e.time = time();
    e.type = type;
    e.drone_id = drone_id;
    e.other_id = other_id;
    e.value = value;
    state_.events.push_back(e);
}

}  // namespace aw
