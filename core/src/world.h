// One running simulation: a fixed Scenario plus the WorldState that changes.
#ifndef AW_WORLD_H
#define AW_WORLD_H

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <string>
#include <utility>
#include <vector>

#include "aeroweave.h"
#include "grid.h"
#include "maths.h"
#include "rng.h"
#include "scenario.h"
#include "voxels.h"
#include "world4.h"

namespace aw {

// Values of the AW_EV_END event.
const int kEndNone = 0;
const int kEndTimeLimit = 1;
const int kEndMissionDone = 2;
const int kEndNoDrones = 3;

// Values of the AW_EV_COLLISION event.
const int kHitEdge = 0;
const int kHitObstacle = 1;
const int kHitDrone = 2;
const int kHitGround = 3;  // model 3

const double kPi = 3.141592653589793238462643383279;
// Below this speed (m/s) the heading is left as it was.
const double kHeadingMinSpeed = 0.05;
// Bits of WorldState::wall_contact.
const uint8_t kWallLeft = 1;
const uint8_t kWallRight = 2;
const uint8_t kWallBottom = 4;
const uint8_t kWallTop = 8;
const uint8_t kWallCeiling = 16;  // model 3

// Directions of the ground link, as the keyed draws number them.
const int kUp = 0;
const int kDown = 1;

// A radio message on its way to one receiver.
struct InFlight {
    double       when = 0.0;  // delivery time, in physics ticks
    int64_t      due = 0;     // the tick it is delivered on
    int64_t      sent = 0;    // the tick it left the sender on
    aw_radio_msg msg{};       // msg.to_id is the receiver
};

// A fault that is running on one drone.
struct ActiveFault {
    int64_t end_step = kForever;  // it ends at the start of this control step
    double  strength = 0.0;
    int32_t drone = 0;    // drone index
    int32_t kind = 0;     // AW_FAULT_*
    int32_t beam = 0;     // the two range-finder beam faults only
    int32_t source = -1;  // index into Scenario::faults, or -1 = injected
    int64_t start_step = 0;  // the control step it started at
};

// A ground-station command on its way to one drone.
struct GroundCommand {
    int64_t    due = 0;   // the tick it is applied on
    int64_t    sent = 0;  // the tick it left the ground station on
    aw_command3 cmd{};  // kind AW_CMD_VELOCITY or _TURN; c = 0 for a 2D one
};

// An observation on its way to the ground station.
struct Downlink {
    int64_t due = 0;   // the tick it arrives on
    int64_t made = 0;  // the tick it was made on
    aw_obs3 obs{};
};

// What the running faults do to one drone. Worked out from the fault list.
struct Effects {
    bool   gps_dropout = false;
    bool   ground_down = false;
    double gps_noise = 1.0;     // x position noise
    double compass_rate = 0.0;  // rad/s
    double radio_loss = 0.0;    // extra chance
    double radio_delay = 0.0;   // extra s
    double motor = 1.0;         // x max speed and acceleration
    double battery = 1.0;       // x drain
    double jump_x = 0.0;        // m, gps_jump offset of the position reading
    double jump_y = 0.0;
    double baro_rate = 0.0;  // m/s, model 3
    // Model 4 rotor faults, by rotor number.
    bool   rotor_off[kMaxRotors] = {};
    double rotor_health[kMaxRotors] = {1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0};
};

// A running range_burst: beams beam-1..beam+1 read strength x the true distance.
struct Burst {
    int32_t beam = 0;
    double  strength = 0.0;
};

// The radio outcomes not yet read, oldest first. There is one per message and
// receiver, so this is a plain array that keeps its memory: a std::deque of
// these allocates every few records.
class OutcomeQueue {
public:
    using value_type = aw_radio_outcome;

    size_t size() const { return items_.size() - head_; }
    bool empty() const { return size() == 0; }
    auto begin() { return items_.begin() + static_cast<std::ptrdiff_t>(head_); }
    auto end() { return items_.end(); }
    auto begin() const { return items_.begin() + static_cast<std::ptrdiff_t>(head_); }
    auto end() const { return items_.end(); }

    void push_back(const aw_radio_outcome& o) { items_.push_back(o); }
    void clear() { items_.clear(); head_ = 0; }
    void resize(size_t n) {
        items_.erase(items_.begin(), begin());
        head_ = 0;
        items_.resize(n);
    }
    // Moves up to `max` of the oldest into `out`; returns how many.
    size_t take(aw_radio_outcome* out, size_t max) {
        const size_t count = std::min(max, size());
        std::copy_n(begin(), count, out);
        head_ += count;
        if (head_ == items_.size()) {
            clear();
        } else if (head_ > size()) {  // more read than left: move the rest up
            resize(size());
        }
        return count;
    }

private:
    std::vector<aw_radio_outcome> items_;
    size_t head_ = 0;  // how many at the front have been read
};

// One drone's IMU (model 3): the readings, and the truth they were measured from.
// roll and pitch are the lean of the thrust vector in the heading frame (rad).
struct ImuState {
    double ax = 0.0, ay = 0.0, az = 0.0;
    double roll_rate = 0.0, pitch_rate = 0.0, yaw_rate = 0.0;
    double prev_vx = 0.0, prev_vy = 0.0, prev_vz = 0.0;
    double prev_heading = 0.0, prev_roll = 0.0, prev_pitch = 0.0;
};

// Model 4: a bump going on, so that one contact gives one collision event
// (amendment 25).
struct Bump {
    int32_t drone = 0;  // drone index
    int32_t what = 0;   // kHit*
    int64_t other = 0;  // the edge, the obstacle (-1: solid cells) or the drone index
    int64_t tick = 0;   // the last tick they touched
};

// What the contact of one substep found (contact4).
struct Contact4 {
    bool   touching = false;  // a point within 1 mm of its surface
    bool   deep = false;      // a point was below it
    bool   rest = false;      // it lies still: speed and rates are now 0
    bool   on_top = false;    // the hardest one hit a top, not the ground
    double fastest = 0.0;     // the fastest approach to a surface, m/s
};

// Everything that changes, and so everything a snapshot holds (snapshot.cpp
// lists the same fields). Drone fields are arrays; index i is the drone
// Scenario::drones[i], so index order is id order.
struct WorldState {
    uint64_t seed = 0;  // of the run; the keyed draws use it
    int64_t tick = 0;
    int32_t end_reason = kEndNone;

    std::vector<double>  x, y;
    std::vector<double>  vx, vy;
    std::vector<double>  heading;
    std::vector<double>  speed;           // turn drones only
    std::vector<double>  battery;
    std::vector<int32_t> status;          // AW_DRONE_*
    std::vector<double>  cmd_a, cmd_b;    // last command: (vx, vy) or (speed, turn rate)
    std::vector<uint8_t> wall_contact;    // one bit per world edge already reported
    std::vector<uint64_t> next_waypoint;

    // Sensor readings for the current control step.
    std::vector<double> obs_x, obs_y;
    std::vector<double> obs_vx, obs_vy;
    std::vector<double> obs_heading;
    std::vector<aw_neighbour> neighbours;  // sorted by observer id, then other id

    // One random stream per drone and sensor.
    std::vector<Rng> rng_position, rng_velocity, rng_heading, rng_neighbour, rng_radio;

    std::deque<aw_event> events;  // not yet read

    std::deque<aw_radio_msg> outbox;    // sent, leaves at the next step
    std::deque<InFlight>     in_flight; // sorted: delivery time, msg id, receiver
    std::deque<aw_radio_msg> inbox;     // delivered, not yet read

    int64_t step_count = 0;  // control steps done

    std::vector<double>  gust_x, gust_y;    // m/s
    std::vector<double>  drift_x, drift_y;  // slow GPS error, m
    std::vector<double>  bias_x, bias_y;    // velocity sensor bias, m/s
    std::vector<double>  compass_error;     // rad
    std::vector<uint8_t> position_fresh;    // a GPS reading in this control step
    std::vector<aw_range> ranges;           // sorted by drone id, then beam
    std::vector<Rng> rng_gust, rng_drift, rng_range, rng_ground;
    Rng rng_faults{0};

    std::vector<ActiveFault> faults;    // in the order they started
    std::deque<aw_fault>     injected;  // start with the next step

    std::deque<GroundCommand> uplink;       // sorted by due tick, then send order
    std::deque<Downlink>      downlink;     // sorted by due tick, then send order
    std::vector<aw_obs3>      ground_obs;   // newest that arrived
    std::vector<int64_t>      ground_made;  // the tick it was made on, -1 = none

    OutcomeQueue outcomes;  // final fates, not yet read
    int32_t outcome_detail = AW_OUTCOMES_ALL;
    std::vector<int64_t> out_of_range;  // per sender: counted instead of listed

    std::vector<uint32_t> overrides;  // per drone, bit AW_OVR_* set = switched on

    // Models 3 and 4. On models 1 and 2 all of these stay 0 (and neighbour_z empty).
    std::vector<double>  z, vz;
    std::vector<double>  cmd_c;  // last vertical command (vz or climb rate)
    std::vector<double>  thrust_x, thrust_y, thrust_z;  // applied, per kg, m/s^2
    std::vector<uint8_t> failed;  // motors off for good (drone_failure)
    std::vector<double>  obs_z, obs_vz, obs_altitude;
    std::vector<double>  drift_z;     // slow GPS height error, m
    std::vector<double>  bias_z;      // vz sensor bias, m/s
    std::vector<double>  baro_error;  // slow barometer error, m
    std::vector<Vec2>    neighbour_z;  // (dz, dvz) of each entry of `neighbours`

    // Model 3 IMU: the reading, and the state it was last measured from. Part of a
    // snapshot only if some drone type has an IMU.
    std::vector<ImuState> imu;

    // Model 4: empty on the others, so their snapshots are unchanged.
    std::vector<Body4> body;
    std::vector<Bump>  bumps;
};

class World {
public:
    World(Scenario scenario, uint64_t seed, bool cheat);

    // One control step. Returns AW_OK, or AW_ERR_INVALID_ARG with `error` set;
    // on error nothing changes.
    int step(const aw_command* cmds, int n, std::string& error);
    // The same, with the commands travelling over the ground-station link.
    int step_ground(const aw_command* cmds, int n, std::string& error);
    // Both with 3D commands.
    int step3(const aw_command3* cmds, int n, std::string& error);
    int step_ground3(const aw_command3* cmds, int n, std::string& error);

    // Queues a fault for the start of the next step. Same return rule as step().
    int inject(const aw_fault* fault, std::string& error);

    // Models 3 and 4: attaches (or replaces) the voxel occupancy grid, before the
    // first step. `bits` holds `nbytes` bytes, see voxels.h. Same return rule as step().
    int set_voxels(double ox, double oy, double oz, double cell, int nx, int ny, int nz,
                   const void* bits, int nbytes, std::string& error);

    // Queues radio messages. Same return rule as step().
    int send(const aw_radio_msg* msgs, int n, std::string& error);

    // Switches an override on or off for one drone, or all (drone_id -1), from
    // the next step. Same return rule as step().
    int set_override(int kind, int32_t drone_id, bool on, std::string& error);

    // Sets the AW_OUTCOMES_* level. Same return rule as step().
    int set_outcome_detail(int level, std::string& error);

    // These write one entry per drone. The caller makes sure `out` is big enough.
    void observations(aw_obs* out) const;
    void truth(aw_state* out) const;
    void ground_observations(aw_ground_obs* out) const;
    void observations3(aw_obs3* out) const;
    void truth3(aw_state3* out) const;
    void ground_observations3(aw_ground_obs3* out) const;
    // One entry per entry of neighbours() and of ranges(), in the same order.
    void neighbours3(aw_neighbour3* out) const;
    void ranges3(aw_range3* out) const;
    void imu3(aw_imu_reading3* out) const;
    void truth4(aw_state4* out) const;  // all zero on models 1 to 3
    // Switches the closest-approach search on or off (off at the start).
    void track_separation(bool on);
    bool tracking() const { return track_; }
    // The smallest gap to another drone over the ticks of the last control step
    // (before the first: as they stand), infinity if there was none. Only while
    // tracking.
    void min_separation(double* out) const {
        std::copy(gap_.begin(), gap_.end(), out);
    }
    // Model 4: the wind at drone i's centre now, m/s.
    Vec3 wind4(size_t i) const;
    // Force and torque on a model 4 drone for a given airspeed, body rates and
    // rotor speeds. Changes nothing. Same return rule as step().
    int rotor_model(int32_t drone_id, const double* airspeed, const double* rates,
                    const double* rotor_speeds, double* force, double* torque,
                    std::string& error) const;
    void out_of_range_counts(int64_t* out) const {
        std::copy(state_.out_of_range.begin(), state_.out_of_range.end(), out);
    }
    const std::vector<aw_range>& ranges() const { return state_.ranges; }
    const std::vector<aw_neighbour>& neighbours() const { return state_.neighbours; }

    // These move up to `max` queued entries into `out`; they return how many.
    int events(aw_event* out, int max);
    int received(aw_radio_msg* out, int max);
    int radio_outcomes(aw_radio_outcome* out, int max);

    // The whole changing state as bytes.
    std::vector<uint8_t> snapshot() const;
    // False, with `error` set and nothing changed, if the bytes are not a good
    // snapshot of a world with this scenario.
    bool restore(const void* data, size_t size, std::string& error);

    size_t drone_count() const { return scenario_.drones.size(); }
    double time() const { return static_cast<double>(state_.tick) * kDt; }
    bool done() const { return state_.end_reason != kEndNone; }

    const Scenario& scenario() const { return scenario_; }
    const WorldState& state() const { return state_; }
    WorldState& state() { return state_; }  // for tests

private:
    const Scenario scenario_;
    const bool     cheat_;
    const Maths    math_;  // std:: for models 1 to 3, pm:: for model 4
    WorldState     state_;
    VoxelGrid      voxels_;  // 3D: empty unless set_voxels was called

    std::vector<model4::Airframe> frames_;  // model 4: one per drone type

    // The closest approach (aw_min_separation), when asked for. It only looks:
    // none of this is part of the state, and it has a grid of its own.
    bool track_ = false;
    std::vector<double>   gap_;       // per drone, over the ticks of this step
    std::vector<int32_t>  gap_in_;    // 1 = counts in this tick
    std::vector<uint32_t> gap_near_;  // the closest drone last tick, to start from
    Grid                  gap_grid_;

    // Model 4, worked out afresh at the start of every tick (none of it is state).
    model4::Ripples             ripples_;  // the wind field's waves
    std::vector<double>         ripple_now_;  // rate x time + phase of each
    uint64_t                    ripple_seed_ = 0;  // the seed they were drawn from
    std::vector<Vec3>           air_;    // the wind at each drone's centre
    std::vector<Vec3>           wake_;   // downwash: kMaxRotors hubs, then the centre
    std::vector<uint8_t>        in_wake_;
    std::vector<double>         under_;  // the height of what is below each hub
    std::vector<model4::Wake>   wakes_;  // one per drone that blows one
    std::vector<uint32_t>       wake_by_, wake_order_;  // whose they are; by position
    Grid                        wake_grid_;
    std::vector<int32_t>        wake_at_;  // 1 = can stand in a wake

    // Largest values over all drone types, for the grid.
    double max_radius_ = 0.0;
    double max_neighbour_range_ = 0.0;
    double max_radio_range_ = 0.0;
    double max_beam_range_ = 0.0;
    bool any_imu_ = false;  // some drone type has an IMU (model 3)

    // Both follow from state_.faults (refresh_effects).
    std::vector<Effects> effects_;                  // per drone
    std::vector<std::vector<int32_t>> dead_beams_;  // per drone
    std::vector<std::vector<Burst>> bursts_;        // per drone

    // Work space only, rebuilt each time it is used (not part of the state).
    Grid grid_;
    std::vector<size_t> near_;
    std::vector<std::pair<size_t, size_t>> hits_;
    struct Pair4 {  // two drones touching on model 4
        double at[3];    // their midpoint: the order of the impulses
        double n[3];     // from the second to the first
        double overlap;
        size_t i, j;
    };
    struct Hit4 {
        size_t i, other;
        bool fast;
    };
    std::vector<Pair4> pairs4_;
    std::vector<Hit4> hit4_;
    std::vector<const Obstacle*> near_obstacles_;
    std::vector<double> air2_;     // model 2: airspeed squared in this tick, per drone
    std::vector<int32_t> msg_no_;  // model 2: messages so far per sender, this step
    std::vector<Vec3> before_;     // model 3: where each drone was before this tick moved it

    const DroneType& type_of(size_t i) const { return scenario_.types[scenario_.drones[i].type]; }
    // Index of the drone with this id, or drone_count().
    size_t index_of(int32_t id) const;
    bool active(size_t i) const { return state_.status[i] == AW_DRONE_ACTIVE; }
    bool model2() const { return scenario_.model == 2; }
    bool model4() const { return scenario_.model == 4; }
    bool three_d() const { return scenario_.three_d(); }  // models 3 and 4
    // Models 2 to 4 key their neighbour, radio, ground link and fault draws.
    bool keyed_model() const { return scenario_.model >= 2; }
    Vec3 position(size_t i) const { return {state_.x[i], state_.y[i], state_.z[i]}; }
    // Between two drones: flat on models 1 and 2, 3D on models 3 and 4.
    double distance(size_t i, size_t j) const {
        const double flat = math_.hypot(state_.x[j] - state_.x[i], state_.y[j] - state_.y[i]);
        return three_d() ? math_.hypot(flat, state_.z[j] - state_.z[i]) : flat;
    }
    // True if the override AW_OVR_* is on for drone i. Every random draw is made
    // whether or not it is, so nothing else in the run moves.
    bool overridden(size_t i, int kind) const { return (state_.overrides[i] >> kind) & 1u; }

    // All four kinds of step (aw_command or aw_command3).
    template <class Command>
    int run_step(const char* fn, const Command* cmds, int n, bool ground,
                 std::string& error);
    void tick();
    Vec2 wind_at(size_t i) const;  // steady + zones + gust, as drone i feels it
    void update_gust(size_t i);
    void move_velocity_drone(size_t i);
    void move_turn_drone(size_t i);
    void drain_battery(size_t i);
    void hit_walls(size_t i);
    void hit_obstacles(size_t i);
    void hit_drones();
    void crash(size_t i);
    void lose(size_t i, int reason);  // AW_LOST_*: out of play, with the event
    void check_waypoint(size_t i);
    void check_end();
    void sense();
    void sense_neighbours();
    void sense_ranges();
    aw_obs3 observation(size_t i) const;

    void measure_gaps();  // over the drones in gap_in_

    // world4.cpp: model 4
    void start4();                        // the initial state, in the constructor
    void make_waves4();                   // the wind field of state_.seed
    void look4();                         // wind, downwash and what is below, for all
    void downwash4();
    void move4(size_t i);                 // one tick: controller, motors, forces
    bool moving4(size_t i) const {        // in play, or a wreck not yet at rest
        return active(i) || !(state_.body[i].flags & kResting);
    }
    double rotor_limit(size_t i) const;   // the most its rotors can turn now, rad/s
    // What the velocity loop wants for this tick: the force (N, world), its
    // direction and the attitude that goes with it.
    struct Plan4 {
        Vec3 force;
        Vec3 axis{0.0, 0.0, 1.0};
        model4::Quat wanted;
        double thrust = 0.0;  // collective of an attitude command, N
    };
    Plan4 plan4(size_t i, Vec3 wind);
    void battery4(size_t i, bool drain);
    Vec3 own_air_force4(size_t i, Vec3 wind) const;  // what the velocity loop cancels
    void truth3_of4(size_t i, aw_state3& out) const;  // tilt and thrust

    // contact4.cpp: model 4 contact (section 6)
    void bump4();                 // model 4: edges, obstacles and drones, once per tick
    void bump_world4(size_t i);
    void bump_drones4();
    bool new_bump(size_t i, int32_t what, int64_t other);  // false while one goes on
    void stand4(size_t i);        // lifts a drone that starts with a foot under a surface
    // Whether a contact point can reach a surface in this tick; fills near_obstacles_
    // with the obstacles whose tops it could be.
    bool near_surface4(size_t i);
    // The height of the ground or the highest top under (x, y) that is at most
    // `bound`. Obstacles: those of near_obstacles_.
    double surface4(double x, double y, double bound) const;
    Contact4 contact4(size_t i, const model4::Mat& at, Vec3& rate, const double* start_z,
                      double thrust);

    // world3.cpp: models 3 and 4
    double wind_up_at(size_t i) const;  // the vertical part of the wind
    void move3(size_t i);
    void fly_multicopter(size_t i);
    void fly_turn3(size_t i);
    void fall(size_t i);
    void cut_motors(size_t i);
    void touch_surfaces(size_t i);  // the ground and the tops of obstacles
    double surface_below(size_t i) const;  // the height it would come to rest at
    void sense_height(size_t i, bool fresh);
    void sense_ranges3();
    void sense_imu(size_t i);  // after sense() has filled the truth into the readings
    void sense_imu4(size_t i);  // world4.cpp: what a real IMU feels
    void add_imu_noise(size_t i);

    // faults.cpp
    void update_faults();  // ends and starts, at the start of a control step
    void start_fault(size_t i, int32_t kind, int32_t beam, double strength,
                     int64_t duration_steps, int32_t source);
    bool fault_running(size_t i, int32_t kind, int32_t beam) const;
    void refresh_effects();

    // radio.cpp
    // `loss` plus the jamming zones that hold a or b; `keep` is the chance of
    // getting past the radio faults.
    double link_loss(double loss, Vec3 a, Vec3 b, double keep) const;
    // When something sent now arrives after `delay` seconds, in ticks.
    double arrival(double delay) const;
    // The tick on which a radio message arriving at `when` is delivered.
    int64_t due_after_send(double when) const;
    // True if drone i is in range of the ground station.
    bool in_ground_range(size_t i) const;
    // Draws whether a ground-link message to (kUp) or from (kDown) drone i gets
    // through.
    bool ground_link_ok(size_t i, int direction);
    // The AW_CAUSE_* bits for a message lost between a and b: every loss source
    // that was above 0. `fault`: a loss fault was running on one of the ends.
    int32_t loss_cause(double base, Vec3 a, Vec3 b, bool fault) const;
    // The same for the ground link of drone i.
    int32_t ground_loss_cause(size_t i) const;
    // Records the final fate, as of now, of a message that left on tick `sent`,
    // for one receiver (or counts it, or nothing: state_.outcome_detail).
    void finalise(int64_t sent, int32_t link, int32_t msg_id, int32_t from_id, int32_t to_id,
                  int32_t outcome, int32_t cause = 0);
    void send_uplink(const aw_command3& cmd, size_t i);
    void apply_uplink();
    void send_downlink();
    void deliver_downlink();
    void send_outbox();
    void deliver_radio();
    // Fills near_ with the active drones other than i within `range` of drone i,
    // in id order. grid_ must hold the current positions. `flat`: measured on x
    // and y only, on model 3 too.
    void find_near(size_t i, double range, bool flat = false);
    void build_grid(double min_cell);
    void emit(int32_t type, int32_t drone_id, int32_t other_id, double value);
};

}  // namespace aw

#endif  // AW_WORLD_H
