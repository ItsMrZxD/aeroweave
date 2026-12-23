// Scenario: the fixed part of a world, loaded once and never changed.
// Format version 1, see docs/design.md.
#ifndef AW_SCENARIO_H
#define AW_SCENARIO_H

#include <cstdint>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "geometry.h"

namespace aw {

const int    kPhysicsHz = 200;
const double kDt = 1.0 / kPhysicsHz;  // s, one physics tick
const int    kMaxRotors = 8;          // model 4

struct RangeFinder {
    int    beams = 0;         // 0 = no range finder
    double fov = 6.2832;      // rad
    double max_range = 20.0;  // m
    double noise = 0.05;      // m, std dev
    double p_short = 0.0;     // chance 0..1 of each kind of wrong reading
    double p_max = 0.0;
    double p_rand = 0.0;
};

// What only a model 4 drone type has (docs/model4.md section 2; "radius"
// defaults to arm + rotor_radius there). The
// defaults are a camera quad of about 1 kg with 8 inch propellers. "computed":
// from the others or from textbook figures for that propeller; "guess": not
// measured, to be replaced by sourced presets. mass is shared with model 3.
struct Frame4 {
    double inertia[3] = {0.007, 0.007, 0.012};  // kg m^2; guess (motors at the arm ends)
    int    rotors = 4;                  // 4, 6 or 8, layout "x"
    double arm = 0.17;                  // m, centre to hub; guess (330 mm class frame)
    // "arm": [x, y], 4 rotors only: the lever arms along the nose and to the side,
    // for a frame that is not square. 0 = arm at 45 degrees.
    double arm_x = 0.0, arm_y = 0.0;
    double rotor_radius = 0.1016;       // m, 8 inch propeller
    double thrust_coeff = 5.3e-6;       // N s^2; computed, CT 0.1 for that propeller
    double torque_coeff = 7.0e-8;       // N m s^2; computed, CP 0.04
    double rotor_inertia = 3.0e-5;      // kg m^2; guess (propeller and motor bell)
    double max_rotor_speed = 1100.0;    // rad/s; guess, thrust 2.6 x the weight
    double min_rotor_speed = 100.0;     // rad/s; guess, idle
    double zero_thrust_pitch = 0.022;   // m/rad; guess, from a 4.5 inch pitch
    double rotor_drag = 6.0e-5;         // kg/rad; guess, 0.17 N per m/s at hover
    double translational_lift = 0.002;  // N per (m/s)^2 and rotor, at low speed; guess
    double drag_area[3] = {0.01, 0.01, 0.03};  // CdA, m^2; guess, falls at 23 m/s
    double skid_height = 0.08;          // m; guess
    bool   hold_yaw = false;            // "yaw": "hold"; default "travel"
    // Controller gains; 0 = from the motors (section 3, amendment 6).
    double k_rate = 0.0, k_att = 0.0, kv = 0.0;
    // The "battery" block (section 7, amendment 27). Without one it never drains.
    bool   battery = false;
    double capacity_wh = 0.0;
    double cells = 4.0;
    double resistance = 0.0;  // ohm, the whole pack
    double idle_power = 0.0;  // W, all but the rotors
    double efficiency = 1.0;  // shaft power out of electric power
};

struct DroneType {
    std::string name;
    double radius = 0.3;          // m
    double max_speed = 10.0;      // m/s
    double max_accel = 5.0;       // m/s^2
    double response_time = 0.2;   // s
    double drag = 0.1;            // 1/s
    double position_noise = 0.5;  // m, std dev per axis
    double velocity_noise = 0.1;  // m/s, std dev per axis
    double heading_noise = 0.02;  // rad, std dev

    bool   turn = false;          // takes turn commands instead of velocity commands
    double min_speed = 0.0;       // m/s, turn drones only
    double max_turn_rate = 1.0;   // rad/s, turn drones only
    double max_bank = 0.0;        // rad, turn drones only; 0 = no bank limit

    double neighbour_range = 0.0;  // m, 0 = no neighbour sensor
    double neighbour_noise = 0.3;  // m, std dev per axis
    double neighbour_miss = 0.0;   // chance 0..1

    double radio_range = 0.0;  // m, 0 = no radio
    double radio_loss = 0.0;   // chance 0..1, per receiver
    double radio_delay = 0.0;  // s

    double hover_drain = 0.0;  // battery per second; both 0 = never drains
    double speed_drain = 0.0;  // battery per second and (m/s)^2

    int    position_period = 1;         // control steps per GPS reading
    double position_drift = 0.0;        // m, std dev of the slow GPS error
    double position_drift_time = 60.0;  // s
    double velocity_bias = 0.0;         // m/s, std dev of the constant bias
    double heading_drift = 0.0;         // rad/sqrt(s), compass random walk

    RangeFinder range;

    // Model 3 only.
    double mass = 1.0;             // kg; checked, but the physics is per unit mass
    double thrust_ratio = 2.0;     // max thrust / weight
    double max_tilt = 0.6;         // rad
    double max_climb = 3.0;        // m/s
    double max_descent = 2.0;      // m/s
    double crash_speed = 2.0;      // m/s, faster onto the ground or a top = crash
    double motor_tau_up = 0.03;    // s; 0 = no lag
    double motor_tau_down = 0.06;  // s
    double tilt_tau = 0.1;         // s
    double baro_noise = 0.1;       // m, std dev
    double baro_drift = 0.01;      // m/s per sqrt(s), random walk
    double position_noise_z = 0.0;  // m, std dev; default 1.5 x position_noise
    double position_drift_z = 0.0;  // m; default 1.5 x position_drift
    std::vector<double> range_rows{0.0};  // elevation of each range finder row, rad
    bool range_down = false;
    bool range_up = false;
    bool imu = false;               // report acceleration and turn rates (aw_imu3)
    double imu_accel_noise = 0.0;   // m/s^2, std dev per axis
    double imu_gyro_noise = 0.0;    // rad/s, std dev per axis

    Frame4 frame;  // model 4 only

    // Beams of the range finder on model 3: all rows, and with down and up.
    int row_beams() const { return range.beams * static_cast<int>(range_rows.size()); }
    int all_beams() const {
        return range.beams == 0 ? 0 : row_beams() + (range_down ? 1 : 0) + (range_up ? 1 : 0);
    }
};

struct Waypoint {
    double x = 0.0;
    double y = 0.0;
    double radius = 1.0;
    double z = 0.0;
    bool   has_z = false;  // given: reached on 3D distance (model 3)
};

struct DroneSpec {
    int32_t id = 0;
    size_t  type = 0;  // index into Scenario::types
    double  x = 0.0;
    double  y = 0.0;
    double  heading = 0.0;
    double  z = 0.0;  // 0 on models 1 and 2
    std::vector<Waypoint> waypoints;  // visited in this order
};

struct WindZone {
    Obstacle shape;
    Vec2     wind;  // m/s
    double   wind_z = 0.0;  // m/s, model 3
};

// One wave of model 4's turbulence: amp e cos(k.(x - U t) + phase + omega t),
// U the steady wind at 10 m.
struct Wave {
    Vec3   k, e;  // wave vector (rad/m), direction of the velocity it gives
    double amp = 0.0, phase = 0.0, omega = 0.0;  // m/s, rad, rad/s
};

struct Wind {
    bool   on = false;  // false = no wind at all
    Vec2   steady;      // m/s
    double steady_z = 0.0;  // m/s, model 3
    double gust_strength = 0.0;  // m/s, std dev per axis; 0 = no gust draws
    double gust_time = 4.0;      // s
    std::vector<WindZone> zones;
    // Model 4 only. There gust_strength and gust_time shape a field of waves
    // that all drones share, and "waves" gives that field outright.
    double roughness = 0.1;       // m, of the log profile; 0 = the same at every height
    double gust_length = 20.0;    // m
    std::vector<Wave> waves;
};

struct RadioZone {
    Obstacle shape;
    double   loss = 0.0;  // chance 0..1
};

struct GroundStation {
    bool   on = false;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;      // m, model 3
    double range = 0.0;  // m
    double loss = 0.0;   // chance 0..1
    double delay = 0.0;  // s
};

// FaultEntry::target when it is not one drone.
const int kTargetAll = -1;
const int kTargetAny = -2;

// A number of control steps meaning "until the end of the run".
const int64_t kForever = INT64_MAX;

struct FaultEntry {
    bool    timed = true;         // false: random, with `chance` at every control step
    int64_t start_step = 0;       // timed: the control step it starts at
    double  chance = 0.0;         // random: chance per control step
    int     target = kTargetAll;  // index into Scenario::drones, or kTarget*
    int32_t kind = 0;             // AW_FAULT_*
    int32_t beam = 0;             // the two range-finder beam faults only
    double  strength = 0.0;
    int64_t duration_steps = kForever;
};

// Number of control steps (each `step_time` seconds) that cover `seconds`.
int64_t steps_for(double seconds, double step_time);

// Model 3: a drone this close to a top is resting on it, not inside.
const double kRestSlack = 1e-9;  // m

// True if a drone of radius (and half-height) r at height z shares heights with
// the obstacle. Touching its top does not count: that is resting on it.
inline bool heights_overlap(const Obstacle& o, double z, double r) {
    return z - r < o.z1 - kRestSlack && z + r >= o.z0;
}

// False if a fault of this kind cannot have this strength.
bool fault_strength_ok(int32_t kind, double strength);

struct Scenario {
    std::string name;
    int     model = 2;  // engine model: 1 (as in 0.0.x), 2, 3 (3D) or 4 (3D, rigid body)
    bool    three_d() const { return model >= 3; }
    int     substeps = 4;          // model 4: parts of a physics tick
    double  air_density = 1.225;   // model 4, kg/m^3
    double  width = 0.0;
    double  height = 0.0;
    double  ceiling = 50.0;        // m, model 3
    double  start_altitude = 5.0;  // m, model 3: for a drone without "z"
    int     ticks_per_step = 4;
    double  time_limit = 0.0;      // s
    int64_t time_limit_ticks = 0;
    bool    end_on_mission_done = true;
    bool    collisions_crash = true;  // false = "ignore"
    std::vector<Obstacle> obstacles;
    Wind wind;
    std::vector<RadioZone> radio_zones;
    GroundStation ground;
    std::vector<FaultEntry> faults;  // in file order
    uint64_t check = 0;  // hash of the scenario text; snapshots carry it
    std::vector<DroneType> types;
    std::vector<DroneSpec> drones;  // sorted by id
};

// Message starts with "scenario: " and names the key.
class ScenarioError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

// Reads and checks a scenario from JSON text. Throws ScenarioError.
Scenario load_scenario(std::string_view json_text);

}  // namespace aw

#endif  // AW_SCENARIO_H
