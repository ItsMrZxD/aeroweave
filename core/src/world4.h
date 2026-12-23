// Engine model 4: a rigid body on spinning rotors (docs/model4.md
// sections 1 to 5). Here: its state per drone, what is worked out once per drone
// type, and the physics as plain functions that change no world (the engine,
// aw_rotor_model and the tests all use these): rotors, body, rotation, mixer,
// downwash, ground effect and the wind field.
//
// World axes: z up. Body axes: x forward, y left, z up along the thrust.
// All maths outside + - * / sqrt goes through pm::.
#ifndef AW_WORLD4_H
#define AW_WORLD4_H

#include <cstdint>
#include <vector>

#include "aeroweave.h"
#include "scenario.h"
#include "vec2.h"

namespace aw {

const double kGravity = 9.81;  // m/s^2

// Bits of Body4::flags.
const int64_t kResidualWaiting = 1;  // the last tick's force residual is to be taken in
const int64_t kTouching = 2;         // it touched something in the last tick
const int64_t kResting = 4;          // a wreck that lies still: nothing more happens to it

// What a model 4 drone has beyond model 3's state. All of it is in the snapshot.
struct Body4 {
    double q[4] = {1.0, 0.0, 0.0, 0.0};  // body to world: w, x, y, z
    double rate[3] = {};                 // body rates, rad/s
    double rotor[kMaxRotors] = {};       // rotor speeds, rad/s
    // Disturbance estimates (amendment 13): what the drone does beyond what it
    // expects of itself, and the last tick's force difference still to be taken in.
    double force_est[3] = {};            // N, world
    double torque_est[3] = {};           // N m, body
    double residual[3] = {};             // N, world
    double wake = 0.0;                   // downwash at its centre in the last tick, m/s
    double yaw = 0.0;                    // wanted yaw, rad
    double cmd_d = 0.0;                  // fourth number of the last command
    double voltage = 0.0;                // of the pack, V
    double power = 0.0;                  // taken from it, W
    int64_t kind = AW_CMD_VELOCITY;      // AW_CMD_* of the last command
    int64_t flags = 0;                   // kResidualWaiting, kTouching, kResting
};

namespace model4 {

struct Quat {
    double w = 1.0, x = 0.0, y = 0.0, z = 0.0;
};

// A rotation as its matrix: the columns are the body axes in the world.
struct Mat {
    Vec3 x, y, z;
    Vec3 to_world(Vec3 v) const {
        return {x.x * v.x + y.x * v.y + z.x * v.z, x.y * v.x + y.y * v.y + z.y * v.z,
                x.z * v.x + y.z * v.y + z.z * v.z};
    }
    Vec3 to_body(Vec3 v) const {
        return {x.x * v.x + x.y * v.y + x.z * v.z, y.x * v.x + y.y * v.y + y.z * v.z,
                z.x * v.x + z.y * v.y + z.z * v.z};
    }
};

Mat matrix(Quat q);
Quat multiply(Quat a, Quat b);
Quat normalized(Quat q);
Quat yaw_quat(double yaw);
// The turn made by the body rate `rate` in h seconds.
Quat turn_quat(Vec3 rate, double h);

// What the engine works out once per drone type.
struct Airframe {
    int rotors = 4;
    double mass = 1.0;
    double x[kMaxRotors] = {}, y[kMaxRotors] = {};  // hub positions, body axes, m
    double spin[kMaxRotors] = {};                   // +1 counter-clockwise from above
    // The mixer: rotor i gives T/n + mix_x[i] tau_x + mix_y[i] tau_y + mix_z[i] tau_z.
    double mix_x[kMaxRotors] = {}, mix_y[kMaxRotors] = {}, mix_z[kMaxRotors] = {};
    Vec3 inertia, inverse_inertia;
    // Rotor coefficients in this air: the type's hold at 1.225 kg/m^3 and go with
    // the density (amendment 8).
    double kt = 0.0, km = 0.0, jr = 0.0;
    double inflow = 0.0;  // kt / zero_thrust_pitch
    double drag = 0.0;    // rotor_drag
    double hover = 0.0;   // the rotor speed that holds the weight, rad/s
    // Forward lift per rotor is lift * w * V2 / (1 + V2 * lift_fade): lost downwash
    // times blade speed, so translational_lift / hover, and 1 / (2 v0)^2 with v0
    // the downwash speed in hover, because it levels off.
    double lift = 0.0, lift_fade = 0.0;
    Vec3 body_drag;                 // 0.5 rho CdA per axis
    double tumble = 0.0;            // 0.5 rho a^5
    double min_speed = 0.0, max_speed = 0.0;  // rotor speeds at full voltage, rad/s
    double per_kt = 0.0;                      // 1 / kt, 0 in no air
    double share_up = 1.0, share_down = 1.0;  // of the way to its command per substep
    // The flight controller.
    double k_rate = 0.0, k_att = 0.0, kv = 0.0;
    double tan_max_tilt = 0.0;
    // Disturbance estimates: the share of the way to a new value, per substep
    // for the torque (T_t = motor_tau_up) and per tick for the force (1/k_att).
    double torque_share = 1.0, force_share = 1.0;
    // Half of the sum of |y| and of |x| over the hubs: the lever of the most
    // torque about x and about y.
    double roll_arm = 0.0, pitch_arm = 0.0;
    double reach = 0.0;  // centre to the farthest hub, m
    // Contact with ground and tops (amendment 16), body axes: a foot under each
    // hub, skid_height down, then a rotor tip outwards of each.
    Vec3 point[2 * kMaxRotors];
    double point_reach = 0.0;  // centre to the farthest of them
    // The rotor discs: their radius and total area, and the diameter of the jet
    // they blow (sqrt(2 S / pi)).
    double rotor_radius = 0.0, disc_area = 0.0, jet = 0.0;
};

// h: the length of a substep, s.
Airframe make_airframe(const DroneType& type, double air_density, double h);

// What reaches one rotor besides the wind and the drone's own motion: downwash,
// ground effect and a broken rotor.
struct RotorAir {
    Vec3 extra;           // air velocity on top of the wind, body axes, m/s
    double ground = 1.0;  // thrust factor G of the ground effect
    double health = 1.0;  // factor on thrust and torque
};

// Force and torque on the body, body axes.
struct Wrench {
    Vec3 force;
    Vec3 torque;
    double thrust = 0.0;  // the rotors' thrusts added up
};

// The rotors: thrust, in-plane drag, their moments and the motors' reaction
// torque (not the gyroscopic and speeding-up torques: rotate() has those).
// u: the body's velocity through the air at its centre, body axes. speed and
// air: one per rotor. clean: if given, also the wrench the same rotors would
// have undamaged, away from any wake or ground, which is what a controller expects.
Wrench rotors(const Airframe& a, Vec3 u, Vec3 rate, const double* speed, const RotorAir* air,
              Wrench* clean = nullptr);
// Drag of the body, and the torque that damps a tumble.
Vec3 body_drag(const Airframe& a, Vec3 u);
Vec3 tumble_drag(const Airframe& a, Vec3 rate);
// The rotors' angular momentum about body z.
double rotor_momentum(const Airframe& a, const double* speed);

// Rotor thrusts for a collective thrust and a torque, each within lo..hi: yaw
// is given up first, then the collective moves, then roll and pitch shrink.
void mix(const Airframe& a, double collective, Vec3 torque, double lo, double hi,
         double* thrust);

// One substep of rotation. The world angular momentum of body and rotors changes
// by the torque alone, so without one it is kept exactly. rotors0 and rotors1:
// the rotor momentum before and after the motors moved. at = matrix(q) on the way
// in and on the way out, so that a substep works it out once.
void rotate(const Airframe& a, Quat& q, Mat& at, Vec3& rate, double rotors0, double rotors1,
            Vec3 torque, double h);

// The attitude with its z axis along `axis` (length 1, not level) and its y axis
// at right angles to it and to the heading whose sine and cosine these are.
Quat attitude_for(Vec3 axis, double sin_yaw, double cos_yaw);
// The body rates that turn q towards `wanted`: its thrust axis first, then yaw
// (weight 0.4). at = matrix(q); `axis` is the z axis of `wanted`.
Vec3 rates_towards(Quat q, const Mat& at, Vec3 axis, Quat wanted, double k_att);

/* ---- Downwash and ground effect (section 5) ------------------------------- */

// The jet one drone blows.
struct Wake {
    Vec3 from;          // the drone's centre
    Vec3 axis;          // unit: where the jet goes (it trails a moving drone)
    Vec3 down;          // unit, against the drone's thrust: the way its air moves
    double speed = 0.0;  // w0 = 2 v0, m/s
    double jet = 0.0;    // D, m
};

// False if it blows none (no thrust, no air).
bool make_wake(const Airframe& a, double thrust, double air_density, Vec3 centre, Vec3 up,
               Vec3 wind_past, Wake& out);
// The air velocity (world) the jet adds at p.
Vec3 wake_at(const Wake& w, Vec3 p);
// The share of a wake's width, squared, past which it is left out: exp(-ln2 x 30)
// is under a billionth.
const double kWakeCut = 30.0;
const double kWakeEnd = 50.0;  // jet diameters; fades from 40

// Cheeseman and Bennett: the thrust factor of a rotor this high over a surface.
double ground_effect(double height, double rotor_radius);

/* ---- Wind (section 4) ----------------------------------------------------- */

// The share of the wind at 10 m that blows at height z over roughness z0.
double wind_profile(double z, double z0);

// The waves ready to use, velocity amp cos(k.p + rate t + phase) each, held
// number by number so that two are worked out at once. `count` is even: a wave
// of no strength fills an odd list up.
struct Ripples {
    size_t count = 0;
    std::vector<double> kx, ky, kz, ax, ay, az, rate, phase;
};

// The 48 waves of a seed (amendment 7): 16 random sets of three directions at
// right angles, wave numbers one per equal share of the Dryden energy spectrum.
std::vector<Wave> draw_waves(uint64_t seed, double sigma, double length, double time);
// mean: the steady wind at 10 m, which carries the field along.
Ripples prepare_waves(const std::vector<Wave>& waves, Vec3 mean);
// The field at p, with tau[j] = rate_j t + phase_j worked out beforehand.
Vec3 turbulence(const Ripples& ripples, const double* tau, Vec3 p);

// Largest body rates the controller asks for, rad/s.
const double kMaxRate = 10.0;     // roll and pitch
const double kMaxYawRate = 3.0;   // about z

}  // namespace model4
}  // namespace aw

#endif  // AW_WORLD4_H
