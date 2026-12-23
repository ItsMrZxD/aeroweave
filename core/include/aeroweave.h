/*
 * AEROWEAVE engine C API.
 *
 * How our C++ engine exposes itself to Python (docs/design.md section 2).
 * Rules:
 *   - Plain C structs, whole fleet per call.
 *   - The engine never calls back into Python.
 *   - Errors are return codes (AW_OK or a negative AW_ERR_*), plus aw_last_error().
 *   - Bump AW_API_VERSION whenever a struct or function signature changes.
 *     Python refuses an engine with a different version.
 */
#ifndef AEROWEAVE_H
#define AEROWEAVE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#if defined(_WIN32) && defined(AW_BUILD_DLL)
#  define AW_API __declspec(dllexport)
#elif defined(_WIN32)
#  define AW_API __declspec(dllimport)
#else
#  define AW_API
#endif

#define AW_API_VERSION 12  /* 2: aw_build_info. 3: neighbours, radio. 4: faults, ranges, ground link. 5: radio outcomes. 6: overrides. 7: outcome detail. 8: engine model, gps_jump, range_burst. 9: engine model 3 (3D). 10: aw_set_voxels. 11: aw_imu3 (model 3 IMU). 12: engine model 4, its commands, aw_truth4, aw_rotor_model, aw_min_separation */

/* ---- Return codes ------------------------------------------------------ */
#define AW_OK                    0
#define AW_ERR_INVALID_ARG      -1   /* null pointer, bad count, bad value   */
#define AW_ERR_NOT_IMPLEMENTED  -2   /* function exists but is not built yet */
#define AW_ERR_SCENARIO         -3   /* scenario JSON could not be used      */
#define AW_ERR_BUFFER_TOO_SMALL -4   /* output buffer too small              */
#define AW_ERR_INTERNAL         -5   /* unexpected error inside the engine   */

/* ---- Command kinds (aw_command.kind) ---------------------------------- */
#define AW_CMD_NONE      0   /* keep the last command (start: velocity 0) */
#define AW_CMD_VELOCITY  1   /* a = vx, b = vy          (m/s)            */
#define AW_CMD_TURN      2   /* a = speed (m/s), b = turn rate (rad/s)   */
/* aw_command3 only (aw_step3, aw_step_ground3): */
#define AW_CMD_VELOCITY3  3   /* a = vx, b = vy, c = vz (m/s)                      */
#define AW_CMD_TURN3      4   /* a = speed, b = turn rate (rad/s), c = climb (m/s) */
/* Engine model 4 only, also aw_command3. A command of another model or, for
   motors, of a drone without 4 rotors is refused, and so is a number that is not
   finite. Numbers outside their range are cut to it, not refused. */
#define AW_CMD_ATTITUDE   5   /* a = roll, b = pitch (rad; together at most max_tilt),
                                 c = yaw rate (rad/s, at most 3), d = thrust (0..1) */
#define AW_CMD_RATES      6   /* a, b, c = body rates about x, y (at most 10 rad/s) and
                                 z (at most 3), d = thrust (0..1) */
#define AW_CMD_MOTORS     7   /* a, b, c, d = levels of rotors 0..3 (0..1): from
                                 min_rotor_speed (0) to the most it can turn now (1) */

/* ---- Drone status (aw_state.status) ----------------------------------- */
#define AW_DRONE_ACTIVE   0
#define AW_DRONE_CRASHED  1
#define AW_DRONE_LANDED   2   /* removed from play, e.g. empty battery */

/* ---- Observation flags (aw_obs.flags): which fields hold fresh data --
   A field without its flag holds the last reading (or 0 if there was none). */
#define AW_OBS_POSITION  0x1
#define AW_OBS_VELOCITY  0x2
#define AW_OBS_HEADING   0x4
#define AW_OBS_BATTERY   0x8
#define AW_OBS_ALTITUDE  0x10  /* aw_obs3.altitude, the barometer (model 3 only) */

/* ---- Event types (aw_event.type) -------------------------------------- */
#define AW_EV_COLLISION      1   /* other_id = other drone, or -1 for obstacle/edge */
#define AW_EV_FAULT          2   /* value = fault code                               */
#define AW_EV_GOAL_REACHED   3   /* value = goal index                               */
#define AW_EV_DRONE_LOST     4   /* value = AW_LOST_*                                */
#define AW_EV_END            5   /* end condition hit                                */
#define AW_EV_FAULT_END      6   /* value = fault code                               */
/* AW_EV_COLLISION value: 0 = world edge (model 3: or the ceiling), 1 = obstacle,
   2 = other drone, 3 = ground (model 3 only) */

/* ---- Why a drone was lost (AW_EV_DRONE_LOST value) -------------------- */
#define AW_LOST_CRASH    1
#define AW_LOST_BATTERY  2
#define AW_LOST_FAILURE  3

/* ---- Fault codes (aw_fault.kind, AW_EV_FAULT value) ------------------- */
#define AW_FAULT_GPS_DROPOUT      1   /* no position readings                      */
#define AW_FAULT_GPS_NOISE        2   /* position noise x strength                 */
#define AW_FAULT_COMPASS_DRIFT    3   /* heading error grows strength rad/s        */
#define AW_FAULT_RANGE_DEAD_BEAM  4   /* beam number `beam` reads -1               */
#define AW_FAULT_RADIO_LOSS       5   /* extra loss chance strength (0..1)         */
#define AW_FAULT_RADIO_DELAY      6   /* extra delay strength seconds              */
#define AW_FAULT_GROUND_LINK_LOSS 7   /* ground link to this drone down            */
#define AW_FAULT_MOTOR_WEAK       8   /* max speed and accel x strength (0..1)     */
#define AW_FAULT_DRONE_FAILURE    9   /* drone falls out of the sky                */
#define AW_FAULT_BATTERY_DRAIN   10   /* battery drain x strength                  */
#define AW_FAULT_GPS_JUMP        11   /* position reading off by strength m        */
#define AW_FAULT_RANGE_BURST     12   /* beams beam-1..beam+1 read strength x true */
#define AW_FAULT_BARO_DRIFT      13   /* altitude error grows strength m/s         */
#define AW_FAULT_ROTOR_FAILURE   14   /* model 4: rotor number `beam` stops        */
#define AW_FAULT_ROTOR_DAMAGE    15   /* model 4: rotor `beam` keeps strength (0..1)
                                         of its thrust, reaction torque and power  */

/* ---- Structs ------------------------------------------------------------ */
typedef struct aw_world aw_world;   /* opaque: one running simulation */

typedef struct {
    int32_t drone_id;
    int32_t kind;      /* AW_CMD_* */
    double  a;
    double  b;
} aw_command;

typedef struct {       /* what a drone's sensors report (noisy) */
    int32_t drone_id;
    int32_t flags;     /* AW_OBS_* bits: which fields below are valid */
    double  x, y;      /* m   */
    double  vx, vy;    /* m/s */
    double  heading;   /* rad, 0 = +x axis, counter-clockwise */
    double  battery;   /* 0..1 */
} aw_obs;

typedef struct {       /* exact state, for recorder, metrics and cheat mode */
    int32_t drone_id;
    int32_t status;    /* AW_DRONE_* */
    double  x, y;
    double  vx, vy;
    double  heading;
    double  radius;    /* m */
    double  battery;   /* 0..1 */
} aw_state;

typedef struct {
    double  time;      /* s, simulation time */
    int32_t type;      /* AW_EV_* */
    int32_t drone_id;  /* -1 if not about one drone */
    int32_t other_id;  /* -1 if none */
    int32_t pad;
    double  value;     /* meaning depends on type */
} aw_event;

typedef struct {       /* one drone seeing another (noisy, relative to the observer) */
    int32_t observer_id;
    int32_t other_id;
    double  dx, dy;    /* other position minus observer position (m)   */
    double  dvx, dvy;  /* other velocity minus observer velocity (m/s) */
    double  heading;   /* other drone's heading (rad, absolute)        */
} aw_neighbour;

typedef struct {       /* radio message envelope; the payload stays in Python */
    int32_t msg_id;    /* chosen by the caller, unique per run */
    int32_t from_id;   /* sender drone id */
    int32_t to_id;     /* aw_send: receiver id or -1 = everyone in range.
                          aw_received: the drone that received it */
    int32_t pad;
} aw_radio_msg;

typedef struct {       /* one range-finder beam (from the last control step) */
    int32_t drone_id;
    int32_t beam;      /* 0..beams-1 */
    double  angle;     /* rad, relative to the drone's true heading */
    double  distance;  /* m; max_range = nothing hit; -1 = dead beam */
} aw_range;

typedef struct {       /* fault injected at run time (experiment hooks) */
    int32_t kind;      /* AW_FAULT_* */
    int32_t drone_id;
    int32_t beam;      /* AW_FAULT_RANGE_DEAD_BEAM and _BURST: the beam;
                          AW_FAULT_ROTOR_*: the rotor number */
    int32_t pad;
    double  duration;  /* s; <= 0 = until the end of the run */
    double  strength;
} aw_fault;

typedef struct {       /* a drone's observation as received by the ground station */
    aw_obs  obs;       /* flags 0 if nothing ever arrived */
    double  age;       /* s since that observation was made; -1 if none */
} aw_ground_obs;

/* ---- Radio outcomes (aw_radio_outcome) -------------------------------- */
#define AW_LINK_RADIO     0   /* drone to drone (aw_send)           */
#define AW_LINK_UPLINK    1   /* ground to drone (aw_step_ground)   */
#define AW_LINK_DOWNLINK  2   /* drone to ground (observations)     */

#define AW_OUT_DELIVERED       1
#define AW_OUT_OUT_OF_RANGE    2   /* receiver beyond range when sent         */
#define AW_OUT_LOST            3   /* loss draw failed; see cause bits        */
#define AW_OUT_RECEIVER_GONE   4   /* receiver no longer active at delivery   */
#define AW_OUT_SENDER_GONE     5   /* sender inactive before it could send    */

#define AW_CAUSE_BASE_LOSS   0x1   /* the link's own loss chance was > 0     */
#define AW_CAUSE_FAULT       0x2   /* a radio_loss / ground_link_loss fault  */
#define AW_CAUSE_JAMMING     0x4   /* sender or receiver in a jamming zone   */

typedef struct {       /* final fate of one message for one receiver */
    double  sent;      /* s, when it was resolved (left the sender)            */
    double  done;      /* s, when delivered, or = sent if it never left        */
    int32_t link;      /* AW_LINK_*                                             */
    int32_t msg_id;    /* radio: caller's id; uplink/downlink: -1              */
    int32_t from_id;   /* drone id, or -1 = ground station                     */
    int32_t to_id;     /* drone id, or -1 = ground station                     */
    int32_t outcome;   /* AW_OUT_*                                              */
    int32_t cause;     /* AW_CAUSE_* bits: what made loss possible (AW_OUT_LOST) */
} aw_radio_outcome;

/* ---- Outcome detail (aw_set_outcome_detail): how much of the above is
   recorded. Random draws are the same at every level, so the flight is too. */
#define AW_OUTCOMES_ALL              0   /* every record (default)                  */
#define AW_OUTCOMES_NO_OUT_OF_RANGE  1   /* drone-to-drone out-of-range ones are only
                                            counted (aw_out_of_range_counts); ground
                                            link records are all still listed       */
#define AW_OUTCOMES_OFF              2   /* no records and no counting              */

/* ---- Overrides (aw_override): switch one source of trouble off, for
   "what if" replays. Random draws still happen and are thrown away, so
   everything else in the run stays exactly the same. ------------------- */
#define AW_OVR_PERFECT_NEIGHBOURS   1   /* no misses, no noise                          */
#define AW_OVR_PERFECT_POSITION     2   /* no noise, drift, dropout; fresh every step    */
#define AW_OVR_PERFECT_VELOCITY     3   /* no noise, no bias                            */
#define AW_OVR_PERFECT_HEADING      4   /* no noise, no compass drift                   */
#define AW_OVR_PERFECT_RANGE        5   /* true distances, no dead beams                */
#define AW_OVR_PERFECT_RADIO        6   /* no loss (base, fault, jamming); delay kept   */
#define AW_OVR_PERFECT_GROUND_LINK  7   /* uplink and downlink never lost               */
#define AW_OVR_NO_FAULTS            8   /* active faults end now, new ones don't start  */
#define AW_OVR_NO_WIND              9   /* no steady wind, zones or gusts               */
#define AW_OVR_PERFECT_ALTITUDE    10   /* no barometer noise or drift, no GPS z error  */
#define AW_OVR_NO_DOWNWASH         11   /* model 4: it feels no other drone's downwash  */

/* ---- 3D structs, used by the *3 functions --------------------------------
   Engine model 3 flies in 3D: z is up, the ground is z = 0. The 2D structs
   above stay exactly as they are. */
typedef struct {
    int32_t drone_id;
    int32_t kind;      /* AW_CMD_* */
    double  a;
    double  b;
    double  c;         /* 3D kinds only, see AW_CMD_* */
    double  d;         /* AW_CMD_ATTITUDE, _RATES and _MOTORS only */
} aw_command3;

typedef struct {       /* exact state */
    int32_t drone_id;
    int32_t status;    /* AW_DRONE_* */
    double  x, y, z;
    double  vx, vy, vz;
    double  heading;
    double  tilt;      /* rad from vertical of the thrust */
    double  thrust;    /* |thrust| / (thrust_ratio x weight), 0..1; model 4: the
                          rotors' thrust / the most they give at full voltage */
    double  radius;    /* m */
    double  battery;   /* 0..1 */
} aw_state3;

typedef struct {       /* what a drone's sensors report (noisy) */
    int32_t drone_id;
    int32_t flags;     /* AW_OBS_* bits */
    double  x, y, z;   /* GPS, m */
    double  vx, vy, vz;
    double  heading;
    double  battery;
    double  altitude;  /* barometer, m */
} aw_obs3;

typedef struct {
    int32_t observer_id;
    int32_t other_id;
    double  dx, dy, dz;
    double  dvx, dvy, dvz;
    double  heading;
} aw_neighbour3;

typedef struct {
    int32_t drone_id;
    int32_t beam;      /* row by row, then the down beam, then the up beam */
    double  angle;     /* rad, relative to the drone's true heading */
    double  elevation; /* rad, up from horizontal */
    double  distance;  /* m; max_range = nothing hit; -1 = dead beam */
} aw_range3;

typedef struct {
    aw_obs3 obs;       /* flags 0 if nothing ever arrived */
    double  age;       /* s since that observation was made; -1 if none */
} aw_ground_obs3;

/* Model 3 IMU (drone type key "imu": true): the acceleration and turn rates of
   the last control step. Frame: x forward along the drone's heading, y left, z up;
   gravity is not included (it is the kinematic acceleration, the change of the
   velocity over the step). Rotation rates follow the right-hand rule in that
   frame: roll about x (positive: the thrust leans to the right), pitch about y
   (positive: the thrust leans forward), yaw about z (positive: turning left,
   counter-clockwise from above). A turn-command drone has no thrust vector, so
   its roll and pitch rates are 0. All 0 at step 0. */
#define AW_IMU_PRESENT  0x1   /* aw_imu_reading3.flags: this drone has an IMU and is flying */
/* Model 4 sets this too: the readings are what a real IMU feels. ax, ay, az are
   the specific force (acceleration less gravity: 0, 0, 9.81 at rest) over the
   last control step, in the body axes, and the rates are the body rates about x,
   y and z. Without it (model 3) they are as described above. */
#define AW_IMU_SPECIFIC_FORCE 0x2
typedef struct {
    int32_t drone_id;
    int32_t flags;     /* AW_IMU_* bits; 0 = no IMU or out of play (the rest is 0) */
    double  ax, ay, az;                        /* m/s^2, body frame */
    double  roll_rate, pitch_rate, yaw_rate;   /* rad/s, body frame */
} aw_imu_reading3;

/* Engine model 4: the rigid body and its rotors. Body axes: x forward, y left,
   z up along the thrust; q turns body into world. Rotor i sits (i + 1/2) 360/n
   degrees from the nose, counter-clockwise, and rotor 0 spins counter-clockwise
   seen from above, the next one clockwise. All 0 (but id and status) on models
   1 to 3; rotors the drone does not have read 0. */
typedef struct {
    int32_t drone_id;
    int32_t status;              /* AW_DRONE_* */
    double  qw, qx, qy, qz;      /* attitude quaternion */
    double  wx, wy, wz;          /* body rates, rad/s */
    double  rotor0, rotor1, rotor2, rotor3, rotor4, rotor5, rotor6, rotor7; /* rad/s */
    double  voltage;             /* V, the pack's; 3.8 without a "battery"    */
    double  power;               /* W, taken by rotors and idle_power     */
    double  wake;                /* m/s of downwash at its centre */
} aw_state4;

/* ---- Functions ---------------------------------------------------------- */

/* API version this DLL was built with. Must equal AW_API_VERSION in Python. */
AW_API int         aw_api_version(void);

/* Engine version string, e.g. "0.0.1". Recorded in every run. */
AW_API const char* aw_engine_version(void);

/* Compiler, build flags and C runtime, e.g. "g++ 16.2.0 -O2, ucrt".
   Recorded in every run. */
AW_API const char* aw_build_info(void);

/* New world from a scenario (JSON text). Returns NULL on failure;
   then aw_last_error(NULL) says why. cheat != 0 marks the run as cheat mode. */
AW_API aw_world*   aw_create(const char* scenario_json, uint64_t seed, int cheat);

/* The engine model the world flies by (scenario key "model"): 1, 2, 3 or 4.
   Returns a negative error if w is NULL. */
AW_API int         aw_model_version(const aw_world* w);

/* Free a world. Safe to call with NULL. */
AW_API void        aw_destroy(aw_world* w);

/* One control step: apply n commands, advance physics. Returns AW_OK or error. */
AW_API int         aw_step(aw_world* w, const aw_command* cmds, int n);

/* Fill up to max entries. Return the number written, or a negative error. */
AW_API int         aw_observations(aw_world* w, aw_obs* out, int max);
AW_API int         aw_truth(aw_world* w, aw_state* out, int max);
AW_API int         aw_events(aw_world* w, aw_event* out, int max);  /* since last call */

/* All neighbour readings from the last control step, sorted by observer id,
   then other id. Return the number written, or a negative error. */
AW_API int         aw_neighbours(aw_world* w, aw_neighbour* out, int max);

/* Queue radio messages; they leave at the start of the next aw_step. */
AW_API int         aw_send(aw_world* w, const aw_radio_msg* msgs, int n);

/* Messages delivered since the last call, in delivery order. */
AW_API int         aw_received(aw_world* w, aw_radio_msg* out, int max);

/* Range-finder beams from the last control step, sorted by drone id, then beam. */
AW_API int         aw_ranges(aw_world* w, aw_range* out, int max);

/* Start a fault now (it takes effect from the next aw_step). */
AW_API int         aw_inject(aw_world* w, const aw_fault* f);

/* Like aw_step, but commands travel over the ground-station link
   (range, loss, delay, faults). Needs "ground" in the scenario. */
AW_API int         aw_step_ground(aw_world* w, const aw_command* cmds, int n);

/* One entry per drone (id order): latest observation the ground station has. */
AW_API int         aw_ground_observations(aw_world* w, aw_ground_obs* out, int max);

/* Outcomes finalised since the last call, in the order they were finalised. */
AW_API int         aw_radio_outcomes(aw_world* w, aw_radio_outcome* out, int max);

/* Set how much radio outcome detail is recorded (AW_OUTCOMES_*), for messages
   resolved from now on. Records already waiting stay, except that OFF drops
   them. Part of the snapshot. */
AW_API int         aw_set_outcome_detail(aw_world* w, int level);

/* One entry per drone (id order): how many of its aw_send messages ended as
   out of range, one per receiver, while the level was NO_OUT_OF_RANGE. Cumulative.
   Returns the number written, or a negative error. */
AW_API int         aw_out_of_range_counts(aw_world* w, int64_t* out, int max);

/* Turn an override on (on != 0) or off for one drone, or every drone (drone_id -1).
   Takes effect from the next aw_step. Part of the snapshot. */
AW_API int         aw_override(aw_world* w, int kind, int32_t drone_id, int on);

/* Simulation time in seconds. Returns -1.0 if w is NULL. */
AW_API double      aw_time(aw_world* w);

/* 1 if an end condition was hit, 0 if not, negative on error. */
AW_API int         aw_done(aw_world* w);

/* Save / restore full world state. aw_snapshot with buf NULL returns the size needed. */
AW_API int         aw_snapshot(aw_world* w, void* buf, int size);
AW_API int         aw_restore(aw_world* w, const void* buf, int size);

/* The 3D versions. They work on every model: on models 1 and 2 they report
   z = vz = tilt = thrust = altitude = 0, and commands ignore c. On models 3 and 4 the
   2D functions report the x/y part, and a 2D command holds the altitude. Each
   step uses whichever function was called. */
AW_API int         aw_step3(aw_world* w, const aw_command3* cmds, int n);
AW_API int         aw_step_ground3(aw_world* w, const aw_command3* cmds, int n);
AW_API int         aw_truth3(aw_world* w, aw_state3* out, int max);
AW_API int         aw_observations3(aw_world* w, aw_obs3* out, int max);
AW_API int         aw_neighbours3(aw_world* w, aw_neighbour3* out, int max);
AW_API int         aw_ranges3(aw_world* w, aw_range3* out, int max);
AW_API int         aw_ground_observations3(aw_world* w, aw_ground_obs3* out, int max);

/* One entry per drone (id order): the IMU readings of the last control step. Model 3
   and 4 drones whose type has "imu": true get flags AW_IMU_PRESENT; every other
   entry, and every entry on models 1 and 2, is all zero. */
AW_API int         aw_imu3(aw_world* w, aw_imu_reading3* out, int max);

/* One entry per drone (id order). */
AW_API int         aw_truth4(aw_world* w, aw_state4* out, int max);

/* Model 4 only: the force (N) and torque (N m) on a drone for a given velocity
   through the air (body axes, m/s), body rates (rad/s) and rotor speeds (rad/s,
   one per rotor of the drone): rotors, body drag, the damping of a tumble and the
   rotors' gyroscopic torque. Not gravity, not the torque of speeding the rotors
   up, no ground effect, wake or damage. airspeed, rates, force and torque hold 3
   numbers. No world changes. */
AW_API int         aw_rotor_model(aw_world* w, int32_t drone_id, const double* airspeed,
                                  const double* rates, const double* rotor_speeds,
                                  double* force, double* torque);

/* Measure the closest approach (on != 0) or stop. Off in a new world: the search
   costs time in every tick. Not part of the snapshot, and it only looks, so
   flights are the same either way. Every model. */
AW_API int         aw_track_separation(aw_world* w, int on);

/* One entry per drone (id order): the smallest gap to another drone, centre
   distance minus both radii (3D on models 3 and 4), over every physics tick of
   the last control step; before the first step, right after switching tracking
   on and after aw_restore, as the drones stand. A drone counts in a tick if it
   was flying when the tick began, so both of a collision are measured. Infinity
   if there was no other. An error unless aw_track_separation is on. */
AW_API int         aw_min_separation(aw_world* w, double* out, int max);

/* Models 3 and 4: give the world a voxel occupancy grid, beside its obstacles.
   Cell (ix,iy,iz) covers [origin + i*cell, origin + (i+1)*cell] on each axis. bits
   holds nbytes = ceil(nx*ny*nz / 8) bytes: bit n = (ix*ny + iy)*nz + iz, row-major
   x, y, z (z fastest), least significant bit of each byte first; 1 = solid.
   A drone touching a solid cell crashes like on an obstacle, rests on a top like
   on one, and range beams stop at the first solid cell. Only before the first step;
   calling it again replaces the grid. An error if a drone starts inside a cell.
   Not part of the snapshot: attach the same grid before restoring. */
AW_API int         aw_set_voxels(aw_world* w, double ox, double oy, double oz, double cell,
                                 int nx, int ny, int nz, const void* bits, int nbytes);

/* Last error message for this world, or for the last failed aw_create if w is NULL.
   Never returns NULL (empty string if no error). */
AW_API const char* aw_last_error(aw_world* w);

#ifdef __cplusplus
}
#endif

#endif /* AEROWEAVE_H */
