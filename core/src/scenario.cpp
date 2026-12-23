#include "scenario.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include "aeroweave.h"
#include "json.h"
#include "maths.h"

namespace aw {
namespace {

// Sanity limits. They also keep the physics far away from overflow.
const double kMaxNumber = 1e9;
const double kMinResponseTime = 1e-6;
const double kMaxTicksPerStep = 1e6;
const double kMaxBeams = 1000.0;
const size_t kMaxRows = 100;
const double kStraightUp = 1.5708;  // rad, pi/2 rounded up
const double kMaxFov = 6.2832;  // 2 pi, rounded up as in the spec
const double kMaxPositionPeriod = 1e9;
// A time this close to a whole number of control steps (in steps) is that number.
const double kStepSnap = 1e-6;
const double kMaxSteps = 1e15;
const double kQuarterTurn = 1.5707963267948966;  // rad
const int    kMaxSubsteps = 20;       // model 4
const double kMinMotorTau4 = 0.005;   // s; the gains divide by it
const double kMaxGain = 200.0;        // model 4; above it the loops go unstable
const double kMinGustLength = 0.1;    // m, model 4
const size_t kMaxWaves = 1000;        // model 4

[[noreturn]] void fail(const std::string& what) { throw ScenarioError("scenario: " + what); }

// "world" + "width" -> "world.width". An empty path means the top level.
std::string join(std::string_view path, const char* key) {
    if (path.empty()) return key;
    return std::string(path) + "." + key;
}

std::string element(const std::string& path, size_t index) {
    return path + "[" + std::to_string(index) + "]";
}

const json::Value& require(const json::Value& obj, std::string_view path, const char* key) {
    const json::Value* v = obj.find(key);
    if (!v) fail(join(path, key) + " is missing");
    return *v;
}

void check_type(const json::Value& v, json::Type type, const std::string& path) {
    if (v.type == type) return;
    const char* wanted = "null";
    switch (type) {
        case json::Type::Null:   break;
        case json::Type::Bool:   wanted = "true or false"; break;
        case json::Type::Number: wanted = "a number"; break;
        case json::Type::String: wanted = "a string"; break;
        case json::Type::Array:  wanted = "an array"; break;
        case json::Type::Object: wanted = "an object"; break;
    }
    fail(path + " must be " + wanted);
}

// Required member of a given type.
const json::Value& member(const json::Value& obj, std::string_view path, const char* key,
                          json::Type type) {
    const json::Value& v = require(obj, path, key);
    check_type(v, type, join(path, key));
    return v;
}

// Optional member of a given type: nullptr if the key is not there.
const json::Value* optional_member(const json::Value& obj, std::string_view path,
                                   const char* key, json::Type type) {
    const json::Value* v = obj.find(key);
    if (v) check_type(*v, type, join(path, key));
    return v;
}

double checked_number(const json::Value& v, const std::string& path) {
    check_type(v, json::Type::Number, path);
    if (!(std::fabs(v.number) <= kMaxNumber)) fail(path + " is too large");
    return v.number;
}

double number(const json::Value& obj, std::string_view path, const char* key) {
    return checked_number(require(obj, path, key), join(path, key));
}

double number_or(const json::Value& obj, std::string_view path, const char* key,
                 double fallback) {
    const json::Value* v = obj.find(key);
    return v ? checked_number(*v, join(path, key)) : fallback;
}

void check_positive(double value, const std::string& path) {
    if (!(value > 0.0)) fail(path + " must be greater than 0");
}

void check_not_negative(double value, const std::string& path) {
    if (!(value >= 0.0)) fail(path + " must not be negative");
}

void check_chance(double value, const std::string& path) {
    if (!(value >= 0.0 && value <= 1.0)) fail(path + " must be from 0 to 1");
}

// FNV-1a, 64 bit.
uint64_t hash_text(std::string_view text) {
    uint64_t h = 0xCBF29CE484222325ULL;
    for (const char c : text) {
        h ^= static_cast<unsigned char>(c);
        h *= 0x100000001B3ULL;
    }
    return h;
}

// Whole number from 0 to the largest int32.
int32_t drone_id(const json::Value& obj, std::string_view path, const char* key) {
    const json::Value& v = member(obj, path, key, json::Type::Number);
    const double n = v.number;
    if (!(n >= 0.0 && n <= std::numeric_limits<int32_t>::max() && std::floor(n) == n)) {
        fail(join(path, key) + " must be a whole number, 0 or more");
    }
    return static_cast<int32_t>(n);
}

// [x, y]
Vec2 pair_of(const json::Value& v, const std::string& path) {
    check_type(v, json::Type::Array, path);
    if (v.items.size() != 2) fail(path + " must be [x, y]");
    return {checked_number(v.items[0], element(path, 0)),
            checked_number(v.items[1], element(path, 1))};
}

// [x, y], or in 3D also [x, y, z]; `z` is left alone for two.
Vec2 vector_of(const json::Value& v, const std::string& path, bool three_d, double& z) {
    if (!three_d) return pair_of(v, path);
    check_type(v, json::Type::Array, path);
    if (v.items.size() != 2 && v.items.size() != 3) {
        fail(path + " must be [x, y] or [x, y, z]");
    }
    if (v.items.size() == 3) z = checked_number(v.items[2], element(path, 2));
    return {checked_number(v.items[0], element(path, 0)),
            checked_number(v.items[1], element(path, 1))};
}

// The optional "z0" and "z1" of an object, on top of what `o` has already.
void read_heights(const json::Value& v, const std::string& path, Obstacle& o) {
    o.z0 = number_or(v, path, "z0", o.z0);
    o.z1 = number_or(v, path, "z1", o.z1);
}

// Model 3, an obstacle: from the ground to the ceiling unless it says otherwise.
void read_obstacle_heights(const json::Value& v, const std::string& path, double ceiling,
                           Obstacle& o) {
    o.z0 = 0.0;
    o.z1 = ceiling;
    read_heights(v, path, o);
    check_not_negative(o.z0, path + ".z0");
    if (!(o.z1 > o.z0)) fail(path + ".z1 must be greater than z0");
}

// Model 3, a wind or radio zone: every height unless "z0" / "z1" say otherwise,
// in the zone or in its shape.
void read_zone_heights(const json::Value& zone, const std::string& path, Obstacle& shape) {
    const json::Value& inner = *zone.find("shape");
    for (const char* key : {"z0", "z1"}) {
        if (zone.find(key) && inner.find(key)) {
            fail(path + "." + key + " is given twice (in the zone and in its shape)");
        }
    }
    read_heights(inner, path + ".shape", shape);
    read_heights(zone, path, shape);
    if (!(shape.z1 > shape.z0)) fail(path + ".z1 must be greater than z0");
}

// A rect or a polygon: obstacles, wind zones and radio zones.
Obstacle read_shape(const json::Value& v, const std::string& path) {
    check_type(v, json::Type::Object, path);

    Obstacle o;
    const std::string& type = member(v, path, "type", json::Type::String).string;
    if (type == "rect") {
        o.min_x = number(v, path, "x");
        o.min_y = number(v, path, "y");
        const double w = number(v, path, "w");
        const double h = number(v, path, "h");
        check_positive(w, path + ".w");
        check_positive(h, path + ".h");
        o.max_x = o.min_x + w;
        o.max_y = o.min_y + h;
    } else if (type == "polygon") {
        o.rect = false;
        const std::string pp = path + ".points";
        const json::Value& points = member(v, path, "points", json::Type::Array);
        if (points.items.size() < 3) fail(pp + " must have at least 3 points");
        for (size_t k = 0; k < points.items.size(); ++k) {
            o.points.push_back(pair_of(points.items[k], element(pp, k)));
        }
        o.min_x = o.max_x = o.points[0].x;
        o.min_y = o.max_y = o.points[0].y;
        for (const Vec2 p : o.points) {
            o.min_x = std::min(o.min_x, p.x);
            o.max_x = std::max(o.max_x, p.x);
            o.min_y = std::min(o.min_y, p.y);
            o.max_y = std::max(o.max_y, p.y);
        }
    } else {
        fail(path + ".type must be \"rect\" or \"polygon\"");
    }
    return o;
}

RangeFinder read_range(const json::Value& v, const std::string& path) {
    RangeFinder f;
    const double beams = number_or(v, path, "beams", 16.0);
    if (!(beams >= 1.0 && beams <= kMaxBeams && std::floor(beams) == beams)) {
        fail(path + ".beams must be a whole number from 1 to 1000");
    }
    f.beams = static_cast<int>(beams);
    f.fov = number_or(v, path, "fov", f.fov);
    f.max_range = number_or(v, path, "max_range", f.max_range);
    f.noise = number_or(v, path, "noise", f.noise);
    f.p_short = number_or(v, path, "p_short", f.p_short);
    f.p_max = number_or(v, path, "p_max", f.p_max);
    f.p_rand = number_or(v, path, "p_rand", f.p_rand);
    if (!(f.fov > 0.0 && f.fov <= kMaxFov)) {
        fail(path + ".fov must be more than 0 and at most 6.2832");
    }
    check_positive(f.max_range, path + ".max_range");
    check_not_negative(f.noise, path + ".noise");
    check_chance(f.p_short, path + ".p_short");
    check_chance(f.p_max, path + ".p_max");
    check_chance(f.p_rand, path + ".p_rand");
    if (f.p_short + f.p_max + f.p_rand > 1.0 + 1e-9) {
        fail(path + ": p_short + p_max + p_rand must not be more than 1");
    }
    return f;
}

// Drone type keys that models 3 and 4 have, then those of one of them only.
const char* const kTypeKeys3d[] = {
    "mass",           "max_tilt",        "max_climb",      "max_descent", "crash_speed",
    "motor_tau_up",   "motor_tau_down",  "baro_noise",     "baro_drift",  "range_rows",
    "range_down",     "range_up",        "imu",            "imu_accel_noise",
    "imu_gyro_noise"};
const char* const kTypeKeys3[] = {"thrust_ratio", "tilt_tau"};
const char* const kTypeKeys4[] = {
    "inertia",          "rotors",          "thrust_coeff",      "torque_coeff",
    "rotor_inertia",    "max_rotor_speed", "min_rotor_speed",   "zero_thrust_pitch",
    "rotor_drag",       "translational_lift", "drag_area",      "skid_height",
    "yaw",              "k_rate",          "k_att",             "kv"};
const char* const kSensorKeys3[] = {"position_noise_z", "position_drift_z"};
// Keys of the earlier models that mean nothing on model 4, and what does it there.
struct Gone {
    const char* key;
    const char* why;
};
const Gone kGone4[] = {
    {"drag", "use drag_area and rotor_drag"},
    {"thrust_ratio", "thrust_coeff and max_rotor_speed give it"},
    {"tilt_tau", "the motors and the inertia give it"},
    {"min_speed", "it has no turn-command drones"},
    {"max_turn_rate", "it has no turn-command drones"},
    {"max_bank", "it has no turn-command drones"},
};

// The model 4 keys of a drone type.
void read_frame(const json::Value& v, const std::string& path, DroneType& t) {
    Frame4& f = t.frame;
    const auto positive = [&](const char* key, double& value) {
        value = number_or(v, path, key, value);
        check_positive(value, join(path, key));
    };
    const auto not_negative = [&](const char* key, double& value) {
        value = number_or(v, path, key, value);
        check_not_negative(value, join(path, key));
    };
    // Three numbers, all above 0 (or 0 allowed).
    const auto triple = [&](const char* key, double (&value)[3], const char* shape,
                            bool zero_ok) {
        const json::Value* list = optional_member(v, path, key, json::Type::Array);
        if (!list) return;
        const std::string lp = join(path, key);
        if (list->items.size() != 3) fail(lp + " must be " + shape);
        for (size_t k = 0; k < 3; ++k) {
            value[k] = checked_number(list->items[k], element(lp, k));
            if (zero_ok) {
                check_not_negative(value[k], element(lp, k));
            } else {
                check_positive(value[k], element(lp, k));
            }
        }
    };

    if (const json::Value* r = optional_member(v, path, "rotors", json::Type::Object)) {
        const std::string rp = path + ".rotors";
        const double count = number_or(*r, rp, "count", f.rotors);
        if (count != 4.0 && count != 6.0 && count != 8.0) fail(rp + ".count must be 4, 6 or 8");
        f.rotors = static_cast<int>(count);
        if (const json::Value* arm = r->find("arm")) {
            const std::string ap = rp + ".arm";
            if (arm->type == json::Type::Array) {
                if (f.rotors != 4) fail(ap + " as [x, y] is for 4 rotors");
                const Vec2 lever = pair_of(*arm, ap);
                check_positive(lever.x, ap + "[0]");
                check_positive(lever.y, ap + "[1]");
                f.arm_x = lever.x;
                f.arm_y = lever.y;
                f.arm = std::sqrt(lever.x * lever.x + lever.y * lever.y);
            } else {
                f.arm = checked_number(*arm, ap);
                check_positive(f.arm, ap);
            }
        }
        f.rotor_radius = number_or(*r, rp, "radius", f.rotor_radius);
        check_positive(f.rotor_radius, rp + ".radius");
        if (const json::Value* layout = optional_member(*r, rp, "layout", json::Type::String)) {
            if (layout->string != "x") fail(rp + ".layout must be \"x\"");
        }
    }
    triple("inertia", f.inertia, "[Jx, Jy, Jz]", false);
    positive("thrust_coeff", f.thrust_coeff);
    positive("torque_coeff", f.torque_coeff);
    not_negative("rotor_inertia", f.rotor_inertia);
    positive("max_rotor_speed", f.max_rotor_speed);
    not_negative("min_rotor_speed", f.min_rotor_speed);
    if (!(f.min_rotor_speed < f.max_rotor_speed)) {
        fail(path + ".min_rotor_speed must be less than max_rotor_speed");
    }
    positive("zero_thrust_pitch", f.zero_thrust_pitch);
    not_negative("rotor_drag", f.rotor_drag);
    not_negative("translational_lift", f.translational_lift);
    triple("drag_area", f.drag_area, "[x, y, z]", true);
    not_negative("skid_height", f.skid_height);
    if (const json::Value* yaw = optional_member(v, path, "yaw", json::Type::String)) {
        if (yaw->string == "hold") {
            f.hold_yaw = true;
        } else if (yaw->string != "travel") {
            fail(path + ".yaw must be \"travel\" or \"hold\"");
        }
    }
    const auto gain = [&](const char* key, double& value) {
        if (!v.find(key)) return;
        value = number(v, path, key);
        check_positive(value, join(path, key));
        if (value > kMaxGain) fail(join(path, key) + " must be at most 200");
    };
    gain("k_rate", f.k_rate);
    gain("k_att", f.k_att);
    gain("kv", f.kv);
    for (const auto& [key, tau] : {std::pair<const char*, double>{"motor_tau_up", t.motor_tau_up},
                                   {"motor_tau_down", t.motor_tau_down}}) {
        if (!(tau >= kMinMotorTau4)) fail(join(path, key) + " must be at least 0.005");
    }
}

void read_drone_type_3d(const json::Value& v, const std::string& path, double step_time,
                        DroneType& t) {
    const auto positive = [&](const char* key, double& value) {
        value = number_or(v, path, key, value);
        check_positive(value, join(path, key));
    };
    const auto not_negative = [&](const char* key, double& value) {
        value = number_or(v, path, key, value);
        check_not_negative(value, join(path, key));
    };
    positive("mass", t.mass);
    positive("thrust_ratio", t.thrust_ratio);  // model 4 has refused it: the default
    t.max_tilt = number_or(v, path, "max_tilt", t.max_tilt);
    if (!(t.max_tilt >= 0.0 && t.max_tilt < kQuarterTurn)) {
        fail(path + ".max_tilt must be 0 or more and less than 1.5707");
    }
    not_negative("max_climb", t.max_climb);
    not_negative("max_descent", t.max_descent);
    not_negative("crash_speed", t.crash_speed);
    not_negative("motor_tau_up", t.motor_tau_up);
    not_negative("motor_tau_down", t.motor_tau_down);
    not_negative("tilt_tau", t.tilt_tau);
    not_negative("baro_noise", t.baro_noise);
    not_negative("baro_drift", t.baro_drift);

    t.position_noise_z = 1.5 * t.position_noise;
    t.position_drift_z = 1.5 * t.position_drift;
    if (const json::Value* s = v.find("sensors")) {
        const std::string sp = path + ".sensors";
        t.position_noise_z = number_or(*s, sp, "position_noise_z", t.position_noise_z);
        t.position_drift_z = number_or(*s, sp, "position_drift_z", t.position_drift_z);
        check_not_negative(t.position_noise_z, sp + ".position_noise_z");
        check_not_negative(t.position_drift_z, sp + ".position_drift_z");
    }
    if (t.position_drift_z > 0.0 && t.position_drift_time < step_time) {
        fail(path + ".sensors.position_drift_time must be at least one control step");
    }

    for (const char* key : {"range_rows", "range_down", "range_up"}) {
        if (v.find(key) && t.range.beams == 0) fail(join(path, key) + " needs sensors.range");
    }
    if (const json::Value* rows = optional_member(v, path, "range_rows", json::Type::Array)) {
        const std::string rp = path + ".range_rows";
        if (rows->items.empty() || rows->items.size() > kMaxRows) {
            fail(rp + " must hold from 1 to 100 angles");
        }
        t.range_rows.clear();
        for (size_t k = 0; k < rows->items.size(); ++k) {
            const double e = checked_number(rows->items[k], element(rp, k));
            if (!(std::fabs(e) <= kStraightUp)) {
                fail(element(rp, k) + " must be from -1.5708 to 1.5708");
            }
            t.range_rows.push_back(e);
        }
    }
    if (const json::Value* b = optional_member(v, path, "range_down", json::Type::Bool)) {
        t.range_down = b->boolean;
    }
    if (const json::Value* b = optional_member(v, path, "range_up", json::Type::Bool)) {
        t.range_up = b->boolean;
    }
    if (const json::Value* b = optional_member(v, path, "imu", json::Type::Bool)) {
        t.imu = b->boolean;
    }
    not_negative("imu_accel_noise", t.imu_accel_noise);
    not_negative("imu_gyro_noise", t.imu_gyro_noise);
    if (!t.imu && (t.imu_accel_noise > 0.0 || t.imu_gyro_noise > 0.0)) {
        fail(path + ".imu_accel_noise and imu_gyro_noise need \"imu\": true");
    }
}

// The battery of a model 4 drone.
void read_pack(const json::Value& v, const std::string& path, Frame4& f) {
    f.battery = true;
    f.capacity_wh = number(v, path, "capacity_wh");
    f.cells = number_or(v, path, "cells", f.cells);
    f.resistance = number_or(v, path, "resistance", f.resistance);
    f.idle_power = number_or(v, path, "idle_power", f.idle_power);
    f.efficiency = number_or(v, path, "efficiency", f.efficiency);
    check_positive(f.capacity_wh, path + ".capacity_wh");
    if (!(f.cells >= 1.0 && f.cells <= kMaxNumber && f.cells == std::floor(f.cells))) {
        fail(path + ".cells must be a whole number, 1 or more");
    }
    check_not_negative(f.resistance, path + ".resistance");
    check_not_negative(f.idle_power, path + ".idle_power");
    check_positive(f.efficiency, path + ".efficiency");
}

DroneType read_drone_type(const std::string& name, const json::Value& v, double control_hz,
                          double step_time, int model) {
    const std::string path = "drone_types." + name;
    check_type(v, json::Type::Object, path);

    DroneType t;
    t.name = name;

    if (const json::Value* c = optional_member(v, path, "commands", json::Type::String)) {
        if (c->string == "turn") {
            t.turn = true;
        } else if (c->string != "velocity") {
            fail(path + ".commands must be \"velocity\" or \"turn\"");
        }
    }

    t.radius = number_or(v, path, "radius", t.radius);
    t.max_speed = number_or(v, path, "max_speed", t.max_speed);
    t.max_accel = number_or(v, path, "max_accel", t.max_accel);
    t.response_time = number_or(v, path, "response_time", t.response_time);
    t.drag = number_or(v, path, "drag", t.drag);
    check_positive(t.radius, path + ".radius");
    check_positive(t.max_speed, path + ".max_speed");
    check_positive(t.max_accel, path + ".max_accel");
    if (!(t.response_time >= kMinResponseTime)) {
        fail(path + ".response_time must be at least 0.000001");
    }
    check_not_negative(t.drag, path + ".drag");

    t.min_speed = number_or(v, path, "min_speed", t.min_speed);
    t.max_turn_rate = number_or(v, path, "max_turn_rate", t.max_turn_rate);
    check_not_negative(t.min_speed, path + ".min_speed");
    check_not_negative(t.max_turn_rate, path + ".max_turn_rate");
    t.max_bank = number_or(v, path, "max_bank", t.max_bank);
    if (!(t.max_bank >= 0.0 && t.max_bank < kQuarterTurn)) {
        fail(path + ".max_bank must be 0 or more and less than 1.5707");
    }
    if (t.turn && t.min_speed > t.max_speed) {
        fail(path + ".min_speed must not be greater than max_speed");
    }

    if (const json::Value* s = optional_member(v, path, "sensors", json::Type::Object)) {
        const std::string sp = path + ".sensors";
        t.position_noise = number_or(*s, sp, "position_noise", t.position_noise);
        t.velocity_noise = number_or(*s, sp, "velocity_noise", t.velocity_noise);
        t.heading_noise = number_or(*s, sp, "heading_noise", t.heading_noise);
        check_not_negative(t.position_noise, sp + ".position_noise");
        check_not_negative(t.velocity_noise, sp + ".velocity_noise");
        check_not_negative(t.heading_noise, sp + ".heading_noise");

        t.neighbour_range = number_or(*s, sp, "neighbour_range", t.neighbour_range);
        t.neighbour_noise = number_or(*s, sp, "neighbour_noise", t.neighbour_noise);
        t.neighbour_miss = number_or(*s, sp, "neighbour_miss", t.neighbour_miss);
        check_not_negative(t.neighbour_range, sp + ".neighbour_range");
        check_not_negative(t.neighbour_noise, sp + ".neighbour_noise");
        check_chance(t.neighbour_miss, sp + ".neighbour_miss");

        const double rate = number_or(*s, sp, "position_rate", control_hz);
        check_positive(rate, sp + ".position_rate");
        t.position_period = static_cast<int>(
            std::clamp(std::round(control_hz / rate), 1.0, kMaxPositionPeriod));
        t.position_drift = number_or(*s, sp, "position_drift", t.position_drift);
        t.position_drift_time =
            number_or(*s, sp, "position_drift_time", t.position_drift_time);
        t.velocity_bias = number_or(*s, sp, "velocity_bias", t.velocity_bias);
        t.heading_drift = number_or(*s, sp, "heading_drift", t.heading_drift);
        check_not_negative(t.position_drift, sp + ".position_drift");
        check_positive(t.position_drift_time, sp + ".position_drift_time");
        // A much shorter time constant would make the update blow up.
        if (t.position_drift > 0.0 && t.position_drift_time < step_time) {
            fail(sp + ".position_drift_time must be at least one control step");
        }
        check_not_negative(t.velocity_bias, sp + ".velocity_bias");
        check_not_negative(t.heading_drift, sp + ".heading_drift");

        if (const json::Value* r = optional_member(*s, sp, "range", json::Type::Object)) {
            t.range = read_range(*r, sp + ".range");
        }
    }

    if (const json::Value* b = optional_member(v, path, "battery", json::Type::Object)) {
        const std::string bp = path + ".battery";
        t.hover_drain = number_or(*b, bp, "hover_drain", t.hover_drain);
        t.speed_drain = number_or(*b, bp, "speed_drain", t.speed_drain);
        check_not_negative(t.hover_drain, bp + ".hover_drain");
        check_not_negative(t.speed_drain, bp + ".speed_drain");
    }

    if (const json::Value* r = optional_member(v, path, "radio", json::Type::Object)) {
        const std::string rp = path + ".radio";
        t.radio_range = number_or(*r, rp, "range", t.radio_range);
        t.radio_loss = number_or(*r, rp, "loss", t.radio_loss);
        t.radio_delay = number_or(*r, rp, "delay", t.radio_delay);
        check_not_negative(t.radio_range, rp + ".range");
        check_chance(t.radio_loss, rp + ".loss");
        check_not_negative(t.radio_delay, rp + ".delay");
    }

    if (model != 4) {
        for (const char* key : kTypeKeys4) {
            if (v.find(key)) fail(join(path, key) + " needs \"model\": 4");
        }
    }
    if (model >= 3) {
        if (model == 4) {
            if (t.turn) {
                fail(path + ".commands: model 4 has no turn-command drones (only \"velocity\")");
            }
            for (const Gone& g : kGone4) {
                if (v.find(g.key)) {
                    fail(join(path, g.key) + " does not apply to \"model\": 4: " + g.why);
                }
            }
            if (const json::Value* b = v.find("battery")) {
                for (const char* key : {"hover_drain", "speed_drain"}) {
                    if (b->find(key)) {
                        fail(path + ".battery." + key + " does not apply to \"model\": 4");
                    }
                }
            }
        }
        read_drone_type_3d(v, path, step_time, t);
        if (model == 4) {
            read_frame(v, path, t);
            if (const json::Value* b = v.find("battery")) read_pack(*b, path + ".battery", t.frame);
            // As far as its rotors reach: the farthest hub and a rotor radius.
            if (!v.find("radius")) t.radius = t.frame.arm + t.frame.rotor_radius;
        }
    } else {
        for (const char* key : kTypeKeys3d) {
            if (v.find(key)) fail(join(path, key) + " needs \"model\": 3 or 4");
        }
        for (const char* key : kTypeKeys3) {
            if (v.find(key)) fail(join(path, key) + " needs \"model\": 3");
        }
        if (const json::Value* s = v.find("sensors")) {
            for (const char* key : kSensorKeys3) {
                if (s->find(key)) fail(path + ".sensors." + key + " needs \"model\": 3 or 4");
            }
        }
    }
    return t;
}

// Index of the drone with this id in a list sorted by id, or the list size.
size_t find_drone(const std::vector<DroneSpec>& drones, int32_t id) {
    const auto it = std::lower_bound(
        drones.begin(), drones.end(), id,
        [](const DroneSpec& d, int32_t wanted) { return d.id < wanted; });
    if (it == drones.end() || it->id != id) return drones.size();
    return static_cast<size_t>(it - drones.begin());
}

void read_drones(const json::Value& root, Scenario& s) {
    const json::Value& list = member(root, "", "drones", json::Type::Array);
    if (list.items.empty()) fail("drones must have at least one drone");

    for (size_t i = 0; i < list.items.size(); ++i) {
        const std::string path = element("drones", i);
        const json::Value& v = list.items[i];
        check_type(v, json::Type::Object, path);

        DroneSpec d;
        d.id = drone_id(v, path, "id");

        const std::string& type_name = member(v, path, "type", json::Type::String).string;
        const auto type = std::find_if(
            s.types.begin(), s.types.end(),
            [&type_name](const DroneType& t) { return t.name == type_name; });
        if (type == s.types.end()) {
            fail(path + ".type \"" + type_name + "\" not in drone_types");
        }
        d.type = static_cast<size_t>(type - s.types.begin());
        if (2.0 * type->radius > s.width || 2.0 * type->radius > s.height) {
            fail(path + ".type \"" + type_name + "\": drone does not fit in the world");
        }

        d.x = number(v, path, "x");
        d.y = number(v, path, "y");
        d.heading = number_or(v, path, "heading", 0.0);
        if (s.three_d()) {
            const bool given = v.find("z") != nullptr;
            d.z = number_or(v, path, "z", s.start_altitude);
            if (!(d.z >= 0.0 && d.z <= s.ceiling)) {
                fail((given ? path + ".z" : std::string("start_altitude")) +
                     " must be from 0 to world.ceiling");
            }
        }

        // Keep the list sorted by id as it grows; this also finds duplicates.
        const auto spot = std::lower_bound(
            s.drones.begin(), s.drones.end(), d.id,
            [](const DroneSpec& other, int32_t id) { return other.id < id; });
        if (spot != s.drones.end() && spot->id == d.id) {
            fail(path + ".id " + std::to_string(d.id) + " is used twice (duplicate drone id)");
        }
        s.drones.insert(spot, std::move(d));
    }
}

void read_mission(const json::Value& root, Scenario& s) {
    const json::Value* mission = optional_member(root, "", "mission", json::Type::Object);
    if (!mission) return;
    const json::Value* list =
        optional_member(*mission, "mission", "waypoints", json::Type::Array);
    if (!list) return;

    for (size_t i = 0; i < list->items.size(); ++i) {
        const std::string path = element("mission.waypoints", i);
        const json::Value& v = list->items[i];
        check_type(v, json::Type::Object, path);

        const int32_t id = drone_id(v, path, "drone");
        const size_t index = find_drone(s.drones, id);
        if (index == s.drones.size()) {
            fail(path + ".drone " + std::to_string(id) + " is an unknown drone id");
        }

        Waypoint w;
        w.x = number(v, path, "x");
        w.y = number(v, path, "y");
        w.radius = number_or(v, path, "radius", w.radius);
        check_positive(w.radius, path + ".radius");
        if (s.three_d() && v.find("z")) {
            w.z = number(v, path, "z");
            w.has_z = true;
        }
        s.drones[index].waypoints.push_back(w);
    }
}

void read_obstacles(const json::Value& root, Scenario& s) {
    const json::Value* list = optional_member(root, "", "obstacles", json::Type::Array);
    if (!list) return;

    for (size_t i = 0; i < list->items.size(); ++i) {
        const std::string path = element("obstacles", i);
        Obstacle o = read_shape(list->items[i], path);
        if (s.three_d()) read_obstacle_heights(list->items[i], path, s.ceiling, o);
        s.obstacles.push_back(std::move(o));
    }
}

void read_collisions(const json::Value& root, Scenario& s) {
    const json::Value* v = optional_member(root, "", "collisions", json::Type::String);
    if (!v) return;
    if (v->string == "ignore") {
        s.collisions_crash = false;
    } else if (v->string != "crash") {
        fail("collisions must be \"crash\" or \"ignore\"");
    }
}

// Three numbers as a vector.
Vec3 triple_of(const json::Value& v, const std::string& path) {
    check_type(v, json::Type::Array, path);
    if (v.items.size() != 3) fail(path + " must be [x, y, z]");
    return {checked_number(v.items[0], element(path, 0)),
            checked_number(v.items[1], element(path, 1)),
            checked_number(v.items[2], element(path, 2))};
}

// The wind keys only model 4 has.
void read_wind4(const json::Value& v, Wind& w) {
    w.roughness = number_or(v, "wind", "roughness", w.roughness);
    check_not_negative(w.roughness, "wind.roughness");
    w.gust_length = number_or(v, "wind", "gust_length", w.gust_length);
    if (!(w.gust_length >= kMinGustLength)) fail("wind.gust_length must be at least 0.1");
    const json::Value* list = optional_member(v, "wind", "waves", json::Type::Array);
    if (!list) return;
    if (list->items.size() > kMaxWaves) fail("wind.waves must hold at most 1000 waves");
    for (size_t i = 0; i < list->items.size(); ++i) {
        const std::string path = element("wind.waves", i);
        const json::Value& item = list->items[i];
        check_type(item, json::Type::Object, path);
        Wave wave;
        wave.k = triple_of(require(item, path, "k"), path + ".k");
        wave.e = triple_of(require(item, path, "e"), path + ".e");
        wave.amp = number(item, path, "amp");
        wave.phase = number(item, path, "phase");
        wave.omega = number(item, path, "omega");
        w.waves.push_back(wave);
    }
}

void read_wind(const json::Value& root, Scenario& s) {
    const json::Value* v = optional_member(root, "", "wind", json::Type::Object);
    if (!v) return;
    Wind& w = s.wind;
    if (const json::Value* steady = v->find("steady")) {
        w.steady = vector_of(*steady, "wind.steady", s.three_d(), w.steady_z);
    }
    w.gust_strength = number_or(*v, "wind", "gust_strength", w.gust_strength);
    w.gust_time = number_or(*v, "wind", "gust_time", w.gust_time);
    check_not_negative(w.gust_strength, "wind.gust_strength");
    // A time constant shorter than a tick would make the update blow up.
    if (!(w.gust_time >= kDt)) fail("wind.gust_time must be at least 0.005");

    if (const json::Value* list = optional_member(*v, "wind", "zones", json::Type::Array)) {
        for (size_t i = 0; i < list->items.size(); ++i) {
            const std::string path = element("wind.zones", i);
            const json::Value& z = list->items[i];
            check_type(z, json::Type::Object, path);
            WindZone zone;
            zone.shape = read_shape(require(z, path, "shape"), path + ".shape");
            zone.wind =
                vector_of(require(z, path, "wind"), path + ".wind", s.three_d(), zone.wind_z);
            if (s.three_d()) read_zone_heights(z, path, zone.shape);
            w.zones.push_back(std::move(zone));
        }
    }
    if (s.model == 4) {
        read_wind4(*v, w);
    } else {
        for (const char* key : {"roughness", "gust_length", "waves"}) {
            if (v->find(key)) fail(join("wind", key) + " needs \"model\": 4");
        }
    }
    w.on = w.steady.x != 0.0 || w.steady.y != 0.0 || w.steady_z != 0.0 ||
           w.gust_strength > 0.0 || !w.zones.empty() || !w.waves.empty();
}

void read_radio_zones(const json::Value& root, Scenario& s) {
    const json::Value* list = optional_member(root, "", "radio_zones", json::Type::Array);
    if (!list) return;
    for (size_t i = 0; i < list->items.size(); ++i) {
        const std::string path = element("radio_zones", i);
        const json::Value& z = list->items[i];
        check_type(z, json::Type::Object, path);
        RadioZone zone;
        zone.shape = read_shape(require(z, path, "shape"), path + ".shape");
        zone.loss = number(z, path, "loss");
        check_chance(zone.loss, path + ".loss");
        if (s.three_d()) read_zone_heights(z, path, zone.shape);
        s.radio_zones.push_back(std::move(zone));
    }
}

void read_ground(const json::Value& root, Scenario& s) {
    const json::Value* v = optional_member(root, "", "ground", json::Type::Object);
    if (!v) return;
    GroundStation& g = s.ground;
    g.on = true;
    g.x = number(*v, "ground", "x");
    g.y = number(*v, "ground", "y");
    g.range = number(*v, "ground", "range");
    if (s.three_d()) g.z = number_or(*v, "ground", "z", g.z);
    g.loss = number_or(*v, "ground", "loss", g.loss);
    g.delay = number_or(*v, "ground", "delay", g.delay);
    check_not_negative(g.range, "ground.range");
    check_chance(g.loss, "ground.loss");
    check_not_negative(g.delay, "ground.delay");
}

struct FaultName {
    const char* name;
    int32_t     kind;
    double      strength;  // default
};

const FaultName kFaultNames[] = {
    {"gps_dropout", AW_FAULT_GPS_DROPOUT, 0.0},
    {"gps_noise", AW_FAULT_GPS_NOISE, 3.0},
    {"compass_drift", AW_FAULT_COMPASS_DRIFT, 0.05},
    {"range_dead_beam", AW_FAULT_RANGE_DEAD_BEAM, 0.0},
    {"radio_loss", AW_FAULT_RADIO_LOSS, 1.0},
    {"radio_delay", AW_FAULT_RADIO_DELAY, 1.0},
    {"ground_link_loss", AW_FAULT_GROUND_LINK_LOSS, 0.0},
    {"motor_weak", AW_FAULT_MOTOR_WEAK, 0.5},
    {"drone_failure", AW_FAULT_DRONE_FAILURE, 0.0},
    {"battery_drain", AW_FAULT_BATTERY_DRAIN, 5.0},
    {"gps_jump", AW_FAULT_GPS_JUMP, 3.0},
    {"range_burst", AW_FAULT_RANGE_BURST, 0.3},
    {"baro_drift", AW_FAULT_BARO_DRIFT, 0.5},
    {"rotor_failure", AW_FAULT_ROTOR_FAILURE, 0.0},
    {"rotor_damage", AW_FAULT_ROTOR_DAMAGE, 0.5},
};

void read_faults(const json::Value& root, Scenario& s) {
    const json::Value* list = optional_member(root, "", "faults", json::Type::Array);
    if (!list) return;
    const double step_time = s.ticks_per_step * kDt;
    const Maths maths{s.model == 4};

    for (size_t i = 0; i < list->items.size(); ++i) {
        const std::string path = element("faults", i);
        const json::Value& v = list->items[i];
        check_type(v, json::Type::Object, path);
        FaultEntry f;

        const std::string& name = member(v, path, "fault", json::Type::String).string;
        const auto found = std::find_if(
            std::begin(kFaultNames), std::end(kFaultNames),
            [&name](const FaultName& n) { return name == n.name; });
        if (found == std::end(kFaultNames)) {
            fail(path + ".fault \"" + name + "\" is not a known fault");
        }
        f.kind = found->kind;

        const json::Value& who = require(v, path, "drone");
        if (who.type == json::Type::String) {
            if (who.string == "any") {
                f.target = kTargetAny;
            } else if (who.string != "all") {
                fail(path + ".drone must be a drone id, \"all\" or \"any\"");
            }
        } else {
            const int32_t id = drone_id(v, path, "drone");
            const size_t index = find_drone(s.drones, id);
            if (index == s.drones.size()) {
                fail(path + ".drone " + std::to_string(id) + " is an unknown drone id");
            }
            f.target = static_cast<int>(index);
        }

        f.timed = v.find("at") != nullptr;
        if (f.timed == (v.find("chance_per_s") != nullptr)) {
            fail(path + " needs either \"at\" or \"chance_per_s\"");
        }
        if (f.timed) {
            const double at = number(v, path, "at");
            check_not_negative(at, path + ".at");
            f.start_step = steps_for(at, step_time);
        } else {
            const double rate = number(v, path, "chance_per_s");
            check_not_negative(rate, path + ".chance_per_s");
            f.chance = 1.0 - maths.exp(-rate * step_time);
            // "any" by chance is the same as "all".
            if (f.target == kTargetAny) f.target = kTargetAll;
        }

        if (v.find("duration")) {
            const double duration = number(v, path, "duration");
            check_positive(duration, path + ".duration");
            f.duration_steps = std::max<int64_t>(1, steps_for(duration, step_time));
        }
        f.strength = number_or(v, path, "strength", found->strength);
        if (!fault_strength_ok(f.kind, f.strength)) {
            fail(path + ".strength is out of range for " + name);
        }
        const double beam = number_or(v, path, "beam", 0.0);
        if (!(beam >= 0.0 && beam < kMaxBeams && std::floor(beam) == beam)) {
            fail(path + ".beam must be a whole number from 0 to 999");
        }
        f.beam = static_cast<int32_t>(beam);
        if (f.kind == AW_FAULT_ROTOR_FAILURE || f.kind == AW_FAULT_ROTOR_DAMAGE) {
            if (s.model != 4) fail(path + ".fault " + name + " needs \"model\": 4");
            for (size_t d = 0; d < s.drones.size(); ++d) {
                if (f.target >= 0 && d != static_cast<size_t>(f.target)) continue;
                if (f.beam < s.types[s.drones[d].type].frame.rotors) continue;
                fail(path + ".beam: drone " + std::to_string(s.drones[d].id) +
                     " has no rotor " + std::to_string(f.beam));
            }
        }
        s.faults.push_back(f);
    }
}

// With collisions on, no drone may be crashed before the run has started.
void check_start_positions(const Scenario& s) {
    if (!s.collisions_crash) return;
    for (size_t i = 0; i < s.drones.size(); ++i) {
        const DroneSpec& a = s.drones[i];
        const double ra = s.types[a.type].radius;
        const std::string who = "drones: drone " + std::to_string(a.id);
        for (size_t k = 0; k < s.obstacles.size(); ++k) {
            const Obstacle& o = s.obstacles[k];
            Vec3 n;
            double depth = 0.0;
            if (s.model == 4 ? ball_touches(o, {a.x, a.y, a.z}, ra, n, depth)
                             : disk_touches(o, {a.x, a.y}, ra) &&
                                   (!s.three_d() || heights_overlap(o, a.z, ra))) {
                fail(who + " starts inside " + element("obstacles", k));
            }
        }
        for (size_t j = i + 1; j < s.drones.size(); ++j) {
            const DroneSpec& b = s.drones[j];
            const double rb = s.types[b.type].radius;
            const double dx = a.x - b.x, dy = a.y - b.y, dz = a.z - b.z;
            if (s.model == 4 ? std::sqrt(dx * dx + dy * dy + dz * dz) - ra - rb < 0.0
                             : disks_overlap({a.x, a.y}, ra, {b.x, b.y}, rb) &&
                                   (!s.three_d() || std::fabs(dz) < ra + rb)) {
                fail(who + " and drone " + std::to_string(b.id) + " start overlapping");
            }
        }
    }
}

}  // namespace

int64_t steps_for(double seconds, double step_time) {
    const double steps = std::ceil(seconds / step_time - kStepSnap);
    if (!(steps < kMaxSteps)) return kForever;
    return steps > 0.0 ? static_cast<int64_t>(steps) : 0;
}

bool fault_strength_ok(int32_t kind, double strength) {
    if (!(std::fabs(strength) <= kMaxNumber)) return false;
    switch (kind) {
        case AW_FAULT_COMPASS_DRIFT:
        case AW_FAULT_BARO_DRIFT:
            return true;  // either direction
        case AW_FAULT_RADIO_LOSS:
        case AW_FAULT_MOTOR_WEAK:
        case AW_FAULT_RANGE_BURST:
        case AW_FAULT_ROTOR_DAMAGE:
            return strength >= 0.0 && strength <= 1.0;
        default:
            return strength >= 0.0;
    }
}

Scenario load_scenario(std::string_view json_text) {
    json::Value root;
    try {
        root = json::parse(json_text);
    } catch (const json::Error& e) {
        fail(e.what());
    }
    if (root.type != json::Type::Object) fail("top level must be an object");

    Scenario s;

    if (member(root, "", "format", json::Type::Number).number != 1.0) {
        fail("format must be 1");
    }

    s.name = member(root, "", "name", json::Type::String).string;
    if (s.name.empty() ||
        s.name.find_first_not_of("abcdefghijklmnopqrstuvwxyz0123456789-") != std::string::npos) {
        fail("name may only use a-z, 0-9 and '-', and must not be empty");
    }

    if (root.find("model")) {
        const double model = number(root, "", "model");
        if (model != 1.0 && model != 2.0 && model != 3.0 && model != 4.0) {
            fail("model must be 1, 2, 3 or 4");
        }
        s.model = static_cast<int>(model);
    }
    if (s.model == 4) {
        const double substeps = number_or(root, "", "substeps", s.substeps);
        if (!(substeps >= 1.0 && substeps <= kMaxSubsteps && std::floor(substeps) == substeps)) {
            fail("substeps must be a whole number from 1 to 20");
        }
        s.substeps = static_cast<int>(substeps);
        s.air_density = number_or(root, "", "air_density", s.air_density);
        check_not_negative(s.air_density, "air_density");
    } else {
        for (const char* key : {"substeps", "air_density"}) {
            if (root.find(key)) fail(std::string(key) + " needs \"model\": 4");
        }
    }

    const json::Value& world = member(root, "", "world", json::Type::Object);
    s.width = number(world, "world", "width");
    s.height = number(world, "world", "height");
    check_positive(s.width, "world.width");
    check_positive(s.height, "world.height");
    if (s.three_d()) {
        s.ceiling = number_or(world, "world", "ceiling", s.ceiling);
        check_positive(s.ceiling, "world.ceiling");
        s.start_altitude = number_or(root, "", "start_altitude", s.start_altitude);
        check_not_negative(s.start_altitude, "start_altitude");
    }

    const double control_hz = number_or(root, "", "control_hz", 50.0);
    check_positive(control_hz, "control_hz");
    const double ticks = kPhysicsHz / control_hz;
    const double whole = std::round(ticks);
    if (!(whole >= 1.0 && whole <= kMaxTicksPerStep && std::fabs(ticks - whole) <= 1e-9 * whole)) {
        fail("control_hz: 200 / control_hz must be a whole number");
    }
    s.ticks_per_step = static_cast<int>(whole);

    s.time_limit = number(root, "", "time_limit");
    check_positive(s.time_limit, "time_limit");
    s.time_limit_ticks = std::llround(s.time_limit / kDt);

    const json::Value& types = member(root, "", "drone_types", json::Type::Object);
    for (size_t i = 0; i < types.items.size(); ++i) {
        s.types.push_back(read_drone_type(types.keys[i], types.items[i], control_hz,
                                          s.ticks_per_step * kDt, s.model));
    }

    read_drones(root, s);
    read_mission(root, s);
    read_obstacles(root, s);
    read_collisions(root, s);
    read_wind(root, s);
    read_radio_zones(root, s);
    read_ground(root, s);
    read_faults(root, s);
    check_start_positions(s);

    if (const json::Value* end = optional_member(root, "", "end", json::Type::Object)) {
        if (const json::Value* v =
                optional_member(*end, "end", "on_mission_done", json::Type::Bool)) {
            s.end_on_mission_done = v->boolean;
        }
    }
    s.check = hash_text(json_text);
    return s;
}

}  // namespace aw
