// Engine model 3 (3D): docs/p1-3d-spec.md, part A.
#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "test.h"

namespace aw_test {
namespace {

const double kG = 9.81;

std::string num(double v) {
    char text[40];
    std::snprintf(text, sizeof(text), "%.17g", v);
    return text;
}

std::string drone(int id, const char* type, double x, double y, double z,
                  const std::string& more = "") {
    return "{\"id\":" + std::to_string(id) + ",\"type\":\"" + type + "\",\"x\":" + num(x) +
           ",\"y\":" + num(y) + ",\"z\":" + num(z) + more + "}";
}

// A 100 x 100 x 40 world on model 3, 50 Hz control. `extra` ends with a comma.
std::string scene(const std::string& types, const std::string& drones,
                  const std::string& extra = "") {
    return "{\"format\":1,\"model\":3,\"name\":\"model-three\","
           "\"world\":{\"width\":100,\"height\":100,\"ceiling\":40},\"time_limit\":100000," +
           extra + "\"drone_types\":{" + types + "},\"drones\":[" + drones + "]}";
}

const char* const kExact =
    "\"position_noise\":0,\"velocity_noise\":0,\"heading_noise\":0";
const char* const kNoLag = "\"motor_tau_up\":0,\"motor_tau_down\":0,\"tilt_tau\":0,";

// A velocity drone with exact sensors. `more` ends with a comma.
std::string quad(const std::string& more = "", const std::string& sensors = "",
                 double max_accel = 5.0, double drag = 0.0, double baro = 0.0) {
    return "\"quad\":{\"radius\":0.5,\"max_speed\":8,\"max_accel\":" + num(max_accel) +
           ",\"response_time\":0.2,\"drag\":" + num(drag) + "," + more +
           "\"baro_noise\":" + num(baro) + ",\"baro_drift\":0,\"sensors\":{" + kExact +
           (sensors.empty() ? "" : "," + sensors) + "}}";
}

aw_command3 velocity_of(int id, double vx, double vy, double vz = 0.0) {
    return {id, AW_CMD_VELOCITY3, vx, vy, vz, 0.0};
}

// For drone 0.
aw_command3 velocity(double vx, double vy, double vz = 0.0) {
    return velocity_of(0, vx, vy, vz);
}

void step(aw::World& w, const std::vector<aw_command3>& cmds = {}) {
    std::string error;
    CHECK(w.step3(cmds.data(), static_cast<int>(cmds.size()), error) == AW_OK);
}

void run(aw::World& w, int steps, const std::vector<aw_command3>& cmds = {}) {
    for (int k = 0; k < steps && !w.done(); ++k) step(w, cmds);
}

std::vector<aw_state3> truth3(const aw::World& w) {
    std::vector<aw_state3> out(w.drone_count());
    w.truth3(out.data());
    return out;
}

std::vector<aw_obs3> observe3(const aw::World& w) {
    std::vector<aw_obs3> out(w.drone_count());
    w.observations3(out.data());
    return out;
}

std::vector<aw_neighbour3> near3(const aw::World& w) {
    std::vector<aw_neighbour3> out(w.neighbours().size());
    w.neighbours3(out.data());
    return out;
}

std::vector<aw_range3> ranges3(const aw::World& w) {
    std::vector<aw_range3> out(w.ranges().size());
    w.ranges3(out.data());
    return out;
}

// The events of one type.
std::vector<aw_event> only(const std::vector<aw_event>& events, int type) {
    std::vector<aw_event> out;
    for (const aw_event& e : events) {
        if (e.type == type) out.push_back(e);
    }
    return out;
}

/* ---- The scenario --------------------------------------------------------- */

void test_scenario3() {
    const std::string one = drone(0, "quad", 50, 50, 5);
    const aw::Scenario s = aw::load_scenario(scene(quad(), one));
    CHECK(s.model == 3 && s.ceiling == 40.0 && s.start_altitude == 5.0);
    const aw::DroneType& t = s.types[0];
    CHECK(t.mass == 1.0 && t.thrust_ratio == 2.0 && t.max_tilt == 0.6);
    CHECK(t.max_climb == 3.0 && t.max_descent == 2.0 && t.crash_speed == 2.0);
    CHECK(t.motor_tau_up == 0.03 && t.motor_tau_down == 0.06 && t.tilt_tau == 0.1);
    CHECK(t.range_rows == std::vector<double>{0.0} && !t.range_down && !t.range_up);

    // Defaults of the height sensors: the world's, then 1.5 x the level ones.
    const aw::Scenario d = aw::load_scenario(
        R"({"format":1,"model":3,"name":"d","world":{"width":9,"height":9},"time_limit":1,
            "drone_types":{"q":{"sensors":{"position_noise":0.4,"position_drift":2}}},
            "drones":[{"id":0,"type":"q","x":1,"y":1}]})");
    CHECK(d.ceiling == 50.0 && d.drones[0].z == 5.0);
    CHECK(d.types[0].baro_noise == 0.1 && d.types[0].baro_drift == 0.01);
    CHECK(near(d.types[0].position_noise_z, 0.6) && near(d.types[0].position_drift_z, 3.0));

    // "start_altitude" is for a drone without "z".
    const std::string bare = "{\"id\":1,\"type\":\"quad\",\"x\":20,\"y\":20}";
    aw::World w = make_world(
        scene(quad(), one + "," + bare, "\"start_altitude\":12,"));
    CHECK(truth3(w)[0].z == 5.0 && truth3(w)[1].z == 12.0);

    expect_scenario_error(scene(quad(), drone(0, "quad", 50, 50, 41)), "drones[0].z");
    expect_scenario_error(scene(quad(), drone(0, "quad", 50, 50, -1)), "drones[0].z");
    expect_scenario_error(scene(quad(), bare, "\"start_altitude\":41,"), "start_altitude");
    expect_scenario_error(
        scene(quad(), one,
              R"("obstacles":[{"type":"rect","x":1,"y":1,"w":1,"h":1,"z0":3,"z1":3}],)"),
        "obstacles[0].z1");
    expect_scenario_error(scene(quad("\"mass\":0,"), one), "mass");
    expect_scenario_error(scene(quad("\"max_tilt\":1.6,"), one), "max_tilt");
    expect_scenario_error(scene(quad("\"range_down\":true,"), one), "needs sensors.range");

    for (const char* key : {"mass", "thrust_ratio", "max_tilt", "max_climb", "max_descent",
                            "crash_speed", "motor_tau_up", "motor_tau_down", "tilt_tau",
                            "baro_noise", "baro_drift", "range_rows", "range_down",
                            "range_up"}) {
        for (const int model : {1, 2}) {
            expect_scenario_error(
                "{\"format\":1,\"model\":" + std::to_string(model) +
                    ",\"name\":\"m\",\"world\":{\"width\":9,\"height\":9},\"time_limit\":1,"
                    "\"drone_types\":{\"q\":{\"" + key + "\":1}},"
                    "\"drones\":[{\"id\":0,\"type\":\"q\",\"x\":1,\"y\":1}]}",
                std::string(key) + " needs \"model\": 3");
        }
    }
    expect_scenario_error(
        R"({"format":1,"name":"m","world":{"width":9,"height":9},"time_limit":1,
            "drone_types":{"q":{"sensors":{"position_noise_z":1}}},
            "drones":[{"id":0,"type":"q","x":1,"y":1}]})",
        "position_noise_z needs");

    aw_world* c = aw_create(scene(quad(), one).c_str(), 1, 0);
    CHECK(c != nullptr && aw_model_version(c) == 3);
    aw_destroy(c);
    CHECK(std::string(aw_engine_version()) == "0.3.0");
    CHECK(aw_api_version() == 11);
}

/* ---- Flight --------------------------------------------------------------- */

void test_hover() {
    aw::World w = make_world(scene(quad("\"battery\":{\"hover_drain\":0.01},"),
                                   drone(0, "quad", 50, 50, 5)));
    run(w, 250, {velocity(0, 0, 0)});
    const aw_state3 s = truth3(w)[0];
    CHECK(s.x == 50.0 && s.y == 50.0 && s.z == 5.0 && s.vz == 0.0);
    CHECK(s.tilt == 0.0 && near(s.thrust, 0.5));

    // Hovering costs exactly what it costs on model 2.
    aw::World flat = make_world(
        R"({"format":1,"model":2,"name":"m","world":{"width":99,"height":99},
            "time_limit":1000,
            "drone_types":{"q":{"battery":{"hover_drain":0.01}}},
            "drones":[{"id":0,"type":"q","x":50,"y":50}]})");
    std::string error;
    const aw_command hold{0, AW_CMD_VELOCITY, 0, 0};
    for (int k = 0; k < 250; ++k) CHECK(flat.step(&hold, 1, error) == AW_OK);
    CHECK(s.battery == truth(flat)[0].battery);
    CHECK(near(s.battery, 0.95));

    // In a wind it leans into it, holds its height and pays for it.
    aw::World windy = make_world(
        scene(quad("\"battery\":{\"hover_drain\":0.01},", "", 5.0, 0.5),
              drone(0, "quad", 50, 50, 5), "\"wind\":{\"steady\":[3,0,-1]},"));
    run(windy, 500, {velocity(0, 0, 0)});
    const aw_state3 b = truth3(windy)[0];
    CHECK(near(b.z, 5.0, 0.1) && near(b.vz, 0.0, 1e-3) && near(b.vx, 0.0, 1e-3));
    CHECK(b.tilt > 0.1 && b.battery < 0.9);  // more than hover's 0.1
}

void test_climb_limits() {
    aw::World w = make_world(scene(quad(kNoLag), drone(0, "quad", 50, 50, 5)));
    double most = 0.0;
    for (int k = 0; k < 150; ++k) {
        step(w, {velocity(0, 0, 10)});
        most = std::max(most, truth3(w)[0].vz);
    }
    CHECK(most <= 3.0 + 1e-9 && near(truth3(w)[0].vz, 3.0, 1e-3));
    CHECK(truth3(w)[0].z > 12.0);
    double least = 0.0;
    for (int k = 0; k < 150; ++k) {
        step(w, {velocity(0, 0, -10)});
        least = std::min(least, truth3(w)[0].vz);
    }
    CHECK(least >= -2.0 - 1e-9 && near(truth3(w)[0].vz, -2.0, 1e-3));

    aw::World own = make_world(scene(quad("\"max_climb\":1,\"max_descent\":0.5,"),
                                     drone(0, "quad", 50, 50, 20)));
    run(own, 150, {velocity(0, 0, 10)});
    CHECK(near(truth3(own)[0].vz, 1.0, 1e-3));
    run(own, 150, {velocity(0, 0, -10)});
    CHECK(near(truth3(own)[0].vz, -0.5, 1e-3));
}

void test_tilt_limit() {
    // One step is one tick, so the first step shows the acceleration.
    aw::World w = make_world(scene(
        quad(std::string(kNoLag) + "\"max_tilt\":0.2,", "", 100.0),
        drone(0, "quad", 50, 50, 5), "\"control_hz\":200,"));
    step(w, {velocity(8, 0, 0)});
    const aw_state3 s = truth3(w)[0];
    CHECK(near(s.vx, kG * std::tan(0.2) * 0.005) && s.vz == 0.0 && s.z == 5.0);
    CHECK(near(s.tilt, 0.2));
    CHECK(near(s.thrust, 1.0 / std::cos(0.2) / 2.0));
}

void test_thrust_limit() {
    const std::string type =
        quad(std::string(kNoLag) + "\"thrust_ratio\":1.25,\"max_tilt\":1.5,", "", 100.0);
    const std::string scenario =
        scene(type, drone(0, "quad", 50, 50, 5), "\"control_hz\":200,");
    const double most = 1.25 * kG;

    // A little climb: what is left of the thrust goes sideways.
    aw::World a = make_world(scenario);
    step(a, {velocity(8, 0, 0.2)});  // wants 1 m/s^2 up and 40 sideways
    const aw_state3 s = truth3(a)[0];
    const double side = std::sqrt(most * most - (kG + 1.0) * (kG + 1.0));
    CHECK(near(s.vz, 1.0 * 0.005) && near(s.vx, side * 0.005) && near(s.thrust, 1.0));

    // A hard climb takes all of it.
    aw::World b = make_world(scenario);
    step(b, {velocity(8, 0, 3)});  // wants 15 m/s^2 up
    const aw_state3 t = truth3(b)[0];
    CHECK(t.vx == 0.0 && near(t.vz, (most - kG) * 0.005) && t.tilt == 0.0);
    CHECK(near(t.thrust, 1.0));

    // It cannot push itself down: wanting -15 m/s^2 only cuts the thrust.
    aw::World c = make_world(scene(quad(std::string(kNoLag) + "\"max_descent\":30,", "", 100.0),
                                   drone(0, "quad", 50, 50, 5), "\"control_hz\":200,"));
    step(c, {velocity(8, 0, -3)});
    CHECK(near(truth3(c)[0].vz, -kG * 0.005) && truth3(c)[0].vx == 0.0);
    CHECK(truth3(c)[0].thrust == 0.0);
}

void test_thrust_lag() {
    const std::string more =
        "\"motor_tau_up\":0.2,\"motor_tau_down\":0.4,\"tilt_tau\":0,"
        "\"max_climb\":1000,\"max_descent\":1000,\"thrust_ratio\":3,";
    // The wanted thrust is g + 3 for as long as the climb command is far off.
    aw::World w = make_world(scene(quad(more, "", 3.0), drone(0, "quad", 50, 50, 20),
                                   "\"control_hz\":200,"));
    const auto thrust = [&] { return truth3(w)[0].thrust * 3.0 * kG; };
    CHECK(near(thrust(), kG));
    run(w, 40, {velocity(0, 0, 1000)});  // 0.2 s
    const double up = kG + 3.0 * (1.0 - std::exp(-1.0));
    CHECK(near(thrust(), up, 1e-9));
    run(w, 80, {velocity(0, 0, -1000)});  // 0.4 s, falling
    CHECK(near(thrust(), (kG - 3.0) + (up - (kG - 3.0)) * std::exp(-1.0), 1e-9));

    aw::World now = make_world(scene(quad(std::string(kNoLag) + "\"max_climb\":1000,", "", 3.0),
                                     drone(0, "quad", 50, 50, 20), "\"control_hz\":200,"));
    step(now, {velocity(0, 0, 1000)});
    CHECK(near(truth3(now)[0].thrust * 2.0 * kG, kG + 3.0));
    CHECK(near(truth3(now)[0].vz, 3.0 * 0.005));

    // The tilt follows too, with its own time constant.
    aw::World lean = make_world(scene(
        quad("\"motor_tau_up\":0,\"motor_tau_down\":0,\"tilt_tau\":0.1,", "", 3.0),
        drone(0, "quad", 50, 50, 20), "\"control_hz\":200,"));
    const double target = std::atan(3.0 / kG);
    step(lean, {velocity(8, 0, 0)});
    CHECK(truth3(lean)[0].tilt > 0.0 && truth3(lean)[0].tilt < 0.1 * target);
    run(lean, 19, {velocity(8, 0, 0)});  // 0.1 s
    CHECK(near(truth3(lean)[0].tilt, target * (1.0 - std::exp(-1.0)), 0.003));
}

/* ---- Ground, failure, obstacles ------------------------------------------- */

void test_soft_landing() {
    aw::World w = make_world(scene(quad(), drone(0, "quad", 50, 50, 3)));
    run(w, 250, {velocity(0, 0, -1)});
    aw_state3 s = truth3(w)[0];
    CHECK(s.z == 0.0 && s.vz == 0.0 && s.status == AW_DRONE_ACTIVE);
    CHECK(drain(w).empty());

    // No sliding while the thrust is below hover.
    const double x = s.x;
    run(w, 50, {velocity(5, 0, -1)});
    CHECK(truth3(w)[0].x == x && truth3(w)[0].vx == 0.0 && truth3(w)[0].z == 0.0);
    // With hover thrust again it may move along the ground, and it can take off.
    run(w, 100, {velocity(2, 0, 0)});
    CHECK(truth3(w)[0].x > x + 1.0 && truth3(w)[0].z < 0.01);  // the lag lifts it a hair
    run(w, 100, {velocity(0, 0, 2)});
    CHECK(truth3(w)[0].z > 2.0);
    CHECK(drain(w).empty());
}

void test_hard_landing() {
    aw::World w = make_world(scene(quad("\"max_descent\":6,"), drone(0, "quad", 50, 50, 10)));
    run(w, 250, {velocity(0, 0, -5)});
    const std::vector<aw_event> all = drain(w);
    const std::vector<aw_event> hit = only(all, AW_EV_COLLISION);
    const std::vector<aw_event> lost = only(all, AW_EV_DRONE_LOST);
    CHECK(hit.size() == 1 && hit[0].value == 3.0 && hit[0].other_id == -1);
    CHECK(lost.size() == 1 && lost[0].value == AW_LOST_CRASH);
    const aw_state3 s = truth3(w)[0];
    CHECK(s.status == AW_DRONE_CRASHED && s.z == 0.0 && s.vz == 0.0 && s.thrust == 0.0);
    CHECK(observe3(w)[0].flags == 0 && observe3(w)[0].altitude == 0.0);

    // The same speed is soft for a type that takes it.
    aw::World tough = make_world(scene(quad("\"max_descent\":6,\"crash_speed\":8,"),
                                       drone(0, "quad", 50, 50, 10)));
    run(tough, 250, {velocity(0, 0, -5)});
    CHECK(truth3(tough)[0].status == AW_DRONE_ACTIVE && drain(tough).empty());
}

void test_drone_failure() {
    aw::World w = make_world(
        scene(quad(), drone(0, "quad", 50, 50, 8),
              R"("faults":[{"at":0.5,"drone":0,"fault":"drone_failure","duration":0.2}],)"));
    run(w, 25, {velocity(2, 0, 0)});
    const double vz = truth3(w)[0].vz;
    step(w, {velocity(2, 0, 0)});  // the motors stop at the start of this one
    aw_state3 s = truth3(w)[0];
    CHECK(s.status == AW_DRONE_ACTIVE && s.thrust == 0.0 && s.vz < 0.0);
    CHECK(near(s.vz, vz - kG * 0.02));
    CHECK(observe3(w)[0].flags != 0);  // it still reports while it falls
    run(w, 200, {velocity(0, 0, 3)});  // too late, and the fault's end changes nothing
    const std::vector<aw_event> all = drain(w);
    CHECK(only(all, AW_EV_FAULT).size() == 1);
    const std::vector<aw_event> hit = only(all, AW_EV_COLLISION);
    const std::vector<aw_event> lost = only(all, AW_EV_DRONE_LOST);
    CHECK(hit.size() == 1 && hit[0].value == 3.0);
    CHECK(lost.size() == 1 && lost[0].value == AW_LOST_CRASH);
    CHECK(near(lost[0].time, 0.5 + std::sqrt(2.0 * 8.0 / kG), 0.02));
    CHECK(truth3(w)[0].status == AW_DRONE_CRASHED && truth3(w)[0].z == 0.0);
    CHECK(truth3(w)[0].x > 51.0);  // it kept going forward

    // Already on the ground: out of play, without a collision.
    aw::World down = make_world(scene(quad(), drone(0, "quad", 50, 50, 0)));
    const aw_fault f{AW_FAULT_DRONE_FAILURE, 0, 0, 0, 0, 0};
    std::string error;
    CHECK(down.inject(&f, error) == AW_OK);
    run(down, 3);
    const std::vector<aw_event> quiet = drain(down);
    CHECK(only(quiet, AW_EV_COLLISION).empty());
    CHECK(only(quiet, AW_EV_DRONE_LOST).size() == 1 &&
          only(quiet, AW_EV_DRONE_LOST)[0].value == AW_LOST_FAILURE);
}

void test_motor_weak() {
    // 2 x 0.4 of its weight: it cannot hold its height.
    aw::World w = make_world(
        scene(quad(), drone(0, "quad", 50, 50, 20),
              R"("faults":[{"at":0,"drone":0,"fault":"motor_weak","strength":0.4}],)"));
    run(w, 50, {velocity(0, 0, 3)});
    CHECK(truth3(w)[0].vz < -1.0 && near(truth3(w)[0].thrust, 0.4, 1e-3));
    // 2 x 0.6 is enough to stay up and climb a little.
    aw::World ok = make_world(
        scene(quad(), drone(0, "quad", 50, 50, 20),
              R"("faults":[{"at":0,"drone":0,"fault":"motor_weak","strength":0.6}],)"));
    run(ok, 150, {velocity(0, 0, 1)});
    CHECK(near(truth3(ok)[0].vz, 1.0, 1e-3));
}

void test_battery_and_ceiling() {
    aw::World w = make_world(scene(quad(), drone(0, "quad", 50, 50, 38)));
    run(w, 200, {velocity(0, 0, 3)});
    const aw_state3 s = truth3(w)[0];
    CHECK(s.z == 40.0 && s.vz == 0.0 && s.status == AW_DRONE_ACTIVE);
    const std::vector<aw_event> hit = only(drain(w), AW_EV_COLLISION);
    CHECK(hit.size() == 1 && hit[0].value == 0.0);

    // An empty battery puts it down on whatever is below.
    aw::World flat = make_world(
        scene(quad("\"battery\":{\"hover_drain\":1},"),
              drone(0, "quad", 50, 50, 9) + "," + drone(1, "quad", 20, 20, 9),
              R"("obstacles":[{"type":"rect","x":45,"y":45,"w":10,"h":10,"z1":4}],)"));
    run(flat, 60);
    CHECK(truth3(flat)[0].status == AW_DRONE_LANDED && truth3(flat)[0].z == 4.5);
    CHECK(truth3(flat)[1].status == AW_DRONE_LANDED && truth3(flat)[1].z == 0.0);
}

// One drone flies east at height z past a slab from x 20 to 30.
int collisions_past(double z, const char* shape) {
    aw::World w = make_world(scene(quad(), drone(0, "quad", 10, 50, z),
                                   std::string("\"obstacles\":[") + shape + "],"));
    run(w, 300, {velocity(5, 0, 0)});
    const std::vector<aw_event> hit = only(drain(w), AW_EV_COLLISION);
    if (hit.empty()) CHECK(truth3(w)[0].x > 35.0);
    for (const aw_event& e : hit) CHECK(e.value == 1.0);
    return static_cast<int>(hit.size());
}

void test_floating_obstacle() {
    const char* const rect = R"({"type":"rect","x":20,"y":45,"w":10,"h":10,"z0":6,"z1":8})";
    const char* const polygon =
        R"({"type":"polygon","points":[[20,45],[30,45],[30,55],[20,55]],"z0":6,"z1":8})";
    for (const char* shape : {rect, polygon}) {
        CHECK(collisions_past(3.0, shape) == 0);   // under
        CHECK(collisions_past(5.4, shape) == 0);   // just under
        CHECK(collisions_past(5.6, shape) == 1);   // clips the bottom
        CHECK(collisions_past(7.0, shape) == 1);
        CHECK(collisions_past(8.4, shape) == 1);   // clips the top
        CHECK(collisions_past(8.6, shape) == 0);   // over
    }
    // No heights: as tall as the world.
    const char* const tower = R"({"type":"rect","x":20,"y":45,"w":10,"h":10})";
    CHECK(collisions_past(0.5, tower) == 1 && collisions_past(39.0, tower) == 1);

    // Up into the bottom of the slab.
    aw::World w = make_world(scene(quad(), drone(0, "quad", 25, 50, 3),
                                   std::string("\"obstacles\":[") + rect + "],"));
    run(w, 100, {velocity(0, 0, 2)});
    CHECK(truth3(w)[0].status == AW_DRONE_CRASHED && truth3(w)[0].z <= 5.51);
}

void test_obstacle_top() {
    const std::string block =
        R"("obstacles":[{"type":"rect","x":45,"y":45,"w":10,"h":10,"z1":4}],)";
    aw::World w = make_world(scene(quad(), drone(0, "quad", 50, 50, 8), block));
    run(w, 300, {velocity(0, 0, -1)});
    CHECK(truth3(w)[0].z == 4.5 && truth3(w)[0].vz == 0.0);
    CHECK(truth3(w)[0].status == AW_DRONE_ACTIVE && drain(w).empty());
    run(w, 50, {velocity(5, 0, -1)});  // standing: it does not slide off
    CHECK(truth3(w)[0].x == 50.0 && truth3(w)[0].z == 4.5);
    run(w, 100, {velocity(0, 0, 2)});
    CHECK(truth3(w)[0].z > 6.0 && drain(w).empty());

    aw::World hard =
        make_world(scene(quad("\"max_descent\":6,"), drone(0, "quad", 50, 50, 12), block));
    run(hard, 200, {velocity(0, 0, -5)});
    const std::vector<aw_event> hit = only(drain(hard), AW_EV_COLLISION);
    CHECK(hit.size() == 1 && hit[0].value == 1.0);
    CHECK(truth3(hard)[0].status == AW_DRONE_CRASHED && truth3(hard)[0].z == 4.5);

    // A drone may start standing on it.
    aw::World start = make_world(scene(quad(), drone(0, "quad", 50, 50, 4.5), block));
    run(start, 50);
    CHECK(truth3(start)[0].z == 4.5 && drain(start).empty());
    expect_scenario_error(scene(quad(), drone(0, "quad", 50, 50, 4.4), block),
                          "starts inside");

    // With collisions off there are no tops, only the ground.
    aw::World ghost = make_world(scene(quad(), drone(0, "quad", 50, 50, 8),
                                       block + "\"collisions\":\"ignore\","));
    run(ghost, 600, {velocity(0, 0, -1)});
    CHECK(truth3(ghost)[0].z == 0.0 && truth3(ghost)[0].status == AW_DRONE_ACTIVE);
}

void test_drone_collisions() {
    const auto crossing = [](double dz) {
        aw::World w = make_world(scene(
            quad(), drone(0, "quad", 40, 50, 10) + "," + drone(1, "quad", 60, 50, 10 + dz)));
        run(w, 200, {velocity_of(0, 0, 5), velocity_of(1, 0, 5)});  // side by side
        aw::World h = make_world(scene(
            quad(), drone(0, "quad", 40, 50, 10) + "," + drone(1, "quad", 60, 50, 10 + dz)));
        run(h, 200, {velocity_of(0, 5, 0), velocity_of(1, -5, 0)});  // head on
        CHECK(only(drain(w), AW_EV_COLLISION).empty());
        return only(drain(h), AW_EV_COLLISION).size();
    };
    CHECK(crossing(0.0) == 2 && crossing(0.9) == 2);
    CHECK(crossing(1.1) == 0 && crossing(5.0) == 0);
    expect_scenario_error(
        scene(quad(), drone(0, "quad", 50, 50, 5) + "," + drone(1, "quad", 50, 50, 5.9)),
        "start overlapping");
    aw::load_scenario(
        scene(quad(), drone(0, "quad", 50, 50, 5) + "," + drone(1, "quad", 50, 50, 6.1)));
}

void test_waypoints() {
    aw::World w = make_world(scene(
        quad(), drone(0, "quad", 10, 10, 5) + "," + drone(1, "quad", 10, 30, 5),
        R"("mission":{"waypoints":[{"drone":0,"x":15,"y":10,"radius":1},
                                   {"drone":1,"x":15,"y":30,"z":12,"radius":1}]},)"));
    run(w, 100, {velocity_of(0, 3, 0), velocity_of(1, 3, 0)});
    std::vector<aw_event> reached = only(drain(w), AW_EV_GOAL_REACHED);
    CHECK(reached.size() == 1 && reached[0].drone_id == 0);  // any height will do
    for (int k = 0; k < 500 && !w.done(); ++k) {
        const aw_state3 s = truth3(w)[1];
        step(w, {velocity_of(1, 15 - s.x, 0, 12 - s.z)});
    }
    reached = only(drain(w), AW_EV_GOAL_REACHED);
    CHECK(reached.size() == 1 && reached[0].drone_id == 1);
    CHECK(near(truth3(w)[1].z, 12.0, 1.01));
}

void test_turn_drone3() {
    const std::string plane =
        "\"plane\":{\"commands\":\"turn\",\"radius\":0.5,\"min_speed\":4,\"max_speed\":8,"
        "\"max_accel\":4,\"baro_noise\":0,\"baro_drift\":0,\"sensors\":{" +
        std::string(kExact) + "}}";
    aw::World w = make_world(scene(plane, drone(0, "plane", 10, 50, 10)));
    run(w, 100, {{0, AW_CMD_TURN3, 1.0, 0.0, 10.0, 0.0}});
    aw_state3 s = truth3(w)[0];
    CHECK(near(s.vz, 3.0, 1e-3) && near(s.vx, 4.0) && s.z > 14.0);  // climb capped
    CHECK(s.tilt == 0.0 && s.thrust == 0.0);
    std::string error;
    const aw_command level{0, AW_CMD_TURN, 6.0, 0.0};  // 2D: holds the altitude
    for (int k = 0; k < 150; ++k) CHECK(w.step(&level, 1, error) == AW_OK);
    const double z = truth3(w)[0].z;
    CHECK(near(truth3(w)[0].vz, 0.0, 1e-3));
    for (int k = 0; k < 25; ++k) CHECK(w.step(&level, 1, error) == AW_OK);
    CHECK(near(truth3(w)[0].z, z, 1e-3));
    const aw_command3 wrong = velocity(1, 0);
    CHECK(w.step3(&wrong, 1, error) == AW_ERR_INVALID_ARG);
    CHECK(error.find("velocity command sent to a turn drone") != std::string::npos);

    const aw_fault f{AW_FAULT_DRONE_FAILURE, 0, 0, 0, 0, 0};
    CHECK(w.inject(&f, error) == AW_OK);
    run(w, 400);
    CHECK(truth3(w)[0].status == AW_DRONE_CRASHED && truth3(w)[0].z == 0.0);
}

/* ---- Sensors and radio ---------------------------------------------------- */

const aw_range3* beam_of(const std::vector<aw_range3>& all, int id, int beam) {
    for (const aw_range3& r : all) {
        if (r.drone_id == id && r.beam == beam) return &r;
    }
    return nullptr;
}

void test_range3() {
    // One beam straight ahead per row.
    const std::string type =
        quad("\"range_rows\":[0,0.5,-0.5],\"range_down\":true,\"range_up\":true,",
             "\"range\":{\"beams\":1,\"fov\":0.001,\"max_range\":38,\"noise\":0}");
    const std::string rect = R"({"type":"rect","x":12,"y":45,"w":18,"h":10,"z0":8,"z1":9})";
    const std::string polygon =
        R"({"type":"polygon","points":[[12,45],[30,45],[30,55],[12,55]],"z0":8,"z1":9})";
    const std::string block = R"({"type":"rect","x":58,"y":48,"w":4,"h":4,"z1":2})";
    for (const std::string& slab : {rect, polygon}) {
        aw::World w = make_world(scene(
            type,
            drone(0, "quad", 10, 50, 5) + "," + drone(1, "quad", 60, 50, 6) + "," +
                drone(2, "quad", 14, 50, 12) + "," + drone(3, "quad", 80, 80, 15) + "," +
                drone(4, "quad", 80, 80, 7),
            "\"obstacles\":[" + slab + "," + block + "],"));
        const std::vector<aw_range3> r = ranges3(w);
        CHECK(r.size() == 5 * 5);
        const double s = std::sin(0.5);
        CHECK(beam_of(r, 0, 0)->elevation == 0.0 && beam_of(r, 0, 0)->angle == 0.0);
        CHECK(beam_of(r, 0, 1)->elevation == 0.5 && beam_of(r, 0, 2)->elevation == -0.5);
        CHECK(near(beam_of(r, 0, 3)->elevation, -1.5707963267948966));
        CHECK(near(beam_of(r, 0, 4)->elevation, 1.5707963267948966));
        CHECK(beam_of(r, 0, 3)->angle == 0.0 && beam_of(r, 0, 4)->angle == 0.0);
        CHECK(beam_of(r, 0, 0)->distance == 38.0);             // under the slab
        CHECK(near(beam_of(r, 0, 1)->distance, 3.0 / s));      // the slab's bottom
        CHECK(near(beam_of(r, 0, 2)->distance, 5.0 / s));      // the ground
        CHECK(near(beam_of(r, 0, 3)->distance, 5.0));          // down: the ground
        CHECK(near(beam_of(r, 0, 4)->distance, 35.0));         // up: the ceiling
        CHECK(near(beam_of(r, 1, 3)->distance, 4.0));          // down: the block's top
        CHECK(near(beam_of(r, 2, 3)->distance, 3.0));          // down: the slab's top
        CHECK(near(beam_of(r, 3, 3)->distance, 7.5));          // down: a drone's top
        CHECK(near(beam_of(r, 4, 4)->distance, 7.5));          // up: a drone's bottom
        // The old read has the same beams.
        CHECK(w.ranges().size() == r.size() && w.ranges()[1].distance == r[1].distance);
    }
    // The level beam hits the slab's side at its own height.
    aw::World side = make_world(
        scene(type, drone(0, "quad", 5, 50, 8.5), "\"obstacles\":[" + rect + "],"));
    CHECK(near(beam_of(ranges3(side), 0, 0)->distance, 7.0));

    // A burst stays within its row; a dead beam is any beam.
    aw::World bad = make_world(scene(
        quad("\"range_rows\":[0,-0.5],\"range_down\":true,",
             "\"range\":{\"beams\":8,\"max_range\":38,\"noise\":0}"),
        drone(0, "quad", 50, 50, 5),
        R"("faults":[{"at":0,"drone":0,"fault":"range_burst","beam":8,"strength":0.5},
                     {"at":0,"drone":0,"fault":"range_dead_beam","beam":16}],)"));
    const std::vector<aw_range3> before = ranges3(bad);
    step(bad);
    const std::vector<aw_range3> after = ranges3(bad);
    CHECK(after.size() == 17);
    for (int k = 0; k < 16; ++k) {
        const double share = (k == 15 || k == 8 || k == 9) ? 0.5 : 1.0;
        CHECK(near(after[k].distance, share * before[k].distance, 1e-9));
    }
    CHECK(after[16].distance == -1.0);
}

// The level fan and the level sensors read exactly what they read on model 2.
void test_old_draws_unmoved() {
    const auto scenario = [](int model) {
        const std::string rows =
            model == 3 ? "\"range_rows\":[-0.4,0,0.4],\"range_down\":true," : "";
        return "{\"format\":1,\"model\":" + std::to_string(model) +
               ",\"name\":\"same\",\"world\":{\"width\":60,\"height\":60},\"time_limit\":100,"
               "\"drone_types\":{\"q\":{" + rows +
               "\"radio\":{\"range\":60,\"loss\":0.4},"
               "\"sensors\":{\"position_drift\":1,\"velocity_bias\":0.2,"
               "\"heading_drift\":0.02,\"neighbour_range\":60,\"neighbour_miss\":0.2,"
               "\"range\":{\"beams\":8,\"p_short\":0.1,\"p_max\":0.1,\"p_rand\":0.1}}}},"
               "\"obstacles\":[{\"type\":\"rect\",\"x\":30,\"y\":30,\"w\":4,\"h\":4}],"
               "\"drones\":[{\"id\":0,\"type\":\"q\",\"x\":10,\"y\":10},"
               "{\"id\":1,\"type\":\"q\",\"x\":20,\"y\":14}]}";
    };
    aw::World two = make_world(scenario(2), 7);
    aw::World three = make_world(scenario(3), 7);
    for (int k = 0; k < 40; ++k) {
        std::string error;
        const aw_radio_msg m{k, 0, -1, 0};
        CHECK(two.send(&m, 1, error) == AW_OK && three.send(&m, 1, error) == AW_OK);
        CHECK(two.step(nullptr, 0, error) == AW_OK);
        CHECK(three.step(nullptr, 0, error) == AW_OK);
        const std::vector<aw_obs> a = observe(two);
        const std::vector<aw_obs> b = observe(three);
        for (size_t i = 0; i < a.size(); ++i) {
            CHECK(a[i].x == b[i].x && a[i].y == b[i].y && a[i].vx == b[i].vx &&
                  a[i].vy == b[i].vy && a[i].heading == b[i].heading &&
                  a[i].flags == b[i].flags);
        }
        // The level row is beams 8..15 on model 3. Its draws are stream 7's, but
        // here the rows before it are keyed, so the stream starts with it.
        CHECK(two.ranges().size() == 16 && three.ranges().size() == 50);
        for (int d = 0; d < 2; ++d) {
            for (int k2 = 0; k2 < 8; ++k2) {
                CHECK(two.ranges()[d * 8 + k2].distance ==
                      three.ranges()[d * 25 + 8 + k2].distance);
            }
        }
        CHECK(two.neighbours().size() == three.neighbours().size());
        for (size_t n = 0; n < two.neighbours().size() && n < three.neighbours().size(); ++n) {
            CHECK(two.neighbours()[n].dx == three.neighbours()[n].dx &&
                  two.neighbours()[n].dvy == three.neighbours()[n].dvy);
        }
        aw_radio_msg x, y;
        while (two.received(&x, 1) == 1) {
            CHECK(three.received(&y, 1) == 1 && x.msg_id == y.msg_id && x.to_id == y.to_id);
        }
        CHECK(three.received(&y, 1) == 0);
    }
}

void test_height_sensors() {
    const std::string type =
        "\"q\":{\"baro_noise\":0.3,\"baro_drift\":0,\"sensors\":{\"position_noise\":0.4,"
        "\"velocity_noise\":0.2}}";
    const std::string scenario = scene(type, drone(0, "q", 50, 50, 10));
    aw::World w = make_world(scenario, 3);
    double gps = 0.0, baro = 0.0, climb = 0.0;
    const int n = 4000;
    for (int k = 0; k < n; ++k) {
        step(w);
        const aw_obs3 o = observe3(w)[0];
        CHECK((o.flags & AW_OBS_ALTITUDE) != 0);
        const aw_state3 s = truth3(w)[0];
        gps += (o.z - s.z) * (o.z - s.z);
        baro += (o.altitude - s.z) * (o.altitude - s.z);
        climb += (o.vz - s.vz) * (o.vz - s.vz);
    }
    CHECK(near(std::sqrt(gps / n), 0.6, 0.03));
    CHECK(near(std::sqrt(baro / n), 0.3, 0.015));
    CHECK(near(std::sqrt(climb / n), 0.2, 0.01));

    // The fault makes the barometer creep; the override makes it and GPS z exact.
    aw::World bad = make_world(scene(
        quad(), drone(0, "quad", 50, 50, 10),
        R"("faults":[{"at":0,"drone":0,"fault":"baro_drift","strength":0.5,"duration":2}],)"));
    run(bad, 101);
    CHECK(near(observe3(bad)[0].altitude - truth3(bad)[0].z, 1.0, 0.02));
    CHECK(observe3(bad)[0].z == truth3(bad)[0].z);
    run(bad, 100);
    const double kept = observe3(bad)[0].altitude - truth3(bad)[0].z;
    CHECK(near(kept, 1.0, 0.02));  // the error stays when the fault ends
    std::string error;
    CHECK(bad.set_override(AW_OVR_PERFECT_ALTITUDE, 0, true, error) == AW_OK);
    step(bad);
    CHECK(observe3(bad)[0].altitude == truth3(bad)[0].z);

    aw::World exact = make_world(scenario, 3);
    CHECK(exact.set_override(AW_OVR_PERFECT_ALTITUDE, -1, true, error) == AW_OK);
    step(exact);
    CHECK(observe3(exact)[0].altitude == truth3(exact)[0].z);
    CHECK(observe3(exact)[0].z == truth3(exact)[0].z);
    CHECK(observe3(exact)[0].x != truth3(exact)[0].x);

    aw::World cheat = make_world(scenario, 3, true);
    step(cheat);
    CHECK(observe3(cheat)[0].altitude == 10.0 && observe3(cheat)[0].z == 10.0);
}

size_t deliveries(aw::World& w) {
    std::string error;
    const aw_radio_msg m{1, 0, 1, 0};
    CHECK(w.send(&m, 1, error) == AW_OK);
    step(w);
    aw_radio_msg got;
    size_t count = 0;
    while (w.received(&got, 1) == 1) ++count;
    return count;
}

void test_reach_is_3d() {
    // 3 east, 4 north and 12 up: 13 apart.
    const auto world = [](double reach, const std::string& extra = "") {
        const std::string r = num(reach);
        return make_world(scene(
            quad("\"radio\":{\"range\":" + r + "},",
                 "\"neighbour_noise\":0,\"neighbour_range\":" + r),
            drone(0, "quad", 50, 50, 5) + "," + drone(1, "quad", 53, 54, 17), extra));
    };
    aw::World near_enough = world(13.1);
    aw::World too_short = world(12.9);
    CHECK(near_enough.neighbours().size() == 2 && too_short.neighbours().empty());
    const std::vector<aw_neighbour3> n = near3(near_enough);
    CHECK(n[0].dx == 3.0 && n[0].dy == 4.0 && n[0].dz == 12.0 && n[0].dvz == 0.0);
    CHECK(n[1].dz == -12.0);
    CHECK(deliveries(near_enough) == 1 && deliveries(too_short) == 0);

    // A jamming zone with heights.
    const auto jam = [](double z0, double z1) {
        return "\"radio_zones\":[{\"shape\":{\"type\":\"rect\",\"x\":0,\"y\":0,\"w\":100,"
               "\"h\":100},\"loss\":1,\"z0\":" + num(z0) + ",\"z1\":" + num(z1) + "}],";
    };
    aw::World below = world(20, jam(0, 3));
    aw::World between = world(20, jam(8, 10));
    aw::World on_one = world(20, jam(16, 18));
    CHECK(deliveries(below) == 1 && deliveries(between) == 1 && deliveries(on_one) == 0);

    // The ground station, with its own height.
    const auto station = [](double range, double z) {
        return make_world(scene(quad(), drone(0, "quad", 50, 50, 5),
                                "\"ground\":{\"x\":50,\"y\":50,\"z\":" + num(z) +
                                    ",\"range\":" + num(range) + "},"));
    };
    for (const bool in : {true, false}) {
        aw::World g = station(in ? 3.1 : 2.9, 2.0);
        step(g);
        aw_ground_obs3 seen{};
        g.ground_observations3(&seen);
        CHECK((seen.obs.flags != 0) == in);
        CHECK(seen.obs.z == (in ? 5.0 : 0.0) && seen.obs.altitude == (in ? 5.0 : 0.0));
        aw_ground_obs old{};
        g.ground_observations(&old);
        CHECK((old.obs.flags & AW_OBS_ALTITUDE) == 0 && old.obs.x == seen.obs.x);

        std::string error;
        const aw_command3 climb = velocity(0, 0, 2);
        for (int k = 0; k < 3; ++k) CHECK(g.step_ground3(&climb, 1, error) == AW_OK);
        CHECK((truth3(g)[0].vz > 0.0) == in);
    }

    // Wind zones with heights.
    aw::World windy = make_world(scene(
        quad(), drone(0, "quad", 20, 50, 3) + "," + drone(1, "quad", 20, 20, 15),
        R"("wind":{"zones":[{"shape":{"type":"rect","x":0,"y":0,"w":100,"h":100},
                             "wind":[0,0,-2],"z0":10,"z1":20}]},"collisions":"ignore",)"));
    const aw_fault f0{AW_FAULT_DRONE_FAILURE, 0, 0, 0, 0, 0};
    std::string error;
    CHECK(windy.inject(&f0, error) == AW_OK);
    step(windy);
    CHECK(near(truth3(windy)[1].z, 15.0, 0.01));  // drag 0: the air changes nothing
}

/* ---- Old functions, snapshots, mixing -------------------------------------- */

void test_old_functions_on_model3() {
    aw_world* w =
        aw_create(scene(quad(), drone(0, "quad", 50, 50, 5)).c_str(), 1, 0);
    CHECK(w != nullptr);
    const aw_command3 climb{0, AW_CMD_VELOCITY3, 1, 0, 2, 0};
    for (int k = 0; k < 50; ++k) CHECK(aw_step3(w, &climb, 1) == AW_OK);
    aw_state3 a{};
    CHECK(aw_truth3(w, &a, 1) == 1 && a.vz > 1.5);
    const aw_command hold{0, AW_CMD_VELOCITY, 1, 0};  // 2D: hold the altitude
    for (int k = 0; k < 150; ++k) CHECK(aw_step(w, &hold, 1) == AW_OK);
    aw_state3 b{};
    CHECK(aw_truth3(w, &b, 1) == 1 && near(b.vz, 0.0, 1e-3) && b.z > a.z);
    aw_state s{};
    CHECK(aw_truth(w, &s, 1) == 1 && s.x == b.x && s.y == b.y && s.vx == b.vx);
    aw_obs o{};
    CHECK(aw_observations(w, &o, 1) == 1 && o.flags == 0xF && o.x == b.x);
    aw_obs3 o3{};
    CHECK(aw_observations3(w, &o3, 1) == 1 && o3.flags == 0x1F && o3.altitude == b.z);

    // A 3D kind is only known to aw_step3, and its c must be finite.
    const aw_command odd{0, AW_CMD_VELOCITY3, 1, 0};
    CHECK(aw_step(w, &odd, 1) == AW_ERR_INVALID_ARG);
    CHECK(std::string(aw_last_error(w)).find("unknown command kind 3") != std::string::npos);
    const aw_command3 nan = velocity(0, 0, std::nan(""));
    CHECK(aw_step3(w, &nan, 1) == AW_ERR_INVALID_ARG);
    const aw_command3 unknown{0, 5, 0, 0, 0, 0};
    CHECK(aw_step3(w, &unknown, 1) == AW_ERR_INVALID_ARG);
    // The 2D kinds in aw_step3 ignore c.
    const aw_command3 plain{0, AW_CMD_VELOCITY, 0, 0, 3, 0};
    for (int k = 0; k < 100; ++k) CHECK(aw_step3(w, &plain, 1) == AW_OK);
    CHECK(aw_truth3(w, &a, 1) == 1 && near(a.vz, 0.0, 1e-3));
    CHECK(aw_step_ground3(w, &plain, 1) == AW_ERR_INVALID_ARG);
    CHECK(aw_truth3(w, &a, 0) == AW_ERR_BUFFER_TOO_SMALL);
    CHECK(aw_neighbours3(w, nullptr, 0) == 0 && aw_ranges3(w, nullptr, 0) == 0);
    aw_destroy(w);
}

void test_3d_functions_on_2d() {
    for (const int model : {1, 2}) {
        const std::string json =
            "{\"format\":1,\"model\":" + std::to_string(model) +
            ",\"name\":\"flat\",\"world\":{\"width\":50,\"height\":50},\"time_limit\":100,"
            "\"drone_types\":{\"q\":{\"sensors\":{\"neighbour_range\":30,"
            "\"range\":{\"beams\":4}}}},"
            "\"drones\":[{\"id\":0,\"type\":\"q\",\"x\":10,\"y\":10},"
            "{\"id\":1,\"type\":\"q\",\"x\":20,\"y\":10}]}";
        aw_world* a = aw_create(json.c_str(), 5, 0);
        aw_world* b = aw_create(json.c_str(), 5, 0);
        const aw_command3 three{0, AW_CMD_VELOCITY3, 2, 1, 7, 0};
        const aw_command two{0, AW_CMD_VELOCITY, 2, 1};
        for (int k = 0; k < 30; ++k) {
            CHECK(aw_step3(a, &three, 1) == AW_OK && aw_step(b, &two, 1) == AW_OK);
        }
        aw_state3 s[2];
        aw_state flat[2];
        CHECK(aw_truth3(a, s, 2) == 2 && aw_truth(b, flat, 2) == 2);
        CHECK(s[0].x == flat[0].x && s[0].y == flat[0].y && s[0].vx == flat[0].vx);
        CHECK(s[0].z == 0 && s[0].vz == 0 && s[0].tilt == 0 && s[0].thrust == 0);
        aw_obs3 o[2];
        CHECK(aw_observations3(a, o, 2) == 2);
        CHECK(o[0].flags == 0xF && o[0].z == 0 && o[0].vz == 0 && o[0].altitude == 0);
        aw_neighbour3 n[2];
        CHECK(aw_neighbours3(a, n, 2) == 2 && n[0].dz == 0 && n[0].dvz == 0);
        CHECK(aw_neighbours3(a, n, 1) == AW_ERR_BUFFER_TOO_SMALL);
        aw_range3 r[8];
        aw_range old[8];
        CHECK(aw_ranges3(a, r, 8) == 8 && aw_ranges(b, old, 8) == 8);
        CHECK(r[3].elevation == 0 && r[3].distance == old[3].distance);
        aw_destroy(a);
        aw_destroy(b);
    }
}

void test_snapshot3() {
    const std::string type =
        "\"q\":{\"range_rows\":[0,-0.3],\"range_down\":true,\"battery\":{\"hover_drain\":0.01},"
        "\"radio\":{\"range\":40,\"loss\":0.2,\"delay\":0.05},"
        "\"sensors\":{\"position_drift\":1,\"velocity_bias\":0.1,\"neighbour_range\":40,"
        "\"neighbour_miss\":0.1,\"range\":{\"beams\":6,\"p_rand\":0.1}}}";
    const std::string scenario = scene(
        type,
        drone(0, "q", 30, 30, 8) + "," + drone(1, "q", 40, 30, 12) + "," +
            drone(2, "q", 50, 50, 3),
        R"("wind":{"steady":[1,0,0.2],"gust_strength":0.5},
           "ground":{"x":1,"y":1,"range":90,"loss":0.1,"delay":0.1},
           "obstacles":[{"type":"rect","x":45,"y":25,"w":5,"h":10,"z0":2,"z1":6}],
           "faults":[{"at":0.6,"drone":2,"fault":"drone_failure"},
                     {"chance_per_s":0.5,"drone":"all","fault":"baro_drift","duration":0.5}],)");
    const auto fly = [](aw::World& w, int from, int steps) {
        std::vector<uint8_t> seen;
        const auto add = [&seen](const void* data, size_t size) {
            const uint8_t* p = static_cast<const uint8_t*>(data);
            seen.insert(seen.end(), p, p + size);
        };
        for (int k = from; k < from + steps; ++k) {
            const std::vector<aw_command3> cmds = {
                velocity_of(0, 2, 1, (k / 20) % 2 ? -1 : 1), velocity_of(1, 0, 2, 0.5)};
            std::string error;
            const aw_radio_msg m{k, 0, -1, 0};
            CHECK(w.send(&m, 1, error) == AW_OK);
            CHECK(w.step_ground3(cmds.data(), 2, error) == AW_OK);
            for (const aw_state3& s : truth3(w)) add(&s, sizeof(s));
            for (const aw_obs3& o : observe3(w)) add(&o, sizeof(o));
            for (const aw_neighbour3& n : near3(w)) add(&n, sizeof(n));
            for (const aw_range3& r : ranges3(w)) add(&r, sizeof(r));
            for (const aw_event& e : drain(w)) add(&e, sizeof(e));
            std::vector<aw_ground_obs3> ground(w.drone_count());
            w.ground_observations3(ground.data());
            for (const aw_ground_obs3& g : ground) add(&g, sizeof(g));
        }
        return seen;
    };
    aw::World w = make_world(scenario, 11);
    fly(w, 0, 35);  // the failed drone is in the air, messages are on their way
    CHECK(truth3(w)[2].status == AW_DRONE_ACTIVE && truth3(w)[2].vz < 0.0);
    const std::vector<uint8_t> saved = w.snapshot();
    const std::vector<uint8_t> first = fly(w, 35, 120);
    std::string error;
    CHECK(w.restore(saved.data(), saved.size(), error));
    CHECK(w.snapshot() == saved);
    CHECK(fly(w, 35, 120) == first);
    aw::World other = make_world(scenario, 999);
    CHECK(other.restore(saved.data(), saved.size(), error));
    CHECK(fly(other, 35, 120) == first);

    aw::World flat = make_world(
        R"({"format":1,"model":2,"name":"m","world":{"width":9,"height":9},"time_limit":1,
            "drone_types":{"q":{}},"drones":[{"id":0,"type":"q","x":1,"y":1}]})");
    CHECK(!flat.restore(saved.data(), saved.size(), error));
    CHECK(error.find("engine model") != std::string::npos);
}

/* ---- The IMU ---------------------------------------------------------------- */

std::vector<aw_imu_reading3> imu3(const aw::World& w) {
    std::vector<aw_imu_reading3> out(w.drone_count());
    w.imu3(out.data());
    return out;
}

void test_imu3() {
    const std::string two = drone(0, "quad", 50, 50, 5) + "," + drone(1, "plain", 60, 50, 5);
    aw::World w = make_world(scene(quad("\"imu\":true,") + "," + quad().replace(1, 4, "plain"),
                                   two));
    // Step 0: nothing has happened yet. A drone type without an IMU always reads 0.
    CHECK(imu3(w)[0].flags == AW_IMU_PRESENT && imu3(w)[0].ax == 0.0 &&
          imu3(w)[0].yaw_rate == 0.0 && imu3(w)[1].flags == 0);

    // East, then north: the readings follow the true velocity and heading.
    double worst = 0.0, top = 0.0;
    aw_state3 before = truth3(w)[0];
    for (int k = 0; k < 150; ++k) {
        step(w, {velocity(k < 60 ? 5.0 : 0.0, k < 60 ? 0.0 : 5.0, 0.0), velocity_of(1, 3.0, 0.0)});
        const aw_state3 now = truth3(w)[0];
        const aw_imu_reading3 m = imu3(w)[0];
        const double wx = (now.vx - before.vx) / 0.02, wy = (now.vy - before.vy) / 0.02;
        const double forward = wx * std::cos(now.heading) + wy * std::sin(now.heading);
        const double left = -wx * std::sin(now.heading) + wy * std::cos(now.heading);
        worst = std::max({worst, std::fabs(m.ax - forward), std::fabs(m.ay - left),
                          std::fabs(m.az - (now.vz - before.vz) / 0.02)});
        top = std::max(top, std::fabs(m.ax));
        before = now;
        CHECK(m.flags == AW_IMU_PRESENT && imu3(w)[1].flags == 0 && imu3(w)[1].ax == 0.0);
    }
    CHECK(top > 1.0 && worst < 1e-9);

    // The IMU moves nothing else: the same world without it flies the same.
    aw::World plain = make_world(scene(quad(), drone(0, "quad", 50, 50, 5)));
    aw::World with = make_world(scene(quad("\"imu\":true,\"imu_accel_noise\":0.3,"
                                           "\"imu_gyro_noise\":0.03,"),
                                      drone(0, "quad", 50, 50, 5)));
    run(plain, 100, {velocity(3, 2, 1)});
    run(with, 100, {velocity(3, 2, 1)});
    const aw_state3 a = truth3(plain)[0], b = truth3(with)[0];
    CHECK(a.x == b.x && a.y == b.y && a.z == b.z && a.tilt == b.tilt);
    CHECK(observe3(plain)[0].x == observe3(with)[0].x &&
          observe3(plain)[0].altitude == observe3(with)[0].altitude);
    CHECK(imu3(with)[0].ax != 0.0);

    // Snapshots grow only for a world with an IMU, and bring the readings back.
    CHECK(plain.snapshot().size() + 12 * sizeof(double) == with.snapshot().size());
    const std::vector<uint8_t> blob = with.snapshot();
    run(with, 20, {velocity(0, 0, 0)});
    const aw_imu_reading3 later = imu3(with)[0];
    std::string error;
    CHECK(with.restore(blob.data(), blob.size(), error));
    run(with, 20, {velocity(0, 0, 0)});
    CHECK(imu3(with)[0].ax == later.ax && imu3(with)[0].yaw_rate == later.yaw_rate);

    // Elsewhere: not on models 1 and 2, noise needs the IMU, the C call.
    for (const char* model : {"1", "2"}) {
        const std::string text =
            "{\"format\":1,\"model\":" + std::string(model) +
            ",\"name\":\"m\",\"world\":{\"width\":50,\"height\":50},\"time_limit\":10,"
            "\"drone_types\":{\"q\":{\"imu\":true}},\"drones\":[{\"id\":0,\"type\":\"q\","
            "\"x\":5,\"y\":5}]}";
        CHECK(aw_create(text.c_str(), 1, 0) == nullptr);
    }
    CHECK(aw_create(scene(quad("\"imu_gyro_noise\":0.1,"), drone(0, "quad", 5, 5, 5)).c_str(),
                    1, 0) == nullptr);
    aw_world* c = aw_create(scene(quad("\"imu\":true,"), drone(0, "quad", 5, 5, 5)).c_str(), 1, 0);
    CHECK(c != nullptr);
    aw_imu_reading3 r[2];
    CHECK(aw_imu3(c, r, 2) == 1 && r[0].flags == AW_IMU_PRESENT && r[0].drone_id == 0);
    CHECK(aw_imu3(c, r, 0) < 0 && aw_imu3(c, nullptr, 2) < 0);
    aw_destroy(c);
}

}  // namespace

std::vector<Test> model3_tests() {
    return {{"scenario3", test_scenario3},
            {"hover", test_hover},
            {"climb_limits", test_climb_limits},
            {"tilt_limit", test_tilt_limit},
            {"thrust_limit", test_thrust_limit},
            {"thrust_lag", test_thrust_lag},
            {"soft_landing", test_soft_landing},
            {"hard_landing", test_hard_landing},
            {"drone_failure3", test_drone_failure},
            {"motor_weak3", test_motor_weak},
            {"battery_and_ceiling", test_battery_and_ceiling},
            {"floating_obstacle", test_floating_obstacle},
            {"obstacle_top", test_obstacle_top},
            {"drone_collisions3", test_drone_collisions},
            {"waypoints3", test_waypoints},
            {"turn_drone3", test_turn_drone3},
            {"range3", test_range3},
            {"old_draws_unmoved", test_old_draws_unmoved},
            {"height_sensors", test_height_sensors},
            {"reach_is_3d", test_reach_is_3d},
            {"old_functions_on_model3", test_old_functions_on_model3},
            {"3d_functions_on_2d", test_3d_functions_on_2d},
            {"snapshot3", test_snapshot3},
            {"imu3", test_imu3}};
}

}  // namespace aw_test
