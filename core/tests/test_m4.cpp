// M4 tests: wind, battery, sensors, range finder, faults, jamming, ground link.
// Rules under test: docs/m4-spec.md sections 1 and 2.
#include <algorithm>
#include <cmath>
#include <cstring>
#include <string>
#include <vector>

#include "test.h"

namespace aw_test {
namespace {

const double kPi = 3.141592653589793238462643383279;

/* ---- Scenario building --------------------------------------------------- */

std::string num(double v) {
    char text[40];
    std::snprintf(text, sizeof(text), "%.17g", v);
    return text;
}

std::string drone(int id, const char* type, double x, double y, double heading = 0.0) {
    return "{\"id\":" + std::to_string(id) + ",\"type\":\"" + type + "\",\"x\":" + num(x) +
           ",\"y\":" + num(y) + ",\"heading\":" + num(heading) + "}";
}

// `count` drones of one type in rows, 4 m apart.
std::string many(int count, const char* type) {
    std::string all;
    for (int i = 0; i < count; ++i) {
        if (i) all += ",";
        all += drone(i, type, 5 + 4 * (i % 20), 5 + 4 * (i / 20));
    }
    return all;
}

// A 100 x 100 world, 50 Hz control. `types` is the inside of drone_types,
// `drones` the inside of the drones list, `extra` more top-level keys (ending
// with a comma).
std::string scene(const std::string& types, const std::string& drones,
                  const std::string& extra = "") {
    return "{\"format\":1,\"name\":\"m4\",\"world\":{\"width\":100,\"height\":100},"
           "\"time_limit\":100000," +
           extra + "\"drone_types\":{" + types + "},\"drones\":[" + drones + "]}";
}

// A velocity drone with exact sensors unless `more` says otherwise.
std::string quad(const std::string& sensors = "", const std::string& more = "") {
    return "\"quad\":{\"radius\":1,\"max_speed\":8,\"max_accel\":4,\"response_time\":0.2,"
           "\"drag\":0.5," +
           more +
           "\"sensors\":{\"position_noise\":0,\"velocity_noise\":0,\"heading_noise\":0" +
           (sensors.empty() ? "" : "," + sensors) + "}}";
}

const char* const kPlane =
    R"("plane":{"commands":"turn","radius":0.5,"min_speed":4,"max_speed":6,
        "max_accel":4,"response_time":0.2,"max_turn_rate":1.0})";

int step(aw::World& w, const std::vector<aw_command>& cmds = {}) {
    std::string error;
    return w.step(cmds.data(), static_cast<int>(cmds.size()), error);
}

int step_ground(aw::World& w, const std::vector<aw_command>& cmds = {}) {
    std::string error;
    return w.step_ground(cmds.data(), static_cast<int>(cmds.size()), error);
}

void run(aw::World& w, int steps, const std::vector<aw_command>& cmds = {}) {
    for (int k = 0; k < steps; ++k) step(w, cmds);
}

aw_command velocity(int id, double vx, double vy) { return {id, AW_CMD_VELOCITY, vx, vy}; }

int inject(aw::World& w, int kind, int id, double duration, double strength, int beam = 0) {
    const aw_fault f{kind, id, beam, 0, duration, strength};
    std::string error;
    return w.inject(&f, error);
}

int send(aw::World& w, const std::vector<aw_radio_msg>& msgs) {
    std::string error;
    return w.send(msgs.data(), static_cast<int>(msgs.size()), error);
}

std::vector<aw_radio_msg> receive(aw::World& w) {
    std::vector<aw_radio_msg> all;
    aw_radio_msg m;
    while (w.received(&m, 1) == 1) all.push_back(m);
    return all;
}

std::vector<aw_ground_obs> ground(const aw::World& w) {
    std::vector<aw_ground_obs> out(w.drone_count());
    w.ground_observations(out.data());
    return out;
}

bool is_event(const aw_event& e, int type, int drone_id, double value) {
    return e.type == type && e.drone_id == drone_id && e.value == value;
}

std::vector<aw_event> of_type(const std::vector<aw_event>& events, int type) {
    std::vector<aw_event> out;
    for (const aw_event& e : events) {
        if (e.type == type) out.push_back(e);
    }
    return out;
}

struct Stats {
    double n = 0, sum = 0, squares = 0;
    void add(double v) {
        n += 1;
        sum += v;
        squares += v * v;
    }
    double mean() const { return sum / n; }
    double deviation() const { return std::sqrt(squares / n - mean() * mean()); }
};

/* ---- Scenario ------------------------------------------------------------ */

void test_m4_scenario() {
    const aw::Scenario d =
        aw::load_scenario(scene(R"("t":{"sensors":{"range":{}},"battery":{}})",
                                drone(0, "t", 5, 5), R"("wind":{},)"));
    CHECK(!d.wind.on && d.radio_zones.empty() && !d.ground.on && d.faults.empty());
    const aw::DroneType& t = d.types[0];
    CHECK(t.hover_drain == 0.0 && t.speed_drain == 0.0 && t.position_period == 1);
    CHECK(t.position_drift == 0.0 && t.position_drift_time == 60.0);
    CHECK(t.velocity_bias == 0.0 && t.heading_drift == 0.0);
    CHECK(t.range.beams == 16 && t.range.max_range == 20.0 && t.range.p_short == 0.0);

    const aw::Scenario s = aw::load_scenario(scene(
        R"("t":{"sensors":{"position_rate":10}})", drone(3, "t", 5, 5),
        R"("faults":[{"at":1.01,"drone":3,"fault":"motor_weak","duration":0.5},
                     {"chance_per_s":0.1,"drone":"any","fault":"gps_noise"},
                     {"at":0,"drone":"any","fault":"range_dead_beam","beam":7}],)"));
    CHECK(s.types[0].position_period == 5);
    CHECK(s.faults.size() == 3);
    CHECK(s.faults[0].timed && s.faults[0].start_step == 51 && s.faults[0].target == 0);
    CHECK(s.faults[0].duration_steps == 25 && s.faults[0].strength == 0.5);
    CHECK(!s.faults[1].timed && s.faults[1].target == aw::kTargetAll);
    CHECK(s.faults[1].duration_steps == aw::kForever && s.faults[1].strength == 3.0);
    CHECK(near(s.faults[1].chance, 1.0 - std::exp(-0.002)));
    CHECK(s.faults[2].target == aw::kTargetAny && s.faults[2].start_step == 0 &&
          s.faults[2].beam == 7);

    const std::string one = drone(0, "quad", 10, 10);
    const auto sensor_error = [&](const char* keys, const char* expected) {
        expect_scenario_error(scene(quad(keys), one), expected);
    };
    sensor_error(R"("position_rate":0)", "sensors.position_rate");
    sensor_error(R"("position_drift":-1)", "sensors.position_drift");
    sensor_error(R"("position_drift_time":0)", "sensors.position_drift_time");
    sensor_error(R"("velocity_bias":-1)", "sensors.velocity_bias");
    sensor_error(R"("heading_drift":-1)", "sensors.heading_drift");
    sensor_error(R"("range":{"beams":0})", "range.beams");
    sensor_error(R"("range":{"fov":7})", "range.fov");
    sensor_error(R"("range":{"max_range":0})", "range.max_range");
    sensor_error(R"("range":{"p_max":2})", "range.p_max");
    sensor_error(R"("range":{"p_max":0.6,"p_rand":0.6})", "p_short + p_max + p_rand");
    expect_scenario_error(scene(quad("", R"("battery":{"hover_drain":-1},)"), one),
                          "battery.hover_drain");

    const auto top = [&](const std::string& extra, const char* expected) {
        expect_scenario_error(scene(quad(), one, extra), expected);
    };
    top(R"("wind":{"steady":[1]},)", "wind.steady");
    top(R"("wind":{"gust_strength":-1},)", "wind.gust_strength");
    top(R"("wind":{"gust_time":0},)", "wind.gust_time");
    top(R"("wind":{"zones":[{"wind":[1,1]}]},)", "wind.zones[0].shape");
    top(R"("radio_zones":[{"shape":{"type":"rect","x":0,"y":0,"w":1,"h":1},"loss":2}],)",
        "radio_zones[0].loss");
    top(R"("ground":{"x":0,"y":0},)", "ground.range");
    top(R"("faults":[{"at":1,"drone":0,"fault":"fire"}],)", "faults[0].fault");
    top(R"("faults":[{"at":1,"drone":9,"fault":"gps_noise"}],)", "unknown drone id");
    top(R"("faults":[{"at":1,"drone":"some","fault":"gps_noise"}],)", "faults[0].drone");
    top(R"("faults":[{"drone":0,"fault":"gps_noise"}],)", "chance_per_s");
    top(R"("faults":[{"at":1,"chance_per_s":1,"drone":0,"fault":"gps_noise"}],)",
        "chance_per_s");
    top(R"("faults":[{"at":1,"drone":0,"fault":"gps_noise","duration":0}],)", "duration");
    top(R"("faults":[{"at":1,"drone":0,"fault":"motor_weak","strength":2}],)", "strength");
}

/* ---- Wind ---------------------------------------------------------------- */

void test_wind_velocity_drone() {  // model 1; model 2 is in test_model2.cpp
    // Steady state: v = command + drag * response_time * wind.
    aw::World w = make_world(scene(quad(), drone(0, "quad", 20, 50),
                                   R"("model":1,"wind":{"steady":[3,-1]},)"));
    run(w, 400, {velocity(0, 2, 0)});
    aw_state s = truth(w)[0];
    CHECK(near(s.vx, 2.0 + 0.5 * 0.2 * 3.0, 1e-9));
    CHECK(near(s.vy, 0.5 * 0.2 * -1.0, 1e-9));

    // Too much wind for max_accel: the drone drifts at wind - max_accel / drag.
    aw::World strong = make_world(
        scene(quad(), drone(0, "quad", 5, 50),
              R"("model":1,"collisions":"ignore","wind":{"steady":[14,0]},)"));
    strong.state().vx[0] = 6.0;
    run(strong, 300);
    s = truth(strong)[0];
    CHECK(near(s.vx, 14.0 - 4.0 / 0.5, 1e-3) && near(s.vy, 0.0, 1e-12));
}

void test_wind_zones() {
    const char* const wind = R"("wind":{"steady":[1,0],"zones":[
        {"shape":{"type":"rect","x":40,"y":0,"w":20,"h":100},"wind":[0,6]},
        {"shape":{"type":"polygon","points":[[45,40],[55,40],[50,60]]},"wind":[2,0]}]},)";
    const std::string drones =
        drone(0, "plane", 20, 50) + "," + drone(1, "plane", 50, 20) + "," +
        drone(2, "plane", 50, 45);
    aw::World w = make_world(scene(kPlane, drones, wind));
    const std::vector<aw_state> s = truth(w);  // wind is there from the start
    CHECK(near(s[0].vx, 5.0) && near(s[0].vy, 0.0));
    CHECK(near(s[1].vx, 5.0) && near(s[1].vy, 6.0));
    CHECK(near(s[2].vx, 7.0) && near(s[2].vy, 6.0));
}

void test_wind_turn_drone() {
    aw::World w = make_world(
        scene(kPlane, drone(0, "plane", 20, 20), R"("wind":{"steady":[1,2]},)"));
    run(w, 100);  // 2 s straight ahead at 4 m/s through the air
    const aw_state s = truth(w)[0];
    CHECK(near(s.vx, 5.0) && near(s.vy, 2.0));
    CHECK(near(s.x, 30.0, 1e-9) && near(s.y, 24.0, 1e-9));
    CHECK(s.heading == 0.0 && w.state().speed[0] == 4.0);
}

void test_gusts() {
    const std::string json = scene(quad(), drone(0, "quad", 50, 50),
                                   R"("wind":{"gust_strength":1.5,"gust_time":1},)");
    aw::World w = make_world(json);
    Stats x, y;
    for (int k = 0; k < 100000; ++k) {  // 2000 s
        step(w);
        x.add(w.state().gust_x[0]);
        y.add(w.state().gust_y[0]);
    }
    CHECK(std::fabs(x.mean()) < 0.2 && std::fabs(y.mean()) < 0.2);
    CHECK(near(x.deviation(), 1.5, 0.15) && near(y.deviation(), 1.5, 0.15));

    // Model 1 lets gusts move the drone (model 2 rejects ones this light).
    const std::string old = with(json, "{\"format\":1,", "{\"format\":1,\"model\":1,");
    aw::World a = make_world(old, 4), b = make_world(old, 4), c = make_world(old, 5);
    run(a, 100);
    run(b, 100);
    run(c, 100);
    CHECK(truth(a)[0].x == truth(b)[0].x && truth(a)[0].x != truth(c)[0].x);
}

/* ---- Battery ------------------------------------------------------------- */

void test_battery() {
    const std::string types = quad(R"("neighbour_range":50,"neighbour_noise":0)",
                                   R"("battery":{"hover_drain":0.1,"speed_drain":0.001},
                                      "radio":{"range":50},)") +
                              "," + R"("idle":{"radius":1,"sensors":{"neighbour_range":50},
                                       "radio":{"range":50}})";
    aw::World w = make_world(scene(types, drone(0, "quad", 20, 50) + "," +
                                              drone(1, "idle", 40, 50),
                                   R"("control_hz":200,)"));
    double expected = 1.0;
    bool follows = true;
    while (truth(w)[0].status == AW_DRONE_ACTIVE && w.time() < 20.0) {
        step(w, {velocity(0, w.time() < 2.0 ? 3.0 : 0.0, 0)});
        const aw_state s = truth(w)[0];
        if (s.status != AW_DRONE_ACTIVE) break;
        expected -= (0.1 + 0.001 * (s.vx * s.vx + s.vy * s.vy)) * aw::kDt;
        follows = follows && near(s.battery, expected, 1e-12) &&
                  observe(w)[0].battery == s.battery;
    }
    CHECK(follows);
    CHECK(w.time() > 9.5 && w.time() < 10.0);  // 1 / 0.1, less the flying
    const aw_state s = truth(w)[0];
    CHECK(s.status == AW_DRONE_LANDED && s.battery == 0.0 && s.vx == 0.0 && s.vy == 0.0);
    const std::vector<aw_event> events = drain(w);
    CHECK(events.size() == 1 && is_event(events[0], AW_EV_DRONE_LOST, 0, AW_LOST_BATTERY));
    CHECK(observe(w)[0].flags == 0);

    // Out of neighbours, radio and collisions.
    CHECK(w.neighbours().empty());
    CHECK(send(w, {{1, 0, -1, 0}}) == AW_ERR_INVALID_ARG);
    CHECK(send(w, {{2, 1, -1, 0}}) == AW_OK);
    run(w, 1);
    CHECK(receive(w).empty());
    for (int k = 0; k < 1500; ++k) step(w, {velocity(1, -5, 0)});
    CHECK(truth(w)[1].x < s.x - 1.0 && truth(w)[1].status == AW_DRONE_ACTIVE);
    CHECK(truth(w)[0].x == s.x);

    // The fault multiplies the drain.
    aw::World f = make_world(scene(
        quad("", R"("battery":{"hover_drain":0.01},)"), drone(0, "quad", 50, 50),
        R"("faults":[{"at":1,"drone":0,"fault":"battery_drain","strength":4,"duration":1}],)"));
    run(f, 150);
    CHECK(near(truth(f)[0].battery, 1.0 - 0.01 * (1.0 + 4.0 + 1.0), 1e-9));

    // The last drone landing ends the run.
    aw::World only = make_world(
        scene(quad("", R"("battery":{"hover_drain":1},)"), drone(0, "quad", 50, 50)));
    while (!only.done() && only.time() < 5.0) step(only);
    CHECK(only.state().end_reason == aw::kEndNoDrones && near(only.time(), 1.0, 0.02));
}

/* ---- GPS, velocity and compass errors ------------------------------------ */

void test_position_rate_and_dropout() {
    aw::World w = make_world(scene(
        quad(R"("position_rate":10)") + "," + quad().replace(1, 4, "full"),
        drone(0, "quad", 10, 20) + "," + drone(1, "full", 10, 60),
        R"("faults":[{"at":1,"drone":1,"fault":"gps_dropout","duration":1}],)"));
    CHECK(observe(w)[0].flags & AW_OBS_POSITION);  // step 0 is a reading
    bool rate_ok = true;
    bool dropout_ok = true;
    double kept_slow = observe(w)[0].x;
    double kept_full = observe(w)[1].x;
    for (int k = 1; k <= 150; ++k) {
        step(w, {velocity(0, 2, 0), velocity(1, 2, 0)});
        const std::vector<aw_obs> o = observe(w);
        const std::vector<aw_state> s = truth(w);
        const bool slow = (o[0].flags & AW_OBS_POSITION) != 0;
        rate_ok = rate_ok && slow == (k % 5 == 0) && (o[0].flags & AW_OBS_VELOCITY) &&
                  o[0].x == (slow ? s[0].x : kept_slow);
        kept_slow = o[0].x;
        // The step that starts at 1.0 s is step 50; its reading is number 51.
        const bool full = (o[1].flags & AW_OBS_POSITION) != 0;
        dropout_ok = dropout_ok && full == (k < 51 || k > 100) &&
                     o[1].x == (full ? s[1].x : kept_full) && o[1].vx == s[1].vx;
        kept_full = o[1].x;
    }
    CHECK(rate_ok);
    CHECK(dropout_ok);
}

void test_gps_noise_fault() {
    aw::World w = make_world(scene(
        R"("q":{"sensors":{"position_noise":0.5}})", drone(0, "q", 50, 50),
        R"("faults":[{"at":20,"drone":0,"fault":"gps_noise","strength":4}],)"));
    Stats normal, noisy;
    for (int k = 1; k <= 3000; ++k) {
        step(w);
        const double error = observe(w)[0].x - truth(w)[0].x;
        (k <= 1000 ? normal : noisy).add(error);
    }
    CHECK(near(normal.deviation(), 0.5, 0.05));
    CHECK(near(noisy.deviation(), 2.0, 0.2));
}

void test_position_drift() {
    aw::World w = make_world(
        scene(quad(R"("position_drift":2,"position_drift_time":1)"), drone(0, "quad", 50, 50)));
    CHECK(observe(w)[0].x == 50.0);
    Stats x, y;
    double biggest_jump = 0.0;
    double last = 0.0;
    for (int k = 0; k < 100000; ++k) {  // 2000 s
        step(w);
        const aw_obs o = observe(w)[0];
        x.add(o.x - 50.0);
        y.add(o.y - 50.0);
        biggest_jump = std::max(biggest_jump, std::fabs(o.x - 50.0 - last));
        last = o.x - 50.0;
    }
    CHECK(near(x.deviation(), 2.0, 0.2) && near(y.deviation(), 2.0, 0.2));
    CHECK(biggest_jump < 2.0);  // slow: sd of one change is about 0.4
}

void test_velocity_bias_and_compass() {
    const std::string json = scene(
        R"("q":{"radius":0.3,"sensors":{"position_noise":0,"velocity_noise":0,
            "heading_noise":0,"velocity_bias":0.5,"heading_drift":0.1}})",
        many(400, "q"));
    aw::World w = make_world(json);
    const std::vector<aw_obs> first = observe(w);
    Stats bias;
    for (const aw_obs& o : first) {
        bias.add(o.vx);
        bias.add(o.vy);
    }
    CHECK(near(bias.deviation(), 0.5, 0.05) && std::fabs(bias.mean()) < 0.06);
    run(w, 200);  // 4 s: the walk has spread to 0.1 * sqrt(4)
    const std::vector<aw_obs> later = observe(w);
    Stats compass;
    bool constant = true;
    for (size_t i = 0; i < later.size(); ++i) {
        constant = constant && later[i].vx == first[i].vx && later[i].vy == first[i].vy;
        compass.add(later[i].heading);
    }
    CHECK(constant);
    CHECK(near(compass.deviation(), 0.2, 0.03));

    aw::World cheat = make_world(json, 1, true);
    run(cheat, 50);
    CHECK(observe(cheat)[7].vx == 0.0 && observe(cheat)[7].heading == 0.0);

    // The compass fault: grows while it runs, kept afterwards.
    aw::World f = make_world(scene(
        quad(), drone(0, "quad", 50, 50),
        R"("faults":[{"at":1,"drone":0,"fault":"compass_drift","strength":0.5,"duration":2}],)"));
    run(f, 50);
    CHECK(observe(f)[0].heading == 0.0);
    run(f, 50);
    CHECK(near(observe(f)[0].heading, 0.5, 1e-9));
    run(f, 200);
    CHECK(near(observe(f)[0].heading, 1.0, 1e-9));
    CHECK(truth(f)[0].heading == 0.0);
}

/* ---- Range finder -------------------------------------------------------- */

// Four beams all round; a drone heading pi/4 looks down, right, up and left.
std::string range_scene(const std::string& range, const std::string& drones,
                        const std::string& extra = "") {
    return scene(quad("\"range\":{\"beams\":4,\"fov\":6.283185307179586," + range + "}"),
                 drones, extra);
}

void test_range_geometry() {
    const std::string me = drone(0, "quad", 10, 40, kPi / 4);
    const std::string rect =
        R"("obstacles":[{"type":"rect","x":30,"y":30,"w":5,"h":20},
           {"type":"polygon","points":[[5,70],[15,60],[15,70]]}],)";
    aw::World w = make_world(range_scene(R"("max_range":100)", me, rect), 1, true);
    CHECK(w.ranges().size() == 4);
    const std::vector<aw_range> r = w.ranges();
    for (int b = 0; b < 4; ++b) {
        CHECK(r[b].drone_id == 0 && r[b].beam == b);
        CHECK(near(r[b].angle, -0.75 * kPi + b * 0.5 * kPi));
    }
    CHECK(near(r[0].distance, 40.0, 1e-9));  // world edge
    CHECK(near(r[1].distance, 20.0, 1e-9));  // rectangle
    CHECK(near(r[2].distance, 25.0, 1e-9));  // slanted edge of the polygon
    CHECK(near(r[3].distance, 10.0, 1e-9));  // world edge

    // Another drone is a disk; max_range caps; out of play it is not seen.
    const std::string two = me + "," + drone(1, "quad", 10, 55);
    aw::World d = make_world(range_scene(R"("max_range":18)", two, rect), 1, true);
    CHECK(d.ranges().size() == 8);
    CHECK(near(d.ranges()[2].distance, 14.0, 1e-9));
    CHECK(near(d.ranges()[0].distance, 18.0) && near(d.ranges()[1].distance, 18.0));
    CHECK(inject(d, AW_FAULT_DRONE_FAILURE, 1, 0, 0) == AW_OK);
    step(d);
    CHECK(d.ranges().size() == 4 && near(d.ranges()[2].distance, 18.0));

    // Off centre: the ray cuts the disk on a chord.
    aw::World side = make_world(
        range_scene(R"("max_range":30)", me + "," + drone(1, "quad", 10.6, 55)), 1, true);
    CHECK(near(side.ranges()[2].distance, 15.0 - 0.8, 1e-9));

    // Straight at a polygon corner, and from inside an obstacle.
    aw::World corner = make_world(
        range_scene(R"("max_range":100)", me,
                    R"("obstacles":[{"type":"polygon","points":[[10,60],[14,64],[6,64]]}],)"),
        1, true);
    CHECK(near(corner.ranges()[2].distance, 20.0, 1e-9));
    aw::World inside = make_world(
        range_scene(R"("max_range":100)", me,
                    R"("collisions":"ignore",
                       "obstacles":[{"type":"rect","x":5,"y":35,"w":10,"h":10}],)"),
        1, true);
    CHECK(inside.ranges()[0].distance == 0.0 && inside.ranges()[2].distance == 0.0);

    // A narrow field of view, and no range finder.
    aw::World narrow = make_world(
        scene(quad(R"("range":{"beams":2,"fov":1.0})") + R"(,"blind":{})",
              drone(0, "quad", 50, 50) + "," + drone(1, "blind", 80, 80)));
    CHECK(narrow.ranges().size() == 2);
    CHECK(near(narrow.ranges()[0].angle, -0.25) && near(narrow.ranges()[1].angle, 0.25));
}

void test_range_readings() {
    const std::string me = drone(0, "quad", 10, 40, kPi / 4);  // right: 90 m to the edge
    // Statistics of the left beam, true distance 10, max_range 50.
    const auto sample = [&](const std::string& keys, Stats& s, double& low, double& high) {
        aw::World w = make_world(range_scene("\"max_range\":50," + keys, me));
        low = 1e9;
        high = -1e9;
        for (int k = 0; k < 5000; ++k) {
            step(w);
            const double d = w.ranges()[3].distance;
            s.add(d);
            low = std::min(low, d);
            high = std::max(high, d);
        }
    };
    double low = 0, high = 0;
    Stats hit, shorter, most, random;
    sample(R"("noise":0.5)", hit, low, high);
    CHECK(near(hit.mean(), 10.0, 0.05) && near(hit.deviation(), 0.5, 0.05));
    sample(R"("noise":0.5,"p_short":1)", shorter, low, high);
    CHECK(near(shorter.mean(), 5.0, 0.3) && low >= 0.0 && high <= 10.0 && high > 9.5);
    sample(R"("noise":0.5,"p_max":1)", most, low, high);
    CHECK(low == 50.0 && high == 50.0);
    sample(R"("noise":0.5,"p_rand":1)", random, low, high);
    CHECK(near(random.mean(), 25.0, 1.0) && low < 2.0 && high > 48.0 && high <= 50.0);
    Stats clamped;
    sample(R"("noise":100)", clamped, low, high);
    CHECK(low == 0.0 && high == 50.0);

    // A mix gives each kind its share.
    aw::World w = make_world(
        range_scene(R"("max_range":50,"noise":0,"p_max":0.3,"p_short":0.2)", me));
    int at_max = 0, exact = 0;
    for (int k = 0; k < 5000; ++k) {
        step(w);
        at_max += w.ranges()[3].distance == 50.0;
        exact += near(w.ranges()[3].distance, 10.0);
    }
    CHECK(std::abs(at_max - 1500) < 150 && std::abs(exact - 2500) < 180);

    // Cheat mode: the truth, whatever the settings.
    aw::World cheat = make_world(range_scene(R"("max_range":50,"p_max":1)", me), 1, true);
    CHECK(near(cheat.ranges()[3].distance, 10.0));
}

void test_dead_beam() {
    aw::World w = make_world(range_scene(
        R"("max_range":50,"noise":0)", drone(0, "quad", 10, 40, kPi / 4),
        R"("faults":[{"at":1,"drone":0,"fault":"range_dead_beam","beam":3,"duration":1},
                     {"at":1,"drone":0,"fault":"range_dead_beam","beam":1,"duration":2}],)"));
    run(w, 50);
    CHECK(near(w.ranges()[3].distance, 10.0));
    drain(w);
    step(w);
    CHECK(w.ranges()[3].distance == -1.0 && w.ranges()[1].distance == -1.0);
    CHECK(near(w.ranges()[0].distance, 40.0));
    CHECK(of_type(drain(w), AW_EV_FAULT).size() == 2);  // two beams, two faults
    run(w, 50);
    CHECK(near(w.ranges()[3].distance, 10.0) && w.ranges()[1].distance == -1.0);
    run(w, 50);
    CHECK(w.ranges()[1].distance > 0.0);
    CHECK(of_type(drain(w), AW_EV_FAULT_END).size() == 2);
}

/* ---- Faults -------------------------------------------------------------- */

void test_fault_events() {
    const char* const names[] = {"gps_dropout",   "gps_noise",        "compass_drift",
                                 "range_dead_beam", "radio_loss",     "radio_delay",
                                 "ground_link_loss", "motor_weak",    "drone_failure",
                                 "battery_drain"};
    for (int kind = 1; kind <= 10; ++kind) {
        const std::string fault = std::string(R"("faults":[{"at":0.5,"drone":7,"fault":")") +
                                  names[kind - 1] + R"(","duration":0.3}],)";
        aw::World w = make_world(scene(quad(), drone(7, "quad", 50, 50) + "," +
                                                   drone(8, "quad", 60, 60), fault));
        run(w, 25);
        CHECK(drain(w).empty());
        step(w);
        std::vector<aw_event> events = drain(w);
        CHECK(!events.empty() && is_event(events[0], AW_EV_FAULT, 7, kind));
        CHECK(!events.empty() && near(events[0].time, 0.5));
        const bool failure = kind == AW_FAULT_DRONE_FAILURE;
        CHECK(events.size() == (failure ? 2u : 1u));
        run(w, 14);
        CHECK(drain(w).empty());
        step(w);  // starts at 0.8 s
        events = drain(w);
        CHECK(events.size() == 1 && is_event(events[0], AW_EV_FAULT_END, 7, kind) &&
              near(events[0].time, 0.8));
        run(w, 30);
        CHECK(drain(w).empty());
    }
}

void test_fault_overlap_and_inactive() {
    // The same fault twice: one start, one end, the later end wins.
    aw::World w = make_world(scene(
        quad(), drone(0, "quad", 50, 50),
        R"("faults":[{"at":1,"drone":0,"fault":"motor_weak","strength":0.5,"duration":3},
                     {"at":2,"drone":0,"fault":"motor_weak","strength":0.25,"duration":1}],)"));
    for (int k = 0; k < 150; ++k) step(w, {velocity(0, (k / 100) % 2 ? -8 : 8, 0)});
    // At 3 s the longer one (to 4 s) is the one that counts.
    CHECK(std::fabs(truth(w)[0].vx) <= 4.0 + 1e-9);
    std::vector<aw_event> events = drain(w);
    CHECK(events.size() == 1 && near(events[0].time, 1.0));
    run(w, 100);
    events = drain(w);
    CHECK(events.size() == 1 && events[0].type == AW_EV_FAULT_END && near(events[0].time, 4.0));

    // A crashed drone gets no more faults.
    aw::World dead = make_world(scene(
        quad(), drone(0, "quad", 50, 50) + "," + drone(1, "quad", 60, 60),
        R"("faults":[{"at":0,"drone":0,"fault":"drone_failure"},
                     {"at":1,"drone":"all","fault":"gps_noise"},
                     {"at":1,"drone":0,"fault":"drone_failure"}],)"));
    run(dead, 100);
    events = drain(dead);
    CHECK(events.size() == 3 && is_event(events[2], AW_EV_FAULT, 1, AW_FAULT_GPS_NOISE));
    CHECK(inject(dead, AW_FAULT_RADIO_LOSS, 0, 0, 1) == AW_OK);
    step(dead);
    CHECK(drain(dead).empty());
}

void test_drone_failure_and_motor() {
    aw::World w = make_world(scene(
        quad() + "," + kPlane,
        drone(0, "quad", 10, 50) + "," + drone(1, "plane", 10, 20),
        R"("faults":[{"at":3,"drone":0,"fault":"motor_weak","strength":0.5},
                     {"at":3,"drone":1,"fault":"motor_weak","strength":0.5,"duration":3},
                     {"at":5,"drone":0,"fault":"drone_failure"}],)"));
    const std::vector<aw_command> cmds = {velocity(0, 6, 0), {1, AW_CMD_TURN, 6, 0.5}};
    run(w, 150, cmds);
    CHECK(near(truth(w)[0].vx, 6.0, 0.05));
    double v = truth(w)[0].vx;
    bool accel_ok = true;
    for (int k = 0; k < 99; ++k) {
        step(w, cmds);
        const double next = truth(w)[0].vx;
        accel_ok = accel_ok && std::fabs(next - v) <= (2.0 + 0.5 * 6.0) * 4 * aw::kDt + 1e-9;
        v = next;
    }
    CHECK(accel_ok);
    CHECK(truth(w)[0].vx < 4.5);
    // Half of max_speed 6 is below min_speed 4: the weak motor wins.
    CHECK(near(w.state().speed[1], 3.0, 0.05));
    drain(w);
    run(w, 2, cmds);
    const std::vector<aw_event> events = drain(w);
    CHECK(events.size() == 2);
    CHECK(events.size() == 2 && is_event(events[0], AW_EV_FAULT, 0, AW_FAULT_DRONE_FAILURE));
    CHECK(events.size() == 2 && is_event(events[1], AW_EV_DRONE_LOST, 0, AW_LOST_FAILURE));
    const aw_state s = truth(w)[0];
    CHECK(s.status == AW_DRONE_CRASHED && s.vx == 0.0 && w.state().speed[0] == 0.0);
    run(w, 150, cmds);  // the plane's motor recovered at 6 s
    CHECK(near(w.state().speed[1], 6.0, 1e-2));
    CHECK(truth(w)[0].x == s.x);
}

void test_radio_faults_and_jamming() {
    const std::string types = R"("q":{"radius":0.3,"radio":{"range":50}},
                                 "bad":{"radius":0.3,"radio":{"range":50,"loss":0.5}})";
    const std::string three =
        drone(0, "q", 10, 10) + "," + drone(1, "q", 20, 10) + "," + drone(2, "q", 30, 10);
    const auto got = [](aw::World& w, int from) {
        send(w, {{1, from, -1, 0}});
        step(w);
        std::vector<int> ids;
        for (const aw_radio_msg& m : receive(w)) ids.push_back(m.to_id);
        return ids;
    };
    aw::World w = make_world(scene(types, three));
    CHECK(inject(w, AW_FAULT_RADIO_LOSS, 1, 0.04, 1.0) == AW_OK);
    CHECK(got(w, 0) == std::vector<int>{2});  // receiver 1 has the fault
    CHECK(got(w, 1).empty());                 // and as sender
    CHECK(got(w, 0).size() == 2);             // over

    // Delay: the extra seconds of both ends add up.
    CHECK(inject(w, AW_FAULT_RADIO_DELAY, 0, 0, 0.1) == AW_OK);
    CHECK(inject(w, AW_FAULT_RADIO_DELAY, 1, 0, 0.2) == AW_OK);
    send(w, {{2, 0, -1, 0}});
    const double sent = w.time();
    std::vector<double> when(3, -1.0);
    for (int k = 0; k < 30; ++k) {
        step(w);
        for (const aw_radio_msg& m : receive(w)) when[m.to_id] = w.time() - sent;
    }
    CHECK(near(when[2], 0.1, 0.0201) && when[2] >= 0.1 - 1e-9);
    CHECK(near(when[1], 0.3, 0.0201) && when[1] >= 0.3 - 1e-9);

    // A jamming zone round drone 1 stops messages to it and from it.
    const char* const jam =
        R"("radio_zones":[{"shape":{"type":"rect","x":18,"y":5,"w":4,"h":10},"loss":1}],)";
    aw::World z = make_world(scene(types, three, jam));
    CHECK(got(z, 0) == std::vector<int>{2});
    CHECK(got(z, 1).empty());
    CHECK(got(z, 2) == std::vector<int>{0});

    // Base loss 0.5 and a zone with 0.5: three in four are lost.
    const char* const half =
        R"("radio_zones":[{"shape":{"type":"polygon",
            "points":[[18,5],[22,5],[22,15],[18,15]]},"loss":0.5}],)";
    aw::World h = make_world(
        scene(types, drone(0, "bad", 10, 10) + "," + drone(1, "q", 20, 10), half));
    int arrived = 0;
    for (int k = 0; k < 4000; ++k) arrived += static_cast<int>(got(h, 0).size());
    CHECK(std::abs(arrived - 1000) < 100);
}

void test_chance_faults() {
    // One-step faults: each drone and step is a fresh chance.
    aw::World w = make_world(scene(
        R"("q":{"radius":0.3})", many(200, "q"),
        R"("faults":[{"chance_per_s":0.5,"drone":"all","fault":"gps_noise","duration":0.02}],)"));
    int starts = 0;
    for (int k = 0; k < 500; ++k) {
        step(w);
        starts += count_type(drain(w), AW_EV_FAULT);
    }
    const double expected = 200 * 500 * (1.0 - std::exp(-0.01));
    CHECK(std::fabs(starts - expected) < 0.12 * expected);

    // Lasting ones do not start again while they run.
    aw::World once = make_world(scene(
        R"("q":{"radius":0.3})", many(400, "q"),
        R"("faults":[{"chance_per_s":0.5,"drone":"any","fault":"gps_noise"}],)"));
    run(once, 100);  // 2 s
    const double share = count_type(drain(once), AW_EV_FAULT) / 400.0;
    CHECK(near(share, 1.0 - std::exp(-1.0), 0.07));
    CHECK(once.state().faults.size() == static_cast<size_t>(std::lround(share * 400)));

    // Two entries for the same fault: each can be active, one event pair.
    aw::World two = make_world(scene(
        quad(), drone(0, "quad", 50, 50),
        R"("faults":[{"chance_per_s":1000,"drone":0,"fault":"gps_noise"},
                     {"chance_per_s":1000,"drone":0,"fault":"gps_noise"}],)"));
    run(two, 20);
    CHECK(two.state().faults.size() == 2);
    CHECK(count_type(drain(two), AW_EV_FAULT) == 1);
}

void test_any() {
    const std::string json = scene(
        R"("q":{"radius":0.3})", many(20, "q"),
        R"("faults":[{"at":0,"drone":"any","fault":"drone_failure"},
                     {"at":0.1,"drone":"any","fault":"drone_failure"},
                     {"at":0.2,"drone":"any","fault":"drone_failure"}],)");
    const auto victims = [&](uint64_t seed) {
        aw::World w = make_world(json, seed);
        run(w, 20);
        std::vector<int> ids;
        for (const aw_event& e : of_type(drain(w), AW_EV_FAULT)) ids.push_back(e.drone_id);
        return ids;
    };
    std::vector<int> first_picks;
    for (uint64_t seed = 1; seed <= 20; ++seed) {
        std::vector<int> ids = victims(seed);
        CHECK(ids == victims(seed));
        CHECK(ids.size() == 3);  // always an active one, so never skipped
        first_picks.push_back(ids.empty() ? -1 : ids[0]);
        std::sort(ids.begin(), ids.end());
        CHECK(std::unique(ids.begin(), ids.end()) == ids.end());
    }
    std::sort(first_picks.begin(), first_picks.end());
    CHECK(std::unique(first_picks.begin(), first_picks.end()) - first_picks.begin() > 5);
}

void test_inject() {
    aw::World w = make_world(scene(
        quad(), drone(0, "quad", 50, 50) + "," + drone(4, "quad", 60, 60),
        R"("faults":[{"at":0.1,"drone":0,"fault":"gps_noise"}],)"));
    CHECK(inject(w, 0, 0, 0, 0) == AW_ERR_INVALID_ARG);
    CHECK(inject(w, AW_FAULT_BARO_DRIFT + 1, 0, 0, 0) == AW_ERR_INVALID_ARG);
    CHECK(inject(w, AW_FAULT_GPS_NOISE, 2, 0, 1) == AW_ERR_INVALID_ARG);
    CHECK(inject(w, AW_FAULT_GPS_NOISE, 0, std::nan(""), 1) == AW_ERR_INVALID_ARG);
    CHECK(inject(w, AW_FAULT_MOTOR_WEAK, 0, 0, 1.5) == AW_ERR_INVALID_ARG);
    CHECK(inject(w, AW_FAULT_RANGE_DEAD_BEAM, 0, 0, 0, -1) == AW_ERR_INVALID_ARG);
    std::string error;
    CHECK(w.inject(nullptr, error) == AW_ERR_INVALID_ARG);

    run(w, 5);
    CHECK(inject(w, AW_FAULT_GPS_DROPOUT, 4, -1.0, 0) == AW_OK);
    CHECK(inject(w, AW_FAULT_RADIO_LOSS, 0, 0.01, 1) == AW_OK);
    CHECK(drain(w).empty() && (observe(w)[1].flags & AW_OBS_POSITION));  // not yet
    step(w);
    std::vector<aw_event> events = drain(w);
    CHECK(events.size() == 3);  // the scenario's first, then in call order
    if (events.size() == 3) {
        CHECK(is_event(events[0], AW_EV_FAULT, 0, AW_FAULT_GPS_NOISE));
        CHECK(is_event(events[1], AW_EV_FAULT, 4, AW_FAULT_GPS_DROPOUT));
        CHECK(is_event(events[2], AW_EV_FAULT, 0, AW_FAULT_RADIO_LOSS));
        CHECK(near(events[1].time, 0.1));
    }
    CHECK(!(observe(w)[1].flags & AW_OBS_POSITION));
    run(w, 500);
    events = drain(w);  // a short one lasts one step; "<= 0" lasts for good
    CHECK(events.size() == 1 && is_event(events[0], AW_EV_FAULT_END, 0, AW_FAULT_RADIO_LOSS));
    CHECK(!(observe(w)[1].flags & AW_OBS_POSITION));
}

/* ---- Ground link --------------------------------------------------------- */

std::string ground_scene(const std::string& station, const std::string& extra = "") {
    return scene(quad(), drone(0, "quad", 10, 10) + "," + drone(1, "quad", 80, 80),
                 "\"ground\":{\"x\":0,\"y\":0," + station + "}," + extra);
}

void test_ground_range_and_loss() {
    aw::World w = make_world(ground_scene(R"("range":50)"));
    std::vector<aw_ground_obs> g = ground(w);
    CHECK(g[0].age == 0.0 && g[0].obs.x == 10.0 && g[0].obs.flags == 0xF);
    CHECK(g[1].age == -1.0 && g[1].obs.flags == 0 && g[1].obs.drone_id == 1);
    for (int k = 0; k < 50; ++k) {
        CHECK(step_ground(w, {velocity(0, 1, 0), velocity(1, 1, 0)}) == AW_OK);
    }
    CHECK(truth(w)[0].x > 10.5 && truth(w)[1].x == 80.0);
    g = ground(w);
    CHECK(g[0].age == 0.0 && g[0].obs.x == truth(w)[0].x && g[1].age == -1.0);
    // Direct commands still work.
    run(w, 50, {velocity(1, 1, 0)});
    CHECK(truth(w)[1].x > 80.5);
    // The same checks as aw_step.
    CHECK(step_ground(w, {velocity(5, 1, 0)}) == AW_ERR_INVALID_ARG);
    CHECK(step_ground(w, {{0, AW_CMD_TURN, 1, 0}}) == AW_ERR_INVALID_ARG);

    // Out of range afterwards: the last observation stays and gets older.
    aw::World leave = make_world(ground_scene(R"("range":20)"));
    for (int k = 0; k < 400; ++k) step_ground(leave, {velocity(0, 3, 0)});
    g = ground(leave);
    CHECK(g[0].age > 1.0 && std::hypot(g[0].obs.x, g[0].obs.y) <= 20.0);

    aw::World lost = make_world(ground_scene(R"("range":500,"loss":1)"));
    for (int k = 0; k < 50; ++k) step_ground(lost, {velocity(0, 1, 0)});
    CHECK(truth(lost)[0].x == 10.0 && ground(lost)[0].age == -1.0);

    aw::World half = make_world(ground_scene(R"("range":500,"loss":0.4)"));
    int applied = 0, fresh = 0;
    for (int k = 0; k < 3000; ++k) {
        const double marker = (k % 2 ? 1e-3 : -1e-3) * (1 + k % 7);
        step_ground(half, {velocity(0, marker, 0)});
        applied += half.state().cmd_a[0] == marker;
        fresh += ground(half)[0].age == 0.0;
    }
    CHECK(std::abs(applied - 1800) < 200 && std::abs(fresh - 1800) < 120);

    aw::World none = make_world(scene(quad(), drone(0, "quad", 10, 10)));
    CHECK(step_ground(none, {}) == AW_ERR_INVALID_ARG);
    CHECK(none.state().tick == 0 && ground(none)[0].age == -1.0);
}

void test_ground_delay() {
    aw::World w = make_world(ground_scene(R"("range":500,"delay":0.1)"));
    CHECK(ground(w)[0].age == -1.0);
    for (int k = 1; k <= 4; ++k) step_ground(w, {velocity(0, k, 0)});
    CHECK(w.state().cmd_a[0] == 0.0 && ground(w)[0].age == -1.0);
    step_ground(w, {velocity(0, 5, 0)});  // tick 20 = 0.1 s
    CHECK(w.state().cmd_a[0] == 1.0);
    CHECK(near(ground(w)[0].age, 0.1) && ground(w)[0].obs.x == 10.0);
    step_ground(w);
    CHECK(w.state().cmd_a[0] == 2.0 && near(ground(w)[0].age, 0.1));

    // radio_delay adds to both directions; radio_loss and ground_link_loss cut.
    CHECK(inject(w, AW_FAULT_RADIO_DELAY, 0, 0, 0.2) == AW_OK);
    for (int k = 0; k < 40; ++k) step_ground(w);
    CHECK(near(ground(w)[0].age, 0.3));
    step_ground(w, {velocity(0, 7, 0)});
    for (int k = 0; k < 13; ++k) step_ground(w);
    CHECK(w.state().cmd_a[0] != 7.0);
    step_ground(w);
    CHECK(w.state().cmd_a[0] == 7.0);

    for (const int kind : {AW_FAULT_GROUND_LINK_LOSS, AW_FAULT_RADIO_LOSS}) {
        aw::World f = make_world(ground_scene(R"("range":500)"));
        CHECK(inject(f, kind, 0, 1.0, 1.0) == AW_OK);
        for (int k = 0; k < 50; ++k) {
            step_ground(f, {velocity(0, 1, 0), velocity(1, -1, 0)});
        }
        CHECK(f.state().cmd_a[0] == 0.0 && near(ground(f)[0].age, 1.0));
        CHECK(f.state().cmd_a[1] == -1.0 && ground(f)[1].age == 0.0);
        step_ground(f, {velocity(0, 1, 0)});
        CHECK(f.state().cmd_a[0] == 1.0 && ground(f)[0].age == 0.0);
    }

    // A jamming zone round the station cuts everyone, round a drone only it.
    for (const bool station : {true, false}) {
        const std::string zone =
            std::string(R"("radio_zones":[{"shape":{"type":"rect",)") +
            (station ? R"("x":-1,"y":-1)" : R"("x":8,"y":8)") + R"(,"w":4,"h":4},"loss":1}],)";
        aw::World z = make_world(ground_scene(R"("range":500)", zone));
        step_ground(z, {velocity(0, 1, 0), velocity(1, -1, 0)});
        CHECK(z.state().cmd_a[0] == 0.0 && ground(z)[0].age == -1.0);
        CHECK((z.state().cmd_a[1] == -1.0) == !station);
        CHECK((ground(z)[1].age == 0.0) == !station);
    }
}

/* ---- Everything at once -------------------------------------------------- */

std::string everything() {
    return scene(
        R"("q":{"radius":0.3,"battery":{"hover_drain":0.05,"speed_drain":0.002},
             "radio":{"range":30,"loss":0.1,"delay":0.05},
             "sensors":{"position_rate":10,"position_drift":1,"position_drift_time":5,
               "velocity_bias":0.2,"heading_drift":0.05,"neighbour_range":15,
               "neighbour_miss":0.1,
               "range":{"beams":8,"p_short":0.05,"p_max":0.05,"p_rand":0.05}}})",
        many(30, "q"),
        R"("wind":{"steady":[0.5,0.2],"gust_strength":0.5,"gust_time":2,
             "zones":[{"shape":{"type":"rect","x":0,"y":0,"w":40,"h":40},"wind":[0.3,0]}]},
           "radio_zones":[{"shape":{"type":"rect","x":0,"y":0,"w":30,"h":30},"loss":0.5}],
           "ground":{"x":0,"y":0,"range":60,"loss":0.2,"delay":0.13},
           "faults":[
             {"chance_per_s":0.3,"drone":"all","fault":"gps_dropout","duration":1},
             {"chance_per_s":0.3,"drone":"all","fault":"radio_delay","duration":1},
             {"chance_per_s":0.2,"drone":"all","fault":"motor_weak","duration":2},
             {"chance_per_s":0.2,"drone":"all","fault":"compass_drift","duration":1},
             {"chance_per_s":0.2,"drone":"all","fault":"range_dead_beam","beam":2,"duration":1},
             {"at":3,"drone":"any","fault":"drone_failure"},
             {"at":2,"drone":4,"fault":"battery_drain","duration":4}],)");
}

// Flies `steps` steps from the current state and returns everything it saw.
std::vector<uint8_t> record(aw::World& w, int steps) {
    std::vector<uint8_t> out;
    const auto add = [&out](const void* data, size_t size) {
        const uint8_t* p = static_cast<const uint8_t*>(data);
        out.insert(out.end(), p, p + size);
    };
    for (int k = 0; k < steps; ++k) {
        const int number = static_cast<int>(w.state().step_count);
        std::vector<aw_command> cmds;
        for (int i = 0; i < 30; ++i) {
            cmds.push_back(velocity(i, std::cos(0.05 * number + i), std::sin(0.05 * number)));
        }
        send(w, {{2 * number + 1, number % 30, -1, 0}});
        if (number % 17 == 0) inject(w, AW_FAULT_GPS_NOISE, number % 30, 0.5, 3);
        std::string error;
        CHECK((number % 2 ? w.step_ground(cmds.data(), 30, error)
                          : w.step(cmds.data(), 30, error)) == AW_OK);
        add(truth(w).data(), 30 * sizeof(aw_state));
        add(observe(w).data(), 30 * sizeof(aw_obs));
        add(ground(w).data(), 30 * sizeof(aw_ground_obs));
        add(w.ranges().data(), w.ranges().size() * sizeof(aw_range));
        add(w.neighbours().data(), w.neighbours().size() * sizeof(aw_neighbour));
        for (const aw_radio_msg& m : receive(w)) add(&m, sizeof(m));
        for (const aw_event& e : drain(w)) add(&e, sizeof(e));
    }
    return out;
}

void test_m4_snapshot() {
    const std::string json = everything();
    aw::World w = make_world(json, 9);
    record(w, 157);
    CHECK(!w.state().faults.empty() && !w.state().uplink.empty() &&
          !w.state().downlink.empty());
    // With something queued in every list.
    inject(w, AW_FAULT_MOTOR_WEAK, 3, 1.0, 0.5);
    send(w, {{9999, 1, -1, 0}});
    const std::vector<uint8_t> saved = w.snapshot();
    const std::vector<uint8_t> first = record(w, 200);
    const std::vector<uint8_t> end = w.snapshot();

    std::string error;
    CHECK(w.restore(saved.data(), saved.size(), error));
    CHECK(w.snapshot() == saved);
    CHECK(record(w, 200) == first);
    CHECK(w.snapshot() == end);

    aw::World other = make_world(json, 1234);  // the seed comes with the snapshot
    CHECK(other.restore(saved.data(), saved.size(), error));
    CHECK(record(other, 200) == first);

    // The same seed twice, and another seed.
    aw::World a = make_world(json, 9), b = make_world(json, 9), c = make_world(json, 10);
    const std::vector<uint8_t> one = record(a, 200);
    CHECK(record(b, 200) == one);
    CHECK(record(c, 200) != one);
}

void test_m4_api() {
    const std::string json = ground_scene(R"("range":500)");
    aw_world* w = aw_create(json.c_str(), 1, 0);
    CHECK(w != nullptr);
    if (!w) return;
    const aw_command cmd = velocity(0, 1, 0);
    CHECK(aw_step_ground(w, &cmd, 1) == AW_OK);
    aw_ground_obs g[2];
    CHECK(aw_ground_observations(w, g, 2) == 2 && g[0].age == 0.0);
    CHECK(aw_ground_observations(w, g, 1) == AW_ERR_BUFFER_TOO_SMALL);
    CHECK(aw_ranges(w, nullptr, 0) == 0);
    CHECK(aw_ranges(w, nullptr, 1) == AW_ERR_INVALID_ARG);
    const aw_fault bad{99, 0, 0, 0, 0.0, 0.0};
    CHECK(aw_inject(w, &bad) == AW_ERR_INVALID_ARG);
    CHECK(std::string(aw_last_error(w)).find("aw_inject") == 0);
    CHECK(aw_inject(w, nullptr) == AW_ERR_INVALID_ARG);
    aw_destroy(w);

    w = aw_create(range_scene(R"("max_range":5)", drone(0, "quad", 50, 50)).c_str(), 1, 0);
    CHECK(w != nullptr);
    if (!w) return;
    aw_range r[4];
    CHECK(aw_ranges(w, r, 3) == AW_ERR_BUFFER_TOO_SMALL);
    CHECK(aw_ranges(w, r, 4) == 4 && r[3].beam == 3);
    CHECK(aw_step_ground(w, nullptr, 0) == AW_ERR_INVALID_ARG);
    CHECK(std::string(aw_last_error(w)).find("ground") != std::string::npos);
    aw_destroy(w);

    CHECK(aw_ranges(nullptr, r, 4) == AW_ERR_INVALID_ARG);
    CHECK(aw_inject(nullptr, &bad) == AW_ERR_INVALID_ARG);
    CHECK(aw_step_ground(nullptr, nullptr, 0) == AW_ERR_INVALID_ARG);
}

}  // namespace

std::vector<Test> m4_tests() {
    return {
        {"m4_scenario", test_m4_scenario},
        {"wind_velocity_drone", test_wind_velocity_drone},
        {"wind_zones", test_wind_zones},
        {"wind_turn_drone", test_wind_turn_drone},
        {"gusts", test_gusts},
        {"battery", test_battery},
        {"position_rate_and_dropout", test_position_rate_and_dropout},
        {"gps_noise_fault", test_gps_noise_fault},
        {"position_drift", test_position_drift},
        {"velocity_bias_and_compass", test_velocity_bias_and_compass},
        {"range_geometry", test_range_geometry},
        {"range_readings", test_range_readings},
        {"dead_beam", test_dead_beam},
        {"fault_events", test_fault_events},
        {"fault_overlap_and_inactive", test_fault_overlap_and_inactive},
        {"drone_failure_and_motor", test_drone_failure_and_motor},
        {"radio_faults_and_jamming", test_radio_faults_and_jamming},
        {"chance_faults", test_chance_faults},
        {"any", test_any},
        {"inject", test_inject},
        {"ground_range_and_loss", test_ground_range_and_loss},
        {"ground_delay", test_ground_delay},
        {"m4_snapshot", test_m4_snapshot},
        {"m4_api", test_m4_api},
    };
}

}  // namespace aw_test
