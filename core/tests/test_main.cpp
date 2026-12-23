// AEROWEAVE C++ tests with a tiny own runner. Run: pwsh -NoProfile -File build.ps1 -Test
// The exit code is the number of failed checks.
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "aeroweave.h"
#include "json.h"
#include "rng.h"
#include "scenario.h"
#include "test.h"
#include "world.h"

namespace {

using namespace aw_test;

/* ---- Helpers ------------------------------------------------------------ */

// One drone (id 0) at (10, 10) in a 100 x 100 world, no waypoints.
const char* const kBase = R"({
  "format": 1,
  "name": "test",
  "world": { "width": 100, "height": 100 },
  "time_limit": 60,
  "drone_types": {
    "quad": { "radius": 0.5, "max_speed": 8, "max_accel": 4,
              "response_time": 0.2, "drag": 0.1 }
  },
  "drones": [ { "id": 0, "type": "quad", "x": 10, "y": 10 } ],
  "mission": { "waypoints": [] }
})";

int step_velocity(aw::World& w, double vx, double vy, int32_t id = 0) {
    const aw_command cmd{id, AW_CMD_VELOCITY, vx, vy};
    std::string error;
    return w.step(&cmd, 1, error);
}

/* ---- JSON --------------------------------------------------------------- */

void test_json_valid() {
    using aw::json::Type;
    const aw::json::Value v = aw::json::parse(
        " {\"a\": [1, -2.5, 3e2, 0.125E-1, true, false, null], \"b\": {}, \"c\": []} \r\n");
    CHECK(v.type == Type::Object);
    const aw::json::Value* a = v.find("a");
    CHECK(a && a->type == Type::Array && a->items.size() == 7);
    if (a && a->items.size() == 7) {
        CHECK(a->items[0].number == 1.0);
        CHECK(a->items[1].number == -2.5);
        CHECK(a->items[2].number == 300.0);
        CHECK(near(a->items[3].number, 0.0125));
        CHECK(a->items[4].type == Type::Bool && a->items[4].boolean);
        CHECK(a->items[5].type == Type::Bool && !a->items[5].boolean);
        CHECK(a->items[6].type == Type::Null);
    }
    CHECK(v.find("b") && v.find("b")->type == Type::Object);
    CHECK(v.find("c") && v.find("c")->items.empty());
    CHECK(v.find("missing") == nullptr);

    const aw::json::Value s =
        aw::json::parse(R"("q\" b\\ s\/ \b\f\n\r\t \u0041 \u00e9 \u20AC \ud83d\ude00")");
    CHECK(s.type == Type::String);
    CHECK(s.string ==
          "q\" b\\ s/ \b\f\n\r\t A \xC3\xA9 \xE2\x82\xAC \xF0\x9F\x98\x80");
    CHECK(aw::json::parse("\xEF\xBB\xBF 7").number == 7.0);
}

bool json_fails(const std::string& text) {
    try {
        aw::json::parse(text);
    } catch (const aw::json::Error&) {
        return true;
    }
    return false;
}

void test_json_broken() {
    const char* const broken[] = {
        "", "   ", "{", "}", "[1,]", "[1 2]", "{\"a\":1,}", "{\"a\" 1}", "{a:1}",
        "{\"a\":1,\"a\":2}", "\"open", "\"bad \\x escape\"", "\"\\u12\"", "\"\\ud800\"",
        "\"\\udc00\"", "\"\\ud800\\u0041\"", "\"raw\nnewline\"", "01", "1.", ".5", "+1",
        "-", "1e", "1e999", "NaN", "Infinity", "tru", "nul", "1 2", "{} x"};
    for (const char* text : broken) {
        if (!json_fails(text)) std::printf("  accepted: %s\n", text);
        CHECK(json_fails(text));
    }
    CHECK(json_fails(std::string(100000, '[')));  // too deep, must not crash

    try {
        aw::json::parse("{\n  \"a\": 1,\n  \"b\" 2\n}");
        CHECK(false);
    } catch (const aw::json::Error& e) {
        CHECK(std::string(e.what()) == "json: line 3, column 7: expected ':'");
    }
}

/* ---- Scenario ----------------------------------------------------------- */

void test_scenario_defaults() {
    const aw::Scenario s = aw::load_scenario(
        R"({"format":1,"name":"d","world":{"width":10,"height":20},"time_limit":2,
            "drone_types":{"t":{}},
            "drones":[{"id":5,"type":"t","x":1,"y":2},{"id":2,"type":"t","x":3,"y":4}],
            "mission":{"waypoints":[{"drone":5,"x":1,"y":1},{"drone":5,"x":2,"y":2,"radius":3}]},
            "something_new":[1,2]})");
    CHECK(s.ticks_per_step == 4);
    CHECK(s.time_limit_ticks == 400);
    CHECK(s.end_on_mission_done);
    CHECK(s.types.size() == 1);
    const aw::DroneType& t = s.types[0];
    CHECK(t.radius == 0.3 && t.max_speed == 10 && t.max_accel == 5);
    CHECK(t.response_time == 0.2 && t.drag == 0.1);
    CHECK(t.position_noise == 0.5 && t.velocity_noise == 0.1 && t.heading_noise == 0.02);
    CHECK(s.drones.size() == 2);
    CHECK(s.drones[0].id == 2 && s.drones[1].id == 5);  // sorted by id
    CHECK(s.drones[0].heading == 0.0);
    CHECK(s.drones[0].waypoints.empty());
    CHECK(s.drones[1].waypoints.size() == 2);
    CHECK(s.drones[1].waypoints[0].radius == 1.0);
    CHECK(s.drones[1].waypoints[1].radius == 3.0);
}

void test_scenario_errors() {
    const std::string base = kBase;
    aw::load_scenario(base);  // the base itself is fine

    expect_scenario_error("{", "json: line 1");
    expect_scenario_error("[]", "top level");
    expect_scenario_error("{}", "format is missing");
    expect_scenario_error(with(base, "\"format\": 1", "\"format\": 2"), "format");
    expect_scenario_error(with(base, "\"format\": 1", "\"format\": \"1\""), "format");
    expect_scenario_error(with(base, "\"test\"", "\"Bad Name\""), "name");
    expect_scenario_error(with(base, "\"width\": 100, ", ""), "world.width");
    expect_scenario_error(with(base, "\"height\": 100", "\"height\": 0"), "world.height");
    expect_scenario_error(with(base, "\"time_limit\": 60", "\"time_limit\": -1"), "time_limit");
    expect_scenario_error(with(base, "\"time_limit\": 60,", ""), "time_limit is missing");
    expect_scenario_error(with(base, "\"time_limit\"", "\"control_hz\": 30, \"time_limit\""),
                          "control_hz");
    expect_scenario_error(with(base, "\"time_limit\"", "\"control_hz\": 400, \"time_limit\""),
                          "control_hz");
    expect_scenario_error(with(base, "\"radius\": 0.5", "\"commands\": \"boat\""),
                          "drone_types.quad.commands");
    expect_scenario_error(with(base, "\"radius\": 0.5", "\"radius\": -1"),
                          "drone_types.quad.radius");
    expect_scenario_error(with(base, "\"radius\": 0.5", "\"radius\": 51"), "does not fit");
    expect_scenario_error(with(base, "\"response_time\": 0.2", "\"response_time\": 0"),
                          "response_time");
    expect_scenario_error(with(base, "\"drag\": 0.1", "\"sensors\": {\"position_noise\": -1}"),
                          "sensors.position_noise");
    expect_scenario_error(with(base, "\"type\": \"quad\"", "\"type\": \"quadx\""),
                          "drones[0].type \"quadx\" not in drone_types");
    expect_scenario_error(with(base, "\"id\": 0", "\"id\": -1"), "drones[0].id");
    expect_scenario_error(with(base, "\"id\": 0", "\"id\": 1.5"), "drones[0].id");
    expect_scenario_error(with(base, "\"x\": 10, ", ""), "drones[0].x is missing");
    expect_scenario_error(
        with(base, "\"y\": 10 } ]", "\"y\": 10 }, {\"id\":0,\"type\":\"quad\",\"x\":1,\"y\":1} ]"),
        "duplicate drone id");
    expect_scenario_error(
        with(base, "\"waypoints\": []", "\"waypoints\": [{\"drone\":3,\"x\":1,\"y\":1}]"),
        "mission.waypoints[0].drone 3 is an unknown drone id");
    expect_scenario_error(
        with(base, "\"waypoints\": []", "\"waypoints\": [{\"drone\":0,\"y\":1}]"),
        "mission.waypoints[0].x is missing");
    expect_scenario_error(
        with(base, "\"mission\"", "\"end\": {\"on_mission_done\": 1}, \"mission\""),
        "end.on_mission_done");
    expect_scenario_error(with(base, "[ { \"id\": 0, \"type\": \"quad\", \"x\": 10, \"y\": 10 } ]",
                               "[]"),
                          "drones");
}

/* ---- Random numbers ----------------------------------------------------- */

void test_rng() {
    // Published SplitMix64 outputs for state 0.
    CHECK(aw::splitmix64(0) == 0xE220A8397B1DCDAFULL);
    CHECK(aw::splitmix64(0x9E3779B97F4A7C15ULL) == 0x6E789E6AA1B965F4ULL);

    aw::Rng rng(123);
    const int n = 20000;
    double sum = 0.0;
    double squares = 0.0;
    bool in_range = true;
    for (int i = 0; i < n; ++i) {
        const double u = rng.uniform();
        in_range = in_range && u > 0.0 && u <= 1.0;
        const aw::Vec2 g = rng.gaussian_pair(aw::Maths{});
        sum += g.x + g.y;
        squares += g.x * g.x + g.y * g.y;
    }
    CHECK(in_range);
    CHECK(near(sum / (2 * n), 0.0, 0.03));
    CHECK(near(squares / (2 * n), 1.0, 0.03));
}

/* ---- Physics ------------------------------------------------------------ */

void test_time() {
    aw::World w = make_world(kBase);
    CHECK(w.time() == 0.0);
    std::string error;
    CHECK(w.step(nullptr, 0, error) == AW_OK);
    CHECK(w.state().tick == 4);
    CHECK(w.time() == 4 * aw::kDt);

    aw::World slow = make_world(with(kBase, "\"time_limit\"",
                                     "\"control_hz\": 20, \"time_limit\""));
    CHECK(slow.step(nullptr, 0, error) == AW_OK);
    CHECK(slow.state().tick == 10);
}

void test_speed_limit() {
    aw::World w = make_world(kBase);
    double top = 0.0;
    for (int i = 0; i < 250; ++i) {  // 5 s
        CHECK(step_velocity(w, 1000.0, 1000.0) == AW_OK);
        const aw_state s = truth(w)[0];
        top = std::fmax(top, std::hypot(s.vx, s.vy));
    }
    CHECK(top <= 8.0 + 1e-9);
    CHECK(top > 7.9);

    // A huge command must not turn into infinity or NaN.
    CHECK(step_velocity(w, -1.7e308, 1.7e308) == AW_OK);
    const aw_state s = truth(w)[0];
    CHECK(std::isfinite(s.x) && std::isfinite(s.vx) && std::isfinite(s.vy));
}

void test_accel_limit() {
    aw::World w = make_world(kBase);
    double before_vx = 0.0;
    double before_vy = 0.0;
    double biggest = 0.0;
    const double dt = 4 * aw::kDt;
    for (int i = 0; i < 100; ++i) {
        step_velocity(w, 6.0, 5.0);
        const aw_state s = truth(w)[0];
        const double change = std::hypot(s.vx - before_vx, s.vy - before_vy) / dt;
        biggest = std::fmax(biggest, change);
        before_vx = s.vx;
        before_vy = s.vy;
    }
    // The limit is on a; drag takes at most drag * max_speed on top when braking.
    CHECK(biggest <= 4.0 + 1e-9);
    CHECK(biggest > 3.5);

    // First tick from rest: a is exactly max_accel.
    aw::World one = make_world(with(kBase, "\"time_limit\"",
                                    "\"control_hz\": 200, \"time_limit\""));
    step_velocity(one, 8.0, 0.0);
    CHECK(near(truth(one)[0].vx, 4.0 * aw::kDt, 1e-12));
    CHECK(near(truth(one)[0].x, 10.0 + 4.0 * aw::kDt * aw::kDt, 1e-12));
}

void test_comes_to_rest() {
    aw::World w = make_world(kBase);
    for (int i = 0; i < 100; ++i) step_velocity(w, 5.0, 0.0);
    CHECK(truth(w)[0].vx > 4.0);
    for (int i = 0; i < 250; ++i) step_velocity(w, 0.0, 0.0);
    const aw_state s = truth(w)[0];
    CHECK(std::hypot(s.vx, s.vy) < 1e-6);
    const double x = s.x;
    for (int i = 0; i < 50; ++i) step_velocity(w, 0.0, 0.0);
    CHECK(near(truth(w)[0].x, x, 1e-6));
}

void test_heading() {
    aw::World w = make_world(with(kBase, "\"y\": 10 }", "\"y\": 10, \"heading\": 2.5 }"));
    std::string error;
    w.step(nullptr, 0, error);
    CHECK(truth(w)[0].heading == 2.5);  // not moving: unchanged
    for (int i = 0; i < 50; ++i) step_velocity(w, 0.0, 3.0);
    CHECK(near(truth(w)[0].heading, std::acos(-1.0) / 2.0));
}

void test_commands() {
    aw::World w = make_world(with(
        kBase, "\"y\": 10 } ]",
        "\"y\": 10 }, {\"id\": 7, \"type\": \"quad\", \"x\": 50, \"y\": 50} ]"));
    std::string error;
    CHECK(step_velocity(w, 3.0, 0.0, 7) == AW_OK);
    CHECK(truth(w)[0].vx == 0.0);  // drone 0 got nothing: still velocity (0, 0)

    // Not mentioned and AW_CMD_NONE both keep the last command.
    const aw_command none{7, AW_CMD_NONE, -9.0, -9.0};
    for (int i = 0; i < 100; ++i) CHECK(w.step(&none, 1, error) == AW_OK);
    for (int i = 0; i < 100; ++i) CHECK(w.step(nullptr, 0, error) == AW_OK);
    CHECK(near(truth(w)[1].vx, 3.0, 1e-3));

    // Every bad call is refused and changes nothing.
    const double nan = std::nan("");
    const std::vector<std::vector<aw_command>> bad = {
        {{0, AW_CMD_VELOCITY, 1, 1}, {3, AW_CMD_VELOCITY, 1, 1}},   // unknown id
        {{0, AW_CMD_VELOCITY, 1, 1}, {7, 9, 1, 1}},                 // unknown kind
        {{0, AW_CMD_VELOCITY, 1, 1}, {0, AW_CMD_NONE, 0, 0}},       // same id twice
        {{0, AW_CMD_VELOCITY, 1, 1}, {7, AW_CMD_TURN, 1, 1}},       // turn on velocity drone
        {{0, AW_CMD_VELOCITY, 1, 1}, {7, AW_CMD_VELOCITY, nan, 0}}, // not a number
        {{0, AW_CMD_NONE, 0, 0}, {7, AW_CMD_NONE, 0, 0}, {7, AW_CMD_NONE, 0, 0}},
    };
    const int64_t tick = w.state().tick;
    for (const std::vector<aw_command>& cmds : bad) {
        error.clear();
        CHECK(w.step(cmds.data(), static_cast<int>(cmds.size()), error) == AW_ERR_INVALID_ARG);
        CHECK(!error.empty());
    }
    CHECK(w.step(nullptr, 1, error) == AW_ERR_INVALID_ARG);
    CHECK(w.step(nullptr, -1, error) == AW_ERR_INVALID_ARG);
    CHECK(w.state().tick == tick);
    CHECK(w.state().cmd_a[0] == 0.0 && w.state().cmd_a[1] == 3.0);
}

void test_wall() {
    aw::World w = make_world(kBase);
    for (int i = 0; i < 500; ++i) step_velocity(w, -5.0, 0.0);  // 10 s into the left wall
    aw_state s = truth(w)[0];
    CHECK(s.x == 0.5);  // disk touches the edge
    CHECK(s.vx == 0.0);
    CHECK(s.status == AW_DRONE_ACTIVE);
    std::vector<aw_event> events = drain(w);
    CHECK(events.size() == 1);
    if (!events.empty()) {
        CHECK(events[0].type == AW_EV_COLLISION);
        CHECK(events[0].drone_id == 0 && events[0].other_id == -1);
        CHECK(events[0].value == 0.0 && events[0].time > 0.0);
    }

    // Resting against the wall is not a new touch.
    for (int i = 0; i < 100; ++i) step_velocity(w, 0.0, 0.0);
    for (int i = 0; i < 100; ++i) step_velocity(w, -5.0, 0.0);
    CHECK(drain(w).empty());

    // Leaving and coming back is.
    for (int i = 0; i < 100; ++i) step_velocity(w, 5.0, 0.0);
    CHECK(truth(w)[0].x > 1.0);
    for (int i = 0; i < 300; ++i) step_velocity(w, -5.0, 0.0);
    CHECK(count_type(drain(w), AW_EV_COLLISION) == 1);

    // The far corner: one event per edge.
    aw::World corner = make_world(kBase);
    for (int i = 0; i < 1500; ++i) step_velocity(corner, 6.0, 6.0);
    s = truth(corner)[0];
    CHECK(s.x == 99.5 && s.y == 99.5 && s.vx == 0.0 && s.vy == 0.0);
    CHECK(count_type(drain(corner), AW_EV_COLLISION) == 2);
}

void test_waypoints() {
    // Waypoint 1 lies on top of waypoint 0, so they are reached on two ticks in a row.
    aw::World w = make_world(with(
        kBase, "\"waypoints\": []",
        "\"waypoints\": [{\"drone\":0,\"x\":20,\"y\":10,\"radius\":1},"
        "{\"drone\":0,\"x\":20,\"y\":10,\"radius\":2},"
        "{\"drone\":0,\"x\":10,\"y\":30}]"));
    for (int i = 0; i < 150; ++i) step_velocity(w, 5.0, 0.0);
    std::vector<aw_event> events = drain(w);
    CHECK(events.size() == 2);
    if (events.size() == 2) {
        CHECK(events[0].type == AW_EV_GOAL_REACHED && events[0].value == 0.0);
        CHECK(events[1].type == AW_EV_GOAL_REACHED && events[1].value == 1.0);
        CHECK(events[0].drone_id == 0 && events[0].other_id == -1);
        CHECK(near(events[1].time - events[0].time, aw::kDt));
    }
    CHECK(w.state().next_waypoint[0] == 2);
    CHECK(!w.done());
}

void test_mission_done() {
    const std::string json = with(kBase, "\"waypoints\": []",
                                  "\"waypoints\": [{\"drone\":0,\"x\":14,\"y\":10}]");
    aw::World w = make_world(json);
    int steps = 0;
    while (!w.done() && steps < 1000) {
        step_velocity(w, 4.0, 0.0);
        ++steps;
    }
    CHECK(w.done());
    CHECK(w.state().end_reason == aw::kEndMissionDone);
    const std::vector<aw_event> events = drain(w);
    CHECK(events.size() == 2);
    if (events.size() == 2) {
        CHECK(events[1].type == AW_EV_END && events[1].value == 2.0);
        CHECK(events[1].drone_id == -1 && events[1].other_id == -1);
        CHECK(events[1].time == w.time());  // ticking stopped on that tick
        CHECK(events[0].time == events[1].time);
    }
    std::string error;
    CHECK(w.step(nullptr, 0, error) == AW_ERR_INVALID_ARG);
    CHECK(error.find("world is done") != std::string::npos);

    aw::World on = make_world(with(json, "\"mission\"",
                                   "\"end\": {\"on_mission_done\": false}, \"mission\""));
    for (int i = 0; i < 150; ++i) CHECK(step_velocity(on, 4.0, 0.0) == AW_OK);
    CHECK(!on.done());
}

void test_time_limit() {
    // 0.07 s = 14 ticks: ends in the middle of the 4th control step.
    aw::World w = make_world(with(kBase, "\"time_limit\": 60", "\"time_limit\": 0.07"));
    std::string error;
    for (int i = 0; i < 3; ++i) CHECK(w.step(nullptr, 0, error) == AW_OK);
    CHECK(!w.done());
    CHECK(w.step(nullptr, 0, error) == AW_OK);
    CHECK(w.done());
    CHECK(w.state().end_reason == aw::kEndTimeLimit);
    CHECK(w.state().tick == 14);
    CHECK(w.time() == 14 * aw::kDt);
    const std::vector<aw_event> events = drain(w);
    CHECK(events.size() == 1);
    if (!events.empty()) CHECK(events[0].type == AW_EV_END && events[0].value == 1.0);
}

void test_inactive_drones() {
    aw::World w = make_world(kBase);
    w.state().status[0] = AW_DRONE_CRASHED;
    CHECK(step_velocity(w, 5.0, 5.0) == AW_OK);
    const aw_state s = truth(w)[0];
    CHECK(s.x == 10.0 && s.y == 10.0 && s.status == AW_DRONE_CRASHED);
    CHECK(observe(w)[0].flags == 0);
    CHECK(w.state().end_reason == aw::kEndNoDrones);
    const std::vector<aw_event> events = drain(w);
    CHECK(events.size() == 1);
    if (!events.empty()) CHECK(events[0].type == AW_EV_END && events[0].value == 3.0);
}

/* ---- Sensors ------------------------------------------------------------ */

// All observations of a short flight.
std::vector<aw_obs> fly(const std::string& json, uint64_t seed, bool cheat) {
    aw::World w = make_world(json, seed, cheat);
    std::vector<aw_obs> log = {observe(w)[0]};
    for (int i = 0; i < 100; ++i) {
        step_velocity(w, 3.0, 2.0);
        log.push_back(observe(w)[0]);
    }
    return log;
}

bool same(const std::vector<aw_obs>& a, const std::vector<aw_obs>& b) {
    return a.size() == b.size() &&
           std::memcmp(a.data(), b.data(), a.size() * sizeof(aw_obs)) == 0;
}

void test_noise_seeds() {
    const std::vector<aw_obs> a = fly(kBase, 7, false);
    CHECK(same(a, fly(kBase, 7, false)));
    const std::vector<aw_obs> b = fly(kBase, 8, false);
    CHECK(!same(a, b));
    CHECK(a[0].x != b[0].x);
    CHECK(a[0].x != 10.0);  // step 0 is already noisy
    CHECK(a[0].battery == 1.0);
    CHECK(a[0].flags ==
          (AW_OBS_POSITION | AW_OBS_VELOCITY | AW_OBS_HEADING | AW_OBS_BATTERY));
    CHECK(a[1].x - a[0].x != 0.0);

    // Reading twice gives the same values.
    aw::World w = make_world(kBase, 7);
    step_velocity(w, 1.0, 1.0);
    CHECK(same(observe(w), observe(w)));

    // Another drone, even one with a lower id, does not change drone 5's noise.
    const std::string one = with(kBase, "\"id\": 0", "\"id\": 5");
    const std::string two = with(
        one, "\"y\": 10 } ]",
        "\"y\": 10 }, {\"id\": 1, \"type\": \"quad\", \"x\": 50, \"y\": 50} ]");
    aw::World wa = make_world(one, 7);
    aw::World wb = make_world(two, 7);
    for (int i = 0; i < 10; ++i) {
        step_velocity(wa, 1.0, 1.0, 5);
        step_velocity(wb, 1.0, 1.0, 5);
        const aw_obs oa = observe(wa)[0];
        const aw_obs ob = observe(wb)[1];
        CHECK(std::memcmp(&oa, &ob, sizeof(aw_obs)) == 0);
    }
}

void test_noise_size() {
    // Drone at rest: the readings scatter around the truth with the set std dev.
    aw::World w = make_world(kBase, 3);
    std::string error;
    const int n = 2000;
    double x2 = 0.0;
    double vx2 = 0.0;
    double h2 = 0.0;
    for (int i = 0; i < n; ++i) {
        w.step(nullptr, 0, error);
        const aw_obs o = observe(w)[0];
        x2 += (o.x - 10.0) * (o.x - 10.0);
        vx2 += o.vx * o.vx;
        h2 += o.heading * o.heading;
    }
    CHECK(near(std::sqrt(x2 / n), 0.5, 0.05));
    CHECK(near(std::sqrt(vx2 / n), 0.1, 0.01));
    CHECK(near(std::sqrt(h2 / n), 0.02, 0.002));
}

void test_cheat() {
    aw::World w = make_world(kBase, 7, true);
    for (int i = 0; i < 20; ++i) {
        const aw_obs o = observe(w)[0];
        const aw_state s = truth(w)[0];
        CHECK(o.x == s.x && o.y == s.y && o.vx == s.vx && o.vy == s.vy);
        CHECK(o.heading == s.heading && o.battery == s.battery);
        step_velocity(w, 3.0, 2.0);
    }
}

/* ---- C API -------------------------------------------------------------- */

void test_api() {
    CHECK(aw_api_version() == AW_API_VERSION);

    CHECK(aw_create("{}", 1, 0) == nullptr);
    CHECK(std::string(aw_last_error(nullptr)).find("format") != std::string::npos);
    CHECK(aw_create(nullptr, 1, 0) == nullptr);

    CHECK(aw_step(nullptr, nullptr, 0) == AW_ERR_INVALID_ARG);
    CHECK(aw_done(nullptr) == AW_ERR_INVALID_ARG);
    CHECK(aw_time(nullptr) == -1.0);
    aw_destroy(nullptr);

    aw_world* w = aw_create(kBase, 1, 1);
    CHECK(w != nullptr);
    if (!w) return;
    CHECK(std::string(aw_last_error(nullptr)).empty());
    CHECK(aw_time(w) == 0.0);
    CHECK(aw_done(w) == 0);

    aw_state state;
    aw_obs obs;
    CHECK(aw_truth(w, &state, 1) == 1);
    CHECK(state.drone_id == 0 && state.x == 10.0 && state.radius == 0.5);
    CHECK(aw_observations(w, &obs, 1) == 1);
    CHECK(aw_truth(w, &state, 0) == AW_ERR_BUFFER_TOO_SMALL);
    CHECK(aw_observations(w, &obs, 0) == AW_ERR_BUFFER_TOO_SMALL);
    CHECK(aw_truth(w, nullptr, 1) == AW_ERR_INVALID_ARG);
    CHECK(aw_observations(w, &obs, -1) == AW_ERR_INVALID_ARG);
    CHECK(aw_events(w, nullptr, 0) == 0);
    CHECK(aw_events(w, nullptr, 1) == AW_ERR_INVALID_ARG);

    const aw_command bad{4, AW_CMD_VELOCITY, 1.0, 1.0};
    CHECK(aw_step(w, &bad, 1) == AW_ERR_INVALID_ARG);
    CHECK(std::string(aw_last_error(w)).find("unknown drone id") != std::string::npos);

    // Drive into the left wall: events come out in order and only once.
    const aw_command left{0, AW_CMD_VELOCITY, -8.0, -8.0};
    for (int i = 0; i < 500; ++i) CHECK(aw_step(w, &left, 1) == AW_OK);
    aw_event events[4];
    CHECK(aw_events(w, events, 1) == 1);
    CHECK(aw_events(w, events + 1, 3) == 1);  // the second edge of the corner
    CHECK(events[0].time <= events[1].time);
    CHECK(aw_events(w, events, 4) == 0);

    CHECK(aw_snapshot(w, nullptr, 0) > 0);
    CHECK(aw_restore(w, nullptr, 0) == AW_ERR_INVALID_ARG);
    aw_destroy(w);
}

// The flight of scenarios/one-drone-waypoint.json: straight at the waypoint.
void test_fly_to_waypoint() {
    const char* const json = R"({"format":1,"name":"one-drone-waypoint",
      "world":{"width":100,"height":100},"control_hz":50,"time_limit":60,
      "drone_types":{"quad":{"commands":"velocity","radius":0.3,"max_speed":8,"max_accel":4,
        "response_time":0.2,"drag":0.1}},
      "drones":[{"id":0,"type":"quad","x":10,"y":10,"heading":0}],
      "mission":{"waypoints":[{"drone":0,"x":80,"y":70,"radius":1.5}]},
      "end":{"on_mission_done":true}})";
    aw::World w = make_world(json);
    for (int i = 0; i < 3000 && !w.done(); ++i) step_velocity(w, 8.0, 6.857);
    CHECK(w.state().end_reason == aw::kEndMissionDone);
    const aw_state s = truth(w)[0];
    CHECK(std::hypot(s.x - 80.0, s.y - 70.0) <= 1.5);
    CHECK(w.time() > 8.0 && w.time() < 15.0);
    const std::vector<aw_event> events = drain(w);
    CHECK(count_type(events, AW_EV_GOAL_REACHED) == 1);
    CHECK(count_type(events, AW_EV_COLLISION) == 0);
}

}  // namespace

// With an argument, only the tests whose name starts with it (for development).
int main(int argc, char** argv) {
    using namespace aw_test;
    std::vector<Test> tests = {
        {"json_valid", test_json_valid},
        {"json_broken", test_json_broken},
        {"scenario_defaults", test_scenario_defaults},
        {"scenario_errors", test_scenario_errors},
        {"rng", test_rng},
        {"time", test_time},
        {"speed_limit", test_speed_limit},
        {"accel_limit", test_accel_limit},
        {"comes_to_rest", test_comes_to_rest},
        {"heading", test_heading},
        {"commands", test_commands},
        {"wall", test_wall},
        {"waypoints", test_waypoints},
        {"mission_done", test_mission_done},
        {"time_limit", test_time_limit},
        {"inactive_drones", test_inactive_drones},
        {"noise_seeds", test_noise_seeds},
        {"noise_size", test_noise_size},
        {"cheat", test_cheat},
        {"api", test_api},
        {"fly_to_waypoint", test_fly_to_waypoint},
    };
    for (const Test& t : m3_tests()) tests.push_back(t);
    for (const Test& t : m4_tests()) tests.push_back(t);
    for (const Test& t : m6_tests()) tests.push_back(t);
    for (const Test& t : m7_tests()) tests.push_back(t);
    for (const Test& t : detail_tests()) tests.push_back(t);
    for (const Test& t : model2_tests()) tests.push_back(t);
    for (const Test& t : model3_tests()) tests.push_back(t);
    for (const Test& t : model4_tests()) tests.push_back(t);
    for (const Test& t : voxel_tests()) tests.push_back(t);
    for (const Test& t : unchanged_tests()) tests.push_back(t);
    for (const Test& t : tests) {
        if (argc > 1 && std::string(t.name).rfind(argv[1], 0) != 0) continue;
        g_test = t.name;
        try {
            t.run();
        } catch (const std::exception& e) {
            check(false, e.what(), __FILE__, __LINE__);
        }
    }
    std::printf("%d checks, %d failed\n", g_checks, g_failures);
    return g_failures;
}
