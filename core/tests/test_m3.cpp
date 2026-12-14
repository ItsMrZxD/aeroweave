// M3 tests: turn drones, collisions, neighbours, radio, snapshots, grid.
// Rules under test: docs/m3-spec.md sections 1 and 2.
#include <algorithm>
#include <cmath>
#include <cstring>
#include <string>
#include <vector>

#include "grid.h"
#include "rng.h"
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

// A 100 x 100 world. `types` is the inside of drone_types, `drones` the inside
// of the drones list, `extra` more top-level keys (ending with a comma).
std::string scene(const std::string& types, const std::string& drones,
                  const std::string& extra = "") {
    return "{\"format\":1,\"name\":\"m3\",\"world\":{\"width\":100,\"height\":100},"
           "\"time_limit\":600," +
           extra + "\"drone_types\":{" + types + "},\"drones\":[" + drones + "]}";
}

const char* const kQuad = R"("quad":{"radius":0.5,"max_speed":8,"max_accel":4})";

const char* const kPlane =
    R"("plane":{"commands":"turn","radius":0.5,"min_speed":2,"max_speed":6,
        "max_accel":4,"response_time":0.2,"max_turn_rate":1.0,"drag":0.5})";

int step(aw::World& w, const std::vector<aw_command>& cmds = {}) {
    std::string error;
    return w.step(cmds.data(), static_cast<int>(cmds.size()), error);
}

aw_command velocity(int id, double vx, double vy) { return {id, AW_CMD_VELOCITY, vx, vy}; }
aw_command turn(int id, double speed, double rate) { return {id, AW_CMD_TURN, speed, rate}; }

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

template <class T>
bool same_bytes(const std::vector<T>& a, const std::vector<T>& b) {
    return a.size() == b.size() &&
           (a.empty() || std::memcmp(a.data(), b.data(), a.size() * sizeof(T)) == 0);
}

bool is_event(const aw_event& e, int type, int drone_id, int other_id, double value) {
    return e.type == type && e.drone_id == drone_id && e.other_id == other_id && e.value == value;
}

/* ---- Scenario ------------------------------------------------------------ */

void test_m3_scenario() {
    const aw::Scenario d = aw::load_scenario(scene(R"("t":{})", drone(0, "t", 5, 5)));
    CHECK(d.collisions_crash && d.obstacles.empty());
    const aw::DroneType& t = d.types[0];
    CHECK(!t.turn && t.min_speed == 0.0 && t.max_turn_rate == 1.0);
    CHECK(t.neighbour_range == 0.0 && t.neighbour_noise == 0.3 && t.neighbour_miss == 0.0);
    CHECK(t.radio_range == 0.0 && t.radio_loss == 0.0 && t.radio_delay == 0.0);

    const aw::Scenario s = aw::load_scenario(scene(
        R"("t":{"commands":"turn","min_speed":1,"max_turn_rate":2,
               "sensors":{"neighbour_range":9,"neighbour_noise":0.1,"neighbour_miss":0.2},
               "radio":{"range":20,"loss":0.3,"delay":0.4}})",
        drone(0, "t", 5, 5),
        R"("collisions":"ignore","obstacles":[{"type":"rect","x":1,"y":2,"w":3,"h":4},
           {"type":"polygon","points":[[10,10],[20,10],[15,18]]}],)"));
    const aw::DroneType& u = s.types[0];
    CHECK(u.turn && u.min_speed == 1.0 && u.max_turn_rate == 2.0);
    CHECK(u.neighbour_range == 9.0 && u.neighbour_noise == 0.1 && u.neighbour_miss == 0.2);
    CHECK(u.radio_range == 20.0 && u.radio_loss == 0.3 && u.radio_delay == 0.4);
    CHECK(!s.collisions_crash && s.obstacles.size() == 2);
    CHECK(s.obstacles[0].rect && s.obstacles[0].max_x == 4.0 && s.obstacles[0].max_y == 6.0);
    CHECK(!s.obstacles[1].rect && s.obstacles[1].points.size() == 3);
    CHECK(s.obstacles[1].min_x == 10.0 && s.obstacles[1].max_y == 18.0);
}

void test_m3_scenario_errors() {
    const std::string one = drone(0, "quad", 10, 10);
    const auto type_error = [&](const std::string& keys, const char* expected) {
        expect_scenario_error(scene("\"quad\":{" + keys + "}", one), expected);
    };
    type_error(R"("commands":"boat")", "drone_types.quad.commands");
    type_error(R"("min_speed":-1)", "drone_types.quad.min_speed");
    type_error(R"("commands":"turn","min_speed":11)", "min_speed must not be greater");
    type_error(R"("max_turn_rate":-1)", "max_turn_rate");
    type_error(R"("sensors":{"neighbour_range":-1})", "sensors.neighbour_range");
    type_error(R"("sensors":{"neighbour_noise":-1})", "sensors.neighbour_noise");
    type_error(R"("sensors":{"neighbour_miss":1.5})", "sensors.neighbour_miss");
    type_error(R"("radio":3)", "drone_types.quad.radio");
    type_error(R"("radio":{"range":-1})", "radio.range");
    type_error(R"("radio":{"loss":-0.1})", "radio.loss");
    type_error(R"("radio":{"delay":-1})", "radio.delay");

    const auto top_error = [&](const std::string& extra, const char* expected) {
        expect_scenario_error(scene(kQuad, one, extra), expected);
    };
    top_error(R"("collisions":"bounce",)", "collisions");
    top_error(R"("obstacles":{},)", "obstacles");
    top_error(R"("obstacles":[{"type":"circle"}],)", "obstacles[0].type");
    top_error(R"("obstacles":[{"type":"rect","x":1,"y":1,"w":0,"h":1}],)", "obstacles[0].w");
    top_error(R"("obstacles":[{"type":"rect","x":1,"y":1,"w":1}],)", "obstacles[0].h");
    top_error(R"("obstacles":[{"type":"polygon","points":[[1,1],[2,2]]}],)",
              "obstacles[0].points must have at least 3 points");
    top_error(R"("obstacles":[{"type":"polygon","points":[[1,1],[2,2],[3]]}],)",
              "obstacles[0].points[2]");
    top_error(R"("obstacles":[{"type":"polygon","points":[[1,1],[2,2],[3,"a"]]}],)",
              "obstacles[0].points[2][1]");

    // Starting in an obstacle or on each other: an error only with collisions on.
    const std::string rect = R"("obstacles":[{"type":"rect","x":10.4,"y":5,"w":3,"h":10}],)";
    expect_scenario_error(scene(kQuad, one, rect), "starts inside obstacles[0]");
    aw::load_scenario(scene(kQuad, one, rect + "\"collisions\":\"ignore\","));
    const std::string around =
        R"("obstacles":[{"type":"polygon","points":[[0,0],[30,0],[30,30],[0,30]]}],)";
    expect_scenario_error(scene(kQuad, one, around), "starts inside obstacles[0]");
    const std::string pair = one + "," + drone(1, "quad", 10.9, 10);
    expect_scenario_error(scene(kQuad, pair), "drone 0 and drone 1 start overlapping");
    aw::load_scenario(scene(kQuad, pair, "\"collisions\":\"ignore\","));
    aw::load_scenario(scene(kQuad, one + "," + drone(1, "quad", 11, 10)));  // touching is fine
}

/* ---- Turn drones --------------------------------------------------------- */

void test_turn_start_and_commands() {
    const std::string two = drone(0, "plane", 20, 20, kPi / 2) + "," + drone(1, "quad", 60, 60);
    aw::World w = make_world(scene(std::string(kPlane) + "," + kQuad, two));
    aw_state s = truth(w)[0];
    CHECK(near(s.vx, 0.0, 1e-12) && near(s.vy, 2.0));  // already at min_speed

    // No command: straight on at min_speed, no drag.
    for (int i = 0; i < 50; ++i) CHECK(step(w) == AW_OK);
    s = truth(w)[0];
    CHECK(near(s.x, 20.0, 1e-9) && near(s.y, 22.0, 1e-9));
    CHECK(near(std::hypot(s.vx, s.vy), 2.0, 1e-12));

    // The wrong kind of command is refused for both sorts of drone.
    const int64_t tick = w.state().tick;
    CHECK(step(w, {velocity(0, 1, 1)}) == AW_ERR_INVALID_ARG);
    CHECK(step(w, {turn(1, 1, 1)}) == AW_ERR_INVALID_ARG);
    CHECK(step(w, {turn(0, std::nan(""), 0)}) == AW_ERR_INVALID_ARG);
    CHECK(w.state().tick == tick);
    CHECK(step(w, {turn(0, 3, 0), velocity(1, 1, 0)}) == AW_OK);
    CHECK(step(w, {{0, AW_CMD_NONE, 0, 0}}) == AW_OK);
    CHECK(w.state().cmd_a[0] == 3.0);
}

void test_turn_limits() {
    aw::World w = make_world(scene(kPlane, drone(0, "plane", 50, 50, 3.0)));
    const double dt = 4 * aw::kDt;
    double previous_speed = 2.0;
    double previous_heading = 3.0;
    bool rate_ok = true;
    bool accel_ok = true;
    bool wrapped = true;
    for (int i = 0; i < 400; ++i) {  // 8 s, asking for far too much of both
        step(w, {turn(0, 100.0, 50.0)});
        const aw_state s = truth(w)[0];
        const double speed = std::hypot(s.vx, s.vy);
        const double turned = std::remainder(s.heading - previous_heading, 2 * kPi);
        rate_ok = rate_ok && near(turned, 1.0 * dt, 1e-9);
        accel_ok = accel_ok && speed - previous_speed <= 4.0 * dt + 1e-9 && speed <= 6.0 + 1e-9;
        wrapped = wrapped && s.heading > -kPi - 1e-12 && s.heading <= kPi;
        previous_speed = speed;
        previous_heading = s.heading;
    }
    CHECK(rate_ok);
    CHECK(accel_ok);
    CHECK(wrapped);
    CHECK(near(previous_speed, 6.0, 1e-3));

    // Below min_speed is not possible; turning the other way is capped too.
    for (int i = 0; i < 400; ++i) step(w, {turn(0, -5.0, -50.0)});
    const double before = truth(w)[0].heading;
    step(w, {turn(0, -5.0, -50.0)});
    const aw_state s = truth(w)[0];
    CHECK(near(std::hypot(s.vx, s.vy), 2.0, 1e-3));
    CHECK(std::hypot(s.vx, s.vy) >= 2.0 - 1e-12);
    CHECK(near(std::remainder(s.heading - before, 2 * kPi), -dt, 1e-9));
}

void test_turn_circle() {
    aw::World w = make_world(scene(kPlane, drone(0, "plane", 50, 20)));
    const double speed = 5.0;
    const double rate = 0.5;
    for (int i = 0; i < 200; ++i) step(w, {turn(0, speed, 0.0)});  // get up to speed
    double min_x = 1e9, max_x = -1e9, min_y = 1e9, max_y = -1e9;
    for (int i = 0; i < 700; ++i) {  // 14 s, more than one turn (12.6 s)
        step(w, {turn(0, speed, rate)});
        const aw_state s = truth(w)[0];
        min_x = std::min(min_x, s.x);
        max_x = std::max(max_x, s.x);
        min_y = std::min(min_y, s.y);
        max_y = std::max(max_y, s.y);
    }
    CHECK(drain(w).empty());  // stayed clear of the walls
    const double radius = speed / rate;
    CHECK(near((max_x - min_x) / 2, radius, 0.01 * radius));
    CHECK(near((max_y - min_y) / 2, radius, 0.01 * radius));
}

void test_turn_wall() {
    aw::World w = make_world(scene(kPlane, drone(0, "plane", 2, 50, kPi)));
    for (int i = 0; i < 200; ++i) step(w, {turn(0, 4.0, 0.0)});
    const aw_state s = truth(w)[0];
    CHECK(s.x == 0.5 && s.status == AW_DRONE_ACTIVE);
    CHECK(near(s.vx, -4.0, 1e-3) && near(s.heading, kPi));  // speed and heading unchanged
    const std::vector<aw_event> events = drain(w);
    CHECK(events.size() == 1);
    if (!events.empty()) CHECK(is_event(events[0], AW_EV_COLLISION, 0, -1, 0.0));
}

/* ---- Collisions ---------------------------------------------------------- */

// Flies drone 0 at velocity (vx, vy) for `steps` steps and returns the events.
std::vector<aw_event> fly(aw::World& w, double vx, double vy, int steps) {
    for (int i = 0; i < steps && !w.done(); ++i) step(w, {velocity(0, vx, vy)});
    return drain(w);
}

void test_obstacle_rect() {
    const std::string rect = R"("obstacles":[{"type":"rect","x":20,"y":5,"w":4,"h":10}],)";
    aw::World w = make_world(scene(kQuad, drone(0, "quad", 10, 10), rect));
    const std::vector<aw_event> events = fly(w, 5, 0, 300);
    CHECK(events.size() == 3);
    if (events.size() == 3) {
        CHECK(is_event(events[0], AW_EV_COLLISION, 0, -1, 1.0));
        CHECK(is_event(events[1], AW_EV_DRONE_LOST, 0, -1, AW_LOST_CRASH));
        CHECK(events[0].time == events[1].time);
        CHECK(events[2].type == AW_EV_END && events[2].value == aw::kEndNoDrones);
    }
    const aw_state s = truth(w)[0];
    CHECK(s.status == AW_DRONE_CRASHED && s.vx == 0.0 && s.vy == 0.0);
    CHECK(s.x >= 19.5 - 1e-9 && s.x < 19.6);  // stopped where it first touched
    CHECK(observe(w)[0].flags == 0);

    // A corner counts by true distance: passing 0.8 m beside it is fine.
    aw::World by = make_world(scene(kQuad, drone(0, "quad", 10, 15.8), rect));
    CHECK(count_type(fly(by, 5, 0, 300), AW_EV_COLLISION) == 0);
}

void test_obstacle_polygon() {
    // A U shape, open to the left: a pocket between y = 14 and y = 18.
    const std::string u =
        R"("obstacles":[{"type":"polygon","points":
           [[20,10],[40,10],[40,22],[20,22],[20,18],[36,18],[36,14],[20,14]]}],)";
    aw::World w = make_world(scene(kQuad, drone(0, "quad", 10, 16), u));
    for (int i = 0; i < 200; ++i) step(w, {velocity(0, 5, 0)});
    CHECK(truth(w)[0].x > 22.0 && truth(w)[0].status == AW_DRONE_ACTIVE);  // in the pocket
    CHECK(drain(w).empty());
    const std::vector<aw_event> events = fly(w, 5, 0, 300);
    CHECK(events.size() == 3);
    if (!events.empty()) CHECK(is_event(events[0], AW_EV_COLLISION, 0, -1, 1.0));
    CHECK(truth(w)[0].x >= 35.5 - 1e-9 && truth(w)[0].x < 35.6);  // the back of the pocket

    // The side of the pocket.
    aw::World side = make_world(scene(kQuad, drone(0, "quad", 30, 16), u));
    CHECK(count_type(fly(side, 0, 5, 200), AW_EV_DRONE_LOST) == 1);
    CHECK(truth(side)[0].y >= 17.5 - 1e-9 && truth(side)[0].y < 17.6);
}

void test_drone_crash() {
    const std::string two = drone(3, "quad", 10, 10) + "," + drone(8, "quad", 20, 10);
    aw::World w = make_world(scene(kQuad, two));
    for (int i = 0; i < 300 && !w.done(); ++i) {
        step(w, {velocity(3, 5, 0), velocity(8, -5, 0)});
    }
    const std::vector<aw_event> events = drain(w);
    CHECK(events.size() == 5);
    if (events.size() == 5) {
        CHECK(is_event(events[0], AW_EV_COLLISION, 3, 8, 2.0));
        CHECK(is_event(events[1], AW_EV_DRONE_LOST, 3, -1, AW_LOST_CRASH));
        CHECK(is_event(events[2], AW_EV_COLLISION, 8, 3, 2.0));
        CHECK(is_event(events[3], AW_EV_DRONE_LOST, 8, -1, AW_LOST_CRASH));
        CHECK(events[4].type == AW_EV_END);
        CHECK(events[0].time == events[3].time);
    }
    const std::vector<aw_state> s = truth(w);
    CHECK(s[0].status == AW_DRONE_CRASHED && s[1].status == AW_DRONE_CRASHED);
    const double gap = s[1].x - s[0].x;
    CHECK(gap < 1.0 && gap > 0.9);

    // A third drone flies through the wreck without touching it again.
    aw::World through = make_world(scene(kQuad, two + "," + drone(9, "quad", 15, 30)));
    for (int i = 0; i < 300; ++i) step(through, {velocity(3, 5, 0), velocity(8, -5, 0)});
    drain(through);
    for (int i = 0; i < 300; ++i) step(through, {velocity(9, 0, -5)});
    CHECK(drain(through).empty());
    CHECK(truth(through)[2].status == AW_DRONE_ACTIVE && truth(through)[2].y < 8.0);
}

void test_drone_crash_three() {
    // Drones 0 and 2 close in on drone 1 from both sides and touch it on one tick.
    const std::string three = drone(0, "quad", 48, 50) + "," + drone(1, "quad", 50, 50) + "," +
                              drone(2, "quad", 52, 50);
    aw::World w = make_world(scene(kQuad, three));
    // Mirror images move by exactly the same amounts (48 and 52 round alike).
    for (int i = 0; i < 100 && !w.done(); ++i) {
        step(w, {velocity(0, 4, 0), velocity(2, -4, 0)});
    }
    const std::vector<aw_event> events = drain(w);
    CHECK(events.size() == 8);
    if (events.size() == 8) {
        CHECK(is_event(events[0], AW_EV_COLLISION, 0, 1, 2.0));
        CHECK(is_event(events[1], AW_EV_DRONE_LOST, 0, -1, AW_LOST_CRASH));
        CHECK(is_event(events[2], AW_EV_COLLISION, 1, 0, 2.0));
        CHECK(is_event(events[3], AW_EV_COLLISION, 1, 2, 2.0));
        CHECK(is_event(events[4], AW_EV_DRONE_LOST, 1, -1, AW_LOST_CRASH));
        CHECK(is_event(events[5], AW_EV_COLLISION, 2, 1, 2.0));
        CHECK(is_event(events[6], AW_EV_DRONE_LOST, 2, -1, AW_LOST_CRASH));
    }
}

void test_collisions_ignore() {
    const std::string two = drone(0, "quad", 10, 10) + "," + drone(1, "quad", 20, 10);
    const std::string extra =
        R"("collisions":"ignore","obstacles":[{"type":"rect","x":14,"y":5,"w":2,"h":10}],)";
    aw::World w = make_world(scene(kQuad, two, extra));
    for (int i = 0; i < 150; ++i) step(w, {velocity(0, 5, 0), velocity(1, -5, 0)});
    CHECK(drain(w).empty());
    const std::vector<aw_state> s = truth(w);
    CHECK(s[0].status == AW_DRONE_ACTIVE && s[1].status == AW_DRONE_ACTIVE);
    CHECK(s[0].x > 20.0 && s[1].x < 10.0);
    // The edges are still walls.
    for (int i = 0; i < 300; ++i) step(w, {velocity(1, -5, 0)});
    CHECK(truth(w)[1].x == 0.5);
    CHECK(count_type(drain(w), AW_EV_COLLISION) == 1);
}

/* ---- Neighbours ---------------------------------------------------------- */

const char* const kSeer =
    R"("seer":{"radius":0.2,"sensors":{"neighbour_range":10}},
       "blind":{"radius":0.2})";

std::string three_seers() {
    // 0-1: 6 m, 1-2: exactly 10 m, 0-2: 11.7 m. Drone 3 is next to 0 but blind.
    return drone(2, "seer", 26, 20) + "," + drone(0, "seer", 20, 26) + "," +
           drone(1, "seer", 20, 20) + "," + drone(3, "blind", 20, 29);
}

void test_neighbours() {
    const std::string json =
        scene(kSeer, with(three_seers(), drone(2, "seer", 26, 20), drone(2, "seer", 30, 20)));
    aw::World w = make_world(json, 1, true);  // cheat: exact
    const std::vector<aw_neighbour>& n = w.neighbours();  // already there at step 0
    const int pairs[][2] = {{0, 1}, {0, 3}, {1, 0}, {1, 2}, {1, 3}, {2, 1}};
    CHECK(n.size() == 6);
    if (n.size() == 6) {
        for (size_t k = 0; k < 6; ++k) {
            CHECK(n[k].observer_id == pairs[k][0] && n[k].other_id == pairs[k][1]);
        }
        CHECK(n[0].dx == 0.0 && n[0].dy == -6.0 && n[0].dvx == 0.0 && n[0].heading == 0.0);
        CHECK(n[3].dx == 10.0 && n[3].dy == 0.0);
    }

    // Moving: relative position and velocity, absolute heading.
    for (int i = 0; i < 50; ++i) step(w, {velocity(1, 0, 2)});
    const std::vector<aw_state> t = truth(w);
    bool found = false;
    for (const aw_neighbour& m : w.neighbours()) {
        if (m.observer_id != 0 || m.other_id != 1) continue;
        found = true;
        CHECK(m.dx == t[1].x - t[0].x && m.dy == t[1].y - t[0].y);
        CHECK(m.dvx == t[1].vx - t[0].vx && m.dvy == t[1].vy - t[0].vy);
        CHECK(m.heading == t[1].heading && m.heading > 1.5);
    }
    CHECK(found);

    // A crashed drone neither sees nor is seen.
    w.state().status[1] = AW_DRONE_CRASHED;
    step(w);
    for (const aw_neighbour& m : w.neighbours()) {
        CHECK(m.observer_id != 1 && m.other_id != 1);
    }
    CHECK(!w.neighbours().empty());
}

void test_neighbour_noise_and_miss() {
    const std::string two = drone(0, "seer", 20, 20) + "," + drone(1, "seer", 26, 20);
    const std::string base = scene(
        R"("seer":{"radius":0.2,"sensors":{"neighbour_range":10,"neighbour_noise":0.3,
            "velocity_noise":0.1,"heading_noise":0.02}})",
        two);

    aw::World w = make_world(base, 5);
    const int n = 2000;
    double x2 = 0, v2 = 0, h2 = 0;
    for (int i = 0; i < n; ++i) {
        step(w);
        CHECK(w.neighbours().size() == 2);
        const aw_neighbour m = w.neighbours()[0];
        x2 += (m.dx - 6.0) * (m.dx - 6.0);
        v2 += m.dvx * m.dvx;
        h2 += m.heading * m.heading;
    }
    CHECK(near(std::sqrt(x2 / n), 0.3, 0.03));
    CHECK(near(std::sqrt(v2 / n), 0.1, 0.01));
    CHECK(near(std::sqrt(h2 / n), 0.02, 0.002));

    // Same seed, same readings; another seed, other readings.
    aw::World a = make_world(base, 5);
    aw::World b = make_world(base, 5);
    aw::World c = make_world(base, 6);
    for (int i = 0; i < 20; ++i) {
        CHECK(same_bytes(a.neighbours(), b.neighbours()));
        CHECK(!same_bytes(a.neighbours(), c.neighbours()));
        step(a);
        step(b);
        step(c);
    }

    // Miss chance: never, always, about half.
    const std::string miss = "\"neighbour_range\":10,\"neighbour_miss\":";
    const auto seen = [&](const char* chance, bool cheat) {
        aw::World m = make_world(
            with(base, "\"neighbour_range\":10", miss + chance), 5, cheat);
        size_t total = 0;
        for (int i = 0; i < 1000; ++i) {
            step(m);
            total += m.neighbours().size();
        }
        return total;
    };
    CHECK(seen("0", false) == 2000);
    CHECK(seen("1", false) == 0);
    const size_t half = seen("0.5", false);
    CHECK(half > 900 && half < 1100);
    CHECK(seen("1", true) == 2000);  // cheat: no misses
}

/* ---- Radio --------------------------------------------------------------- */

std::string radios(const std::string& radio_keys, const std::string& drones,
                   const std::string& extra = "") {
    return scene("\"r\":{\"radius\":0.2,\"radio\":{" + radio_keys +
                     "}},\"mute\":{\"radius\":0.2}",
                 drones, extra);
}

// 0 at the origin of a line; 1 and 2 within 10 m (2 exactly), 3 out of range, 4 mute.
std::string line_of_radios() {
    return drone(0, "r", 10, 50) + "," + drone(2, "r", 20, 50) + "," + drone(1, "r", 15, 50) +
           "," + drone(3, "r", 20.5, 50) + "," + drone(4, "mute", 12, 50);
}

bool is_msg(const aw_radio_msg& m, int id, int from, int to) {
    return m.msg_id == id && m.from_id == from && m.to_id == to;
}

void test_radio_range() {
    aw::World w = make_world(radios("\"range\":10", line_of_radios()));
    CHECK(send(w, {{7, 0, -1, 0}}) == AW_OK);
    CHECK(receive(w).empty());  // leaves at the next step
    step(w);
    std::vector<aw_radio_msg> got = receive(w);
    CHECK(got.size() == 3);  // 1, 2 and the mute drone 4 (it can still hear)
    if (got.size() == 3) {
        CHECK(is_msg(got[0], 7, 0, 1) && is_msg(got[1], 7, 0, 2) && is_msg(got[2], 7, 0, 4));
    }
    CHECK(receive(w).empty());  // removed on read
    step(w);
    CHECK(receive(w).empty());  // sent once

    // Order: delivery time, then message id, then receiver.
    CHECK(send(w, {{9, 1, -1, 0}, {8, 3, -1, 0}}) == AW_OK);
    step(w);
    got = receive(w);
    CHECK(got.size() == 7);
    if (got.size() == 7) {
        CHECK(is_msg(got[0], 8, 3, 1) && is_msg(got[1], 8, 3, 2) && is_msg(got[2], 8, 3, 4));
        CHECK(is_msg(got[3], 9, 1, 0) && is_msg(got[6], 9, 1, 4));
    }

    // Unicast: only the named drone, and only if it is in range.
    CHECK(send(w, {{10, 0, 2, 0}, {11, 0, 3, 0}, {12, 0, 0, 0}}) == AW_OK);
    step(w);
    got = receive(w);
    CHECK(got.size() == 1);
    if (got.size() == 1) CHECK(is_msg(got[0], 10, 0, 2));

    // Read in parts.
    send(w, {{13, 0, -1, 0}});
    step(w);
    aw_radio_msg part[2];
    CHECK(w.received(part, 2) == 2 && w.received(part, 2) == 1 && w.received(part, 2) == 0);
}

void test_radio_errors() {
    aw::World w = make_world(radios("\"range\":10", line_of_radios()));
    const std::vector<std::vector<aw_radio_msg>> bad = {
        {{1, 0, -1, 0}, {2, 99, -1, 0}},  // unknown sender
        {{1, 0, -1, 0}, {2, 4, -1, 0}},   // no radio
        {{1, 0, -1, 0}, {2, 0, 99, 0}},   // unknown receiver
        {{1, 0, -1, 0}, {2, 0, -2, 0}},
    };
    for (const auto& list : bad) {
        std::string error;
        CHECK(w.send(list.data(), static_cast<int>(list.size()), error) == AW_ERR_INVALID_ARG);
        CHECK(!error.empty());
    }
    std::string error;
    CHECK(w.send(nullptr, 1, error) == AW_ERR_INVALID_ARG);
    CHECK(w.send(nullptr, -1, error) == AW_ERR_INVALID_ARG);
    CHECK(w.send(nullptr, 0, error) == AW_OK);
    CHECK(w.state().outbox.empty());
    step(w);
    CHECK(receive(w).empty());  // nothing of a refused list was queued

    w.state().status[0] = AW_DRONE_CRASHED;
    CHECK(send(w, {{3, 0, -1, 0}}) == AW_ERR_INVALID_ARG);  // sender not active

    // A refused step keeps the queue; a sender lost before the step loses its messages.
    CHECK(send(w, {{4, 1, -1, 0}}) == AW_OK);
    CHECK(step(w, {velocity(99, 0, 0)}) == AW_ERR_INVALID_ARG);
    CHECK(w.state().outbox.size() == 1);
    w.state().status[1] = AW_DRONE_CRASHED;  // drone 1 (index 1)
    step(w);
    CHECK(receive(w).empty() && w.state().outbox.empty());
}

void test_radio_loss() {
    const std::string two = drone(0, "r", 10, 50) + "," + drone(1, "r", 15, 50);
    const auto count = [&](const std::string& keys, uint64_t seed) {
        aw::World w = make_world(radios(keys, two), seed);
        std::vector<int> got;
        for (int i = 0; i < 1000; ++i) {
            send(w, {{i, 0, -1, 0}});
            step(w);
            for (const aw_radio_msg& m : receive(w)) got.push_back(m.msg_id);
        }
        return got;
    };
    CHECK(count("\"range\":10,\"loss\":0", 1).size() == 1000);
    CHECK(count("\"range\":10,\"loss\":1", 1).empty());
    const std::vector<int> some = count("\"range\":10,\"loss\":0.3", 1);
    CHECK(some.size() > 640 && some.size() < 760);
    CHECK(some == count("\"range\":10,\"loss\":0.3", 1));
    CHECK(some != count("\"range\":10,\"loss\":0.3", 2));
}

// The step (1 = the first one after sending) on which one broadcast arrives.
int arrival_step(const std::string& delay, int64_t* due) {
    const std::string two = drone(0, "r", 10, 50) + "," + drone(1, "r", 15, 50);
    aw::World w = make_world(radios("\"range\":10,\"delay\":" + delay, two));
    step(w);  // send at t = 0.02 s (tick 4)
    send(w, {{1, 0, -1, 0}});
    for (int i = 1; i <= 100; ++i) {
        step(w);
        if (due && i == 1 && !w.state().in_flight.empty()) *due = w.state().in_flight[0].due;
        if (!receive(w).empty()) return i;
    }
    return -1;
}

void test_radio_delay() {
    CHECK(arrival_step("0", nullptr) == 1);
    CHECK(arrival_step("0.02", nullptr) == 1);   // exactly the last tick of step 1
    CHECK(arrival_step("0.0201", nullptr) == 2);
    int64_t due = 0;
    CHECK(arrival_step("0.1", &due) == 5);       // no rounding slip: tick 4 + 20
    CHECK(due == 24);
    due = 0;
    CHECK(arrival_step("0.101", &due) == 6);     // first tick at or after the time
    CHECK(due == 25);

    // Range is checked when sent; the receiver must still be active on arrival.
    const std::string two = drone(0, "r", 10, 50) + "," + drone(1, "r", 19, 50);
    aw::World away = make_world(radios("\"range\":10,\"delay\":1", two));
    send(away, {{1, 0, -1, 0}});
    for (int i = 0; i < 100; ++i) step(away, {velocity(1, 8, 0)});
    CHECK(truth(away)[1].x > 21.0);
    CHECK(receive(away).size() == 1);

    aw::World lost = make_world(radios("\"range\":10,\"delay\":1", two));
    send(lost, {{1, 0, -1, 0}});
    step(lost);
    lost.state().status[1] = AW_DRONE_CRASHED;
    for (int i = 0; i < 60; ++i) step(lost);
    CHECK(receive(lost).empty() && lost.state().in_flight.empty());

    // A receiver already crashed when the message leaves gets nothing either.
    aw::World gone = make_world(radios("\"range\":10", two));
    send(gone, {{1, 0, -1, 0}});
    gone.state().status[1] = AW_DRONE_CRASHED;
    step(gone);
    CHECK(receive(gone).empty());

    // Messages from different steps arrive in delivery time order.
    aw::World order = make_world(radios("\"range\":10,\"delay\":0.1", two));
    send(order, {{5, 0, -1, 0}});
    step(order);
    send(order, {{2, 0, -1, 0}});
    for (int i = 0; i < 10; ++i) step(order);
    const std::vector<aw_radio_msg> got = receive(order);
    CHECK(got.size() == 2);
    if (got.size() == 2) CHECK(got[0].msg_id == 5 && got[1].msg_id == 2);
}

/* ---- Snapshot and restore ------------------------------------------------ */

// A busy scene: noise, misses, lossy delayed radio, both drone kinds, crashes.
std::string busy_scene() {
    std::string types =
        R"("q":{"radius":0.5,"sensors":{"neighbour_range":15,"neighbour_miss":0.2},
               "radio":{"range":30,"loss":0.3,"delay":0.15}},
           "p":{"commands":"turn","radius":0.5,"min_speed":3,"max_speed":6,
               "sensors":{"neighbour_range":20},"radio":{"range":40,"delay":0.05}})";
    std::string drones;
    for (int i = 0; i < 12; ++i) {
        if (i) drones += ",";
        drones += drone(i, i % 3 == 0 ? "p" : "q", 30 + 8 * (i % 4), 30 + 8 * (i / 4), i);
    }
    return scene(types, drones,
                 R"("obstacles":[{"type":"rect","x":70,"y":30,"w":5,"h":30}],)");
}

// Runs `steps` steps from the world's current state and returns everything the
// run lets us see, as bytes.
std::string record(aw::World& w, int steps) {
    std::string log;
    const auto add = [&log](const auto& list) {
        const size_t size = list.size() * sizeof(list[0]);
        log += std::to_string(list.size()) + ":";
        if (size) log.append(reinterpret_cast<const char*>(list.data()), size);
    };
    for (int k = 0; k < steps && !w.done(); ++k) {
        const int64_t now = w.state().tick / 4;  // commands depend on the time only
        std::vector<aw_command> cmds;
        std::vector<aw_radio_msg> msgs;
        for (int i = 0; i < 12; ++i) {
            if (w.state().status[static_cast<size_t>(i)] != AW_DRONE_ACTIVE) continue;
            const double a = 0.01 * static_cast<double>(now) + i;
            cmds.push_back(i % 3 == 0 ? turn(i, 4, std::sin(a))
                                      : velocity(i, 5 * std::cos(a), 5 * std::sin(a)));
            if ((now + i) % 5 == 0) {
                msgs.push_back({static_cast<int32_t>(now * 100 + i), i, -1, 0});
            }
        }
        CHECK(send(w, msgs) == AW_OK);
        CHECK(step(w, cmds) == AW_OK);
        add(truth(w));
        add(observe(w));
        add(w.neighbours());
        add(drain(w));
        add(receive(w));
    }
    return log;
}

void test_snapshot() {
    const std::string json = busy_scene();
    aw::World w = make_world(json, 11);
    record(w, 120);
    // Leave something in every queue.
    int flying = 0;  // the first drone still in the air
    while (flying < 11 && w.state().status[static_cast<size_t>(flying)] != AW_DRONE_ACTIVE) {
        ++flying;
    }
    CHECK(send(w, {{1, flying, -1, 0}}) == AW_OK);
    step(w);
    CHECK(send(w, {{2, flying, -1, 0}}) == AW_OK);
    CHECK(!w.state().outbox.empty() && !w.state().in_flight.empty());

    const std::vector<uint8_t> snap = w.snapshot();
    CHECK(snap == w.snapshot());
    const std::string first = record(w, 600);
    CHECK(first.size() > 1000);

    std::string error;
    CHECK(w.restore(snap.data(), snap.size(), error));
    CHECK(w.snapshot() == snap);
    CHECK(record(w, 600) == first);

    // Into another world of the same scenario, even one with another seed.
    aw::World other = make_world(json, 999);
    CHECK(other.restore(snap.data(), snap.size(), error));
    CHECK(record(other, 600) == first);

    // The run really had crashes and deliveries to repeat.
    int crashed = 0;
    for (const aw_state& s : truth(w)) crashed += s.status == AW_DRONE_CRASHED;
    CHECK(crashed > 0);

    // A finished world can be taken back.
    aw::World ended = make_world(with(json, "\"time_limit\":600", "\"time_limit\":1"), 11);
    const std::vector<uint8_t> start = ended.snapshot();
    record(ended, 100);
    CHECK(ended.done());
    CHECK(ended.restore(start.data(), start.size(), error));
    CHECK(!ended.done() && ended.time() == 0.0);
}

void test_snapshot_refused() {
    const std::string json = busy_scene();
    aw::World w = make_world(json, 11);
    record(w, 20);
    const std::vector<uint8_t> snap = w.snapshot();
    record(w, 5);
    const std::vector<uint8_t> now = w.snapshot();

    const auto refused = [](aw::World& target, const std::vector<uint8_t>& bytes) {
        const std::vector<uint8_t> before = target.snapshot();
        std::string error;
        const bool ok = target.restore(bytes.data(), bytes.size(), error);
        return !ok && !error.empty() && target.snapshot() == before;
    };
    aw::World other = make_world(with(json, "\"width\":100", "\"width\":101"), 11);
    CHECK(refused(other, snap));
    aw::World cheat = make_world(json, 11, true);
    CHECK(refused(cheat, snap));

    CHECK(refused(w, {}));
    CHECK(refused(w, std::vector<uint8_t>(snap.begin(), snap.end() - 1)));
    CHECK(refused(w, std::vector<uint8_t>(snap.begin(), snap.begin() + 20)));
    std::vector<uint8_t> longer = snap;
    longer.push_back(0);
    CHECK(refused(w, longer));
    std::vector<uint8_t> flipped = snap;
    flipped[flipped.size() / 2] ^= 1;
    CHECK(refused(w, flipped));
    CHECK(w.snapshot() == now);
}

/* ---- Grid ---------------------------------------------------------------- */

void test_grid_queries() {
    aw::Rng rng(42);
    const size_t n = 200;
    std::vector<double> x(n), y(n);
    std::vector<int32_t> status(n, 0);
    for (size_t i = 0; i < n; ++i) {
        // Some points lie outside the 100 x 60 world.
        x[i] = rng.uniform() * 120.0 - 10.0;
        y[i] = rng.uniform() * 80.0 - 10.0;
        if (i % 9 == 0) status[i] = 1;  // left out
    }
    aw::Grid grid;
    bool all_ok = true;
    for (const double min_cell : {0.01, 1.0, 7.0, 30.0, 500.0}) {
        grid.build(100.0, 60.0, min_cell, x, y, status, 0);
        for (const double radius : {0.0, 0.5, 5.0, 25.0, 1000.0}) {
            for (size_t i = 0; i < n; ++i) {
                std::vector<size_t> found;
                grid.visit(x[i], y[i], radius, [&](size_t j) {
                    if (std::hypot(x[j] - x[i], y[j] - y[i]) <= radius) found.push_back(j);
                });
                std::sort(found.begin(), found.end());
                std::vector<size_t> brute;
                for (size_t j = 0; j < n; ++j) {
                    if (status[j] == 0 && std::hypot(x[j] - x[i], y[j] - y[i]) <= radius) {
                        brute.push_back(j);
                    }
                }
                all_ok = all_ok && found == brute;  // no misses, no doubles
            }
        }
    }
    CHECK(all_ok);
}

// 200 drones flying every which way: collisions, neighbours and radio must be
// exactly what checking every pair gives.
void test_grid_world() {
    aw::Rng rng(7);
    const int n = 200;
    std::string drones;
    for (int i = 0; i < n; ++i) {
        const double x = 2.0 + 4.9 * (i % 20) + rng.uniform();
        const double y = 2.0 + 9.5 * (i / 20) + rng.uniform();
        if (i) drones += ",";
        drones += drone(i, i % 2 ? "big" : "small", x, y);
    }
    const std::string json = scene(
        R"("small":{"radius":0.3,"sensors":{"neighbour_range":7},"radio":{"range":12}},
           "big":{"radius":0.8,"sensors":{"neighbour_range":23},"radio":{"range":4}})",
        drones, "\"control_hz\":200,");  // one tick per step
    aw::World w = make_world(json, 3, true);

    std::vector<aw_command> cmds;
    for (int i = 0; i < n; ++i) {
        cmds.push_back(velocity(i, 12 * rng.uniform() - 6, 12 * rng.uniform() - 6));
    }
    bool crashes_ok = true;
    bool neighbours_ok = true;
    bool radio_ok = true;
    int crashes = 0;
    for (int k = 0; k < 400 && !w.done(); ++k) {
        const std::vector<aw_state> before = truth(w);
        std::vector<aw_radio_msg> msgs;
        const int from = k % n;
        if (before[from].status == AW_DRONE_ACTIVE) msgs.push_back({k, from, -1, 0});
        send(w, msgs);
        step(w, cmds);
        const std::vector<aw_state> s = truth(w);

        // Collisions: every overlapping pair of drones that flew this tick.
        std::vector<int> expected, got;
        for (int i = 0; i < n; ++i) {
            for (int j = 0; j < n; ++j) {
                if (i == j || before[i].status != AW_DRONE_ACTIVE ||
                    before[j].status != AW_DRONE_ACTIVE) {
                    continue;
                }
                if (std::hypot(s[j].x - s[i].x, s[j].y - s[i].y) < s[i].radius + s[j].radius) {
                    expected.push_back(i * n + j);
                }
            }
        }
        for (const aw_event& e : drain(w)) {
            if (e.type == AW_EV_COLLISION && e.value == 2.0) {
                got.push_back(e.drone_id * n + e.other_id);
            }
        }
        crashes += static_cast<int>(got.size());
        crashes_ok = crashes_ok && got == expected;

        // Neighbours.
        expected.clear();
        got.clear();
        for (int i = 0; i < n; ++i) {
            const double range = i % 2 ? 23.0 : 7.0;
            for (int j = 0; j < n; ++j) {
                if (i != j && s[i].status == AW_DRONE_ACTIVE && s[j].status == AW_DRONE_ACTIVE &&
                    std::hypot(s[j].x - s[i].x, s[j].y - s[i].y) <= range) {
                    expected.push_back(i * n + j);
                }
            }
        }
        for (const aw_neighbour& m : w.neighbours()) {
            got.push_back(m.observer_id * n + m.other_id);
        }
        neighbours_ok = neighbours_ok && got == expected;

        // Radio: range at the positions before the step, receivers still flying.
        expected.clear();
        got.clear();
        if (!msgs.empty()) {
            const double range = from % 2 ? 4.0 : 12.0;
            for (int j = 0; j < n; ++j) {
                if (j != from && before[j].status == AW_DRONE_ACTIVE &&
                    s[j].status == AW_DRONE_ACTIVE &&
                    std::hypot(before[j].x - before[from].x, before[j].y - before[from].y) <=
                        range) {
                    expected.push_back(j);
                }
            }
        }
        for (const aw_radio_msg& m : receive(w)) got.push_back(m.to_id);
        radio_ok = radio_ok && got == expected;
    }
    CHECK(crashes_ok);
    CHECK(neighbours_ok);
    CHECK(radio_ok);
    CHECK(crashes > 20);  // the scene did put the grid to work
}

/* ---- C API --------------------------------------------------------------- */

void test_m3_api() {
    const std::string two = drone(0, "r", 10, 50) + "," + drone(1, "r", 15, 50);
    const std::string json =
        scene(R"("r":{"radio":{"range":10},"sensors":{"neighbour_range":10}})", two);
    aw_world* w = aw_create(json.c_str(), 1, 0);
    CHECK(w != nullptr);
    if (!w) return;

    aw_neighbour n[4];
    CHECK(aw_neighbours(w, n, 4) == 2);
    CHECK(n[0].observer_id == 0 && n[0].other_id == 1 && n[1].observer_id == 1);
    CHECK(aw_neighbours(w, n, 1) == AW_ERR_BUFFER_TOO_SMALL);
    CHECK(aw_neighbours(w, nullptr, 0) == AW_ERR_BUFFER_TOO_SMALL);
    CHECK(std::string(aw_last_error(w)).find("need 2") != std::string::npos);
    CHECK(aw_neighbours(w, nullptr, 2) == AW_ERR_INVALID_ARG);
    CHECK(aw_neighbours(w, n, -1) == AW_ERR_INVALID_ARG);
    CHECK(aw_neighbours(nullptr, n, 4) == AW_ERR_INVALID_ARG);

    const aw_radio_msg msg{5, 0, -1, 0};
    const aw_radio_msg bad{6, 9, -1, 0};
    aw_radio_msg got[4];
    CHECK(aw_send(w, &bad, 1) == AW_ERR_INVALID_ARG);
    CHECK(std::string(aw_last_error(w)).find("unknown sender") != std::string::npos);
    CHECK(aw_send(w, nullptr, 0) == AW_OK);
    CHECK(aw_send(w, &msg, 1) == AW_OK);
    CHECK(aw_send(nullptr, &msg, 1) == AW_ERR_INVALID_ARG);
    CHECK(aw_received(w, got, 4) == 0);
    CHECK(aw_step(w, nullptr, 0) == AW_OK);
    CHECK(aw_received(w, nullptr, 1) == AW_ERR_INVALID_ARG);
    CHECK(aw_received(w, got, -1) == AW_ERR_INVALID_ARG);
    CHECK(aw_received(w, nullptr, 0) == 0);
    CHECK(aw_received(w, got, 4) == 1);
    CHECK(got[0].msg_id == 5 && got[0].from_id == 0 && got[0].to_id == 1);

    const int size = aw_snapshot(w, nullptr, 0);
    CHECK(size > 0);
    std::vector<uint8_t> buf(static_cast<size_t>(size > 0 ? size : 1));
    CHECK(aw_snapshot(w, buf.data(), size - 1) == AW_ERR_BUFFER_TOO_SMALL);
    CHECK(aw_snapshot(w, buf.data(), -1) == AW_ERR_INVALID_ARG);
    CHECK(aw_snapshot(w, buf.data(), size) == size);
    CHECK(aw_snapshot(nullptr, nullptr, 0) == AW_ERR_INVALID_ARG);

    CHECK(aw_step(w, nullptr, 0) == AW_OK);
    CHECK(aw_restore(w, buf.data(), size) == AW_OK);
    CHECK(aw_time(w) == 4 * aw::kDt);
    CHECK(aw_restore(w, nullptr, size) == AW_ERR_INVALID_ARG);
    CHECK(aw_restore(w, buf.data(), -1) == AW_ERR_INVALID_ARG);
    CHECK(aw_restore(w, buf.data(), size - 1) == AW_ERR_INVALID_ARG);

    aw_world* other = aw_create(with(json, "\"m3\"", "\"m4\"").c_str(), 1, 0);
    CHECK(other != nullptr);
    CHECK(aw_restore(other, buf.data(), size) == AW_ERR_INVALID_ARG);
    CHECK(std::string(aw_last_error(other)).find("different scenario") != std::string::npos);
    aw_destroy(other);
    aw_destroy(w);
}

}  // namespace

std::vector<Test> m3_tests() {
    return {
        {"m3_scenario", test_m3_scenario},
        {"m3_scenario_errors", test_m3_scenario_errors},
        {"turn_start_and_commands", test_turn_start_and_commands},
        {"turn_limits", test_turn_limits},
        {"turn_circle", test_turn_circle},
        {"turn_wall", test_turn_wall},
        {"obstacle_rect", test_obstacle_rect},
        {"obstacle_polygon", test_obstacle_polygon},
        {"drone_crash", test_drone_crash},
        {"drone_crash_three", test_drone_crash_three},
        {"collisions_ignore", test_collisions_ignore},
        {"neighbours", test_neighbours},
        {"neighbour_noise_and_miss", test_neighbour_noise_and_miss},
        {"radio_range", test_radio_range},
        {"radio_errors", test_radio_errors},
        {"radio_loss", test_radio_loss},
        {"radio_delay", test_radio_delay},
        {"snapshot", test_snapshot},
        {"snapshot_refused", test_snapshot_refused},
        {"grid_queries", test_grid_queries},
        {"grid_world", test_grid_world},
        {"m3_api", test_m3_api},
    };
}

}  // namespace aw_test
