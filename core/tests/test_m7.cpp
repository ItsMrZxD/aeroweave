// M7 tests: overrides. Rules under test: docs/m7-spec.md section 1.
#include <algorithm>
#include <cmath>
#include <cstring>
#include <string>
#include <vector>

#include "test.h"

namespace aw_test {
namespace {

std::string num(double v) {
    char text[40];
    std::snprintf(text, sizeof(text), "%.17g", v);
    return text;
}

std::string drone(int id, const char* type, double x, double y) {
    return "{\"id\":" + std::to_string(id) + ",\"type\":\"" + type + "\",\"x\":" + num(x) +
           ",\"y\":" + num(y) + "}";
}

// A 100 x 100 world, 50 Hz control, no collisions. `extra`: more top-level keys,
// ending with a comma.
std::string scene(const std::string& types, const std::string& drones,
                  const std::string& extra = "") {
    return "{\"format\":1,\"name\":\"m7\",\"world\":{\"width\":100,\"height\":100},"
           "\"time_limit\":100000,\"collisions\":\"ignore\"," +
           extra + "\"drone_types\":{" + types + "},\"drones\":[" + drones + "]}";
}

std::string quad(const std::string& sensors = "", const std::string& more = "") {
    return "\"quad\":{\"radius\":0.5,\"max_speed\":8,\"max_accel\":4," + more +
           "\"sensors\":{" + sensors + "}}";
}

// Drones 0, 1, 2 within 10 m of each other, drone 3 a little further.
std::string four() {
    return drone(0, "quad", 20, 20) + "," + drone(1, "quad", 26, 20) + "," +
           drone(2, "quad", 20, 27) + "," + drone(3, "quad", 32, 26);
}

void step(aw::World& w, const std::vector<aw_command>& cmds = {}) {
    std::string error;
    CHECK(w.step(cmds.data(), static_cast<int>(cmds.size()), error) == AW_OK);
}

void step_ground(aw::World& w, const std::vector<aw_command>& cmds = {}) {
    std::string error;
    CHECK(w.step_ground(cmds.data(), static_cast<int>(cmds.size()), error) == AW_OK);
}

void override_(aw::World& w, int kind, int id = -1, bool on = true) {
    std::string error;
    CHECK(w.set_override(kind, id, on, error) == AW_OK);
}

void inject(aw::World& w, int kind, int id, double strength = 0.0, double duration = 0.0) {
    const aw_fault f{kind, id, 0, 0, duration, strength};
    std::string error;
    CHECK(w.inject(&f, error) == AW_OK);
}

void send(aw::World& w, const std::vector<aw_radio_msg>& msgs) {
    std::string error;
    CHECK(w.send(msgs.data(), static_cast<int>(msgs.size()), error) == AW_OK);
}

std::vector<aw_radio_outcome> outcomes(aw::World& w) {
    std::vector<aw_radio_outcome> all;
    aw_radio_outcome o;
    while (w.radio_outcomes(&o, 1) == 1) all.push_back(o);
    return all;
}

template <class T>
bool same_bytes(const std::vector<T>& a, const std::vector<T>& b) {
    return a.size() == b.size() &&
           (a.empty() || std::memcmp(a.data(), b.data(), a.size() * sizeof(T)) == 0);
}

// Every random stream of both worlds is at the same place.
bool same_streams(const aw::World& a, const aw::World& b) {
    const aw::WorldState& s = a.state();
    const aw::WorldState& t = b.state();
    return same_bytes(s.rng_position, t.rng_position) &&
           same_bytes(s.rng_velocity, t.rng_velocity) &&
           same_bytes(s.rng_heading, t.rng_heading) &&
           same_bytes(s.rng_neighbour, t.rng_neighbour) &&
           same_bytes(s.rng_radio, t.rng_radio) && same_bytes(s.rng_gust, t.rng_gust) &&
           same_bytes(s.rng_drift, t.rng_drift) && same_bytes(s.rng_range, t.rng_range) &&
           same_bytes(s.rng_ground, t.rng_ground) &&
           std::memcmp(&s.rng_faults, &t.rng_faults, sizeof(s.rng_faults)) == 0;
}

std::vector<aw_neighbour> seen_by(const aw::World& w, int id) {
    std::vector<aw_neighbour> out;
    for (const aw_neighbour& n : w.neighbours()) {
        if (n.observer_id == id) out.push_back(n);
    }
    return out;
}

std::vector<aw_range> beams_of(const aw::World& w, int id) {
    std::vector<aw_range> out;
    for (const aw_range& r : w.ranges()) {
        if (r.drone_id == id) out.push_back(r);
    }
    return out;
}

bool same_obs(const aw_obs& a, const aw_obs& b) { return std::memcmp(&a, &b, sizeof(a)) == 0; }

/* ---- Sensors ------------------------------------------------------------- */

void test_perfect_neighbours() {
    const std::string json = scene(
        quad(R"("neighbour_range":30,"neighbour_noise":0.5,"neighbour_miss":0.6)"), four());
    aw::World w = make_world(json, 3), twin = make_world(json, 3);
    override_(w, AW_OVR_PERFECT_NEIGHBOURS, 0);
    CHECK(same_bytes(w.neighbours(), twin.neighbours()));  // from the next step

    int missed = 0;
    bool exact = true, others = true;
    for (int k = 0; k < 100; ++k) {
        const std::vector<aw_command> cmds{{0, AW_CMD_VELOCITY, 0.5, 0.2},
                                           {1, AW_CMD_VELOCITY, -0.3, 0.1}};
        step(w, cmds);
        step(twin, cmds);
        const std::vector<aw_state> s = truth(w);
        const std::vector<aw_neighbour> mine = seen_by(w, 0);
        exact = exact && mine.size() == 3;
        for (const aw_neighbour& n : mine) {
            const aw_state& o = s[static_cast<size_t>(n.other_id)];
            exact = exact && n.dx == o.x - s[0].x && n.dy == o.y - s[0].y &&
                    n.dvx == o.vx - s[0].vx && n.dvy == o.vy - s[0].vy &&
                    n.heading == o.heading;
        }
        missed += 3 - static_cast<int>(seen_by(twin, 0).size());
        for (int id = 1; id < 4; ++id) others = others && same_bytes(seen_by(w, id), seen_by(twin, id));
        others = others && same_streams(w, twin);
    }
    CHECK(exact);
    CHECK(others);
    CHECK(missed > 100);  // it did have something to repair

    override_(w, AW_OVR_PERFECT_NEIGHBOURS, 0, false);
    step(w);
    step(twin);
    CHECK(same_bytes(w.neighbours(), twin.neighbours()));  // it goes on as normal

    // Range still limits what there is to see.
    aw::World far = make_world(
        scene(quad(R"("neighbour_range":7,"neighbour_miss":1)"), four()));
    override_(far, AW_OVR_PERFECT_NEIGHBOURS);
    step(far);
    CHECK(seen_by(far, 0).size() == 2 && seen_by(far, 3).empty());
}

void test_perfect_position() {
    const std::string sensors =
        R"("position_noise":1,"position_drift":2,"position_drift_time":5,"position_rate":10)";
    const std::string json = scene(
        quad(sensors), four(),
        R"("faults":[{"at":0.2,"drone":0,"fault":"gps_dropout","duration":1},
                     {"at":0,"drone":0,"fault":"gps_noise","strength":3}],)");
    aw::World w = make_world(json, 2), twin = make_world(json, 2);
    override_(w, AW_OVR_PERFECT_POSITION, 0);
    bool exact = true, others = true;
    for (int k = 0; k < 100; ++k) {
        const std::vector<aw_command> cmds{{0, AW_CMD_VELOCITY, 1.0, 0.5}};
        step(w, cmds);
        step(twin, cmds);
        const aw_obs o = observe(w)[0];
        const aw_state s = truth(w)[0];
        exact = exact && (o.flags & AW_OBS_POSITION) && o.x == s.x && o.y == s.y;
        // Velocity and heading are not touched.
        const aw_obs t = observe(twin)[0];
        others = others && o.vx == t.vx && o.vy == t.vy && o.heading == t.heading;
        for (size_t i = 1; i < 4; ++i) others = others && same_obs(observe(w)[i], observe(twin)[i]);
        others = others && same_streams(w, twin) &&
                 same_bytes(w.state().drift_x, twin.state().drift_x) &&
                 same_bytes(w.state().drift_y, twin.state().drift_y);
    }
    CHECK(exact);
    CHECK(others);

    override_(w, AW_OVR_PERFECT_POSITION, 0, false);
    int fresh = 0;
    bool normal = true;
    for (int k = 0; k < 50; ++k) {
        step(w, {{0, AW_CMD_VELOCITY, 1.0, 0.5}});
        step(twin, {{0, AW_CMD_VELOCITY, 1.0, 0.5}});
        const aw_obs o = observe(w)[0], t = observe(twin)[0];
        normal = normal && o.flags == t.flags;
        if (o.flags & AW_OBS_POSITION) {
            ++fresh;
            normal = normal && same_obs(o, t);
        }
    }
    CHECK(normal && fresh == 10);

    // Cheat mode: only the dropout and the rate are left to override.
    aw::World c = make_world(json, 2, true);
    override_(c, AW_OVR_PERFECT_POSITION);
    for (int k = 0; k < 20; ++k) step(c, {{0, AW_CMD_VELOCITY, 1.0, 0.0}});
    CHECK((observe(c)[0].flags & AW_OBS_POSITION) && observe(c)[0].x == truth(c)[0].x);
}

void test_perfect_velocity_and_heading() {
    const std::string json = scene(
        quad(R"("velocity_noise":0.5,"velocity_bias":1,"heading_noise":0.3,"heading_drift":0.5)"),
        four(), R"("faults":[{"at":0,"drone":"all","fault":"compass_drift","strength":0.4}],)");
    for (const int kind : {AW_OVR_PERFECT_VELOCITY, AW_OVR_PERFECT_HEADING}) {
        const bool velocity = kind == AW_OVR_PERFECT_VELOCITY;
        aw::World w = make_world(json, 5), twin = make_world(json, 5);
        override_(w, kind, 2);
        bool ok = true;
        for (int k = 0; k < 100; ++k) {
            const std::vector<aw_command> cmds{{2, AW_CMD_VELOCITY, 1.0, 0.5}};
            step(w, cmds);
            step(twin, cmds);
            const aw_obs o = observe(w)[2], t = observe(twin)[2];
            const aw_state s = truth(w)[2];
            if (velocity) {
                ok = ok && o.vx == s.vx && o.vy == s.vy && t.vx != s.vx &&
                     o.heading == t.heading;
            } else {
                ok = ok && o.heading == s.heading && t.heading != s.heading && o.vx == t.vx &&
                     o.vy == t.vy;
            }
            ok = ok && o.x == t.x && o.y == t.y && same_streams(w, twin) &&
                 same_bytes(w.state().compass_error, twin.state().compass_error) &&
                 same_obs(observe(w)[1], observe(twin)[1]);
        }
        CHECK(ok);
        override_(w, kind, 2, false);
        step(w);
        step(twin);
        CHECK(same_obs(observe(w)[2], observe(twin)[2]));
    }
}

void test_perfect_range() {
    const std::string sensors =
        R"("range":{"beams":8,"max_range":30,"noise":0.5,"p_short":0.2,"p_max":0.2,"p_rand":0.2})";
    const std::string json = scene(
        quad(sensors), four(),
        R"("faults":[{"at":0,"drone":0,"fault":"range_dead_beam","beam":3}],)");
    aw::World w = make_world(json, 7), twin = make_world(json, 7);
    aw::World clean = make_world(scene(quad(sensors), four()), 7, true);  // true distances
    override_(w, AW_OVR_PERFECT_RANGE, 0);
    bool ok = true;
    int wrong = 0;
    for (int k = 0; k < 50; ++k) {
        step(w);
        step(twin);
        step(clean);
        ok = ok && same_bytes(beams_of(w, 0), beams_of(clean, 0)) &&
             same_bytes(beams_of(w, 1), beams_of(twin, 1)) && same_streams(w, twin);
        CHECK(beams_of(twin, 0)[3].distance == -1.0);
        for (size_t b = 0; b < 8; ++b) {
            wrong += beams_of(twin, 0)[b].distance != beams_of(clean, 0)[b].distance;
        }
    }
    CHECK(ok);
    CHECK(wrong > 100);
    override_(w, AW_OVR_PERFECT_RANGE, 0, false);
    step(w);
    step(twin);
    CHECK(same_bytes(w.ranges(), twin.ranges()));
}

/* ---- Radio and ground link ----------------------------------------------- */

void test_perfect_radio() {
    // Every loss source at once, and a delay.
    const std::string json = scene(
        quad("", R"("radio":{"range":30,"loss":1,"delay":0.1},)"), four(),
        R"("radio_zones":[{"shape":{"type":"rect","x":0,"y":0,"w":100,"h":100},"loss":1}],
           "faults":[{"at":0,"drone":"all","fault":"radio_loss","strength":1}],)");
    for (const int who : {0, 1}) {  // on the sender, or on the receiver
        aw::World w = make_world(json), twin = make_world(json);
        override_(w, AW_OVR_PERFECT_RADIO, who);
        send(w, {{1, 0, -1, 0}, {2, 2, 3, 0}});
        send(twin, {{1, 0, -1, 0}, {2, 2, 3, 0}});
        for (int k = 0; k < 4; ++k) {
            step(w);
            step(twin);
        }
        aw_radio_msg m;
        CHECK(w.received(&m, 1) == 0);  // the delay stays
        step(w);
        step(twin);
        std::vector<int> got;
        while (w.received(&m, 1) == 1) got.push_back(m.to_id);
        // Sent by 0: everyone gets it. Received by 1: only 1 does.
        CHECK(got == (who == 0 ? std::vector<int>{1, 2, 3} : std::vector<int>{1}));
        int delivered = 0, lost = 0;
        for (const aw_radio_outcome& o : outcomes(w)) {
            if (o.outcome == AW_OUT_DELIVERED) {
                ++delivered;
                CHECK(o.cause == 0 && near(o.done, 0.1));
            }
            lost += o.outcome == AW_OUT_LOST;
        }
        CHECK(delivered == static_cast<int>(got.size()) && delivered + lost == 4);
        CHECK(twin.received(&m, 1) == 0);
        CHECK(same_streams(w, twin));
    }
    // It repairs radio links only.
    aw::World range = make_world(
        scene(quad("", R"("radio":{"range":7},)"), four()));
    override_(range, AW_OVR_PERFECT_RADIO);
    send(range, {{1, 0, 3, 0}});
    step(range);
    const std::vector<aw_radio_outcome> o = outcomes(range);
    CHECK(o.size() == 1 && o[0].outcome == AW_OUT_OUT_OF_RANGE);
}

void test_perfect_ground_link() {
    const std::string json = scene(
        quad(), four(),
        R"("ground":{"x":0,"y":0,"range":80,"loss":1,"delay":0.1},
           "radio_zones":[{"shape":{"type":"rect","x":0,"y":0,"w":100,"h":100},"loss":1}],
           "faults":[{"at":0,"drone":"all","fault":"ground_link_loss"}],)");
    aw::World w = make_world(json), twin = make_world(json);
    override_(w, AW_OVR_PERFECT_GROUND_LINK, 1);
    outcomes(w);
    for (int k = 0; k < 20; ++k) {
        const std::vector<aw_command> cmds{{0, AW_CMD_VELOCITY, 1, 0}, {1, AW_CMD_VELOCITY, 1, 0}};
        step_ground(w, cmds);
        step_ground(twin, cmds);
    }
    CHECK(w.state().cmd_a[1] == 1.0 && w.state().cmd_a[0] == 0.0 && twin.state().cmd_a[1] == 0.0);
    std::vector<aw_ground_obs> g(4);
    w.ground_observations(g.data());
    CHECK(g[0].age < 0 && g[1].age >= 0.0 && near(g[1].age, 0.1) && g[2].age < 0);
    bool ok = true;
    int up = 0, down = 0;
    for (const aw_radio_outcome& o : outcomes(w)) {
        const bool mine = o.to_id == 1 || o.from_id == 1;
        ok = ok && (o.outcome == AW_OUT_DELIVERED) == mine;
        if (o.outcome == AW_OUT_DELIVERED) ok = ok && o.cause == 0 && near(o.done - o.sent, 0.1);
        up += mine && o.link == AW_LINK_UPLINK;
        down += mine && o.link == AW_LINK_DOWNLINK;
    }
    CHECK(ok && up > 10 && down > 10);
    CHECK(same_streams(w, twin));
}

/* ---- Faults and wind ----------------------------------------------------- */

std::vector<aw_event> of_drone(const std::vector<aw_event>& all, int id) {
    std::vector<aw_event> out;
    for (const aw_event& e : all) {
        if (e.drone_id == id) out.push_back(e);
    }
    return out;
}

void test_no_faults() {
    const std::string json = scene(
        quad(), four(),
        R"("faults":[{"at":0,"drone":0,"fault":"motor_weak","strength":0.5,"duration":5},
                     {"at":0,"drone":0,"fault":"gps_dropout"},
                     {"at":0.4,"drone":0,"fault":"battery_drain","strength":2},
                     {"at":0.5,"drone":"any","fault":"radio_delay","strength":0.1},
                     {"chance_per_s":3,"drone":"all","fault":"gps_noise","duration":0.1},
                     {"at":2,"drone":0,"fault":"radio_loss","strength":0.5}],)");
    aw::World w = make_world(json, 8), twin = make_world(json, 8);
    for (int k = 0; k < 10; ++k) {
        step(w);
        step(twin);
    }
    CHECK(!(observe(w)[0].flags & AW_OBS_POSITION));
    drain(w);
    drain(twin);
    override_(w, AW_OVR_NO_FAULTS, 0);
    CHECK(drain(w).empty());  // nothing before the next step
    inject(w, AW_FAULT_MOTOR_WEAK, 0, 0.1);
    inject(twin, AW_FAULT_MOTOR_WEAK, 0, 0.1);
    step(w);
    step(twin);
    // The running ones end, each with its event.
    std::vector<aw_event> mine = of_drone(drain(w), 0);
    CHECK(mine.size() >= 2 && count_type(mine, AW_EV_FAULT_END) == static_cast<int>(mine.size()));
    CHECK(observe(w)[0].flags & AW_OBS_POSITION);
    for (const aw::ActiveFault& f : w.state().faults) CHECK(f.drone != 0);
    std::vector<aw_event> theirs = drain(twin);
    bool others = true;
    for (int k = 0; k < 150; ++k) {
        step(w);
        step(twin);
        const std::vector<aw_event> a = drain(w), b = drain(twin);
        mine = of_drone(a, 0);
        CHECK(mine.empty());  // scheduled, random and injected: none start
        for (int id = 1; id < 4; ++id) others = others && same_bytes(of_drone(a, id), of_drone(b, id));
        others = others && same_streams(w, twin);
    }
    CHECK(others);
    // Turned off again, later faults start.
    override_(w, AW_OVR_NO_FAULTS, 0, false);
    inject(w, AW_FAULT_MOTOR_WEAK, 0, 0.5);
    step(w);
    CHECK(count_type(of_drone(drain(w), 0), AW_EV_FAULT) >= 1);

    // A drone failure under the override does not happen; one that did is kept.
    aw::World f = make_world(scene(quad(), four()));
    override_(f, AW_OVR_NO_FAULTS, 1);
    inject(f, AW_FAULT_DRONE_FAILURE, 1);
    inject(f, AW_FAULT_DRONE_FAILURE, 2);
    step(f);
    CHECK(truth(f)[1].status == AW_DRONE_ACTIVE && truth(f)[2].status == AW_DRONE_CRASHED);
    drain(f);
    override_(f, AW_OVR_NO_FAULTS);
    step(f);
    CHECK(truth(f)[2].status == AW_DRONE_CRASHED && drain(f).empty());
}

void test_no_wind() {
    const char* const types =
        R"("quad":{"radius":0.5,"max_accel":4,"drag":0.5},
           "plane":{"commands":"turn","radius":0.5,"min_speed":4,"max_speed":6})";
    const std::string drones = drone(0, "quad", 20, 20) + "," + drone(1, "quad", 20, 60) + "," +
                               drone(2, "plane", 40, 20) + "," + drone(3, "plane", 40, 60);
    const std::string windy = scene(
        types, drones,
        R"("wind":{"steady":[2,1],"gust_strength":1.5,"zones":[
             {"shape":{"type":"rect","x":0,"y":0,"w":100,"h":100},"wind":[0,3]}]},)");
    aw::World w = make_world(windy, 4), twin = make_world(windy, 4);
    aw::World calm = make_world(scene(types, drones), 4);
    override_(w, AW_OVR_NO_WIND, 0);
    override_(w, AW_OVR_NO_WIND, 2);
    bool ok = true;
    for (int k = 0; k < 100; ++k) {
        const std::vector<aw_command> cmds{{0, AW_CMD_VELOCITY, 2, 1}, {1, AW_CMD_VELOCITY, 2, 1},
                                           {2, AW_CMD_TURN, 5, 0.3}, {3, AW_CMD_TURN, 5, 0.3}};
        step(w, cmds);
        step(twin, cmds);
        step(calm, cmds);
        const std::vector<aw_state> a = truth(w), b = truth(twin), c = truth(calm);
        for (const size_t i : {size_t{0}, size_t{2}}) {
            ok = ok && a[i].x == c[i].x && a[i].y == c[i].y && a[i].vx == c[i].vx &&
                 a[i].vy == c[i].vy;
        }
        for (const size_t i : {size_t{1}, size_t{3}}) {
            ok = ok && std::memcmp(&a[i], &b[i], sizeof(aw_state)) == 0;
        }
        ok = ok && same_streams(w, twin) && same_bytes(w.state().gust_x, twin.state().gust_x) &&
             same_bytes(w.state().gust_y, twin.state().gust_y);
    }
    CHECK(ok);
    CHECK(truth(w)[0].x != truth(twin)[0].x);
}

/* ---- All together -------------------------------------------------------- */

// Everything an override could touch.
std::string busy() {
    std::string drones;
    for (int i = 0; i < 12; ++i) {
        if (i) drones += ",";
        drones += drone(i, "quad", 20 + 6 * (i % 4), 20 + 6 * (i / 4));
    }
    return scene(
        quad(R"("neighbour_range":15,"neighbour_miss":0.3,"position_drift":1,"velocity_bias":0.3,
                "heading_drift":0.1,"range":{"beams":6,"p_rand":0.2})",
             R"("radio":{"range":20,"loss":0.3,"delay":0.05},)"),
        drones,
        R"("wind":{"steady":[1,0],"gust_strength":1},
           "ground":{"x":0,"y":0,"range":60,"loss":0.3,"delay":0.05},
           "radio_zones":[{"shape":{"type":"rect","x":20,"y":20,"w":10,"h":10},"loss":0.5}],
           "faults":[{"chance_per_s":0.5,"drone":"all","fault":"gps_noise","duration":0.5},
                     {"chance_per_s":0.5,"drone":"all","fault":"radio_loss","strength":0.5,
                      "duration":0.5},
                     {"chance_per_s":0.2,"drone":"all","fault":"motor_weak","duration":0.5}],)");
}

// One step with commands that do not depend on what is observed; returns all
// that can be read, as bytes.
std::vector<uint8_t> busy_step(aw::World& w, int k) {
    std::vector<aw_command> cmds;
    std::vector<aw_radio_msg> msgs;
    for (int i = 0; i < 12; ++i) {
        cmds.push_back({i, AW_CMD_VELOCITY, std::cos(0.02 * k + i), std::sin(0.03 * k + i)});
        if ((i + k) % 4 == 0) msgs.push_back({100 * k + i, i, -1, 0});
    }
    send(w, msgs);
    step_ground(w, cmds);
    std::vector<uint8_t> out;
    const auto add = [&out](const void* data, size_t size) {
        const uint8_t* p = static_cast<const uint8_t*>(data);
        out.insert(out.end(), p, p + size);
    };
    for (const aw_state& s : truth(w)) add(&s, sizeof(s));
    for (const aw_obs& o : observe(w)) add(&o, sizeof(o));
    for (const aw_neighbour& n : w.neighbours()) add(&n, sizeof(n));
    for (const aw_range& r : w.ranges()) add(&r, sizeof(r));
    for (const aw_event& e : drain(w)) add(&e, sizeof(e));
    for (const aw_radio_outcome& o : outcomes(w)) add(&o, sizeof(o));
    aw_radio_msg m;
    while (w.received(&m, 1) == 1) add(&m, sizeof(m));
    return out;
}

void test_override_off_is_nothing() {
    aw::World plain = make_world(busy(), 5), off = make_world(busy(), 5);
    for (int kind = AW_OVR_PERFECT_NEIGHBOURS; kind <= AW_OVR_NO_WIND; ++kind) {
        override_(off, kind, -1, false);
        override_(off, kind, 3);  // on and off again before a step
        override_(off, kind, 3, false);
    }
    CHECK(off.snapshot() == plain.snapshot());
    bool same = true;
    for (int k = 0; k < 200; ++k) {
        if (k % 17 == 0) override_(off, 1 + k % 9, -1, false);
        same = same && busy_step(plain, k) == busy_step(off, k);
    }
    CHECK(same);
    CHECK(off.snapshot() == plain.snapshot());
}

void test_overrides_keep_streams() {
    // Sensor and link overrides on drone 0 move nobody, so every stream stays in
    // step and the other drones read exactly the same.
    // (The ground-link one changes what gets commanded: see below.)
    for (int kind = AW_OVR_PERFECT_NEIGHBOURS; kind <= AW_OVR_PERFECT_RADIO; ++kind) {
        aw::World w = make_world(busy(), 9), twin = make_world(busy(), 9);
        override_(w, kind, 0);
        bool ok = true;
        for (int k = 0; k < 200; ++k) {
            busy_step(w, k);
            busy_step(twin, k);
            ok = ok && same_streams(w, twin);
            for (size_t i = 1; i < 12; ++i) {
                const int id = static_cast<int>(i);
                ok = ok && same_obs(observe(w)[i], observe(twin)[i]) &&
                     same_bytes(seen_by(w, id), seen_by(twin, id)) &&
                     same_bytes(beams_of(w, id), beams_of(twin, id));
            }
        }
        CHECK(ok);
    }
    // Drones that nobody can sense: overrides that move drone 0 leave their
    // flight and readings alone.
    const std::string alone = scene(
        quad(R"("position_drift":1)"), four(),
        R"("wind":{"steady":[2,0],"gust_strength":1},
           "ground":{"x":0,"y":0,"range":90,"loss":0.3},
           "faults":[{"chance_per_s":1,"drone":"all","fault":"motor_weak","duration":0.5},
                     {"chance_per_s":1,"drone":"all","fault":"gps_dropout","duration":0.5}],)");
    for (const int kind : {AW_OVR_PERFECT_GROUND_LINK, AW_OVR_NO_FAULTS, AW_OVR_NO_WIND}) {
        aw::World w = make_world(alone, 9), twin = make_world(alone, 9);
        override_(w, kind, 0);
        bool ok = true;
        for (int k = 0; k < 300; ++k) {
            const std::vector<aw_command> cmds{{0, AW_CMD_VELOCITY, 1, 0}, {1, AW_CMD_VELOCITY, 0, 1}};
            step_ground(w, cmds);
            step_ground(twin, cmds);
            ok = ok && same_streams(w, twin);
            const std::vector<aw_state> a = truth(w), b = truth(twin);
            for (size_t i = 1; i < 4; ++i) {
                ok = ok && std::memcmp(&a[i], &b[i], sizeof(aw_state)) == 0 &&
                     same_obs(observe(w)[i], observe(twin)[i]);
            }
        }
        CHECK(ok);
    }
}

void test_override_snapshot() {
    aw::World w = make_world(busy(), 11);
    for (int k = 0; k < 50; ++k) busy_step(w, k);
    const std::vector<uint8_t> clean = w.snapshot();
    override_(w, AW_OVR_PERFECT_NEIGHBOURS, 2);
    override_(w, AW_OVR_NO_WIND, 5);
    const std::vector<uint8_t> flagged = w.snapshot();
    CHECK(flagged != clean && flagged.size() == clean.size());
    std::vector<std::vector<uint8_t>> first;
    for (int k = 50; k < 120; ++k) first.push_back(busy_step(w, k));

    // The flags come back with the snapshot, in this world or another.
    aw::World other = make_world(busy(), 77);
    std::string error;
    CHECK(other.restore(flagged.data(), flagged.size(), error));
    CHECK(other.state().overrides == w.state().overrides);
    bool same = true;
    for (int k = 50; k < 120; ++k) same = same && busy_step(other, k) == first[static_cast<size_t>(k - 50)];
    CHECK(same);

    // Restoring a snapshot without them takes them away.
    CHECK(w.restore(clean.data(), clean.size(), error));
    for (const uint32_t flags : w.state().overrides) CHECK(flags == 0);

    // Restore, override, replay: the same every time, and not the plain run.
    const auto replay = [&](int kind) {
        CHECK(w.restore(clean.data(), clean.size(), error));
        if (kind) override_(w, kind);
        std::vector<uint8_t> all;
        for (int k = 50; k < 200; ++k) {
            const std::vector<uint8_t> frame = busy_step(w, k);
            all.insert(all.end(), frame.begin(), frame.end());
        }
        return all;
    };
    const std::vector<uint8_t> plain = replay(0);
    CHECK(replay(0) == plain);
    for (int kind = AW_OVR_PERFECT_NEIGHBOURS; kind <= AW_OVR_NO_WIND; ++kind) {
        const std::vector<uint8_t> once = replay(kind);
        CHECK(once != plain);
        CHECK(replay(kind) == once);
    }
}

void test_override_api() {
    const std::string json = scene(quad(), four());
    aw_world* w = aw_create(json.c_str(), 1, 0);
    CHECK(w != nullptr);
    if (!w) return;
    CHECK(aw_override(w, AW_OVR_PERFECT_NEIGHBOURS, 0, 1) == AW_OK);
    CHECK(aw_override(w, AW_OVR_NO_WIND, -1, 1) == AW_OK);
    CHECK(aw_override(w, AW_OVR_NO_WIND, 3, 0) == AW_OK);
    CHECK(aw_override(w, 0, 0, 1) == AW_ERR_INVALID_ARG);
    CHECK(aw_override(w, AW_OVR_PERFECT_ALTITUDE + 1, 0, 1) == AW_ERR_INVALID_ARG);
    CHECK(std::string(aw_last_error(w)).find("aw_override") == 0);
    CHECK(aw_override(w, AW_OVR_NO_WIND, 4, 1) == AW_ERR_INVALID_ARG);
    CHECK(aw_override(w, AW_OVR_NO_WIND, -2, 1) == AW_ERR_INVALID_ARG);
    aw_destroy(w);
    CHECK(aw_override(nullptr, AW_OVR_NO_WIND, -1, 1) == AW_ERR_INVALID_ARG);
}

}  // namespace

std::vector<Test> m7_tests() {
    return {
        {"perfect_neighbours", test_perfect_neighbours},
        {"perfect_position", test_perfect_position},
        {"perfect_velocity_and_heading", test_perfect_velocity_and_heading},
        {"perfect_range", test_perfect_range},
        {"perfect_radio", test_perfect_radio},
        {"perfect_ground_link", test_perfect_ground_link},
        {"no_faults", test_no_faults},
        {"no_wind", test_no_wind},
        {"override_off_is_nothing", test_override_off_is_nothing},
        {"overrides_keep_streams", test_overrides_keep_streams},
        {"override_snapshot", test_override_snapshot},
        {"override_api", test_override_api},
    };
}

}  // namespace aw_test
