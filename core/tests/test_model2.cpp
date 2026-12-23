// Engine model 2 and the options that came with it: docs/design.md,
// part A.
#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "rng.h"
#include "test.h"

namespace aw_test {
namespace {

std::string num(double v) {
    char text[40];
    std::snprintf(text, sizeof(text), "%.17g", v);
    return text;
}

std::string drone(int id, const char* type, double x, double y, double heading = 0.0) {
    return "{\"id\":" + std::to_string(id) + ",\"type\":\"" + type + "\",\"x\":" + num(x) +
           ",\"y\":" + num(y) + ",\"heading\":" + num(heading) + "}";
}

// A 100 x 100 world, 50 Hz control. `extra` ends with a comma.
std::string scene(const std::string& types, const std::string& drones,
                  const std::string& extra = "") {
    return "{\"format\":1,\"name\":\"model-two\",\"world\":{\"width\":100,\"height\":100},"
           "\"time_limit\":100000," +
           extra + "\"drone_types\":{" + types + "},\"drones\":[" + drones + "]}";
}

const char* const kModel1 = "\"model\":1,";

std::string model_key(int model) { return "\"model\":" + std::to_string(model) + ","; }

// A velocity drone with exact sensors unless `more` says otherwise.
std::string quad(const std::string& sensors = "", const std::string& more = "") {
    return "\"quad\":{\"radius\":0.5,\"max_speed\":8,\"max_accel\":4,\"response_time\":0.2,"
           "\"drag\":0.5," +
           more +
           "\"sensors\":{\"position_noise\":0,\"velocity_noise\":0,\"heading_noise\":0" +
           (sensors.empty() ? "" : "," + sensors) + "}}";
}

std::string plane(const std::string& more = "") {
    return "\"plane\":{\"commands\":\"turn\",\"radius\":0.5,\"min_speed\":4,\"max_speed\":8,"
           "\"max_accel\":4,\"response_time\":0.2,\"max_turn_rate\":1.0," +
           more +
           "\"sensors\":{\"position_noise\":0,\"velocity_noise\":0,\"heading_noise\":0}}";
}

aw_command velocity(int id, double vx, double vy) { return {id, AW_CMD_VELOCITY, vx, vy}; }

void step(aw::World& w, const std::vector<aw_command>& cmds = {}) {
    std::string error;
    CHECK(w.step(cmds.data(), static_cast<int>(cmds.size()), error) == AW_OK);
}

void run(aw::World& w, int steps, const std::vector<aw_command>& cmds = {}) {
    for (int k = 0; k < steps; ++k) step(w, cmds);
}

std::vector<aw_range> ranges(const aw::World& w) { return w.ranges(); }

/* ---- The model switch ---------------------------------------------------- */

void test_model_key() {
    const std::string one = drone(0, "quad", 50, 50);
    CHECK(aw::load_scenario(scene(quad(), one)).model == 2);
    CHECK(aw::load_scenario(scene(quad(), one, kModel1)).model == 1);
    CHECK(aw::load_scenario(scene(quad(), one, model_key(2))).model == 2);
    expect_scenario_error(scene(quad(), one, model_key(5)), "model must be 1, 2, 3 or 4");
    expect_scenario_error(scene(quad(), one, "\"model\":1.5,"), "model must be 1, 2, 3 or 4");
    expect_scenario_error(scene(quad(), one, "\"model\":\"2\","), "model must be a number");

    for (const int model : {1, 2}) {
        aw_world* w = aw_create(scene(quad(), one, model_key(model)).c_str(), 1, 0);
        CHECK(w != nullptr);
        CHECK(aw_model_version(w) == model);
        aw_destroy(w);
    }
    CHECK(aw_model_version(nullptr) == AW_ERR_INVALID_ARG);
    CHECK(std::string(aw_engine_version()) == "0.4.0");
    const std::string build = aw_build_info();
    CHECK(build.find("ucrt") != std::string::npos ||
          build.find("msvcrt") != std::string::npos ||
          build.find("glibc ") != std::string::npos ||
          build.find("emscripten ") != std::string::npos);
}

/* ---- Wind and battery ---------------------------------------------------- */

double battery_after_hover(const std::string& extra) {
    aw::World w = make_world(
        scene(quad("", R"("battery":{"hover_drain":0.01,"speed_drain":0.001},)"),
              drone(0, "quad", 50, 50), extra));
    run(w, 250, {velocity(0, 0, 0)});  // 5 s
    return truth(w)[0].battery;
}

void test_wind_costs_battery() {
    const double calm = battery_after_hover("");
    const double windy = battery_after_hover(R"("wind":{"steady":[3,0]},)");
    CHECK(near(calm, 1.0 - 0.05, 1e-9));
    // Holding still in 3 m/s of wind is flying at 3 m/s through the air.
    CHECK(near(windy, 1.0 - 5.0 * (0.01 + 0.001 * 9.0), 1e-3));
    CHECK(windy < calm - 0.04);

    // A turn drone's speed is already through the air: the wind changes nothing.
    const std::string type = plane(R"("battery":{"hover_drain":0.01,"speed_drain":0.001},)");
    aw::World a = make_world(scene(type, drone(0, "plane", 20, 20)));
    aw::World b = make_world(scene(type, drone(0, "plane", 20, 20),
                                   R"("wind":{"steady":[3,2]},)"));
    run(a, 100);
    run(b, 100);
    CHECK(truth(a)[0].battery == truth(b)[0].battery);
    CHECK(near(truth(a)[0].battery, 1.0 - 2.0 * (0.01 + 0.001 * 16.0), 1e-9));
}

void test_strong_wind() {
    // 1.5 x max_speed: the hovering drone cannot hold and goes downwind.
    aw::World w = make_world(scene(quad(), drone(0, "quad", 20, 50),
                                   R"("wind":{"steady":[12,0]},)"));
    run(w, 100, {velocity(0, 0, 0)});
    const aw_state s = truth(w)[0];
    CHECK(s.x > 25.0 && s.vx >= 4.0 - 1e-9);
    CHECK(std::hypot(s.vx - 12.0, s.vy) <= 8.0 + 1e-9);  // airspeed cap

    // Below max_speed but beyond the thrust (|wind| * drag > max_accel).
    const std::string weak =
        R"("weak":{"radius":0.5,"max_speed":20,"max_accel":2,"drag":0.5})";
    aw::World t = make_world(scene(weak, drone(0, "weak", 10, 50),
                                   R"("wind":{"steady":[10,0]},)"));
    run(t, 200, {velocity(0, 0, 0)});
    CHECK(truth(t)[0].x > 15.0 && truth(t)[0].vx > 1.0);
}

double tracking_error(int model) {
    aw::World w = make_world(
        scene(quad(), drone(0, "quad", 20, 50),
              model_key(model) + R"("wind":{"steady":[3,-1]},)"));
    run(w, 400, {velocity(0, 2, 0)});
    return std::hypot(truth(w)[0].vx - 2.0, truth(w)[0].vy);
}

void test_light_wind() {
    const double old = tracking_error(1);
    const double now = tracking_error(2);
    CHECK(near(old, 0.5 * 0.2 * std::hypot(3.0, 1.0), 1e-9));
    CHECK(now < 1e-9 && now < old);
}

/* ---- Keyed draws --------------------------------------------------------- */

void test_keyed() {
    const uint64_t a = aw::keyed(1, 3, 4, 5, 6, 0);
    CHECK(a == aw::keyed(1, 3, 4, 5, 6, 0));
    const uint64_t others[] = {aw::keyed(2, 3, 4, 5, 6, 0), aw::keyed(1, 4, 4, 5, 6, 0),
                               aw::keyed(1, 3, 5, 5, 6, 0), aw::keyed(1, 3, 4, 6, 6, 0),
                               aw::keyed(1, 3, 4, 5, 7, 0), aw::keyed(1, 3, 4, 5, 6, 1),
                               aw::keyed(1, 3, 5, 4, 6, 0), aw::keyed(1, 3, -1, 5, 6, 0)};
    for (const uint64_t other : others) CHECK(other != a);

    double sum = 0.0, squares = 0.0;
    const int n = 100000;
    for (int k = 0; k < n; ++k) {
        const double u = aw::uniform_keyed(9, 3, 0, 1, k, 0);
        CHECK(u > 0.0 && u <= 1.0);
        sum += u;
        const aw::Vec2 g = aw::gaussian_pair_keyed(9, 3, 0, 1, k, 1, aw::Maths{});
        squares += g.x * g.x + g.y * g.y;
    }
    CHECK(near(sum / n, 0.5, 0.01));
    CHECK(near(squares / (2 * n), 1.0, 0.02));
}

// The noise on what `observer` sees of `other`, if it sees it.
bool noise_on(const aw::World& w, int observer, int other, double (&noise)[3]) {
    const std::vector<aw_state> s = truth(w);
    const aw_state* me = nullptr;
    const aw_state* it = nullptr;
    for (const aw_state& d : s) {
        if (d.drone_id == observer) me = &d;
        if (d.drone_id == other) it = &d;
    }
    for (const aw_neighbour& n : w.neighbours()) {
        if (n.observer_id != observer || n.other_id != other || !me || !it) continue;
        noise[0] = n.dx - (it->x - me->x);
        noise[1] = n.dy - (it->y - me->y);
        noise[2] = n.dvx - (it->vx - me->vx);
        return true;
    }
    return false;
}

// Drone 0 flies on, or turns back early. On the way on it comes in range of
// drone 1, whose id is before the third drone's.
struct Paired {
    int compared = 0;
    int different = 0;
    int saw_drone_1 = 0;
};

Paired pair_runs(int model, bool extra_drone) {
    const std::string types =
        quad(R"("neighbour_range":15,"neighbour_noise":0.5,"neighbour_miss":0.2,
               "velocity_noise":0.3)");
    // (A second "velocity_noise" would be ignored: the first one counts.)
    const std::string type = with(types, "\"velocity_noise\":0,", "");
    const std::string three = drone(0, "quad", 20, 50) + "," + drone(1, "quad", 42, 50) + "," +
                              drone(2, "quad", 20, 58);
    const std::string more = three + (extra_drone ? "," + drone(3, "quad", 20, 42) : "");
    aw::World on = make_world(scene(type, three, model_key(model)), 7);
    aw::World back = make_world(scene(type, more, model_key(model)), 7);
    Paired result;
    for (int k = 0; k < 200; ++k) {
        step(on, {velocity(0, 3, 0)});
        step(back, {velocity(0, k < 25 ? 3 : -3, 0)});
        for (const aw_neighbour& n : on.neighbours()) {
            if (n.observer_id == 0 && n.other_id == 1) ++result.saw_drone_1;
        }
        double a[3], b[3];
        if (!noise_on(on, 0, 2, a) || !noise_on(back, 0, 2, b)) continue;
        ++result.compared;
        if (!near(a[0], b[0]) || !near(a[1], b[1]) || !near(a[2], b[2])) ++result.different;
    }
    return result;
}

void test_pairing() {
    for (const bool extra : {false, true}) {  // an added drone shifts nothing either
        const Paired now = pair_runs(2, extra);
        CHECK(now.saw_drone_1 > 20);
        CHECK(now.compared > 100);
        CHECK(now.different == 0);
    }
    // Model 1, for the record: one stream per observer, so the paths drift apart.
    const Paired old = pair_runs(1, false);
    CHECK(old.compared > 100);
    CHECK(old.different > 20);
}

// Which (sender, receiver, step) got through, with drone 0 flying `vx`.
std::vector<int> deliveries(double vx, uint64_t seed) {
    const std::string types = quad("", R"("radio":{"range":60,"loss":0.5},)");
    const std::string drones = drone(0, "quad", 30, 50) + "," + drone(1, "quad", 50, 50) + "," +
                               drone(2, "quad", 60, 50);
    aw::World w = make_world(
        scene(types, drones, R"("ground":{"x":50,"y":40,"range":90,"loss":0.4},)"), seed);
    std::vector<int> got;
    for (int k = 0; k < 100; ++k) {
        const aw_radio_msg msgs[] = {{3 * k, 2, -1, 0}, {3 * k + 1, 2, -1, 0},
                                     {3 * k + 2, 1, 2, 0}};
        const aw_command cmd = velocity(0, vx, 0);
        std::string error;
        CHECK(w.send(msgs, 3, error) == AW_OK);
        CHECK(w.step_ground(&cmd, 1, error) == AW_OK);
        std::vector<aw_radio_outcome> out(64);
        const int n = w.radio_outcomes(out.data(), 64);
        for (int i = 0; i < n; ++i) {
            const aw_radio_outcome& o = out[static_cast<size_t>(i)];
            // Drone to drone from 1 and 2, and drone 0's ground link both ways.
            const bool radio = o.link == AW_LINK_RADIO && o.to_id != 0;
            const bool ground = o.link != AW_LINK_RADIO &&
                                (o.from_id == 0 || o.to_id == 0);
            if (radio || ground) {
                got.insert(got.end(), {k, o.link, o.msg_id, o.from_id, o.to_id, o.outcome});
            }
        }
    }
    return got;
}

void test_radio_pairing() {
    const std::vector<int> a = deliveries(1.0, 3);
    CHECK(!a.empty() && a == deliveries(-1.0, 3));
    CHECK(a != deliveries(1.0, 4));
}

// (step, drone) of every fault start.
std::vector<int> fault_starts(const std::string& faults, double vx, bool kill) {
    const std::string drones = drone(0, "quad", 20, 50) + "," + drone(1, "quad", 40, 50) + "," +
                               drone(2, "quad", 60, 50);
    aw::World w = make_world(scene(quad(), drones, faults), 11);
    std::vector<int> starts;
    for (int k = 0; k < 200; ++k) {
        if (kill && k == 20) {
            const aw_fault f{AW_FAULT_DRONE_FAILURE, 0, 0, 0, 0.0, 0.0};
            std::string error;
            CHECK(w.inject(&f, error) == AW_OK);
        }
        step(w, {velocity(1, vx, 0)});
        for (const aw_event& e : drain(w)) {
            if (e.type == AW_EV_FAULT && e.drone_id != 0) {
                starts.insert(starts.end(), {k, e.drone_id});
            }
        }
    }
    return starts;
}

void test_fault_keys() {
    const char* const chance = R"("faults":[{"chance_per_s":0.8,"drone":"all",
        "fault":"gps_noise","duration":0.1}],)";
    const std::vector<int> a = fault_starts(chance, 1.0, false);
    CHECK(!a.empty() && a == fault_starts(chance, -1.0, false));
    // Losing a drone does not shift the others' faults.
    CHECK(a == fault_starts(chance, 1.0, true));

    // "any": the pick is among all drones; a lost one passes to the next.
    int passed_on = 0;
    for (uint64_t seed = 1; seed <= 30; ++seed) {
        const std::string drones = drone(0, "quad", 20, 50) + "," +
                                   drone(5, "quad", 40, 50) + "," + drone(9, "quad", 60, 50);
        const std::string json = scene(
            quad(), drones, R"("faults":[{"at":0.5,"drone":"any","fault":"gps_noise"}],)");
        const auto victim = [&](int lost) {
            aw::World w = make_world(json, seed);
            if (lost >= 0) {
                const aw_fault f{AW_FAULT_DRONE_FAILURE, lost, 0, 0, 0.0, 0.0};
                std::string error;
                CHECK(w.inject(&f, error) == AW_OK);
            }
            run(w, 25);
            drain(w);
            step(w);
            for (const aw_event& e : drain(w)) {
                if (e.type == AW_EV_FAULT) return static_cast<int>(e.drone_id);
            }
            return -1;
        };
        const double u = aw::uniform_keyed(seed, aw::kStreamFaultPick, 0, 0, 25, 0);
        const int ids[] = {0, 5, 9};
        const int pick = std::min(static_cast<int>(u * 3.0), 2);
        CHECK(victim(-1) == ids[pick]);
        CHECK(victim(ids[pick]) == ids[(pick + 1) % 3]);
        CHECK(victim(ids[(pick + 1) % 3]) == ids[pick]);
        passed_on += pick == 2;  // the wrap round to the first
    }
    CHECK(passed_on > 0);
}

/* ---- Bank limit ---------------------------------------------------------- */

double turned(int model, const std::string& more, double speed) {
    aw::World w = make_world(scene(plane(more), drone(0, "plane", 50, 50), model_key(model)));
    run(w, 400, {{0, AW_CMD_TURN, speed, 0.0}});  // reach the speed
    const double before = truth(w)[0].heading;
    run(w, 25, {{0, AW_CMD_TURN, speed, 1.0}});  // 0.5 s of hard turn
    return truth(w)[0].heading - before;
}

void test_max_bank() {
    for (const int model : {1, 2}) {
        CHECK(near(turned(model, "", 8.0), 0.5, 1e-9));
        CHECK(near(turned(model, "\"max_bank\":0,", 8.0), 0.5, 1e-9));
        const double fast = turned(model, "\"max_bank\":0.3,", 8.0);
        const double slow = turned(model, "\"max_bank\":0.3,", 4.0);
        CHECK(near(fast, 0.5 * 9.81 * std::tan(0.3) / 8.0, 1e-6));
        CHECK(near(slow, 0.5 * 9.81 * std::tan(0.3) / 4.0, 1e-6));
        // The type's own limit still counts when it is the lower one.
        CHECK(near(turned(model, "\"max_bank\":1.2,", 4.0), 0.5, 1e-9));
    }
    expect_scenario_error(scene(plane("\"max_bank\":-0.1,"), drone(0, "plane", 50, 50)),
                          "max_bank");
    expect_scenario_error(scene(plane("\"max_bank\":1.6,"), drone(0, "plane", 50, 50)),
                          "max_bank");
}

/* ---- GPS jump ------------------------------------------------------------ */

aw::Vec2 position_error(const aw::World& w) {
    const aw_obs o = observe(w)[0];
    const aw_state s = truth(w)[0];
    return {o.x - s.x, o.y - s.y};
}

void test_gps_jump() {
    for (const int model : {1, 2}) {
        const std::string json = scene(
            quad(), drone(0, "quad", 50, 50),
            model_key(model) + R"("faults":[
                {"at":0.2,"drone":0,"fault":"gps_jump","strength":4,"duration":0.2},
                {"at":1.0,"drone":0,"fault":"gps_jump","duration":0.2}],)");
        aw::World w = make_world(json, 3);
        std::vector<aw::Vec2> first, second;
        for (int k = 1; k <= 70; ++k) {
            step(w);
            const aw::Vec2 e = position_error(w);
            CHECK(observe(w)[0].flags & AW_OBS_POSITION);  // still "valid"
            const double size = std::hypot(e.x, e.y);
            if (k >= 11 && k <= 20) {
                CHECK(near(size, 4.0));
                first.push_back(e);
            } else if (k >= 51 && k <= 60) {
                CHECK(near(size, 3.0));  // the default strength
                second.push_back(e);
            } else {
                CHECK(size < 1e-9);
            }
        }
        CHECK(first.size() == 10 && second.size() == 10);
        // Drawn once: the same direction all through, another for another start.
        CHECK(near(first.front().x, first.back().x) && near(first.front().y, first.back().y));
        CHECK(!near(first[0].x / 4.0, second[0].x / 3.0, 1e-6));

        aw::World again = make_world(json, 3), other = make_world(json, 4);
        run(again, 11);
        run(other, 11);
        CHECK(near(position_error(again).x, first[0].x));
        CHECK(!near(position_error(other).x, first[0].x, 1e-6));

        std::string error;
        CHECK(again.set_override(AW_OVR_PERFECT_POSITION, 0, true, error) == AW_OK);
        step(again);
        CHECK(std::hypot(position_error(again).x, position_error(again).y) < 1e-9);
    }
}

/* ---- Range burst --------------------------------------------------------- */

void test_range_burst() {
    const std::string type =
        quad(R"("range":{"beams":8,"max_range":30,"noise":0})");
    for (const int model : {1, 2}) {
        aw::World w = make_world(scene(type, drone(0, "quad", 50, 50), model_key(model)));
        step(w);
        const std::vector<aw_range> clean = ranges(w);
        CHECK(clean.size() == 8);
        const auto burst = [&](int beam, double strength) {
            const aw_fault f{AW_FAULT_RANGE_BURST, 0, beam, 0, 0.1, strength};
            std::string error;
            return w.inject(&f, error);
        };
        CHECK(burst(0, 1.5) == AW_ERR_INVALID_ARG);
        CHECK(burst(-1, 0.5) == AW_ERR_INVALID_ARG);
        for (const int centre : {0, 4, 7, 8}) {
            CHECK(burst(centre, 0.25) == AW_OK);
            step(w);
            const std::vector<aw_range> now = ranges(w);
            int hit = 0;
            for (int b = 0; b < 8; ++b) {
                const bool in = centre < 8 && (b == centre || b == (centre + 1) % 8 ||
                                               b == (centre + 7) % 8);
                const double want = clean[b].distance * (in ? 0.25 : 1.0);
                CHECK(near(now[b].distance, want));
                hit += in;
            }
            CHECK(hit == (centre < 8 ? 3 : 0));
            run(w, 5);  // it ends
            CHECK(near(ranges(w)[0].distance, clean[0].distance));
        }
        // A dead beam stays dead inside a burst; perfect range shows the truth.
        const aw_fault dead{AW_FAULT_RANGE_DEAD_BEAM, 0, 4, 0, 0.1, 0.0};
        std::string error;
        CHECK(w.inject(&dead, error) == AW_OK && burst(4, 0.25) == AW_OK);
        step(w);
        CHECK(ranges(w)[4].distance == -1.0);
        CHECK(near(ranges(w)[5].distance, 0.25 * clean[5].distance));
        CHECK(w.set_override(AW_OVR_PERFECT_RANGE, 0, true, error) == AW_OK);
        step(w);
        CHECK(near(ranges(w)[5].distance, clean[5].distance));
    }
    // From the scenario file, with the default strength.
    aw::World w = make_world(scene(
        type, drone(0, "quad", 50, 50),
        R"("faults":[{"at":0,"drone":0,"fault":"range_burst","beam":2}],)"));
    step(w);
    CHECK(near(ranges(w)[2].distance, 0.3 * ranges(w)[6].distance, 1e-6));
}

/* ---- Snapshots ----------------------------------------------------------- */

void test_snapshot_model() {
    const std::string types = quad(R"("neighbour_range":60,"neighbour_noise":0.4,
        "neighbour_miss":0.1)", R"("radio":{"range":60,"loss":0.3},)");
    const std::string drones = drone(0, "quad", 30, 50) + "," + drone(1, "quad", 50, 50);
    const std::string faults = R"("faults":[{"chance_per_s":2,"drone":"all",
        "fault":"gps_jump","duration":0.1}],)";
    const std::string json2 = scene(types, drones, model_key(2) + faults);
    const std::string json1 = scene(types, drones, model_key(1) + faults);

    aw::World w = make_world(json2, 5);
    run(w, 30, {velocity(0, 1, 0)});
    const std::vector<uint8_t> saved = w.snapshot();

    aw::World old = make_world(json1, 5);
    std::string error;
    CHECK(!old.restore(saved.data(), saved.size(), error));
    CHECK(error.find("engine model") != std::string::npos);
    const std::vector<uint8_t> from_old = old.snapshot();
    CHECK(!w.restore(from_old.data(), from_old.size(), error));
    CHECK(error.find("engine model") != std::string::npos);

    // The seed travels with the snapshot, so a world made with another one goes
    // on exactly the same: keyed draws included.
    aw::World copy = make_world(json2, 99);
    CHECK(copy.restore(saved.data(), saved.size(), error));
    CHECK(copy.scenario().model == 2);
    for (int k = 0; k < 60; ++k) {
        for (aw::World* each : {&w, &copy}) {
            const aw_radio_msg m{k, 0, -1, 0};
            CHECK(each->send(&m, 1, error) == AW_OK);
            step(*each, {velocity(0, 1, 0)});
        }
        CHECK(w.snapshot() == copy.snapshot());
    }
}

}  // namespace

std::vector<Test> model2_tests() {
    return {{"model_key", test_model_key},
            {"wind_costs_battery", test_wind_costs_battery},
            {"strong_wind", test_strong_wind},
            {"light_wind", test_light_wind},
            {"keyed_draws", test_keyed},
            {"neighbour_pairing", test_pairing},
            {"radio_pairing", test_radio_pairing},
            {"fault_keys", test_fault_keys},
            {"max_bank", test_max_bank},
            {"gps_jump", test_gps_jump},
            {"range_burst", test_range_burst},
            {"snapshot_model", test_snapshot_model}};
}

}  // namespace aw_test
