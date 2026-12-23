// The flights of core/tests/test_unchanged.cpp (same scenarios, seeds, models and
// command sequence), flown through the C API, with one hash per flight and kind
// of output, as JSON. See docs/how-it-was-checked.md.
//
//   flights [scenario folder]
//
// The commands use pm:: in both builds, so that only the engine differs between
// the portable and the standard run.
#include <cinttypes>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "aeroweave.h"
#include "pmath.h"
#include "scenario.h"  // to know each drone's type and waypoints

namespace {

/* ---- Hashing: field by field, so padding never counts ------------------- */

struct Hash {  // FNV-1a, 64 bit
    uint64_t h = 0xCBF29CE484222325ULL;

    void bytes(uint64_t value, int count) {  // lowest byte first
        for (int i = 0; i < count; ++i) {
            h ^= (value >> (8 * i)) & 0xff;
            h *= 0x100000001B3ULL;
        }
    }
    void add(int32_t v) { bytes(static_cast<uint32_t>(v), 4); }
    void add(double v) {
        bytes(pm::detail::is_nan(v) ? 0x7ff8000000000000ULL : pm::detail::bits(v), 8);
    }
    template <class... T>
    void all(T... v) {
        (add(v), ...);
    }
};

void put(Hash& h, const aw_state& s) {
    h.all(s.drone_id, s.status, s.x, s.y, s.vx, s.vy, s.heading, s.radius, s.battery);
}
void put(Hash& h, const aw_state3& s) {
    h.all(s.drone_id, s.status, s.x, s.y, s.z, s.vx, s.vy, s.vz, s.heading, s.tilt, s.thrust,
          s.radius, s.battery);
}
void put(Hash& h, const aw_obs& o) {
    h.all(o.drone_id, o.flags, o.x, o.y, o.vx, o.vy, o.heading, o.battery);
}
void put(Hash& h, const aw_obs3& o) {
    h.all(o.drone_id, o.flags, o.x, o.y, o.z, o.vx, o.vy, o.vz, o.heading, o.battery,
          o.altitude);
}
void put(Hash& h, const aw_ground_obs3& g) {
    put(h, g.obs);
    h.add(g.age);
}
void put(Hash& h, const aw_neighbour& n) {
    h.all(n.observer_id, n.other_id, n.dx, n.dy, n.dvx, n.dvy, n.heading);
}
void put(Hash& h, const aw_neighbour3& n) {
    h.all(n.observer_id, n.other_id, n.dx, n.dy, n.dz, n.dvx, n.dvy, n.dvz, n.heading);
}
void put(Hash& h, const aw_radio_msg& m) { h.all(m.msg_id, m.from_id, m.to_id); }
void put(Hash& h, const aw_event& e) {
    h.all(e.time, e.type, e.drone_id, e.other_id, e.value);
}
void put(Hash& h, const aw_range& r) { h.all(r.drone_id, r.beam, r.angle, r.distance); }
void put(Hash& h, const aw_range3& r) {
    h.all(r.drone_id, r.beam, r.angle, r.elevation, r.distance);
}

/* ---- Flying ------------------------------------------------------------- */

struct Hashes {
    Hash file, truth, observations, neighbours, messages, events, ranges;
};

// A failed engine call ends the program: hashes of half a flight mean nothing.
int ok(int code, aw_world* w, const char* what) {
    if (code >= 0) return code;
    std::fprintf(stderr, "flights: %s failed: %s\n", what, aw_last_error(w));
    std::exit(1);
}

template <class T>
void put_list(Hash& h, const std::vector<T>& list, int count) {
    for (int i = 0; i < count; ++i) put(h, list[static_cast<size_t>(i)]);
}

// The scenario with the engine model forced, as the test does it.
struct Scene {
    std::string json;
    aw::Scenario scenario;
    aw_world* world = nullptr;

    Scene(const std::string& text, uint64_t seed, int model) : json(text) {
        const size_t at = json.find('{');
        if (at == std::string::npos) {
            std::fprintf(stderr, "flights: not a scenario\n");
            std::exit(1);
        }
        json.replace(at, 1, "{\"model\": " + std::to_string(model) + ",");
        world = aw_create(json.c_str(), seed, 0);
        if (!world) {
            std::fprintf(stderr, "flights: %s\n", aw_last_error(nullptr));
            std::exit(1);
        }
        scenario = aw::load_scenario(json);  // cannot throw: aw_create read it
    }
    ~Scene() { aw_destroy(world); }
    Scene(const Scene&) = delete;
    Scene& operator=(const Scene&) = delete;
};

// The next waypoint of each drone, from the goal events. Also hashes messages
// and events.
void collect(aw_world* w, const aw::Scenario& s, std::vector<size_t>& next, Hashes& out) {
    aw_radio_msg m;
    while (ok(aw_received(w, &m, 1), w, "aw_received") == 1) put(out.messages, m);
    aw_event e;
    while (ok(aw_events(w, &e, 1), w, "aw_events") == 1) {
        put(out.events, e);
        if (e.type != AW_EV_GOAL_REACHED) continue;
        for (size_t i = 0; i < s.drones.size(); ++i) {
            if (s.drones[i].id == e.drone_id) next[i] = static_cast<size_t>(e.value) + 1;
        }
    }
}

// Models 1 and 2, through the 2D functions.
Hashes fly2(const std::string& text, uint64_t seed, int model) {
    Scene scene(text, seed, model);
    aw_world* w = scene.world;
    const aw::Scenario& s = scene.scenario;
    Hashes out;
    const size_t n = s.drones.size();
    size_t beams = 0;
    for (const aw::DroneSpec& d : s.drones) {
        beams += static_cast<size_t>(s.types[d.type].all_beams());
    }
    std::vector<aw_state> now(n);
    std::vector<aw_obs> obs(n);
    std::vector<aw_neighbour> seen(n * n);
    std::vector<aw_range> ranges(beams);
    std::vector<size_t> next(n, 0);
    int32_t msg_id = 0;
    for (int k = 0; k < 4000 && !ok(aw_done(w), w, "aw_done"); ++k) {
        ok(aw_truth(w, now.data(), static_cast<int>(n)), w, "aw_truth");
        std::vector<aw_command> cmds;
        std::vector<aw_radio_msg> msgs;
        for (size_t i = 0; i < n; ++i) {
            const aw::DroneSpec& d = s.drones[i];
            const aw::DroneType& type = s.types[d.type];
            const double phase = 0.01 * k + d.id;
            aw_command c{d.id, AW_CMD_VELOCITY, 3.0 * pm::cos(phase), 3.0 * pm::sin(phase)};
            if (type.turn) {
                c = {d.id, AW_CMD_TURN, 5.0, 0.6 * pm::sin(phase)};
            } else if (next[i] < d.waypoints.size()) {
                const double dx = d.waypoints[next[i]].x - now[i].x;
                const double dy = d.waypoints[next[i]].y - now[i].y;
                const double far = pm::hypot(dx, dy) + 1e-9;
                c.a = 4.0 * dx / far + 0.2 * c.a;
                c.b = 4.0 * dy / far + 0.2 * c.b;
            }
            cmds.push_back(c);
            if (k % 5 == 0 && type.radio_range > 0.0 && now[i].status == AW_DRONE_ACTIVE) {
                msgs.push_back({++msg_id, d.id, -1, 0});
            }
        }
        ok(aw_send(w, msgs.data(), static_cast<int>(msgs.size())), w, "aw_send");
        ok(aw_step(w, cmds.data(), static_cast<int>(cmds.size())), w, "aw_step");

        put_list(out.truth, now, ok(aw_truth(w, now.data(), static_cast<int>(n)), w, "aw_truth"));
        put_list(out.observations, obs,
                 ok(aw_observations(w, obs.data(), static_cast<int>(n)), w, "aw_observations"));
        put_list(out.neighbours, seen,
                 ok(aw_neighbours(w, seen.data(), static_cast<int>(seen.size())), w,
                    "aw_neighbours"));
        put_list(out.ranges, ranges,
                 ok(aw_ranges(w, ranges.data(), static_cast<int>(beams)), w, "aw_ranges"));
        collect(w, s, next, out);
    }
    return out;
}

// Model 3, through the 3D functions: climbing and sinking on the way.
Hashes fly3(const std::string& text, uint64_t seed) {
    Scene scene(text, seed, 3);
    aw_world* w = scene.world;
    const aw::Scenario& s = scene.scenario;
    Hashes out;
    const size_t n = s.drones.size();
    const int count_n = static_cast<int>(n);
    size_t beams = 0;
    for (const aw::DroneSpec& d : s.drones) {
        beams += static_cast<size_t>(s.types[d.type].all_beams());
    }
    std::vector<aw_state3> now(n);
    std::vector<aw_obs3> obs(n);
    std::vector<aw_neighbour3> seen(n * n);
    std::vector<aw_range3> ranges(beams);
    std::vector<aw_ground_obs3> ground(n);
    std::vector<size_t> next(n, 0);
    int32_t msg_id = 0;
    for (int k = 0; k < 1500 && !ok(aw_done(w), w, "aw_done"); ++k) {
        ok(aw_truth3(w, now.data(), count_n), w, "aw_truth3");
        std::vector<aw_command3> cmds;
        std::vector<aw_radio_msg> msgs;
        for (size_t i = 0; i < n; ++i) {
            const aw::DroneSpec& d = s.drones[i];
            const aw::DroneType& type = s.types[d.type];
            const double phase = 0.01 * k + d.id;
            aw_command3 c{d.id, AW_CMD_VELOCITY3, 3.0 * pm::cos(phase),
                          3.0 * pm::sin(phase), 1.5 * pm::sin(0.7 * phase), 0.0};
            if (type.turn) {
                c = {d.id, AW_CMD_TURN3, 5.0, 0.6 * pm::sin(phase), pm::cos(phase), 0.0};
            } else if (next[i] < d.waypoints.size()) {
                const double dx = d.waypoints[next[i]].x - now[i].x;
                const double dy = d.waypoints[next[i]].y - now[i].y;
                const double far = pm::hypot(dx, dy) + 1e-9;
                c.a = 4.0 * dx / far + 0.2 * c.a;
                c.b = 4.0 * dy / far + 0.2 * c.b;
            }
            cmds.push_back(c);
            if (k % 5 == 0 && type.radio_range > 0.0 && now[i].status == AW_DRONE_ACTIVE) {
                msgs.push_back({++msg_id, d.id, -1, 0});
            }
        }
        ok(aw_send(w, msgs.data(), static_cast<int>(msgs.size())), w, "aw_send");
        const int count = static_cast<int>(cmds.size());
        if (s.ground.on && k % 2 == 0) {
            ok(aw_step_ground3(w, cmds.data(), count), w, "aw_step_ground3");
        } else {
            ok(aw_step3(w, cmds.data(), count), w, "aw_step3");
        }

        put_list(out.truth, now, ok(aw_truth3(w, now.data(), count_n), w, "aw_truth3"));
        put_list(out.observations, obs,
                 ok(aw_observations3(w, obs.data(), count_n), w, "aw_observations3"));
        put_list(out.neighbours, seen,
                 ok(aw_neighbours3(w, seen.data(), static_cast<int>(seen.size())), w,
                    "aw_neighbours3"));
        put_list(out.ranges, ranges,
                 ok(aw_ranges3(w, ranges.data(), static_cast<int>(beams)), w, "aw_ranges3"));
        // What the ground station has is a kind of observation.
        put_list(out.observations, ground,
                 ok(aw_ground_observations3(w, ground.data(), count_n), w,
                    "aw_ground_observations3"));
        collect(w, s, next, out);
    }
    return out;
}

/* ---- The list ------------------------------------------------------------ */

// The scene of test_unchanged.cpp with all that model 3 adds.
const char* const kTower = R"({"format":1,"name":"tower","world":{"width":60,"height":40,
"ceiling":25},"start_altitude":6,"time_limit":30,
"wind":{"steady":[1,0.5,0.1],"gust_strength":0.6,"zones":[{"shape":{"type":"rect","x":20,
"y":0,"w":10,"h":40},"wind":[0,1,-0.4],"z0":4,"z1":12}]},
"radio_zones":[{"shape":{"type":"rect","x":30,"y":0,"w":10,"h":40},"loss":0.5,"z1":9}],
"ground":{"x":2,"y":2,"z":1,"range":45,"loss":0.1,"delay":0.1},
"obstacles":[{"type":"rect","x":16,"y":4,"w":2,"h":14,"z1":4},
{"type":"rect","x":24,"y":18,"w":8,"h":8,"z0":6,"z1":8},
{"type":"polygon","points":[[38,8],[44,8],[41,15]]},
{"type":"polygon","z1":2,"points":[[40,24],[50,24],[50,34],[40,34]]}],
"drone_types":{"quad":{"radius":0.4,"range_rows":[-0.5,0,0.5],"range_down":true,
"range_up":true,"battery":{"hover_drain":0.01},"radio":{"range":25,"loss":0.1,"delay":0.05},
"sensors":{"position_rate":10,"position_drift":0.5,"velocity_bias":0.1,"heading_drift":0.01,
"neighbour_range":18,"neighbour_miss":0.05,
"range":{"beams":6,"p_short":0.02,"p_max":0.02,"p_rand":0.02}}},
"plane":{"commands":"turn","radius":0.5,"min_speed":3,"max_speed":8,
"sensors":{"neighbour_range":18},"radio":{"range":25}}},
"drones":[{"id":0,"type":"quad","x":6,"y":8,"z":3},{"id":1,"type":"quad","x":8,"y":20},
{"id":2,"type":"quad","x":28,"y":22,"z":12},{"id":3,"type":"quad","x":45,"y":29,"z":6},
{"id":4,"type":"quad","x":10,"y":30,"z":0},{"id":5,"type":"plane","x":20,"y":32,"z":15}],
"mission":{"waypoints":[{"drone":0,"x":30,"y":10,"z":7,"radius":1.5},
{"drone":1,"x":28,"y":22,"z":3,"radius":1},{"drone":2,"x":6,"y":6,"radius":1}]},
"faults":[{"at":2,"drone":2,"fault":"drone_failure"},
{"at":3,"drone":0,"fault":"motor_weak","strength":0.6,"duration":2},
{"chance_per_s":0.1,"drone":"all","fault":"baro_drift","duration":2},
{"chance_per_s":0.1,"drone":"any","fault":"range_burst","beam":7,"duration":1}],
"end":{"on_mission_done":false}})";

struct Flight {
    int model;
    const char* name;
    uint64_t seed;
};

const Flight kFlights[] = {
    {1, "one-drone-waypoint", 1}, {1, "swarm-crossing", 1},   {1, "swarm-crossing", 12345},
    {1, "flock-20", 1},           {1, "flock-20", 12345},     {1, "formation-turn-6", 1},
    {1, "obstacle-slalom", 1},

    {2, "one-drone-waypoint", 1}, {2, "swarm-crossing", 1},   {2, "swarm-crossing", 12345},
    {2, "flock-20", 1},           {2, "flock-20", 12345},     {2, "formation-turn-6", 1},
    {2, "obstacle-slalom", 1},    {2, "windy-crossing", 1},   {2, "faults-flock", 1},
    {2, "ground-fleet", 1},

    {3, "one-drone-waypoint", 1}, {3, "swarm-crossing", 1},   {3, "swarm-crossing", 12345},
    {3, "flock-20", 1},           {3, "flock-20", 12345},     {3, "formation-turn-6", 1},
    {3, "obstacle-slalom", 1},    {3, "windy-crossing", 1},   {3, "faults-flock", 1},
    {3, "ground-fleet", 1},       {3, "tower", 1},            {3, "tower", 12345},
};

// Line endings removed, so that a Windows checkout reads the same text.
std::string without_cr(const std::string& text) {
    std::string s;
    for (const char c : text) {
        if (c != '\r') s += c;
    }
    return s;
}

std::string read_scenario(const std::string& folder, const std::string& name) {
    const std::string path = folder + "/" + name + ".json";
    std::ifstream file(path, std::ios::binary);
    std::stringstream text;
    text << file.rdbuf();
    if (!file || text.str().empty()) {
        std::fprintf(stderr, "flights: cannot read %s\n", path.c_str());
        std::exit(1);
    }
    return without_cr(text.str());
}

// scenarios/ next to the v3 folder this file lives in.
std::string default_folder() {
    const std::string here = __FILE__;
    const size_t at = here.rfind("v3");
    return (at == std::string::npos ? std::string() : here.substr(0, at)) + "scenarios";
}

}  // namespace

int main(int argc, char** argv) {
    const std::string folder = argc > 1 ? argv[1] : default_folder();
    std::printf("{");
    bool first = true;
    for (const Flight& f : kFlights) {
        const bool tower = std::string(f.name) == "tower";
        const std::string text = tower ? without_cr(kTower) : read_scenario(folder, f.name);
        Hashes h = f.model == 3 ? fly3(text, f.seed) : fly2(text, f.seed, f.model);
        for (const char c : text) h.file.bytes(static_cast<unsigned char>(c), 1);
        std::printf("%s\n\"m%d/%s/%" PRIu64 "\": {", first ? "" : ",", f.model, f.name, f.seed);
        first = false;
        const struct {
            const char* kind;
            const Hash& hash;
        } kinds[] = {{"file", h.file},
                     {"truth", h.truth},
                     {"observations", h.observations},
                     {"neighbours", h.neighbours},
                     {"messages", h.messages},
                     {"events", h.events},
                     {"ranges", h.ranges}};
        for (const auto& k : kinds) {
            std::printf("%s\"%s\": \"%016" PRIx64 "\"", &k == kinds ? "" : ", ", k.kind,
                        k.hash.h);
        }
        std::printf("}");
    }
    std::printf("\n}\n");
    return 0;
}
