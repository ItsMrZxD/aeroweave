// "Old scenarios unchanged" (docs/m4-spec.md section 2): every M1/M3 scenario,
// flown with a fixed command sequence on engine model 1, must give exactly the
// frames the M3 engine gave. The expected values below were recorded from the M3
// build. The same flights on model 2 are pinned too (kModel2), and 3D flights on
// model 3 through the 3D structs (kModel3).
//
// They hold for the compiler and flags in build.ps1 (elsewhere, see hash_report
// below). A changed scenario file also changes them; the file hash tells the two
// cases apart.
#include <cinttypes>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "test.h"

namespace aw_test {
namespace {

struct Hash {  // FNV-1a, 64 bit
    uint64_t h = 0xCBF29CE484222325ULL;

    void bytes(const void* data, size_t size) {
        const unsigned char* p = static_cast<const unsigned char*>(data);
        for (size_t i = 0; i < size; ++i) {
            h ^= p[i];
            h *= 0x100000001B3ULL;
        }
    }
    template <class T>
    void list(const std::vector<T>& v) {
        if (!v.empty()) bytes(v.data(), v.size() * sizeof(T));
    }
};

struct Result {
    uint64_t file;    // the scenario text, line endings ignored
    uint64_t truth;   // truth frames, every control step
    uint64_t others;  // observations, neighbours, messages, events
};

// scenarios/<name>.json next to the core folder this file lives in.
std::string read_scenario(const std::string& name) {
    const std::string here = __FILE__;
    const size_t at = here.rfind("core");
    const std::string root = at == std::string::npos ? std::string() : here.substr(0, at);
    std::ifstream file(root + "scenarios/" + name + ".json", std::ios::binary);
    std::stringstream text;
    text << file.rdbuf();
    std::string s;
    for (const char c : text.str()) {
        if (c != '\r') s += c;
    }
    return s;
}

Result fly(const std::string& name, uint64_t seed, int model) {
    const std::string json = read_scenario(name);
    CHECK(!json.empty());
    Hash file, frames, others;
    file.bytes(json.data(), json.size());
    if (json.empty()) return {file.h, frames.h, others.h};

    // The model is forced here, not in the scenario file (the file hash is of
    // the text as it is).
    const std::string key = "{\"model\": " + std::to_string(model) + ",";
    aw::World w = make_world(with(json, "{", key), seed);
    CHECK(w.scenario().model == model);
    const size_t n = w.drone_count();
    int32_t msg_id = 0;
    for (int k = 0; k < 4000 && !w.done(); ++k) {
        const std::vector<aw_state> now = truth(w);
        std::vector<aw_command> cmds;
        std::vector<aw_radio_msg> msgs;
        for (size_t i = 0; i < n; ++i) {
            const aw::DroneSpec& d = w.scenario().drones[i];
            const aw::DroneType& type = w.scenario().types[d.type];
            const double phase = 0.01 * k + d.id;
            aw_command c{d.id, AW_CMD_VELOCITY, 3.0 * std::cos(phase), 3.0 * std::sin(phase)};
            const size_t next = static_cast<size_t>(w.state().next_waypoint[i]);
            if (type.turn) {
                c = {d.id, AW_CMD_TURN, 5.0, 0.6 * std::sin(phase)};
            } else if (next < d.waypoints.size()) {
                const double dx = d.waypoints[next].x - now[i].x;
                const double dy = d.waypoints[next].y - now[i].y;
                const double far = std::hypot(dx, dy) + 1e-9;
                c.a = 4.0 * dx / far + 0.2 * c.a;
                c.b = 4.0 * dy / far + 0.2 * c.b;
            }
            cmds.push_back(c);
            if (k % 5 == 0 && type.radio_range > 0.0 && now[i].status == AW_DRONE_ACTIVE) {
                msgs.push_back({++msg_id, d.id, -1, 0});
            }
        }
        std::string error;
        CHECK(w.send(msgs.data(), static_cast<int>(msgs.size()), error) == AW_OK);
        CHECK(w.step(cmds.data(), static_cast<int>(cmds.size()), error) == AW_OK);

        frames.list(truth(w));
        others.list(observe(w));
        others.list(w.neighbours());
        aw_radio_msg m;
        while (w.received(&m, 1) == 1) others.bytes(&m, sizeof(m));
        for (aw_event e : drain(w)) {
            // M4 gives "drone lost" a value (why); in M3 it was always 0.
            if (e.type == AW_EV_DRONE_LOST) e.value = 0.0;
            others.bytes(&e, sizeof(e));
        }
    }
    return {file.h, frames.h, others.h};
}

struct Expected {
    const char* name;
    uint64_t seed;
    Result result;
};

// Recorded from the M3 build (commit 18a8e9f engine sources). File hashes updated in M5
// after scenario tags were added; truth and other hashes unchanged.
const Expected kExpected[] = {
    {"one-drone-waypoint", 1,
     {0xCFB9AF92FA541A0BULL, 0x3AA8D0E8DCC74EB2ULL, 0xFAD768350ED2D923ULL}},
    {"swarm-crossing", 1,
     {0x973F0B67D13944A3ULL, 0xEA3A6BD0409C42B1ULL, 0x2D62E4AADBCC368AULL}},
    {"swarm-crossing", 12345,
     {0x973F0B67D13944A3ULL, 0xEA3A6BD0409C42B1ULL, 0x8AD3EFEE90B60624ULL}},
    {"flock-20", 1,
     {0x152A1CE27BAC1F96ULL, 0xAD5529591B6C5F97ULL, 0x59A912B285F75C70ULL}},
    {"flock-20", 12345,
     {0x152A1CE27BAC1F96ULL, 0xAD5529591B6C5F97ULL, 0xF9777A8DB686992EULL}},
    {"formation-turn-6", 1,
     {0x02684DB2171B83ECULL, 0xDCF05C8BAA405FEBULL, 0xCD940820CFE698C4ULL}},
    {"obstacle-slalom", 1,
     {0xFC747412542331B9ULL, 0x29B5E03870D2A009ULL, 0xF1E05B9256CD0A08ULL}},
};

// Recorded from engine 0.2.0, model 2. The last three have wind, random faults
// and a ground station.
const Expected kModel2[] = {
    {"one-drone-waypoint", 1,
     {0xCFB9AF92FA541A0BULL, 0x3AA8D0E8DCC74EB2ULL, 0xFAD768350ED2D923ULL}},
    {"swarm-crossing", 1,
     {0x973F0B67D13944A3ULL, 0xEA3A6BD0409C42B1ULL, 0x1102C8A919099792ULL}},
    {"swarm-crossing", 12345,
     {0x973F0B67D13944A3ULL, 0xEA3A6BD0409C42B1ULL, 0xC905CCCCC66877B1ULL}},
    {"flock-20", 1,
     {0x152A1CE27BAC1F96ULL, 0xAD5529591B6C5F97ULL, 0xA7D16AE64741C9EAULL}},
    {"flock-20", 12345,
     {0x152A1CE27BAC1F96ULL, 0xAD5529591B6C5F97ULL, 0x54F7F403AE4E7E34ULL}},
    {"formation-turn-6", 1,
     {0x02684DB2171B83ECULL, 0xDCF05C8BAA405FEBULL, 0x27BE61F5FB514233ULL}},
    {"obstacle-slalom", 1,
     {0xFC747412542331B9ULL, 0x29B5E03870D2A009ULL, 0xF1E05B9256CD0A08ULL}},
    {"windy-crossing", 1,
     {0xA96912313B9AAA8BULL, 0xF4B9D945E5565E71ULL, 0x0EDC0F8C97853CBEULL}},
    {"faults-flock", 1,
     {0xE8A36B3A84861019ULL, 0xD8D778499AB1BD57ULL, 0xA14262735C452158ULL}},
    {"ground-fleet", 1,
     {0x8A87B2F224C19F77ULL, 0xF7542525C27363A8ULL, 0xFD2C83D1D1C397B3ULL}},
};

// A scene with all that model 3 adds, flown beside the scenario files.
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

// The same kind of flight through the 3D functions: climbing and sinking while
// heading for the waypoints.
Result fly3(const std::string& name, uint64_t seed) {
    const bool inline_scene = name == "tower";
    const std::string json = inline_scene ? std::string(kTower) : read_scenario(name);
    CHECK(!json.empty());
    Hash file, frames, others;
    file.bytes(json.data(), json.size());
    if (inline_scene) file = Hash{};  // its line endings are this file's
    if (json.empty()) return {file.h, frames.h, others.h};

    aw::World w = make_world(with(json, "{", "{\"model\": 3,"), seed);
    CHECK(w.scenario().model == 3);
    const size_t n = w.drone_count();
    int32_t msg_id = 0;
    for (int k = 0; k < 1500 && !w.done(); ++k) {
        std::vector<aw_state3> now(n);
        w.truth3(now.data());
        std::vector<aw_command3> cmds;
        std::vector<aw_radio_msg> msgs;
        for (size_t i = 0; i < n; ++i) {
            const aw::DroneSpec& d = w.scenario().drones[i];
            const aw::DroneType& type = w.scenario().types[d.type];
            const double phase = 0.01 * k + d.id;
            aw_command3 c{d.id, AW_CMD_VELOCITY3, 3.0 * std::cos(phase),
                          3.0 * std::sin(phase), 1.5 * std::sin(0.7 * phase), 0.0};
            const size_t next = static_cast<size_t>(w.state().next_waypoint[i]);
            if (type.turn) {
                c = {d.id, AW_CMD_TURN3, 5.0, 0.6 * std::sin(phase), std::cos(phase), 0.0};
            } else if (next < d.waypoints.size()) {
                const double dx = d.waypoints[next].x - now[i].x;
                const double dy = d.waypoints[next].y - now[i].y;
                const double far = std::hypot(dx, dy) + 1e-9;
                c.a = 4.0 * dx / far + 0.2 * c.a;
                c.b = 4.0 * dy / far + 0.2 * c.b;
            }
            cmds.push_back(c);
            if (k % 5 == 0 && type.radio_range > 0.0 && now[i].status == AW_DRONE_ACTIVE) {
                msgs.push_back({++msg_id, d.id, -1, 0});
            }
        }
        std::string error;
        CHECK(w.send(msgs.data(), static_cast<int>(msgs.size()), error) == AW_OK);
        const int count = static_cast<int>(cmds.size());
        if (w.scenario().ground.on && k % 2 == 0) {
            CHECK(w.step_ground3(cmds.data(), count, error) == AW_OK);
        } else {
            CHECK(w.step3(cmds.data(), count, error) == AW_OK);
        }

        w.truth3(now.data());
        frames.list(now);
        std::vector<aw_obs3> obs(n);
        w.observations3(obs.data());
        others.list(obs);
        std::vector<aw_neighbour3> seen(w.neighbours().size());
        w.neighbours3(seen.data());
        others.list(seen);
        std::vector<aw_range3> beams(w.ranges().size());
        w.ranges3(beams.data());
        others.list(beams);
        std::vector<aw_ground_obs3> ground(n);
        w.ground_observations3(ground.data());
        others.list(ground);
        aw_radio_msg m;
        while (w.received(&m, 1) == 1) others.bytes(&m, sizeof(m));
        for (const aw_event& e : drain(w)) others.bytes(&e, sizeof(e));
    }
    return {file.h, frames.h, others.h};
}

// Recorded from engine 0.3.0, model 3.
const Expected kModel3[] = {
    {"one-drone-waypoint", 1,
     {0xCFB9AF92FA541A0BULL, 0xB3B1798B208902B3ULL, 0xF5D169A2D491FDCFULL}},
    {"swarm-crossing", 1,
     {0x973F0B67D13944A3ULL, 0xC24D9C62B5A9F8F3ULL, 0x590717011B324961ULL}},
    {"swarm-crossing", 12345,
     {0x973F0B67D13944A3ULL, 0xC24D9C62B5A9F8F3ULL, 0xD624D556A950E5C2ULL}},
    {"flock-20", 1,
     {0x152A1CE27BAC1F96ULL, 0x77454AFE24332005ULL, 0x49E0C28D21AFFED1ULL}},
    {"flock-20", 12345,
     {0x152A1CE27BAC1F96ULL, 0x77454AFE24332005ULL, 0x4724A464F4DA9EB9ULL}},
    {"formation-turn-6", 1,
     {0x02684DB2171B83ECULL, 0x80DD4A726B2E9A58ULL, 0x291E48343CAA4570ULL}},
    {"obstacle-slalom", 1,
     {0xFC747412542331B9ULL, 0x98F367A58DA9CE60ULL, 0xC321C66924AB7D19ULL}},
    {"windy-crossing", 1,
     {0xA96912313B9AAA8BULL, 0x0592F6BC197DD3A6ULL, 0x56B16B835B6A0111ULL}},
    {"faults-flock", 1,
     {0xE8A36B3A84861019ULL, 0xBD3590C53AAB419CULL, 0xB01F3A0EB5479492ULL}},
    {"ground-fleet", 1,
     {0x8A87B2F224C19F77ULL, 0x5AA0C06F91875908ULL, 0x940AB564C9EE246BULL}},
    {"tower", 1,
     {0xCBF29CE484222325ULL, 0xCB5397A1B3D851CFULL, 0x73757C1C2CD4243EULL}},
    {"tower", 12345,
     {0xCBF29CE484222325ULL, 0xF8F7F7B1AFB4D858ULL, 0x1A004FA0CE198DE0ULL}},
};

// AW_HASH_REPORT=1: on another platform or compiler the flight hashes may
// differ (byte-identical runs are promised for one binary on one platform), so
// they are reported instead of failing. The scenario file hash always counts.
bool hash_report() {
    const char* value = std::getenv("AW_HASH_REPORT");
    return value != nullptr && std::string(value) == "1";
}

template <size_t N>
void check_pinned(const Expected (&list)[N], int model) {
    for (const Expected& e : list) {
        const Result r = model == 3 ? fly3(e.name, e.seed) : fly(e.name, e.seed, model);
        const bool same = r.file == e.result.file && r.truth == e.result.truth &&
                          r.others == e.result.others;
        if (!same) {
            std::printf("  {\"%s\", %" PRIu64 ", {0x%016" PRIX64 "ULL, 0x%016" PRIX64
                        "ULL, 0x%016" PRIX64 "ULL}},%s\n",
                        e.name, e.seed, r.file, r.truth, r.others,
                        r.file != e.result.file ? "  (scenario file differs)" : "");
        }
        if (!hash_report()) {
            CHECK(same);
            continue;
        }
        CHECK(r.file == e.result.file);
        const auto report = [&](const char* what, uint64_t expected, uint64_t got) {
            if (expected == got) return;
            std::printf("HASH-MISMATCH cpp/%s/seed%" PRIu64 "/model%d/%s expected %016" PRIX64
                        " got %016" PRIX64 "\n",
                        e.name, e.seed, model, what, expected, got);
        };
        report("truth", e.result.truth, r.truth);
        report("others", e.result.others, r.others);
    }
}

void test_old_scenarios_unchanged() { check_pinned(kExpected, 1); }

void test_model2_pinned() { check_pinned(kModel2, 2); }

void test_model3_pinned() { check_pinned(kModel3, 3); }

}  // namespace

std::vector<Test> unchanged_tests() {
    return {{"old_scenarios_unchanged", test_old_scenarios_unchanged},
            {"model2_pinned", test_model2_pinned},
            {"model3_pinned", test_model3_pinned}};
}

}  // namespace aw_test
