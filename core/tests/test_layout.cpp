// Writes build/struct_layout.json: sizeof and offsetof of every field of every
// struct in aeroweave.h, as this compiler lays them out. tests/test_capi.py
// compares it with the generated ctypes structs (it also fails if a struct or
// field is missing here).
//
// It runs before main(), so it needs no entry in test_main.cpp. A failed check
// still counts towards the exit code.
#include <cstddef>
#include <cstdio>
#include <string>

#include "test.h"

namespace {

struct Field {
    const char* name;
    size_t offset, size;
};

#define F(type, field) {#field, offsetof(type, field), sizeof(type::field)}

template <size_t N>
void add(std::string& json, const char* name, size_t size, const Field (&fields)[N]) {
    if (!json.empty()) json += ",\n";
    json += "  \"" + std::string(name) + "\": {\"size\": " + std::to_string(size) +
            ", \"fields\": {";
    for (size_t i = 0; i < N; ++i) {
        json += std::string(i ? ", " : "") + "\"" + fields[i].name +
                "\": {\"offset\": " + std::to_string(fields[i].offset) +
                ", \"size\": " + std::to_string(fields[i].size) + "}";
    }
    json += "}}";
}

#define STRUCT(type, ...)                       \
    do {                                        \
        const Field fields[] = {__VA_ARGS__};   \
        add(json, #type, sizeof(type), fields); \
    } while (false)

bool write_layout() {
    std::string json;
    STRUCT(aw_command, F(aw_command, drone_id), F(aw_command, kind), F(aw_command, a),
           F(aw_command, b));
    STRUCT(aw_obs, F(aw_obs, drone_id), F(aw_obs, flags), F(aw_obs, x), F(aw_obs, y),
           F(aw_obs, vx), F(aw_obs, vy), F(aw_obs, heading), F(aw_obs, battery));
    STRUCT(aw_state, F(aw_state, drone_id), F(aw_state, status), F(aw_state, x),
           F(aw_state, y), F(aw_state, vx), F(aw_state, vy), F(aw_state, heading),
           F(aw_state, radius), F(aw_state, battery));
    STRUCT(aw_event, F(aw_event, time), F(aw_event, type), F(aw_event, drone_id),
           F(aw_event, other_id), F(aw_event, pad), F(aw_event, value));
    STRUCT(aw_neighbour, F(aw_neighbour, observer_id), F(aw_neighbour, other_id),
           F(aw_neighbour, dx), F(aw_neighbour, dy), F(aw_neighbour, dvx),
           F(aw_neighbour, dvy), F(aw_neighbour, heading));
    STRUCT(aw_radio_msg, F(aw_radio_msg, msg_id), F(aw_radio_msg, from_id),
           F(aw_radio_msg, to_id), F(aw_radio_msg, pad));
    STRUCT(aw_range, F(aw_range, drone_id), F(aw_range, beam), F(aw_range, angle),
           F(aw_range, distance));
    STRUCT(aw_fault, F(aw_fault, kind), F(aw_fault, drone_id), F(aw_fault, beam),
           F(aw_fault, pad), F(aw_fault, duration), F(aw_fault, strength));
    STRUCT(aw_ground_obs, F(aw_ground_obs, obs), F(aw_ground_obs, age));
    STRUCT(aw_radio_outcome, F(aw_radio_outcome, sent), F(aw_radio_outcome, done),
           F(aw_radio_outcome, link), F(aw_radio_outcome, msg_id),
           F(aw_radio_outcome, from_id), F(aw_radio_outcome, to_id),
           F(aw_radio_outcome, outcome), F(aw_radio_outcome, cause));
    STRUCT(aw_command3, F(aw_command3, drone_id), F(aw_command3, kind), F(aw_command3, a),
           F(aw_command3, b), F(aw_command3, c), F(aw_command3, d));
    STRUCT(aw_state3, F(aw_state3, drone_id), F(aw_state3, status), F(aw_state3, x),
           F(aw_state3, y), F(aw_state3, z), F(aw_state3, vx), F(aw_state3, vy),
           F(aw_state3, vz), F(aw_state3, heading), F(aw_state3, tilt), F(aw_state3, thrust),
           F(aw_state3, radius), F(aw_state3, battery));
    STRUCT(aw_obs3, F(aw_obs3, drone_id), F(aw_obs3, flags), F(aw_obs3, x), F(aw_obs3, y),
           F(aw_obs3, z), F(aw_obs3, vx), F(aw_obs3, vy), F(aw_obs3, vz),
           F(aw_obs3, heading), F(aw_obs3, battery), F(aw_obs3, altitude));
    STRUCT(aw_neighbour3, F(aw_neighbour3, observer_id), F(aw_neighbour3, other_id),
           F(aw_neighbour3, dx), F(aw_neighbour3, dy), F(aw_neighbour3, dz),
           F(aw_neighbour3, dvx), F(aw_neighbour3, dvy), F(aw_neighbour3, dvz),
           F(aw_neighbour3, heading));
    STRUCT(aw_range3, F(aw_range3, drone_id), F(aw_range3, beam), F(aw_range3, angle),
           F(aw_range3, elevation), F(aw_range3, distance));
    STRUCT(aw_ground_obs3, F(aw_ground_obs3, obs), F(aw_ground_obs3, age));
    STRUCT(aw_imu_reading3, F(aw_imu_reading3, drone_id), F(aw_imu_reading3, flags),
           F(aw_imu_reading3, ax), F(aw_imu_reading3, ay), F(aw_imu_reading3, az),
           F(aw_imu_reading3, roll_rate), F(aw_imu_reading3, pitch_rate),
           F(aw_imu_reading3, yaw_rate));
    STRUCT(aw_state4, F(aw_state4, drone_id), F(aw_state4, status), F(aw_state4, qw),
           F(aw_state4, qx), F(aw_state4, qy), F(aw_state4, qz), F(aw_state4, wx),
           F(aw_state4, wy), F(aw_state4, wz), F(aw_state4, rotor0), F(aw_state4, rotor1),
           F(aw_state4, rotor2), F(aw_state4, rotor3), F(aw_state4, rotor4),
           F(aw_state4, rotor5), F(aw_state4, rotor6), F(aw_state4, rotor7),
           F(aw_state4, voltage), F(aw_state4, power), F(aw_state4, wake));

    // build.ps1 compiles with full paths, so __FILE__ leads to the repo root
    // wherever the tests are started from.
    std::string root = __FILE__;
    for (int up = 0; up < 3; ++up) {  // file, tests, core
        const size_t slash = root.find_last_of("/\\");
        root.erase(slash == std::string::npos ? 0 : slash);
    }
    const std::string path = (root.empty() ? "" : root + "/") + "build/struct_layout.json";

    std::FILE* out = std::fopen(path.c_str(), "wb");
    if (!out) return false;
    const std::string text = "{\n" + json + "\n}\n";
    const bool written = std::fwrite(text.data(), 1, text.size(), out) == text.size();
    return std::fclose(out) == 0 && written;
}

const bool g_layout_written = [] {
    aw_test::g_test = "struct_layout";
    const bool ok = write_layout();
    CHECK(ok && "could not write build/struct_layout.json");
    return ok;
}();

}  // namespace
