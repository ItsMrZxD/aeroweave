// AEROWEAVE C API (core/include/aeroweave.h): a thin layer over aw::World.
// Every entry point catches exceptions: the engine must never crash the Python process.

#include "aeroweave.h"

#include <climits>
#include <cstdlib>  // also brings the C library's own macros
#include <cstring>
#include <new>
#include <string>
#include <utility>
#include <vector>

#include "scenario.h"
#include "world.h"

#define AW_STRING2(x) #x
#define AW_STRING(x) AW_STRING2(x)
#if defined(__EMSCRIPTEN__)
#  include <emscripten/version.h>
#  ifndef __EMSCRIPTEN_MAJOR__  // the older names
#    define __EMSCRIPTEN_MAJOR__ __EMSCRIPTEN_major__
#    define __EMSCRIPTEN_MINOR__ __EMSCRIPTEN_minor__
#    define __EMSCRIPTEN_TINY__ __EMSCRIPTEN_tiny__
#  endif
#  define AW_C_RUNTIME "emscripten " AW_STRING(__EMSCRIPTEN_MAJOR__) "." \
       AW_STRING(__EMSCRIPTEN_MINOR__) "." AW_STRING(__EMSCRIPTEN_TINY__)
#elif defined(__GLIBC__)
#  define AW_C_RUNTIME "glibc " AW_STRING(__GLIBC__) "." AW_STRING(__GLIBC_MINOR__)
#elif defined(_UCRT)
#  define AW_C_RUNTIME "ucrt"
#elif defined(_WIN32)
#  define AW_C_RUNTIME "msvcrt"
#else
#  define AW_C_RUNTIME "unknown C runtime"
#endif

namespace {

const char* const kEngineVersion = "0.4.0";

// Error from the last failed aw_create (no world exists to hold it).
thread_local std::string g_create_error;

void set_error(std::string& dst, const char* message) noexcept {
    try {
        dst = message;
    } catch (...) {
        dst.clear();
    }
}

}  // namespace

struct aw_world {
    aw::World   world;
    std::string last_error;

    aw_world(aw::Scenario scenario, uint64_t seed, bool cheat)
        : world(std::move(scenario), seed, cheat) {}
};

namespace {

// Runs body() for a world. Turns a NULL world and any exception into error codes.
template <class Body>
int guarded(aw_world* w, Body body) noexcept {
    if (!w) return AW_ERR_INVALID_ARG;
    try {
        return body();
    } catch (const std::bad_alloc&) {
        set_error(w->last_error, "out of memory");
    } catch (...) {
        set_error(w->last_error, "internal error");
    }
    return AW_ERR_INTERNAL;
}

int fail(aw_world* w, int code, const std::string& message) {
    w->last_error = message;
    return code;
}

// Shared checks for the calls that write one entry per drone.
template <class T>
int per_drone(aw_world* w, const char* fn, T* out, int max,
              void (aw::World::*write)(T*) const) noexcept {
    return guarded(w, [&]() -> int {
        if (!out || max < 0) {
            return fail(w, AW_ERR_INVALID_ARG, std::string(fn) + ": bad output buffer");
        }
        const int count = static_cast<int>(w->world.drone_count());
        if (max < count) {
            return fail(w, AW_ERR_BUFFER_TOO_SMALL,
                        std::string(fn) + ": buffer holds " + std::to_string(max) +
                            " entries, need " + std::to_string(count));
        }
        (w->world.*write)(out);
        return count;
    });
}

// The calls that write one entry per neighbour or beam.
template <class T>
int per_reading(aw_world* w, const char* fn, T* out, int max, size_t count,
                void (aw::World::*write)(T*) const) {
    if (max < 0 || (max > 0 && !out)) {
        return fail(w, AW_ERR_INVALID_ARG, std::string(fn) + ": bad output buffer");
    }
    if (static_cast<size_t>(max) < count) {
        return fail(w, AW_ERR_BUFFER_TOO_SMALL,
                    std::string(fn) + ": buffer holds " + std::to_string(max) +
                        " entries, need " + std::to_string(count));
    }
    if (count > 0) (w->world.*write)(out);
    return static_cast<int>(count);
}

}  // namespace

extern "C" {

AW_API int aw_api_version(void) { return AW_API_VERSION; }

AW_API const char* aw_engine_version(void) { return kEngineVersion; }

AW_API const char* aw_build_info(void) {
#if defined(__GNUC__) && !defined(__clang__)
    return "g++ " __VERSION__ " -std=c++17 -O2 -ffp-contract=off, " AW_C_RUNTIME;
#else
    return "unknown compiler, " AW_C_RUNTIME;
#endif
}

AW_API aw_world* aw_create(const char* scenario_json, uint64_t seed, int cheat) {
    try {
        if (!scenario_json) {
            g_create_error = "aw_create: scenario_json is NULL";
            return nullptr;
        }
        aw_world* w = new aw_world(aw::load_scenario(scenario_json), seed, cheat != 0);
        g_create_error.clear();
        return w;
    } catch (const aw::ScenarioError& e) {
        set_error(g_create_error, e.what());
    } catch (const std::bad_alloc&) {
        set_error(g_create_error, "aw_create: out of memory");
    } catch (...) {
        set_error(g_create_error, "aw_create: internal error");
    }
    return nullptr;
}

AW_API int aw_model_version(const aw_world* w) {
    return w ? w->world.scenario().model : AW_ERR_INVALID_ARG;
}

AW_API void aw_destroy(aw_world* w) { delete w; }

AW_API int aw_step(aw_world* w, const aw_command* cmds, int n) {
    return guarded(w, [&]() -> int {
        std::string error;
        const int code = w->world.step(cmds, n, error);
        return code == AW_OK ? code : fail(w, code, error);
    });
}

AW_API int aw_observations(aw_world* w, aw_obs* out, int max) {
    return per_drone(w, "aw_observations", out, max, &aw::World::observations);
}

AW_API int aw_truth(aw_world* w, aw_state* out, int max) {
    return per_drone(w, "aw_truth", out, max, &aw::World::truth);
}

AW_API int aw_events(aw_world* w, aw_event* out, int max) {
    return guarded(w, [&]() -> int {
        if (max < 0 || (max > 0 && !out)) {
            return fail(w, AW_ERR_INVALID_ARG, "aw_events: bad output buffer");
        }
        return w->world.events(out, max);
    });
}

AW_API double aw_time(aw_world* w) { return w ? w->world.time() : -1.0; }

AW_API int aw_done(aw_world* w) {
    return guarded(w, [&] { return w->world.done() ? 1 : 0; });
}

AW_API int aw_neighbours(aw_world* w, aw_neighbour* out, int max) {
    return guarded(w, [&]() -> int {
        if (max < 0 || (max > 0 && !out)) {
            return fail(w, AW_ERR_INVALID_ARG, "aw_neighbours: bad output buffer");
        }
        const std::vector<aw_neighbour>& list = w->world.neighbours();
        if (static_cast<size_t>(max) < list.size()) {
            return fail(w, AW_ERR_BUFFER_TOO_SMALL,
                        "aw_neighbours: buffer holds " + std::to_string(max) +
                            " entries, need " + std::to_string(list.size()));
        }
        if (!list.empty()) std::memcpy(out, list.data(), list.size() * sizeof(aw_neighbour));
        return static_cast<int>(list.size());
    });
}

AW_API int aw_send(aw_world* w, const aw_radio_msg* msgs, int n) {
    return guarded(w, [&]() -> int {
        std::string error;
        const int code = w->world.send(msgs, n, error);
        return code == AW_OK ? code : fail(w, code, error);
    });
}

AW_API int aw_received(aw_world* w, aw_radio_msg* out, int max) {
    return guarded(w, [&]() -> int {
        if (max < 0 || (max > 0 && !out)) {
            return fail(w, AW_ERR_INVALID_ARG, "aw_received: bad output buffer");
        }
        return w->world.received(out, max);
    });
}

AW_API int aw_radio_outcomes(aw_world* w, aw_radio_outcome* out, int max) {
    return guarded(w, [&]() -> int {
        if (max < 0 || (max > 0 && !out)) {
            return fail(w, AW_ERR_INVALID_ARG, "aw_radio_outcomes: bad output buffer");
        }
        return w->world.radio_outcomes(out, max);
    });
}

AW_API int aw_set_outcome_detail(aw_world* w, int level) {
    return guarded(w, [&]() -> int {
        std::string error;
        const int code = w->world.set_outcome_detail(level, error);
        return code == AW_OK ? code : fail(w, code, error);
    });
}

AW_API int aw_out_of_range_counts(aw_world* w, int64_t* out, int max) {
    return per_drone(w, "aw_out_of_range_counts", out, max, &aw::World::out_of_range_counts);
}

AW_API int aw_ranges(aw_world* w, aw_range* out, int max) {
    return guarded(w, [&]() -> int {
        if (max < 0 || (max > 0 && !out)) {
            return fail(w, AW_ERR_INVALID_ARG, "aw_ranges: bad output buffer");
        }
        const std::vector<aw_range>& list = w->world.ranges();
        if (static_cast<size_t>(max) < list.size()) {
            return fail(w, AW_ERR_BUFFER_TOO_SMALL,
                        "aw_ranges: buffer holds " + std::to_string(max) + " entries, need " +
                            std::to_string(list.size()));
        }
        if (!list.empty()) std::memcpy(out, list.data(), list.size() * sizeof(aw_range));
        return static_cast<int>(list.size());
    });
}

AW_API int aw_inject(aw_world* w, const aw_fault* f) {
    return guarded(w, [&]() -> int {
        std::string error;
        const int code = w->world.inject(f, error);
        return code == AW_OK ? code : fail(w, code, error);
    });
}

AW_API int aw_override(aw_world* w, int kind, int32_t drone_id, int on) {
    return guarded(w, [&]() -> int {
        std::string error;
        const int code = w->world.set_override(kind, drone_id, on != 0, error);
        return code == AW_OK ? code : fail(w, code, error);
    });
}

AW_API int aw_step_ground(aw_world* w, const aw_command* cmds, int n) {
    return guarded(w, [&]() -> int {
        std::string error;
        const int code = w->world.step_ground(cmds, n, error);
        return code == AW_OK ? code : fail(w, code, error);
    });
}

AW_API int aw_ground_observations(aw_world* w, aw_ground_obs* out, int max) {
    return per_drone(w, "aw_ground_observations", out, max, &aw::World::ground_observations);
}

AW_API int aw_snapshot(aw_world* w, void* buf, int size) {
    return guarded(w, [&]() -> int {
        if (buf && size < 0) return fail(w, AW_ERR_INVALID_ARG, "aw_snapshot: bad size");
        const std::vector<uint8_t> bytes = w->world.snapshot();
        if (bytes.size() > static_cast<size_t>(INT_MAX)) {
            return fail(w, AW_ERR_INTERNAL, "aw_snapshot: state is too large");
        }
        const int need = static_cast<int>(bytes.size());
        if (!buf) return need;
        if (size < need) {
            return fail(w, AW_ERR_BUFFER_TOO_SMALL,
                        "aw_snapshot: buffer holds " + std::to_string(size) + " bytes, need " +
                            std::to_string(need));
        }
        std::memcpy(buf, bytes.data(), bytes.size());
        return need;
    });
}

AW_API int aw_restore(aw_world* w, const void* buf, int size) {
    return guarded(w, [&]() -> int {
        if (!buf || size < 0) return fail(w, AW_ERR_INVALID_ARG, "aw_restore: bad buffer");
        std::string error;
        if (!w->world.restore(buf, static_cast<size_t>(size), error)) {
            return fail(w, AW_ERR_INVALID_ARG, error);
        }
        return AW_OK;
    });
}

AW_API int aw_step3(aw_world* w, const aw_command3* cmds, int n) {
    return guarded(w, [&]() -> int {
        std::string error;
        const int code = w->world.step3(cmds, n, error);
        return code == AW_OK ? code : fail(w, code, error);
    });
}

AW_API int aw_step_ground3(aw_world* w, const aw_command3* cmds, int n) {
    return guarded(w, [&]() -> int {
        std::string error;
        const int code = w->world.step_ground3(cmds, n, error);
        return code == AW_OK ? code : fail(w, code, error);
    });
}

AW_API int aw_truth3(aw_world* w, aw_state3* out, int max) {
    return per_drone(w, "aw_truth3", out, max, &aw::World::truth3);
}

AW_API int aw_observations3(aw_world* w, aw_obs3* out, int max) {
    return per_drone(w, "aw_observations3", out, max, &aw::World::observations3);
}

AW_API int aw_neighbours3(aw_world* w, aw_neighbour3* out, int max) {
    return guarded(w, [&]() -> int {
        return per_reading(w, "aw_neighbours3", out, max, w->world.neighbours().size(),
                           &aw::World::neighbours3);
    });
}

AW_API int aw_ranges3(aw_world* w, aw_range3* out, int max) {
    return guarded(w, [&]() -> int {
        return per_reading(w, "aw_ranges3", out, max, w->world.ranges().size(),
                           &aw::World::ranges3);
    });
}

AW_API int aw_ground_observations3(aw_world* w, aw_ground_obs3* out, int max) {
    return per_drone(w, "aw_ground_observations3", out, max, &aw::World::ground_observations3);
}

AW_API int aw_imu3(aw_world* w, aw_imu_reading3* out, int max) {
    return per_drone(w, "aw_imu3", out, max, &aw::World::imu3);
}

AW_API int aw_truth4(aw_world* w, aw_state4* out, int max) {
    return per_drone(w, "aw_truth4", out, max, &aw::World::truth4);
}

AW_API int aw_rotor_model(aw_world* w, int32_t drone_id, const double* airspeed,
                          const double* rates, const double* rotor_speeds, double* force,
                          double* torque) {
    return guarded(w, [&]() -> int {
        std::string error;
        const int code = w->world.rotor_model(drone_id, airspeed, rates, rotor_speeds, force,
                                              torque, error);
        return code == AW_OK ? code : fail(w, code, error);
    });
}

AW_API int aw_track_separation(aw_world* w, int on) {
    return guarded(w, [&]() -> int {
        w->world.track_separation(on != 0);
        return AW_OK;
    });
}

AW_API int aw_min_separation(aw_world* w, double* out, int max) {
    return guarded(w, [&]() -> int {
        if (!w->world.tracking()) {
            return fail(w, AW_ERR_INVALID_ARG,
                        "aw_min_separation: not tracked (switch on with aw_track_separation)");
        }
        return per_drone(w, "aw_min_separation", out, max, &aw::World::min_separation);
    });
}

AW_API int aw_set_voxels(aw_world* w, double ox, double oy, double oz, double cell, int nx,
                         int ny, int nz, const void* bits, int nbytes) {
    return guarded(w, [&]() -> int {
        std::string error;
        const int code = w->world.set_voxels(ox, oy, oz, cell, nx, ny, nz, bits, nbytes, error);
        return code == AW_OK ? code : fail(w, code, error);
    });
}

AW_API const char* aw_last_error(aw_world* w) {
    return w ? w->last_error.c_str() : g_create_error.c_str();
}

}  // extern "C"
