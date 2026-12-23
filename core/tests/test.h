// A tiny own test runner and the helpers the test files share.
#ifndef AW_TEST_H
#define AW_TEST_H

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "aeroweave.h"
#include "scenario.h"
#include "world.h"

namespace aw_test {

inline int g_checks = 0;
inline int g_failures = 0;
inline const char* g_test = "";

inline void check(bool ok, const char* expr, const char* file, int line) {
    ++g_checks;
    if (ok) return;
    ++g_failures;
    std::printf("FAIL %s: %s  (%s:%d)\n", g_test, expr, file, line);
}

#define CHECK(expr) ::aw_test::check(static_cast<bool>(expr), #expr, __FILE__, __LINE__)

struct Test {
    const char* name;
    void (*run)();
};

std::vector<Test> m3_tests();         // test_m3.cpp
std::vector<Test> m4_tests();         // test_m4.cpp
std::vector<Test> m6_tests();         // test_m6.cpp
std::vector<Test> m7_tests();         // test_m7.cpp
std::vector<Test> detail_tests();     // test_detail.cpp
std::vector<Test> model2_tests();     // test_model2.cpp
std::vector<Test> model3_tests();     // test_model3.cpp
std::vector<Test> model4_tests();     // test_model4.cpp
std::vector<Test> voxel_tests();      // test_voxels.cpp
std::vector<Test> unchanged_tests();  // test_unchanged.cpp

inline bool near(double a, double b, double tolerance = 1e-9) {
    return std::fabs(a - b) <= tolerance;
}

// `text` with the first `from` replaced by `to`. Fails a check if `from` is missing.
inline std::string with(std::string text, const std::string& from, const std::string& to) {
    const size_t at = text.find(from);
    CHECK(at != std::string::npos);
    if (at != std::string::npos) text.replace(at, from.size(), to);
    return text;
}

inline aw::World make_world(const std::string& json, uint64_t seed = 1, bool cheat = false) {
    return aw::World(aw::load_scenario(json), seed, cheat);
}

inline std::vector<aw_event> drain(aw::World& w) {
    std::vector<aw_event> all;
    aw_event e;
    while (w.events(&e, 1) == 1) all.push_back(e);
    return all;
}

inline std::vector<aw_obs> observe(const aw::World& w) {
    std::vector<aw_obs> out(w.drone_count());
    w.observations(out.data());
    return out;
}

inline std::vector<aw_state> truth(const aw::World& w) {
    std::vector<aw_state> out(w.drone_count());
    w.truth(out.data());
    return out;
}

inline int count_type(const std::vector<aw_event>& events, int type) {
    int n = 0;
    for (const aw_event& e : events) {
        if (e.type == type) ++n;
    }
    return n;
}

// Loading must fail with a message that contains `expected`.
inline void expect_scenario_error(const std::string& json, const std::string& expected) {
    std::string message;
    try {
        aw::load_scenario(json);
    } catch (const aw::ScenarioError& e) {
        message = e.what();
    }
    const bool ok = message.rfind("scenario: ", 0) == 0 &&
                    message.find(expected) != std::string::npos;
    if (!ok) std::printf("  wanted \"%s\", got \"%s\"\n", expected.c_str(), message.c_str());
    CHECK(ok);
}

}  // namespace aw_test

#endif  // AW_TEST_H
