// Speed check, docs/design.md. Run: pwsh -NoProfile -File build.ps1 -Bench
//
// One drone per 100 m^2 (about 3 neighbours at 10 m), neighbour sensor on, every
// drone broadcasts every control step, 50 Hz control. All drones fly the same
// circle, so they keep their spacing and none drops out. Radio outcomes are
// read every step and timed apart from the whole step.
//
// Then 10, 100 and 1000 drones at each outcome detail level (docs/scale.md).
// Everything is flown on engine models 1 to 4 (level, at 5 m), in turn. Model 4
// has no battery drain keys, so its M4 run has no battery. Last: model 4 against
// model 3 (docs/model4.md, pass mark 12: at most 3 times at 100 drones,
// in still air; also reported with turbulence on, model 3's being its gusts). The
// closest approach is not tracked, the engine's default. Last of all the same
// ratio from 60 short runs of each in turn ("core_bench paired": only that).
//
// The M4 run adds wind with gusts and a zone, a 16-beam range finder, random
// faults, and also battery drain, sensor errors, jamming and a ground station.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "aeroweave.h"

namespace {

const double kSpacing = 10.0;  // m between drones
const double kMargin = 10.0;   // m from the outer drones to the walls

// The world keys of the M4 run. No drone_failure: all drones must stay active.
std::string m4_world(double size, int model) {
    const std::string half = std::to_string(size / 2);
    std::string json =
        "\"wind\":{\"steady\":[0.5,-0.3],\"gust_strength\":0.5,\"gust_time\":4,"
        "\"zones\":[{\"shape\":{\"type\":\"rect\",\"x\":0,\"y\":0,\"w\":" +
        half + ",\"h\":" + half + "},\"wind\":[0.2,0.2]}]},"
        "\"radio_zones\":[{\"shape\":{\"type\":\"rect\",\"x\":0,\"y\":0,\"w\":" + half +
        ",\"h\":" + half + "},\"loss\":0.3}],"
        "\"ground\":{\"x\":0,\"y\":0,\"range\":1000,\"loss\":0.05,\"delay\":0.1},"
        "\"faults\":[";
    const char* const kinds[] = {"gps_dropout",   "gps_noise",   "compass_drift",
                                 "range_dead_beam", "radio_loss", "radio_delay",
                                 "ground_link_loss", "motor_weak", "battery_drain"};
    for (const char* kind : kinds) {
        if (json.back() != '[') json += ",";
        json += std::string("{\"chance_per_s\":0.02,\"drone\":\"all\",\"fault\":\"") + kind +
                "\",\"duration\":5";
        // Model 3: a motor at the default 0.5 leaves no thrust to spare, and in
        // time such drones sink to the ground.
        if (model >= 3 && std::string(kind) == "motor_weak") json += ",\"strength\":0.8";
        json += "}";
    }
    return json + "],";
}

std::string scenario(int n, bool m4, int model, bool gusty) {
    const int side = static_cast<int>(std::ceil(std::sqrt(static_cast<double>(n))));
    const double size = (side - 1) * kSpacing + 2 * kMargin;
    const std::string s = std::to_string(size);
    std::string json =
        "{\"format\":1,\"model\":" + std::to_string(model) +
        ",\"name\":\"bench\",\"world\":{\"width\":" + s + ",\"height\":" + s +
        "},\"control_hz\":50,\"time_limit\":1000000,"
        "\"drone_types\":{\"q\":{\"radius\":0.3,"
        "\"sensors\":{\"neighbour_range\":10,\"neighbour_miss\":0.05" +
        (m4 ? ",\"position_rate\":10,\"position_drift\":1,\"velocity_bias\":0.1,"
              "\"heading_drift\":0.01,\"range\":{\"beams\":16,\"p_short\":0.02,"
              "\"p_max\":0.02,\"p_rand\":0.01}"
            : "") +
        "},"
        "\"radio\":{\"range\":20,\"loss\":0.1,\"delay\":0.05}" +
        // Slow enough that no drone runs flat during the run.
        (m4 && model != 4 ? ",\"battery\":{\"hover_drain\":0.0005,\"speed_drain\":0.0001}" : "") +
        "}}," +
        (m4 ? m4_world(size, model) : std::string()) +
        (gusty ? "\"wind\":{\"steady\":[3,1],\"gust_strength\":1}," : "") +
        // A few obstacles in the margin, so the obstacle test has work to do.
        "\"obstacles\":["
        "{\"type\":\"rect\",\"x\":0,\"y\":0,\"w\":1,\"h\":1},"
        "{\"type\":\"rect\",\"x\":0,\"y\":" + std::to_string(size - 1) + ",\"w\":1,\"h\":1},"
        "{\"type\":\"polygon\",\"points\":[[" + std::to_string(size - 1) + ",0],[" + s +
        ",0],[" + s + ",1]]}],"
        "\"drones\":[";
    for (int i = 0; i < n; ++i) {
        if (i) json += ",";
        json += "{\"id\":" + std::to_string(i) + ",\"type\":\"q\",\"x\":" +
                std::to_string(kMargin + (i % side) * kSpacing) + ",\"y\":" +
                std::to_string(kMargin + (i / side) * kSpacing) + "}";
    }
    return json + "]}";
}

using Clock = std::chrono::steady_clock;

double microseconds(Clock::duration d) {
    return std::chrono::duration<double, std::micro>(d).count();
}

// The mean aw_step time of each run without extras, for the comparison at the end.
double g_step_us[5][3];  // model; 10, 100, 1000 drones
double g_gusty_us[5];    // model; 100 drones in turbulence

bool run(int model, int n, int steps, bool m4 = false, int detail = AW_OUTCOMES_ALL,
         bool gusty = false) {
    aw_world* w = aw_create(scenario(n, m4, model, gusty).c_str(), 1, 0);
    if (!w) {
        std::printf("aw_create failed: %s\n", aw_last_error(nullptr));
        return false;
    }
    if (aw_set_outcome_detail(w, detail) != AW_OK) {
        std::printf("aw_set_outcome_detail failed: %s\n", aw_last_error(w));
        aw_destroy(w);
        return false;
    }
    std::vector<aw_command> cmds(static_cast<size_t>(n));
    std::vector<aw_radio_msg> msgs(static_cast<size_t>(n));
    std::vector<aw_radio_msg> got(4096);
    std::vector<aw_obs> obs(static_cast<size_t>(n));
    std::vector<aw_state> states(static_cast<size_t>(n));
    std::vector<aw_neighbour> near(static_cast<size_t>(n) * 16);
    std::vector<aw_event> events(256);
    std::vector<aw_range> ranges(static_cast<size_t>(n) * 16);
    std::vector<aw_ground_obs> ground(static_cast<size_t>(n));
    std::vector<aw_radio_outcome> outcomes(4096);

    Clock::duration in_step{};
    Clock::duration in_send{};
    Clock::duration in_all{};
    Clock::duration in_outcomes{};
    long long records = 0;
    long long neighbours = 0;
    long long deliveries = 0;
    bool ok = true;
    int msg_id = 0;

    for (int k = 0; k < steps && ok; ++k) {
        const double angle = 0.5 * aw_time(w);  // a circle of radius 4 m at 2 m/s
        for (int i = 0; i < n; ++i) {
            cmds[static_cast<size_t>(i)] = {i, AW_CMD_VELOCITY, 2 * std::cos(angle),
                                            2 * std::sin(angle)};
            msgs[static_cast<size_t>(i)] = {++msg_id, i, -1, 0};
        }
        const Clock::time_point t0 = Clock::now();
        ok = aw_send(w, msgs.data(), n) == AW_OK;
        const Clock::time_point t1 = Clock::now();
        ok = ok && aw_step(w, cmds.data(), n) == AW_OK;
        const Clock::time_point t2 = Clock::now();
        ok = ok && aw_observations(w, obs.data(), n) == n;
        const int seen = aw_neighbours(w, near.data(), static_cast<int>(near.size()));
        ok = ok && seen >= 0;
        neighbours += seen;
        if (m4) {
            ok = ok && aw_ranges(w, ranges.data(), static_cast<int>(ranges.size())) == n * 16;
            ok = ok && aw_ground_observations(w, ground.data(), n) == n;
        }
        int batch = 0;
        do {
            batch = aw_received(w, got.data(), static_cast<int>(got.size()));
            deliveries += batch;
        } while (batch > 0);
        while (aw_events(w, events.data(), static_cast<int>(events.size())) > 0) {
        }
        const Clock::time_point t3 = Clock::now();
        // Read them every step: unread ones are kept, and there is one per
        // message and receiver.
        do {
            batch = aw_radio_outcomes(w, outcomes.data(), static_cast<int>(outcomes.size()));
            records += batch;
        } while (batch > 0);
        ok = ok && batch == 0;
        const Clock::time_point t4 = Clock::now();
        in_send += t1 - t0;
        in_step += t2 - t1;
        in_all += t3 - t0;
        in_outcomes += t4 - t3;
    }

    int active = 0;
    ok = ok && aw_truth(w, states.data(), n) == n;
    for (const aw_state& s : states) active += s.status == AW_DRONE_ACTIVE;
    if (!ok) {
        std::printf("%6d drones: FAILED: %s\n", n, aw_last_error(w));
    } else {
        std::printf("model %d%s\n", model,
                    m4      ? ", M4: wind, 16 beams, faults and the rest of M4"
                    : gusty ? ", in turbulence"
                            : "");
        const char* const levels[] = {"all", "no_out_of_range", "off"};
        std::printf("%6d drones: outcome detail %s: send + step %.1f us, "
                    "with reading outcomes %.1f us per step\n",
                    n, levels[detail], microseconds(in_send + in_step) / steps,
                    microseconds(in_send + in_step + in_outcomes) / steps);
        std::printf("%6d drones: aw_step %8.1f us, whole step %8.1f us   "
                    "(%d steps, %.1f neighbours and %.1f messages per drone, %d active)\n",
                    n, microseconds(in_step) / steps, microseconds(in_all) / steps, steps,
                    static_cast<double>(neighbours) / steps / n,
                    static_cast<double>(deliveries) / steps / n, active);
        std::printf("%6d drones: reading radio outcomes %8.1f us per step "
                    "(%.0f records per step)\n",
                    n, microseconds(in_outcomes) / steps,
                    static_cast<double>(records) / steps);
    }
    aw_destroy(w);
    if (gusty) {
        g_gusty_us[model] = microseconds(in_step) / steps;
    } else if (!m4 && detail == AW_OUTCOMES_ALL) {
        g_step_us[model][n == 10 ? 0 : n == 100 ? 1 : 2] = microseconds(in_step) / steps;
    }
    return ok && active == n;
}

// Mark 12 once more, so that the machine's ups and downs cancel: model 3 and
// model 4 take turns in short runs, and each pair of runs gives one ratio. 100
// drones in still air, flown as above, separation not tracked.
bool paired(int pairs, int steps) {
    const int n = 100;
    aw_world* const worlds[2] = {aw_create(scenario(n, false, 3, false).c_str(), 1, 0),
                                 aw_create(scenario(n, false, 4, false).c_str(), 1, 0)};
    if (!worlds[0] || !worlds[1]) return false;
    std::vector<aw_command> cmds(n);
    std::vector<aw_radio_msg> msgs(n);
    std::vector<aw_radio_msg> got(4096);
    std::vector<aw_radio_outcome> outcomes(4096);
    std::vector<aw_event> events(256);
    int msg_id = 0;
    bool ok = true;
    const auto fly = [&](aw_world* w) {  // mean aw_step time of one short run, us
        Clock::duration in_step{};
        for (int k = 0; k < steps && ok; ++k) {
            const double angle = 0.5 * aw_time(w);
            for (int i = 0; i < n; ++i) {
                cmds[static_cast<size_t>(i)] = {i, AW_CMD_VELOCITY, 2 * std::cos(angle),
                                                2 * std::sin(angle)};
                msgs[static_cast<size_t>(i)] = {++msg_id, i, -1, 0};
            }
            ok = aw_send(w, msgs.data(), n) == AW_OK;
            const Clock::time_point from = Clock::now();
            ok = ok && aw_step(w, cmds.data(), n) == AW_OK;
            in_step += Clock::now() - from;
            while (aw_received(w, got.data(), static_cast<int>(got.size())) > 0) {
            }
            while (aw_radio_outcomes(w, outcomes.data(), static_cast<int>(outcomes.size())) > 0) {
            }
            while (aw_events(w, events.data(), static_cast<int>(events.size())) > 0) {
            }
        }
        return microseconds(in_step) / steps;
    };
    fly(worlds[0]);  // both warmed up and settled into the circle
    fly(worlds[1]);
    std::vector<double> ratios, three, four;
    for (int p = 0; p < pairs && ok; ++p) {
        double us[2];
        const int first = p % 2;  // who goes first takes turns too
        us[first] = fly(worlds[first]);
        us[1 - first] = fly(worlds[1 - first]);
        three.push_back(us[0]);
        four.push_back(us[1]);
        ratios.push_back(us[1] / us[0]);
    }
    aw_destroy(worlds[0]);
    aw_destroy(worlds[1]);
    if (!ok) return false;
    const auto at = [](std::vector<double>& v, double share) {
        std::sort(v.begin(), v.end());
        const double k = share * static_cast<double>(v.size() - 1);
        const size_t low = static_cast<size_t>(k);
        const size_t high = std::min(low + 1, v.size() - 1);
        return v[low] + (k - static_cast<double>(low)) * (v[high] - v[low]);
    };
    std::printf("mark 12, paired: model 4 / model 3 aw_step, 100 drones, still air, %d pairs of "
                "%d steps each\n", pairs, steps);
    std::printf("  median ratio %.2f (half of them %.2f to %.2f, 5 to 95 %% %.2f to %.2f, "
                "all %.2f to %.2f)\n",
                at(ratios, 0.5), at(ratios, 0.25), at(ratios, 0.75), at(ratios, 0.05),
                at(ratios, 0.95), at(ratios, 0.0), at(ratios, 1.0));
    std::printf("  median aw_step: model 4 %.1f us, model 3 %.1f us\n", at(four, 0.5),
                at(three, 0.5));
    return true;
}

}  // namespace

int main(int argc, char** argv) {
    std::printf("AEROWEAVE bench, %s\n", aw_build_info());
    std::printf("whole step = send + step + reading observations, neighbours, messages, events\n");
    // "paired" alone: only that part.
    if (argc > 1 && std::string(argv[1]) == "paired") return paired(60, 100) ? 0 : 1;
    bool ok = true;
    for (const int model : {1, 2, 3, 4}) {
        ok = ok & run(model, 10, 20000) & run(model, 100, 5000) & run(model, 1000, 500) &
             run(model, 100, 5000, true);
    }
    for (const int detail : {AW_OUTCOMES_NO_OUT_OF_RANGE, AW_OUTCOMES_OFF}) {
        for (const int model : {1, 2, 3, 4}) {
            ok = ok & run(model, 10, 20000, false, detail) &
                 run(model, 100, 5000, false, detail) &
                 run(model, 1000, 500, false, detail);
        }
    }
    for (const int model : {3, 4}) ok = ok & run(model, 100, 5000, false, AW_OUTCOMES_ALL, true);
    std::printf("model 4 / model 3,  100 drones in turbulence: aw_step %8.1f / %8.1f us = %.2f times\n",
                g_gusty_us[4], g_gusty_us[3], g_gusty_us[4] / g_gusty_us[3]);
    for (int k = 0; k < 3; ++k) {
        std::printf("model 4 / model 3, %4d drones: aw_step %8.1f / %8.1f us = %.2f times\n",
                    k == 0 ? 10 : k == 1 ? 100 : 1000, g_step_us[4][k], g_step_us[3][k],
                    g_step_us[4][k] / g_step_us[3][k]);
    }
    ok = ok & paired(60, 100);
    return ok ? 0 : 1;
}
