// Speed check, docs/m3-spec.md and docs/m4-spec.md section 2. Run: pwsh -NoProfile -File build.ps1 -Bench
//
// One drone per 100 m^2 (about 3 neighbours at 10 m), neighbour sensor on, every
// drone broadcasts every control step, 50 Hz control. All drones fly the same
// circle, so they keep their spacing and none drops out. Radio outcomes are
// read every step and timed apart from the whole step.
//
// Then 10, 100 and 1000 drones at each outcome detail level (docs/scale.md).
// Everything is flown on engine models 1, 2 and 3 (level, at 5 m), in turn.
//
// The M4 run adds wind with gusts and a zone, a 16-beam range finder, random
// faults, and also battery drain, sensor errors, jamming and a ground station.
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
        if (model == 3 && std::string(kind) == "motor_weak") json += ",\"strength\":0.8";
        json += "}";
    }
    return json + "],";
}

std::string scenario(int n, bool m4, int model) {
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
        (m4 ? ",\"battery\":{\"hover_drain\":0.0005,\"speed_drain\":0.0001}" : "") + "}}," +
        (m4 ? m4_world(size, model) : std::string()) +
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

bool run(int model, int n, int steps, bool m4 = false, int detail = AW_OUTCOMES_ALL) {
    aw_world* w = aw_create(scenario(n, m4, model).c_str(), 1, 0);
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
                    m4 ? ", M4: wind, 16 beams, faults and the rest of M4" : "");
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
    return ok && active == n;
}

}  // namespace

int main() {
    std::printf("AEROWEAVE bench, %s\n", aw_build_info());
    std::printf("whole step = send + step + reading observations, neighbours, messages, events\n");
    bool ok = true;
    for (const int model : {1, 2, 3}) {
        ok = ok & run(model, 10, 20000) & run(model, 100, 5000) & run(model, 1000, 500) &
             run(model, 100, 5000, true);
    }
    for (const int detail : {AW_OUTCOMES_NO_OUT_OF_RANGE, AW_OUTCOMES_OFF}) {
        for (const int model : {1, 2, 3}) {
            ok = ok & run(model, 10, 20000, false, detail) &
                 run(model, 100, 5000, false, detail) &
                 run(model, 1000, 500, false, detail);
        }
    }
    return ok ? 0 : 1;
}
