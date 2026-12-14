// Radio outcome detail levels. Rules under test: docs/review-fix-1-spec.md A.2.
#include <cstring>
#include <string>
#include <vector>

#include "test.h"

namespace aw_test {
namespace {

const int kDrones = 24;
const int kLevels[] = {AW_OUTCOMES_ALL, AW_OUTCOMES_NO_OUT_OF_RANGE, AW_OUTCOMES_OFF};

// Everything that ends in a radio record: loss, delay, jamming, a ground station
// that not every drone can hear, and crashes. Drones are spread wider than the
// radio reaches.
std::string spread() {
    std::string drones;
    for (int i = 0; i < kDrones; ++i) {
        if (i) drones += ",";
        // Ids with gaps: counters go by index, not id.
        drones += "{\"id\":" + std::to_string(3 * i) + ",\"type\":\"q\",\"x\":" +
                  std::to_string(10 + 14 * (i % 6)) + ",\"y\":" +
                  std::to_string(10 + 20 * (i / 6)) + "}";
    }
    return R"({"format":1,"name":"detail","world":{"width":100,"height":90},
        "time_limit":100000,
        "ground":{"x":0,"y":0,"range":60,"loss":0.2,"delay":0.05},
        "radio_zones":[{"shape":{"type":"rect","x":20,"y":20,"w":30,"h":30},"loss":0.3}],
        "faults":[{"chance_per_s":0.1,"drone":"all","fault":"drone_failure"},
                  {"chance_per_s":0.5,"drone":"all","fault":"radio_delay","strength":0.2,
                   "duration":1}],
        "drone_types":{"q":{"radius":0.3,"sensors":{"position_noise":0.5,"neighbour_range":20},
            "radio":{"range":25,"loss":0.2,"delay":0.1}}},
        "drones":[)" + drones + "]}";
}

// One step with broadcasts and directed messages; returns everything readable
// except the radio outcomes, as bytes.
std::vector<uint8_t> flight_step(aw::World& w, int k) {
    std::vector<aw_command> cmds;
    std::vector<aw_radio_msg> msgs;
    for (int i = 0; i < kDrones; ++i) {
        const int id = 3 * i;
        cmds.push_back({id, AW_CMD_VELOCITY, std::cos(0.02 * k + i), std::sin(0.03 * k + i)});
        if (w.state().status[static_cast<size_t>(i)] != AW_DRONE_ACTIVE) continue;
        if ((i + k) % 3 == 0) msgs.push_back({1000 * k + id, id, -1, 0});
        if ((i + k) % 4 == 0) {
            msgs.push_back({1000 * k + 500 + id, id, 3 * ((i + k) % kDrones), 0});
        }
    }
    std::string error;
    CHECK(w.send(msgs.data(), static_cast<int>(msgs.size()), error) == AW_OK);
    CHECK(w.step_ground(cmds.data(), static_cast<int>(cmds.size()), error) == AW_OK);
    std::vector<uint8_t> out;
    const auto add = [&out](const void* data, size_t size) {
        const uint8_t* p = static_cast<const uint8_t*>(data);
        out.insert(out.end(), p, p + size);
    };
    for (const aw_state& s : truth(w)) add(&s, sizeof(s));
    for (const aw_obs& o : observe(w)) add(&o, sizeof(o));
    for (const aw_neighbour& n : w.neighbours()) add(&n, sizeof(n));
    for (const aw_event& e : drain(w)) add(&e, sizeof(e));
    aw_radio_msg m;
    while (w.received(&m, 1) == 1) add(&m, sizeof(m));
    std::vector<aw_ground_obs> ground(w.drone_count());
    w.ground_observations(ground.data());
    add(ground.data(), ground.size() * sizeof(aw_ground_obs));
    return out;
}

std::vector<aw_radio_outcome> outcomes(aw::World& w) {
    std::vector<aw_radio_outcome> all;
    aw_radio_outcome o;
    while (w.radio_outcomes(&o, 1) == 1) all.push_back(o);
    return all;
}

bool same(const std::vector<aw_radio_outcome>& a, const std::vector<aw_radio_outcome>& b) {
    return a.size() == b.size() &&
           (a.empty() || std::memcmp(a.data(), b.data(), a.size() * sizeof(a[0])) == 0);
}

std::vector<int64_t> counts(const aw::World& w) {
    std::vector<int64_t> out(w.drone_count());
    w.out_of_range_counts(out.data());
    return out;
}

void set_level(aw::World& w, int level) {
    std::string error;
    CHECK(w.set_outcome_detail(level, error) == AW_OK);
}

bool radio_out_of_range(const aw_radio_outcome& o) {
    return o.link == AW_LINK_RADIO && o.outcome == AW_OUT_OUT_OF_RANGE;
}

void test_levels() {
    aw::World all = make_world(spread(), 3), near_only = make_world(spread(), 3),
              none = make_world(spread(), 3);
    set_level(near_only, AW_OUTCOMES_NO_OUT_OF_RANGE);
    set_level(none, AW_OUTCOMES_OFF);
    std::vector<int64_t> rows(kDrones, 0);  // radio out-of-range rows per sender
    size_t broadcast = 0, directed = 0, ground = 0;
    bool frames = true, listed = true, counted = true;
    for (int k = 0; k < 400; ++k) {
        const std::vector<uint8_t> frame = flight_step(all, k);
        frames = frames && flight_step(near_only, k) == frame && flight_step(none, k) == frame;
        std::vector<aw_radio_outcome> kept;
        for (const aw_radio_outcome& o : outcomes(all)) {
            if (radio_out_of_range(o)) {
                ++rows[static_cast<size_t>(o.from_id / 3)];
                (o.msg_id % 1000 >= 500 ? directed : broadcast) += 1;
            } else {
                kept.push_back(o);
                ground += o.link != AW_LINK_RADIO && o.outcome == AW_OUT_OUT_OF_RANGE;
            }
        }
        listed = listed && same(outcomes(near_only), kept);
        counted = counted && counts(near_only) == rows;
        CHECK(none.state().outcomes.empty());
    }
    CHECK(frames);
    CHECK(listed);
    CHECK(counted);
    // The scene really has every case, crashed drones included.
    CHECK(broadcast > 0 && directed > 0 && ground > 0);
    size_t lost = 0;
    for (const int32_t s : all.state().status) lost += s != AW_DRONE_ACTIVE;
    CHECK(lost > 0 && lost < kDrones);
    const std::vector<int64_t> zero(kDrones, 0);
    CHECK(counts(all) == zero && counts(none) == zero);
}

void test_level_changes_and_snapshot() {
    aw::World w = make_world(spread(), 5);
    CHECK(w.state().outcome_detail == AW_OUTCOMES_ALL);
    for (int k = 0; k < 30; ++k) flight_step(w, k);
    const size_t waiting = w.state().outcomes.size();
    set_level(w, AW_OUTCOMES_NO_OUT_OF_RANGE);
    CHECK(waiting > 0 && w.state().outcomes.size() == waiting);  // they stay
    outcomes(w);
    for (int k = 30; k < 60; ++k) flight_step(w, k);
    const std::vector<int64_t> at_60 = counts(w);
    CHECK(at_60 != std::vector<int64_t>(kDrones, 0));
    outcomes(w);
    const std::vector<uint8_t> saved = w.snapshot();

    const auto rest = [](aw::World& world) {
        for (int k = 60; k < 100; ++k) flight_step(world, k);
        return outcomes(world);
    };
    const std::vector<aw_radio_outcome> first = rest(w);
    const std::vector<int64_t> at_100 = counts(w);
    for (size_t i = 0; i < kDrones; ++i) CHECK(at_100[i] >= at_60[i]);
    CHECK(at_100 != at_60);

    // Switching off drops what waits and keeps the counts as they are.
    flight_step(w, 100);
    const std::vector<int64_t> at_101 = counts(w);
    CHECK(!w.state().outcomes.empty());
    set_level(w, AW_OUTCOMES_OFF);
    CHECK(w.state().outcomes.empty() && counts(w) == at_101);
    flight_step(w, 101);
    CHECK(counts(w) == at_101 && w.state().outcomes.empty());
    CHECK(at_101 != at_100);

    // The level and the counts come back with the snapshot, in any world.
    aw::World other = make_world(spread(), 99);
    set_level(other, AW_OUTCOMES_OFF);
    std::string error;
    for (aw::World* target : {&w, &other}) {
        CHECK(target->restore(saved.data(), saved.size(), error));
        CHECK(target->state().outcome_detail == AW_OUTCOMES_NO_OUT_OF_RANGE);
        CHECK(counts(*target) == at_60);
        CHECK(same(rest(*target), first));
        CHECK(counts(*target) == at_100);
    }
}

void test_detail_api() {
    // Nobody fails, so the numbers follow from the positions alone.
    const std::string json = with(spread(), "drone_failure", "gps_noise");
    aw_world* w = aw_create(json.c_str(), 1, 0);
    CHECK(w != nullptr);
    if (!w) return;
    for (const int level : kLevels) CHECK(aw_set_outcome_detail(w, level) == AW_OK);
    CHECK(aw_set_outcome_detail(w, -1) == AW_ERR_INVALID_ARG);
    CHECK(aw_set_outcome_detail(w, 3) == AW_ERR_INVALID_ARG);
    CHECK(std::string(aw_last_error(w)).find("aw_set_outcome_detail") == 0);

    std::vector<int64_t> out(kDrones + 1, -7);
    CHECK(aw_out_of_range_counts(w, out.data(), kDrones + 1) == kDrones);
    CHECK(out[0] == 0 && out[kDrones - 1] == 0 && out[kDrones] == -7);
    CHECK(aw_out_of_range_counts(w, out.data(), kDrones - 1) == AW_ERR_BUFFER_TOO_SMALL);
    CHECK(aw_out_of_range_counts(w, nullptr, kDrones) == AW_ERR_INVALID_ARG);
    CHECK(std::string(aw_last_error(w)).find("aw_out_of_range_counts") == 0);

    // One broadcast from the corner drone: it reaches a few, the rest are counted.
    CHECK(aw_set_outcome_detail(w, AW_OUTCOMES_NO_OUT_OF_RANGE) == AW_OK);
    const aw_radio_msg m{1, 0, -1, 0};
    CHECK(aw_send(w, &m, 1) == AW_OK && aw_step(w, nullptr, 0) == AW_OK);
    CHECK(aw_out_of_range_counts(w, out.data(), kDrones) == kDrones);
    // 14 m along a row and 20 m between rows, 25 m range: three drones hear it.
    CHECK(out[0] == kDrones - 1 - 3 && out[1] == 0);
    aw_destroy(w);
    CHECK(aw_set_outcome_detail(nullptr, 0) == AW_ERR_INVALID_ARG);
    CHECK(aw_out_of_range_counts(nullptr, out.data(), kDrones) == AW_ERR_INVALID_ARG);
}

}  // namespace

std::vector<Test> detail_tests() {
    return {
        {"detail_levels", test_levels},
        {"detail_changes_and_snapshot", test_level_changes_and_snapshot},
        {"detail_api", test_detail_api},
    };
}

}  // namespace aw_test
