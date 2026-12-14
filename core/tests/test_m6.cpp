// M6 tests: radio outcomes. Rules under test: docs/m6-spec.md section 1.
#include <cstring>
#include <string>
#include <vector>

#include "test.h"

namespace aw_test {
namespace {

const int kAll = AW_CAUSE_BASE_LOSS | AW_CAUSE_FAULT | AW_CAUSE_JAMMING;

std::string drone(int id, const char* type, double x, double y) {
    return "{\"id\":" + std::to_string(id) + ",\"type\":\"" + type +
           "\",\"x\":" + std::to_string(x) + ",\"y\":" + std::to_string(y) + "}";
}

// A 100 x 100 world, 50 Hz control. Drone types: "q" has a clean radio with 30 m
// range, "d" the same with 0.1 s delay, "bad" always loses.
std::string scene(const std::string& drones, const std::string& extra = "") {
    return "{\"format\":1,\"name\":\"m6\",\"world\":{\"width\":100,\"height\":100},"
           "\"time_limit\":100000," +
           extra +
           "\"drone_types\":{"
           "\"q\":{\"radius\":0.3,\"radio\":{\"range\":30}},"
           "\"d\":{\"radius\":0.3,\"radio\":{\"range\":30,\"delay\":0.1}},"
           "\"bad\":{\"radius\":0.3,\"radio\":{\"range\":30,\"loss\":1}}},"
           "\"drones\":[" +
           drones + "]}";
}

// Drones 0, 1 and 2 are 10 m apart, drone 3 is out of everyone's reach.
std::string four(const char* type) {
    return drone(0, type, 10, 10) + "," + drone(1, type, 20, 10) + "," +
           drone(2, type, 30, 10) + "," + drone(3, type, 90, 90);
}

// A zone round the point (x, y).
std::string zone(double x, double y, double loss) {
    return "\"radio_zones\":[{\"shape\":{\"type\":\"rect\",\"x\":" + std::to_string(x - 2) +
           ",\"y\":" + std::to_string(y - 2) + ",\"w\":4,\"h\":4},\"loss\":" +
           std::to_string(loss) + "}],";
}

void send(aw::World& w, const std::vector<aw_radio_msg>& msgs) {
    std::string error;
    CHECK(w.send(msgs.data(), static_cast<int>(msgs.size()), error) == AW_OK);
}

void step(aw::World& w, const std::vector<aw_command>& cmds = {}) {
    std::string error;
    CHECK(w.step(cmds.data(), static_cast<int>(cmds.size()), error) == AW_OK);
}

void step_ground(aw::World& w, const std::vector<aw_command>& cmds = {}) {
    std::string error;
    CHECK(w.step_ground(cmds.data(), static_cast<int>(cmds.size()), error) == AW_OK);
}

void inject(aw::World& w, int kind, int id, double strength = 0.0) {
    const aw_fault f{kind, id, 0, 0, 0.0, strength};
    std::string error;
    CHECK(w.inject(&f, error) == AW_OK);
}

aw_command velocity(int id, double vx) { return {id, AW_CMD_VELOCITY, vx, 0.0}; }

std::vector<aw_radio_outcome> outcomes(aw::World& w) {
    std::vector<aw_radio_outcome> all;
    aw_radio_outcome o;
    while (w.radio_outcomes(&o, 1) == 1) all.push_back(o);
    return all;
}

std::vector<aw_radio_outcome> of_link(const std::vector<aw_radio_outcome>& all, int link) {
    std::vector<aw_radio_outcome> out;
    for (const aw_radio_outcome& o : all) {
        if (o.link == link) out.push_back(o);
    }
    return out;
}

bool is(const aw_radio_outcome& o, int link, int msg_id, int from, int to, int outcome,
        double sent, double done, int cause = 0) {
    const bool ok = o.link == link && o.msg_id == msg_id && o.from_id == from &&
                    o.to_id == to && o.outcome == outcome && o.cause == cause &&
                    near(o.sent, sent) && near(o.done, done);
    if (!ok) {
        std::printf("  got link %d msg %d %d->%d outcome %d cause %d, %g..%g\n", o.link,
                    o.msg_id, o.from_id, o.to_id, o.outcome, o.cause, o.sent, o.done);
    }
    return ok;
}

/* ---- Radio --------------------------------------------------------------- */

void test_radio_delivered_and_range() {
    aw::World w = make_world(scene(four("q")));
    step(w);
    CHECK(outcomes(w).empty());  // nothing sent, no ground station

    // Broadcast: the one out of range is known at once, the rest on delivery.
    send(w, {{7, 1, -1, 0}});
    CHECK(outcomes(w).empty());  // not resolved yet
    step(w);
    std::vector<aw_radio_outcome> o = outcomes(w);
    CHECK(o.size() == 3);
    if (o.size() == 3) {
        CHECK(is(o[0], AW_LINK_RADIO, 7, 1, 3, AW_OUT_OUT_OF_RANGE, 0.02, 0.02));
        CHECK(is(o[1], AW_LINK_RADIO, 7, 1, 0, AW_OUT_DELIVERED, 0.02, 0.025));
        CHECK(is(o[2], AW_LINK_RADIO, 7, 1, 2, AW_OUT_DELIVERED, 0.02, 0.025));
    }

    // Out of range receivers in between the others, in id order. Exactly at the
    // range still arrives.
    aw::World m = make_world(scene(drone(0, "bad", 90, 90) + "," + drone(1, "bad", 40, 10) +
                                   "," + drone(2, "bad", 10, 10) + "," +
                                   drone(5, "bad", 90, 10) + "," + drone(8, "bad", 70, 10) +
                                   "," + drone(9, "bad", 10, 90)));
    send(m, {{1, 1, -1, 0}});
    step(m);
    o = outcomes(m);
    CHECK(o.size() == 5);
    const int to[] = {0, 2, 5, 8, 9};
    const int fate[] = {AW_OUT_OUT_OF_RANGE, AW_OUT_LOST, AW_OUT_OUT_OF_RANGE, AW_OUT_LOST,
                        AW_OUT_OUT_OF_RANGE};
    for (size_t k = 0; k < o.size() && k < 5; ++k) {
        CHECK(is(o[k], AW_LINK_RADIO, 1, 1, to[k], fate[k], 0, 0,
                 fate[k] == AW_OUT_LOST ? AW_CAUSE_BASE_LOSS : 0));
    }

    // Unicast: one record, whatever happens. To itself: no receiver, no record.
    send(w, {{8, 0, 3, 0}, {9, 0, 2, 0}, {10, 0, 0, 0}});
    const double sent = w.time();
    step(w);
    o = outcomes(w);
    CHECK(o.size() == 2);
    if (o.size() == 2) {
        CHECK(is(o[0], AW_LINK_RADIO, 8, 0, 3, AW_OUT_OUT_OF_RANGE, sent, sent));
        CHECK(is(o[1], AW_LINK_RADIO, 9, 0, 2, AW_OUT_DELIVERED, sent, sent + 0.005));
    }
}

void test_radio_delay_and_gone() {
    // Delayed: nothing until it is delivered.
    aw::World w = make_world(scene(four("d")));
    send(w, {{1, 0, 1, 0}});
    for (int k = 0; k < 4; ++k) step(w);
    CHECK(outcomes(w).empty());
    step(w);
    std::vector<aw_radio_outcome> o = outcomes(w);
    CHECK(o.size() == 1 && is(o[0], AW_LINK_RADIO, 1, 0, 1, AW_OUT_DELIVERED, 0, 0.1));

    // The receiver fails while the message is on its way.
    send(w, {{2, 0, 1, 0}});
    step(w);
    inject(w, AW_FAULT_DRONE_FAILURE, 1);
    for (int k = 0; k < 4; ++k) step(w);
    o = outcomes(w);
    CHECK(o.size() == 1 &&
          is(o[0], AW_LINK_RADIO, 2, 0, 1, AW_OUT_RECEIVER_GONE, 0.1, 0.2));

    // Already gone when resolved: unicast gets a record, broadcast does not count it.
    send(w, {{3, 0, 1, 0}, {4, 0, -1, 0}});
    for (int k = 0; k < 5; ++k) step(w);
    o = outcomes(w);
    CHECK(o.size() == 3);
    if (o.size() == 3) {
        CHECK(is(o[0], AW_LINK_RADIO, 3, 0, 1, AW_OUT_RECEIVER_GONE, 0.2, 0.2));
        CHECK(is(o[1], AW_LINK_RADIO, 4, 0, 3, AW_OUT_OUT_OF_RANGE, 0.2, 0.2));
        CHECK(is(o[2], AW_LINK_RADIO, 4, 0, 2, AW_OUT_DELIVERED, 0.2, 0.3));
    }

    // The sender fails before the queue is resolved.
    send(w, {{5, 2, -1, 0}, {6, 2, 0, 0}, {7, 2, 1, 0}, {8, 2, 2, 0}});
    inject(w, AW_FAULT_DRONE_FAILURE, 2);
    const double sent = w.time();
    step(w);
    o = outcomes(w);
    CHECK(o.size() == 3);
    if (o.size() == 3) {
        CHECK(is(o[0], AW_LINK_RADIO, 5, 2, -1, AW_OUT_SENDER_GONE, sent, sent));
        CHECK(is(o[1], AW_LINK_RADIO, 6, 2, 0, AW_OUT_SENDER_GONE, sent, sent));
        CHECK(is(o[2], AW_LINK_RADIO, 7, 2, 1, AW_OUT_SENDER_GONE, sent, sent));
    }

    // A sender that fails after its message left changes nothing.
    aw::World late = make_world(scene(four("d")));
    send(late, {{1, 0, 1, 0}});
    step(late);
    inject(late, AW_FAULT_DRONE_FAILURE, 0);
    for (int k = 0; k < 5; ++k) step(late);
    o = outcomes(late);
    CHECK(o.size() == 1 && is(o[0], AW_LINK_RADIO, 1, 0, 1, AW_OUT_DELIVERED, 0, 0.1));
}

void test_radio_causes() {
    // One message from drone 0 to drone 1.
    const auto fate = [](const char* type, const std::string& extra, int fault_on,
                         double strength) {
        aw::World w = make_world(scene(four(type), extra));
        if (fault_on >= 0) inject(w, AW_FAULT_RADIO_LOSS, fault_on, strength);
        send(w, {{1, 0, 1, 0}});
        for (int k = 0; k < 10; ++k) step(w);
        const std::vector<aw_radio_outcome> o = outcomes(w);
        CHECK(o.size() == 1);
        return o.empty() ? aw_radio_outcome{} : o[0];
    };
    const auto lost = [&](const char* type, const std::string& extra, int fault_on,
                          int cause) {
        const aw_radio_outcome o = fate(type, extra, fault_on, 1.0);
        CHECK(o.outcome == AW_OUT_LOST && o.cause == cause);
    };
    lost("bad", "", -1, AW_CAUSE_BASE_LOSS);
    lost("q", "", 0, AW_CAUSE_FAULT);  // on the sender
    lost("q", "", 1, AW_CAUSE_FAULT);  // on the receiver
    lost("q", zone(10, 10, 1), -1, AW_CAUSE_JAMMING);
    lost("q", zone(20, 10, 1), -1, AW_CAUSE_JAMMING);
    lost("bad", "", 0, AW_CAUSE_BASE_LOSS | AW_CAUSE_FAULT);
    lost("bad", zone(20, 10, 0.5), -1, AW_CAUSE_BASE_LOSS | AW_CAUSE_JAMMING);
    lost("q", zone(20, 10, 1), 0, AW_CAUSE_FAULT | AW_CAUSE_JAMMING);
    lost("bad", zone(10, 10, 1), 1, kAll);

    // A source with no chance of losing anything is not a cause.
    lost("bad", zone(20, 10, 0), -1, AW_CAUSE_BASE_LOSS);
    lost("bad", zone(60, 60, 1), -1, AW_CAUSE_BASE_LOSS);  // nobody inside
    lost("bad", "", 2, AW_CAUSE_BASE_LOSS);                // a third drone's fault
    CHECK(fate("bad", "", 0, 0.0).cause == AW_CAUSE_BASE_LOSS);

    // What gets through has no cause, however likely the loss was.
    const aw_radio_outcome through = fate("q", zone(20, 10, 1e-12), 0, 1e-12);
    CHECK(through.outcome == AW_OUT_DELIVERED && through.cause == 0);
}

/* ---- Ground link --------------------------------------------------------- */

// Drone 0 near the station, drone 1 far from it.
std::string ground_scene(const std::string& station, const std::string& extra = "") {
    return scene(drone(0, "q", 10, 10) + "," + drone(1, "q", 80, 80),
                 "\"ground\":{\"x\":0,\"y\":0," + station + "}," + extra);
}

void test_uplink() {
    aw::World w = make_world(ground_scene(R"("range":50,"delay":0.1)"));
    outcomes(w);
    step_ground(w, {velocity(0, 1), velocity(1, 1)});
    std::vector<aw_radio_outcome> o = of_link(outcomes(w), AW_LINK_UPLINK);
    CHECK(o.size() == 1 &&
          is(o[0], AW_LINK_UPLINK, -1, -1, 1, AW_OUT_OUT_OF_RANGE, 0, 0));
    for (int k = 0; k < 4; ++k) step_ground(w);
    o = of_link(outcomes(w), AW_LINK_UPLINK);
    CHECK(o.size() == 1 && is(o[0], AW_LINK_UPLINK, -1, -1, 0, AW_OUT_DELIVERED, 0, 0.1));

    // "No command" is no message, and neither is a direct command.
    step_ground(w, {{0, AW_CMD_NONE, 0, 0}});
    step(w, {velocity(0, 1)});
    for (int k = 0; k < 10; ++k) step_ground(w);
    CHECK(of_link(outcomes(w), AW_LINK_UPLINK).empty());

    // The drone fails while the command is on its way, then before it is sent.
    const double sent = w.time();
    step_ground(w, {velocity(0, 2)});
    inject(w, AW_FAULT_DRONE_FAILURE, 0);
    for (int k = 0; k < 4; ++k) step_ground(w);
    o = of_link(outcomes(w), AW_LINK_UPLINK);
    CHECK(o.size() == 1 && is(o[0], AW_LINK_UPLINK, -1, -1, 0, AW_OUT_RECEIVER_GONE, sent,
                              sent + 0.1));
    const double after = w.time();
    step_ground(w, {velocity(0, 3)});
    o = of_link(outcomes(w), AW_LINK_UPLINK);
    CHECK(o.size() == 1 && is(o[0], AW_LINK_UPLINK, -1, -1, 0, AW_OUT_RECEIVER_GONE, after,
                              after));
}

void test_downlink() {
    // Without delay it is there at once, from the first observation on.
    aw::World now = make_world(ground_scene(R"("range":50)"));
    std::vector<aw_radio_outcome> o = outcomes(now);
    CHECK(o.size() == 2);
    if (o.size() == 2) {
        CHECK(is(o[0], AW_LINK_DOWNLINK, -1, 1, -1, AW_OUT_OUT_OF_RANGE, 0, 0));
        CHECK(is(o[1], AW_LINK_DOWNLINK, -1, 0, -1, AW_OUT_DELIVERED, 0, 0));
    }
    step(now);  // a plain step sends observations too
    o = outcomes(now);
    CHECK(o.size() == 2 &&
          is(o[1], AW_LINK_DOWNLINK, -1, 0, -1, AW_OUT_DELIVERED, 0.02, 0.02));

    // Delayed, and still delivered if the drone fails after sending.
    aw::World w = make_world(ground_scene(R"("range":500,"delay":0.1)"));
    CHECK(outcomes(w).empty());
    inject(w, AW_FAULT_DRONE_FAILURE, 1);
    for (int k = 0; k < 5; ++k) step_ground(w);
    o = outcomes(w);
    CHECK(o.size() == 2);
    if (o.size() == 2) {
        CHECK(is(o[0], AW_LINK_DOWNLINK, -1, 0, -1, AW_OUT_DELIVERED, 0, 0.1));
        CHECK(is(o[1], AW_LINK_DOWNLINK, -1, 1, -1, AW_OUT_DELIVERED, 0, 0.1));
    }
    // The failed drone sends nothing more.
    for (int k = 0; k < 20; ++k) step_ground(w);
    o = outcomes(w);
    CHECK(o.size() == 20);
    for (const aw_radio_outcome& r : o) CHECK(r.from_id == 0);

    // An observation overtaken by a newer one has still arrived.
    aw::World fast = make_world(ground_scene(R"("range":500)"));
    inject(fast, AW_FAULT_RADIO_DELAY, 0, 0.1);
    step(fast);
    const aw_fault short_delay{AW_FAULT_RADIO_DELAY, 1, 0, 0, 0.02, 0.1};
    std::string error;
    CHECK(fast.inject(&short_delay, error) == AW_OK);
    for (int k = 0; k < 20; ++k) step(fast);
    int from_one = 0;
    for (const aw_radio_outcome& r : outcomes(fast)) {
        CHECK(r.outcome == AW_OUT_DELIVERED);
        from_one += r.from_id == 1;
    }
    CHECK(from_one == 22 && fast.state().downlink.size() == 5);  // drone 0's last five
}

void test_ground_causes() {
    // One command to drone 0 and the observation that follows it.
    const auto check_both = [](const std::string& station, const std::string& extra,
                               const std::vector<int>& faults, int cause) {
        aw::World w = make_world(ground_scene(station, extra));
        outcomes(w);
        for (const int kind : faults) inject(w, kind, 0, 1.0);
        step_ground(w, {velocity(0, 1)});
        const std::vector<aw_radio_outcome> o = outcomes(w);
        const std::vector<aw_radio_outcome> up = of_link(o, AW_LINK_UPLINK);
        const std::vector<aw_radio_outcome> down = of_link(o, AW_LINK_DOWNLINK);
        CHECK(up.size() == 1 && down.size() == 2);
        if (up.size() != 1 || down.size() != 2) return;
        CHECK(is(up[0], AW_LINK_UPLINK, -1, -1, 0, AW_OUT_LOST, 0, 0, cause));
        bool found = false;
        for (const aw_radio_outcome& r : down) {
            if (r.from_id != 0) continue;
            found = is(r, AW_LINK_DOWNLINK, -1, 0, -1, AW_OUT_LOST, 0.02, 0.02, cause);
        }
        CHECK(found);
    };
    const std::string clean = R"("range":500)";
    const std::string lossy = R"("range":500,"loss":1)";
    check_both(lossy, "", {}, AW_CAUSE_BASE_LOSS);
    check_both(clean, "", {AW_FAULT_GROUND_LINK_LOSS}, AW_CAUSE_FAULT);
    check_both(clean, "", {AW_FAULT_RADIO_LOSS}, AW_CAUSE_FAULT);
    check_both(clean, zone(0, 0, 1), {}, AW_CAUSE_JAMMING);    // round the station
    check_both(clean, zone(10, 10, 1), {}, AW_CAUSE_JAMMING);  // round the drone
    check_both(lossy, "", {AW_FAULT_GROUND_LINK_LOSS}, AW_CAUSE_BASE_LOSS | AW_CAUSE_FAULT);
    check_both(lossy, zone(10, 10, 1), {}, AW_CAUSE_BASE_LOSS | AW_CAUSE_JAMMING);
    check_both(clean, zone(0, 0, 1), {AW_FAULT_GROUND_LINK_LOSS},
               AW_CAUSE_FAULT | AW_CAUSE_JAMMING);
    check_both(lossy, zone(10, 10, 1), {AW_FAULT_RADIO_LOSS}, kAll);
}

/* ---- Counting, reading, snapshots ---------------------------------------- */

// 30 drones with lossy delayed links, jamming, faults, and batteries that run
// out during the run. No drone failures: who is active when a step starts is
// then who is active when its messages are resolved.
std::string busy() {
    std::string drones;
    for (int i = 0; i < 30; ++i) {
        if (i) drones += ",";
        drones += drone(i, i % 3 ? "q" : "weak", 5 + 9 * (i % 6), 5 + 9 * (i / 6));
    }
    const std::string rest =
        R"("sensors":{},"radio":{"range":25,"loss":0.2,"delay":0.07})";
    return "{\"format\":1,\"name\":\"m6\",\"world\":{\"width\":100,\"height\":100},"
           "\"time_limit\":100000,"
           "\"radio_zones\":[{\"shape\":{\"type\":\"rect\",\"x\":0,\"y\":0,\"w\":20,"
           "\"h\":20},\"loss\":0.5}],"
           "\"ground\":{\"x\":0,\"y\":0,\"range\":40,\"loss\":0.2,\"delay\":0.09},"
           "\"faults\":["
           "{\"chance_per_s\":0.3,\"drone\":\"all\",\"fault\":\"radio_loss\","
           "\"strength\":0.5,\"duration\":1},"
           "{\"chance_per_s\":0.3,\"drone\":\"all\",\"fault\":\"radio_delay\","
           "\"duration\":1},"
           "{\"chance_per_s\":0.2,\"drone\":\"all\",\"fault\":\"ground_link_loss\","
           "\"duration\":1}],"
           "\"drone_types\":{\"q\":{\"radius\":0.3," +
           rest + "},\"weak\":{\"radius\":0.3," + rest +
           ",\"battery\":{\"hover_drain\":0.3}}},\"drones\":[" + drones + "]}";
}

// One step of the busy scene: every third active drone broadcasts, one in five
// sends to a single drone, and every drone gets a command.
void busy_step(aw::World& w, int k, bool talk, std::vector<aw_radio_msg>* sent) {
    std::vector<aw_radio_msg> msgs;
    std::vector<aw_command> cmds;
    for (int i = 0; i < 30; ++i) {
        cmds.push_back(velocity(i, (k / 20) % 2 ? 0.5 : -0.5));
        if (!talk || w.state().status[i] != AW_DRONE_ACTIVE) continue;
        if ((i + k) % 3 == 0) msgs.push_back({100 * k + i, i, -1, 0});
        if ((i + k) % 5 == 0) msgs.push_back({100 * k + 50 + i, i, (i + k) % 30, 0});
    }
    send(w, msgs);
    if (sent) *sent = msgs;
    step_ground(w, talk ? cmds : std::vector<aw_command>());
}

void test_counts() {
    aw::World w = make_world(busy(), 4);
    size_t radio = 0, up = 0, down = 30;  // 30: the observations of step 0
    std::vector<aw_radio_outcome> all = outcomes(w);
    size_t received = 0;
    for (int k = 0; k < 400; ++k) {
        const bool talk = k < 250;  // then let everything arrive (up to 2.1 s)
        std::vector<int32_t> before = w.state().status;
        size_t active = 0;
        for (const int32_t s : before) active += s == AW_DRONE_ACTIVE;
        std::vector<aw_radio_msg> msgs;
        busy_step(w, k, talk, &msgs);
        for (const aw_radio_msg& m : msgs) {
            if (m.to_id == -1) {
                radio += active - 1;  // sent x receivers
            } else if (m.to_id != m.from_id) {
                radio += 1;
            }
        }
        if (talk) up += 30;
        for (const int32_t s : w.state().status) down += s == AW_DRONE_ACTIVE;
        aw_radio_msg m;
        while (w.received(&m, 1) == 1) ++received;
        for (const aw_radio_outcome& o : outcomes(w)) all.push_back(o);
    }
    CHECK(w.state().in_flight.empty() && w.state().uplink.empty());
    CHECK(of_link(all, AW_LINK_RADIO).size() == radio);
    CHECK(of_link(all, AW_LINK_UPLINK).size() == up);
    CHECK(of_link(all, AW_LINK_DOWNLINK).size() + w.state().downlink.size() == down);

    // Every fate that can happen on a link did, and only those.
    int seen[3][6] = {};
    size_t delivered = 0;
    double last = 0.0;
    for (const aw_radio_outcome& o : all) {
        ++seen[o.link][o.outcome];
        delivered += o.link == AW_LINK_RADIO && o.outcome == AW_OUT_DELIVERED;
        CHECK(o.done >= last && o.done >= o.sent);  // in the order finalised
        last = o.done;
        CHECK((o.cause != 0) == (o.outcome == AW_OUT_LOST));
        if (o.outcome == AW_OUT_LOST) CHECK(o.cause & AW_CAUSE_BASE_LOSS);
        if (o.outcome == AW_OUT_OUT_OF_RANGE || o.outcome == AW_OUT_LOST) {
            CHECK(o.done == o.sent);
        }
    }
    CHECK(delivered == received);
    for (int link = AW_LINK_RADIO; link <= AW_LINK_DOWNLINK; ++link) {
        CHECK(seen[link][AW_OUT_DELIVERED] > 0);
        CHECK(seen[link][AW_OUT_OUT_OF_RANGE] > 0);
        CHECK(seen[link][AW_OUT_LOST] > 0);
        CHECK((seen[link][AW_OUT_RECEIVER_GONE] > 0) == (link != AW_LINK_DOWNLINK));
        CHECK(seen[link][AW_OUT_SENDER_GONE] == 0);  // nobody fails before sending
    }
}

bool same(const std::vector<aw_radio_outcome>& a, const std::vector<aw_radio_outcome>& b) {
    return a.size() == b.size() &&
           (a.empty() || std::memcmp(a.data(), b.data(), a.size() * sizeof(a[0])) == 0);
}

void test_reading_and_snapshot() {
    aw::World w = make_world(busy(), 6), twin = make_world(busy(), 6);
    for (int k = 0; k < 40; ++k) {
        busy_step(w, k, true, nullptr);
        busy_step(twin, k, true, nullptr);
    }
    const std::vector<aw_radio_outcome> all = outcomes(twin);
    CHECK(all.size() > 100);

    // Reading removes what was read; the rest stays.
    aw_radio_outcome some[7];
    CHECK(w.radio_outcomes(some, 0) == 0);
    CHECK(w.radio_outcomes(some, 7) == 7);
    CHECK(w.state().outcomes.size() == all.size() - 7);
    CHECK(same({some, some + 7}, {all.begin(), all.begin() + 7}));

    // Unread ones are in the snapshot, as are the messages still under way.
    CHECK(!w.state().in_flight.empty() && !w.state().uplink.empty() &&
          !w.state().downlink.empty());
    const std::vector<uint8_t> saved = w.snapshot();
    const auto rest = [](aw::World& world) {
        for (int k = 40; k < 90; ++k) busy_step(world, k, true, nullptr);
        return outcomes(world);
    };
    const std::vector<aw_radio_outcome> first = rest(w);
    CHECK(first.size() > all.size() &&
          same({first.begin(), first.begin() + static_cast<std::ptrdiff_t>(all.size() - 7)},
               {all.begin() + 7, all.end()}));

    std::string error;
    CHECK(w.restore(saved.data(), saved.size(), error));
    CHECK(w.snapshot() == saved);
    CHECK(same(rest(w), first));

    aw::World other = make_world(busy(), 99);
    CHECK(other.restore(saved.data(), saved.size(), error));
    CHECK(same(rest(other), first));

    // Never reading them changes nothing else.
    aw::World read = make_world(busy(), 6), unread = make_world(busy(), 6);
    for (int k = 0; k < 40; ++k) {
        busy_step(read, k, true, nullptr);
        outcomes(read);
        busy_step(unread, k, true, nullptr);
    }
    unread.state().outcomes.clear();
    CHECK(read.snapshot() == unread.snapshot());
}

// Reading a few at a time, slower than they come in, gives every record once and
// in order, also when the queue moves the unread ones up.
void test_partial_reading() {
    aw::World w = make_world(busy(), 6), twin = make_world(busy(), 6);
    std::vector<aw_radio_outcome> got, all;
    const auto read = [&](size_t max) {
        std::vector<aw_radio_outcome> some(max);
        const int n = w.radio_outcomes(some.data(), static_cast<int>(max));
        got.insert(got.end(), some.begin(), some.begin() + n);
    };
    for (int k = 0; k < 60; ++k) {
        busy_step(w, k, true, nullptr);
        busy_step(twin, k, true, nullptr);
        const std::vector<aw_radio_outcome> now = outcomes(twin);
        all.insert(all.end(), now.begin(), now.end());
        // Less than half of what waits, then more than half, now and then all.
        const size_t waiting = w.state().outcomes.size();
        read(waiting / 3 + 1);
        if (k % 4 == 1) read(w.state().outcomes.size() * 3 / 4 + 1);
        if (k % 17 == 16) read(w.state().outcomes.size() + 1);
        CHECK(got.size() + w.state().outcomes.size() == all.size());
    }
    const std::vector<aw_radio_outcome> rest = outcomes(w);
    got.insert(got.end(), rest.begin(), rest.end());
    CHECK(same(got, all));
}

void test_m6_api() {
    CHECK(aw_api_version() == AW_API_VERSION);
    const std::string json = ground_scene(R"("range":500)");
    aw_world* w = aw_create(json.c_str(), 1, 0);
    CHECK(w != nullptr);
    if (!w) return;
    aw_radio_outcome o[4];
    CHECK(aw_radio_outcomes(w, nullptr, 0) == 0);
    CHECK(aw_radio_outcomes(w, nullptr, 1) == AW_ERR_INVALID_ARG);
    CHECK(aw_radio_outcomes(w, o, -1) == AW_ERR_INVALID_ARG);
    CHECK(std::string(aw_last_error(w)).find("aw_radio_outcomes") == 0);
    CHECK(aw_radio_outcomes(w, o, 1) == 1 && o[0].from_id == 0);
    CHECK(aw_radio_outcomes(w, o, 4) == 1 && o[0].from_id == 1);
    CHECK(aw_radio_outcomes(w, o, 4) == 0);
    aw_destroy(w);
    CHECK(aw_radio_outcomes(nullptr, o, 4) == AW_ERR_INVALID_ARG);
}

}  // namespace

std::vector<Test> m6_tests() {
    return {
        {"radio_delivered_and_range", test_radio_delivered_and_range},
        {"radio_delay_and_gone", test_radio_delay_and_gone},
        {"radio_causes", test_radio_causes},
        {"uplink", test_uplink},
        {"downlink", test_downlink},
        {"ground_causes", test_ground_causes},
        {"outcome_counts", test_counts},
        {"outcome_reading_and_snapshot", test_reading_and_snapshot},
        {"outcome_partial_reading", test_partial_reading},
        {"m6_api", test_m6_api},
    };
}

}  // namespace aw_test
