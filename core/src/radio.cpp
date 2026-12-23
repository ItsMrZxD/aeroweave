// Radio: only the envelopes live here, the payloads stay in Python.
// The ground-station link is here too.
// Rules: docs/design.md.
#include <algorithm>
#include <cmath>
#include <tuple>

#include "world.h"

namespace aw {
namespace {

// A delay this close to a whole number of ticks (in ticks) is that whole number.
const double kTickSnap = 1e-6;

// Order of deliveries: delivery time, message id, receiver id.
bool earlier(const InFlight& a, const InFlight& b) {
    return std::tie(a.when, a.msg.msg_id, a.msg.to_id) <
           std::tie(b.when, b.msg.msg_id, b.msg.to_id);
}

// Keeps a queue sorted by due tick; equal ones stay in the order they were sent.
template <class T>
void insert_by_due(std::deque<T>& queue, const T& item) {
    const auto spot = std::upper_bound(
        queue.begin(), queue.end(), item.due,
        [](int64_t due, const T& other) { return due < other.due; });
    queue.insert(spot, item);
}

}  // namespace

namespace {

// True if the zone holds the point (models 1 and 2: a zone has every height).
bool in_zone(const RadioZone& zone, Vec3 p) {
    return inside_shape(zone.shape, {p.x, p.y}) && in_height(zone.shape, p.z);
}

}  // namespace

double World::link_loss(double loss, Vec3 a, Vec3 b, double keep) const {
    for (const RadioZone& zone : scenario_.radio_zones) {
        if (in_zone(zone, a) || in_zone(zone, b)) keep *= 1.0 - zone.loss;
    }
    // With nothing extra the base chance is used exactly as it is.
    return keep == 1.0 ? loss : 1.0 - (1.0 - loss) * keep;
}

int32_t World::loss_cause(double base, Vec3 a, Vec3 b, bool fault) const {
    int32_t cause = 0;
    if (base > 0.0) cause |= AW_CAUSE_BASE_LOSS;
    if (fault) cause |= AW_CAUSE_FAULT;
    for (const RadioZone& zone : scenario_.radio_zones) {
        if (zone.loss > 0.0 && (in_zone(zone, a) || in_zone(zone, b))) {
            cause |= AW_CAUSE_JAMMING;
        }
    }
    return cause;
}

void World::finalise(int64_t sent, int32_t link, int32_t msg_id, int32_t from_id,
                     int32_t to_id, int32_t outcome, int32_t cause) {
    if (state_.outcome_detail == AW_OUTCOMES_OFF) return;
    // Only radio ones: the ground link has at most two records per drone and step.
    if (state_.outcome_detail == AW_OUTCOMES_NO_OUT_OF_RANGE && link == AW_LINK_RADIO &&
        outcome == AW_OUT_OUT_OF_RANGE) {
        ++state_.out_of_range[index_of(from_id)];
        return;
    }
    aw_radio_outcome o{};
    o.sent = static_cast<double>(sent) * kDt;
    o.done = time();
    o.link = link;
    o.msg_id = msg_id;
    o.from_id = from_id;
    o.to_id = to_id;
    o.outcome = outcome;
    o.cause = cause;
    state_.outcomes.push_back(o);
}

double World::arrival(double delay) const {
    double when = static_cast<double>(state_.tick) + delay / kDt;
    if (std::fabs(when - std::round(when)) <= kTickSnap) when = std::round(when);
    return when;
}

int World::set_outcome_detail(int level, std::string& error) {
    if (level < AW_OUTCOMES_ALL || level > AW_OUTCOMES_OFF) {
        error = "aw_set_outcome_detail: unknown level " + std::to_string(level);
        return AW_ERR_INVALID_ARG;
    }
    state_.outcome_detail = level;
    if (level == AW_OUTCOMES_OFF) state_.outcomes.clear();
    return AW_OK;
}

int World::send(const aw_radio_msg* msgs, int n, std::string& error) {
    if (n < 0 || (n > 0 && !msgs)) {
        error = "aw_send: bad message list";
        return AW_ERR_INVALID_ARG;
    }
    // Check every message before queueing any, so an error queues nothing.
    for (int k = 0; k < n; ++k) {
        const aw_radio_msg& m = msgs[k];
        const std::string who = "aw_send: message " + std::to_string(m.msg_id) + ": ";
        const size_t from = index_of(m.from_id);
        if (from == drone_count()) {
            error = who + "unknown sender id " + std::to_string(m.from_id);
        } else if (!active(from)) {
            error = who + "sender " + std::to_string(m.from_id) + " is not active";
        } else if (!(type_of(from).radio_range > 0.0)) {
            error = who + "sender " + std::to_string(m.from_id) + " has no radio";
        } else if (m.to_id != -1 && index_of(m.to_id) == drone_count()) {
            error = who + "unknown receiver id " + std::to_string(m.to_id);
        } else {
            continue;
        }
        return AW_ERR_INVALID_ARG;
    }
    for (int k = 0; k < n; ++k) {
        aw_radio_msg m = msgs[k];
        m.pad = 0;
        state_.outbox.push_back(m);
    }
    return AW_OK;
}

// At the earliest, the first tick of this step.
int64_t World::due_after_send(double when) const {
    return std::max(state_.tick + 1, static_cast<int64_t>(std::ceil(when)));
}

// Decides, for every queued message, who gets it and when.
void World::send_outbox() {
    WorldState& s = state_;
    if (s.outbox.empty()) return;
    build_grid(max_radio_range_);  // nobody moves while we are here

    const bool list_far = s.outcome_detail == AW_OUTCOMES_ALL;
    const bool count_far = s.outcome_detail == AW_OUTCOMES_NO_OUT_OF_RANGE;
    int64_t flying = 0;  // active drones, for counting without a look at each
    if (count_far) {
        for (size_t i = 0; i < drone_count(); ++i) flying += active(i);
    }

    if (keyed_model()) std::fill(msg_no_.begin(), msg_no_.end(), 0);

    const size_t old_size = s.in_flight.size();
    for (const aw_radio_msg& m : s.outbox) {
        const size_t from = index_of(m.from_id);
        // Which of its sender's messages in this step it is (model 2).
        const int32_t number =
            keyed_model() && from < drone_count() ? msg_no_[from]++ : 0;
        // A message addressed to its own sender has no receiver: no record.
        if (from == drone_count() || m.to_id == m.from_id) continue;
        const bool broadcast = m.to_id == -1;
        // The fate of this message for one receiver, when it is known right now.
        const auto resolve = [&](int32_t to_id, int32_t outcome, int32_t cause = 0) {
            finalise(s.tick, AW_LINK_RADIO, m.msg_id, m.from_id, to_id, outcome, cause);
        };
        if (!active(from)) {  // crashed since sending
            resolve(m.to_id, AW_OUT_SENDER_GONE);
            continue;
        }
        const DroneType& type = type_of(from);

        if (broadcast) {
            find_near(from, type.radio_range);
        } else {
            near_.clear();
            const size_t to = index_of(m.to_id);
            if (to == drone_count()) continue;  // send() lets no unknown id through
            if (!active(to)) {
                resolve(m.to_id, AW_OUT_RECEIVER_GONE);
            } else if (distance(from, to) <= type.radio_range) {
                near_.push_back(to);
            } else {
                resolve(m.to_id, AW_OUT_OUT_OF_RANGE);
            }
        }

        // Broadcast: the other active drones that are not in near_ are out of
        // range. When listed, they are recorded in between, so the records stay
        // in id order; when counted, their number is all that is needed.
        if (broadcast && count_far) {
            s.out_of_range[from] += flying - 1 - static_cast<int64_t>(near_.size());
        }
        size_t next = 0;  // the first drone not yet looked at
        const auto out_of_range_before = [&](size_t end) {
            for (; next < end; ++next) {
                if (next != from && active(next)) {
                    resolve(scenario_.drones[next].id, AW_OUT_OUT_OF_RANGE);
                }
            }
        };

        const Vec3 here = position(from);
        const Effects& sender = effects_[from];
        // The same for every receiver without a delay fault of its own, so worked
        // out once per message (rounding to a tick is not free).
        const double delay = type.radio_delay + sender.radio_delay;
        const double usual = arrival(delay);
        const int64_t usual_due = due_after_send(usual);
        const bool jamming = !scenario_.radio_zones.empty();
        for (const size_t to : near_) {
            if (broadcast && list_far) {
                out_of_range_before(to);
                next = to + 1;
            }
            const Effects& receiver = effects_[to];
            const Vec3 there = position(to);
            // Without a zone or a radio fault it is the base chance.
            const double loss =
                jamming || sender.radio_loss != 0.0 || receiver.radio_loss != 0.0
                    ? link_loss(type.radio_loss, here, there,
                                (1.0 - sender.radio_loss) * (1.0 - receiver.radio_loss))
                    : type.radio_loss;
            const bool drawn =
                keyed_model() ? loss > 0.0 && uniform_keyed(s.seed, kStreamRadio, m.from_id,
                                                       scenario_.drones[to].id, s.step_count,
                                                       number) <= loss
                         : s.rng_radio[from].uniform() <= loss;
            if (drawn && !overridden(from, AW_OVR_PERFECT_RADIO) &&
                !overridden(to, AW_OVR_PERFECT_RADIO)) {  // lost
                const bool fault = sender.radio_loss > 0.0 || receiver.radio_loss > 0.0;
                resolve(scenario_.drones[to].id, AW_OUT_LOST,
                        loss_cause(type.radio_loss, here, there, fault));
                continue;
            }
            InFlight f;
            const bool own = receiver.radio_delay != 0.0;
            f.when = own ? arrival(delay + receiver.radio_delay) : usual;
            f.due = own ? due_after_send(f.when) : usual_due;
            f.sent = s.tick;
            f.msg = m;
            f.msg.to_id = scenario_.drones[to].id;
            s.in_flight.push_back(f);
        }
        if (broadcast && list_far) out_of_range_before(drone_count());
    }
    s.outbox.clear();

    const auto middle = s.in_flight.begin() + static_cast<std::ptrdiff_t>(old_size);
    std::stable_sort(middle, s.in_flight.end(), earlier);
    std::inplace_merge(s.in_flight.begin(), middle, s.in_flight.end(), earlier);
}

void World::deliver_radio() {
    WorldState& s = state_;
    // Sorted by delivery time, so everything due is at the front.
    while (!s.in_flight.empty() && s.in_flight.front().due <= s.tick) {
        const InFlight f = s.in_flight.front();
        s.in_flight.pop_front();
        const size_t to = index_of(f.msg.to_id);
        const bool there = to < drone_count() && active(to);
        if (there) s.inbox.push_back(f.msg);
        finalise(f.sent, AW_LINK_RADIO, f.msg.msg_id, f.msg.from_id, f.msg.to_id,
                 there ? AW_OUT_DELIVERED : AW_OUT_RECEIVER_GONE);
    }
}

int World::received(aw_radio_msg* out, int max) {
    int count = 0;
    while (count < max && !state_.inbox.empty()) {
        out[count++] = state_.inbox.front();
        state_.inbox.pop_front();
    }
    return count;
}

int World::radio_outcomes(aw_radio_outcome* out, int max) {
    if (max <= 0) return 0;
    return static_cast<int>(state_.outcomes.take(out, static_cast<size_t>(max)));
}

bool World::in_ground_range(size_t i) const {
    const GroundStation& g = scenario_.ground;
    const double flat = math_.hypot(state_.x[i] - g.x, state_.y[i] - g.y);
    return (three_d() ? math_.hypot(flat, state_.z[i] - g.z) : flat) <= g.range;
}

bool World::ground_link_ok(size_t i, int direction) {
    const GroundStation& g = scenario_.ground;
    const double loss =
        link_loss(g.loss, {g.x, g.y, g.z}, position(i), 1.0 - effects_[i].radio_loss);
    const bool lost =
        keyed_model() ? loss > 0.0 && uniform_keyed(state_.seed, kStreamGround,
                                               scenario_.drones[i].id, direction,
                                               state_.step_count, 0) <= loss
                 : state_.rng_ground[i].uniform() <= loss;
    if (overridden(i, AW_OVR_PERFECT_GROUND_LINK)) return true;
    return !lost && !effects_[i].ground_down;
}

int32_t World::ground_loss_cause(size_t i) const {
    const GroundStation& g = scenario_.ground;
    const bool fault = effects_[i].radio_loss > 0.0 || effects_[i].ground_down;
    return loss_cause(g.loss, {g.x, g.y, g.z}, position(i), fault);
}

// One command from the ground station, at the start of a step.
void World::send_uplink(const aw_command3& cmd, size_t i) {
    const auto resolve = [&](int32_t outcome, int32_t cause = 0) {
        finalise(state_.tick, AW_LINK_UPLINK, -1, -1, cmd.drone_id, outcome, cause);
    };
    if (!active(i)) return resolve(AW_OUT_RECEIVER_GONE);
    if (!in_ground_range(i)) return resolve(AW_OUT_OUT_OF_RANGE);
    if (!ground_link_ok(i, kUp)) return resolve(AW_OUT_LOST, ground_loss_cause(i));

    GroundCommand c;
    const double when = arrival(scenario_.ground.delay + effects_[i].radio_delay);
    // At the earliest, the first tick of this step.
    c.due = std::max(state_.tick + 1, static_cast<int64_t>(std::ceil(when)));
    c.sent = state_.tick;
    c.cmd = cmd;
    insert_by_due(state_.uplink, c);
}

void World::apply_uplink() {
    WorldState& s = state_;
    while (!s.uplink.empty() && s.uplink.front().due <= s.tick) {
        const GroundCommand c = s.uplink.front();
        s.uplink.pop_front();
        const size_t i = index_of(c.cmd.drone_id);
        const bool there = i < drone_count() && active(i);
        finalise(c.sent, AW_LINK_UPLINK, -1, -1, c.cmd.drone_id,
                 there ? AW_OUT_DELIVERED : AW_OUT_RECEIVER_GONE);
        if (!there) continue;
        s.cmd_a[i] = c.cmd.a;
        s.cmd_b[i] = c.cmd.b;
        s.cmd_c[i] = c.cmd.c;
        if (model4()) {
            s.body[i].kind = c.cmd.kind;
            s.body[i].cmd_d = c.cmd.d;
        }
    }
}

// Every active drone in range sends its new observation to the ground station.
void World::send_downlink() {
    if (!scenario_.ground.on) return;
    for (size_t i = 0; i < drone_count(); ++i) {
        if (!active(i)) continue;  // it sends nothing
        const int32_t id = scenario_.drones[i].id;
        if (!in_ground_range(i)) {
            finalise(state_.tick, AW_LINK_DOWNLINK, -1, id, -1, AW_OUT_OUT_OF_RANGE);
            continue;
        }
        if (!ground_link_ok(i, kDown)) {
            finalise(state_.tick, AW_LINK_DOWNLINK, -1, id, -1, AW_OUT_LOST,
                     ground_loss_cause(i));
            continue;
        }

        Downlink d;
        const double when = arrival(scenario_.ground.delay + effects_[i].radio_delay);
        d.due = std::max(state_.tick, static_cast<int64_t>(std::ceil(when)));
        d.made = state_.tick;
        d.obs = observation(i);
        insert_by_due(state_.downlink, d);
    }
    deliver_downlink();  // without delay it is there at once
}

void World::deliver_downlink() {
    WorldState& s = state_;
    while (!s.downlink.empty() && s.downlink.front().due <= s.tick) {
        const Downlink& d = s.downlink.front();
        const size_t i = index_of(d.obs.drone_id);
        // A newer observation may have overtaken this one.
        if (i < drone_count() && d.made >= s.ground_made[i]) {
            s.ground_obs[i] = d.obs;
            s.ground_made[i] = d.made;
        }
        // It arrived, even if it is too old to be of use.
        finalise(d.made, AW_LINK_DOWNLINK, -1, d.obs.drone_id, -1, AW_OUT_DELIVERED);
        s.downlink.pop_front();
    }
}

}  // namespace aw
