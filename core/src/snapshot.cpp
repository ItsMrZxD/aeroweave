// Snapshot and restore: the whole WorldState as bytes. Only meant to be read
// back by the same build of the engine on the same kind of machine.
//
// Layout: header (magic, format, engine model, scenario check, cheat, drone
// count), the state fields in the order of visit_state, then a hash of everything before it.
#include <algorithm>
#include <cstring>
#include <limits>
#include <type_traits>

#include "world.h"

namespace aw {
namespace {

const uint32_t kMagic = 0x504E5741;  // "AWNP"
// 3: radio outcomes. 4: overrides. 5: outcome detail. 6: engine model, seed,
// fault start step. 7: model 3 state, 3D ground-link entries
const uint32_t kFormat = 7;

uint64_t hash_bytes(const uint8_t* data, size_t size) {  // FNV-1a, 64 bit
    uint64_t h = 0xCBF29CE484222325ULL;
    for (size_t i = 0; i < size; ++i) {
        h ^= data[i];
        h *= 0x100000001B3ULL;
    }
    return h;
}

class Writer {
public:
    std::vector<uint8_t> bytes;

    template <class T>
    void value(const T& v) {
        static_assert(std::is_trivially_copyable_v<T>);
        const size_t at = bytes.size();
        bytes.resize(at + sizeof(T));
        std::memcpy(bytes.data() + at, &v, sizeof(T));
    }
    // One entry per drone: the reader knows how many.
    template <class T>
    void per_drone(const std::vector<T>& v) {
        for (const T& item : v) value(item);
    }
    // Any length.
    template <class C>
    void list(const C& c) {
        value(static_cast<uint64_t>(c.size()));
        for (const auto& item : c) value(item);
    }
};

class Reader {
public:
    Reader(const uint8_t* data, size_t size) : data_(data), left_(size) {}

    bool ok() const { return ok_; }
    bool at_end() const { return left_ == 0; }

    template <class T>
    void value(T& v) {
        static_assert(std::is_trivially_copyable_v<T>);
        if (!ok_ || left_ < sizeof(T)) {
            ok_ = false;
            return;
        }
        std::memcpy(static_cast<void*>(&v), data_, sizeof(T));
        data_ += sizeof(T);
        left_ -= sizeof(T);
    }
    template <class T>
    void per_drone(std::vector<T>& v) {
        for (T& item : v) value(item);
    }
    template <class C>
    void list(C& c) {
        using T = typename C::value_type;
        uint64_t count = 0;
        value(count);
        // Checked before resizing: a bad count must not ask for huge memory.
        if (!ok_ || count > left_ / sizeof(T)) {
            ok_ = false;
            return;
        }
        c.resize(static_cast<size_t>(count));
        for (T& item : c) value(item);
    }

private:
    const uint8_t* data_;
    size_t         left_;
    bool           ok_ = true;
};

// Every field of WorldState, once, for both directions. (InFlight has no
// padding bytes, and the C structs are filled with zeroed padding.)
template <class Archive, class State>
void visit_state(Archive& a, State& s, bool imu, bool four) {
    a.value(s.seed);
    a.value(s.tick);
    a.value(s.end_reason);
    a.per_drone(s.x);
    a.per_drone(s.y);
    a.per_drone(s.vx);
    a.per_drone(s.vy);
    a.per_drone(s.heading);
    a.per_drone(s.speed);
    a.per_drone(s.battery);
    a.per_drone(s.status);
    a.per_drone(s.cmd_a);
    a.per_drone(s.cmd_b);
    a.per_drone(s.wall_contact);
    a.per_drone(s.next_waypoint);
    a.per_drone(s.obs_x);
    a.per_drone(s.obs_y);
    a.per_drone(s.obs_vx);
    a.per_drone(s.obs_vy);
    a.per_drone(s.obs_heading);
    a.list(s.neighbours);
    a.per_drone(s.rng_position);
    a.per_drone(s.rng_velocity);
    a.per_drone(s.rng_heading);
    a.per_drone(s.rng_neighbour);
    a.per_drone(s.rng_radio);
    a.list(s.events);
    a.list(s.outbox);
    a.list(s.in_flight);
    a.list(s.inbox);
    a.value(s.step_count);
    a.per_drone(s.gust_x);
    a.per_drone(s.gust_y);
    a.per_drone(s.drift_x);
    a.per_drone(s.drift_y);
    a.per_drone(s.bias_x);
    a.per_drone(s.bias_y);
    a.per_drone(s.compass_error);
    a.per_drone(s.position_fresh);
    a.list(s.ranges);
    a.per_drone(s.rng_gust);
    a.per_drone(s.rng_drift);
    a.per_drone(s.rng_range);
    a.per_drone(s.rng_ground);
    a.value(s.rng_faults);
    a.list(s.faults);
    a.list(s.injected);
    a.list(s.uplink);
    a.list(s.downlink);
    a.per_drone(s.ground_obs);
    a.per_drone(s.ground_made);
    a.list(s.outcomes);
    a.value(s.outcome_detail);
    a.per_drone(s.out_of_range);
    a.per_drone(s.overrides);
    a.per_drone(s.z);
    a.per_drone(s.vz);
    a.per_drone(s.cmd_c);
    a.per_drone(s.thrust_x);
    a.per_drone(s.thrust_y);
    a.per_drone(s.thrust_z);
    a.per_drone(s.failed);
    a.per_drone(s.obs_z);
    a.per_drone(s.obs_vz);
    a.per_drone(s.obs_altitude);
    a.per_drone(s.drift_z);
    a.per_drone(s.bias_z);
    a.per_drone(s.baro_error);
    a.list(s.neighbour_z);
    if (imu) a.per_drone(s.imu);  // only when a drone type has an IMU: other snapshots are unchanged
    a.per_drone(s.body);          // model 4; empty on the others, so theirs are unchanged
    if (four) a.list(s.bumps);
}

static_assert(sizeof(InFlight) ==
              sizeof(double) + 2 * sizeof(int64_t) + sizeof(aw_radio_msg));
static_assert(sizeof(ActiveFault) == 3 * sizeof(int64_t) + 4 * sizeof(int32_t));
static_assert(sizeof(GroundCommand) == 2 * sizeof(int64_t) + sizeof(aw_command3));
static_assert(sizeof(Downlink) == 2 * sizeof(int64_t) + sizeof(aw_obs3));
static_assert(sizeof(aw_range) == 2 * sizeof(int32_t) + 2 * sizeof(double));
static_assert(sizeof(aw_command3) == 2 * sizeof(int32_t) + 4 * sizeof(double));
static_assert(sizeof(aw_obs3) == 2 * sizeof(int32_t) + 9 * sizeof(double));
static_assert(sizeof(ImuState) == 12 * sizeof(double));
static_assert(sizeof(Body4) ==
              (4 + 3 + kMaxRotors + 3 * 3 + 5) * sizeof(double) + 2 * sizeof(int64_t));
static_assert(sizeof(Vec2) == 2 * sizeof(double));
static_assert(sizeof(Bump) == 2 * sizeof(int32_t) + 2 * sizeof(int64_t));
static_assert(sizeof(aw_fault) == 4 * sizeof(int32_t) + 2 * sizeof(double));
static_assert(sizeof(aw_radio_outcome) == 2 * sizeof(double) + 6 * sizeof(int32_t));

}  // namespace

std::vector<uint8_t> World::snapshot() const {
    Writer w;
    w.value(kMagic);
    w.value(kFormat);
    w.value(static_cast<uint32_t>(scenario_.model));
    w.value(scenario_.check);
    w.value(static_cast<uint32_t>(cheat_ ? 1 : 0));
    w.value(static_cast<uint32_t>(drone_count()));
    visit_state(w, state_, any_imu_, model4());
    w.value(hash_bytes(w.bytes.data(), w.bytes.size()));
    return std::move(w.bytes);
}

bool World::restore(const void* data, size_t size, std::string& error) {
    const uint8_t* bytes = static_cast<const uint8_t*>(data);
    const char* const damaged = "aw_restore: not a complete, undamaged snapshot";

    uint64_t sum = 0;
    if (!bytes || size < sizeof(sum)) {
        error = damaged;
        return false;
    }
    const size_t body = size - sizeof(sum);
    std::memcpy(&sum, bytes + body, sizeof(sum));
    if (sum != hash_bytes(bytes, body)) {
        error = damaged;
        return false;
    }

    Reader r(bytes, body);
    uint32_t magic = 0, format = 0, model = 0, cheat = 0, drones = 0;
    uint64_t check = 0;
    r.value(magic);
    r.value(format);
    r.value(model);
    r.value(check);
    r.value(cheat);
    r.value(drones);
    if (!r.ok() || magic != kMagic || format != kFormat) {
        error = damaged;
        return false;
    }
    if (model != static_cast<uint32_t>(scenario_.model)) {
        error = "aw_restore: snapshot and world differ in engine model";
        return false;
    }
    if (check != scenario_.check || drones != drone_count()) {
        error = "aw_restore: snapshot is from a different scenario";
        return false;
    }
    if ((cheat != 0) != cheat_) {
        error = "aw_restore: snapshot and world differ in cheat mode";
        return false;
    }

    WorldState s = state_;  // gives the per-drone arrays their size
    visit_state(r, s, any_imu_, model4());
    if (!r.ok() || !r.at_end()) {
        error = damaged;
        return false;
    }
    state_ = std::move(s);
    refresh_effects();
    if (model4() && state_.seed != ripple_seed_) make_waves4();  // the wind goes with the seed
    // The closest approach is not part of the state: as the drones stand now.
    if (track_) {
        track_ = false;
        track_separation(true);
    }
    return true;
}

}  // namespace aw
