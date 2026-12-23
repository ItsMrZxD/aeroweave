// Faults: from the scenario (at a time, or by chance) and injected at run time.
// They start and end at the start of a control step.
// Rules: docs/design.md.
#include <algorithm>
#include <cmath>

#include "world.h"

namespace aw {
namespace {

const double kTwoPi = 6.283185307179586476925286766559;

bool has_beam(int32_t kind) {
    return kind == AW_FAULT_RANGE_DEAD_BEAM || kind == AW_FAULT_RANGE_BURST ||
           kind == AW_FAULT_ROTOR_FAILURE || kind == AW_FAULT_ROTOR_DAMAGE;
}

// Is `f` the same fault as (drone, kind, beam)? The beam only matters for the
// beam faults: faults on two different beams are two faults.
bool same_fault(const ActiveFault& f, size_t drone, int32_t kind, int32_t beam) {
    return static_cast<size_t>(f.drone) == drone && f.kind == kind &&
           (!has_beam(kind) || f.beam == beam);
}

}  // namespace

int World::inject(const aw_fault* fault, std::string& error) {
    if (!fault) {
        error = "aw_inject: no fault given";
    } else if (fault->kind < AW_FAULT_GPS_DROPOUT || fault->kind > AW_FAULT_ROTOR_DAMAGE) {
        error = "aw_inject: unknown fault kind " + std::to_string(fault->kind);
    } else if (index_of(fault->drone_id) == drone_count()) {
        error = "aw_inject: unknown drone id " + std::to_string(fault->drone_id);
    } else if (std::isnan(fault->duration)) {
        error = "aw_inject: duration is not a number";
    } else if (!fault_strength_ok(fault->kind, fault->strength)) {
        error = "aw_inject: strength is out of range for this fault";
    } else if (has_beam(fault->kind) && fault->beam < 0) {
        error = "aw_inject: bad beam number";
    } else if (fault->kind >= AW_FAULT_ROTOR_FAILURE && !model4()) {
        error = "aw_inject: rotor faults need a model 4 world";
    } else if (fault->kind >= AW_FAULT_ROTOR_FAILURE &&
               fault->beam >= type_of(index_of(fault->drone_id)).frame.rotors) {
        error = "aw_inject: the drone has no rotor " + std::to_string(fault->beam);
    } else {
        aw_fault f = *fault;
        f.pad = 0;
        state_.injected.push_back(f);
        return AW_OK;
    }
    return AW_ERR_INVALID_ARG;
}

bool World::fault_running(size_t i, int32_t kind, int32_t beam) const {
    return std::any_of(state_.faults.begin(), state_.faults.end(), [&](const ActiveFault& f) {
        return same_fault(f, i, kind, beam);
    });
}

void World::start_fault(size_t i, int32_t kind, int32_t beam, double strength,
                        int64_t duration_steps, int32_t source) {
    // Skipped, no event.
    if (!active(i) || overridden(i, AW_OVR_NO_FAULTS)) return;
    const bool already = fault_running(i, kind, beam);

    ActiveFault f;
    f.end_step = duration_steps >= kForever - state_.step_count
                     ? kForever
                     : state_.step_count + duration_steps;
    f.strength = strength;
    f.drone = static_cast<int32_t>(i);
    f.kind = kind;
    f.beam = beam;
    f.source = source;
    f.start_step = state_.step_count;
    state_.faults.push_back(f);

    // The same fault twice is still one fault: one start and one end event.
    if (already) return;
    emit(AW_EV_FAULT, scenario_.drones[i].id, -1, static_cast<double>(kind));
    if (kind != AW_FAULT_DRONE_FAILURE) return;
    if (three_d()) {
        cut_motors(i);  // it falls, and is lost where it comes down
    } else {
        lose(i, AW_LOST_FAILURE);
    }
}

// Order: ends, then the scenario's faults in file order, then injected ones.
void World::update_faults() {
    WorldState& s = state_;
    bool changed = false;

    // Under AW_OVR_NO_FAULTS a running fault ends now. A drone failure cannot be
    // undone, so it stays as it is.
    const auto over = [this, &s](const ActiveFault& f) {
        return f.end_step <= s.step_count ||
               (f.kind != AW_FAULT_DRONE_FAILURE &&
                overridden(static_cast<size_t>(f.drone), AW_OVR_NO_FAULTS));
    };
    if (std::any_of(s.faults.begin(), s.faults.end(), over)) {
        const auto first = std::stable_partition(
            s.faults.begin(), s.faults.end(),
            [&over](const ActiveFault& f) { return !over(f); });
        const std::vector<ActiveFault> ended(first, s.faults.end());
        s.faults.erase(first, s.faults.end());
        for (auto it = ended.begin(); it != ended.end(); ++it) {
            const size_t i = static_cast<size_t>(it->drone);
            const int32_t kind = it->kind;
            const int32_t beam = it->beam;
            if (fault_running(i, kind, beam)) continue;  // another one goes on
            const bool reported = std::any_of(
                ended.begin(), it,
                [&](const ActiveFault& e) { return same_fault(e, i, kind, beam); });
            if (reported) continue;
            emit(AW_EV_FAULT_END, scenario_.drones[i].id, -1, static_cast<double>(kind));
        }
        changed = true;
    }

    const size_t before = s.faults.size();
    for (size_t e = 0; e < scenario_.faults.size(); ++e) {
        const FaultEntry& entry = scenario_.faults[e];
        const int32_t source = static_cast<int32_t>(e);
        const auto start = [&](size_t i) {
            start_fault(i, entry.kind, entry.beam, entry.strength, entry.duration_steps, source);
        };
        // The drones the entry is about (not used for a timed "any").
        const size_t first = entry.target >= 0 ? static_cast<size_t>(entry.target) : 0;
        const size_t last = entry.target >= 0 ? first + 1 : drone_count();

        if (!entry.timed) {
            for (size_t i = first; i < last; ++i) {
                // One draw per target drone and step, whatever happens with it.
                const double u =
                    keyed_model() ? uniform_keyed(s.seed, kStreamFaults, source,
                                             scenario_.drones[i].id, s.step_count, 0)
                             : s.rng_faults.uniform();
                if (!(u <= entry.chance)) continue;
                const bool running = std::any_of(
                    s.faults.begin(), s.faults.end(), [&](const ActiveFault& f) {
                        return f.source == source && static_cast<size_t>(f.drone) == i;
                    });
                if (!running) start(i);
            }
        } else if (entry.start_step != s.step_count) {
            continue;
        } else if (entry.target != kTargetAny) {
            for (size_t i = first; i < last; ++i) start(i);
        } else if (keyed_model()) {
            // Any drone; if it is out of play, the next one in id order that is not.
            const size_t n = drone_count();
            const double u =
                uniform_keyed(s.seed, kStreamFaultPick, source, 0, s.step_count, 0);
            const size_t pick =
                std::min(static_cast<size_t>(u * static_cast<double>(n)), n - 1);
            for (size_t k = 0; k < n; ++k) {
                const size_t i = (pick + k) % n;
                if (!active(i)) continue;
                start(i);
                break;
            }
        } else {  // one of the active drones
            near_.clear();
            for (size_t i = 0; i < drone_count(); ++i) {
                if (active(i)) near_.push_back(i);
            }
            if (near_.empty()) continue;
            const size_t pick = static_cast<size_t>(s.rng_faults.uniform() *
                                                    static_cast<double>(near_.size()));
            start(near_[std::min(pick, near_.size() - 1)]);
        }
    }

    for (const aw_fault& f : s.injected) {
        const size_t i = index_of(f.drone_id);
        if (i == drone_count()) continue;
        int64_t steps = kForever;
        if (f.duration > 0.0) {
            steps = std::max<int64_t>(1, steps_for(f.duration, scenario_.ticks_per_step * kDt));
        }
        start_fault(i, f.kind, f.beam, f.strength, steps, -1);
    }
    s.injected.clear();

    if (changed || s.faults.size() != before) refresh_effects();
}

// The same fault twice on a drone does not stack: the one that ends last counts.
void World::refresh_effects() {
    effects_.assign(drone_count(), Effects{});
    dead_beams_.resize(drone_count());
    for (std::vector<int32_t>& beams : dead_beams_) beams.clear();
    bursts_.resize(drone_count());
    for (std::vector<Burst>& bursts : bursts_) bursts.clear();

    std::vector<ActiveFault> order = state_.faults;
    std::stable_sort(order.begin(), order.end(),
                     [](const ActiveFault& a, const ActiveFault& b) {
                         return a.end_step < b.end_step;
                     });
    for (const ActiveFault& f : order) {  // later ones overwrite
        const size_t i = static_cast<size_t>(f.drone);
        if (i >= drone_count()) continue;
        Effects& fx = effects_[i];
        switch (f.kind) {
            case AW_FAULT_GPS_DROPOUT:      fx.gps_dropout = true; break;
            case AW_FAULT_GPS_NOISE:        fx.gps_noise = f.strength; break;
            case AW_FAULT_COMPASS_DRIFT:    fx.compass_rate = f.strength; break;
            case AW_FAULT_RANGE_DEAD_BEAM:  dead_beams_[i].push_back(f.beam); break;
            case AW_FAULT_RADIO_LOSS:       fx.radio_loss = f.strength; break;
            case AW_FAULT_RADIO_DELAY:      fx.radio_delay = f.strength; break;
            case AW_FAULT_GROUND_LINK_LOSS: fx.ground_down = true; break;
            case AW_FAULT_MOTOR_WEAK:       fx.motor = f.strength; break;
            case AW_FAULT_BATTERY_DRAIN:    fx.battery = f.strength; break;
            case AW_FAULT_RANGE_BURST:      bursts_[i].push_back({f.beam, f.strength}); break;
            case AW_FAULT_BARO_DRIFT:       fx.baro_rate = f.strength; break;
            case AW_FAULT_ROTOR_FAILURE:    fx.rotor_off[f.beam] = true; break;
            case AW_FAULT_ROTOR_DAMAGE:     fx.rotor_health[f.beam] = f.strength; break;
            case AW_FAULT_GPS_JUMP: {
                // The direction comes from the fault's own key, so it is the same
                // however the run got here.
                const double angle =
                    kTwoPi * uniform_keyed(state_.seed, kStreamGpsJump, f.source,
                                           scenario_.drones[i].id, f.start_step, 0);
                double sine = 0.0, cosine = 0.0;
                math_.sincos(angle, sine, cosine);
                fx.jump_x = f.strength * cosine;
                fx.jump_y = f.strength * sine;
                break;
            }
            default: break;  // drone_failure acts once, when it starts
        }
    }
}

}  // namespace aw
