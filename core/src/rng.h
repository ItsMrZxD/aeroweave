// Seeded random numbers. Our own generator, so the same seed gives the same
// noise everywhere (docs/design.md section 14).
#ifndef AW_RNG_H
#define AW_RNG_H

#include <cmath>
#include <cstdint>

#include "maths.h"
#include "vec2.h"

namespace aw {

// SplitMix64 (Steele, Lea, Flood): the output for input x.
inline uint64_t splitmix64(uint64_t x) {
    uint64_t z = x + 0x9E3779B97F4A7C15ULL;
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
    return z ^ (z >> 31);
}

// Random streams. "stream" draws come one after another from a generator per
// (drone id, stream): see stream_seed. "keyed" draws are a hash of what they
// are for (see keyed), so they do not depend on what happened before, and two
// runs with the same seed that fly differently still get the same ones.
//
//   number, stream    model 1   model 2   key of a keyed draw: a, b, tick; k
//   0  position       stream    stream
//   1  velocity       stream    stream
//   2  heading        stream    stream
//   3  neighbour      stream    keyed     observer id, other id, step;
//                                         k 0 miss, 1 position, 2 velocity,
//                                         3 heading
//   4  radio          stream    keyed     sender id, receiver id, step;
//                                         k = which of the sender's messages
//                                         in this step
//   5  gust           stream    stream    every tick the drone is active
//   6  drift          stream    stream    GPS drift, velocity bias, compass drift
//   7  range finder   stream    stream    every step the drone is active
//   8  ground link    stream    keyed     drone id, 0 up / 1 down, step
//   9  fault chance   stream*   keyed     fault entry, drone id, step
//   10 "any" pick     stream*   keyed     fault entry, 0, step
//   11 GPS jump       keyed     keyed     fault entry (-1 = injected), drone id,
//                                         start step
//   * model 1: one stream for the world (drone id -1, number 9) serves both.
//
// Model 3 draws as model 2 does. What only it draws is keyed, under numbers of
// its own, so nothing above ever shifts:
//
//   number, what          key: a, b, tick; k
//   12 GPS height noise   drone id, 0, step
//   13 GPS height drift   drone id, 0, step
//   14 vz noise           drone id, 0, step
//   15 vz bias            drone id, 0, 0
//   16 barometer noise    drone id, 0, step
//   17 barometer drift    drone id, 0, step
//   18 neighbour dz, dvz  observer id, other id, step
//   19 range finder       drone id, beam, step; k 0 kind, 1 where, 2 noise. For
//                         every beam but the first level row (elevation 0),
//                         which keeps stream 7
//
//   22 wind field of model 4  triple, 0, 0; k 0..2 its rotation
//                         wave, 1, 0; k 0 phase, 1 rate of change
//
// A stream drone that is out of play draws nothing more from gust and range,
// which is safe: it never comes back, and no other drone uses its stream.
const int kStreamPosition = 0;
const int kStreamVelocity = 1;
const int kStreamHeading = 2;
const int kStreamNeighbour = 3;
const int kStreamRadio = 4;
const int kStreamGust = 5;
const int kStreamDrift = 6;
const int kStreamRange = 7;
const int kStreamGround = 8;
const int kStreamFaults = 9;
const int kStreamFaultPick = 10;
const int kStreamGpsJump = 11;
const int kStreamHeightNoise = 12;
const int kStreamHeightDrift = 13;
const int kStreamClimbNoise = 14;
const int kStreamClimbBias = 15;
const int kStreamBaro = 16;
const int kStreamBaroDrift = 17;
const int kStreamNeighbourZ = 18;
const int kStreamRangeRows = 19;
const int kStreamImuAccel = 20;
const int kStreamImuGyro = 21;
const int kStreamTurbulence = 22;  // model 4: see the table above

inline uint64_t stream_seed(uint64_t seed, int32_t drone_id, int sensor_index) {
    return splitmix64(seed
                      ^ (static_cast<uint64_t>(drone_id) * 0x9E3779B97F4A7C15ULL)
                      ^ (static_cast<uint64_t>(sensor_index) * 0xD1B54A32D192ED03ULL));
}

// Uniform in (0, 1] from 64 random bits: never 0, so log() is safe.
inline double unit_interval(uint64_t bits) {
    return static_cast<double>((bits >> 11) + 1) * 0x1.0p-53;
}

// Two independent standard normal values from two uniform ones (Box-Muller).
// Always said which maths: a default would let a model 4 world slip into std::.
inline Vec2 box_muller(double u1, double u2, const Maths& m) {
    const double r = std::sqrt(-2.0 * m.log(u1));
    const double angle = 6.283185307179586476925286766559 * u2;
    double s = 0.0, c = 0.0;
    m.sincos(angle, s, c);
    return {r * c, r * s};
}

// The part of a key that several draws share (all but k).
inline uint64_t keyed_base(uint64_t seed, int stream, int64_t a, int64_t b, int64_t tick) {
    uint64_t h = splitmix64(seed);
    h = splitmix64(h ^ static_cast<uint64_t>(stream));
    h = splitmix64(h ^ static_cast<uint64_t>(a));
    h = splitmix64(h ^ static_cast<uint64_t>(b));
    return splitmix64(h ^ static_cast<uint64_t>(tick));
}

// Draw k of a keyed_base.
inline uint64_t keyed_draw(uint64_t base, int k) {
    return splitmix64(base ^ static_cast<uint64_t>(k));
}

// 64 random bits that depend on the key and on nothing else.
inline uint64_t keyed(uint64_t seed, int stream, int64_t a, int64_t b, int64_t tick, int k) {
    return keyed_draw(keyed_base(seed, stream, a, b, tick), k);
}

inline double uniform_keyed(uint64_t seed, int stream, int64_t a, int64_t b, int64_t tick,
                            int k) {
    return unit_interval(keyed(seed, stream, a, b, tick, k));
}

// Two standard normal values from the bits of one keyed draw.
inline Vec2 gaussian_pair_from(uint64_t bits, const Maths& m) {
    return box_muller(unit_interval(bits), unit_interval(splitmix64(bits)), m);
}

inline Vec2 gaussian_pair_keyed(uint64_t seed, int stream, int64_t a, int64_t b, int64_t tick,
                                int k, const Maths& m) {
    return gaussian_pair_from(keyed(seed, stream, a, b, tick, k), m);
}

// xoshiro256** (Blackman, Vigna).
class Rng {
public:
    explicit Rng(uint64_t seed) {
        // The usual way to fill the state: four successive SplitMix64 outputs.
        for (int i = 0; i < 4; ++i) {
            s_[i] = splitmix64(seed + static_cast<uint64_t>(i) * 0x9E3779B97F4A7C15ULL);
        }
    }

    uint64_t next() {
        const uint64_t result = rotl(s_[1] * 5, 7) * 9;
        const uint64_t t = s_[1] << 17;
        s_[2] ^= s_[0];
        s_[3] ^= s_[1];
        s_[1] ^= s_[2];
        s_[0] ^= s_[3];
        s_[2] ^= t;
        s_[3] = rotl(s_[3], 45);
        return result;
    }

    // Uniform in (0, 1]: never 0, so log() is safe.
    double uniform() { return unit_interval(next()); }

    // Two independent standard normal values (Box-Muller).
    Vec2 gaussian_pair(const Maths& m) {
        const double u1 = uniform();
        const double u2 = uniform();
        return box_muller(u1, u2, m);
    }

private:
    static uint64_t rotl(uint64_t x, int k) { return (x << k) | (x >> (64 - k)); }

    uint64_t s_[4];
};

}  // namespace aw

#endif  // AW_RNG_H
