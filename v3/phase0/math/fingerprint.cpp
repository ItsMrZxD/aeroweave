// What the seven maths functions return, in one of two builds: pm (default) or
// the system library (-DPM_USE_STD). See docs/how-it-was-checked.md.
//
//   fingerprint          one hash per function over the result bits, as JSON
//   fingerprint bench    ns per call, pm and std side by side, as JSON
//   fingerprint eval     reads "name a [b]" lines, prints "a b result" (accuracy.py)
#include <algorithm>
#include <chrono>
#include <cinttypes>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <vector>

#include "pmath.h"

#ifdef PM_USE_STD
namespace under_test = std;
#else
namespace under_test = pm;
#endif

namespace {

enum Fn { kSin, kCos, kTan, kExp, kLog, kAtan2, kHypot, kCount };
const char* const kNames[kCount] = {"sin", "cos", "tan", "exp", "log", "atan2", "hypot"};
bool two_args(int f) { return f == kAtan2 || f == kHypot; }

double call(int f, double a, double b) {
    switch (f) {
        case kSin: return under_test::sin(a);
        case kCos: return under_test::cos(a);
        case kTan: return under_test::tan(a);
        case kExp: return under_test::exp(a);
        case kLog: return under_test::log(a);
        case kAtan2: return under_test::atan2(a, b);
        default: return under_test::hypot(a, b);
    }
}

/* ---- Inputs: built from random bits with exact arithmetic only ---------- */

struct Random {  // xorshift64*
    uint64_t s;

    uint64_t next() {
        s ^= s >> 12;
        s ^= s << 25;
        s ^= s >> 27;
        return s * 0x2545F4914F6CDD1DULL;
    }
    double uniform(double lo, double hi) {
        return lo + (hi - lo) * (static_cast<double>(next() >> 11) * 0x1.0p-53);
    }
    // A random mantissa with a biased exponent in [low, high] (0 is subnormal).
    double with_exponent(int low, int high, bool negative_too) {
        const uint64_t r = next();
        const uint64_t e =
            static_cast<uint64_t>(low) + next() % static_cast<uint64_t>(high - low + 1);
        const uint64_t sign = negative_too ? (r & 0x8000000000000000ULL) : 0;
        return pm::detail::from_bits(sign | (e << 52) | (r & 0x000fffffffffffffULL));
    }
};

void draw(Random& r, int f, int i, double& a, double& b) {
    const double pi = 0x1.921fb54442d18p+1;
    const int which = i % 4;
    b = 0.0;
    switch (f) {
        case kSin:
        case kCos:
        case kTan:
            if (which == 0) a = r.uniform(-pi, pi);
            else if (which == 1) a = r.uniform(-1000.0, 1000.0);
            else if (which == 2) a = r.uniform(-1e5, 1e5);
            else a = r.with_exponent(0, 2046, true);
            break;
        case kExp:
            if (which == 0) a = r.uniform(-1.0, 1.0);
            else if (which == 1) a = r.uniform(-40.0, 40.0);
            else if (which == 2) a = r.uniform(-750.0, 710.0);
            else a = r.with_exponent(963, 1033, true);  // 2^-60 to 2^10
            break;
        case kLog:
            if (which == 0) a = r.uniform(0.0, 2.0);
            else if (which == 1) a = 1.0 + r.uniform(-1e-6, 1e-6);
            else if (which == 2) a = r.uniform(0.0, 1000.0);
            else a = r.with_exponent(0, 2046, false);
            break;
        default:  // atan2 and hypot
            if (which == 0) {
                a = r.uniform(-100.0, 100.0);
                b = r.uniform(-100.0, 100.0);
            } else if (which == 1) {
                a = r.uniform(-1.0, 1.0);
                b = r.uniform(-1.0, 1.0);
            } else if (which == 2) {
                a = r.with_exponent(0, 2046, true);
                b = r.with_exponent(0, 2046, true);
            } else {  // about the same size, at any size
                a = r.with_exponent(0, 2046, true);
                const int e = static_cast<int>((pm::detail::bits(a) >> 52) & 0x7ff);
                b = r.with_exponent(std::max(e - 32, 0), std::min(e + 32, 2046), true);
            }
    }
}

std::vector<double> special_values() {
    using limits = std::numeric_limits<double>;
    const double pi = 0x1.921fb54442d18p+1;
    return {0.0, -0.0, 1.0, -1.0, 0.5, -0.5, 2.0, -2.0, pi / 4, -pi / 4, pi / 2, -pi / 2, pi,
            -pi, 1.5 * pi, 2 * pi, 0x1.62e42fefa39efp-1 /* ln 2 */, 10.0, 1e5, -1e5,
            823549.6, 823550.0, 1e22, 1e300, -1e300, 0x1.62e42fefa39efp+9, 709.79, -708.5,
            -0x1.74910d52d3051p+9, -745.14, limits::min(), limits::denorm_min(),
            -limits::denorm_min(), limits::max(), -limits::max(), limits::infinity(),
            -limits::infinity(), limits::quiet_NaN()};
}

/* ---- Hashes ------------------------------------------------------------- */

struct Hash {  // FNV-1a, 64 bit, over the bytes of the result, lowest first
    uint64_t h = 0xCBF29CE484222325ULL;

    void add(double x) {
        // NaN signs and payloads differ between processors and do not matter.
        const uint64_t u = pm::detail::is_nan(x) ? 0x7ff8000000000000ULL : pm::detail::bits(x);
        for (int i = 0; i < 8; ++i) {
            h ^= (u >> (8 * i)) & 0xff;
            h *= 0x100000001B3ULL;
        }
    }
};

const int kInputs = 2000000;

int hashes() {
    const std::vector<double> special = special_values();
    std::printf("{");
    for (int f = 0; f < kCount; ++f) {
        Hash hash;
        Random r{0x9E3779B97F4A7C15ULL + static_cast<uint64_t>(f)};
        double a = 0.0, b = 0.0;
        for (int i = 0; i < kInputs; ++i) {
            draw(r, f, i, a, b);
            hash.add(call(f, a, b));
        }
        for (const double x : special) {
            if (!two_args(f)) {
                hash.add(call(f, x, 0.0));
                continue;
            }
            for (const double y : special) hash.add(call(f, x, y));
        }
        std::printf("%s\"%s\": \"%016" PRIx64 "\"", f ? ", " : "", kNames[f], hash.h);
    }
    std::printf("}\n");
    return 0;
}

/* ---- Speed -------------------------------------------------------------- */

const size_t kBenchInputs = 1 << 20;
const int kBenchRuns = 9;

volatile uint64_t g_sink;  // the results must be used, or the loop goes away

template <class F>
double ns_per_call(F f, const std::vector<double>& a, const std::vector<double>& b) {
    const auto start = std::chrono::steady_clock::now();
    uint64_t sum = 0;
    for (size_t i = 0; i < a.size(); ++i) sum += pm::detail::bits(f(a[i], b[i]));
    const auto stop = std::chrono::steady_clock::now();
    g_sink = sum;
    return std::chrono::duration<double, std::nano>(stop - start).count() /
           static_cast<double>(a.size());
}

double median(std::vector<double> v) {
    std::sort(v.begin(), v.end());
    return v[v.size() / 2];
}

// The ranges a simulation uses, not the extremes the hashes cover.
template <class Portable, class Standard>
void bench_one(const char* name, double lo, double hi, Portable portable, Standard standard,
               bool first) {
    std::vector<double> a(kBenchInputs), b(kBenchInputs);
    Random r{0x2545F4914F6CDD1DULL};
    for (size_t i = 0; i < kBenchInputs; ++i) {
        a[i] = r.uniform(lo, hi);
        b[i] = r.uniform(lo, hi);
    }
    std::vector<double> p, s;
    for (int run = 0; run < kBenchRuns; ++run) {  // in turns, so drift hits both
        p.push_back(ns_per_call(portable, a, b));
        s.push_back(ns_per_call(standard, a, b));
    }
    std::printf("%s\"%s\": {\"portable_ns\": %.3f, \"standard_ns\": %.3f}", first ? "" : ", ",
                name, median(p), median(s));
}

int bench() {
    std::printf("{");
    bench_one("sin", -10.0, 10.0, [](double x, double) { return pm::sin(x); },
              [](double x, double) { return std::sin(x); }, true);
    bench_one("cos", -10.0, 10.0, [](double x, double) { return pm::cos(x); },
              [](double x, double) { return std::cos(x); }, false);
    bench_one("tan", -10.0, 10.0, [](double x, double) { return pm::tan(x); },
              [](double x, double) { return std::tan(x); }, false);
    bench_one("exp", -20.0, 20.0, [](double x, double) { return pm::exp(x); },
              [](double x, double) { return std::exp(x); }, false);
    bench_one("log", 1e-6, 1000.0, [](double x, double) { return pm::log(x); },
              [](double x, double) { return std::log(x); }, false);
    bench_one("atan2", -100.0, 100.0, [](double y, double x) { return pm::atan2(y, x); },
              [](double y, double x) { return std::atan2(y, x); }, false);
    bench_one("hypot", -100.0, 100.0, [](double x, double y) { return pm::hypot(x, y); },
              [](double x, double y) { return std::hypot(x, y); }, false);
    std::printf("}\n");
    return 0;
}

/* ---- Single values ------------------------------------------------------ */

int eval() {
    char name[16], first[64], second[64];
    while (std::scanf("%15s %63s", name, first) == 2) {
        int f = 0;
        while (f < kCount && std::strcmp(name, kNames[f]) != 0) ++f;
        if (f == kCount) return 2;
        const double a = std::strtod(first, nullptr);
        double b = 0.0;
        if (two_args(f)) {
            if (std::scanf("%63s", second) != 1) return 2;
            b = std::strtod(second, nullptr);
        }
        std::printf("%a %a %a\n", a, b, call(f, a, b));
    }
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc == 1) return hashes();
    if (std::strcmp(argv[1], "bench") == 0) return bench();
    if (std::strcmp(argv[1], "eval") == 0) return eval();
    std::fprintf(stderr, "usage: fingerprint [bench|eval]\n");
    return 2;
}
