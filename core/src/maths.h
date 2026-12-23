// The maths that IEEE 754 does not define exactly, picked per world: the system
// library for models 1 to 3 (their pinned runs were recorded with it), pm:: for
// model 4 (the same bits everywhere). Code that both kinds of world can reach
// calls it through this, and no other file of the engine names the system's
// sin, cos, tan, exp, log, atan2 or hypot (tests/test_portable_maths.py).
// + - * / sqrt, fabs, floor, ceil, round, fmod and remainder are exact
// everywhere and stay std::.
#ifndef AW_MATHS_H
#define AW_MATHS_H

#include <cmath>

#include "pmath.h"

namespace aw {

// The portable path is a real call: inlined, pm::'s long bodies swell the hot
// loops that models 1 to 3 run and cost them a few percent.
namespace portable_call {
[[gnu::noinline]] inline double sin(double x) { return pm::sin(x); }
[[gnu::noinline]] inline double cos(double x) { return pm::cos(x); }
[[gnu::noinline]] inline double tan(double x) { return pm::tan(x); }
[[gnu::noinline]] inline double exp(double x) { return pm::exp(x); }
[[gnu::noinline]] inline double log(double x) { return pm::log(x); }
[[gnu::noinline]] inline double atan2(double y, double x) { return pm::atan2(y, x); }
[[gnu::noinline]] inline double hypot(double x, double y) { return pm::hypot(x, y); }
}  // namespace portable_call

struct Maths {
    bool portable = false;  // true: pm::

    double sin(double x) const { return portable ? portable_call::sin(x) : std::sin(x); }
    double cos(double x) const { return portable ? portable_call::cos(x) : std::cos(x); }
    double tan(double x) const { return portable ? portable_call::tan(x) : std::tan(x); }
    double exp(double x) const { return portable ? portable_call::exp(x) : std::exp(x); }
    double log(double x) const { return portable ? portable_call::log(x) : std::log(x); }
    double atan2(double y, double x) const {
        return portable ? portable_call::atan2(y, x) : std::atan2(y, x);
    }
    double hypot(double x, double y) const {
        return portable ? portable_call::hypot(x, y) : std::hypot(x, y);
    }
    // Both of one angle: written side by side, the compiler still merges the two
    // library calls into one, as models 1 to 3 were recorded.
    void sincos(double x, double& s, double& c) const {
        if (portable) {
            s = portable_call::sin(x);
            c = portable_call::cos(x);
        } else {
            s = std::sin(x);
            c = std::cos(x);
        }
    }
};

}  // namespace aw

#endif  // AW_MATHS_H
