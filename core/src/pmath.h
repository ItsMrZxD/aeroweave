// pm: sin, cos, tan, exp, log, atan2 and hypot that give the same bits on every
// platform. The system maths libraries differ in the last bit, which is enough
// to send two runs apart.
//
// Only + - * /, comparisons, bit copies and calls IEEE 754 defines exactly
// (sqrt, fabs, fmod) are used, so every IEEE platform computes the same result.
// The build must not fuse a*b+c (-ffp-contract=off) and must not use
// -ffast-math.
//
// Accuracy is checked by accuracy.py. sin, cos and tan are accurate for
// |x| <= 2^19 pi/2 (about 823 000); beyond that they are only deterministic.
//
// The algorithms, constants and most of the code for sin, cos, tan, log and
// atan2 come from fdlibm (and its FreeBSD copy), which carries this notice:
//
// ====================================================
// Copyright (C) 1993 by Sun Microsystems, Inc. All rights reserved.
//
// Developed at SunPro, a Sun Microsystems, Inc. business.
// Permission to use, copy, modify, and distribute this
// software is freely granted, provided that this notice
// is preserved.
// ====================================================
#ifndef PM_PMATH_H
#define PM_PMATH_H

#include <cfloat>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>

#if defined(__FAST_MATH__)
#error "pmath.h needs IEEE arithmetic: build without -ffast-math"
#endif
// x87 keeps extra bits in registers. On 32-bit x86 use -msse2 -mfpmath=sse.
#if defined(__FLT_EVAL_METHOD__) && __FLT_EVAL_METHOD__ != 0 && __FLT_EVAL_METHOD__ != 16
#error "pmath.h needs double arithmetic without excess precision"
#endif

namespace pm {
namespace detail {

static_assert(std::numeric_limits<double>::is_iec559 && sizeof(double) == sizeof(uint64_t),
              "pm needs IEEE 754 doubles");

inline uint64_t bits(double x) {
    uint64_t u;
    std::memcpy(&u, &x, sizeof(u));
    return u;
}

inline double from_bits(uint64_t u) {
    double x;
    std::memcpy(&x, &u, sizeof(x));
    return x;
}

// The top 32 bits: sign, exponent and the first 20 bits of the mantissa.
inline uint32_t high_word(double x) { return static_cast<uint32_t>(bits(x) >> 32); }
inline uint32_t abs_high(double x) { return high_word(x) & 0x7fffffffU; }
inline bool sign_bit(double x) { return (bits(x) >> 63) != 0; }
inline double clear_low_word(double x) { return from_bits(bits(x) & 0xffffffff00000000ULL); }
inline double with_high_word(double x, uint32_t high) {
    return from_bits((static_cast<uint64_t>(high) << 32) | (bits(x) & 0xffffffffULL));
}

// 2^k for k in the normal range.
inline double two_to(int k) { return from_bits(static_cast<uint64_t>(1023 + k) << 52); }

inline bool is_nan(double x) { return (bits(x) & 0x7fffffffffffffffULL) > 0x7ff0000000000000ULL; }
inline bool is_inf(double x) { return (bits(x) & 0x7fffffffffffffffULL) == 0x7ff0000000000000ULL; }

const double kInf = std::numeric_limits<double>::infinity();
const double kNan = std::numeric_limits<double>::quiet_NaN();

/* ---- sin, cos, tan ------------------------------------------------------ */

// sin(x + y) for |x| <= pi/4, where y is the tail of x.
inline double kernel_sin(double x, double y, bool has_tail) {
    const double S1 = -0x1.5555555555549p-3, S2 = 0x1.111111110f8a6p-7,
                 S3 = -0x1.a01a019c161d5p-13, S4 = 0x1.71de357b1fe7dp-19,
                 S5 = -0x1.ae5e68a2b9cebp-26, S6 = 0x1.5d93a5acfd57cp-33;
    if (abs_high(x) < 0x3e400000U) return x;  // |x| < 2^-27; keeps -0
    const double z = x * x;
    const double v = z * x;
    const double r = S2 + z * (S3 + z * (S4 + z * (S5 + z * S6)));
    if (!has_tail) return x + v * (S1 + z * r);
    return x - ((z * (0.5 * y - v * r) - y) - v * S1);
}

// cos(x + y) for |x| <= pi/4.
inline double kernel_cos(double x, double y) {
    const double C1 = 0x1.555555555554cp-5, C2 = -0x1.6c16c16c15177p-10,
                 C3 = 0x1.a01a019cb1590p-16, C4 = -0x1.27e4f809c52adp-22,
                 C5 = 0x1.1ee9ebdb4b1c4p-29, C6 = -0x1.8fae9be8838d4p-37;
    const double z = x * x;
    double w = z * z;
    const double r = z * (C1 + z * (C2 + z * C3)) + w * w * (C4 + z * (C5 + z * C6));
    const double hz = 0.5 * z;
    w = 1.0 - hz;
    return w + (((1.0 - w) - hz) + (z * r - x * y));
}

// tan(x + y) for |x| <= pi/4, or -1/tan(x + y) if reciprocal.
inline double kernel_tan(double x, double y, bool reciprocal) {
    const double T0 = 0x1.5555555555563p-2, T1 = 0x1.111111110fe7ap-3,
                 T2 = 0x1.ba1ba1bb341fep-5, T3 = 0x1.664f48406d637p-6,
                 T4 = 0x1.226e3e96e8493p-7, T5 = 0x1.d6d22c9560328p-9,
                 T6 = 0x1.7dbc8fee08315p-10, T7 = 0x1.344d8f2f26501p-11,
                 T8 = 0x1.026f71a8d1068p-12, T9 = 0x1.47e88a03792a6p-14,
                 T10 = 0x1.2b80f32f0a7e9p-14, T11 = -0x1.375cbdb605373p-16,
                 T12 = 0x1.b2a7074bf7ad4p-16;
    const double pio4 = 0x1.921fb54442d18p-1, pio4lo = 0x1.1a62633145c07p-55;

    const bool negative = sign_bit(x);
    if (abs_high(x) < 0x3e300000U) {  // |x| < 2^-28
        if (!reciprocal) return x;    // keeps -0
        if (x == 0.0) return kInf;    // not reached from tan(): no double is pi/2
        // -1 / (x + y) with the rounding error of x + y put back.
        const double w = x + y;
        const double z = clear_low_word(w);
        const double v = y - (z - x);
        const double a = -1.0 / w;
        const double t = clear_low_word(a);
        const double s = 1.0 + t * z;
        return t + a * (s + t * v);
    }
    const bool big = abs_high(x) >= 0x3fe59428U;  // |x| >= 0.6744
    if (big) {  // tan(x) from tan(pi/4 - x), where the series behaves
        if (negative) {
            x = -x;
            y = -y;
        }
        const double z = pio4 - x;
        const double w = pio4lo - y;
        x = z + w;
        y = 0.0;
    }
    double z = x * x;
    double w = z * z;
    double r = T1 + w * (T3 + w * (T5 + w * (T7 + w * (T9 + w * T11))));
    double v = z * (T2 + w * (T4 + w * (T6 + w * (T8 + w * (T10 + w * T12)))));
    double s = z * x;
    r = y + z * (s * (r + v) + y);
    r += T0 * s;
    w = x + r;
    if (big) {
        v = reciprocal ? -1.0 : 1.0;
        return (negative ? -1.0 : 1.0) * (v - 2.0 * (x - (w * w / (w + v) - r)));
    }
    if (!reciprocal) return w;
    // -1 / (x + r), accurately: split w and its reciprocal in two.
    z = clear_low_word(w);
    v = r - (z - x);
    const double a = -1.0 / w;
    const double t = clear_low_word(a);
    s = 1.0 + t * z;
    return t + a * (s + t * v);
}

// x = n pi/2 + (y0 + y1) with |y0| <= about pi/4. Returns n, of which only the
// low two bits matter. pi/2 is held in three 33-bit parts with tails, so n * part
// is exact and up to 151 bits of pi/2 are used when x is close to a multiple.
// x must be finite.
inline int rem_pio2(double x, double& y0, double& y1) {
    const double invpio2 = 0x1.45f306dc9c883p-1;
    const double pio2_1 = 0x1.921fb54400000p+0, pio2_1t = 0x1.0b4611a626331p-34;
    const double pio2_2 = 0x1.0b4611a600000p-34, pio2_2t = 0x1.3198a2e037073p-69;
    const double pio2_3 = 0x1.3198a2e000000p-69, pio2_3t = 0x1.b839a252049c1p-104;
    const double two_pi = 0x1.921fb54442d18p+2;

    double t = std::fabs(x);
    // Above 2^19 pi/2, n * pio2_1 is no longer exact. fmod by the double nearest
    // 2 pi is exact, so the result there is inaccurate but the same everywhere.
    if (abs_high(t) > 0x413921fbU) t = std::fmod(t, two_pi);

    const int n = static_cast<int>(t * invpio2 + 0.5);
    const double fn = static_cast<double>(n);
    double r = t - fn * pio2_1;
    double w = fn * pio2_1t;
    const int j = static_cast<int>(abs_high(t) >> 20);  // exponent of t
    y0 = r - w;
    // How many bits cancelled: if too many, take the next part of pi/2.
    if (j - static_cast<int>((high_word(y0) >> 20) & 0x7ffU) > 16) {
        double u = r;
        w = fn * pio2_2;
        r = u - w;
        w = fn * pio2_2t - ((u - r) - w);
        y0 = r - w;
        if (j - static_cast<int>((high_word(y0) >> 20) & 0x7ffU) > 49) {
            u = r;
            w = fn * pio2_3;
            r = u - w;
            w = fn * pio2_3t - ((u - r) - w);
            y0 = r - w;
        }
    }
    y1 = (r - y0) - w;
    if (x < 0.0) {
        y0 = -y0;
        y1 = -y1;
        return -n;
    }
    return n;
}

const uint32_t kQuarterPiHigh = 0x3fe921fbU;

/* ---- atan --------------------------------------------------------------- */

inline double atan_(double x) {
    const double atanhi[] = {0x1.dac670561bb4fp-2, 0x1.921fb54442d18p-1, 0x1.f730bd281f69bp-1,
                             0x1.921fb54442d18p+0};
    const double atanlo[] = {0x1.a2b7f222f65e2p-56, 0x1.1a62633145c07p-55,
                             0x1.007887af0cbbdp-56, 0x1.1a62633145c07p-54};
    const double a0 = 0x1.555555555550dp-2, a1 = -0x1.999999998ebc4p-3,
                 a2 = 0x1.24924920083ffp-3, a3 = -0x1.c71c6fe231671p-4,
                 a4 = 0x1.745cdc54c206ep-4, a5 = -0x1.3b0f2af749a6dp-4,
                 a6 = 0x1.10d66a0d03d51p-4, a7 = -0x1.dde2d52defd9ap-5,
                 a8 = 0x1.97b4b24760debp-5, a9 = -0x1.2b4442c6a6c2fp-5,
                 a10 = 0x1.0ad3ae322da11p-6;

    const uint32_t ix = abs_high(x);
    const bool negative = sign_bit(x);
    if (ix >= 0x44100000U) {  // |x| >= 2^66
        if (is_nan(x)) return x + x;
        const double z = atanhi[3] + atanlo[3];
        return negative ? -z : z;
    }
    int id = -1;
    if (ix < 0x3fdc0000U) {             // |x| < 7/16
        if (ix < 0x3e200000U) return x;  // |x| < 2^-29; keeps -0
    } else {
        x = std::fabs(x);
        if (ix < 0x3ff30000U) {      // |x| < 19/16
            if (ix < 0x3fe60000U) {  // |x| < 11/16
                id = 0;
                x = (2.0 * x - 1.0) / (2.0 + x);
            } else {
                id = 1;
                x = (x - 1.0) / (x + 1.0);
            }
        } else if (ix < 0x40038000U) {  // |x| < 39/16
            id = 2;
            x = (x - 1.5) / (1.0 + 1.5 * x);
        } else {
            id = 3;
            x = -1.0 / x;
        }
    }
    const double z = x * x;
    const double w = z * z;
    const double s1 = z * (a0 + w * (a2 + w * (a4 + w * (a6 + w * (a8 + w * a10)))));
    const double s2 = w * (a1 + w * (a3 + w * (a5 + w * (a7 + w * a9))));
    if (id < 0) return x - x * (s1 + s2);
    const double r = atanhi[id] - ((x * (s1 + s2) - atanlo[id]) - x);
    return negative ? -r : r;
}

// a * a as hi + lo, exactly (Veltkamp split, Dekker product). |a| < 2^996.
inline void exact_square(double a, double& hi, double& lo) {
    const double c = 134217729.0 * a;  // 2^27 + 1
    const double top = c - (c - a);
    const double bottom = a - top;
    hi = a * a;
    lo = ((top * top - hi) + 2.0 * top * bottom) + bottom * bottom;
}

}  // namespace detail

inline double sin(double x) {
    using namespace detail;
    if (abs_high(x) <= kQuarterPiHigh) return kernel_sin(x, 0.0, false);
    if (abs_high(x) >= 0x7ff00000U) return kNan;
    double y0, y1;
    const int n = rem_pio2(x, y0, y1);
    switch (n & 3) {
        case 0: return kernel_sin(y0, y1, true);
        case 1: return kernel_cos(y0, y1);
        case 2: return -kernel_sin(y0, y1, true);
        default: return -kernel_cos(y0, y1);
    }
}

inline double cos(double x) {
    using namespace detail;
    if (abs_high(x) <= kQuarterPiHigh) return kernel_cos(x, 0.0);
    if (abs_high(x) >= 0x7ff00000U) return kNan;
    double y0, y1;
    const int n = rem_pio2(x, y0, y1);
    switch (n & 3) {
        case 0: return kernel_cos(y0, y1);
        case 1: return -kernel_sin(y0, y1, true);
        case 2: return -kernel_cos(y0, y1);
        default: return kernel_sin(y0, y1, true);
    }
}

inline double tan(double x) {
    using namespace detail;
    if (abs_high(x) <= kQuarterPiHigh) return kernel_tan(x, 0.0, false);
    if (abs_high(x) >= 0x7ff00000U) return kNan;
    double y0, y1;
    const int n = rem_pio2(x, y0, y1);
    return kernel_tan(y0, y1, (n & 1) != 0);
}

// exp(x) = 2^q * 2^(j/128) * e^r, where k = 128 q + j is the whole number nearest
// x * 128 / ln2 and r = x - k ln2/128, so |r| <= 0.0028. No division, and the
// error stays close to half an ulp. Not from fdlibm; the table is written and
// checked by exp_table.py.
inline double exp(double x) {
    using namespace detail;
    static const double table[256] = {  // head, tail: 2^(j/128) = head (1 + tail)
        // exp table begin
        0x1p+0, 0x0p+0, 0x1.0163da9fb3335p+0, 0x1.b3b4f1a88bf6ep-54, 0x1.02c9a3e778061p+0,
        -0x1.160139cd8dc5dp-56, 0x1.04315e86e7f85p+0, -0x1.05e7a108766d1p-54,
        0x1.059b0d3158574p+0, 0x1.cd2523567f613p-55, 0x1.0706b29ddf6dep+0,
        -0x1.bce8023f98efap-55, 0x1.0874518759bc8p+0, 0x1.0f74e61e6c861p-57,
        0x1.09e3ecac6f383p+0, 0x1.0a3e45b33d399p-54, 0x1.0b5586cf9890fp+0,
        0x1.79aa65d837b6dp-54, 0x1.0cc922b7247f7p+0, 0x1.eb51a92fdeffcp-55,
        0x1.0e3ec32d3d1a2p+0, 0x1.ebe3d702f9cd1p-60, 0x1.0fb66affed31bp+0,
        -0x1.a033489906e0bp-57, 0x1.11301d0125b51p+0, -0x1.556522a2fbd0ep-54,
        0x1.12abdc06c31ccp+0, -0x1.080ef8c4eea55p-58, 0x1.1429aaea92dep+0,
        -0x1.1c923b9d5f416p-54, 0x1.15a98c8a58e51p+0, 0x1.0d3e3e95c55afp-55,
        0x1.172b83c7d517bp+0, -0x1.01b15eaa59348p-55, 0x1.18af9388c8deap+0,
        -0x1.f1ff055de323dp-55, 0x1.1a35beb6fcb75p+0, 0x1.b898c3f1353bfp-55,
        0x1.1bbe084045cd4p+0, -0x1.6d99c7611eb26p-54, 0x1.1d4873168b9aap+0,
        0x1.aecf73e3a2f6p-54, 0x1.1ed5022fcd91dp+0, -0x1.fe782cb86389dp-55,
        0x1.2063b88628cd6p+0, 0x1.a6f4144a6c38dp-55, 0x1.21f49917ddc96p+0,
        0x1.07a05b0e4047dp-55, 0x1.2387a6e756238p+0, 0x1.68efde3a8a894p-54,
        0x1.251ce4fb2a63fp+0, 0x1.75e18f274487dp-55, 0x1.26b4565e27cddp+0,
        0x1.0472b981fe7f2p-55, 0x1.284dfe1f56381p+0, -0x1.6b87b3f71085ep-54,
        0x1.29e9df51fdee1p+0, 0x1.2f7e16d09ab31p-55, 0x1.2b87fd0dad99p+0,
        -0x1.d219b1a6fbffap-60, 0x1.2d285a6e4030bp+0, 0x1.b3782720c0ab4p-55,
        0x1.2ecafa93e2f56p+0, 0x1.e149289cecb8fp-57, 0x1.306fe0a31b715p+0,
        0x1.34d754db0abb6p-55, 0x1.32170fc4cd831p+0, 0x1.64201e2ac744cp-55,
        0x1.33c08b26416ffp+0, 0x1.fdd395dd3f84ap-55, 0x1.356c55f929ff1p+0,
        -0x1.6a3803b8e5b04p-55, 0x1.371a7373aa9cbp+0, -0x1.24aedcc4b5068p-54,
        0x1.38cae6d05d866p+0, -0x1.907f81b512d8ep-54, 0x1.3a7db34e59ff7p+0,
        -0x1.1d1e83e9436d2p-56, 0x1.3c32dc313a8e5p+0, -0x1.91919b3ce1b15p-54,
        0x1.3dea64c123422p+0, 0x1.59f48a72a4c6dp-55, 0x1.3fa4504ac801cp+0,
        -0x1.312607a28698ap-54, 0x1.4160a21f72e2ap+0, -0x1.8a78f4817895bp-58,
        0x1.431f5d950a897p+0, -0x1.c2c9b67499a1bp-56, 0x1.44e086061892dp+0,
        0x1.363ed60c2ac11p-59, 0x1.46a41ed1d0057p+0, 0x1.666093b0664efp-54, 0x1.486a2b5c13cdp+0,
        0x1.ecce1daa10379p-57, 0x1.4a32af0d7d3dep+0, 0x1.3ff8e3f0f123p-54, 0x1.4bfdad5362a27p+0,
        0x1.690cebb7aafbp-56, 0x1.4dcb299fddd0dp+0, 0x1.31dbdeb54e077p-54, 0x1.4f9b2769d2ca7p+0,
        -0x1.f94340071a38ep-55, 0x1.516daa2cf6642p+0, -0x1.7deccdc93a349p-55,
        0x1.5342b569d4f82p+0, -0x1.8dec6bd0f385fp-56, 0x1.551a4ca5d920fp+0,
        -0x1.61246ec7b5cf6p-55, 0x1.56f4736b527dap+0, 0x1.3350518fdd78ep-54,
        0x1.58d12d497c7fdp+0, 0x1.b98b72f8a9b05p-56, 0x1.5ab07dd485429p+0,
        0x1.063e1e21c5409p-54, 0x1.5c9268a5946b7p+0, 0x1.4c7855019c6eap-60,
        0x1.5e76f15ad2148p+0, 0x1.432e62b64c035p-54, 0x1.605e1b976dc09p+0,
        -0x1.ce44a6199769fp-55, 0x1.6247eb03a5585p+0, -0x1.c33c53bef4da8p-55,
        0x1.6434634ccc32p+0, -0x1.45378892be9aep-55, 0x1.6623882552225p+0,
        -0x1.3cedd78565858p-54, 0x1.68155d44ca973p+0, 0x1.710aa807e1964p-58,
        0x1.6a09e667f3bcdp+0, -0x1.3b3efbf5e2228p-54, 0x1.6c012750bdabfp+0,
        -0x1.a12ad8734b982p-57, 0x1.6dfb23c651a2fp+0, -0x1.367efb86da9eep-57,
        0x1.6ff7df9519484p+0, -0x1.0dc3d54e08851p-55, 0x1.71f75e8ec5f74p+0,
        -0x1.81f647e5a3ecfp-56, 0x1.73f9a48a58174p+0, -0x1.6ee4ac08b7dbp-55,
        0x1.75feb564267c9p+0, -0x1.619321e55e68ap-55, 0x1.780694fde5d3fp+0,
        0x1.09ccb5e09d4d3p-54, 0x1.7a11473eb0187p+0, -0x1.b32dcb94da51dp-56,
        0x1.7c1ed0130c132p+0, 0x1.4ecfd5467c06bp-54, 0x1.7e2f336cf4e62p+0,
        0x1.5ebe1abd66c55p-57, 0x1.80427543e1a12p+0, -0x1.8a1c52fb3cf42p-55,
        0x1.82589994cce13p+0, -0x1.369b6f13b3734p-54, 0x1.8471a4623c7adp+0,
        -0x1.05e843a19ff1ep-55, 0x1.868d99b4492edp+0, -0x1.4d450d872576ep-54,
        0x1.88ac7d98a6699p+0, 0x1.0ad675b0e8ap-54, 0x1.8ace5422aa0dbp+0, 0x1.db72fc1f0eab4p-55,
        0x1.8cf3216b5448cp+0, -0x1.5b6609cc5e7ffp-57, 0x1.8f1ae99157736p+0,
        0x1.bf68359f35f44p-56, 0x1.9145b0b91ffc6p+0, -0x1.3091fa71e3d83p-54,
        0x1.93737b0cdc5e5p+0, -0x1.da9b88b6c1e29p-58, 0x1.95a44cbc8520fp+0,
        -0x1.c23f97c90b959p-57, 0x1.97d829fde4e5p+0, -0x1.2434322f4f9aap-54,
        0x1.9a0f170ca07bap+0, -0x1.5ca6cd7668e4bp-55, 0x1.9c49182a3f09p+0,
        0x1.1affc2b91ce27p-56, 0x1.9e86319e32323p+0, 0x1.dd235e10a73bbp-57,
        0x1.a0c667b5de565p+0, -0x1.7c50422622263p-55, 0x1.a309bec4a2d33p+0,
        0x1.b1c86e3e231d5p-55, 0x1.a5503b23e255dp+0, -0x1.1bbd1d3bcbb15p-54,
        0x1.a799e1330b358p+0, 0x1.0cc319cee31d2p-54, 0x1.a9e6b5579fdbfp+0,
        0x1.469846e735ab3p-55, 0x1.ac36bbfd3f37ap+0, -0x1.2dfcd978e9db4p-55,
        0x1.ae89f995ad3adp+0, 0x1.c1a7792cb3387p-55, 0x1.b0e07298db666p+0,
        -0x1.07b8f4ad1d9fap-54, 0x1.b33a2b84f15fbp+0, -0x1.5c3d956dcaebap-58,
        0x1.b59728de5593ap+0, -0x1.0a40e3da6f64p-54, 0x1.b7f76f2fb5e47p+0,
        -0x1.8d6f438ad9334p-57, 0x1.ba5b030a1064ap+0, -0x1.1eee26b588a35p-54,
        0x1.bcc1e904bc1d2p+0, 0x1.4ffd70a5fddcdp-56, 0x1.bf2c25bd71e09p+0,
        -0x1.1bdfbfa9298acp-54, 0x1.c199bdd85529cp+0, 0x1.36eae30af0cb3p-56,
        0x1.c40ab5fffd07ap+0, 0x1.ee3325c9ffd94p-55, 0x1.c67f12e57d14bp+0,
        0x1.4e08fd10959acp-55, 0x1.c8f6d9406e7b5p+0, 0x1.3cdaf384e1a67p-57,
        0x1.cb720dcef9069p+0, 0x1.76b2c6c921968p-57, 0x1.cdf0b555dc3fap+0,
        -0x1.08a1883ccb5d2p-55, 0x1.d072d4a07897cp+0, -0x1.fad5d3ffffa6fp-55,
        0x1.d2f87080d89f2p+0, -0x1.00dae3875a949p-54, 0x1.d5818dcfba487p+0,
        0x1.4a385a63d07a7p-56, 0x1.d80e316c98398p+0, -0x1.2919e2040220fp-55,
        0x1.da9e603db3285p+0, 0x1.e5a50d5c192acp-55, 0x1.dd321f301b46p+0, 0x1.43a59ac016b4bp-55,
        0x1.dfc97337b9b5fp+0, -0x1.2d52107b43e1fp-55, 0x1.e264614f5a129p+0,
        -0x1.92ab93b470dc9p-55, 0x1.e502ee78b3ff6p+0, 0x1.4b604603a88d3p-56,
        0x1.e7a51fbc74c83p+0, 0x1.3c5ec519d7271p-55, 0x1.ea4afa2a490dap+0,
        -0x1.ff7128fd391fp-55, 0x1.ecf482d8e67f1p+0, -0x1.dae98e223747dp-55,
        0x1.efa1bee615a27p+0, 0x1.ec3bc41aa2008p-55, 0x1.f252b376bba97p+0,
        0x1.42b94c3a9eb32p-55, 0x1.f50765b6e454p+0, 0x1.a64a931d185eep-55, 0x1.f7bfdad9cbe14p+0,
        -0x1.e37bae43be3edp-55, 0x1.fa7c1819e90d8p+0, 0x1.7893b4d91cd9dp-56,
        0x1.fd3c22b8f71f1p+0, 0x1.305c14160cc89p-58,
        // exp table end
    };
    const double o_threshold = 0x1.62e42fefa39efp+9, u_threshold = -0x1.74910d52d3051p+9;
    const double invln2_128 = 0x1.71547652b82fep+7;  // 128 / ln2
    // ln2/128 in two parts. The first has 32 bits, so k * head is exact.
    const double ln2_head = 0x1.62e42fee00000p-8, ln2_tail = 0x1.a39ef35793c76p-40;

    // |x| >= 640, infinite or NaN. Further out s * rest below could be subnormal
    // and round twice.
    const bool edge = abs_high(x) >= 0x40840000U;
    if (edge) {
        if (is_nan(x)) return x + x;
        if (x > o_threshold) return kInf;  // includes +inf
        if (x < u_threshold) return 0.0;   // includes -inf
    }

    // Nearest whole number: shift z above zero, add a half and cut. Cutting does
    // not depend on the rounding mode.
    const int shift = 3 << 16;  // more than any -x * 128 / ln2
    const int k = static_cast<int>(x * invln2_128 + (shift + 0.5)) - shift;
    const double dk = static_cast<double>(k);
    const double r = (x - dk * ln2_head) - dk * ln2_tail;

    // k = 128 q + j with 0 <= j < 128. In unsigned arithmetic (k - j) << 45 is
    // q in the exponent field of a double, for negative q too.
    const uint64_t ku = static_cast<uint64_t>(static_cast<int64_t>(k));
    const uint64_t j = ku & 127U;
    const uint64_t two_q = (ku - j) << 45;
    const uint64_t head = bits(table[2 * j]);

    // e^r - 1 by its series to r^5; the next term is below 1e-18.
    const double r2 = r * r;
    const double p = r + r2 * ((0.5 + r * 0x1.5555555555555p-3) +
                               r2 * (0x1.5555555555555p-5 + r * 0x1.1111111111111p-7));
    const double rest = table[2 * j + 1] + p;  // 2^(j/128) e^r = head (1 + rest)

    if (!edge) {  // the result is a normal number
        const double s = from_bits(head + two_q);
        return s + s * rest;
    }
    if (k > 0) {  // 2^1024 is not a double, so the last factor 2 comes separately
        const double s = from_bits(head + two_q - (1ULL << 52));
        return (s + s * rest) * 2.0;
    }
    // The low end. Work 2^1022 times larger, where nothing on the way is
    // subnormal and a result below 1 will be.
    const double a = from_bits(head + two_q + (1022ULL << 52));
    const double b = a * rest;
    double y = a + b;
    if (y < 1.0) {
        // Round once, to the spacing subnormals have: next to 1 the doubles
        // are 2^-52 apart, exactly that spacing times 2^1022.
        const double one = 1.0 + a;
        const double lost = (1.0 - one) + a;
        y = (one + (lost + b)) - 1.0;
    }
    return y * two_to(-1022);  // exact
}

inline double log(double x) {
    using namespace detail;
    const double ln2_hi = 0x1.62e42fee00000p-1, ln2_lo = 0x1.a39ef35793c76p-33;
    const double Lg1 = 0x1.5555555555593p-1, Lg2 = 0x1.999999997fa04p-2,
                 Lg3 = 0x1.2492494229359p-2, Lg4 = 0x1.c71c51d8e78afp-3,
                 Lg5 = 0x1.7466496cb03dep-3, Lg6 = 0x1.39a09d078c69fp-3,
                 Lg7 = 0x1.2f112df3e5244p-3;

    if (is_nan(x)) return x + x;
    if (x == 0.0) return -kInf;
    if (x < 0.0) return kNan;
    if (is_inf(x)) return x;

    int k = 0;
    if (high_word(x) < 0x00100000U) {  // subnormal: scale up first
        k -= 54;
        x *= two_to(54);
    }
    int hx = static_cast<int>(high_word(x));
    k += (hx >> 20) - 1023;
    hx &= 0x000fffff;
    // x = 2^k (1 + f) with sqrt(2)/2 < 1 + f < sqrt(2).
    int i = (hx + 0x95f64) & 0x100000;
    x = with_high_word(x, static_cast<uint32_t>(hx | (i ^ 0x3ff00000)));
    k += i >> 20;
    const double f = x - 1.0;
    const double dk = k;
    if ((0x000fffff & (2 + hx)) < 3) {  // |f| < 2^-20
        if (f == 0.0) return k == 0 ? 0.0 : dk * ln2_hi + dk * ln2_lo;
        const double r = f * f * (0.5 - 0.33333333333333333 * f);
        if (k == 0) return f - r;
        return dk * ln2_hi - ((r - dk * ln2_lo) - f);
    }
    const double s = f / (2.0 + f);
    const double z = s * s;
    const double w = z * z;
    i = hx - 0x6147a;
    const int j = 0x6b851 - hx;
    const double t1 = w * (Lg2 + w * (Lg4 + w * Lg6));
    const double t2 = z * (Lg1 + w * (Lg3 + w * (Lg5 + w * Lg7)));
    i |= j;
    const double r = t2 + t1;
    if (i > 0) {
        const double hfsq = 0.5 * f * f;
        if (k == 0) return f - (hfsq - s * (hfsq + r));
        return dk * ln2_hi - ((hfsq - (s * (hfsq + r) + dk * ln2_lo)) - f);
    }
    if (k == 0) return f - s * (f - r);
    return dk * ln2_hi - ((s * (f - r) - dk * ln2_lo) - f);
}

inline double atan2(double y, double x) {
    using namespace detail;
    const double pi = 0x1.921fb54442d18p+1, pi_o_2 = 0x1.921fb54442d18p+0,
                 pi_o_4 = 0x1.921fb54442d18p-1, pi_lo = 0x1.1a62633145c07p-53;

    if (is_nan(x) || is_nan(y)) return x + y;
    const bool x_neg = sign_bit(x);
    const bool y_neg = sign_bit(y);
    if (y == 0.0) {
        if (!x_neg) return y;  // keeps the sign of zero
        return y_neg ? -pi : pi;
    }
    if (x == 0.0) return y_neg ? -pi_o_2 : pi_o_2;
    if (is_inf(x)) {
        if (is_inf(y)) {
            const double z = x_neg ? 3.0 * pi_o_4 : pi_o_4;
            return y_neg ? -z : z;
        }
        const double z = x_neg ? pi : 0.0;
        return y_neg ? -z : z;
    }
    if (is_inf(y)) return y_neg ? -pi_o_2 : pi_o_2;

    // The difference of the exponents says when y / x is too big or too small to
    // matter.
    const int k = (static_cast<int>(abs_high(y)) - static_cast<int>(abs_high(x))) >> 20;
    double z;
    bool mirror = x_neg;
    if (k > 60) {
        z = pi_o_2 + 0.5 * pi_lo;
        mirror = false;
    } else if (x_neg && k < -60) {
        z = 0.0;
    } else {
        z = atan_(std::fabs(y / x));
    }
    if (!mirror) return y_neg ? -z : z;
    return y_neg ? (z - pi_lo) - pi : pi - (z - pi_lo);
}

// sqrt(x^2 + y^2) without overflow or underflow on the way. Not fdlibm: one
// Newton step with the exact error of the first guess.
inline double hypot(double x, double y) {
    using namespace detail;
    x = std::fabs(x);
    y = std::fabs(y);
    if (is_inf(x) || is_inf(y)) return kInf;  // even if the other is NaN
    if (is_nan(x) || is_nan(y)) return x + y;
    if (x < y) {
        const double t = x;
        x = y;
        y = t;
    }
    if (y == 0.0 || x > y * two_to(60)) return x;

    // Bring both into a range where the squares and their tails are normal.
    double scale = 1.0;
    if (x > two_to(500)) {
        x *= two_to(-600);
        y *= two_to(-600);
        scale = two_to(600);
    } else if (y < two_to(-450)) {
        x *= two_to(600);
        y *= two_to(600);
        scale = two_to(-600);
    }
    double r = std::sqrt(x * x + y * y);
    double xh, xl, yh, yl, rh, rl;
    exact_square(x, xh, xl);
    exact_square(y, yh, yl);
    exact_square(r, rh, rl);
    const double error = (((rh - xh) - yh) + (rl - xl)) - yl;  // r^2 - x^2 - y^2
    r -= error / (2.0 * r);
    return r * scale;
}

}  // namespace pm

#endif  // PM_PMATH_H
