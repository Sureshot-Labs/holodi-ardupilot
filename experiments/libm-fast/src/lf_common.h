/* Shared by the integer libm routines (lf_trig.c, lf_atan.c, lf_asin.c,
 * lf_fmod.c): bit access, the multiply helpers that compile to one `mulhu` or
 * `mulh`, count-leading-zeros without a library call, a 32-bit reciprocal with
 * a 62-bit quotient on top of it, and the packing of a 64-bit fixed-point
 * value into a float. Nothing here or in the routines uses a floating-point
 * operation: under the soft-float ABI (ilp32) a `float` argument or result is
 * its bit pattern in an integer register, and the unions compile to nothing. */
#ifndef LF_COMMON_H
#define LF_COMMON_H

#include <stdint.h>

#define LF_SIGN 0x80000000u
#define LF_INF 0x7f800000u
#define LF_NAN 0x7fc00000u /* the NaN newlib on RVfplib returns */
#define LF_ONE 0x3f800000u
#define LF_IMPLICIT_ONE 0x00800000u
#define LF_FRACTION_MASK 0x007fffffu
#define LF_PI 0x40490fdbu       /* nearest float to pi (above pi) */
#define LF_PIO2 0x3fc90fdbu     /* nearest float to pi/2 (above pi/2) */
#define LF_PIO4 0x3f490fdbu     /* nearest float to pi/4 (above pi/4) */
#define LF_3PIO4 0x4016cbe4u    /* nearest float to 3 pi/4 */
#define LF_TINY 0x39800000u     /* 2^-12: below it sin x, tan x, asin x, atan x round to x */

#define LF_UNLIKELY(condition) __builtin_expect(!!(condition), 0)
#define LF_COLD __attribute__((noinline, cold))
#define LF_TABLE __attribute__((unused)) static const

_Static_assert((-1 >> 1) == -1, "signed right shift must be arithmetic");

struct lf_atan_row {
    uint32_t p0_low, p0_high; /* 2^62 p0 */
    uint32_t p1;              /* 2^31 p1 */
    int32_t p2, p3, p4;       /* 2^32 p2, 2^26 p3, 2^20 p4 */
};

#include "lf_gen.h"

union lf_float_bits {
    float value;
    uint32_t bits;
};

static inline uint32_t lf_bits(float value)
{
    const union lf_float_bits u = {.value = value};
    return u.bits;
}

static inline float lf_float(uint32_t bits)
{
    const union lf_float_bits u = {.bits = bits};
    return u.value;
}

/* Upper half of the 64-bit product: one `mulhu` on rv32. */
static inline uint32_t lf_mulhu(uint32_t a, uint32_t b)
{
    return (uint32_t)(((uint64_t)a * b) >> 32);
}

/* Upper half of signed * signed: one `mulh`. */
static inline int32_t lf_mulh(int32_t a, int32_t b)
{
    return (int32_t)(((int64_t)a * b) >> 32);
}

/* Leading zeros of a non-zero word: five compares, no loop, no __clzsi2. */
static inline uint32_t lf_clz32(uint32_t v)
{
    uint32_t n = 0;
    if (v < (1u << 16)) {
        v <<= 16;
        n = 16;
    }
    if (v < (1u << 24)) {
        v <<= 8;
        n += 8;
    }
    if (v < (1u << 28)) {
        v <<= 4;
        n += 4;
    }
    if (v < (1u << 30)) {
        v <<= 2;
        n += 2;
    }
    return n + (v < (1u << 31));
}

/* 2^62 / d rounded down a little, for d in [2^31, 2^32): never above
 * 2^62 / d and below it by less than 2^-29 of it (test/host_div.c checks
 * every d). A 7-bit table and two Newton steps, r <- r (2 - y r); `~`
 * subtracts one more than negation so that truncation only lowers r. */
static inline uint32_t lf_recip(uint32_t d)
{
    const uint32_t r0 = (uint32_t)lf_recip_table[(d >> 24) & 0x7f] << 16; /* 2^31 / y */
    const uint32_t r1 = lf_mulhu(r0, ~lf_mulhu(d, r0));                    /* 2^30 / y */
    const uint32_t r1x2 = r1 << 1;                                         /* 2^31 / y */
    return lf_mulhu(r1x2, ~lf_mulhu(d, r1x2));
}

/* 2^62 n / d for n, d in [2^31, 2^32), rounded down: at most 2^8 below the
 * exact quotient (relative error below 2^-53). The first quotient q0 from the
 * reciprocal is good to 29 bits; its exact remainder times the reciprocal
 * gives the next 27. */
static inline uint64_t lf_div(uint32_t n, uint32_t d)
{
    const uint32_t r = lf_recip(d);
    const uint32_t q0 = lf_mulhu(n, r); /* 2^30 n/d, at most 4 below */
    const uint64_t remainder = ((uint64_t)n << 30) - (uint64_t)q0 * d; /* < 2^35 */
    const uint32_t q1 = lf_mulhu((uint32_t)(remainder >> 3), r);       /* 2^27 remainder/d */
    return ((uint64_t)q0 << 32) + ((uint64_t)q1 << 5);
}

/* Subnormal or zero result: `top` is the significand with its leading one in
 * bit 31, `sticky` is non-zero when bits below `top` were dropped, and
 * `biased` <= 0 is the biased exponent the value would have. A value exactly
 * half way rounds towards zero: the only caller with exact halves is atan2f
 * of a tiny quotient, whose true result lies just below the quotient. */
LF_COLD static uint32_t lf_pack_subnormal(uint32_t sign, uint32_t top, uint32_t sticky,
                                          int32_t biased)
{
    const int32_t shift = 9 - biased; /* top >> shift is the result's fraction */
    if (shift > 32) {
        return sign;
    }
    if (shift == 32) {
        return sign | (uint32_t)(top > 0x80000000u || sticky != 0);
    }
    const uint32_t kept = top >> shift;
    const uint32_t dropped = top << (32 - shift);
    const uint32_t round_up = dropped > 0x80000000u || (dropped == 0x80000000u && sticky != 0);
    return sign | (kept + round_up);
}

/* The float nearest to v 2^-q for v != 0 (a result exactly half way between
 * two floats rounds away from zero; the routines' results are never exact
 * halves except as described at lf_pack_subnormal). Never overflows for the
 * callers' values. */
static inline uint32_t lf_pack(uint32_t sign, uint64_t v, int32_t q)
{
    const uint32_t high = (uint32_t)(v >> 32);
    const uint32_t low = (uint32_t)v;
    uint32_t top, rest, lz;
    if (high != 0) {
        lz = lf_clz32(high);
        top = (high << lz) | ((low >> 1) >> (31 - lz));
        rest = low << lz;
    } else {
        lz = lf_clz32(low);
        top = low << lz;
        rest = 0;
        lz += 32;
    }
    const int32_t biased = 190 - (int32_t)lz - q;
    if (LF_UNLIKELY(biased <= 0)) {
        return lf_pack_subnormal(sign, top, rest, biased);
    }
    const uint32_t significand = (top >> 8) + ((top >> 7) & 1); /* 2^23 .. 2^24 */
    return sign | ((((uint32_t)biased - 1) << 23) + significand);
}

/* lf_pack for a v whose leading one is known to be in bit `leading` (56..63)
 * or the bit below it: no search. `biased` is the biased exponent of the
 * result when the leading one is in bit `leading`. */
static inline uint32_t lf_pack_near(uint32_t sign, uint64_t v, uint32_t leading, uint32_t biased)
{
    const uint32_t high = (uint32_t)(v >> 32);
    const uint32_t bit = leading - 32;
    const uint32_t field = (biased - 1) << 23;
    if (high >> bit) {
        return sign | (field + ((high + (1u << (bit - 24))) >> (bit - 23)));
    }
    return sign | (field - LF_IMPLICIT_ONE + ((high + (1u << (bit - 25))) >> (bit - 24)));
}

#endif
