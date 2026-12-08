/* float sqrtf(float) and float __ieee754_sqrtf(float) for rv32imac without
 * FPU: IEEE-754 single precision square root, round to nearest even,
 * bit-exact with newlib's (libm built on RVfplib: every NaN result is
 * 0x7fc00000). Like newlib's, sqrtf sets errno to EDOM for an argument below
 * zero and __ieee754_sqrtf (which the rest of libm calls) leaves errno alone.
 *
 * The root comes from a reciprocal square root table, one Goldschmidt step and
 * one correction step: six multiplications instead of a 25-step bit-serial
 * loop. README.md has the algorithm and why the rounding is exact.
 *
 * Soft-float ABI (ilp32): a `float` argument or result is its bit pattern in
 * an integer register; the unions below compile to nothing, and no
 * floating-point operation is performed. */
#include <errno.h>

#include "sf_fast.h"

float sqrtf(float x);
float __ieee754_sqrtf(float x);

_Static_assert((-1 >> 1) == -1, "signed right shift must be arithmetic");

/* Index (low bit of the biased exponent, top 7 fraction bits). Entry:
 * 2^16 * r for r close to 1/sqrt(x); x in [2, 4) for indices 0..127 and in
 * [1, 2) for 128..255; relative error below 2^-9. */
static const uint16_t rsqrt_table[256] = {
#include "sqrtf_rsqrt_table.inc"
};

union float_bits {
    float value;
    uint32_t bits;
};

static inline uint32_t to_bits(float value)
{
    const union float_bits u = {.value = value};
    return u.bits;
}

static inline float from_bits(uint32_t bits)
{
    const union float_bits u = {.bits = bits};
    return u.value;
}

/* Upper half of signed * unsigned: one `mulhsu` on rv32. */
static inline int32_t mulhsu(int32_t a, uint32_t b)
{
    return (int32_t)(((int64_t)a * (int64_t)(uint64_t)b) >> 32);
}

/* Root of 2^(exponent - 127) * significand / 2^31 for a significand in
 * [2^31, 2^32) (implicit one in bit 31); `exponent` is biased and below 1 for
 * a normalised subnormal. `index` is (exponent & 1) << 7 | top 7 fraction bits. */
static inline uint32_t sqrt_finite(uint32_t significand, int32_t exponent, uint32_t index)
{
    /* x in [1, 4) with an even exponent left over: x = significand / 2^31,
     * doubled when the unbiased exponent is odd (biased exponent even). */
    const uint32_t x = significand >> (exponent & 1);          /* 2^30 x */
    const uint32_t r = (uint32_t)rsqrt_table[index] << 16;     /* 2^32 r, r = (1 + e) / sqrt(x) */
    /* Goldschmidt: s0 = x r, s1 = s0 (3 - s0 r) / 2 = sqrt(x) (1 - 1.5 e^2 - ...). */
    const uint32_t s0 = sf_mulhu(x, r);                        /* 2^30 sqrt(x), 9 bits good */
    const uint32_t three_minus_s0_r = 0xc0000000u - sf_mulhu(s0, r); /* 2^30 (3 - s0 r) */
    const uint32_t s1 = sf_mulhu(s0, three_minus_s0_r) >> 8;   /* 2^21 sqrt(x), 17 bits good */
    /* 2^42 (x - s1^2): between -2^14 and 2^28, so the low 32 bits are all of it. */
    const int32_t residual1 = (int32_t)((x << 12) - s1 * s1);
    /* sqrt(x) = s1 + (x - s1^2) / (2 s1) - ...; r stands in for 1 / s1. After
     * this step root - 0.5 < 2^23 sqrt(x) < root + 1.5 (README.md; the residual
     * may be slightly negative, hence the signed product and shift). */
    const uint32_t root = (s1 << 2) + (uint32_t)(mulhsu(residual1, r) >> 20);
    /* 2^46 x - root^2, exact. Nearest: 2^23 sqrt(x) is above root + 1/2 exactly
     * when 2^46 x > root^2 + root (both sides are integers, a tie is impossible). */
    const int32_t residual = (int32_t)((x << 16) - root * root);
    const uint32_t round_up = residual > (int32_t)root;
    /* The implicit one of the root carries into the exponent field:
     * (exponent - 127) / 2 + 127 - 1 = (exponent + 125) >> 1. */
    return (((uint32_t)(exponent + 125) >> 1) << 23) + root + round_up;
}

/* Zero, subnormal, infinite, NaN or negative. */
SF_COLD static uint32_t sqrt_special(uint32_t bits)
{
    if ((bits & ~SF_SIGN) == 0 || bits == SF_INF) {
        return bits; /* sqrt(+-0) = +-0, sqrt(+inf) = +inf */
    }
    if (bits > SF_INF) {
        return SF_QUIET_NAN; /* NaN or below zero */
    }
    const uint32_t shift = sf_normalising_shift(bits);
    const uint32_t fraction = bits << shift; /* leading one in bit 23 */
    const int32_t exponent = 1 - (int32_t)shift;
    const uint32_t index = (((uint32_t)exponent & 1) << 7) | ((fraction >> 16) & 0x7f);
    return sqrt_finite(fraction << 8, exponent, index);
}

/* sqrt_special() for sqrtf: a domain error for an argument below zero (-0 and
 * NaN are not), as newlib's wrapper reports it. */
SF_COLD static uint32_t sqrt_special_errno(uint32_t bits)
{
    if (bits > SF_SIGN && bits <= (SF_SIGN | SF_INF)) {
        errno = EDOM;
    }
    return sqrt_special(bits);
}

/* Positive and normal: biased exponent in 1..254, sign clear. */
static inline int is_positive_normal(uint32_t bits)
{
    return bits - SF_IMPLICIT_ONE < SF_INF - SF_IMPLICIT_ONE;
}

static inline uint32_t sqrt_positive_normal(uint32_t bits)
{
    return sqrt_finite((bits << 8) | SF_SIGN, (int32_t)(bits >> 23), (bits >> 16) & 0xff);
}

float __ieee754_sqrtf(float x)
{
    const uint32_t bits = to_bits(x);
    if (SF_UNLIKELY(!is_positive_normal(bits))) {
        return from_bits(sqrt_special(bits));
    }
    return from_bits(sqrt_positive_normal(bits));
}

float sqrtf(float x)
{
    const uint32_t bits = to_bits(x);
    if (SF_UNLIKELY(!is_positive_normal(bits))) {
        return from_bits(sqrt_special_errno(bits));
    }
    return from_bits(sqrt_positive_normal(bits));
}
