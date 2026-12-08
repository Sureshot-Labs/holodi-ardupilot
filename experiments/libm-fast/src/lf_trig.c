/* float sinf(float), cosf(float), tanf(float) for rv32imac without FPU, in
 * integer arithmetic only. README.md has the algorithms and the error
 * analysis; in short:
 *
 *   |x| < 2^-12        sin x = tan x = x and cos x = 1 are the nearest floats.
 *   |x| < pi/4         r = |x| is used as it is.
 *   otherwise          |x| 2/pi = n + f, |f| <= 1/2, from a 96-bit window of
 *                      2/pi chosen by the exponent (exact for every float, up
 *                      to 2^128), and r = |f| pi/2 to 64 bits.
 *
 * With z = r^2: sin r = r (1 - z S(z)), cos r = 1 - z/2 + z^2 K(z), S and K
 * cubic polynomials evaluated with `mulhu`. tan is the quotient of the two.
 * Infinities and NaNs give the NaN 0x7fc00000, as newlib on RVfplib does;
 * errno is never set (newlib's sinf, cosf and tanf do not set it either). */
#include "lf_common.h"

float sinf(float x);
float cosf(float x);
float tanf(float x);

/* 2^34 w, w = 1 - sin(r) / r, for z = 2^32 r^2 (r <= pi/4). */
static inline uint32_t sin_w(uint32_t z)
{
    uint32_t t = LF_SIN_2 - lf_mulhu(z, LF_SIN_3);
    t = LF_SIN_1 - lf_mulhu(z, t);
    t = LF_SIN_0 - (lf_mulhu(z, t) >> 4);
    return lf_mulhu(z, t);
}

/* 2^64 w, w = 1 - cos(r) = z/2 - z^2 K(z), for z = 2^64 r^2 (r <= pi/4). */
static inline uint64_t cos_w(uint64_t z)
{
    const uint32_t zh = (uint32_t)(z >> 32);
    uint32_t t = LF_COSK_2 - lf_mulhu(zh, LF_COSK_3);
    t = LF_COSK_1 - lf_mulhu(zh, t);
    t = LF_COSK_0 - (lf_mulhu(zh, t) >> 4);
    const uint32_t tail = lf_mulhu(zh, lf_mulhu(zh, t)); /* 2^36 z^2 K(z) */
    return (z >> 1) - ((uint64_t)tail << 28);
}

/* The reduced argument of |x| >= pi/4. */
struct reduced {
    uint64_t r;       /* 2^64 r, r = |f| pi/2 <= pi/4 */
    uint32_t n;       /* quadrant, 0..3 */
    uint32_t negative; /* LF_SIGN when f < 0, else 0 */
};

/* |x| 2/pi = n + f for a finite |x| >= 2^-12 given by its bits. The window of
 * 2/pi starts 62 bits below the binary point of the product, so the low 64
 * bits of (significand * window) >> 32 are 2^62 (|x| 2/pi mod 4), at most 2
 * units too small. */
static inline struct reduced reduce(uint32_t ux)
{
    const uint32_t exponent = ux >> 23;
    const uint32_t m = ((ux & LF_FRACTION_MASK) | LF_IMPLICIT_ONE) << (exponent & 7);
    const uint32_t *const window = &lf_two_over_pi[(exponent - 112) >> 3];
    uint64_t product = ((uint64_t)(m * window[0]) << 32) + (uint64_t)m * window[4] +
                       lf_mulhu(m, window[8]);
    product += 1ull << 61; /* round to the nearest quadrant */
    const uint32_t high = (uint32_t)(product >> 32);
    /* 2^62 f in [-2^61, 2^61): sign-extend the 62 fraction bits, less a half. */
    const int32_t f_high = (int32_t)((high & 0x3fffffffu) - 0x20000000u);
    const uint32_t mask = (uint32_t)(f_high >> 31);
    /* |f| as the one's complement of a negative f: one unit of 2^-62 short,
     * and never 2^61 itself. */
    const uint64_t a = (((uint64_t)((uint32_t)f_high ^ mask) << 32) | ((uint32_t)product ^ mask))
                       << 3; /* 2^65 |f| */
    /* r = |f| pi/2: the upper 64 bits of a * (2^63 pi/2), without the lowest
     * partial product (at most 3 units of 2^-64 too small). */
    const uint32_t ah = (uint32_t)(a >> 32), al = (uint32_t)a;
    const uint32_t ch = (uint32_t)(LF_PIO2_Q63 >> 32), cl = (uint32_t)LF_PIO2_Q63;
    const struct reduced result = {
        .r = (uint64_t)ah * ch + lf_mulhu(ah, cl) + lf_mulhu(al, ch),
        .n = high >> 30,
        .negative = mask & LF_SIGN,
    };
    return result;
}

/* sin(r) for the reduced r, sign applied. */
static inline uint32_t sin_reduced(uint32_t sign, uint64_t r)
{
    const uint32_t rh = (uint32_t)(r >> 32);
    const uint32_t w = sin_w(lf_mulhu(rh, rh));
    /* 2^64 r (1 - w); r's low word times w is below the error of w. */
    return lf_pack(sign, r - (((uint64_t)rh * w) >> 2), 64);
}

/* 2^64 r^2 for 2^64 r, without the square of r's low word. */
static inline uint64_t square64(uint64_t r)
{
    const uint32_t rh = (uint32_t)(r >> 32);
    return (uint64_t)rh * rh + ((uint64_t)lf_mulhu(rh, (uint32_t)r) << 1);
}

/* cos(r) for the reduced r, sign applied: in [0.707, 1], so the result is
 * 1 - w rounded to 24 bits below the binary point. */
static inline uint32_t cos_reduced(uint32_t sign, uint64_t r)
{
    const uint32_t wh = (uint32_t)(cos_w(square64(r)) >> 32); /* 2^32 w */
    return sign | (LF_ONE - ((wh + 0x80) >> 8));
}

/* For |x| < pi/4 (and >= 2^-12): 2^32 |x|, truncated below 2^-32. */
static inline uint32_t small_q32(uint32_t ux)
{
    const uint32_t m = (ux & LF_FRACTION_MASK) | LF_IMPLICIT_ONE;
    return (m << 8) >> (126 - (ux >> 23));
}

/* sin x for 2^-12 <= |x| < pi/4: x (1 - w) with x's own 24 bits. */
static inline uint32_t sin_small(uint32_t sign, uint32_t ux)
{
    const uint32_t m = (ux & LF_FRACTION_MASK) | LF_IMPLICIT_ONE;
    const uint32_t x = small_q32(ux);
    const uint32_t w = sin_w(lf_mulhu(x, x));
    /* 2^34 m (1 - w), in (0.89, 1] of 2^34 m: bit 57 or 56 leads. */
    const uint32_t high = (uint32_t)((((uint64_t)m << 34) - (uint64_t)m * w) >> 32);
    const uint32_t exponent_field = (ux & LF_INF) - LF_IMPLICIT_ONE; /* (exponent - 1) << 23 */
    if (high >> 25) {
        return sign | (exponent_field + ((high + 2) >> 2));
    }
    return sign | (exponent_field - LF_IMPLICIT_ONE + ((high + 1) >> 1));
}

float sinf(float x)
{
    const uint32_t bits = lf_bits(x);
    const uint32_t ux = bits & ~LF_SIGN;
    const uint32_t sign = bits & LF_SIGN;
    if (ux < LF_PIO4) {
        if (ux < LF_TINY) {
            return x;
        }
        return lf_float(sin_small(sign, ux));
    }
    if (LF_UNLIKELY(ux >= LF_INF)) {
        return lf_float(LF_NAN);
    }
    const struct reduced reduced = reduce(ux);
    /* sin(pi/2 (n + f)): sin, cos, -sin, -cos of pi/2 f for n = 0..3. */
    const uint32_t quadrant_sign = sign ^ (reduced.n << 30 & LF_SIGN);
    if (reduced.n & 1) {
        return lf_float(cos_reduced(quadrant_sign, reduced.r));
    }
    return lf_float(sin_reduced(quadrant_sign ^ reduced.negative, reduced.r));
}

float cosf(float x)
{
    const uint32_t ux = lf_bits(x) & ~LF_SIGN;
    if (ux < LF_PIO4) {
        if (ux < LF_TINY) {
            return lf_float(LF_ONE);
        }
        const uint32_t q32 = small_q32(ux);
        const uint32_t wh = (uint32_t)(cos_w((uint64_t)q32 * q32) >> 32);
        return lf_float(LF_ONE - ((wh + 0x80) >> 8));
    }
    if (LF_UNLIKELY(ux >= LF_INF)) {
        return lf_float(LF_NAN);
    }
    const struct reduced reduced = reduce(ux);
    /* cos(pi/2 (n + f)): cos, -sin, -cos, sin of pi/2 f for n = 0..3. */
    const uint32_t quadrant_sign = (reduced.n + 1) << 30 & LF_SIGN;
    if (reduced.n & 1) {
        return lf_float(sin_reduced(quadrant_sign ^ reduced.negative, reduced.r));
    }
    return lf_float(cos_reduced(quadrant_sign, reduced.r));
}

/* sin/cos (or cos/sin when `cotangent`) for sin r = sine 2^(-32 - sine_shift)
 * and cos r = cosine 2^-32, both with their leading one in bit 31. */
static inline uint32_t tan_quotient(uint32_t sign, uint32_t sine, uint32_t cosine,
                                    int32_t sine_shift, uint32_t cotangent)
{
    /* The quotient of two values in [2^31, 2^32) is in (2^61, 2^63). */
    if (cotangent) {
        return lf_pack_near(sign, lf_div(cosine, sine), 62, 127 + (uint32_t)sine_shift);
    }
    return lf_pack_near(sign, lf_div(sine, cosine), 62, 127 - (uint32_t)sine_shift);
}

float tanf(float x)
{
    const uint32_t bits = lf_bits(x);
    const uint32_t ux = bits & ~LF_SIGN;
    uint32_t sign = bits & LF_SIGN;
    uint64_t r;
    uint32_t cotangent = 0;
    if (ux < LF_PIO4) {
        if (ux < LF_TINY) {
            return x;
        }
        /* 2^64 |x|; bits below 2^-64 of an |x| < 2^-8 are dropped. */
        const uint32_t m = (ux & LF_FRACTION_MASK) | LF_IMPLICIT_ONE;
        const uint32_t shift = 126 - (ux >> 23);
        r = ((uint64_t)(m << 8) << 32) >> shift;
    } else {
        if (LF_UNLIKELY(ux >= LF_INF)) {
            return lf_float(LF_NAN);
        }
        const struct reduced reduced = reduce(ux);
        /* tan(pi/2 (n + f)) = tan(pi/2 f) for even n, -1 / tan(pi/2 f) for odd n. */
        cotangent = reduced.n & 1;
        sign ^= reduced.negative ^ (cotangent << 31);
        r = reduced.r;
    }
    const uint32_t rh = (uint32_t)(r >> 32);
    const uint32_t w = sin_w(lf_mulhu(rh, rh));
    const uint64_t sine = r - (((uint64_t)rh * w) >> 2);                /* 2^64 sin r */
    const uint32_t cosine = ~(uint32_t)(cos_w(square64(r)) >> 32);      /* 2^32 cos r, >= 2^31.5 */
    /* The sine's leading 32 bits, normalised. */
    const uint32_t high = (uint32_t)(sine >> 32), low = (uint32_t)sine;
    uint32_t top, lz;
    if (high != 0) {
        lz = lf_clz32(high);
        top = (high << lz) | ((low >> 1) >> (31 - lz));
    } else {
        lz = lf_clz32(low);
        top = low << lz;
        lz += 32;
    }
    return lf_float(tan_quotient(sign, top, cosine, (int32_t)lz, cotangent));
}
