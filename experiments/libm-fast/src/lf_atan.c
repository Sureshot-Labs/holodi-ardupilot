/* float atanf(float), atan2f(float, float) for rv32imac without FPU, in
 * integer arithmetic only. README.md has the algorithms and the error
 * analysis; in short, with t = min(|y|, |x|) / max(|y|, |x|) in [0, 1] (for
 * atanf: |x| or 1 / |x|) as a 62-bit quotient:
 *
 *   t < 1/16     atan t = t (1 - z A(z)), z = t^2, A a cubic polynomial;
 *   otherwise    atan t = p0 + p1 h + ... + p4 h^4 from the table row of t's
 *                interval of width 1/64, h = t minus the interval's middle.
 *
 * The octant is put back in 2^-61 fixed point (pi/2 - a, pi - a), and the
 * result is rounded once. Special values follow C99 Annex F and are the
 * floats newlib returns. errno is never set (as in newlib). */
#include "lf_common.h"

float atanf(float x);
float atan2f(float y, float x);

/* atan t = v 2^-q. */
struct angle {
    uint64_t v;
    int32_t q;
};

/* atan t for t = quotient 2^(-62 - shift) <= 1, quotient in [2^61, 2^63),
 * shift >= 0. */
static inline struct angle atan_unit(uint64_t quotient, uint32_t shift)
{
    const uint32_t high = (uint32_t)(quotient >> 32);
    struct angle angle;
    if (shift >= 5) {
        /* t < 1/16. z = 2^40 t^2 from the 2^28-scaled square of the quotient. */
        const uint32_t z_shift = 2 * shift - 10;
        const uint32_t z = z_shift < 32 ? (lf_mulhu(high, high) << 2) >> z_shift : 0;
        uint32_t p = LF_ATAN_2 - lf_mulhu(z, LF_ATAN_3);
        p = LF_ATAN_1 - lf_mulhu(z, p);
        p = LF_ATAN_0 - lf_mulhu(z, p);
        const uint32_t w = lf_mulhu(z, p); /* 2^41 (1 - atan(t) / t) */
        angle.v = quotient - (((uint64_t)high * w) >> 9);
        angle.q = 62 + (int32_t)shift;
        return angle;
    }
    /* 2^38 t = quotient >> (24 + shift): the interval above bit 32, the
     * offset from the interval's start below. */
    const struct lf_atan_row *const row = &lf_atan_table[(high >> (24 + shift)) - 2];
    const uint32_t offset = (high << (8 - shift)) | ((uint32_t)quotient >> (24 + shift));
    const int32_t h = (int32_t)(offset ^ 0x80000000u); /* 2^38 h, |h| <= 1/128 */
    int32_t p = row->p3 + lf_mulh(h, row->p4);
    p = row->p2 + lf_mulh(h, p);
    const uint32_t p1 = row->p1 + (uint32_t)(lf_mulh(h, p) >> 7); /* 2^31, in (0.49, 1) */
    const int64_t correction = (int64_t)h * (int64_t)(uint64_t)p1; /* 2^69 */
    angle.v = (((uint64_t)row->p0_high << 32) | row->p0_low) + (uint64_t)(correction >> 7);
    angle.q = 62;
    return angle;
}

/* The angle in 2^-61 fixed point (zero when it is below 2^-61). */
static inline uint64_t angle_q61(struct angle angle)
{
    const int32_t shift = angle.q - 61;
    return shift < 64 ? angle.v >> shift : 0;
}

float atanf(float x)
{
    const uint32_t bits = lf_bits(x);
    const uint32_t ux = bits & ~LF_SIGN;
    const uint32_t sign = bits & LF_SIGN;
    if (ux < LF_TINY) {
        return x;
    }
    const uint32_t m = (ux & LF_FRACTION_MASK) | LF_IMPLICIT_ONE;
    const uint32_t exponent = ux >> 23;
    if (ux <= LF_ONE) {
        /* t = |x| = (m 2^39) 2^(-62 - (127 - exponent)). */
        const struct angle angle = atan_unit((uint64_t)m << 39, 127 - exponent);
        return lf_float(lf_pack(sign, angle.v, angle.q));
    }
    if (LF_UNLIKELY(ux >= LF_INF)) {
        return lf_float(ux > LF_INF ? LF_NAN : sign | LF_PIO2);
    }
    /* t = 1 / |x| = (2^23 / m) 2^-(exponent - 127); atan |x| = pi/2 - atan t. */
    const struct angle angle = atan_unit(lf_div(0x80000000u, m << 8), exponent - 127);
    return lf_float(lf_pack_near(sign, LF_PIO2_Q61 - angle_q61(angle), 61, 127));
}

/* A zero, infinity or NaN among the arguments (given without their signs):
 * the result's magnitude; LF_NAN when either is a NaN. Returns 0 with
 * *magnitude untouched when both are finite and non-zero (subnormals). */
static int atan2_special(uint32_t ay, uint32_t ax, uint32_t x_negative, uint32_t *magnitude)
{
    if (ay > LF_INF || ax > LF_INF) {
        *magnitude = LF_NAN;
    } else if (ay == 0) {
        *magnitude = x_negative ? LF_PI : 0;
    } else if (ax == 0) {
        *magnitude = LF_PIO2;
    } else if (ay == LF_INF) {
        *magnitude = ax != LF_INF ? LF_PIO2 : x_negative ? LF_3PIO4 : LF_PIO4;
    } else if (ax == LF_INF) {
        *magnitude = x_negative ? LF_PI : 0;
    } else {
        return 0;
    }
    return 1;
}

/* Significand (leading one in bit 23) of a finite non-zero magnitude and, in
 * *exponent, its biased exponent (below 1 for a subnormal). */
static uint32_t significand(uint32_t magnitude, int32_t *exponent)
{
    if (magnitude >= LF_IMPLICIT_ONE) {
        *exponent = (int32_t)(magnitude >> 23);
        return (magnitude & LF_FRACTION_MASK) | LF_IMPLICIT_ONE;
    }
    const uint32_t shift = lf_clz32(magnitude) - 8;
    *exponent = 1 - (int32_t)shift;
    return magnitude << shift;
}

/* atan2 for t = numerator / denominator 2^-shift <= 1 (significands with the
 * leading one in bit 23), the smaller over the larger of |y| and |x|: `steep`
 * when |y| is the larger. */
__attribute__((always_inline)) static inline uint32_t
atan2_finite(uint32_t sign, uint32_t x_negative, uint32_t steep, uint32_t numerator,
             uint32_t denominator, uint32_t shift)
{
    const struct angle angle = atan_unit(lf_div(numerator << 8, denominator << 8), shift);
    if (!steep && !x_negative) {
        return lf_pack(sign, angle.v, angle.q);
    }
    uint64_t v = angle_q61(angle);
    if (steep) {
        v = LF_PIO2_Q61 - v;
    }
    if (!x_negative) {
        return lf_pack_near(sign, v, 61, 127); /* in [pi/4, pi/2] */
    }
    return lf_pack_near(sign, LF_PI_Q61 - v, 62, 128); /* in [pi/2, pi] */
}

/* A zero, subnormal, infinity or NaN among the arguments. Not marked cold:
 * optimised for size, its 64-bit shifts would become calls to libgcc. */
__attribute__((noinline)) static float atan2_rare(uint32_t y_bits, uint32_t x_bits)
{
    const uint32_t ay = y_bits & ~LF_SIGN, ax = x_bits & ~LF_SIGN;
    const uint32_t sign = y_bits & LF_SIGN;
    const uint32_t x_negative = x_bits >> 31;
    uint32_t magnitude;
    if (atan2_special(ay, ax, x_negative, &magnitude)) {
        return lf_float(magnitude == LF_NAN ? LF_NAN : sign | magnitude);
    }
    int32_t ey, ex;
    const uint32_t my = significand(ay, &ey), mx = significand(ax, &ex);
    if (ay > ax) {
        return lf_float(atan2_finite(sign, x_negative, 1, mx, my, (uint32_t)(ey - ex)));
    }
    return lf_float(atan2_finite(sign, x_negative, 0, my, mx, (uint32_t)(ex - ey)));
}

float atan2f(float y, float x)
{
    const uint32_t y_bits = lf_bits(y), x_bits = lf_bits(x);
    const uint32_t ay = y_bits & ~LF_SIGN, ax = x_bits & ~LF_SIGN;
    /* Biased exponent 0 or 255 in either argument. */
    if (LF_UNLIKELY(ay - LF_IMPLICIT_ONE >= LF_INF - LF_IMPLICIT_ONE ||
                    ax - LF_IMPLICIT_ONE >= LF_INF - LF_IMPLICIT_ONE)) {
        return atan2_rare(y_bits, x_bits);
    }
    const uint32_t my = (ay & LF_FRACTION_MASK) | LF_IMPLICIT_ONE;
    const uint32_t mx = (ax & LF_FRACTION_MASK) | LF_IMPLICIT_ONE;
    /* t = smaller / larger magnitude; the bit patterns order like the values. */
    const uint32_t steep = ay > ax;
    return lf_float(atan2_finite(y_bits & LF_SIGN, x_bits >> 31, steep, steep ? mx : my,
                                 steep ? my : mx,
                                 steep ? (ay >> 23) - (ax >> 23) : (ax >> 23) - (ay >> 23)));
}
