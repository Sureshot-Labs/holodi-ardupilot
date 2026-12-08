/* float asinf(float), acosf(float) for rv32imac without FPU, in integer
 * arithmetic only. README.md has the algorithms and the error analysis; in
 * short, with asin u = u (1 + z R(z)), z = u^2 <= 1/4, R of degree 7:
 *
 *   |x| < 1/2     u = |x|:  asin x = +-asin u,  acos x = pi/2 -+ asin u
 *   |x| >= 1/2    u = sqrt((1 - |x|) / 2), z = (1 - |x|) / 2 exactly:
 *                 asin x = +-(pi/2 - 2 asin u),
 *                 acos x = 2 asin u (x > 0),  pi - 2 asin u (x < 0)
 *
 * The square root comes from a reciprocal square root table, one Goldschmidt
 * step and one correction step. Like newlib's, both functions return the NaN
 * 0x7fc00000 and set errno to EDOM for |x| > 1 (infinities included), and
 * return it without touching errno for a NaN. */
#include <errno.h>

#include "lf_common.h"

float asinf(float x);
float acosf(float x);

#define LF_HALF 0x3f000000u
#define LF_ACOS_TINY 0x32800000u /* 2^-26: below it acos x rounds to pi/2 */

/* 2^34 w, w = asin(u) / u - 1 <= 0.048, for z = 2^32 u^2 <= 2^30. */
static inline uint32_t asin_w(uint32_t z)
{
    uint32_t t = LF_ASIN_6 + lf_mulhu(z, LF_ASIN_7);
    t = LF_ASIN_5 + lf_mulhu(z, t);
    t = LF_ASIN_4 + lf_mulhu(z, t);
    t = LF_ASIN_3 + lf_mulhu(z, t);
    t = LF_ASIN_2 + lf_mulhu(z, t);
    t = LF_ASIN_1 + lf_mulhu(z, t);
    t = LF_ASIN_0 + lf_mulhu(z, t);
    return lf_mulhu(z, t);
}

/* Upper half of signed * unsigned: one `mulhsu`. */
static inline int32_t mulhsu(int32_t a, uint32_t b)
{
    return (int32_t)(((int64_t)a * (int64_t)(uint64_t)b) >> 32);
}

/* 2^62 sqrt(x) for x = x_q30 / 2^30 in [1, 4); relative error below 2^-33. */
static inline uint64_t sqrt_q62(uint32_t x_q30)
{
    const uint32_t index = x_q30 >> 31 ? x_q30 >> 24 : (x_q30 >> 23) - 128;
    const uint32_t r = (uint32_t)lf_rsqrt_table[index] << 16; /* 2^32 r, r = (1 + e) / sqrt(x) */
    /* Goldschmidt: with c = (3 - s0 r) / 2, s0 c and r c are sqrt(x) and
     * 1 / sqrt(x) with the error 1.5 e^2. */
    const uint32_t s0 = lf_mulhu(x_q30, r);               /* 2^30 sqrt(x), 9 bits good */
    const uint32_t c = 0xc0000000u - lf_mulhu(s0, r);     /* 2^31 c */
    const uint32_t s1 = lf_mulhu(s0, c) >> 7;             /* 2^22 sqrt(x), 17 bits good */
    const uint32_t r1 = lf_mulhu(r, c);                   /* 2^31 / sqrt(x), 17 bits good */
    /* sqrt(x) = s1 + (x - s1^2) / (2 s1) - ...: the residual is below 2^30
     * in magnitude at the scale 2^44, so its low 32 bits are all of it. */
    const int32_t residual = (int32_t)((x_q30 << 14) - s1 * s1);
    const int32_t correction = mulhsu(residual, r1);      /* 2^44 (x - s1^2) / (2 s1) */
    return (((uint64_t)s1 << 22) + (uint64_t)(int64_t)correction) << 18;
}

/* For 1/2 <= |x| < 1 with the significand m: acos |x| = 2 asin(sqrt((1 - |x|) / 2))
 * in 2^-(61 + *shift) fixed point, leading one in bit 62 or 63. */
static inline uint64_t acos_upper(uint32_t m, uint32_t *shift)
{
    const uint32_t k = 0x01000000u - m;       /* 2^24 (1 - |x|), 1 .. 2^23 */
    const uint32_t k2 = k << 1;               /* (1 - |x|) / 2 = k2 2^-26 */
    const uint32_t lz = lf_clz32(k2) & ~1u;   /* even: the root's exponent is whole */
    const uint64_t s = sqrt_q62(k2 << lz);    /* u = sqrt(k2 2^-26) = 2^-62 s 2^(2 - lz/2) */
    const uint32_t w = asin_w(k << 7);
    *shift = (lz >> 1) - 2;                   /* 1 .. 13 */
    return s + (((uint64_t)(uint32_t)(s >> 32) * w) >> 2); /* 2^62 s (1 + w) */
}

/* For 2^-26 <= |x| < 1/2: 2^61 asin |x|. */
static inline uint64_t asin_lower_q61(uint32_t ux)
{
    const uint32_t m = (ux & LF_FRACTION_MASK) | LF_IMPLICIT_ONE;
    const uint32_t shift = 125 - (ux >> 23); /* 0 .. 24 */
    const uint32_t q32 = (m << 7) >> shift;  /* 2^32 |x| */
    const uint32_t w = asin_w(lf_mulhu(q32, q32));
    return ((((uint64_t)m << 34) + (uint64_t)m * w) << 2) >> shift;
}

LF_COLD static float out_of_domain(uint32_t ux)
{
    if (ux <= LF_INF) {
        errno = EDOM;
    }
    return lf_float(LF_NAN);
}

float asinf(float x)
{
    const uint32_t bits = lf_bits(x);
    const uint32_t ux = bits & ~LF_SIGN;
    const uint32_t sign = bits & LF_SIGN;
    const uint32_t m = (ux & LF_FRACTION_MASK) | LF_IMPLICIT_ONE;
    if (ux < LF_HALF) {
        if (ux < LF_TINY) {
            return x;
        }
        const uint32_t q32 = (m << 7) >> (125 - (ux >> 23));
        const uint32_t w = asin_w(lf_mulhu(q32, q32));
        /* 2^34 m (1 + w) in [1, 1.05) of 2^34 m: bit 57 or 58 leads. */
        const uint64_t v = ((uint64_t)m << 34) + (uint64_t)m * w;
        return lf_float(lf_pack_near(sign, v, 58, (ux >> 23) + 1));
    }
    if (LF_UNLIKELY(ux >= LF_ONE)) {
        return ux == LF_ONE ? lf_float(sign | LF_PIO2) : out_of_domain(ux);
    }
    uint32_t shift;
    const uint64_t acos = acos_upper(m, &shift);
    /* pi/2 - acos |x| in [pi/6, pi/2). */
    return lf_float(lf_pack_near(sign, LF_PIO2_Q61 - (acos >> shift), 61, 127));
}

float acosf(float x)
{
    const uint32_t bits = lf_bits(x);
    const uint32_t ux = bits & ~LF_SIGN;
    const uint32_t negative = bits >> 31;
    if (ux < LF_HALF) {
        if (ux < LF_ACOS_TINY) {
            return lf_float(LF_PIO2);
        }
        /* pi/2 -+ asin |x| in (pi/3, 2 pi/3). */
        const uint64_t asin = asin_lower_q61(ux);
        return lf_float(
            lf_pack_near(0, negative ? LF_PIO2_Q61 + asin : LF_PIO2_Q61 - asin, 62, 128));
    }
    if (LF_UNLIKELY(ux >= LF_ONE)) {
        return ux == LF_ONE ? lf_float(negative ? LF_PI : 0) : out_of_domain(ux);
    }
    uint32_t shift;
    const uint64_t acos = acos_upper((ux & LF_FRACTION_MASK) | LF_IMPLICIT_ONE, &shift);
    if (negative) {
        /* pi - acos |x| in [2 pi/3, pi). */
        return lf_float(lf_pack_near(0, LF_PI_Q61 - (acos >> shift), 62, 128));
    }
    return lf_float(lf_pack_near(0, acos, 63, 129 - shift));
}
