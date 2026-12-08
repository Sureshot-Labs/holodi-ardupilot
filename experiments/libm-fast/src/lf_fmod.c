/* float fmodf(float, float) for rv32imac without FPU, in integer arithmetic
 * only: newlib's wrapper checks its arguments with three soft-float calls
 * before and after the (integer) remainder loop; this one looks at the bits.
 * The result is exact, as fmod's always is, and bit-identical to newlib's;
 * like newlib's, a zero divisor gives the NaN 0x7fc00000 with errno = EDOM
 * unless an argument is a NaN, and an infinite x gives the NaN without errno. */
#include <errno.h>

#include "lf_common.h"

float fmodf(float x, float y);

/* A zero, subnormal, infinity or NaN among the arguments. */
LF_COLD static float fmod_rare(uint32_t x_bits, uint32_t y_bits);

/* x - n y for the n that leaves a remainder below y in magnitude, for the
 * significands (leading one in bit 23) and biased exponents of |x| >= |y|;
 * the result has x's sign. */
static inline uint32_t remainder_bits(uint32_t sign, uint32_t mx, int32_t ex, uint32_t my,
                                      int32_t ey)
{
    /* One quotient bit per step, as in long division. */
    for (int32_t steps = ex - ey; steps > 0; steps--) {
        if (mx >= my) {
            mx -= my;
        }
        mx <<= 1;
    }
    if (mx >= my) {
        mx -= my;
    }
    if (mx == 0) {
        return sign;
    }
    const uint32_t shift = lf_clz32(mx) - 8;
    const int32_t exponent = ey - (int32_t)shift;
    mx <<= shift;
    if (LF_UNLIKELY(exponent <= 0)) {
        return sign | (mx >> (1 - exponent)); /* exact: the remainder is a multiple of y's ulp */
    }
    return sign | ((((uint32_t)exponent - 1) << 23) + mx);
}

float fmodf(float x, float y)
{
    const uint32_t x_bits = lf_bits(x), y_bits = lf_bits(y);
    const uint32_t ax = x_bits & ~LF_SIGN, ay = y_bits & ~LF_SIGN;
    /* Biased exponent 0 or 255 in either argument. */
    if (LF_UNLIKELY(ax - LF_IMPLICIT_ONE >= LF_INF - LF_IMPLICIT_ONE ||
                    ay - LF_IMPLICIT_ONE >= LF_INF - LF_IMPLICIT_ONE)) {
        return fmod_rare(x_bits, y_bits);
    }
    if (ax < ay) {
        return x;
    }
    return lf_float(remainder_bits(x_bits & LF_SIGN, (ax & LF_FRACTION_MASK) | LF_IMPLICIT_ONE,
                                   (int32_t)(ax >> 23),
                                   (ay & LF_FRACTION_MASK) | LF_IMPLICIT_ONE,
                                   (int32_t)(ay >> 23)));
}

static float fmod_rare(uint32_t x_bits, uint32_t y_bits)
{
    const uint32_t ax = x_bits & ~LF_SIGN, ay = y_bits & ~LF_SIGN;
    if (ax > LF_INF || ay > LF_INF) {
        return lf_float(LF_NAN);
    }
    if (ay == 0) {
        errno = EDOM;
        return lf_float(LF_NAN);
    }
    if (ax == LF_INF) {
        return lf_float(LF_NAN);
    }
    if (ax < ay) {
        return lf_float(x_bits); /* includes an infinite y and a zero x */
    }
    uint32_t mx = (ax & LF_FRACTION_MASK) | LF_IMPLICIT_ONE;
    uint32_t my = (ay & LF_FRACTION_MASK) | LF_IMPLICIT_ONE;
    int32_t ex = (int32_t)(ax >> 23), ey = (int32_t)(ay >> 23);
    if (ex == 0) {
        const uint32_t shift = lf_clz32(ax) - 8;
        mx = ax << shift;
        ex = 1 - (int32_t)shift;
    }
    if (ey == 0) {
        const uint32_t shift = lf_clz32(ay) - 8;
        my = ay << shift;
        ey = 1 - (int32_t)shift;
    }
    return lf_float(remainder_bits(x_bits & LF_SIGN, mx, ex, my, ey));
}
