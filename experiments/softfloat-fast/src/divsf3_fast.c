/* float __divsf3(float, float) for rv32imac without FPU: IEEE-754 single
 * precision division, round to nearest even, bit-exact with RVfplib's
 * __divsf3 (every NaN result is 0x7fc00000, no exception flags).
 *
 * The quotient comes from a reciprocal (table + one Newton step) and six
 * multiplications instead of a bit-serial loop; README.md has the algorithm
 * and why the rounding is exact.
 *
 * Soft-float ABI (ilp32): a `float` argument or result is its bit pattern in
 * an integer register, so the routine is written on uint32_t and contains no
 * floating-point type at all. */
#include "divsf3_recip.h"
#include "sf_fast.h"

uint32_t __divsf3(uint32_t a, uint32_t b);

/* The result for a biased exponent outside 1..254. `quotient`, `remainder`
 * and `exponent_less_one` are those of div_finite(). */
SF_COLD static uint32_t div_out_of_range(uint32_t quotient, uint32_t remainder, uint32_t divisor,
                                         int32_t exponent_less_one, uint32_t sign)
{
    if (exponent_less_one >= 0) {
        return sign | SF_INF;
    }
    /* Subnormal or zero. The quotient must be the exact floor here: its low
     * bits are shifted out and decide the rounding together with the remainder. */
    if (remainder >= divisor) {
        quotient += 1;
        remainder -= divisor;
    }
    const uint32_t shift = (uint32_t)-exponent_less_one;
    if (shift > 25) {
        return sign; /* below half of the smallest subnormal */
    }
    const uint32_t kept = quotient >> shift; /* 0 for shift 24 and 25 */
    const uint32_t lost = quotient << (32 - shift);
    const uint32_t half = 0x80000000u;
    const uint32_t above_half = lost > half || (lost == half && remainder != 0);
    const uint32_t tie = lost == half && remainder == 0;
    return sign + kept + (above_half | (tie & kept));
}

/* dividend / divisor for significands in [2^31, 2^32): the implicit one in
 * bit 31, the 23 fraction bits below it, the low 8 bits zero.
 * `exponent_difference` is the dividend's biased exponent minus the divisor's
 * (subnormal operands arrive normalised, with exponents below 1). */
static inline uint32_t div_finite(uint32_t dividend_q31, uint32_t divisor_q31,
                                  int32_t exponent_difference, uint32_t sign)
{
    const uint32_t divisor = divisor_q31 >> 8; /* in [2^23, 2^24) */
    /* Scale the dividend so that Q = dividend / divisor is in [1, 2):
     * scaled = 2^7 * dividend significand, doubled when it is the smaller one. */
    const uint32_t smaller = dividend_q31 < divisor_q31;
    const uint32_t scaled = (dividend_q31 >> 1) << smaller;
    const int32_t exponent_less_one = exponent_difference + 126 - (int32_t)smaller;

    const uint32_t r = div_reciprocal(divisor_q31); /* 2^30 / y, y = divisor / 2^24 */

    /* 17 quotient bits, never above Q: q0 <= 2^16 Q < q0 + 5. */
    const uint32_t q0 = sf_mulhu(scaled, r) >> 13;
    /* divisor * (2^16 Q - q0): below 2^27, so the low 32 bits are all of it. */
    const uint32_t remainder0 = (scaled << 9) - q0 * divisor;
    /* The next 7 bits and a correction of q0: quotient <= 2^23 Q < quotient + 1.02. */
    const uint32_t quotient = (q0 << 7) + (sf_mulhu(remainder0, r) >> 15);
    /* divisor * (2^23 Q - quotient), exact, in [0, 1.02 divisor). */
    const uint32_t remainder = (scaled << 16) - quotient * divisor;

    if (SF_UNLIKELY((uint32_t)exponent_less_one >= 254)) {
        return div_out_of_range(quotient, remainder, divisor, exponent_less_one, sign);
    }
    /* Nearest: 2^23 Q is above quotient + 1/2 exactly when 2 remainder > divisor.
     * A tie is impossible here: 2^24 dividend = (2 quotient + 1) divisor would
     * make 2^24 divide a divisor below 2^24. The implicit one of the quotient
     * carries into the exponent field. */
    const uint32_t round_up = 2 * remainder > divisor;
    return sign + ((uint32_t)exponent_less_one << 23) + quotient + round_up;
}

/* Either operand is zero, subnormal, infinite or NaN. */
SF_COLD static uint32_t div_special(uint32_t a, uint32_t b)
{
    const uint32_t sign = (a ^ b) & SF_SIGN;
    const uint32_t magnitude_a = a & ~SF_SIGN;
    const uint32_t magnitude_b = b & ~SF_SIGN;

    if (magnitude_a > SF_INF || magnitude_b > SF_INF) {
        return SF_QUIET_NAN;
    }
    if (magnitude_a == SF_INF) {
        return magnitude_b == SF_INF ? SF_QUIET_NAN : sign | SF_INF;
    }
    if (magnitude_b == SF_INF) {
        return sign;
    }
    if (magnitude_b == 0) {
        return magnitude_a == 0 ? SF_QUIET_NAN : sign | SF_INF;
    }
    if (magnitude_a == 0) {
        return sign;
    }

    int32_t exponent_a = (int32_t)(magnitude_a >> 23);
    int32_t exponent_b = (int32_t)(magnitude_b >> 23);
    uint32_t dividend = magnitude_a & SF_FRACTION_MASK; /* an implicit one is added below */
    uint32_t divisor = magnitude_b & SF_FRACTION_MASK;
    if (exponent_a == 0) {
        const uint32_t shift = sf_normalising_shift(dividend);
        dividend <<= shift;
        exponent_a = 1 - (int32_t)shift;
    }
    if (exponent_b == 0) {
        const uint32_t shift = sf_normalising_shift(divisor);
        divisor <<= shift;
        exponent_b = 1 - (int32_t)shift;
    }
    return div_finite((dividend << 8) | SF_SIGN, (divisor << 8) | SF_SIGN,
                      exponent_a - exponent_b, sign);
}

uint32_t __divsf3(uint32_t a, uint32_t b)
{
    const uint32_t exponent_a = (a >> 23) & 0xff;
    const uint32_t exponent_b = (b >> 23) & 0xff;
    /* Both normal: biased exponents in 1..254. */
    if (SF_UNLIKELY(exponent_a - 1 >= 254 || exponent_b - 1 >= 254)) {
        return div_special(a, b);
    }
    /* The shift drops sign and exponent except the lowest exponent bit, which
     * the implicit one replaces. */
    return div_finite((a << 8) | SF_SIGN, (b << 8) | SF_SIGN,
                      (int32_t)exponent_a - (int32_t)exponent_b, (a ^ b) & SF_SIGN);
}
