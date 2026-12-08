/* The reciprocal that __divsf3 (divsf3_fast.c) multiplies by. In a header so
 * that test/host_div.c can check its error bound for every divisor: the proof
 * of the quotient's rounding (README.md) rests on that bound. */
#ifndef DIVSF3_RECIP_H
#define DIVSF3_RECIP_H

#include "sf_fast.h"

/* Entry i: 2^15 * r0 for r0 close to 1/y, y = divisor significand / 2^24 in
 * [(128 + i) / 256, (129 + i) / 256); relative error at most 1/257 + 2^-16. */
static const uint16_t div_recip_table[128] = {
#include "divsf3_recip_table.inc"
};

/* 2^30 / y for y = divisor_q31 / 2^32 in [0.5, 1) (bit 31 set, low 8 bits
 * zero), rounded down: never above 2^30 / y, and below it by at most 2^-15 of
 * it. In terms of the 24-bit divisor d = divisor_q31 >> 8:
 *     0 <= 2^54 - result * d <= 2^39. */
static inline uint32_t div_reciprocal(uint32_t divisor_q31)
{
    const uint32_t r0 = (uint32_t)div_recip_table[(divisor_q31 >> 24) & 0x7f] << 16; /* 2^31 r0 */
    /* One Newton step, r0 (2 - y r0) = (1 - e^2) / y for r0 = (1 + e) / y.
     * `~` instead of negation subtracts one more, so that the truncated
     * product can only be below the exact one. */
    const uint32_t two_minus_y_r0 = ~sf_mulhu(divisor_q31, r0); /* 2^31 (2 - y r0) */
    return sf_mulhu(r0, two_minus_y_r0);
}

#endif
