/* Shared by divsf3_fast.c and sqrtf_fast.c: integer helpers for IEEE-754
 * single precision on a 32-bit core that has a multiplier but no count-leading-
 * zeros instruction. Nothing here uses a floating-point type or operation. */
#ifndef SF_FAST_H
#define SF_FAST_H

#include <stdint.h>

#define SF_SIGN 0x80000000u
#define SF_INF 0x7f800000u
#define SF_QUIET_NAN 0x7fc00000u /* the NaN RVfplib returns */
#define SF_IMPLICIT_ONE 0x00800000u
#define SF_FRACTION_MASK 0x007fffffu

#define SF_UNLIKELY(condition) __builtin_expect(!!(condition), 0)
#define SF_COLD __attribute__((noinline, cold))

/* Upper half of the 64-bit product: one `mulhu` on rv32. */
static inline uint32_t sf_mulhu(uint32_t a, uint32_t b)
{
    return (uint32_t)(((uint64_t)a * b) >> 32);
}

/* The shift (1..23) that moves the leading one of a subnormal's fraction
 * (1 <= fraction < 2^23) to bit 23. Five compares, no loop: the cost of a
 * subnormal operand does not depend on its value. */
static inline uint32_t sf_normalising_shift(uint32_t fraction)
{
    uint32_t shift = 0;
    if (fraction < (1u << 8)) {
        fraction <<= 16;
        shift += 16;
    }
    if (fraction < (1u << 16)) {
        fraction <<= 8;
        shift += 8;
    }
    if (fraction < (1u << 20)) {
        fraction <<= 4;
        shift += 4;
    }
    if (fraction < (1u << 22)) {
        fraction <<= 2;
        shift += 2;
    }
    if (fraction < (1u << 23)) {
        shift += 1;
    }
    return shift;
}

#endif
