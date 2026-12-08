/* Host tests: judging a float result against a double-precision reference. */
#ifndef REFERENCE_H
#define REFERENCE_H

#include <math.h>
#include <stdint.h>
#include <string.h>

static inline uint32_t to_bits(float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof bits);
    return bits;
}

static inline float from_bits(uint32_t bits)
{
    float value;
    memcpy(&value, &bits, sizeof value);
    return value;
}

enum verdict {
    VERDICT_NEAREST,       /* the float nearest to the reference */
    VERDICT_NOT_NEAREST,   /* another float; *error_ulp says how far */
    VERDICT_UNCERTAIN,     /* the reference is too close to a rounding boundary to tell */
    VERDICT_NAN_MISMATCH,  /* NaN expected and not 0x7fc00000, or an unexpected NaN/infinity */
    VERDICT_ZERO_MISMATCH, /* the reference is a zero and the result is not that zero */
};

/* The reference is the host libm's double result for the same arguments,
 * within an ulp of a double of the exact value: 2^-29 ulp of a float. A
 * reference within 2^-24 float ulp of the middle between two floats is left
 * to tools/resolve.py. *error_ulp is |result - reference| in units of the
 * last place of the float binade of the reference (0 for the mismatches). */
static inline enum verdict judge(uint32_t result, double reference, double *error_ulp)
{
    *error_ulp = 0.0;
    if (isnan(reference)) {
        return result == 0x7fc00000u ? VERDICT_NEAREST : VERDICT_NAN_MISMATCH;
    }
    if ((result & 0x7fffffffu) >= 0x7f800000u) {
        return VERDICT_NAN_MISMATCH;
    }
    const uint32_t nearest = to_bits((float)reference);
    if (reference == 0.0) {
        return result == nearest ? VERDICT_NEAREST : VERDICT_ZERO_MISMATCH;
    }
    int exponent = ilogb(reference);
    if (exponent < -126) {
        exponent = -126;
    }
    const double ulp = ldexp(1.0, exponent - 23);
    *error_ulp = fabs((double)from_bits(result) - reference) / ulp;
    const double scaled = fabs(reference) / ulp;
    if (fabs(scaled - floor(scaled) - 0.5) < 0x1p-24) {
        return VERDICT_UNCERTAIN;
    }
    return result == nearest ? VERDICT_NEAREST : VERDICT_NOT_NEAREST;
}

#endif
