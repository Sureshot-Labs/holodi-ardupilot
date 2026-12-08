/* Test inputs shared by the host tests and the rv32 test (test/qemu_main.c):
 * edge values and random classes of arguments. The generators use one
 * int-to-float conversion and one float multiplication per value, both exact
 * or correctly rounded on every IEEE-754 machine, so the host and the rv32
 * image see the same inputs. */
#ifndef CASES_H
#define CASES_H

#include <stdint.h>
#include <string.h>

/* splitmix64: the same sequence on every machine. */
struct rng {
    uint64_t state;
};

static inline uint64_t rng_next(struct rng *rng)
{
    uint64_t z = (rng->state += 0x9e3779b97f4a7c15ull);
    z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ull;
    z = (z ^ (z >> 27)) * 0x94d049bb133111ebull;
    return z ^ (z >> 31);
}

static inline uint32_t case_bits(float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof bits);
    return bits;
}

/* Uniform in (-limit, limit): a random 25-bit signed integer times limit / 2^24. */
static inline uint32_t uniform(struct rng *rng, float limit)
{
    const int32_t integer = (int32_t)(rng_next(rng) >> 39) - (1 << 24);
    return case_bits((float)integer * (limit * 0x1p-24f));
}

static const uint32_t edge_values[] = {
    0x00000000u, 0x80000000u, /* zeros */
    0x00000001u, 0x80000001u, 0x00000002u, 0x00000003u, 0x00400000u, 0x007fffffu, /* subnormals */
    0x00800000u, 0x80800000u, 0x00800001u, 0x00ffffffu, /* smallest normals */
    0x0d800000u, 0x1e7fffffu, 0x317fffffu, 0x31800000u, 0x32800000u, 0x327fffffu,
    0x397fffffu, 0x39800000u, 0xb9800000u, 0x39800001u, /* 2^-12, where sin x leaves x */
    0x3d800000u, 0x3d7fffffu, 0x3e000000u, 0x3e800000u, /* 1/16, 1/8, 1/4 */
    0x3effffffu, 0x3f000000u, 0xbf000000u, 0x3f000001u, /* 1/2 */
    0x3f490fdau, 0x3f490fdbu, 0xbf490fdbu, 0x3f490fdcu, /* pi/4 */
    0x3f7fffffu, 0x3f800000u, 0xbf800000u, 0x3f800001u, 0xbf800001u, /* 1 */
    0x3fc90fdau, 0x3fc90fdbu, 0xbfc90fdbu, 0x3fc90fdcu, /* pi/2 */
    0x40000000u, 0x4016cbe4u, 0x40490fdau, 0x40490fdbu, 0xc0490fdbu, 0x40490fdcu, /* 2, pi */
    0x40c90fdbu, 0x41200000u, 0x42c80000u, 0x4b800000u, 0x4c000000u, 0x4d000000u,
    0x5f000000u, 0x7e800000u, 0x7f7fffffu, 0xff7fffffu, /* large */
    0x7f800000u, 0xff800000u, /* infinities */
    0x7fc00000u, 0xffc00000u, 0x7f800001u, 0xffffffffu, /* NaNs */
};
#define EDGE_COUNT (sizeof edge_values / sizeof edge_values[0])

/* ---- one argument ------------------------------------------------------ */

enum unary_class {
    UNARY_PI,    /* uniform in (-pi, pi): angles */
    UNARY_SMALL, /* uniform in (-0.35, 0.35): small angles, about +-20 degrees */
    UNARY_UNIT,  /* uniform in (-1, 1) */
    UNARY_WIDE,  /* uniform in (-1000, 1000) */
    UNARY_BITS,  /* uniform bit patterns: every exponent, NaNs and infinities */
    UNARY_CLASS_COUNT,
};

static const char *const unary_class_names[UNARY_CLASS_COUNT] = {"pi", "small", "unit", "wide",
                                                                 "bits"};

static inline uint32_t unary_case(enum unary_class class, struct rng *rng)
{
    switch (class) {
        case UNARY_PI:
            return uniform(rng, 3.14159274f);
        case UNARY_SMALL:
            return uniform(rng, 0.35f);
        case UNARY_UNIT:
            return uniform(rng, 1.0f);
        case UNARY_WIDE:
            return uniform(rng, 1000.0f);
        default:
            return (uint32_t)rng_next(rng);
    }
}

/* ---- two arguments (y, x) ---------------------------------------------- */

enum pair_class {
    PAIR_SQUARE,      /* both uniform in (-1, 1): any direction */
    PAIR_SMALL_ANGLE, /* y in (-0.1, 0.1), x in (0.5, 1.5) */
    PAIR_WRAP,        /* y in (-10, 10), x = 2 pi: fmodf as wrap_2PI uses it */
    PAIR_NEAR_EQUAL,  /* |y| within a few ulp of |x|: around pi/4 and 3 pi/4 */
    PAIR_BITS,        /* uniform bit patterns */
    PAIR_SUBNORMAL,   /* both below 2^-102: subnormal arguments and quotients */
    PAIR_HALVES,      /* y a small multiple of 2^-149, x a small power of two:
                         quotients that are exact halves of subnormals */
    PAIR_CLASS_COUNT,
};

static const char *const pair_class_names[PAIR_CLASS_COUNT] = {
    "square", "small_angle", "wrap", "near_equal", "bits", "subnormal", "halves"};

static inline void pair_case(enum pair_class class, struct rng *rng, uint32_t *y, uint32_t *x)
{
    const uint64_t random = rng_next(rng);
    switch (class) {
        case PAIR_SQUARE:
            *y = uniform(rng, 1.0f);
            *x = uniform(rng, 1.0f);
            break;
        case PAIR_SMALL_ANGLE:
            *y = uniform(rng, 0.1f);
            *x = case_bits(1.0f + 0.5f * (float)((int32_t)(random >> 40) - (1 << 23)) * 0x1p-23f);
            break;
        case PAIR_WRAP:
            *y = uniform(rng, 10.0f);
            *x = 0x40c90fdbu;
            break;
        case PAIR_NEAR_EQUAL:
            *x = (uint32_t)random;
            *y = (*x + (uint32_t)((random >> 32) & 7) - 3) ^ ((uint32_t)(random >> 40) << 31);
            break;
        case PAIR_BITS:
            *y = (uint32_t)random;
            *x = (uint32_t)(random >> 32);
            break;
        case PAIR_SUBNORMAL:
            *y = (uint32_t)random & 0x8cffffffu;
            *x = (uint32_t)(random >> 32) & 0x8cffffffu;
            break;
        default:
            *y = (uint32_t)random & 0x800003ffu;
            *x = ((uint32_t)(random >> 32) & 0x80000000u) |
                 (0x3f800000u + ((uint32_t)(random >> 40) % 12 << 23));
            break;
    }
}

#endif
