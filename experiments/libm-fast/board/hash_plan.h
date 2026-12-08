/* The plan of the exhaustive hash run (README.md in this directory): which
 * inputs, in which order, and how the results are folded into a hash. Shared
 * by the blob that runs on the chip (blob_main.c) and by the host program
 * that computes the expected hashes (expected.c); both must do exactly this.
 * Integer arithmetic only. */
#ifndef HASH_PLAN_H
#define HASH_PLAN_H

#include <stdint.h>

enum function {
    FN_SINF,
    FN_COSF,
    FN_TANF,
    FN_ASINF,
    FN_ACOSF,
    FN_ATANF,
    FN_ATAN2F,
    FN_FMODF,
    FN_COUNT,
};
#define FN_FIRST_BINARY FN_ATAN2F

static const char *const function_names[FN_COUNT] = {"sinf",  "cosf",  "tanf",   "asinf",
                                                     "acosf", "atanf", "atan2f", "fmodf"};

/* One-argument functions: all 2^32 bit patterns in 64 parts of 2^26.
 * Two-argument functions: 2^31 pairs in 64 parts of 2^25, then the edge grid. */
#define PARTS 64u
#define UNARY_PART_LOG2 26
#define PAIR_PART_LOG2 25

/* ---- the hash ----------------------------------------------------------
 * Two independent 32-bit multiply-xorshift mixers. Each step is a bijection
 * of the state for a given value and injective in the value for a given
 * state, so a single wrong result always changes both words for good, and two
 * results swapped change them too (the steps do not commute). Several wrong
 * results cancel in both words with a probability of about 2^-64. */
struct mix {
    uint32_t a, b;
};

static inline void mix_fold(struct mix *mix, uint32_t value)
{
    uint32_t a = (mix->a ^ value) * 0x9e3779b1u;
    uint32_t b = (mix->b + value) * 0x85ebca6bu;
    mix->a = a ^ (a >> 15);
    mix->b = b ^ (b >> 13);
}

/* Every part starts from a state of its own and has a hash of its own, so
 * that the host can compute the parts in parallel and a run of only some
 * parts can be checked; the function's hash folds the parts' hashes in order. */
static inline struct mix mix_part_start(uint32_t function, uint32_t part)
{
    const struct mix start = {0x243f6a88u ^ (function << 8) ^ part,
                              0x85a308d3u + (function << 16) + (part << 4)};
    return start;
}

/* What is folded in after a result when the call set errno: newlib's and the
 * host's numbers for EDOM need not agree, the fact does. */
#define ERRNO_EDOM_MARK 0xe0000001u
#define ERRNO_OTHER_MARK 0xe0000002u

/* ---- inputs ---------------------------------------------------------------- */

/* One-argument functions: input number i is the bit pattern i * 0x9e3779b1
 * (an odd multiplier: every pattern exactly once). Every part then holds the
 * same mix of exponents, so every part takes the same time and the first part
 * alone already runs every code path. */
static inline uint32_t unary_input(uint32_t index)
{
    return index * 0x9e3779b1u;
}

/* The finaliser of MurmurHash3: a bijection of 32 bits. */
static inline uint32_t scramble(uint32_t h)
{
    h ^= h >> 16;
    h *= 0x85ebca6bu;
    h ^= h >> 13;
    h *= 0xc2b2ae35u;
    return h ^ (h >> 16);
}

/* Pair number i, the same for atan2f(first, second) and fmodf(first, second)
 * except in the last class. Classes by i mod 8:
 *   0, 1     both uniform bit patterns (every exponent; NaNs and infinities)
 *   2, 3, 4  uniform second; first with an exponent within -16..15 of it
 *   5        first within three floats of the second in magnitude, any signs
 *   6        both subnormal or of the lowest normal exponent
 *   7        both between 2^-7 and 2^9 in magnitude; for fmodf the second is
 *            2 pi or 360 (the divisors ArduPilot wraps angles with) */
static inline void pair_input(uint32_t function, uint32_t index, uint32_t *first,
                              uint32_t *second)
{
    const uint32_t u = scramble(index ^ 0xa5a5a5a5u);
    const uint32_t v = scramble(u + index + 0x9e3779b9u);
    switch (index & 7u) {
        case 0:
        case 1:
            *first = u;
            *second = v;
            break;
        case 2:
        case 3:
        case 4:
            *first = (u & 0x807fffffu) | ((((v >> 23) + ((u >> 23) & 0x1fu) - 16u) & 0xffu) << 23);
            *second = v;
            break;
        case 5:
            *first = (v + (u & 7u) - 3u) ^ (u & 0x80000000u);
            *second = v;
            break;
        case 6:
            *first = u & 0x80ffffffu;
            *second = v & 0x80ffffffu;
            break;
        default:
            *first = (u & 0x807fffffu) | ((120u + ((u >> 23) & 0xfu)) << 23);
            if (function == FN_FMODF) {
                *second = (v & 1u) ? 0x40c90fdbu : 0x43b40000u;
            } else {
                *second = (v & 0x807fffffu) | ((120u + ((v >> 23) & 0xfu)) << 23);
            }
            break;
    }
}

/* The edge grid: every pair of these, first index outermost. */
static const uint32_t edge_values[] = {
    0x00000000u, 0x80000000u, 0x00000001u, 0x80000001u, 0x00000002u, 0x00000003u, 0x00400000u,
    0x007fffffu, 0x807fffffu, 0x00800000u, 0x80800000u, 0x00800001u, 0x00ffffffu, 0x01000000u,
    0x0d800000u, 0x1e7fffffu, 0x317fffffu, 0x31800000u, 0x32800000u, 0x327fffffu, 0x397fffffu,
    0x39800000u, 0xb9800000u, 0x39800001u, 0x3d7fffffu, 0x3d800000u, 0x3d800001u, 0x3e000000u,
    0x3e800000u, 0x3effffffu, 0x3f000000u, 0xbf000000u, 0x3f000001u, 0x3f490fdau, 0x3f490fdbu,
    0xbf490fdbu, 0x3f490fdcu, 0x3f7fffffu, 0x3f800000u, 0xbf800000u, 0x3f800001u, 0xbf800001u,
    0x3fc90fdau, 0x3fc90fdbu, 0xbfc90fdbu, 0x3fc90fdcu, 0x40000000u, 0x4016cbe4u, 0x40490fdau,
    0x40490fdbu, 0xc0490fdbu, 0x40490fdcu, 0x40c90fdau, 0x40c90fdbu, 0xc0c90fdbu, 0x40c90fdcu,
    0x41200000u, 0x42b40000u, 0x43340000u, 0x43b40000u, 0xc3b40000u, 0x470ca000u, 0x4b7fffffu,
    0x4b800000u, 0x4c000000u, 0x4d000000u, 0x5f000000u, 0x7e800000u, 0x7f7fffffu, 0xff7fffffu,
    0x7f800000u, 0xff800000u, 0x7fc00000u, 0xffc00000u, 0x7f800001u, 0xff800001u, 0x7fa00000u,
    0xffffffffu,
};
#define EDGE_COUNT ((uint32_t)(sizeof edge_values / sizeof edge_values[0]))

#endif
