/* Test inputs shared by the host tests and the QEMU test: the edge-value set
 * and the structured random classes. Integer only, so the rv32 build of the
 * generators uses no soft-float routine. */
#ifndef CASES_H
#define CASES_H

#include <stdint.h>

/* xorshift64* (Vigna): fast, and good enough to spread bit patterns. */
struct rng {
    uint64_t state;
};

static inline uint64_t rng_next(struct rng *rng)
{
    uint64_t x = rng->state;
    x ^= x >> 12;
    x ^= x << 25;
    x ^= x >> 27;
    rng->state = x;
    return x * 0x2545f4914f6cdd1dull;
}

static inline uint32_t rng_bits(struct rng *rng)
{
    return (uint32_t)(rng_next(rng) >> 32);
}

/* Uniform in [low, high], for small ranges (the modulo bias does not matter here). */
static inline int32_t rng_range(struct rng *rng, int32_t low, int32_t high)
{
    return low + (int32_t)(rng_bits(rng) % (uint32_t)(high - low + 1));
}

static inline uint32_t pack(uint32_t sign, uint32_t exponent, uint32_t fraction)
{
    return (sign << 31) | (exponent << 23) | (fraction & 0x7fffffu);
}

/* significand * 2^power for 1 <= significand < 2^24, when that is a normal float. */
static inline uint32_t pack_scaled(uint32_t sign, uint32_t significand, int32_t power)
{
    int32_t exponent = 150 + power;
    while (significand < 0x800000u) {
        significand <<= 1;
        exponent -= 1;
    }
    return pack(sign, (uint32_t)exponent, significand);
}

/* ---- edge values ------------------------------------------------------- */

#define EDGE_CAPACITY 640u

/* Zeros, subnormal and normal boundaries, infinities, NaNs, and for a spread of
 * exponents the fractions next to a power of two, all ones, and patterns in
 * between; every value with both signs. Returns the count. */
static inline uint32_t edge_values(uint32_t *out)
{
    static const uint32_t specials[] = {
        0x00000000u, 0x00000001u, 0x00000002u, 0x00000003u, 0x00000100u, 0x00010000u,
        0x003fffffu, 0x00400000u, 0x00400001u, 0x00555555u, 0x007ffffeu, 0x007fffffu,
        0x7f800000u, 0x7f800001u, 0x7fa00000u, 0x7fbfffffu, 0x7fc00000u, 0x7fc00001u,
        0x7fffffffu,
    };
    static const uint8_t exponents[] = {
        1,   2,   3,   23,  24,  25,  63,  64,  100, 125, 126,
        127, 128, 129, 150, 151, 190, 230, 252, 253, 254,
    };
    static const uint32_t fractions[] = {
        0x000000u, 0x000001u, 0x000002u, 0x000fffu, 0x2aaaaau, 0x3fffffu,
        0x400000u, 0x400001u, 0x555555u, 0x7ff000u, 0x7ffffeu, 0x7fffffu,
    };
    uint32_t count = 0;
    for (uint32_t sign = 0; sign < 2; sign++) {
        for (uint32_t i = 0; i < sizeof specials / sizeof specials[0]; i++) {
            out[count++] = specials[i] | (sign << 31);
        }
        for (uint32_t e = 0; e < sizeof exponents; e++) {
            for (uint32_t f = 0; f < sizeof fractions / sizeof fractions[0]; f++) {
                out[count++] = pack(sign, exponents[e], fractions[f]);
            }
        }
    }
    return count;
}

/* ---- division operand classes ----------------------------------------- */

enum div_class {
    DIV_UNIFORM,       /* uniform bit patterns */
    DIV_TYPICAL,       /* normal operands, magnitudes 2^-10 .. 2^10 */
    DIV_NEAR_TIE,      /* quotient within a few 2^-24 of a rounding boundary */
    DIV_EXACT_TINY,    /* exact 12-bit quotient shifted into the subnormal range (ties) */
    DIV_SUBNORMAL,     /* one or both operands subnormal */
    DIV_RANGE_EDGE,    /* result exponent at the overflow or underflow boundary */
    DIV_POWER_OF_TWO,  /* divisor or dividend a power of two, or all-ones fractions */
    DIV_CLASS_COUNT,
};

static const char *const div_class_names[DIV_CLASS_COUNT] = {
    "uniform", "typical", "near_tie", "exact_tiny", "subnormal", "range_edge", "power_of_two",
};

static inline void div_near_tie(struct rng *rng, uint32_t *a, uint32_t *b)
{
    /* dividend ~ (2 q + 1) * divisor / 2^24: 2^23 * dividend / divisor ~ q + 1/2. */
    const uint32_t divisor = 0x800000u | (rng_bits(rng) & 0x7fffffu);
    const uint32_t quotient = 0x800000u | (rng_bits(rng) & 0x7fffffu);
    uint64_t dividend = ((2 * (uint64_t)quotient + 1) * divisor) >> 24;
    if (dividend >= 0x1000000u) {
        dividend >>= 1;
    }
    dividend += (uint64_t)rng_range(rng, -1, 1);
    if (dividend < 0x800000u || dividend > 0xffffffu) {
        dividend = 0x800000u;
    }
    const uint32_t exponent_b = (uint32_t)rng_range(rng, 1, 254);
    int32_t exponent_a = (int32_t)exponent_b + rng_range(rng, -130, 130);
    if (exponent_a < 1 || exponent_a > 254) {
        exponent_a = (int32_t)exponent_b;
    }
    *a = pack(rng_bits(rng) & 1, (uint32_t)exponent_a, (uint32_t)dividend);
    *b = pack(rng_bits(rng) & 1, exponent_b, divisor);
}

static inline void div_exact_tiny(struct rng *rng, uint32_t *a, uint32_t *b)
{
    /* a = d * c * 2^(p + k), b = d * 2^p: a / b = c * 2^k exactly, c of 12 bits,
     * k chosen so that 0..12 or more of those bits fall below 2^-149. */
    const uint32_t d = 0x800u | (rng_bits(rng) & 0x7ffu);
    const uint32_t c = 0x800u | (rng_bits(rng) & 0x7ffu);
    const int32_t p = rng_range(rng, 40, 100);
    const int32_t k = rng_range(rng, -149 - 14, -149 + 2);
    *a = pack_scaled(rng_bits(rng) & 1, d * c, p + k);
    *b = pack_scaled(rng_bits(rng) & 1, d, p);
}

static inline void div_pair(enum div_class class, struct rng *rng, uint32_t *a, uint32_t *b)
{
    const uint32_t bits_a = rng_bits(rng);
    const uint32_t bits_b = rng_bits(rng);
    switch (class) {
        case DIV_UNIFORM:
        case DIV_CLASS_COUNT:
            *a = bits_a;
            *b = bits_b;
            break;
        case DIV_TYPICAL:
            *a = pack(bits_a >> 31, (uint32_t)rng_range(rng, 117, 137), bits_a);
            *b = pack(bits_b >> 31, (uint32_t)rng_range(rng, 117, 137), bits_b);
            break;
        case DIV_NEAR_TIE:
            div_near_tie(rng, a, b);
            break;
        case DIV_EXACT_TINY:
            div_exact_tiny(rng, a, b);
            break;
        case DIV_SUBNORMAL: {
            /* 1: a subnormal, 2: b subnormal, 3: both; fractions of every length. */
            const uint32_t which = (uint32_t)rng_range(rng, 1, 3);
            const uint32_t length_a = (uint32_t)rng_range(rng, 0, 22);
            const uint32_t length_b = (uint32_t)rng_range(rng, 0, 22);
            *a = (which & 1) ? pack(bits_a >> 31, 0, (bits_a & 0x7fffffu) >> length_a)
                             : pack(bits_a >> 31, (uint32_t)rng_range(rng, 1, 254), bits_a);
            *b = (which & 2) ? pack(bits_b >> 31, 0, (bits_b & 0x7fffffu) >> length_b)
                             : pack(bits_b >> 31, (uint32_t)rng_range(rng, 1, 254), bits_b);
            break;
        }
        case DIV_RANGE_EDGE: {
            /* Exponent difference 125..129 (overflow) or -153..-123 (underflow). */
            const int32_t difference =
                (bits_a & 0x800000u) ? rng_range(rng, 125, 129) : rng_range(rng, -153, -123);
            int32_t exponent_b = rng_range(rng, 1, 254);
            int32_t exponent_a = exponent_b + difference;
            if (exponent_a > 254) {
                exponent_a = 254;
                exponent_b = 254 - difference;
            }
            if (exponent_a < 1) {
                exponent_a = 1;
                exponent_b = 1 - difference;
            }
            *a = pack(bits_a >> 31, (uint32_t)exponent_a, bits_a);
            *b = pack(bits_b >> 31, (uint32_t)exponent_b, bits_b);
            break;
        }
        case DIV_POWER_OF_TWO: {
            static const uint32_t fractions[4] = {0x000000u, 0x7fffffu, 0x000001u, 0x7ffffeu};
            const uint32_t choice = (uint32_t)rng_range(rng, 0, 15);
            const uint32_t fraction_a = (choice & 4) ? fractions[choice & 3] : bits_a;
            const uint32_t fraction_b = (choice & 8) ? fractions[(choice >> 1) & 3] : 0;
            *a = pack(bits_a >> 31, (uint32_t)rng_range(rng, 0, 254), fraction_a);
            *b = pack(bits_b >> 31, (uint32_t)rng_range(rng, 1, 254), fraction_b);
            break;
        }
    }
}

/* ---- square root operand classes --------------------------------------- */

enum sqrt_class {
    SQRT_UNIFORM,         /* uniform bit patterns (half of them negative) */
    SQRT_TYPICAL,         /* positive normal, magnitudes 2^-20 .. 2^20 */
    SQRT_POSITIVE,        /* positive normal, every exponent */
    SQRT_SUBNORMAL,       /* positive subnormal, fractions of every length */
    SQRT_NEAR_SQUARE,     /* a 24-bit significand squared, +- a few ulp */
    SQRT_CLASS_COUNT,
};

static const char *const sqrt_class_names[SQRT_CLASS_COUNT] = {
    "uniform", "typical", "positive", "subnormal", "near_square",
};

static inline uint32_t sqrt_operand(enum sqrt_class class, struct rng *rng)
{
    const uint32_t bits = rng_bits(rng);
    switch (class) {
        case SQRT_UNIFORM:
        case SQRT_CLASS_COUNT:
            return bits;
        case SQRT_TYPICAL:
            return pack(0, (uint32_t)rng_range(rng, 107, 147), bits);
        case SQRT_POSITIVE:
            return pack(0, (uint32_t)rng_range(rng, 1, 254), bits);
        case SQRT_SUBNORMAL:
            return pack(0, 0, (bits & 0x7fffffu) >> rng_range(rng, 0, 22));
        case SQRT_NEAR_SQUARE: {
            /* The top 24 bits of s^2 (s of 12..24 bits), moved by -2..2 ulp:
             * roots next to representable values and next to rounding boundaries. */
            const uint64_t s = (0x800000u | (bits & 0x7fffffu)) >> rng_range(rng, 0, 12);
            uint64_t square = s * s;
            int32_t power = 0;
            while (square >= 0x1000000u) {
                square >>= 1;
                power += 1;
            }
            power += rng_range(rng, -40, 40);
            return pack_scaled(0, (uint32_t)square, power) + (uint32_t)rng_range(rng, -2, 2);
        }
    }
    return bits;
}

#endif
