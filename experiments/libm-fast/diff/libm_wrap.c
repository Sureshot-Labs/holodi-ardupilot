/* Counting wrappers for the differential run (run.sh in this directory): each
 * of the eight functions calls newlib's version (orig_<name>, taken out of
 * libm.a) and the integer replacement (lf_<name>, the objects of ../src with
 * their symbols renamed) on the same argument, counts how often the two
 * results differ in their bits, and returns the replacement's. errno is left
 * as the replacement alone would leave it. libm_diff_report() prints
 *
 *   LIBM fn=<name> calls=<n> differ=<n> max_floats_apart=<n> special_mismatches=<n>
 *        errno_mismatches=<n>
 *
 * special_mismatches: one result is a NaN, an infinity or a zero and the
 * other is not that same bit pattern. */
#include <errno.h>
#include <stdint.h>
#include <stdio.h>

void libm_diff_report(void);

struct counter {
    const char *name;
    uint32_t calls, differ, max_apart, special_mismatches, errno_mismatches;
};

enum { SINF, COSF, TANF, ASINF, ACOSF, ATANF, ATAN2F, FMODF, COUNT };

static struct counter counters[COUNT] = {{"sinf", 0, 0, 0, 0, 0},  {"cosf", 0, 0, 0, 0, 0},
                                         {"tanf", 0, 0, 0, 0, 0},  {"asinf", 0, 0, 0, 0, 0},
                                         {"acosf", 0, 0, 0, 0, 0}, {"atanf", 0, 0, 0, 0, 0},
                                         {"atan2f", 0, 0, 0, 0, 0}, {"fmodf", 0, 0, 0, 0, 0}};

union float_bits {
    float value;
    uint32_t bits;
};

static uint32_t to_bits(float value)
{
    const union float_bits u = {.value = value};
    return u.bits;
}

/* Position of a finite float on the number line, in floats. */
static int64_t ordinal(uint32_t bits)
{
    const int64_t magnitude = bits & 0x7fffffffu;
    return bits >> 31 ? -magnitude : magnitude;
}

static int is_special(uint32_t bits)
{
    const uint32_t magnitude = bits & 0x7fffffffu;
    return magnitude == 0 || magnitude >= 0x7f800000u;
}

static float compare(int index, float fast, float original, int errno_fast, int errno_original)
{
    struct counter *counter = &counters[index];
    const uint32_t a = to_bits(fast), b = to_bits(original);
    counter->calls++;
    counter->errno_mismatches += errno_fast != errno_original;
    if (a != b) {
        counter->differ++;
        if (is_special(a) || is_special(b)) {
            counter->special_mismatches++;
        } else {
            const int64_t apart = ordinal(a) - ordinal(b);
            const uint32_t distance = (uint32_t)(apart < 0 ? -apart : apart);
            if (distance > counter->max_apart) {
                counter->max_apart = distance;
            }
        }
    }
    return fast;
}

#define WRAP(index, name, parameters, arguments)                                 \
    float orig_##name parameters;                                                \
    float lf_##name parameters;                                                  \
    float name parameters;                                                       \
    float name parameters                                                        \
    {                                                                            \
        const int saved = errno;                                                 \
        errno = 0;                                                               \
        const float original = orig_##name arguments;                            \
        const int errno_original = errno;                                        \
        errno = 0;                                                               \
        const float fast = lf_##name arguments;                                  \
        const int errno_fast = errno;                                            \
        if (errno_fast == 0) {                                                   \
            errno = saved;                                                       \
        }                                                                        \
        return compare(index, fast, original, errno_fast, errno_original);       \
    }

WRAP(SINF, sinf, (float x), (x))
WRAP(COSF, cosf, (float x), (x))
WRAP(TANF, tanf, (float x), (x))
WRAP(ASINF, asinf, (float x), (x))
WRAP(ACOSF, acosf, (float x), (x))
WRAP(ATANF, atanf, (float x), (x))
WRAP(ATAN2F, atan2f, (float y, float x), (y, x))
WRAP(FMODF, fmodf, (float x, float y), (x, y))

void libm_diff_report(void)
{
    for (int i = 0; i < COUNT; i++) {
        const struct counter *counter = &counters[i];
        printf("LIBM fn=%s calls=%lu differ=%lu max_floats_apart=%lu special_mismatches=%lu "
               "errno_mismatches=%lu\n",
               counter->name, (unsigned long)counter->calls, (unsigned long)counter->differ,
               (unsigned long)counter->max_apart, (unsigned long)counter->special_mismatches,
               (unsigned long)counter->errno_mismatches);
    }
}
