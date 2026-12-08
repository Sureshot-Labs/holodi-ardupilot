/* One routine (QEMU_FUNCTION, an index into `entries`) over the edge values
 * and every random class of cases.h. Built twice from this one source:
 *
 * rv32, run in QEMU with exact instruction counts (minstret). Per class:
 *   RESULT function=<f> class=<c> inputs=<n> hash=<fnv-1a of all result bits>
 *   QEMU function=<f> class=<c> inputs=<n> differ=<results that are not
 *       newlib's> max_steps=<largest distance to newlib's result, in floats>
 *       special_mismatches=<n> errno_mismatches=<n>
 *       orig_min= orig_mean_x100= orig_max= new_min= new_mean_x100= new_max=
 *   A special mismatch is a pair of results that differ while one of them is
 *   a zero, an infinity or a NaN, or that differ in sign. Instructions are
 *   counted from the routine's first instruction through its `ret`.
 *   The originals are newlib's objects under other names (run.sh renames
 *   their symbols to orig_*); they keep calling RVfplib and the rest of
 *   newlib, so the "orig" side runs no new code. main returns 1 when errno
 *   or a special value differs from newlib's.
 *
 * Host (the routines are lf_<name> there): only the RESULT lines. run.sh
 * compares them with the rv32 run's: equal hashes mean the two builds of the
 * same source return the same bits for every input. */
#include <errno.h>
#include <inttypes.h>
#include <stdio.h>

#include "cases.h"

#ifndef QEMU_FUNCTION
#error "define QEMU_FUNCTION (0..7)"
#endif
#ifndef QEMU_CASES
#define QEMU_CASES 100000u
#endif

#ifdef __riscv
#include "bench_platform.h"
#define NEW(name) name
#define ORIG(name) orig_##name
#else
#define NEW(name) lf_##name
#define ORIG(name) lf_##name /* not called on the host */
#endif

#define DECLARE_UNARY(name)                                                              \
    float NEW(name)(float);                                                              \
    float ORIG(name)(float)
#define DECLARE_BINARY(name)                                                             \
    float NEW(name)(float, float);                                                       \
    float ORIG(name)(float, float)

DECLARE_UNARY(sinf);
DECLARE_UNARY(cosf);
DECLARE_UNARY(tanf);
DECLARE_UNARY(asinf);
DECLARE_UNARY(acosf);
DECLARE_UNARY(atanf);
DECLARE_BINARY(atan2f);
DECLARE_BINARY(fmodf);

typedef void (*any_function)(void);

struct entry {
    const char *name;
    int arguments;
    any_function fast, orig;
};

#define ENTRY(name, arguments)                                                           \
    {                                                                                    \
        #name, arguments, (any_function)NEW(name), (any_function)ORIG(name)              \
    }

static const struct entry entries[] = {
    ENTRY(sinf, 1),  ENTRY(cosf, 1),  ENTRY(tanf, 1),   ENTRY(asinf, 1),
    ENTRY(acosf, 1), ENTRY(atanf, 1), ENTRY(atan2f, 2), ENTRY(fmodf, 2),
};

struct cost {
    uint64_t sum;
    uint32_t calls, min, max;
};

struct tally {
    uint64_t hash;
    uint32_t inputs, differ, max_steps, special_mismatches, errno_mismatches;
    struct cost orig, fast;
};

static int failed;

#ifdef __riscv
/* Soft-float ABI: a float is its bit pattern in an integer register, so every
 * routine can be called through this one type. */
typedef uint32_t (*routine)(uint32_t, uint32_t);

void bench_empty(uint32_t iter); /* harness/rt/crt0.S: one instruction, `ret` */

static uint32_t call_overhead;

/* Instructions between the two counter reads. Never inlined, and the callee
 * is always reached through the pointer: the code around the call is the
 * same for every routine, so it is measured once with an empty routine. */
__attribute__((noinline)) static uint32_t count_call(routine function, uint32_t a, uint32_t b,
                                                     uint32_t *result)
{
    uint32_t start, end;
    __asm__ volatile("csrr %0, minstret" : "=r"(start));
    const uint32_t value = function(a, b);
    __asm__ volatile("csrr %0, minstret" : "=r"(end));
    *result = value;
    return end - start;
}

static uint32_t measured(struct cost *cost, any_function function, uint32_t a, uint32_t b)
{
    uint32_t result;
    const uint32_t instructions = count_call((routine)function, a, b, &result) - call_overhead;
    cost->sum += instructions;
    cost->calls++;
    if (cost->min == 0 || instructions < cost->min) {
        cost->min = instructions;
    }
    if (instructions > cost->max) {
        cost->max = instructions;
    }
    return result;
}

static int is_special(uint32_t bits)
{
    const uint32_t magnitude = bits & 0x7fffffffu;
    return magnitude == 0 || magnitude >= 0x7f800000u;
}

static uint32_t run_one(const struct entry *entry, struct tally *tally, uint32_t a, uint32_t b)
{
    errno = 0;
    const uint32_t expected = measured(&tally->orig, entry->orig, a, b);
    const int expected_errno = errno;
    errno = 0;
    const uint32_t actual = measured(&tally->fast, entry->fast, a, b);
    tally->errno_mismatches += errno != expected_errno;
    if (actual != expected) {
        tally->differ++;
        if (is_special(actual) || is_special(expected) || (actual ^ expected) >> 31) {
            if (tally->special_mismatches++ == 0) {
                printf("QEMU_FIRST_SPECIAL_MISMATCH function=%s a=0x%08" PRIx32 " b=0x%08" PRIx32
                       " orig=0x%08" PRIx32 " new=0x%08" PRIx32 "\n",
                       entry->name, a, b, expected, actual);
            }
        } else {
            const uint32_t steps = actual > expected ? actual - expected : expected - actual;
            if (steps > tally->max_steps) {
                tally->max_steps = steps;
            }
        }
    }
    return actual;
}

static void print_cost(const char *side, const struct cost *cost)
{
    const uint32_t mean_x100 = cost->calls ? (uint32_t)(cost->sum * 100 / cost->calls) : 0;
    printf(" %s_min=%" PRIu32 " %s_mean_x100=%" PRIu32 " %s_max=%" PRIu32, side, cost->min, side,
           mean_x100, side, cost->max);
}

static void report_counts(const struct entry *entry, const char *class,
                          const struct tally *tally)
{
    printf("QEMU function=%s class=%s inputs=%" PRIu32 " differ=%" PRIu32 " max_steps=%" PRIu32
           " special_mismatches=%" PRIu32 " errno_mismatches=%" PRIu32,
           entry->name, class, tally->inputs, tally->differ, tally->max_steps,
           tally->special_mismatches, tally->errno_mismatches);
    print_cost("orig", &tally->orig);
    print_cost("new", &tally->fast);
    printf("\n");
    failed |= tally->special_mismatches != 0 || tally->errno_mismatches != 0;
}
#else
static float argument(uint32_t bits)
{
    float value;
    memcpy(&value, &bits, sizeof value);
    return value;
}

static uint32_t run_one(const struct entry *entry, struct tally *tally, uint32_t a, uint32_t b)
{
    (void)tally;
    if (entry->arguments == 1) {
        return case_bits(((float (*)(float))entry->fast)(argument(a)));
    }
    return case_bits(((float (*)(float, float))entry->fast)(argument(a), argument(b)));
}

static void report_counts(const struct entry *entry, const char *class,
                          const struct tally *tally)
{
    (void)entry;
    (void)class;
    (void)tally;
}
#endif

static void record(const struct entry *entry, struct tally *tally, uint32_t a, uint32_t b)
{
    uint32_t result = run_one(entry, tally, a, b);
    tally->inputs++;
    for (int byte = 0; byte < 4; byte++) {
        tally->hash = (tally->hash ^ (result & 0xff)) * 0x100000001b3ull;
        result >>= 8;
    }
}

static void report(const struct entry *entry, const char *class, const struct tally *tally)
{
    printf("RESULT function=%s class=%s inputs=%" PRIu32 " hash=0x%016" PRIx64 "\n", entry->name,
           class, tally->inputs, tally->hash);
    report_counts(entry, class, tally);
}

#define FNV_OFFSET 0xcbf29ce484222325ull

int main(void)
{
    const struct entry *entry = &entries[QEMU_FUNCTION];
#ifdef __riscv
    bench_platform_init();
    uint32_t ignored;
    call_overhead = count_call((routine)(any_function)bench_empty, 0, 0, &ignored) - 1;
#endif
    struct tally edges = {.hash = FNV_OFFSET};
    for (size_t i = 0; i < EDGE_COUNT; i++) {
        if (entry->arguments == 1) {
            record(entry, &edges, edge_values[i], 0);
            continue;
        }
        for (size_t j = 0; j < EDGE_COUNT; j++) {
            record(entry, &edges, edge_values[i], edge_values[j]);
        }
    }
    report(entry, "edges", &edges);
    const int classes = entry->arguments == 1 ? UNARY_CLASS_COUNT : PAIR_CLASS_COUNT;
    for (int class = 0; class < classes; class++) {
        struct tally tally = {.hash = FNV_OFFSET};
        struct rng rng = {0x9e3779b97f4a7c15ull * (uint64_t)(class + 1)};
        for (uint32_t i = 0; i < QEMU_CASES; i++) {
            if (entry->arguments == 1) {
                record(entry, &tally, unary_case((enum unary_class)class, &rng), 0);
            } else {
                uint32_t y, x;
                pair_case((enum pair_class)class, &rng, &y, &x);
                record(entry, &tally, y, x);
            }
        }
        report(entry, entry->arguments == 1 ? unary_class_names[class] : pair_class_names[class],
               &tally);
    }
    return failed;
}
