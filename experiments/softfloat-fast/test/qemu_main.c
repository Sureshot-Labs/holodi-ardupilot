/* rv32 test, run in QEMU with exact instruction counts (minstret): the
 * replacements against the routines they replace, bit for bit, on the edge
 * values and the random classes of cases.h, with the instructions of every
 * call.
 *
 * The originals are linked under other names (run.sh renames their symbols):
 *   orig_divsf3          RVfplib's __divsf3 (PERFORMANCE variant)
 *   orig_sqrtf           newlib's sqrtf wrapper (sets errno)
 *   orig_ieee754_sqrtf   newlib's __ieee754_sqrtf
 * newlib's two objects keep calling RVfplib for their own arithmetic, with
 * __divsf3 redirected to orig_divsf3: the "orig" side runs no new code.
 *
 * Output, one line per class (instructions per call, from the routine's first
 * instruction through its `ret`):
 *   QEMU_DIV class=<c> pairs=<n> mismatches=<m>
 *       orig_min=<i> orig_mean_x100=<i> orig_max=<i> new_min= new_mean_x100= new_max=
 *   QEMU_SQRT entry=<sqrtf|__ieee754_sqrtf> class=<c> inputs=<n> mismatches=<m>
 *       errno_mismatches=<m> orig_min= ... new_max=
 * main returns 1 on any mismatch. */
#include <errno.h>
#include <inttypes.h>
#include <stdio.h>

#include "bench_platform.h"
#include "cases.h"

#ifndef QEMU_RANDOM_CASES
#define QEMU_RANDOM_CASES 400000u
#endif

/* Soft-float ABI: a float is its bit pattern in an integer register, so every
 * routine under test can be called through this one type. */
typedef uint32_t (*routine)(uint32_t, uint32_t);

uint32_t __divsf3(uint32_t a, uint32_t b);
uint32_t orig_divsf3(uint32_t a, uint32_t b);
float sqrtf(float x);
float __ieee754_sqrtf(float x);
float orig_sqrtf(float x);
float orig_ieee754_sqrtf(float x);
void bench_empty(uint32_t iter); /* harness/rt/crt0.S: one instruction, `ret` */

#define AS_ROUTINE(function) ((routine)(void (*)(void))(function))

struct cost {
    uint64_t sum;
    uint32_t calls;
    uint32_t min;
    uint32_t max;
};

static uint32_t call_overhead;
static int failed;

/* Instructions between the two counter reads. Never inlined, and the callee
 * is always reached through the pointer: the code around the call is the
 * same for every routine, so calibrate() can measure it once. */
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

static void calibrate(void)
{
    uint32_t ignored;
    call_overhead = count_call(AS_ROUTINE(bench_empty), 0, 0, &ignored) - 1;
}

static uint32_t measured(struct cost *cost, routine function, uint32_t a, uint32_t b)
{
    uint32_t result;
    const uint32_t instructions = count_call(function, a, b, &result) - call_overhead;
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

static void print_cost(const char *side, const struct cost *cost)
{
    const uint32_t mean_x100 = cost->calls ? (uint32_t)(cost->sum * 100 / cost->calls) : 0;
    printf(" %s_min=%" PRIu32 " %s_mean_x100=%" PRIu32 " %s_max=%" PRIu32, side, cost->min, side,
           mean_x100, side, cost->max);
}

/* ---- division --------------------------------------------------------- */

struct div_tally {
    struct cost orig;
    struct cost fast;
    uint32_t pairs;
    uint32_t mismatches;
};

static void div_check(struct div_tally *tally, uint32_t a, uint32_t b)
{
    const uint32_t expected = measured(&tally->orig, orig_divsf3, a, b);
    const uint32_t actual = measured(&tally->fast, __divsf3, a, b);
    tally->pairs++;
    if (actual != expected) {
        if (tally->mismatches++ == 0) {
            printf("QEMU_DIV_FIRST_MISMATCH a=0x%08" PRIx32 " b=0x%08" PRIx32 " orig=0x%08" PRIx32
                   " new=0x%08" PRIx32 "\n",
                   a, b, expected, actual);
        }
    }
}

static void div_report(const char *name, const struct div_tally *tally)
{
    printf("QEMU_DIV class=%s pairs=%" PRIu32 " mismatches=%" PRIu32, name, tally->pairs,
           tally->mismatches);
    print_cost("orig", &tally->orig);
    print_cost("new", &tally->fast);
    printf("\n");
    failed |= tally->mismatches != 0;
}

static void div_tests(const uint32_t *edges, uint32_t edge_count)
{
    struct div_tally edge_tally = {0};
    for (uint32_t i = 0; i < edge_count; i++) {
        for (uint32_t j = 0; j < edge_count; j++) {
            div_check(&edge_tally, edges[i], edges[j]);
        }
    }
    div_report("edge_pairs", &edge_tally);
    for (int class = 0; class < DIV_CLASS_COUNT; class++) {
        struct div_tally tally = {0};
        struct rng rng = {0x9e3779b97f4a7c15ull * (uint64_t)(class + 1)};
        for (uint32_t i = 0; i < QEMU_RANDOM_CASES; i++) {
            uint32_t a, b;
            div_pair((enum div_class)class, &rng, &a, &b);
            div_check(&tally, a, b);
        }
        div_report(div_class_names[class], &tally);
    }
}

/* ---- square root ------------------------------------------------------- */

struct sqrt_tally {
    struct cost orig;
    struct cost fast;
    uint32_t inputs;
    uint32_t mismatches;
    uint32_t errno_mismatches;
};

struct sqrt_entry {
    const char *name;
    routine orig;
    routine fast;
};

static void sqrt_check(struct sqrt_tally *tally, const struct sqrt_entry *entry, uint32_t input)
{
    errno = 0;
    const uint32_t expected = measured(&tally->orig, entry->orig, input, 0);
    const int expected_errno = errno;
    errno = 0;
    const uint32_t actual = measured(&tally->fast, entry->fast, input, 0);
    const int actual_errno = errno;
    tally->inputs++;
    tally->errno_mismatches += actual_errno != expected_errno;
    if (actual != expected) {
        if (tally->mismatches++ == 0) {
            printf("QEMU_SQRT_FIRST_MISMATCH entry=%s input=0x%08" PRIx32 " orig=0x%08" PRIx32
                   " new=0x%08" PRIx32 "\n",
                   entry->name, input, expected, actual);
        }
    }
}

static void sqrt_report(const struct sqrt_entry *entry, const char *name,
                        const struct sqrt_tally *tally)
{
    printf("QEMU_SQRT entry=%s class=%s inputs=%" PRIu32 " mismatches=%" PRIu32
           " errno_mismatches=%" PRIu32,
           entry->name, name, tally->inputs, tally->mismatches, tally->errno_mismatches);
    print_cost("orig", &tally->orig);
    print_cost("new", &tally->fast);
    printf("\n");
    failed |= tally->mismatches != 0 || tally->errno_mismatches != 0;
}

static void sqrt_tests(const uint32_t *edges, uint32_t edge_count)
{
    const struct sqrt_entry entries[2] = {
        {"sqrtf", AS_ROUTINE(orig_sqrtf), AS_ROUTINE(sqrtf)},
        {"__ieee754_sqrtf", AS_ROUTINE(orig_ieee754_sqrtf), AS_ROUTINE(__ieee754_sqrtf)},
    };
    for (uint32_t e = 0; e < 2; e++) {
        struct sqrt_tally edge_tally = {0};
        for (uint32_t i = 0; i < edge_count; i++) {
            sqrt_check(&edge_tally, &entries[e], edges[i]);
        }
        sqrt_report(&entries[e], "edge_values", &edge_tally);
        for (int class = 0; class < SQRT_CLASS_COUNT; class++) {
            struct sqrt_tally tally = {0};
            struct rng rng = {0xd1b54a32d192ed03ull * (uint64_t)(class + 1)};
            for (uint32_t i = 0; i < QEMU_RANDOM_CASES; i++) {
                sqrt_check(&tally, &entries[e], sqrt_operand((enum sqrt_class)class, &rng));
            }
            sqrt_report(&entries[e], sqrt_class_names[class], &tally);
        }
    }
}

int main(void)
{
    static uint32_t edges[EDGE_CAPACITY];
    const uint32_t edge_count = edge_values(edges);
    bench_platform_init();
    calibrate();
    printf("QEMU edge_values=%" PRIu32 " random_cases_per_class=%u call_overhead=%" PRIu32 "\n",
           edge_count, QEMU_RANDOM_CASES, call_overhead);
    div_tests(edges, edge_count);
    sqrt_tests(edges, edge_count);
    printf("QEMU result=%s\n", failed ? "FAIL" : "PASS");
    return failed;
}
