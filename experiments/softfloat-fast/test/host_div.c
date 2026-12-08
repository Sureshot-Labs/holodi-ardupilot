/* Host test of src/divsf3_fast.c against the host's float division (IEEE-754,
 * round to nearest even), on all cores.
 *
 *   host_div <uniform pairs> <pairs per structured class>
 *
 * Runs every ordered pair of the edge values (cases.h), then the random
 * classes. A result must be bit-identical to the host's when the host's is
 * not a NaN, and exactly 0x7fc00000 when it is.
 *
 * Also checks, for every one of the 2^23 divisor significands, the bound on
 * the reciprocal that the rounding proof in README.md starts from.
 * Exit status 1 on any mismatch or bound violation. */
#include <inttypes.h>
#include <math.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "cases.h"
#include "divsf3_recip.h"

uint32_t sf_fast_divsf3(uint32_t a, uint32_t b);

struct tally {
    uint64_t pairs;
    uint64_t nan_results;
    uint64_t subnormal_results;
    uint64_t mismatches;
    uint32_t bad_a;
    uint32_t bad_b;
};

struct worker {
    pthread_t thread;
    enum div_class class;
    uint64_t seed;
    uint64_t pairs;
    struct tally tally;
};

/* noinline: the division must happen at run time, in the FPU. */
__attribute__((noinline)) static uint32_t host_divide(uint32_t a, uint32_t b)
{
    float x, y;
    memcpy(&x, &a, sizeof x);
    memcpy(&y, &b, sizeof y);
    const float quotient = x / y;
    uint32_t bits;
    memcpy(&bits, &quotient, sizeof bits);
    return bits;
}

static void check(struct tally *tally, uint32_t a, uint32_t b)
{
    const uint32_t expected = host_divide(a, b);
    const uint32_t actual = sf_fast_divsf3(a, b);
    const uint32_t magnitude = expected & 0x7fffffffu;
    int bad;
    tally->pairs++;
    if (magnitude > 0x7f800000u) {
        tally->nan_results++;
        bad = actual != 0x7fc00000u;
    } else {
        tally->subnormal_results += magnitude != 0 && magnitude < 0x00800000u;
        bad = actual != expected;
    }
    if (bad && tally->mismatches++ == 0) {
        tally->bad_a = a;
        tally->bad_b = b;
    }
}

static void *run(void *argument)
{
    struct worker *worker = argument;
    struct rng rng = {worker->seed};
    for (uint64_t i = 0; i < worker->pairs; i++) {
        uint32_t a, b;
        div_pair(worker->class, &rng, &a, &b);
        check(&worker->tally, a, b);
    }
    return NULL;
}

static int report(const char *name, const struct tally *tally)
{
    printf("DIV_HOST class=%s pairs=%" PRIu64 " nan_results=%" PRIu64 " subnormal_results=%" PRIu64
           " mismatches=%" PRIu64 "\n",
           name, tally->pairs, tally->nan_results, tally->subnormal_results, tally->mismatches);
    if (tally->mismatches != 0) {
        printf("DIV_FIRST_MISMATCH class=%s a=0x%08" PRIx32 " b=0x%08" PRIx32 " expected=0x%08"
               PRIx32 " actual=0x%08" PRIx32 "\n",
               name, tally->bad_a, tally->bad_b, host_divide(tally->bad_a, tally->bad_b),
               sf_fast_divsf3(tally->bad_a, tally->bad_b));
    }
    return tally->mismatches != 0;
}

/* 0 <= 2^54 - r * d <= 2^39 for every 24-bit divisor significand d. */
static int reciprocal_bound(void)
{
    uint64_t violations = 0;
    uint64_t largest_deficit = 0;
    for (uint32_t divisor = 0x800000u; divisor <= 0xffffffu; divisor++) {
        const uint64_t product = (uint64_t)div_reciprocal(divisor << 8) * divisor;
        const uint64_t one = 1ull << 54;
        if (product > one || one - product > (1ull << 39)) {
            violations++;
        } else if (one - product > largest_deficit) {
            largest_deficit = one - product;
        }
    }
    printf("DIV_HOST reciprocal_bound divisors=%u violations=%" PRIu64
           " largest_deficit=%" PRIu64 " allowed=%" PRIu64 "\n",
           0x800000u, violations, largest_deficit, 1ull << 39);
    return violations != 0;
}

int main(int argc, char **argv)
{
    enum { MAX_THREADS = 64 };
    if (argc != 3) {
        fprintf(stderr, "usage: %s <uniform pairs> <pairs per structured class>\n", argv[0]);
        return 64;
    }
    const uint64_t uniform_pairs = strtoull(argv[1], NULL, 10);
    const uint64_t structured_pairs = strtoull(argv[2], NULL, 10);
    long threads = sysconf(_SC_NPROCESSORS_ONLN);
    if (threads < 1) {
        threads = 1;
    }
    if (threads > MAX_THREADS) {
        threads = MAX_THREADS;
    }
    int failed = reciprocal_bound();

    static uint32_t edges[EDGE_CAPACITY];
    const uint32_t edge_count = edge_values(edges);
    struct tally edge_tally = {0};
    for (uint32_t i = 0; i < edge_count; i++) {
        for (uint32_t j = 0; j < edge_count; j++) {
            check(&edge_tally, edges[i], edges[j]);
        }
    }
    printf("DIV_HOST edge_values=%" PRIu32 "\n", edge_count);
    failed |= report("edge_pairs", &edge_tally);

    for (int class = 0; class < DIV_CLASS_COUNT; class++) {
        const uint64_t pairs = class == DIV_UNIFORM ? uniform_pairs : structured_pairs;
        static struct worker workers[MAX_THREADS];
        memset(workers, 0, sizeof workers);
        for (long t = 0; t < threads; t++) {
            workers[t].class = (enum div_class)class;
            workers[t].seed = 0x9e3779b97f4a7c15ull * (uint64_t)(class * MAX_THREADS + t + 1);
            workers[t].pairs = pairs / (uint64_t)threads + (t == 0 ? pairs % (uint64_t)threads : 0);
            if (pthread_create(&workers[t].thread, NULL, run, &workers[t]) != 0) {
                fprintf(stderr, "error: cannot start thread %ld\n", t);
                return 2;
            }
        }
        struct tally total = {0};
        for (long t = 0; t < threads; t++) {
            pthread_join(workers[t].thread, NULL);
            const struct tally *part = &workers[t].tally;
            if (part->mismatches != 0 && total.mismatches == 0) {
                total.bad_a = part->bad_a;
                total.bad_b = part->bad_b;
            }
            total.pairs += part->pairs;
            total.nan_results += part->nan_results;
            total.subnormal_results += part->subnormal_results;
            total.mismatches += part->mismatches;
        }
        failed |= report(div_class_names[class], &total);
    }
    return failed;
}
