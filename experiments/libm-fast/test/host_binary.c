/* Host test of atan2f or fmodf on pairs (y, x): the edge values of cases.h in
 * every combination and against random partners, then random pairs of every
 * class of cases.h.
 *
 *   host_binary <atan2f|fmodf> <max-ulp> <uncertain-file> <random-pairs>
 *
 * atan2f is judged against the host's double atan2 as host_unary.c judges its
 * functions (pairs the double cannot decide go to <uncertain-file> as
 * "atan2f ybits xbits resultbits"), and additionally: atan2f(-y, x) must be
 * -atan2f(y, x) bit for bit, no result may exceed the float nearest to pi, and
 * in the class `halves` (quotients that are exact multiples of 2^-150) the
 * result must be the exactly computed one: the quotient rounded to a multiple
 * of 2^-149 with a half rounding down, because atan t < t.
 * fmodf must equal the host's fmodf bit for bit (a NaN must be 0x7fc00000)
 * and set errno to EDOM exactly for a zero divisor without a NaN argument.
 * Prints one HOST line per class; exit status 1 on any violation. */
#include <errno.h>
#include <inttypes.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>

#include "cases.h"
#include "reference.h"

float lf_atan2f(float y, float x);
float lf_fmodf(float x, float y);

#define EDGE_PARTNERS 2000u
#define HALVES_PAIRS 200000u
#define TALLY_COUNT (PAIR_CLASS_COUNT + 1) /* the last one: edge pairs */

/* Share of the random pairs per class, in thousandths. */
static const uint32_t atan2_share[PAIR_CLASS_COUNT] = {300, 100, 0, 100, 450, 50, 0};
static const uint32_t fmod_share[PAIR_CLASS_COUNT] = {200, 0, 200, 100, 400, 100, 0};

struct tally {
    double max_ulp;
    uint32_t max_ulp_y, max_ulp_x;
    uint64_t pairs, wrong, uncertain, nan_mismatches, zero_mismatches, symmetry_violations,
        range_violations, errno_mismatches, exact_mismatches;
};

struct worker {
    pthread_t thread;
    uint32_t index, count;
    uint64_t random_pairs;
    int is_fmod;
    FILE *uncertain_file;
    struct tally tallies[TALLY_COUNT];
};

static pthread_mutex_t file_lock = PTHREAD_MUTEX_INITIALIZER;

/* atan2f(y, x) for y = +-k 2^-149 (k < 2^10) and x = +-2^j (j < 12), exactly. */
static uint32_t halves_expected(uint32_t y, uint32_t x)
{
    const uint32_t sign = y & 0x80000000u;
    if (x >> 31) {
        return sign | 0x40490fdbu; /* pi - tiny, or pi for y = 0 */
    }
    const uint32_t k = y & 0x7fffffffu;
    const uint32_t j = (x >> 23) - 127;
    const uint32_t remainder = k & ((1u << j) - 1);
    return sign | ((k >> j) + (remainder > (1u << j) / 2));
}

static void check_atan2(struct worker *worker, struct tally *tally, uint32_t y, uint32_t x)
{
    const uint32_t result = to_bits(lf_atan2f(from_bits(y), from_bits(x)));
    const uint32_t mirrored = to_bits(lf_atan2f(from_bits(y ^ 0x80000000u), from_bits(x)));
    const uint32_t magnitude = result & 0x7fffffffu;
    tally->pairs++;
    if (tally == &worker->tallies[PAIR_HALVES]) {
        tally->exact_mismatches += result != halves_expected(y, x);
    }
    if (magnitude <= 0x7f800000u) {
        tally->symmetry_violations += mirrored != (result ^ 0x80000000u);
        tally->range_violations += magnitude > 0x40490fdbu;
    }
    double error;
    switch (judge(result, atan2((double)from_bits(y), (double)from_bits(x)), &error)) {
        case VERDICT_NEAREST:
            break;
        case VERDICT_NOT_NEAREST:
            tally->wrong++;
            break;
        case VERDICT_UNCERTAIN:
            tally->uncertain++;
            pthread_mutex_lock(&file_lock);
            fprintf(worker->uncertain_file, "atan2f %08" PRIx32 " %08" PRIx32 " %08" PRIx32 "\n",
                    y, x, result);
            pthread_mutex_unlock(&file_lock);
            break;
        case VERDICT_NAN_MISMATCH:
            tally->nan_mismatches++;
            break;
        case VERDICT_ZERO_MISMATCH:
            tally->zero_mismatches++;
            break;
    }
    if (error > tally->max_ulp) {
        tally->max_ulp = error;
        tally->max_ulp_y = y;
        tally->max_ulp_x = x;
    }
}

/* The first argument is the dividend: fmodf(y, x) in the (y, x) naming of the pairs. */
static void check_fmod(struct tally *tally, uint32_t y, uint32_t x)
{
    const float dividend = from_bits(y), divisor = from_bits(x);
    errno = 0;
    const uint32_t result = to_bits(lf_fmodf(dividend, divisor));
    const int expected_errno = divisor == 0.0f && !isnan(dividend) ? EDOM : 0;
    tally->errno_mismatches += errno != expected_errno;
    const float reference = fmodf(dividend, divisor);
    const uint32_t expected = isnan(reference) ? 0x7fc00000u : to_bits(reference);
    tally->pairs++;
    if (result != expected) {
        tally->wrong++;
        tally->max_ulp = 1e9; /* any difference is a failure */
        tally->max_ulp_y = y;
        tally->max_ulp_x = x;
    }
}

static void check(struct worker *worker, struct tally *tally, uint32_t y, uint32_t x)
{
    if (worker->is_fmod) {
        check_fmod(tally, y, x);
    } else {
        check_atan2(worker, tally, y, x);
    }
}

static void *run(void *argument)
{
    struct worker *worker = argument;
    struct rng rng = {0x243f6a8885a308d3ull * (worker->index + 1)};
    /* Edge values: worker 0 runs every combination; every worker pairs its
     * share of the edge values with random bit patterns, in both positions. */
    struct tally *edges = &worker->tallies[PAIR_CLASS_COUNT];
    if (worker->index == 0) {
        for (size_t i = 0; i < EDGE_COUNT; i++) {
            for (size_t j = 0; j < EDGE_COUNT; j++) {
                check(worker, edges, edge_values[i], edge_values[j]);
            }
        }
    }
    for (size_t i = worker->index; i < EDGE_COUNT; i += worker->count) {
        for (uint32_t k = 0; k < EDGE_PARTNERS; k++) {
            const uint32_t partner = (uint32_t)rng_next(&rng);
            check(worker, edges, edge_values[i], partner);
            check(worker, edges, partner, edge_values[i]);
        }
    }
    const uint32_t *share = worker->is_fmod ? fmod_share : atan2_share;
    for (int class = 0; class < PAIR_CLASS_COUNT; class++) {
        uint64_t pairs = worker->random_pairs * share[class] / 1000 / worker->count;
        if (class == PAIR_HALVES) {
            pairs = HALVES_PAIRS / worker->count;
        }
        for (uint64_t i = 0; i < pairs; i++) {
            uint32_t y, x;
            pair_case((enum pair_class)class, &rng, &y, &x);
            check(worker, &worker->tallies[class], y, x);
        }
    }
    return NULL;
}

int main(int argc, char **argv)
{
    if (argc != 5) {
        fprintf(stderr, "usage: %s <atan2f|fmodf> <max-ulp> <uncertain-file> <random-pairs>\n",
                argv[0]);
        return 64;
    }
    const int is_fmod = strcmp(argv[1], "fmodf") == 0;
    if (!is_fmod && strcmp(argv[1], "atan2f") != 0) {
        fprintf(stderr, "error: unknown function %s\n", argv[1]);
        return 64;
    }
    const double max_ulp = strtod(argv[2], NULL);
    FILE *uncertain_file = fopen(argv[3], "w");
    if (uncertain_file == NULL) {
        perror(argv[3]);
        return 66;
    }
    const uint64_t random_pairs = strtoull(argv[4], NULL, 0);
    long threads = sysconf(_SC_NPROCESSORS_ONLN);
    if (threads < 1) {
        threads = 1;
    }
    struct worker *workers = calloc((size_t)threads, sizeof *workers);
    if (workers == NULL) {
        return 70;
    }
    for (long t = 0; t < threads; t++) {
        workers[t].index = (uint32_t)t;
        workers[t].count = (uint32_t)threads;
        workers[t].random_pairs = random_pairs;
        workers[t].is_fmod = is_fmod;
        workers[t].uncertain_file = uncertain_file;
        pthread_create(&workers[t].thread, NULL, run, &workers[t]);
    }
    for (long t = 0; t < threads; t++) {
        pthread_join(workers[t].thread, NULL);
    }
    fclose(uncertain_file);
    int failed = 0;
    uint64_t all_pairs = 0;
    for (int class = 0; class < TALLY_COUNT; class++) {
        struct tally total = {0};
        for (long t = 0; t < threads; t++) {
            const struct tally *tally = &workers[t].tallies[class];
            if (tally->max_ulp > total.max_ulp) {
                total.max_ulp = tally->max_ulp;
                total.max_ulp_y = tally->max_ulp_y;
                total.max_ulp_x = tally->max_ulp_x;
            }
            total.pairs += tally->pairs;
            total.wrong += tally->wrong;
            total.uncertain += tally->uncertain;
            total.nan_mismatches += tally->nan_mismatches;
            total.zero_mismatches += tally->zero_mismatches;
            total.symmetry_violations += tally->symmetry_violations;
            total.range_violations += tally->range_violations;
            total.errno_mismatches += tally->errno_mismatches;
            total.exact_mismatches += tally->exact_mismatches;
        }
        if (total.pairs == 0) {
            continue;
        }
        all_pairs += total.pairs;
        const char *name = class < PAIR_CLASS_COUNT ? pair_class_names[class] : "edges";
        if (is_fmod) {
            printf("HOST function=fmodf class=%s pairs=%" PRIu64 " mismatches=%" PRIu64
                   " first_y=0x%08" PRIx32 " first_x=0x%08" PRIx32 " errno_mismatches=%" PRIu64
                   "\n",
                   name, total.pairs, total.wrong, total.max_ulp_y, total.max_ulp_x,
                   total.errno_mismatches);
        } else {
            printf("HOST function=atan2f class=%s pairs=%" PRIu64 " max_ulp=%.6f max_ulp_y=0x%08"
                   PRIx32 " max_ulp_x=0x%08" PRIx32 " not_nearest=%" PRIu64 " uncertain=%" PRIu64
                   " nan_mismatches=%" PRIu64 " zero_mismatches=%" PRIu64
                   " symmetry_violations=%" PRIu64 " range_violations=%" PRIu64
                   " exact_mismatches=%" PRIu64 "\n",
                   name, total.pairs, total.max_ulp, total.max_ulp_y, total.max_ulp_x,
                   total.wrong, total.uncertain, total.nan_mismatches, total.zero_mismatches,
                   total.symmetry_violations, total.range_violations, total.exact_mismatches);
        }
        failed |= total.max_ulp > max_ulp || total.nan_mismatches != 0 ||
                  total.zero_mismatches != 0 || total.symmetry_violations != 0 ||
                  total.range_violations != 0 || total.errno_mismatches != 0 ||
                  total.exact_mismatches != 0;
    }
    printf("HOST function=%s total_pairs=%" PRIu64 "\n", argv[1], all_pairs);
    free(workers);
    return failed;
}
