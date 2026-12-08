/* Host test of atan2f or fmodf on structured sets of pairs (test/host_binary.c
 * has the random ones). The two-argument functions cannot be run on all 2^64
 * pairs; this runs every pair of the sets that the code paths depend on.
 *
 *   host_pairs <atan2f|fmodf> <max-ulp> <uncertain-file> [stride]
 *
 * What atan2f(y, x) depends on, from src/lf_atan.c: zeros, infinities and NaNs
 * are answered from a table of constants; every other pair goes through
 * atan2_finite(sign of y, sign of x, steep, numerator, denominator, shift),
 * where numerator and denominator are the 24-bit significands of the smaller
 * and the larger magnitude and shift is the difference of their exponents (a
 * subnormal is normalised first: a significand with trailing zeros and an
 * exponent below 1). The exponents themselves do not enter. That is 2 + 1 +
 * 23 + 23 + 9 bits, too many to run, so:
 *
 *   mantissa   one argument's significand fixed (6 values), the other's all
 *              2^23, for 97 exponent differences (every one of -40..40, then
 *              48, 56, 63, 64, 65, 100, 126, 150 either way) and both signs of
 *              x. With the fixed significand 1.0 the quotient
 *              takes every 24-bit significand: the kernel atan_unit sees every
 *              quotient a power-of-two divisor can produce, at every shift.
 *   exponents  every pair of the 277 magnitudes 2^-149 .. 2^127 (all 254
 *              normal exponents and the 23 subnormal positions) times 32 x 32
 *              significands (boundary patterns), both signs of x.
 *   subnormal  one argument every subnormal and every float of the lowest
 *              normal exponent (2^24 - 1 values), the other one of 24 values.
 *   special    zeros, infinities, eight NaNs against each other and against 1,662
 *              finite values, both orders, judged by C99 Annex F written out
 *              here (not by the host's libm).
 *
 * Every atan2f result is judged against the host's double atan2 as in
 * host_binary.c (pairs the double cannot decide go to <uncertain-file> for
 * tools/resolve.py). A quotient that is exactly half way between two
 * subnormals is decided here in integers: the result must be the lower one
 * (atan t < t). Also checked per pair: atan2f(-y, x) = -atan2f(y, x) bit for
 * bit, no result above the float nearest to pi, errno untouched.
 *
 * fmodf(x, y) is exact, so every result must equal the host's fmodf bit for
 * bit (a NaN must be 0x7fc00000), with errno = EDOM exactly for a zero
 * divisor without a NaN argument. Same sweeps (mantissa: 45 exponent
 * differences), and in addition:
 *
 *   divisor    every one of the 2^32 dividends for the divisors ArduPilot
 *              wraps angles with: 2 pi, 360, 36000, and 1.
 *
 * [stride] > 1 runs every stride-th value of the inner loop of the mantissa,
 * subnormal and divisor sweeps (for a quick run and for the mutants).
 * Prints one PAIRS line per sweep; exit status 1 on any violation. */
#include <errno.h>
#include <inttypes.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>

#include "reference.h"

float lf_atan2f(float y, float x);
float lf_fmodf(float x, float y);

#define SIGN 0x80000000u
#define INF 0x7f800000u
#define QUIET_NAN 0x7fc00000u
#define PI_BITS 0x40490fdbu
#define LEVELS 277 /* 2^-149 .. 2^127 */

enum sweep { SWEEP_MANTISSA, SWEEP_EXPONENTS, SWEEP_SUBNORMAL, SWEEP_SPECIAL, SWEEP_DIVISOR,
             SWEEP_COUNT };
static const char *const sweep_names[SWEEP_COUNT] = {"mantissa", "exponents", "subnormal",
                                                     "special", "divisor"};

struct job {
    enum sweep sweep;
    uint32_t fixed_is_second; /* mantissa, subnormal: the fixed argument is the second one */
    uint32_t value;           /* fixed fraction or bits, level, divisor */
    int32_t delta;            /* mantissa: exponent of the swept minus the fixed argument */
    uint32_t second_sign;     /* sign bit given to the second argument */
};

struct tally {
    double max_ulp;
    uint32_t max_ulp_a, max_ulp_b, first_a, first_b;
    uint64_t pairs, not_nearest, uncertain, exact_ties, mismatches, nan_mismatches,
        zero_mismatches, symmetry_violations, range_violations, errno_mismatches,
        annex_f_mismatches;
};

struct worker {
    pthread_t thread;
    struct tally tallies[SWEEP_COUNT];
};

static struct job *jobs;
static size_t job_count;
static atomic_size_t next_job;
static int is_fmod;
static uint32_t stride = 1;
static FILE *uncertain_file;
static pthread_mutex_t file_lock = PTHREAD_MUTEX_INITIALIZER;

/* Fractions (the 23 bits below the leading one) with every kind of boundary:
 * all zeros, all ones, single bits at either end, half, alternating, pi. */
static const uint32_t fractions[32] = {
    0x000000, 0x000001, 0x000002, 0x000003, 0x7fffff, 0x7ffffe, 0x7ffffd, 0x400000,
    0x400001, 0x3fffff, 0x200000, 0x600000, 0x100000, 0x700000, 0x555555, 0x2aaaaa,
    0x333333, 0x4ccccc, 0x490fdb, 0x490fda, 0x16cbe4, 0x000fff, 0x7ff000, 0x0000ff,
    0x7fff00, 0x3504f3, 0x5db3d7, 0x1e3779, 0x6a09e6, 0x0f0f0f, 0x70f0f0, 0x123456,
};
static const uint32_t fixed_fractions[6] = {0x000000, 0x7fffff, 0x490fdb,
                                            0x000001, 0x555555, 0x400000};
static const uint32_t fixed_small[24] = {
    0x00000001, 0x00000002, 0x00000003, 0x00000007, 0x00000100, 0x00001001,
    0x00400000, 0x003fffff, 0x00555555, 0x007ffffe, 0x007fffff, 0x00800000,
    0x00800001, 0x00c90fdb, 0x00ffffff, 0x01000000, 0x01800000, 0x0c800000,
    0x3f800000, 0x40490fdb, 0x7f7fffff, 0x00000005, 0x002aaaaa, 0x00000555,
};
static const uint32_t divisors[4] = {0x40c90fdbu, 0x43b40000u, 0x470ca000u, 0x3f800000u};
static const uint32_t special_values[] = {
    0x00000000u, SIGN, INF, SIGN | INF, QUIET_NAN, SIGN | QUIET_NAN, 0x7f800001u,
    0xff800001u, 0x7fffffffu, 0xffffffffu, 0x7fa00000u, 0x7fbfffffu,
};
#define SPECIAL_COUNT (sizeof special_values / sizeof special_values[0])

/* The float (1 + fraction 2^-23) 2^(level - 149), cut to the bits a subnormal has. */
static uint32_t level_value(uint32_t level, uint32_t fraction)
{
    if (level >= 23) {
        return ((level - 22) << 23) | fraction;
    }
    return (0x00800000u | fraction) >> (23 - level);
}

static void note_first(struct tally *tally, uint32_t a, uint32_t b)
{
    if (tally->first_a == 0 && tally->first_b == 0) {
        tally->first_a = a;
        tally->first_b = b;
    }
}

/* C99 F.9.1.4 for a pair with a zero, an infinity or a NaN in it. */
static uint32_t annex_f_atan2(uint32_t y, uint32_t x)
{
    const uint32_t ay = y & ~SIGN, ax = x & ~SIGN, sign = y & SIGN, x_negative = x >> 31;
    if (ay > INF || ax > INF) {
        return QUIET_NAN;
    }
    if (ay == 0) {
        return sign | (x_negative ? PI_BITS : 0); /* x = +-0 and +-inf included */
    }
    if (ax == 0) {
        return sign | 0x3fc90fdbu;
    }
    if (ay == INF) {
        return sign | (ax != INF ? 0x3fc90fdbu : x_negative ? 0x4016cbe4u : 0x3f490fdbu);
    }
    return sign | (x_negative ? PI_BITS : 0); /* finite y, infinite x */
}

/* C99 F.9.7.1 (and 7.12.10.1) for such a pair; *domain_error says whether
 * newlib sets errno (zero divisor, no NaN). */
static uint32_t annex_f_fmod(uint32_t x, uint32_t y, int *domain_error)
{
    const uint32_t ax = x & ~SIGN, ay = y & ~SIGN;
    *domain_error = ay == 0 && ax <= INF;
    if (ax > INF || ay > INF || ax == INF || ay == 0) {
        return QUIET_NAN;
    }
    return x; /* zero dividend, or finite dividend and infinite divisor */
}

/* Integer significand and exponent of a finite non-zero magnitude: m 2^e. */
static uint32_t integer_significand(uint32_t magnitude, int32_t *exponent)
{
    if (magnitude < 0x00800000u) {
        *exponent = -149;
        return magnitude;
    }
    *exponent = (int32_t)(magnitude >> 23) - 150;
    return (magnitude & 0x007fffffu) | 0x00800000u;
}

/* For x > 0: when |y| / x is exactly an odd multiple of 2^-150 below 2^-126,
 * the exact result lies just below that tie and rounds to the multiple of
 * 2^-149 below it: returns 1 with it in *expected. */
static int exact_tie(uint32_t y, uint32_t x, uint32_t *expected)
{
    int32_t ey, ex;
    const uint32_t my = integer_significand(y & ~SIGN, &ey), mx = integer_significand(x, &ex);
    const int32_t scale = ey - ex + 150; /* quotient = my / mx 2^scale half-ulps */
    if (scale < -24 || scale > 26) {
        return 0;
    }
    const uint64_t numerator = scale >= 0 ? (uint64_t)my << scale : my;
    const uint64_t denominator = scale >= 0 ? mx : (uint64_t)mx << -scale;
    const uint64_t halves = numerator / denominator;
    if (numerator % denominator != 0 || (halves & 1) == 0 || halves >= (1u << 24)) {
        return 0;
    }
    *expected = (y & SIGN) | (uint32_t)(halves >> 1);
    return 1;
}

static void check_atan2(struct tally *tally, uint32_t y, uint32_t x)
{
    errno = 0;
    const uint32_t result = to_bits(lf_atan2f(from_bits(y), from_bits(x)));
    const uint32_t mirrored = to_bits(lf_atan2f(from_bits(y ^ SIGN), from_bits(x)));
    const uint32_t magnitude = result & ~SIGN, ay = y & ~SIGN, ax = x & ~SIGN;
    tally->pairs++;
    int bad = errno != 0;
    tally->errno_mismatches += errno != 0;
    if (magnitude <= INF) {
        tally->symmetry_violations += mirrored != (result ^ SIGN);
        tally->range_violations += magnitude > PI_BITS;
        bad |= mirrored != (result ^ SIGN) || magnitude > PI_BITS;
    }
    if (ay == 0 || ax == 0 || ay >= INF || ax >= INF) {
        const int wrong = result != annex_f_atan2(y, x);
        tally->annex_f_mismatches += wrong;
        if (bad || wrong) {
            note_first(tally, y, x);
        }
        return;
    }
    uint32_t expected;
    double error = 0.0;
    if (x >> 31 == 0 && exact_tie(y, x, &expected)) {
        tally->exact_ties++;
        tally->mismatches += result != expected;
        bad |= result != expected;
    } else {
        switch (judge(result, atan2((double)from_bits(y), (double)from_bits(x)), &error)) {
            case VERDICT_NEAREST:
                break;
            case VERDICT_NOT_NEAREST:
                tally->not_nearest++;
                break;
            case VERDICT_UNCERTAIN:
                tally->uncertain++;
                pthread_mutex_lock(&file_lock);
                fprintf(uncertain_file, "atan2f %08" PRIx32 " %08" PRIx32 " %08" PRIx32 "\n", y,
                        x, result);
                pthread_mutex_unlock(&file_lock);
                break;
            case VERDICT_NAN_MISMATCH:
                tally->nan_mismatches++;
                bad = 1;
                break;
            case VERDICT_ZERO_MISMATCH:
                tally->zero_mismatches++;
                bad = 1;
                break;
        }
    }
    if (error > tally->max_ulp) {
        tally->max_ulp = error;
        tally->max_ulp_a = y;
        tally->max_ulp_b = x;
    }
    if (bad) {
        note_first(tally, y, x);
    }
}

static void check_fmod(struct tally *tally, uint32_t x, uint32_t y)
{
    const float dividend = from_bits(x), divisor = from_bits(y);
    const uint32_t ax = x & ~SIGN, ay = y & ~SIGN;
    errno = 0;
    const uint32_t result = to_bits(lf_fmodf(dividend, divisor));
    const int errno_set = errno != 0;
    int wrong;
    tally->pairs++;
    if (ax == 0 || ay == 0 || ax >= INF || ay >= INF) {
        int domain_error;
        wrong = result != annex_f_fmod(x, y, &domain_error);
        tally->annex_f_mismatches += wrong;
        tally->errno_mismatches += errno_set != domain_error || (errno_set && errno != EDOM);
        wrong |= errno_set != domain_error;
    } else {
        wrong = result != to_bits(fmodf(dividend, divisor));
        tally->mismatches += wrong;
        tally->errno_mismatches += errno_set;
        wrong |= errno_set;
    }
    if (wrong) {
        note_first(tally, x, y);
    }
}

/* (a, b) is (y, x) for atan2f and (x, y) for fmodf: the functions' own order. */
static void check(struct tally *tally, uint32_t a, uint32_t b)
{
    if (is_fmod) {
        check_fmod(tally, a, b);
    } else {
        check_atan2(tally, a, b);
    }
}

static void check_ordered(struct tally *tally, const struct job *job, uint32_t swept,
                          uint32_t fixed)
{
    if (job->fixed_is_second) {
        check(tally, swept, fixed | job->second_sign);
    } else {
        check(tally, fixed, swept | job->second_sign);
    }
}

static void run_job(struct worker *worker, const struct job *job)
{
    struct tally *tally = &worker->tallies[job->sweep];
    switch (job->sweep) {
        case SWEEP_MANTISSA: {
            const uint32_t fixed_exponent = (uint32_t)(127 - job->delta / 2);
            const uint32_t fixed = (fixed_exponent << 23) | job->value;
            const uint32_t swept = (uint32_t)((int32_t)fixed_exponent + job->delta) << 23;
            for (uint32_t fraction = 0; fraction < (1u << 23); fraction += stride) {
                check_ordered(tally, job, swept | fraction, fixed);
            }
            break;
        }
        case SWEEP_EXPONENTS:
            for (uint32_t level = 0; level < LEVELS; level++) {
                for (uint32_t i = 0; i < 32 * 32; i++) {
                    const uint32_t a = level_value(job->value, fractions[i >> 5]);
                    const uint32_t b = level_value(level, fractions[i & 31]);
                    check(tally, a, b);
                    check(tally, a, b | SIGN);
                    if (is_fmod) { /* atan2f mirrors y itself */
                        check(tally, a | SIGN, b);
                        check(tally, a | SIGN, b | SIGN);
                    }
                }
            }
            break;
        case SWEEP_SUBNORMAL:
            for (uint32_t swept = 1; swept < (1u << 24); swept += stride) {
                check_ordered(tally, job, swept, job->value);
            }
            break;
        case SWEEP_SPECIAL:
            for (size_t i = 0; i < SPECIAL_COUNT; i++) {
                for (size_t j = 0; j < SPECIAL_COUNT; j++) {
                    check(tally, special_values[i], special_values[j]);
                }
                for (uint32_t k = 0; k < LEVELS * 6; k++) {
                    const uint32_t finite =
                        level_value(k / 6, fractions[4 * (k % 3)]) | (k % 6 >= 3 ? SIGN : 0);
                    check(tally, special_values[i], finite);
                    check(tally, finite, special_values[i]);
                }
            }
            break;
        default:
            for (uint32_t low = 0; low < (1u << 24); low += stride) {
                check(tally, (uint32_t)job->delta << 24 | low, job->value);
            }
            break;
    }
}

static void *run(void *argument)
{
    struct worker *worker = argument;
    for (;;) {
        const size_t index = atomic_fetch_add(&next_job, 1);
        if (index >= job_count) {
            return NULL;
        }
        run_job(worker, &jobs[index]);
    }
}

static void add_job(struct job job)
{
    jobs[job_count++] = job;
}

static void make_jobs(void)
{
    static const int32_t far_deltas[] = {48, 56, 63, 64, 65, 100, 126, 150};
    int32_t deltas[128];
    size_t delta_count = 0;
    for (int32_t delta = is_fmod ? -1 : -40; delta <= 40; delta++) {
        deltas[delta_count++] = delta;
    }
    for (size_t i = 0; i < (is_fmod ? 3u : 8u); i++) {
        /* fmodf: 64, 100, 150 (the cost of a pair grows with the difference). */
        const int32_t delta = is_fmod ? far_deltas[i == 0 ? 3 : i == 1 ? 5 : 7] : far_deltas[i];
        deltas[delta_count++] = delta;
        if (!is_fmod) {
            deltas[delta_count++] = -delta;
        }
    }
    jobs = calloc(2 * 6 * delta_count * 2 + LEVELS + 2 * 24 * 2 + 1 + 4 * 256, sizeof *jobs);
    if (jobs == NULL) {
        exit(70);
    }
    for (uint32_t second = 0; second < 2; second++) {
        for (uint32_t sign = 0; sign < 2; sign++) {
            for (size_t f = 0; f < 6; f++) {
                for (size_t d = 0; d < delta_count; d++) {
                    /* fmodf(x, y): the list holds the exponent of x minus that of y. */
                    const int32_t delta = is_fmod && !second ? -deltas[d] : deltas[d];
                    add_job((struct job){SWEEP_MANTISSA, second, fixed_fractions[f], delta,
                                         sign << 31});
                }
            }
            for (size_t v = 0; v < 24; v++) {
                add_job((struct job){SWEEP_SUBNORMAL, second, fixed_small[v], 0, sign << 31});
            }
        }
    }
    for (uint32_t level = 0; level < LEVELS; level++) {
        add_job((struct job){SWEEP_EXPONENTS, 0, level, 0, 0});
    }
    add_job((struct job){SWEEP_SPECIAL, 0, 0, 0, 0});
    for (size_t d = 0; is_fmod && d < 4; d++) {
        for (int32_t high = 0; high < 256; high++) {
            add_job((struct job){SWEEP_DIVISOR, 0, divisors[d], high, 0});
        }
    }
}

static int report(const struct worker *workers, long threads, double max_ulp)
{
    int failed = 0;
    for (int sweep = 0; sweep < SWEEP_COUNT; sweep++) {
        struct tally total = {0};
        for (long t = 0; t < threads; t++) {
            const struct tally *tally = &workers[t].tallies[sweep];
            if (tally->max_ulp > total.max_ulp) {
                total.max_ulp = tally->max_ulp;
                total.max_ulp_a = tally->max_ulp_a;
                total.max_ulp_b = tally->max_ulp_b;
            }
            if (tally->first_a != 0 || tally->first_b != 0) {
                total.first_a = tally->first_a;
                total.first_b = tally->first_b;
            }
            total.pairs += tally->pairs;
            total.not_nearest += tally->not_nearest;
            total.uncertain += tally->uncertain;
            total.exact_ties += tally->exact_ties;
            total.mismatches += tally->mismatches;
            total.nan_mismatches += tally->nan_mismatches;
            total.zero_mismatches += tally->zero_mismatches;
            total.symmetry_violations += tally->symmetry_violations;
            total.range_violations += tally->range_violations;
            total.errno_mismatches += tally->errno_mismatches;
            total.annex_f_mismatches += tally->annex_f_mismatches;
        }
        if (total.pairs == 0) {
            continue;
        }
        if (is_fmod) {
            printf("PAIRS function=fmodf sweep=%s pairs=%" PRIu64 " mismatches=%" PRIu64
                   " annex_f_mismatches=%" PRIu64 " errno_mismatches=%" PRIu64
                   " first_x=0x%08" PRIx32 " first_y=0x%08" PRIx32 "\n",
                   sweep_names[sweep], total.pairs, total.mismatches, total.annex_f_mismatches,
                   total.errno_mismatches, total.first_a, total.first_b);
        } else {
            printf("PAIRS function=atan2f sweep=%s pairs=%" PRIu64 " max_ulp=%.6f max_ulp_y=0x%08"
                   PRIx32 " max_ulp_x=0x%08" PRIx32 " not_nearest=%" PRIu64 " uncertain=%" PRIu64
                   " exact_ties=%" PRIu64 " tie_mismatches=%" PRIu64 " nan_mismatches=%" PRIu64
                   " zero_mismatches=%" PRIu64 " annex_f_mismatches=%" PRIu64
                   " symmetry_violations=%" PRIu64 " range_violations=%" PRIu64
                   " errno_set=%" PRIu64 " first_y=0x%08" PRIx32 " first_x=0x%08" PRIx32 "\n",
                   sweep_names[sweep], total.pairs, total.max_ulp, total.max_ulp_a,
                   total.max_ulp_b, total.not_nearest, total.uncertain, total.exact_ties,
                   total.mismatches, total.nan_mismatches, total.zero_mismatches,
                   total.annex_f_mismatches, total.symmetry_violations, total.range_violations,
                   total.errno_mismatches, total.first_a, total.first_b);
        }
        failed |= total.max_ulp > max_ulp || total.mismatches != 0 || total.nan_mismatches != 0 ||
                  total.zero_mismatches != 0 || total.symmetry_violations != 0 ||
                  total.range_violations != 0 || total.errno_mismatches != 0 ||
                  total.annex_f_mismatches != 0;
    }
    return failed;
}

int main(int argc, char **argv)
{
    if (argc != 4 && argc != 5) {
        fprintf(stderr, "usage: %s <atan2f|fmodf> <max-ulp> <uncertain-file> [stride]\n",
                argv[0]);
        return 64;
    }
    is_fmod = strcmp(argv[1], "fmodf") == 0;
    if (!is_fmod && strcmp(argv[1], "atan2f") != 0) {
        fprintf(stderr, "error: unknown function %s\n", argv[1]);
        return 64;
    }
    const double max_ulp = strtod(argv[2], NULL);
    uncertain_file = fopen(argv[3], "w");
    if (uncertain_file == NULL) {
        perror(argv[3]);
        return 66;
    }
    if (argc == 5) {
        stride = (uint32_t)strtoul(argv[4], NULL, 0);
        if (stride == 0) {
            fprintf(stderr, "error: the stride must be at least 1\n");
            return 64;
        }
    }
    make_jobs();
    long threads = sysconf(_SC_NPROCESSORS_ONLN);
    if (threads < 1) {
        threads = 1;
    }
    struct worker *workers = calloc((size_t)threads, sizeof *workers);
    if (workers == NULL) {
        return 70;
    }
    for (long t = 0; t < threads; t++) {
        pthread_create(&workers[t].thread, NULL, run, &workers[t]);
    }
    for (long t = 0; t < threads; t++) {
        pthread_join(workers[t].thread, NULL);
    }
    fclose(uncertain_file);
    const int failed = report(workers, threads, max_ulp);
    free(workers);
    free(jobs);
    return failed;
}
