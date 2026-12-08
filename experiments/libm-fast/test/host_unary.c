/* Host test of one single-argument routine over float bit patterns, against
 * the host's double-precision libm.
 *
 *   host_unary <sinf|cosf|tanf|asinf|acosf|atanf> <max-ulp> <uncertain-file>
 *              [<first-bits> <count> [<stride>]]
 *
 * The patterns first, first + stride, ... (count of them, sign bit clear;
 * default: all 2^31) are run with both signs, so the default covers all 2^32
 * inputs. Per input:
 *   - a NaN reference requires the result 0x7fc00000, anything else a non-NaN;
 *   - the error in units of the last place of the exact result, measured in
 *     double (good to about 2^-28 ulp);
 *   - whether the result is the float nearest to the reference. When the
 *     reference is within 2^-24 ulp of the middle between two floats the
 *     double cannot decide: the input goes to <uncertain-file> ("name xbits 0
 *     resultbits" per line) for tools/resolve.py, which decides it exactly;
 *   - odd or even symmetry, bit for bit; errno (EDOM exactly for asinf/acosf
 *     of |x| > 1); monotonicity against the previous pattern where the
 *     function is monotonic.
 * Prints one HOST line; exit status 1 when a NaN, zero-sign, symmetry or errno
 * check fails or the largest error exceeds <max-ulp>. */
#include <errno.h>
#include <inttypes.h>
#include <math.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "reference.h"

float lf_sinf(float x);
float lf_cosf(float x);
float lf_tanf(float x);
float lf_asinf(float x);
float lf_acosf(float x);
float lf_atanf(float x);

enum symmetry { SYMMETRY_ODD, SYMMETRY_EVEN, SYMMETRY_NONE };

struct function {
    const char *name;
    float (*routine)(float);
    double (*reference)(double);
    enum symmetry symmetry;
    int direction;           /* +1 increasing, -1 decreasing on [0, monotonic_last] */
    uint32_t monotonic_last; /* bits of the last positive x of the monotonic range */
    int domain_error;        /* errno = EDOM for |x| > 1 */
};

#define HALF_PI_BELOW 0x3fc90fdau /* the largest float below pi/2 */

static const struct function functions[] = {
    {"sinf", lf_sinf, sin, SYMMETRY_ODD, 1, HALF_PI_BELOW, 0},
    {"cosf", lf_cosf, cos, SYMMETRY_EVEN, -1, HALF_PI_BELOW, 0},
    {"tanf", lf_tanf, tan, SYMMETRY_ODD, 1, HALF_PI_BELOW, 0},
    {"asinf", lf_asinf, asin, SYMMETRY_ODD, 1, 0x3f800000u, 1},
    {"acosf", lf_acosf, acos, SYMMETRY_NONE, -1, 0x3f800000u, 1},
    {"atanf", lf_atanf, atan, SYMMETRY_ODD, 1, 0x7f800000u, 0},
};

struct tally {
    const struct function *function;
    uint32_t first, count, stride;
    FILE *uncertain_file;
    pthread_t thread;
    double max_ulp;
    uint32_t max_ulp_at;
    uint64_t inputs, wrong, uncertain, nan_mismatches, zero_mismatches, symmetry_violations,
        errno_mismatches, monotonic_violations;
};

static pthread_mutex_t file_lock = PTHREAD_MUTEX_INITIALIZER;

/* Checks one input against the reference; returns the routine's result bits. */
static uint32_t check(struct tally *tally, uint32_t x_bits)
{
    const struct function *function = tally->function;
    const float x = from_bits(x_bits);
    errno = 0;
    const uint32_t result = to_bits(function->routine(x));
    const int expected_errno = function->domain_error && fabsf(x) > 1.0f ? EDOM : 0;
    tally->errno_mismatches += errno != expected_errno;
    tally->inputs++;
    double error;
    switch (judge(result, function->reference((double)x), &error)) {
        case VERDICT_NEAREST:
            break;
        case VERDICT_NOT_NEAREST:
            tally->wrong++;
            break;
        case VERDICT_UNCERTAIN:
            tally->uncertain++;
            pthread_mutex_lock(&file_lock);
            fprintf(tally->uncertain_file, "%s %08" PRIx32 " 0 %08" PRIx32 "\n", function->name,
                    x_bits, result);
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
        tally->max_ulp_at = x_bits;
    }
    return result;
}

static void *run(void *argument)
{
    struct tally *tally = argument;
    const struct function *function = tally->function;
    uint32_t previous = 0;
    int have_previous = 0;
    if (tally->first >= tally->stride && tally->first - tally->stride <= function->monotonic_last) {
        previous = to_bits(function->routine(from_bits(tally->first - tally->stride)));
        have_previous = 1;
    }
    for (uint32_t i = 0; i < tally->count; i++) {
        const uint32_t x_bits = tally->first + i * tally->stride;
        const uint32_t positive = check(tally, x_bits);
        const uint32_t negative = check(tally, x_bits | 0x80000000u);
        if ((positive & 0x7fffffffu) > 0x7f800000u) {
            /* NaN: one bit pattern for both signs (checked in check()). */
        } else if (function->symmetry == SYMMETRY_ODD) {
            tally->symmetry_violations += negative != (positive ^ 0x80000000u);
        } else if (function->symmetry == SYMMETRY_EVEN) {
            tally->symmetry_violations += negative != positive;
        }
        if (x_bits <= function->monotonic_last) {
            /* Results are non-negative here: their bit patterns order like their values. */
            if (have_previous) {
                tally->monotonic_violations +=
                    function->direction > 0 ? positive < previous : positive > previous;
            }
            previous = positive;
            have_previous = 1;
        }
    }
    return NULL;
}

int main(int argc, char **argv)
{
    if (argc != 4 && argc != 6 && argc != 7) {
        fprintf(stderr,
                "usage: %s <function> <max-ulp> <uncertain-file> [<first> <count> [<stride>]]\n",
                argv[0]);
        return 64;
    }
    const struct function *function = NULL;
    for (size_t i = 0; i < sizeof functions / sizeof functions[0]; i++) {
        if (strcmp(argv[1], functions[i].name) == 0) {
            function = &functions[i];
        }
    }
    if (function == NULL) {
        fprintf(stderr, "error: unknown function %s\n", argv[1]);
        return 64;
    }
    const double max_ulp = strtod(argv[2], NULL);
    FILE *uncertain_file = fopen(argv[3], "w");
    if (uncertain_file == NULL) {
        perror(argv[3]);
        return 66;
    }
    uint64_t first = 0, count = 1ull << 31, stride = 1;
    if (argc >= 6) {
        first = strtoull(argv[4], NULL, 0);
        count = strtoull(argv[5], NULL, 0);
    }
    if (argc == 7) {
        stride = strtoull(argv[6], NULL, 0);
    }
    if (stride == 0 || first + (count - 1) * stride >= 1ull << 31) {
        fprintf(stderr, "error: the range leaves the patterns with the sign bit clear\n");
        return 64;
    }
    long threads = sysconf(_SC_NPROCESSORS_ONLN);
    if (threads < 1) {
        threads = 1;
    }
    if ((uint64_t)threads > count) {
        threads = 1;
    }
    struct tally *tallies = calloc((size_t)threads, sizeof *tallies);
    if (tallies == NULL) {
        return 70;
    }
    for (long t = 0; t < threads; t++) {
        const uint64_t begin = count * (uint64_t)t / (uint64_t)threads;
        const uint64_t end = count * (uint64_t)(t + 1) / (uint64_t)threads;
        tallies[t].function = function;
        tallies[t].first = (uint32_t)(first + begin * stride);
        tallies[t].count = (uint32_t)(end - begin);
        tallies[t].stride = (uint32_t)stride;
        tallies[t].uncertain_file = uncertain_file;
        pthread_create(&tallies[t].thread, NULL, run, &tallies[t]);
    }
    struct tally total = {0};
    for (long t = 0; t < threads; t++) {
        pthread_join(tallies[t].thread, NULL);
        if (tallies[t].max_ulp > total.max_ulp) {
            total.max_ulp = tallies[t].max_ulp;
            total.max_ulp_at = tallies[t].max_ulp_at;
        }
        total.inputs += tallies[t].inputs;
        total.wrong += tallies[t].wrong;
        total.uncertain += tallies[t].uncertain;
        total.nan_mismatches += tallies[t].nan_mismatches;
        total.zero_mismatches += tallies[t].zero_mismatches;
        total.symmetry_violations += tallies[t].symmetry_violations;
        total.errno_mismatches += tallies[t].errno_mismatches;
        total.monotonic_violations += tallies[t].monotonic_violations;
    }
    fclose(uncertain_file);
    free(tallies);
    printf("HOST function=%s inputs=%" PRIu64 " max_ulp=%.6f max_ulp_at=0x%08" PRIx32
           " not_nearest=%" PRIu64 " uncertain=%" PRIu64 " nan_mismatches=%" PRIu64
           " zero_mismatches=%" PRIu64 " symmetry_violations=%" PRIu64
           " errno_mismatches=%" PRIu64 " monotonic_violations=%" PRIu64 "\n",
           function->name, total.inputs, total.max_ulp, total.max_ulp_at, total.wrong,
           total.uncertain, total.nan_mismatches, total.zero_mismatches,
           total.symmetry_violations, total.errno_mismatches, total.monotonic_violations);
    const int failed = total.max_ulp > max_ulp || total.nan_mismatches != 0 ||
                       total.zero_mismatches != 0 || total.symmetry_violations != 0 ||
                       total.errno_mismatches != 0;
    return failed ? 1 : 0;
}
