/* Host test of src/sqrtf_fast.c: every one of the 2^32 bit patterns against
 * the host's sqrtf (correctly rounded by IEEE-754), on all cores.
 *
 * Checked for each input, for both entry points:
 *   - the result is bit-identical to the host's when the host's is not a NaN;
 *   - it is exactly 0x7fc00000 when the host's is a NaN;
 *   - sqrtf sets errno to EDOM exactly for arguments below zero (-0 and NaN
 *     are not), and __ieee754_sqrtf never touches errno.
 * Exit status 1 on any mismatch. */
#include <errno.h>
#include <inttypes.h>
#include <math.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

float sf_fast_sqrtf(float x);
float sf_fast_ieee754_sqrtf(float x);

struct worker {
    pthread_t thread;
    uint64_t first;
    uint64_t end;
    uint64_t exact;
    uint64_t nan_results;
    uint64_t mismatches;
    uint64_t errno_mismatches;
    uint32_t first_bad_input;
};

static uint32_t bits_of(float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof bits);
    return bits;
}

static void *run(void *argument)
{
    struct worker *worker = argument;
    for (uint64_t i = worker->first; i < worker->end; i++) {
        const uint32_t input = (uint32_t)i;
        float x;
        memcpy(&x, &input, sizeof x);
        const float expected = sqrtf(x);
        const int negative = input > 0x80000000u && input <= 0xff800000u;

        errno = 0;
        const uint32_t wrapped = bits_of(sf_fast_sqrtf(x));
        const int wrapped_errno = errno;
        errno = 0;
        const uint32_t plain = bits_of(sf_fast_ieee754_sqrtf(x));
        const int plain_errno = errno;

        int bad;
        if (isnan(expected)) {
            worker->nan_results++;
            bad = wrapped != 0x7fc00000u || plain != 0x7fc00000u;
        } else {
            worker->exact++;
            bad = wrapped != bits_of(expected) || plain != bits_of(expected);
        }
        if (bad) {
            if (worker->mismatches++ == 0) {
                worker->first_bad_input = input;
            }
        }
        if (wrapped_errno != (negative ? EDOM : 0) || plain_errno != 0) {
            worker->errno_mismatches++;
        }
    }
    return NULL;
}

int main(void)
{
    enum { MAX_THREADS = 64 };
    static struct worker workers[MAX_THREADS];
    long threads = sysconf(_SC_NPROCESSORS_ONLN);
    if (threads < 1) {
        threads = 1;
    }
    if (threads > MAX_THREADS) {
        threads = MAX_THREADS;
    }
    const uint64_t total = 1ull << 32;
    for (long t = 0; t < threads; t++) {
        workers[t].first = total * (uint64_t)t / (uint64_t)threads;
        workers[t].end = total * (uint64_t)(t + 1) / (uint64_t)threads;
        if (pthread_create(&workers[t].thread, NULL, run, &workers[t]) != 0) {
            fprintf(stderr, "error: cannot start thread %ld\n", t);
            return 2;
        }
    }
    uint64_t exact = 0, nan_results = 0, mismatches = 0, errno_mismatches = 0;
    for (long t = 0; t < threads; t++) {
        pthread_join(workers[t].thread, NULL);
        exact += workers[t].exact;
        nan_results += workers[t].nan_results;
        errno_mismatches += workers[t].errno_mismatches;
        if (workers[t].mismatches != 0) {
            printf("SQRT_FIRST_MISMATCH thread=%ld input=0x%08" PRIx32 "\n", t,
                   workers[t].first_bad_input);
        }
        mismatches += workers[t].mismatches;
    }
    printf("SQRT_HOST inputs=%" PRIu64 " non_nan_results=%" PRIu64 " nan_results=%" PRIu64
           " mismatches=%" PRIu64 " errno_mismatches=%" PRIu64 "\n",
           exact + nan_results, exact, nan_results, mismatches, errno_mismatches);
    return mismatches != 0 || errno_mismatches != 0;
}
