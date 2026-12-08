/* Expected hashes of the exhaustive hash run (README.md in this directory):
 * the frozen sources of ../src compiled natively, run on the inputs of
 * hash_plan.h in the blob's order, on all cores. Prints the lines the blob
 * prints (blob_main.c), without their ticks field, for every function:
 *
 *   expected > expected.txt
 *
 * The host and the rv32 builds of the routines return the same bits
 * (../run.sh compares them in QEMU; build.sh compares the first part of every
 * function of this very run). */
#include <errno.h>
#include <inttypes.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "hash_plan.h"

float lf_sinf(float x);
float lf_cosf(float x);
float lf_tanf(float x);
float lf_asinf(float x);
float lf_acosf(float x);
float lf_atanf(float x);
float lf_atan2f(float y, float x);
float lf_fmodf(float x, float y);

typedef float (*unary_function)(float);
static const unary_function unary_functions[FN_FIRST_BINARY] = {lf_sinf,  lf_cosf,  lf_tanf,
                                                                lf_asinf, lf_acosf, lf_atanf};

/* Part PARTS of a two-argument function is its edge grid. */
static struct mix results[FN_COUNT][PARTS + 1];
static atomic_uint next_job;

static float as_float(uint32_t bits)
{
    float value;
    memcpy(&value, &bits, sizeof value);
    return value;
}

static uint32_t as_bits(float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof bits);
    return bits;
}

static void fold_errno(struct mix *mix)
{
    if (errno != 0) {
        mix_fold(mix, errno == EDOM ? ERRNO_EDOM_MARK : ERRNO_OTHER_MARK);
        errno = 0;
    }
}

static void fold_pair(struct mix *mix, uint32_t function, uint32_t first, uint32_t second)
{
    if (function == FN_ATAN2F) {
        mix_fold(mix, as_bits(lf_atan2f(as_float(first), as_float(second))));
    } else {
        mix_fold(mix, as_bits(lf_fmodf(as_float(first), as_float(second))));
    }
    fold_errno(mix);
}

static struct mix run_part(uint32_t function, uint32_t part)
{
    struct mix mix = mix_part_start(function, part);
    errno = 0;
    if (function < FN_FIRST_BINARY) {
        const unary_function routine = unary_functions[function];
        const int with_errno = function == FN_ASINF || function == FN_ACOSF;
        uint32_t index = part << UNARY_PART_LOG2;
        for (uint32_t i = 0; i < (1u << UNARY_PART_LOG2); i++, index++) {
            mix_fold(&mix, as_bits(routine(as_float(unary_input(index)))));
            if (with_errno) {
                fold_errno(&mix);
            }
        }
    } else if (part < PARTS) {
        uint32_t index = part << PAIR_PART_LOG2;
        for (uint32_t i = 0; i < (1u << PAIR_PART_LOG2); i++, index++) {
            uint32_t first, second;
            pair_input(function, index, &first, &second);
            fold_pair(&mix, function, first, second);
        }
    } else {
        for (uint32_t i = 0; i < EDGE_COUNT; i++) {
            for (uint32_t j = 0; j < EDGE_COUNT; j++) {
                fold_pair(&mix, function, edge_values[i], edge_values[j]);
            }
        }
    }
    return mix;
}

static void *run(void *argument)
{
    (void)argument;
    for (;;) {
        const unsigned job = atomic_fetch_add(&next_job, 1);
        if (job >= FN_COUNT * (PARTS + 1)) {
            return NULL;
        }
        const uint32_t function = job / (PARTS + 1), part = job % (PARTS + 1);
        if (part < PARTS || function >= FN_FIRST_BINARY) {
            results[function][part] = run_part(function, part);
        }
    }
}

int main(void)
{
    long threads = sysconf(_SC_NPROCESSORS_ONLN);
    if (threads < 1) {
        threads = 1;
    }
    pthread_t *handles = calloc((size_t)threads, sizeof *handles);
    if (handles == NULL) {
        return 70;
    }
    for (long t = 0; t < threads; t++) {
        pthread_create(&handles[t], NULL, run, NULL);
    }
    for (long t = 0; t < threads; t++) {
        pthread_join(handles[t], NULL);
    }
    free(handles);
    for (uint32_t function = 0; function < FN_COUNT; function++) {
        const int binary = function >= FN_FIRST_BINARY;
        struct mix total = mix_part_start(function, PARTS + 1u);
        uint64_t inputs = 0;
        for (uint32_t part = 0; part < PARTS + (binary ? 1u : 0u); part++) {
            mix_fold(&total, results[function][part].a);
            mix_fold(&total, results[function][part].b);
            if (part < PARTS) {
                inputs += 1ull << (binary ? PAIR_PART_LOG2 : UNARY_PART_LOG2);
                printf("LIBMHASH fn=%s part=%" PRIu32 " a=%08" PRIx32 " b=%08" PRIx32 "\n",
                       function_names[function], part, results[function][part].a,
                       results[function][part].b);
            } else {
                inputs += (uint64_t)EDGE_COUNT * EDGE_COUNT;
                printf("LIBMHASH fn=%s part=edges a=%08" PRIx32 " b=%08" PRIx32 "\n",
                       function_names[function], results[function][part].a,
                       results[function][part].b);
            }
        }
        printf("LIBMHASH fn=%s final inputs=0x%016" PRIx64 " a=%08" PRIx32 " b=%08" PRIx32 "\n",
               function_names[function], inputs, total.a, total.b);
    }
    return 0;
}
