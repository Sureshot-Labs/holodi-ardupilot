#include "bench.h"

#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "bench_platform.h"

static uint32_t samples[BENCH_MAX_ITERS];

static int compare_u32(const void *a, const void *b)
{
    uint32_t x = *(const uint32_t *)a;
    uint32_t y = *(const uint32_t *)b;
    return (x > y) - (x < y);
}

void bench_measure(const char *name, bench_fn fn, uint32_t iters)
{
    if (iters == 0 || iters > BENCH_MAX_ITERS) {
        printf("ERROR bench_measure(%s): iters=%" PRIu32 " outside 1..%u\n", name, iters,
               BENCH_MAX_ITERS);
        exit(2);
    }
    for (uint32_t i = 0; i < iters; i++) {
        samples[i] = bench_count_once(fn, i);
    }
    if (!bench_platform_counts) {
        return;
    }
    qsort(samples, iters, sizeof samples[0], compare_u32);
    printf("BENCH name=%s iters=%" PRIu32 " insn_min=%" PRIu32 " insn_med=%" PRIu32
           " insn_max=%" PRIu32 "\n",
           name, iters, samples[0], samples[iters / 2], samples[iters - 1]);
}

void bench_out_f32(const char *name, uint32_t idx, float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof bits);
    printf("OUT name=%s idx=%" PRIu32 " bits=0x%08" PRIx32 " dec=%.9g\n", name, idx, bits,
           (double)value);
}

void bench_out_f64(const char *name, uint32_t idx, double value)
{
    uint64_t bits;
    memcpy(&bits, &value, sizeof bits);
    printf("OUT name=%s idx=%" PRIu32 " bits=0x%016" PRIx64 " dec=%.17g\n", name, idx, bits,
           value);
}

void bench_out_i32(const char *name, uint32_t idx, int32_t value)
{
    printf("OUT name=%s idx=%" PRIu32 " bits=0x%08" PRIx32 " dec=%" PRId32 "\n", name, idx,
           (uint32_t)value, value);
}

int main(void)
{
    bench_platform_init();
    bench_main();
    return 0;
}
