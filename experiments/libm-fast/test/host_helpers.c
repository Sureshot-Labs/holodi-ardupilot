/* Host test of the helpers of src/lf_common.h that the error analysis in
 * README.md rests on:
 *   lf_recip(d)   for every d in [2^31, 2^32): never above 2^62 / d, and
 *                 below it by less than 2^-29 of it;
 *   lf_div(n, d)  for edge pairs and random pairs: never above the exact
 *                 2^62 n / d and at most 2^8 below it;
 *   lf_pack       for every multiple k 2^-150 of half the smallest subnormal
 *                 below the smallest normal: an exact half rounds towards
 *                 zero, anything above it away.
 * Prints one HOST line per helper; exit status 1 when a bound is broken. */
#include <inttypes.h>
#include <math.h>
#include <stdio.h>

#include "cases.h"
#include "lf_common.h"

#define RANDOM_PAIRS (1u << 28)
#define DIV_MAX_DEFICIT 256u

static const uint32_t div_edges[] = {
    0x80000000u, 0x80000001u, 0x800000ffu, 0x80000100u, 0x80ffffffu, 0x81000000u, 0xaaaaaaaau,
    0xb504f333u, 0xb504f334u, 0xc0000000u, 0xfeffffffu, 0xff000000u, 0xffffff00u, 0xfffffffeu,
    0xffffffffu,
};
#define DIV_EDGE_COUNT (sizeof div_edges / sizeof div_edges[0])

static int check_div(uint32_t n, uint32_t d, uint64_t *max_deficit, uint64_t *above)
{
    const uint64_t exact = (uint64_t)((((unsigned __int128)n) << 62) / d);
    const uint64_t quotient = lf_div(n, d);
    if (quotient > exact) {
        (*above)++;
        return 1;
    }
    if (exact - quotient > *max_deficit) {
        *max_deficit = exact - quotient;
    }
    return 0;
}

int main(void)
{
    uint64_t above = 0;
    double max_relative_deficit = 0.0;
    for (uint64_t d = 1ull << 31; d < 1ull << 32; d++) {
        const uint64_t product = (uint64_t)lf_recip((uint32_t)d) * d;
        if (product > 1ull << 62) {
            above++;
            continue;
        }
        const double deficit = (double)((1ull << 62) - product) * 0x1p-62;
        if (deficit > max_relative_deficit) {
            max_relative_deficit = deficit;
        }
    }
    printf("HOST helper=lf_recip divisors=%" PRIu64 " above_exact=%" PRIu64
           " max_relative_deficit=2^%.2f\n",
           1ull << 31, above, log2(max_relative_deficit));
    int failed = above != 0 || max_relative_deficit >= 0x1p-29;

    uint64_t pairs = 0, max_deficit = 0;
    above = 0;
    for (size_t i = 0; i < DIV_EDGE_COUNT; i++) {
        for (size_t j = 0; j < DIV_EDGE_COUNT; j++) {
            check_div(div_edges[i], div_edges[j], &max_deficit, &above);
            pairs++;
        }
    }
    struct rng rng = {0x452821e638d01377ull};
    for (uint32_t i = 0; i < RANDOM_PAIRS; i++) {
        const uint64_t random = rng_next(&rng);
        /* Half of the pairs with the low 8 bits clear, as significands have them. */
        const uint32_t mask = i & 1 ? 0xffffffffu : 0xffffff00u;
        check_div(((uint32_t)random | 0x80000000u) & mask,
                  ((uint32_t)(random >> 32) | 0x80000000u) & mask, &max_deficit, &above);
        pairs++;
    }
    printf("HOST helper=lf_div pairs=%" PRIu64 " above_exact=%" PRIu64 " max_deficit=%" PRIu64
           "\n",
           pairs, above, max_deficit);
    failed |= above != 0 || max_deficit > DIV_MAX_DEFICIT;

    uint64_t pack_mismatches = 0;
    for (uint32_t k = 1; k < 1u << 24; k++) {
        const uint64_t v = (uint64_t)k << 40; /* v 2^-190 = k 2^-150 */
        pack_mismatches += lf_pack(0, v, 190) != k >> 1;
        pack_mismatches += lf_pack(LF_SIGN, v + 1, 190) != (LF_SIGN | ((k >> 1) + (k & 1)));
    }
    printf("HOST helper=lf_pack subnormal_halves=%u mismatches=%" PRIu64 "\n", (1u << 24) - 1,
           pack_mismatches);
    failed |= pack_mismatches != 0;
    return failed;
}
