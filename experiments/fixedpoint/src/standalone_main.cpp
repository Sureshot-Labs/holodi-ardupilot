// Stand-alone harness: runs the three covariance kernels on inputs recorded
// from the EKF3 bench (CAP lines of the capture mode, packed by
// tools/records.py and linked in by records.S) and counts the instructions of
// every call.
//
// Output:
//   REC idx=<call> frame=<frame> lim=<lim> orig=<insn> restruct=<insn> fixed=<insn>
//       [census build: orig_sf=<insn in RVfplib> orig_sf_calls=<n>
//        restruct_sf=<insn> restruct_sf_calls=<n>]
//   ERR phase=<p> name=<a>_vs_<b> ...   accuracy, see cov_stats.h
//   CHECK orig_mismatch=<n>              records where the stand-alone original
//                                        differs from the EKF's own result (must be 0)

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "cov_kernel.h"
#include "cov_stats.h"

extern "C" {
#include "bench.h"
#include "bench_platform.h"
extern const uint32_t fxp_records_start[];
extern const uint32_t fxp_records_end[];
}

namespace {

constexpr uint32_t RECORD_WORDS = 1192;
constexpr uint32_t LOOP_HZ = 400;

struct Record {
    uint32_t call;
    uint32_t frame;
    CovInputs in;
    float p_in[24][24];
    float p_out[24][24];
};
static_assert(sizeof(Record) == RECORD_WORDS * 4, "record layout");

Record record;
float work[24][24];
double reference[24][24];
double orig_out[24][24];
bool fixed_done;

void run_orig(uint32_t) { kernel_orig(work, record.in); }
void run_restruct(uint32_t) { kernel_restruct(work, record.in); }
void run_fixed(uint32_t) { fixed_done = kernel_fixed(work, record.in); }

struct Phase {
    const char *name;
    uint32_t from_s;
    uint32_t to_s;
    ErrorStats orig_vs_double;
    ErrorStats fixed_vs_double;
    ErrorStats restruct_vs_double;
    ErrorStats fixed_vs_orig;
};

Phase phases[] = {
    {"ground", 45, 60, {}, {}, {}, {}},
    {"climb", 62, 70, {}, {}, {}, {}},
    {"manoeuvre", 70, 110, {}, {}, {}, {}},
    {"all", 0, 1000, {}, {}, {}, {}},
};

#ifdef CENSUS
// Instructions and calls inside RVfplib, through -Wl,--wrap.
uint64_t sf_instructions;
uint32_t sf_calls;
uint32_t instret_cost;

#define WRAP(name, ret)                                                                    \
    extern "C" ret __real_##name(float, float);                                            \
    extern "C" ret __wrap_##name(float a, float b)                                         \
    {                                                                                      \
        const uint64_t start = bench_instret();                                            \
        const ret r = __real_##name(a, b);                                                 \
        sf_instructions += bench_instret() - start - instret_cost;                         \
        sf_calls++;                                                                        \
        return r;                                                                          \
    }
WRAP(__addsf3, float)
WRAP(__subsf3, float)
WRAP(__mulsf3, float)
WRAP(__divsf3, float)
WRAP(__gtsf2, int)
WRAP(__ltsf2, int)
WRAP(__gesf2, int)
WRAP(__lesf2, int)

// The harness's one-instruction routine (`ret`), called like a soft-float routine.
extern "C" float empty_routine(float, float) __asm__("bench_empty");

// Same code path as a wrapper; the empty routine's `ret` stays counted, as a
// soft-float routine's own `ret` is.
__attribute__((noinline)) void calibrate()
{
    volatile float a = 1.0f;
    const uint64_t start = bench_instret();
    const float r = empty_routine(a, a);
    const uint64_t end = bench_instret();
    a = r;
    instret_cost = uint32_t(end - start) - 1;
}
#endif

uint32_t measure(void (*fn)(uint32_t), uint32_t &sf_insn, uint32_t &sf_n)
{
    memcpy(work, record.p_in, sizeof work);
#ifdef CENSUS
    sf_instructions = 0;
    sf_calls = 0;
#endif
    const uint32_t instructions = bench_count_once(fn, 0);
#ifdef CENSUS
    sf_insn = uint32_t(sf_instructions);
    sf_n = sf_calls;
#else
    sf_insn = 0;
    sf_n = 0;
#endif
    return instructions;
}

}

extern "C" void bench_main(void)
{
#ifdef CENSUS
    calibrate();
#endif
    const uint32_t words = uint32_t(fxp_records_end - fxp_records_start);
    if (words == 0 || words % RECORD_WORDS != 0) {
        printf("ERROR records: %lu words, not a multiple of %lu\n", (unsigned long)words,
               (unsigned long)RECORD_WORDS);
        exit(2);
    }
    const uint32_t count = words / RECORD_WORDS;
    uint32_t orig_mismatch = 0;
    for (uint32_t r = 0; r < count; r++) {
        memcpy(&record, fxp_records_start + r * RECORD_WORDS, sizeof record);
        const int n = int(record.in.state_index_lim) + 1;
        uint32_t sf_orig, sf_orig_n, sf_re, sf_re_n, sf_fx, sf_fx_n;

        const uint32_t orig = measure(run_orig, sf_orig, sf_orig_n);
        if (memcmp(work, record.p_out, sizeof work) != 0) {
            orig_mismatch++;
        }
        for (int i = 0; i < 24; i++) {
            for (int j = 0; j < 24; j++) {
                orig_out[i][j] = work[i][j];
            }
        }
        kernel_double(record.p_in, record.in, reference);
        Phase *active[2];
        int nactive = 0;
        for (Phase &p : phases) {
            if (record.frame >= p.from_s * LOOP_HZ && record.frame < p.to_s * LOOP_HZ) {
                active[nactive++] = &p;
            }
        }
        for (int a = 0; a < nactive; a++) {
            stats_add(active[a]->orig_vs_double, work, reference, n);
        }

        const uint32_t restruct = measure(run_restruct, sf_re, sf_re_n);
        for (int a = 0; a < nactive; a++) {
            stats_add(active[a]->restruct_vs_double, work, reference, n);
        }

        const uint32_t fixed = measure(run_fixed, sf_fx, sf_fx_n);
        if (fixed_done) {
            for (int a = 0; a < nactive; a++) {
                stats_add(active[a]->fixed_vs_double, work, reference, n);
                stats_add(active[a]->fixed_vs_orig, work, orig_out, n);
            }
        }
        printf("REC idx=%lu frame=%lu lim=%lu orig=%lu restruct=%lu fixed=%lu fixed_done=%d "
               "orig_sf=%lu orig_sf_calls=%lu restruct_sf=%lu restruct_sf_calls=%lu "
               "fixed_sf_calls=%lu\n",
               (unsigned long)record.call, (unsigned long)record.frame,
               (unsigned long)record.in.state_index_lim, (unsigned long)orig,
               (unsigned long)restruct, (unsigned long)fixed, int(fixed_done),
               (unsigned long)sf_orig, (unsigned long)sf_orig_n, (unsigned long)sf_re,
               (unsigned long)sf_re_n, (unsigned long)sf_fx_n);
    }
    for (const Phase &p : phases) {
        char prefix[48];
        snprintf(prefix, sizeof prefix, "ERR phase=%s", p.name);
        stats_print(prefix, "orig_vs_double", p.orig_vs_double);
        stats_print(prefix, "fixed_vs_double", p.fixed_vs_double);
        stats_print(prefix, "restruct_vs_double", p.restruct_vs_double);
        stats_print(prefix, "fixed_vs_orig", p.fixed_vs_orig);
    }
    printf("CHECK records=%lu orig_mismatch=%lu\n", (unsigned long)count,
           (unsigned long)orig_mismatch);
#ifdef FX_PROFILE
    // Each record runs kernel_fixed once.
    for (int stage = 1; stage < FIXED_PROFILE_STAGES; stage++) {
        printf("PROFILE stage=%d insn_mean=%lu\n", stage,
               (unsigned long)((fixed_profile[stage] - fixed_profile[stage - 1]) / count));
    }
#endif
    printf("FXP counters input_saturated=%lu output_overflow=%lu sum_overflow=%lu fallback=%lu\n",
           (unsigned long)fixed_counters.input_saturated,
           (unsigned long)fixed_counters.output_overflow,
           (unsigned long)fixed_counters.sum_overflow, (unsigned long)fixed_counters.fallback);
}
