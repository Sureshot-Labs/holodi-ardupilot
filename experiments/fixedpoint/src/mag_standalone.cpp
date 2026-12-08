// Stand-alone harness for the magnetometer-fusion kernels: runs them on the axis
// calls recorded from the EKF3 bench (MAG lines of the capture mode, packed by
// tools/mag_records.py and linked in by records.S) and counts the instructions
// of every call.
//
// Output:
//   MREC idx=<fusion call> frame=<frame> axis=<a> lim=<lim> orig=.. restruct=.. fixed=..
//        fixedb=.. [axis 0: innov_orig=.. innov_restruct=.. innov_fixed=..]
//        [census build: <kernel>_sf=<insn in RVfplib> <kernel>_sf_calls=<n>]
//   MERR / MGAIN phase=<p> name=<kernel>_vs_double ...   accuracy (cov_stats.h)
//   MCHECK records=.. orig_mismatch=.. innov_mismatch=..   the stand-alone original
//        must reproduce the EKF's own P, K, health and variances bit for bit
//   MPROFILE kernel=<orig|fixed> stage=<s> insn_mean=..    profile build

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "cov_stats.h"
#include "mag_kernel.h"

extern "C" {
#include "bench.h"
#include "bench_platform.h"
extern const uint32_t fxp_records_start[];
extern const uint32_t fxp_records_end[];
}

#ifdef MAG_PROFILE
extern uint64_t mag_fixed_profile[MAG_PROFILE_STAGES];
#endif

namespace {

constexpr uint32_t RECORD_WORDS = 1202;
constexpr uint32_t LOOP_HZ = 400;

struct Record {
    uint32_t call;
    uint32_t frame;
    uint32_t axis;
    uint32_t healthy;
    MagInputs in;
    float var3[3];
    float var;
    float p_in[24][24];
    float p_out[24][24];
    float k[24];
};
static_assert(sizeof(Record) == RECORD_WORDS * 4, "record layout");

constexpr int KERNELS = 4;
const char *const NAMES[KERNELS] = {"orig", "restruct", "fixed", "fixedb"};

Record record;
float work[24][24];
float gain[28];
float var_out[3];
double reference[24][24];
double k_ref[24];
bool healthy;

void run_axis_orig(uint32_t)
{
    healthy = mag_axis_orig(work, record.in, int(record.axis), record.var, gain);
}
void run_axis_restruct(uint32_t)
{
    healthy = mag_axis_restruct(work, record.in, int(record.axis), record.var, gain);
}
void run_axis_fixed(uint32_t)
{
    healthy = mag_axis_fixed(work, record.in, int(record.axis), record.var, gain, false);
}
void run_axis_fixedb(uint32_t)
{
    healthy = mag_axis_fixed(work, record.in, int(record.axis), record.var, gain, true);
}
void run_innov_orig(uint32_t) { mag_innov_orig(record.p_in, record.in, var_out); }
void run_innov_restruct(uint32_t) { mag_innov_restruct(record.p_in, record.in, var_out); }
void run_innov_fixed(uint32_t) { mag_innov_fixed(record.p_in, record.in, var_out); }

void (*const AXIS_RUNS[KERNELS])(uint32_t) = {run_axis_orig, run_axis_restruct, run_axis_fixed,
                                               run_axis_fixedb};
void (*const INNOV_RUNS[3])(uint32_t) = {run_innov_orig, run_innov_restruct, run_innov_fixed};

struct Rel {
    uint32_t count;
    double max;
    double sum;
    void add(double value)
    {
        count++;
        max = fmax(max, value);
        sum += value;
    }
};

struct Phase {
    const char *name;
    uint32_t from_s;
    uint32_t to_s;
    ErrorStats p_error[KERNELS];
    Rel k_error[KERNELS];
    Rel s_error[KERNELS];
    uint32_t health_differs[KERNELS];
};

Phase phases[] = {
    {"ground", 45, 60, {}, {}, {}, {}},
    {"climb", 62, 70, {}, {}, {}, {}},
    {"manoeuvre", 70, 110, {}, {}, {}, {}},
    {"all", 0, 1000, {}, {}, {}, {}},
};

unsigned long hex_of(double value)
{
    const float narrow = float(value);
    uint32_t bits;
    memcpy(&bits, &narrow, sizeof bits);
    return (unsigned long)bits;
}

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

extern "C" float empty_routine(float, float) __asm__("bench_empty");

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

#ifdef MAG_PROFILE
// Per kernel, sums over the records of each stage's cost.
uint64_t stage_cost[KERNELS][MAG_PROFILE_STAGES];

void add_profile(int kernel, const uint64_t *before)
{
    const uint64_t *after = kernel == 0 ? mag_profile : mag_fixed_profile;
    for (int s = 1; s < MAG_PROFILE_STAGES; s++) {
        stage_cost[kernel][s] += (after[s] - before[s]) - (after[s - 1] - before[s - 1]);
    }
}
#endif

// Instructions of one call; with CENSUS also the RVfplib share.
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

double gain_error()
{
    double scale = 0.0, error = 0.0;
    for (int i = 0; i < 24; i++) {
        scale = fmax(scale, fabs(k_ref[i]));
        error = fmax(error, fabs(double(gain[i]) - k_ref[i]));
    }
    return scale > 0.0 ? error / scale : error;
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
    uint32_t innov_mismatch = 0;
    uint32_t innov_records = 0;
    for (uint32_t r = 0; r < count; r++) {
        memcpy(&record, fxp_records_start + r * RECORD_WORDS, sizeof record);
        const int n = int(record.in.state_index_lim) + 1;
        Phase *active[2];
        int nactive = 0;
        for (Phase &p : phases) {
            if (record.frame >= p.from_s * LOOP_HZ && record.frame < p.to_s * LOOP_HZ) {
                active[nactive++] = &p;
            }
        }
        for (int i = 0; i < 24; i++) {
            for (int j = 0; j < 24; j++) {
                reference[i][j] = record.p_in[i][j];
            }
        }
        const bool ref_healthy =
            mag_axis_double(reference, record.in, int(record.axis), double(record.var), k_ref);

        uint32_t insn[KERNELS], sf[KERNELS], sf_n[KERNELS];
        for (int k = 0; k < KERNELS; k++) {
#ifdef MAG_PROFILE
            uint64_t before[MAG_PROFILE_STAGES];
            memcpy(before, k == 0 ? mag_profile : mag_fixed_profile, sizeof before);
#endif
            insn[k] = measure(AXIS_RUNS[k], sf[k], sf_n[k]);
#ifdef MAG_PROFILE
            if (k != 1) {
                add_profile(k, before);
            }
#endif
            if (k == 0 && (memcmp(work, record.p_out, sizeof work) != 0 ||
                           memcmp(gain, record.k, sizeof record.k) != 0 ||
                           healthy != (record.healthy != 0))) {
                orig_mismatch++;
            }
            for (int a = 0; a < nactive; a++) {
                Phase &p = *active[a];
                p.health_differs[k] += healthy != ref_healthy ? 1 : 0;
                if (healthy && ref_healthy) {
                    stats_add(p.p_error[k], work, reference, n);
                    p.k_error[k].add(gain_error());
                }
            }
        }
        printf("MREC idx=%lu frame=%lu axis=%lu lim=%lu", (unsigned long)record.call,
               (unsigned long)record.frame, (unsigned long)record.axis,
               (unsigned long)record.in.state_index_lim);
        for (int k = 0; k < KERNELS; k++) {
            printf(" %s=%lu %s_sf=%lu %s_sf_calls=%lu", NAMES[k], (unsigned long)insn[k],
                   NAMES[k], (unsigned long)sf[k], NAMES[k], (unsigned long)sf_n[k]);
        }

        if (record.axis == 0) {
            innov_records++;
            double ref[3];
            mag_innov_double(record.p_in, record.in, ref);
            for (int k = 0; k < 3; k++) {
                uint32_t s_insn, s_sf, s_sf_n;
                s_insn = measure(INNOV_RUNS[k], s_sf, s_sf_n);
                if (k == 0 && memcmp(var_out, record.var3, sizeof var_out) != 0) {
                    innov_mismatch++;
                }
                double rel = 0.0;
                for (int axis = 0; axis < 3; axis++) {
                    rel = fmax(rel, fabs(double(var_out[axis]) - ref[axis]) / ref[axis]);
                }
                for (int a = 0; a < nactive; a++) {
                    active[a]->s_error[k].add(rel);
                }
                printf(" innov_%s=%lu innov_%s_sf=%lu innov_%s_sf_calls=%lu", NAMES[k],
                       (unsigned long)s_insn, NAMES[k], (unsigned long)s_sf, NAMES[k],
                       (unsigned long)s_sf_n);
            }
        }
        printf("\n");
    }
    for (const Phase &p : phases) {
        char prefix[48];
        snprintf(prefix, sizeof prefix, "MERR phase=%s", p.name);
        for (int k = 0; k < KERNELS; k++) {
            char label[32];
            snprintf(label, sizeof label, "%s_vs_double", NAMES[k]);
            stats_print(prefix, label, p.p_error[k]);
            const Rel &ke = p.k_error[k];
            const Rel &se = p.s_error[k < 3 ? k : 2];
            printf("MGAIN phase=%s name=%s axis_calls=%lu k_rel_max=0x%08lx "
                   "k_rel_mean=0x%08lx health_differs=%lu innov_calls=%lu s_rel_max=0x%08lx "
                   "s_rel_mean=0x%08lx\n",
                   p.name, label, (unsigned long)ke.count, hex_of(ke.max),
                   hex_of(ke.count ? ke.sum / ke.count : 0.0), (unsigned long)p.health_differs[k],
                   (unsigned long)se.count, hex_of(se.max),
                   hex_of(se.count ? se.sum / se.count : 0.0));
        }
    }
    printf("MCHECK records=%lu innov_records=%lu orig_mismatch=%lu innov_mismatch=%lu\n",
           (unsigned long)count, (unsigned long)innov_records, (unsigned long)orig_mismatch,
           (unsigned long)innov_mismatch);
#ifdef MAG_PROFILE
    for (int k = 0; k < KERNELS; k++) {
        for (int stage = 1; k != 1 && stage < MAG_PROFILE_STAGES; stage++) {
            printf("MPROFILE kernel=%s stage=%d insn_mean=%lu\n", NAMES[k], stage,
                   (unsigned long)(stage_cost[k][stage] / count));
        }
    }
#endif
    printf("FXM counters input_saturated=%lu gain_saturated=%lu update_overflow=%lu "
           "output_overflow=%lu fallback=%lu\n",
           (unsigned long)mag_counters.input_saturated,
           (unsigned long)mag_counters.gain_saturated,
           (unsigned long)mag_counters.update_overflow,
           (unsigned long)mag_counters.output_overflow, (unsigned long)mag_counters.fallback);
}
