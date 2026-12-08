// Hook called by the experiment's copies of NavEKF3_core::FuseMagnetometer (see
// fxm_hook.h for the modes).

#include "fxm_hook.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "cov_stats.h"
#include "fxp_hook.h"

extern "C" {
#include "bench.h"
}

#ifndef FXM_MODE
#error "FXM_MODE must be defined (0 orig, 1 capture, 2 restruct, 3 fixed, 4 fixedb, 5 compare)"
#endif
#ifndef FXM_CAPTURE_EVERY
#define FXM_CAPTURE_EVERY 1
#endif
#define FXM_LOOP_HZ 400u

namespace {

struct Count {
    uint32_t calls;
    uint64_t sum;
    uint32_t max;
    void add(uint32_t value)
    {
        calls++;
        sum += value;
        max = value > max ? value : max;
    }
    unsigned long mean() const { return (unsigned long)(calls ? sum / calls : 0); }
};

// Largest relative error of a vector (K) or a scalar (S) against the reference.
struct VectorError {
    uint32_t count;
    double max_rel;
    double sum_rel;
    uint32_t health_differs; // the health decision differs from the reference
    void add(double rel)
    {
        count++;
        max_rel = rel > max_rel ? rel : max_rel;
        sum_rel += rel;
    }
};

constexpr int KERNELS = 4; // orig, restruct, fixed (a), fixed (b)
const char *const KERNEL_NAMES[KERNELS] = {"orig", "restruct", "fixed", "fixedb"};

struct Phase {
    const char *name;
    uint32_t from_s;
    uint32_t to_s;
    Count fused;     // FuseMagnetometer calls that fused at least one axis
    Count kernel;    // instructions in the kernels during those calls
    Count not_fused; // calls that returned before fusing (test ratio, variance check)
    ErrorStats p_error[KERNELS];
    VectorError k_error[KERNELS];
    VectorError s_error[KERNELS];
};

Phase phases[] = {
    {"ground", 45, 60, {}, {}, {}, {}, {}, {}},
    {"climb", 62, 70, {}, {}, {}, {}, {}, {}},
    {"manoeuvre", 70, 110, {}, {}, {}, {}, {}, {}},
    {"all", 0, 1000, {}, {}, {}, {}, {}, {}},
};

inline bool in_phase(const Phase &p)
{
    return fxp_frame >= p.from_s * FXM_LOOP_HZ && fxp_frame < p.to_s * FXM_LOOP_HZ;
}

// Float bits as text: the harness's printf has no floating-point conversions.
[[maybe_unused]] unsigned long hex_of(double value)
{
    const float narrow = float(value);
    uint32_t bits;
    memcpy(&bits, &narrow, sizeof bits);
    return (unsigned long)bits;
}

uint64_t call_start;
uint32_t call_kernel; // kernel instructions of the current call
uint32_t fused_calls;

#if FXM_MODE == 1
float var3[3];
float p_in[24][24];
char line[16 + 1202 * 8 + 2];

char *put_words(char *out, const void *data, size_t bytes)
{
    static const char digits[] = "0123456789abcdef";
    const uint8_t *p = static_cast<const uint8_t *>(data);
    for (size_t i = 0; i < bytes; i += 4) {
        uint32_t word;
        memcpy(&word, p + i, 4);
        for (int shift = 28; shift >= 0; shift -= 4) {
            *out++ = digits[(word >> shift) & 0xf];
        }
    }
    return out;
}

// One record: fusion call, frame, axis, healthy, inputs, the three innovation
// variances, this axis's variance, P before, P after, K (1202 words).
void capture(const MagInputs &in, int axis, float var, bool healthy, const float (*P)[24],
             const float *K)
{
    static_assert(sizeof(MagInputs) == 18 * 4, "MagInputs must be 18 words");
    if (fused_calls % FXM_CAPTURE_EVERY != 0) {
        return;
    }
    const uint32_t head[4] = {fused_calls, fxp_frame, uint32_t(axis), uint32_t(healthy)};
    char *out = line;
    memcpy(out, "MAG ", 4);
    out += 4;
    out = put_words(out, head, sizeof head);
    out = put_words(out, &in, sizeof in);
    out = put_words(out, var3, sizeof var3);
    out = put_words(out, &var, sizeof var);
    out = put_words(out, p_in, sizeof p_in);
    out = put_words(out, P, sizeof p_in);
    out = put_words(out, K, 24 * sizeof(float));
    *out++ = '\n';
    *out = '\0';
    fputs(line, stdout);
}
#endif

#if FXM_MODE == 5
float p_in[24][24];
float p_test[24][24];
double p_ref[24][24];
float k_test[28];
double k_ref[24];

double k_error(const float *K)
{
    double scale = 0.0, error = 0.0;
    for (int i = 0; i < 24; i++) {
        scale = fmax(scale, fabs(k_ref[i]));
        error = fmax(error, fabs(double(K[i]) - k_ref[i]));
    }
    return scale > 0.0 ? error / scale : error;
}

void compare_axis(float (*P)[24], const MagInputs &in, int axis, float var, float *K,
                  bool healthy)
{
    const int n = int(in.state_index_lim) + 1;
    for (int i = 0; i < 24; i++) {
        for (int j = 0; j < 24; j++) {
            p_ref[i][j] = p_in[i][j];
        }
    }
    const bool ref_healthy = mag_axis_double(p_ref, in, axis, double(var), k_ref);
    for (int kernel = 0; kernel < KERNELS; kernel++) {
        bool ok = healthy;
        const float *k = K;
        const float (*p)[24] = P;
        if (kernel > 0) {
            memcpy(p_test, p_in, sizeof p_test);
            if (kernel == 1) {
                ok = mag_axis_restruct(p_test, in, axis, var, k_test);
            } else {
                ok = mag_axis_fixed(p_test, in, axis, var, k_test, kernel == 3);
            }
            k = k_test;
            p = p_test;
        }
        for (Phase &ph : phases) {
            if (!in_phase(ph)) {
                continue;
            }
            ph.k_error[kernel].health_differs += ok != ref_healthy ? 1 : 0;
            if (ok && ref_healthy) {
                stats_add(ph.p_error[kernel], p, p_ref, n);
                ph.k_error[kernel].add(k_error(k));
            }
        }
    }
}

void compare_innov(const float (*P)[24], const MagInputs &in, const float *var)
{
    double ref[3];
    mag_innov_double(P, in, ref);
    float test[3];
    for (int kernel = 0; kernel < KERNELS; kernel++) {
        if (kernel == 1) {
            mag_innov_restruct(P, in, test);
        } else if (kernel >= 2) {
            mag_innov_fixed(P, in, test); // (a) and (b) share it
        }
        const float *v = kernel == 0 ? var : test;
        double rel = 0.0;
        for (int k = 0; k < 3; k++) {
            rel = fmax(rel, fabs(double(v[k]) - ref[k]) / ref[k]);
        }
        for (Phase &ph : phases) {
            if (in_phase(ph)) {
                ph.s_error[kernel].add(rel);
            }
        }
    }
}
#endif

}

void fxm_innov_var(const float (*P)[24], const MagInputs &in, float *var)
{
    const uint64_t start = bench_instret();
#if FXM_MODE == 2
    mag_innov_restruct(P, in, var);
#elif FXM_MODE == 3 || FXM_MODE == 4
    mag_innov_fixed(P, in, var);
#else
    mag_innov_orig(P, in, var);
#endif
    call_kernel += uint32_t(bench_instret() - start);
#if FXM_MODE == 1
    memcpy(var3, var, sizeof var3);
#elif FXM_MODE == 5
    compare_innov(P, in, var);
#endif
}

bool fxm_axis(float (*P)[24], const MagInputs &in, int axis, float var, float *K)
{
#if FXM_MODE == 1 || FXM_MODE == 5
    memcpy(p_in, P, sizeof p_in);
#endif
    const uint64_t start = bench_instret();
#if FXM_MODE == 2
    const bool healthy = mag_axis_restruct(P, in, axis, var, K);
#elif FXM_MODE == 3 || FXM_MODE == 4
    const bool healthy = mag_axis_fixed(P, in, axis, var, K, FXM_MODE == 4);
#else
    const bool healthy = mag_axis_orig(P, in, axis, var, K);
#endif
    call_kernel += uint32_t(bench_instret() - start);
#if FXM_MODE == 1
    capture(in, axis, var, healthy, P, K);
#elif FXM_MODE == 5
    compare_axis(P, in, axis, var, K, healthy);
#endif
    return healthy;
}

FxmScope::FxmScope(const bool &fused_flag) : fused(fused_flag)
{
    call_kernel = 0;
    call_start = bench_instret();
}

FxmScope::~FxmScope()
{
    const uint32_t instructions = uint32_t(bench_instret() - call_start);
    for (Phase &p : phases) {
        if (!in_phase(p)) {
            continue;
        }
        if (fused) {
            p.fused.add(instructions);
            p.kernel.add(call_kernel);
        } else {
            p.not_fused.add(instructions);
        }
    }
    fused_calls += fused ? 1 : 0;
}

void fxm_report()
{
    for (Phase &p : phases) {
        printf("FXM mode=%d phase=%s fused_calls=%lu fused_mean=%lu fused_max=%lu "
               "kernel_mean=%lu kernel_max=%lu other_calls=%lu other_mean=%lu other_max=%lu\n",
               FXM_MODE, p.name, (unsigned long)p.fused.calls, p.fused.mean(),
               (unsigned long)p.fused.max, p.kernel.mean(), (unsigned long)p.kernel.max,
               (unsigned long)p.not_fused.calls, p.not_fused.mean(),
               (unsigned long)p.not_fused.max);
#if FXM_MODE == 5
        char prefix[48];
        snprintf(prefix, sizeof prefix, "MERR phase=%s", p.name);
        for (int k = 0; k < KERNELS; k++) {
            char label[32];
            snprintf(label, sizeof label, "%s_vs_double", KERNEL_NAMES[k]);
            stats_print(prefix, label, p.p_error[k]);
            const VectorError &ke = p.k_error[k];
            const VectorError &se = p.s_error[k];
            printf("MGAIN phase=%s name=%s axis_calls=%lu k_rel_max=0x%08lx "
                   "k_rel_mean=0x%08lx health_differs=%lu innov_calls=%lu s_rel_max=0x%08lx "
                   "s_rel_mean=0x%08lx\n",
                   p.name, label, (unsigned long)ke.count, hex_of(ke.max_rel),
                   hex_of(ke.count ? ke.sum_rel / ke.count : 0.0),
                   (unsigned long)ke.health_differs, (unsigned long)se.count,
                   hex_of(se.max_rel), hex_of(se.count ? se.sum_rel / se.count : 0.0));
        }
#endif
    }
    printf("FXM counters input_saturated=%lu gain_saturated=%lu update_overflow=%lu "
           "output_overflow=%lu fallback=%lu\n",
           (unsigned long)mag_counters.input_saturated,
           (unsigned long)mag_counters.gain_saturated,
           (unsigned long)mag_counters.update_overflow,
           (unsigned long)mag_counters.output_overflow, (unsigned long)mag_counters.fallback);
}
