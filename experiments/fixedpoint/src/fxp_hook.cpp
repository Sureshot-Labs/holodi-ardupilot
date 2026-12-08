// Hook called by the experiment's copy of NavEKF3_core::CovariancePrediction
// (see fxp_hook.h for the modes).

#include "fxp_hook.h"

#include <stdio.h>
#include <string.h>

#include "cov_stats.h"

extern "C" {
#include "bench.h"
}

#ifndef FXP_MODE
#error "FXP_MODE must be defined (0 orig, 1 capture, 2 restruct, 3 fixed, 4 compare)"
#endif
#ifndef FXP_CAPTURE_EVERY
#define FXP_CAPTURE_EVERY 8
#endif
#define FXP_LOOP_HZ 400u

uint32_t fxp_frame;
const float (*fxp_last_p)[24];

namespace {

struct Count {
    uint32_t calls;
    uint64_t sum;
    uint32_t max;
    uint32_t min;
    void add(uint32_t value)
    {
        calls++;
        sum += value;
        max = value > max ? value : max;
        min = (calls == 1 || value < min) ? value : min;
    }
};

struct Phase {
    const char *name;
    uint32_t from_s;
    uint32_t to_s;
    Count kernel;
    Count function;
    ErrorStats orig_vs_double;
    ErrorStats fixed_vs_double;
    ErrorStats restruct_vs_double;
    ErrorStats fixed_vs_orig;
};

// As in harness/benches/ardupilot/ekf3/main.cpp, plus the whole run.
Phase phases[] = {
    {"ground", 45, 60, {}, {}, {}, {}, {}, {}},
    {"climb", 62, 70, {}, {}, {}, {}, {}, {}},
    {"manoeuvre", 70, 110, {}, {}, {}, {}, {}, {}},
    {"all", 0, 1000, {}, {}, {}, {}, {}, {}},
};

uint64_t function_start;
uint64_t kernel_start;
uint32_t kernel_calls;

void add_kernel(uint32_t instructions)
{
    for (Phase &p : phases) {
        if (fxp_frame >= p.from_s * FXP_LOOP_HZ && fxp_frame < p.to_s * FXP_LOOP_HZ) {
            p.kernel.add(instructions);
        }
    }
}

#if FXP_MODE == 1
char line[16 + 1192 * 8 + 2];
char *put_word(char *out, uint32_t word)
{
    static const char digits[] = "0123456789abcdef";
    for (int shift = 28; shift >= 0; shift -= 4) {
        *out++ = digits[(word >> shift) & 0xf];
    }
    return out;
}

char *put_words(char *out, const void *data, size_t bytes)
{
    const uint8_t *p = static_cast<const uint8_t *>(data);
    for (size_t i = 0; i < bytes; i += 4) {
        uint32_t word;
        memcpy(&word, p + i, 4);
        out = put_word(out, word);
    }
    return out;
}

float p_in[24][24];

// One record: call index, frame, inputs, P before, P after (1192 words).
void capture(float (*P)[24], const CovInputs &in)
{
    static_assert(sizeof(CovInputs) == 38 * 4, "CovInputs must be 38 words");
    memcpy(p_in, P, sizeof p_in);
    const uint64_t start = bench_instret();
    kernel_orig(P, in);
    add_kernel(uint32_t(bench_instret() - start));
    if (kernel_calls % FXP_CAPTURE_EVERY != 0) {
        return;
    }
    char *out = line;
    memcpy(out, "CAP ", 4);
    out += 4;
    out = put_word(out, kernel_calls);
    out = put_word(out, fxp_frame);
    out = put_words(out, &in, sizeof in);
    out = put_words(out, p_in, sizeof p_in);
    out = put_words(out, P, sizeof p_in);
    *out++ = '\n';
    *out = '\0';
    fputs(line, stdout);
}
#endif

#if FXP_MODE == 4
float p_in[24][24];
float p_fixed[24][24];
float p_restruct[24][24];
double p_ref[24][24];
double p_orig[24][24];

void compare(float (*P)[24], const CovInputs &in)
{
    const int n = int(in.state_index_lim) + 1;
    memcpy(p_in, P, sizeof p_in);
    kernel_double(p_in, in, p_ref);
    const uint64_t start = bench_instret();
    kernel_orig(P, in);
    add_kernel(uint32_t(bench_instret() - start));
    for (int i = 0; i < 24; i++) {
        for (int j = 0; j < 24; j++) {
            p_orig[i][j] = P[i][j];
        }
    }
    memcpy(p_fixed, p_in, sizeof p_fixed);
    const bool fixed_done = kernel_fixed(p_fixed, in);
    memcpy(p_restruct, p_in, sizeof p_restruct);
    kernel_restruct(p_restruct, in);
    for (Phase &p : phases) {
        if (fxp_frame < p.from_s * FXP_LOOP_HZ || fxp_frame >= p.to_s * FXP_LOOP_HZ) {
            continue;
        }
        stats_add(p.orig_vs_double, P, p_ref, n);
        if (fixed_done) {
            stats_add(p.fixed_vs_double, p_fixed, p_ref, n);
            stats_add(p.fixed_vs_orig, p_fixed, p_orig, n);
        }
        stats_add(p.restruct_vs_double, p_restruct, p_ref, n);
    }
}
#endif

}

bool fxp_kernel(float (*P)[24], const CovInputs &in)
{
    kernel_calls++;
    fxp_last_p = P;
#if FXP_MODE == 0
    (void)in;
    kernel_start = bench_instret();
    return false;
#elif FXP_MODE == 1
    capture(P, in);
    return true;
#elif FXP_MODE == 2
    const uint64_t start = bench_instret();
    kernel_restruct(P, in);
    add_kernel(uint32_t(bench_instret() - start));
    return true;
#elif FXP_MODE == 3
    const uint64_t start = bench_instret();
    const bool done = kernel_fixed(P, in);
    add_kernel(uint32_t(bench_instret() - start));
    return done;
#elif FXP_MODE == 4
    compare(P, in);
    return true;
#endif
}

void fxp_kernel_end() { add_kernel(uint32_t(bench_instret() - kernel_start)); }

FxpCovScope::FxpCovScope() { function_start = bench_instret(); }

FxpCovScope::~FxpCovScope()
{
    const uint32_t instructions = uint32_t(bench_instret() - function_start);
    for (Phase &p : phases) {
        if (fxp_frame >= p.from_s * FXP_LOOP_HZ && fxp_frame < p.to_s * FXP_LOOP_HZ) {
            p.function.add(instructions);
        }
    }
}

void fxp_report()
{
    for (const Phase &p : phases) {
        const auto mean = [](const Count &c) {
            return (unsigned long)(c.calls ? c.sum / c.calls : 0);
        };
        printf("FXP mode=%d phase=%s kernel_calls=%lu kernel_mean=%lu kernel_min=%lu "
               "kernel_max=%lu function_calls=%lu function_mean=%lu function_max=%lu\n",
               FXP_MODE, p.name, (unsigned long)p.kernel.calls, mean(p.kernel),
               (unsigned long)p.kernel.min, (unsigned long)p.kernel.max,
               (unsigned long)p.function.calls, mean(p.function), (unsigned long)p.function.max);
#if FXP_MODE == 4
        char prefix[48];
        snprintf(prefix, sizeof prefix, "ERR phase=%s", p.name);
        stats_print(prefix, "orig_vs_double", p.orig_vs_double);
        stats_print(prefix, "fixed_vs_double", p.fixed_vs_double);
        stats_print(prefix, "restruct_vs_double", p.restruct_vs_double);
        stats_print(prefix, "fixed_vs_orig", p.fixed_vs_orig);
#endif
    }
    printf("FXP counters input_saturated=%lu output_overflow=%lu sum_overflow=%lu fallback=%lu\n",
           (unsigned long)fixed_counters.input_saturated,
           (unsigned long)fixed_counters.output_overflow,
           (unsigned long)fixed_counters.sum_overflow, (unsigned long)fixed_counters.fallback);
}
