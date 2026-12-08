// The whole-vehicle side of the fixed-point EKF3 kernels of
// experiments/fixedpoint: what the patched copies of AP_NavEKF3_core.cpp and
// AP_NavEKF3_MagFusion.cpp (tools/gen_kernel.py, tools/gen_magfusion.py) call.
// The experiment's own hooks count instructions and compare kernels; these
// only select a kernel at compile time:
//   BAOCHIP_FXP_COV  1: covariance prediction in fixed point (kernel_fixed)
//   BAOCHIP_FXP_MAG  2: 3-axis magnetometer fusion as a rank-one float update
//                    3: in fixed point, variant (a)
// A kernel that refuses its inputs leaves the call to ArduPilot's float code;
// the refusals and range clips are counted and printed at the end of the run.

#include <stdio.h>

#include "fxm_hook.h"
#include "fxp_hook.h"

#ifndef BAOCHIP_FXP_COV
#error "BAOCHIP_FXP_COV must be defined (0 or 1)"
#endif
#ifndef BAOCHIP_FXP_MAG
#error "BAOCHIP_FXP_MAG must be defined (0, 2 or 3)"
#endif

bool fxp_kernel(float (*P)[24], const CovInputs &in)
{
#if BAOCHIP_FXP_COV
    return kernel_fixed(P, in);
#else
    (void)P;
    (void)in;
    return false;
#endif
}

void fxp_kernel_end() {}

FxpCovScope::FxpCovScope() {}

FxpCovScope::~FxpCovScope() {}

void fxm_innov_var(const float (*P)[24], const MagInputs &in, float *var)
{
#if BAOCHIP_FXP_MAG == 3
    mag_innov_fixed(P, in, var);
#elif BAOCHIP_FXP_MAG == 2
    mag_innov_restruct(P, in, var);
#else
    mag_innov_orig(P, in, var);
#endif
}

bool fxm_axis(float (*P)[24], const MagInputs &in, int axis, float var, float *K)
{
#if BAOCHIP_FXP_MAG == 3
    return mag_axis_fixed(P, in, axis, var, K, false);
#elif BAOCHIP_FXP_MAG == 2
    return mag_axis_restruct(P, in, axis, var, K);
#else
    return mag_axis_orig(P, in, axis, var, K);
#endif
}

FxmScope::FxmScope(const bool &fused_flag) : fused(fused_flag) {}

FxmScope::~FxmScope() {}

// Called by Bench.cpp when the flight is over.
void baochip_fxp_report()
{
    printf("COPTER fxp cov=%d mag=%d cov_input_saturated=%lu cov_output_overflow=%lu "
           "cov_fallback=%lu mag_input_saturated=%lu mag_gain_saturated=%lu "
           "mag_output_overflow=%lu mag_fallback=%lu\n",
           BAOCHIP_FXP_COV, BAOCHIP_FXP_MAG, (unsigned long)fixed_counters.input_saturated,
           (unsigned long)fixed_counters.output_overflow, (unsigned long)fixed_counters.fallback,
           (unsigned long)mag_counters.input_saturated,
           (unsigned long)mag_counters.gain_saturated,
           (unsigned long)mag_counters.output_overflow, (unsigned long)mag_counters.fallback);
}
