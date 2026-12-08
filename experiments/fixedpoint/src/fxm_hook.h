// Hook into the experiment's copies of AP_NavEKF3_MagFusion.cpp
// (tools/gen_magfusion.py). MagFusion_hooked.cpp calls fxm_innov_var() and
// fxm_axis() in place of the generated arithmetic; both copies count every
// FuseMagnetometer call with FxmScope. FXM_MODE (compile time) selects:
//   0 orig      MagFusion_counted.cpp: ArduPilot's code in place (only counts)
//   1 capture   the extracted original kernels; every axis call's inputs and result
//               are printed as MAG lines (FXM_CAPTURE_EVERY-th fusion call)
//   2 restruct  the rank-one float kernels
//   3 fixed     fixed point, variant (a): all matrix arithmetic in fixed point
//   4 fixedb    fixed point, variant (b): covariance update in float
//   5 compare   the original drives the filter; the other kernels and the double
//               reference run on copies of the same input, errors are tallied
#pragma once

#include <stdint.h>

#include "mag_kernel.h"

void fxm_innov_var(const float (*P)[24], const MagInputs &in, float *var);
bool fxm_axis(float (*P)[24], const MagInputs &in, int axis, float var, float *K);

// Counts the instructions of one FuseMagnetometer call; fused is ArduPilot's
// magFusePerformed (cleared before the call, set when an axis was fused).
struct FxmScope {
    explicit FxmScope(const bool &fused);
    ~FxmScope();
    const bool &fused;
};

// Prints the per-phase summary (FXM, MERR lines).
void fxm_report();
