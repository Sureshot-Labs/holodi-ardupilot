// Hook into the experiment's copy of AP_NavEKF3_core.cpp (tools/gen_kernel.py).
// The copy calls fxp_kernel() where the generated covariance block begins; if
// it returns true, the block is skipped. FXP_MODE (compile time) selects:
//   0 orig      the original block runs in place (the hook only counts)
//   1 capture   kernel_orig runs; every FXP_CAPTURE_EVERY-th call's inputs and
//               result are printed as CAP lines
//   2 restruct  kernel_restruct replaces the block
//   3 fixed     kernel_fixed replaces the block (falls back to the original)
//   4 compare   kernel_orig runs; kernel_fixed, kernel_restruct and the double
//               reference run on copies of the same input, errors are tallied
#pragma once

#include <stdint.h>

#include "cov_kernel.h"

bool fxp_kernel(float (*P)[24], const CovInputs &in);
void fxp_kernel_end();

// Counts the instructions of one CovariancePrediction call.
struct FxpCovScope {
    FxpCovScope();
    ~FxpCovScope();
};

// Main-loop frame of the current UpdateFilter() call (set by ekf_main.cpp).
extern uint32_t fxp_frame;
// The covariance matrix of the last kernel call (for the trace).
extern const float (*fxp_last_p)[24];
// Prints the per-phase summary (FXP lines).
void fxp_report();
