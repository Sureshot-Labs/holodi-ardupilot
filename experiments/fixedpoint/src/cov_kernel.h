// The covariance-prediction kernel of ArduPilot's EKF3: the generated block of
// NavEKF3_core::CovariancePrediction that computes P' = F P F^T + G Q G^T and the
// process-noise diagonal, from "// intermediate calculations" through the copy of
// nextP into P. Everything before (time step, noise variances, state resets) and
// after (ConstrainVariances, tilt error variance) stays ArduPilot's own float code.
#pragma once

#include <stdint.h>

// The kernel's inputs, named as in ArduPilot's function. Single precision, as
// ArduPilot builds EKF3 on boards without a double-precision FPU.
struct CovInputs {
    uint32_t state_index_lim; // stateIndexLim: P is (lim+1) x (lim+1)
    float q[4];               // attitude quaternion
    float da[3];              // delta angle of this step (rad)
    float da_b[3];            // delta angle bias states
    float dv[3];              // delta velocity of this step (m/s)
    float dv_b[3];            // delta velocity bias states
    float dt;                 // prediction step (s)
    float da_var[3];          // delta angle noise variance
    float dv_var[3];          // delta velocity noise variance
    float process_noise[14];  // added to the diagonal of states 10..23
};

// Each replaces P (24 x 24, row-major, both triangles) by the predicted
// covariance, as the original block does. Only rows/columns 0..lim are written.

// The original block, compiled from the extracted source (tools/gen_kernel.py).
void kernel_orig(float (*P)[24], const CovInputs &in);
// Same algebra, same precision, written as the sparse product F P F^T.
void kernel_restruct(float (*P)[24], const CovInputs &in);
// Fixed point: per-state power-of-two scaling, 32-bit integer arithmetic.
// Returns false (and leaves P untouched) if it refuses the inputs (see there).
bool kernel_fixed(float (*P)[24], const CovInputs &in);
// The original block in double precision, for accuracy reference. P is not
// changed; the result goes to out.
void kernel_double(const float (*P)[24], const CovInputs &in, double (*out)[24]);

// Counters of the fixed-point kernel's range checks since start.
struct FixedCounters {
    uint32_t input_saturated;  // |P_ij| >= 2 sqrt(P_ii P_jj): clipped on conversion
    uint32_t output_overflow;  // result too large for a float (never expected)
    uint32_t sum_overflow;     // a 32-bit accumulation wrapped (checked build only)
    uint32_t fallback;         // calls refused (quaternion out of range, unequal axis noise)
};
extern FixedCounters fixed_counters;

// Profile build (FX_PROFILE): sums of the instruction counter at six points of
// every call: start, F built and scaled, Q converted, A = F' Q done, outputs
// converted, written back. Differences of consecutive sums are the stages' cost.
#define FIXED_PROFILE_STAGES 6
extern uint64_t fixed_profile[FIXED_PROFILE_STAGES];
