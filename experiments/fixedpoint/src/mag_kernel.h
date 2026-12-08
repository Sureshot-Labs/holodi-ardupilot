// The arithmetic of ArduPilot's 3-axis magnetometer fusion
// (NavEKF3_core::FuseMagnetometer) on the covariance matrix, as two kernels:
//
//   innovation variances  S_k = H_k P H_k^T + R for the three axes, all from the P
//                         before fusion (ArduPilot computes all three first)
//   one axis update       H_k; K = mask * P H_k^T / S_k; KHP = K H_k P; the health check
//                         KHP_ii <= P_ii; P -= KHP; ForceSymmetry()
//
// Everything else of FuseMagnetometer (predicted field, R, test ratios, state
// correction, ConstrainVariances between the axes, fault handling) stays ArduPilot's
// own float code in every variant (tools/gen_magfusion.py).
#pragma once

#include <stdint.h>

// The kernels' inputs, named after ArduPilot's locals and members.
struct MagInputs {
    uint32_t state_index_lim; // stateIndexLim: P is (lim+1) x (lim+1)
    float q[4];               // attitude quaternion
    float mag_d;              // magD, earth field down
    float sh[9];              // SH_MAG, common subexpressions of H
    float r;                  // R_MAG, observation noise variance
    bool inhibit_dang_bias;   // inhibitDelAngBiasStates
    bool inhibit_dvel_bias;   // inhibitDelVelBiasStates
    bool dvel_axis_inhibit[3]; // dvelBiasAxisInhibit
    bool inhibit_mag;         // inhibitMagStates
    bool inhibit_wind;        // inhibitWindStates
    bool wind_as_truth;       // treatWindStatesAsTruth
};

// ArduPilot's code, cut out by tools/gen_magfusion.py (single precision, as in the EKF).
void mag_innov_orig(const float (*P)[24], const MagInputs &in, float *var);
// Returns healthyFusion; P is updated only if true. K gets 24 entries.
bool mag_axis_orig(float (*P)[24], const MagInputs &in, int axis, float var, float *K);
// The same code in double precision (reference; P is not changed).
void mag_innov_double(const float (*P)[24], const MagInputs &in, double *var);
bool mag_axis_double(double (*P)[24], const MagInputs &in, int axis, double var, double *K);

// Same algebra in single precision, written as a rank-one update: v = H P (8 n
// products), K = mask * v / S, P_ij -= K_i v_j (one triangle, mirrored).
void mag_innov_restruct(const float (*P)[24], const MagInputs &in, float *var);
bool mag_axis_restruct(float (*P)[24], const MagInputs &in, int axis, float var, float *K);

// Fixed point (src/mag_fixed.cpp). float_update selects variant (b): v, S, K in
// fixed point, the covariance update P -= K v^T in float. Otherwise (a): all of it
// in fixed point. Both fall back to the original if they refuse the inputs.
void mag_innov_fixed(const float (*P)[24], const MagInputs &in, float *var);
bool mag_axis_fixed(float (*P)[24], const MagInputs &in, int axis, float var, float *K,
                    bool float_update);

// Range checks of the fixed-point kernels since start.
struct MagCounters {
    uint32_t input_saturated; // |P_ij| >= 2 sqrt(P_ii P_jj) on conversion
    uint32_t gain_saturated;  // |g_i| >= 1: P not positive semi-definite
    uint32_t update_overflow; // a covariance element left the int32 range (checked build)
    uint32_t output_overflow; // a result too large for a float
    uint32_t fallback;        // calls refused (fewer than 22 states, gain mask beyond them)
};
extern MagCounters mag_counters;

// Profile build of the original (MAG_PROFILE): sums of the instruction counter at
// five points of every axis call: start, H and K done, KHP and the health check
// done, P -= KHP done, ForceSymmetry done.
#define MAG_PROFILE_STAGES 5
extern uint64_t mag_profile[MAG_PROFILE_STAGES];
