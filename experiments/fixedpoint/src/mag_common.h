// Observation Jacobian and gain mask of 3-axis magnetometer fusion, shared by the
// restructured and the fixed-point kernels. The formulas are those of
// FuseMagnetometer (mag_hk.inc); the per-call comparison against the extracted
// original checks them.
#pragma once

#include <stdint.h>

#include "mag_kernel.h"

// The 8 nonzero entries of H for one axis: states 0..3, 16..18 and the axis's body
// field state 19 + axis (entry 1).
struct MagJacobian {
    uint8_t idx[8];
    float h[8];
};

inline MagJacobian mag_jacobian(const MagInputs &in, int axis)
{
    const float q0 = in.q[0], q1 = in.q[1], q2 = in.q[2], q3 = in.q[3];
    const float *sh = in.sh;
    const float h0 = sh[7] + sh[8] - 2.0f * in.mag_d * q2; // SK_M*[2]
    MagJacobian j = {{0, 1, 2, 3, 16, 17, 18, uint8_t(19 + axis)}, {}};
    if (axis == 0) {
        const float h[8] = {h0,
                            sh[0],
                            -sh[1],
                            sh[2],
                            sh[5] - sh[4] - sh[3] + sh[6],
                            2.0f * q0 * q3 + 2.0f * q1 * q2,
                            2.0f * q1 * q3 - 2.0f * q0 * q2,
                            1.0f};
        for (int t = 0; t < 8; t++) {
            j.h[t] = h[t];
        }
    } else if (axis == 1) {
        const float h[8] = {sh[2],
                            sh[1],
                            sh[0],
                            2.0f * in.mag_d * q2 - sh[8] - sh[7],
                            2.0f * q1 * q2 - 2.0f * q0 * q3,
                            sh[4] - sh[3] - sh[5] + sh[6],
                            2.0f * q0 * q1 + 2.0f * q2 * q3,
                            1.0f};
        for (int t = 0; t < 8; t++) {
            j.h[t] = h[t];
        }
    } else {
        const float h[8] = {sh[1],
                            -sh[2],
                            h0,
                            sh[0],
                            2.0f * q0 * q2 + 2.0f * q1 * q3,
                            2.0f * q2 * q3 - 2.0f * q0 * q1,
                            sh[3] - sh[4] - sh[5] + sh[6],
                            1.0f};
        for (int t = 0; t < 8; t++) {
            j.h[t] = h[t];
        }
    }
    return j;
}

// kalman_mask of FuseMagnetometer: bit i set if K_i is computed (else zero).
inline uint32_t mag_gain_mask(const MagInputs &in)
{
    uint32_t mask = (1u << 10) - 1;
    if (!in.inhibit_dang_bias) {
        mask |= 7u << 10;
    }
    if (!in.inhibit_dvel_bias) {
        for (int k = 0; k < 3; k++) {
            if (!in.dvel_axis_inhibit[k]) {
                mask |= 1u << (13 + k);
            }
        }
    }
    if (!in.inhibit_mag) {
        mask |= 0x3fu << 16;
    }
    if (!in.inhibit_wind && !in.wind_as_truth) {
        mask |= 3u << 22;
    }
    return mask;
}
