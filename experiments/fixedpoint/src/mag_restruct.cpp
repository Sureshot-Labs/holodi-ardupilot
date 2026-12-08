// Magnetometer fusion arithmetic in single precision, written as what it is: a
// rank-one update. With v = H P (P symmetric), K = mask * v / S and
// KHP_ij = K_i v_j, ArduPilot's P - KHP followed by ForceSymmetry is
//   P_ij - (K_i v_j + K_j v_i) / 2,
// which for two states whose gains are both computed is P_ij - v_i v_j / S. The
// generated code spends 8 products per element on KHP; this spends one.

#include "mag_common.h"
#include "mag_kernel.h"

void mag_innov_restruct(const float (*P)[24], const MagInputs &in, float *var)
{
    for (int axis = 0; axis < 3; axis++) {
        const MagJacobian jac = mag_jacobian(in, axis);
        float s = 0.0f;
        for (int t = 0; t < 8; t++) {
            float row = 0.0f;
            for (int u = 0; u < 8; u++) {
                row += jac.h[u] * P[jac.idx[u]][jac.idx[t]];
            }
            s += jac.h[t] * row;
        }
        var[axis] = s + in.r;
    }
}

bool mag_axis_restruct(float (*P)[24], const MagInputs &in, int axis, float var, float *K)
{
    const int n = int(in.state_index_lim) + 1;
    const MagJacobian jac = mag_jacobian(in, axis);
    const uint32_t mask = mag_gain_mask(in);
    float v[24];
    for (int j = 0; j < n; j++) {
        float sum = 0.0f;
        for (int t = 0; t < 8; t++) {
            sum += jac.h[t] * P[jac.idx[t]][j];
        }
        v[j] = sum;
    }
    const float inv = 1.0f / var;
    bool all = true;
    for (int i = 0; i < 24; i++) {
        const bool on = (mask >> i) & 1u;
        K[i] = on && i < n ? inv * v[i] : 0.0f;
        all = all && (on || i >= n);
    }
    for (int i = 0; i < n; i++) {
        if (K[i] * v[i] > P[i][i]) {
            return false;
        }
    }
    for (int i = 0; i < n; i++) {
        for (int j = i; j < n; j++) {
            const float khp = all ? K[i] * v[j] : 0.5f * (K[i] * v[j] + K[j] * v[i]);
            const float value = P[i][j] - khp;
            P[i][j] = value;
            P[j][i] = value;
        }
    }
    return true;
}
