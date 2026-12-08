// The covariance prediction in single-precision float, written as the sparse
// product P' = F P F^T + G Q G^T instead of ArduPilot's generated expressions.
// Same precision as the original; only the order and number of operations
// differ. F is the identity except rows 0..9:
//   quaternion rows 0..3: columns 0..3 and gyro bias 10..12
//   velocity rows 4..6:   columns 0..3, itself, accelerometer bias 13..15
//   position rows 7..9:   itself and velocity (dt)
// G is F's bias columns (10..12 for delta angle noise, 13..15 for delta velocity
// noise), so the noise term only touches the blocks 0..3 and 4..6.

#include "cov_kernel.h"

namespace {

struct FloatF {
    float quat[4][6];   // rows 0..3, columns quat_col[i][0..5]
    float vel[3][7];    // rows 4..6, columns 0, 1, 2, 3, 13, 14, 15
    float dt;           // rows 7..9: column i-3
};

const uint8_t QUAT_COL[4][6] = {
    {1, 2, 3, 10, 11, 12}, {0, 2, 3, 10, 11, 12}, {0, 1, 3, 10, 11, 12}, {0, 1, 2, 10, 11, 12}};
const uint8_t VEL_COL[7] = {0, 1, 2, 3, 13, 14, 15};

// F from the quaternion, the bias-corrected delta angle and delta velocity, as
// in ArduPilot's generated code (PS6..PS13, PS43.., PS171..PS217).
void build_f(const CovInputs &in, FloatF &f)
{
    const float q0 = in.q[0], q1 = in.q[1], q2 = in.q[2], q3 = in.q[3];
    const float ax = 0.5f * (in.da[0] - in.da_b[0]);
    const float ay = 0.5f * (in.da[1] - in.da_b[1]);
    const float az = 0.5f * (in.da[2] - in.da_b[2]);
    const float h0 = 0.5f * q0, h1 = 0.5f * q1, h2 = 0.5f * q2, h3 = 0.5f * q3;
    const float quat[4][6] = {{-ax, -ay, -az, h1, h2, h3},
                              {ax, az, -ay, -h0, h3, -h2},
                              {ay, -az, ax, -h3, -h0, h1},
                              {az, ay, -ax, h2, -h1, -h0}};
    const float vx = in.dv[0] - in.dv_b[0];
    const float vy = in.dv[1] - in.dv_b[1];
    const float vz = in.dv[2] - in.dv_b[2];
    const float q00 = q0 * q0, q11 = q1 * q1, q22 = q2 * q2, q33 = q3 * q3;
    const float q01 = q0 * q1, q02 = q0 * q2, q03 = q0 * q3;
    const float q12 = q1 * q2, q13 = q1 * q3, q23 = q2 * q3;
    (void)q00;
    // Derivative of the rotated delta velocity with respect to the quaternion.
    const float vel_q[3][4] = {
        {2 * (vz * q2 - vy * q3), 2 * (vy * q2 + vz * q3), 2 * (vz * q0 + vy * q1 - 2 * vx * q2),
         -2 * (vy * q0 - vz * q1 + 2 * vx * q3)},
        {-2 * (vz * q1 - vx * q3), -2 * (vz * q0 + 2 * vy * q1 - vx * q2),
         2 * (vz * q3 + vx * q1), 2 * (vz * q2 - 2 * vy * q3 + vx * q0)},
        {2 * (vy * q1 - vx * q2), 2 * (vy * q0 - 2 * vz * q1 + vx * q3),
         -2 * (2 * vz * q2 - vy * q3 + vx * q0), 2 * (vy * q2 + vx * q1)}};
    // Minus the body-to-earth rotation matrix: the delta velocity bias columns.
    const float vel_b[3][3] = {{2 * q22 + 2 * q33 - 1, 2 * (q03 - q12), -2 * (q13 + q02)},
                               {-2 * (q12 + q03), 2 * q33 - 1 + 2 * q11, 2 * (q01 - q23)},
                               {2 * (q02 - q13), -2 * (q23 + q01), 2 * q22 + 2 * q11 - 1}};
    for (int i = 0; i < 4; i++) {
        for (int t = 0; t < 6; t++) {
            f.quat[i][t] = quat[i][t];
        }
    }
    for (int i = 0; i < 3; i++) {
        for (int t = 0; t < 4; t++) {
            f.vel[i][t] = vel_q[i][t];
        }
        for (int t = 0; t < 3; t++) {
            f.vel[i][4 + t] = vel_b[i][t];
        }
    }
    f.dt = in.dt;
}

// Row i (0..9) of F P, columns 0..ncol-1.
void f_times_p(const FloatF &f, const float (*P)[24], int ncol, float (*a)[24])
{
    for (int i = 0; i < 4; i++) {
        const uint8_t *col = QUAT_COL[i];
        const float *c = f.quat[i];
        for (int j = 0; j < ncol; j++) {
            a[i][j] = P[i][j] + c[0] * P[col[0]][j] + c[1] * P[col[1]][j] + c[2] * P[col[2]][j] +
                      c[3] * P[col[3]][j] + c[4] * P[col[4]][j] + c[5] * P[col[5]][j];
        }
    }
    for (int i = 4; i < 7; i++) {
        const float *c = f.vel[i - 4];
        for (int j = 0; j < ncol; j++) {
            a[i][j] = P[i][j] + c[0] * P[0][j] + c[1] * P[1][j] + c[2] * P[2][j] +
                      c[3] * P[3][j] + c[4] * P[13][j] + c[5] * P[14][j] + c[6] * P[15][j];
        }
    }
    for (int i = 7; i < 10; i++) {
        for (int j = 0; j < ncol; j++) {
            a[i][j] = P[i][j] + f.dt * P[i - 3][j];
        }
    }
}

// (F P F^T)[i][j] for i <= j <= 9 from row i of F P.
float times_f_row(const FloatF &f, const float *a, int j)
{
    if (j < 4) {
        const uint8_t *col = QUAT_COL[j];
        const float *c = f.quat[j];
        return a[j] + c[0] * a[col[0]] + c[1] * a[col[1]] + c[2] * a[col[2]] + c[3] * a[col[3]] +
               c[4] * a[col[4]] + c[5] * a[col[5]];
    }
    if (j < 7) {
        const float *c = f.vel[j - 4];
        return a[j] + c[0] * a[0] + c[1] * a[1] + c[2] * a[2] + c[3] * a[3] + c[4] * a[13] +
               c[5] * a[14] + c[6] * a[15];
    }
    return a[j] + f.dt * a[j - 3];
}

// G Q G^T for i <= j, both in 0..3 or both in 4..6.
float noise(const FloatF &f, const CovInputs &in, int i, int j)
{
    if (j < 4) {
        return f.quat[i][3] * f.quat[j][3] * in.da_var[0] +
               f.quat[i][4] * f.quat[j][4] * in.da_var[1] +
               f.quat[i][5] * f.quat[j][5] * in.da_var[2];
    }
    const float *ci = f.vel[i - 4];
    const float *cj = f.vel[j - 4];
    return ci[4] * cj[4] * in.dv_var[0] + ci[5] * cj[5] * in.dv_var[1] +
           ci[6] * cj[6] * in.dv_var[2];
}

float a_rows[10][24];
float next_low[10][24]; // rows 0..9 of P', columns >= row

}

void kernel_restruct(float (*P)[24], const CovInputs &in)
{
    const int n = int(in.state_index_lim) + 1;
    const int ncol = n > 16 ? n : 16;
    FloatF f;
    build_f(in, f);
    f_times_p(f, P, ncol, a_rows);
    for (int i = 0; i < 10; i++) {
        for (int j = i; j < 10; j++) {
            float value = times_f_row(f, a_rows[i], j);
            if ((i < 4 && j < 4) || (i >= 4 && i < 7 && j < 7)) {
                value += noise(f, in, i, j);
            }
            next_low[i][j] = value;
        }
        for (int j = 10; j < n; j++) {
            next_low[i][j] = a_rows[i][j];
        }
    }
    // Position variance above 1e4: rows and columns 7 and 8 keep their old values.
    const bool hold_position = (P[7][7] + P[8][8]) > 1e4f;
    for (int i = 0; i < 10 && i < n; i++) {
        for (int j = i; j < n; j++) {
            const bool held = hold_position && (i == 7 || i == 8 || j == 7 || j == 8);
            const float value = held ? P[i][j] : next_low[i][j];
            P[i][j] = value;
            P[j][i] = value;
        }
    }
    for (int i = 10; i < n; i++) {
        P[i][i] = P[i][i] + in.process_noise[i - 10];
        for (int j = i + 1; j < n; j++) {
            P[j][i] = P[i][j];
        }
    }
}
