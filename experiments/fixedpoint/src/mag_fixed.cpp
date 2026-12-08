// Magnetometer fusion arithmetic in fixed point, RV32IM integer instructions except
// one sqrtf and one division per axis (1/sqrt(S)) and, in the innovation
// variances, the float addition of R.
//
// Algebra (see mag_restruct.cpp): with v = H P and K = mask * v / S, ArduPilot's
// update P - KHP followed by ForceSymmetry is P_ij - w_ij v_i v_j / S with
// w_ij = (m_i + m_j) / 2 (m: the gain mask).
//
// Number formats
// - Per-state power-of-two scale 2^e_k with P_kk / 4^e_k in [1/4, 1), recomputed
//   from P's diagonal on every call (as the covariance-prediction kernel):
//   Q = S^-1 P S^-1 in Q1.30, |Q_kj| <= 1 for a positive semi-definite P.
// - H scaled by the same exponents, h~_k = H_k 2^e_k, one exponent for the 8
//   nonzero entries of the axis, each below 2^30.
// - v~_j = sum_k h~_k Q_kj (8 products) is accumulated in 64 bits, exact, then the
//   n values are brought to one exponent with the largest below 2^31.
// - g_i = v_i / (2^e_i sqrt(S)). For a positive semi-definite P and R > 0,
//   g_i^2 <= Q_ii (h~ Q h~^T) / S < Q_ii < 1 (Cauchy-Schwarz), so g fits Q0.31
//   (int32, range [-1, 1)); larger values are clipped and counted.
// - The update is then Q'_ij = Q_ij - w_ij g_i g_j: one mulh per element
//   (Q0.31 x Q0.31, upper 32 bits = Q1.30), no exponent handling, and the
//   per-state scaling cancels out. The subtraction of nearly equal numbers
//   happens on 30-bit integers whose unit is 2^-30 of the pair's scale
//   sqrt(P_ii P_jj); float rounds both operands to 2^-24 of their own size first.
// - K_i = m_i g_i 2^e_i / sqrt(S), converted to float.

#include <math.h>
#include <string.h>

#include "mag_common.h"
#include "mag_kernel.h"

MagCounters mag_counters;

#ifdef MAG_PROFILE
extern "C" uint64_t bench_instret(void);
uint64_t mag_fixed_profile[MAG_PROFILE_STAGES];
#define PROFILE(stage) (mag_fixed_profile[stage] += bench_instret())
#else
#define PROFILE(stage) ((void)0)
#endif

namespace {

constexpr int32_t NO_EXPONENT = -200; // exponent of a zero variance

struct Mini { // m * 2^x
    int32_t m;
    int32_t x;
};

inline uint32_t bits_of(float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof bits);
    return bits;
}

inline float float_of(uint32_t bits)
{
    float value;
    memcpy(&value, &bits, sizeof value);
    return value;
}

inline int32_t mulh(int32_t a, int32_t b) { return int32_t((int64_t(a) * b) >> 32); }

// Index of the highest set bit of a byte (MSB8[0] unused).
struct MsbTable {
    uint8_t bit[256];
    constexpr MsbTable() : bit()
    {
        for (int i = 2; i < 256; i++) {
            bit[i] = uint8_t(bit[i / 2] + 1);
        }
    }
};
constexpr MsbTable MSB8;

// Index of the highest set bit; x != 0 (RV32IM has no count-leading-zeros).
inline int msb32(uint32_t x)
{
    if (x >> 24) {
        return 24 + MSB8.bit[x >> 24];
    }
    if (x >> 16) {
        return 16 + MSB8.bit[x >> 16];
    }
    if (x >> 8) {
        return 8 + MSB8.bit[x >> 8];
    }
    return MSB8.bit[x];
}

inline int msb64(uint64_t x)
{
    const uint32_t high = uint32_t(x >> 32);
    return high != 0 ? 32 + msb32(high) : msb32(uint32_t(x));
}

inline uint32_t magnitude(int32_t v) { return v < 0 ? 0u - uint32_t(v) : uint32_t(v); }
inline uint64_t magnitude64(int64_t v) { return v < 0 ? 0u - uint64_t(v) : uint64_t(v); }

// m * 2^s for an exponent change s; the caller rules out overflow.
inline int32_t shifted(int32_t m, int32_t s)
{
    return s >= 0 ? m << s : (s < -31 ? 0 : m >> -s);
}

// Float bits to the integer x * 2^-lsb, truncated toward zero; values of 2^(31 + lsb)
// or more saturate (counted).
inline int32_t to_fixed(uint32_t bits, int32_t lsb)
{
    const int32_t exponent = int32_t((bits >> 23) & 0xff);
    if (exponent == 0) {
        return 0;
    }
    const int32_t mantissa = int32_t((bits & 0x7fffff) | 0x800000);
    const int32_t shift = exponent - 150 - lsb;
    int32_t value;
    if (shift >= 0) {
        if (shift > 7) {
            mag_counters.input_saturated++;
            value = INT32_MAX;
        } else {
            value = mantissa << shift;
        }
    } else {
        value = shift < -24 ? 0 : mantissa >> -shift;
    }
    return int32_t(bits) < 0 ? -value : value;
}

inline Mini mini_of(float value)
{
    const uint32_t bits = bits_of(value);
    const int32_t exponent = int32_t((bits >> 23) & 0xff);
    if (exponent == 0) {
        return {0, NO_EXPONENT};
    }
    const int32_t mantissa = int32_t((bits & 0x7fffff) | 0x800000);
    return {int32_t(bits) < 0 ? -mantissa : mantissa, exponent - 150};
}

// m * 2^x to float, round half up; flushes results below 2^-126 to zero.
float to_float(int32_t m, int32_t x)
{
    if (m == 0) {
        return 0.0f;
    }
    const uint32_t sign = uint32_t(m) & 0x80000000u;
    const uint32_t a = magnitude(m);
    int bit = msb32(a);
    uint32_t mantissa;
    if (bit > 23) {
        const int shift = bit - 23;
        mantissa = (a + (1u << (shift - 1))) >> shift;
        if (mantissa >> 24) {
            mantissa >>= 1;
            bit++;
        }
    } else {
        mantissa = a << (23 - bit);
    }
    const int32_t exponent = bit + x + 127;
    if (exponent <= 0) {
        return float_of(sign);
    }
    if (exponent >= 255) {
        mag_counters.output_overflow++;
        return float_of(sign | 0x7f800000u);
    }
    return float_of(sign | (uint32_t(exponent) << 23) | (mantissa & 0x7fffffu));
}

// A 64-bit value s * 2^x to float (through 31 significant bits).
float wide_to_float(int64_t s, int32_t x)
{
    if (s == 0) {
        return 0.0f;
    }
    const int shift = msb64(magnitude64(s)) - 30;
    return shift > 0 ? to_float(int32_t(s >> shift), x + shift) : to_float(int32_t(s), x);
}

// Per-state scale: P_kk / 4^e in [1/4, 1).
inline int32_t state_exponent(float variance)
{
    const int32_t exponent = int32_t((bits_of(variance) >> 23) & 0xff);
    return exponent == 0 ? NO_EXPONENT : (exponent - 125) >> 1;
}

int32_t q[24][24]; // Q = S^-1 P S^-1, Q1.30, only the entries a kernel converted
int32_t e[24];

inline void convert(const float (*P)[24], int i, int j)
{
    q[i][j] = e[i] == NO_EXPONENT || e[j] == NO_EXPONENT
                  ? 0
                  : to_fixed(bits_of(P[i][j]), -30 + e[i] + e[j]);
}

// h~ = H 2^e for one axis: c[t] * 2^xh with |c| < 2^30; returns xh. Entries of
// states with a zero variance are dropped (their row of Q is zero).
int32_t scale_jacobian(const MagJacobian &jac, int32_t *c)
{
    Mini raw[8];
    int32_t top = NO_EXPONENT * 4;
    for (int t = 0; t < 8; t++) {
        raw[t] = mini_of(jac.h[t]);
        const int32_t ek = e[jac.idx[t]];
        if (raw[t].m == 0 || ek == NO_EXPONENT) {
            raw[t].m = 0;
            continue;
        }
        raw[t].x += ek;
        const int32_t bit = msb32(magnitude(raw[t].m)) + raw[t].x;
        top = bit > top ? bit : top;
    }
    const int32_t xh = top - 29;
    for (int t = 0; t < 8; t++) {
        c[t] = raw[t].m == 0 ? 0 : shifted(raw[t].m, raw[t].x - xh);
    }
    return xh;
}

// sum_t c_t Q[idx_t][j], exact in 64 bits (|c| < 2^30, |Q| < 2^31: below 2^64).
inline int64_t h_times_q(const int32_t *const *rows, const int32_t *c, int j)
{
    int64_t sum = 0;
#pragma GCC unroll 8
    for (int t = 0; t < 8; t++) {
        sum += int64_t(c[t]) * rows[t][j];
    }
    return sum;
}

// Shift that brings the largest |value| below 2^limit (negative: a left shift).
int32_t block_shift(const int64_t *values, int count, int limit)
{
    uint64_t any = 0;
    for (int k = 0; k < count; k++) {
        any |= magnitude64(values[k]);
    }
    return any == 0 ? 0 : msb64(any) + 1 - limit;
}

inline int32_t narrow(int64_t value, int32_t shift)
{
    return int32_t(shift >= 0 ? value >> shift : value << -shift);
}

constexpr uint8_t INNOV_STATES[10] = {0, 1, 2, 3, 16, 17, 18, 19, 20, 21};

bool refuse(const MagInputs &in)
{
    const int n = int(in.state_index_lim) + 1;
    if (n < 22 || (n < 24 && (mag_gain_mask(in) >> n) != 0)) {
        mag_counters.fallback++;
        return true;
    }
    return false;
}

// v~ for one axis over columns 0..n-1, as a[j] * 2^(xh - 30 + vs + e_j), |a| < 2^31.
int32_t gain_vector(const MagJacobian &jac, const int32_t *c, int n, int32_t *a)
{
    const int32_t *rows[8];
    for (int t = 0; t < 8; t++) {
        rows[t] = q[jac.idx[t]];
    }
    int64_t acc[24];
    for (int j = 0; j < n; j++) {
        acc[j] = h_times_q(rows, c, j);
    }
    const int32_t vs = block_shift(acc, n, 31);
    for (int j = 0; j < n; j++) {
        a[j] = narrow(acc[j], vs);
    }
    return vs;
}

// g_i = v_i / (2^e_i sqrt(S)) in Q0.31 from a (see gain_vector): a_i * r31 * 2^-shift.
void normalised_gain(const int32_t *a, int n, int32_t shift, int32_t r31, int32_t *g)
{
    for (int i = 0; i < n; i++) {
        const int64_t p = int64_t(a[i]) * r31;
        int64_t value;
        if (shift < 0) {
            value = (p << -shift) >> -shift == p ? p << -shift : INT64_MAX;
        } else {
            value = shift > 62 ? 0 : p >> shift;
        }
        if (value > INT32_MAX || value < -int64_t(INT32_MAX)) {
            mag_counters.gain_saturated++;
            value = value < 0 ? -int64_t(INT32_MAX) : INT32_MAX;
        }
        g[i] = int32_t(value);
    }
}

}

void mag_innov_fixed(const float (*P)[24], const MagInputs &in, float *var)
{
    if (refuse(in)) {
        mag_innov_orig(P, in, var);
        return;
    }
    for (uint8_t k : INNOV_STATES) {
        e[k] = state_exponent(P[k][k]);
    }
    for (int a = 0; a < 10; a++) {
        for (int b = a; b < 10; b++) {
            const int i = INNOV_STATES[a], j = INNOV_STATES[b];
            convert(P, i, j);
            q[j][i] = q[i][j];
        }
    }
    for (int axis = 0; axis < 3; axis++) {
        const MagJacobian jac = mag_jacobian(in, axis);
        int32_t c[8];
        const int32_t xh = scale_jacobian(jac, c);
        const int32_t *rows[8];
        for (int t = 0; t < 8; t++) {
            rows[t] = q[jac.idx[t]];
        }
        int64_t acc[8];
        for (int t = 0; t < 8; t++) {
            acc[t] = h_times_q(rows, c, jac.idx[t]);
        }
        // 30 bits, so that the 8 products c_t a_t (below 2^60) sum below 2^63.
        const int32_t vs = block_shift(acc, 8, 30);
        int64_t hph = 0;
        for (int t = 0; t < 8; t++) {
            hph += int64_t(c[t]) * narrow(acc[t], vs);
        }
        var[axis] = wide_to_float(hph, 2 * xh - 30 + vs) + in.r;
    }
}

bool mag_axis_fixed(float (*P)[24], const MagInputs &in, int axis, float var, float *K,
                    bool float_update)
{
    if (refuse(in)) {
        return mag_axis_orig(P, in, axis, var, K);
    }
    PROFILE(0);
    const int n = int(in.state_index_lim) + 1;
    const MagJacobian jac = mag_jacobian(in, axis);
    const uint32_t mask = mag_gain_mask(in);
    const bool all = n >= 32 || (mask & ((1u << n) - 1)) == (1u << n) - 1;
    for (int k = 0; k < n; k++) {
        e[k] = state_exponent(P[k][k]);
    }
    if (float_update) {
        // Only the rows of Q that v~ = h~ Q needs.
        for (int t = 0; t < 8; t++) {
            for (int j = 0; j < n; j++) {
                convert(P, jac.idx[t], j);
            }
        }
    } else {
        for (int i = 0; i < n; i++) {
            for (int j = i; j < n; j++) {
                convert(P, i, j);
                q[j][i] = q[i][j];
            }
        }
    }
    PROFILE(1);

    int32_t c[8];
    const int32_t xh = scale_jacobian(jac, c);
    int32_t a[24];
    const int32_t vs = gain_vector(jac, c, n, a);
    const Mini r = mini_of(1.0f / sqrtf(var));
    const int32_t r31 = r.m << 7; // 1/sqrt(S) = r31 * 2^(r.x - 7)
    int32_t g[24];
    // g * 2^31 = a * 2^(xh - 30 + vs) * r31 * 2^(r.x - 7) * 2^31
    normalised_gain(a, n, -(xh + vs + r.x - 6), r31, g);
    for (int i = 0; i < 24; i++) {
        const bool on = i < n && ((mask >> i) & 1u);
        // K_i = g_i 2^-31 * r31 2^(r.x - 7) * 2^e_i
        K[i] = on ? to_float(mulh(g[i], r31), r.x - 6 + e[i]) : 0.0f;
    }
    PROFILE(2);

    if (float_update) {
        float v[24];
        for (int j = 0; j < n; j++) {
            v[j] = to_float(a[j], xh - 30 + vs + e[j]);
        }
        for (int i = 0; i < n; i++) {
            if (K[i] * v[i] > P[i][i]) {
                PROFILE(3);
                PROFILE(4);
                return false;
            }
        }
        PROFILE(3);
        for (int i = 0; i < n; i++) {
            for (int j = i; j < n; j++) {
                const float khp = all ? K[i] * v[j] : 0.5f * (K[i] * v[j] + K[j] * v[i]);
                const float value = P[i][j] - khp;
                P[i][j] = value;
                P[j][i] = value;
            }
        }
        PROFILE(4);
        return true;
    }

    for (int i = 0; i < n; i++) {
        const bool on = (mask >> i) & 1u;
        if ((on ? mulh(g[i], g[i]) : 0) > q[i][i]) {
            PROFILE(3);
            PROFILE(4);
            return false;
        }
    }
    for (int i = 0; i < n; i++) {
        int32_t *row = q[i];
        const int32_t gi = g[i];
        const bool on_i = (mask >> i) & 1u;
        for (int j = i; j < n; j++) {
            int32_t d = mulh(gi, g[j]);
            if (!all) {
                const int on = int(on_i) + int((mask >> j) & 1u);
                d = on == 2 ? d : (on == 1 ? d >> 1 : 0);
            }
            const int32_t next = int32_t(uint32_t(row[j]) - uint32_t(d));
#ifdef FX_CHECK
            if (int64_t(row[j]) - d != next) {
                mag_counters.update_overflow++;
            }
#endif
            row[j] = next;
        }
    }
    PROFILE(3);
    for (int i = 0; i < n; i++) {
        for (int j = i; j < n; j++) {
            const float value = to_float(q[i][j], e[i] + e[j] - 30);
            P[i][j] = value;
            P[j][i] = value;
        }
    }
    PROFILE(4);
    return true;
}
