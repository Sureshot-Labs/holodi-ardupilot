// The covariance prediction in fixed point, with RV32IM integer instructions
// only (mul, mulh, shifts, adds); no floating-point routine is called.
//
// Number formats
// - P spans 1e-12 (bias variances) to 1e6 (position). Each state k gets a
//   power-of-two scale 2^e_k with P_kk / 4^e_k in [1/4, 1), and the kernel works
//   on Q = S^-1 P S^-1, S = diag(2^e_k): Q_kk < 1, and |Q_kj| <= sqrt(Q_kk Q_jj)
//   < 1 for a positive semi-definite P (Cauchy-Schwarz). Q is held in Q1.30
//   (int32, range [-2, 2)); entries at or above 2 are clipped and counted.
//   The scales are recomputed from P's diagonal on every call, so this is block
//   floating point with one exponent per state.
// - F' = F S has one exponent per row (L_i), chosen from the largest entry of the
//   row so that every entry fits in 30 bits plus sign.
// - A = F' Q (rows 0..9) and P' = A F'^T are sums of at most 8 products from
//   mulh (the upper 32 bits of a 32 x 32-bit product). With |entry| < 2^30 and
//   |Q| < 1 (2^30) each product is below 2^28 and the sum of 8 below 2^31: no
//   overflow for a positive semi-definite P. The checked build (FX_CHECK)
//   recomputes every sum in 64 bits and counts differences.
// - Results are converted back to float with round-half-up.
// - F is built in integers: the quaternion in Q1.30, the bias-corrected delta
//   angle and delta velocity as 3-vectors with one exponent each (from the
//   floats' bits, 30 and 28 significant bits for the largest component), the
//   time step and noise variances as 24-bit mantissas with their exponent.
// The kernel refuses a call (the caller then runs the float original) if
// |q_i| >= 2 or the noise variances differ between axes; ArduPilot never does
// either outside the quaternion reset, which does not reach the kernel.

#include <string.h>

#include "cov_kernel.h"

FixedCounters fixed_counters;

#ifdef FX_PROFILE
extern "C" uint64_t bench_instret(void);
uint64_t fixed_profile[FIXED_PROFILE_STAGES];
#define PROFILE(stage) (fixed_profile[stage] += bench_instret())
#else
#define PROFILE(stage) ((void)0)
#endif

namespace {

constexpr int MAX_TERMS = 8;
constexpr int NO_EXPONENT = -200; // exponent of a zero variance

struct Mini { // m * 2^x
    int32_t m;
    int32_t x;
};

struct Row { // one row of F (0..9): columns, and entries before and after scaling
    int count;
    uint8_t col[MAX_TERMS];
    Mini raw[MAX_TERMS];
    int32_t c[MAX_TERMS]; // F'_ik = c * 2^L
    int32_t L;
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

// Index of the highest set bit; x != 0. RV32IM has no count-leading-zeros; the
// values here mostly have their top bit in the upper byte.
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

inline uint32_t magnitude(int32_t v) { return v < 0 ? 0u - uint32_t(v) : uint32_t(v); }

// Float bits to the integer x * 2^-lsb, truncated toward zero. Values of
// 2^(31 + lsb) or more saturate (the caller decides whether that is an error).
inline int32_t to_fixed(uint32_t bits, int32_t lsb, bool &saturated)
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
            saturated = true;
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
    uint32_t a = magnitude(m);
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
        fixed_counters.output_overflow++;
        return float_of(sign | 0x7f800000u);
    }
    return float_of(sign | (uint32_t(exponent) << 23) | (mantissa & 0x7fffffu));
}

// Brings m to at most 29 significant bits plus sign, adjusting x.
inline void normalise(Mini &v)
{
    if (v.m == 0) {
        return;
    }
    const int shift = msb32(magnitude(v.m)) - 29;
    if (shift > 0) {
        v.m >>= shift;
        v.x += shift;
    } else {
        v.m <<= -shift;
        v.x += shift;
    }
}

// a + b to float.
float sum_to_float(Mini a, Mini b)
{
    if (a.m == 0) {
        return to_float(b.m, b.x);
    }
    if (b.m == 0) {
        return to_float(a.m, a.x);
    }
    normalise(a);
    normalise(b);
    if (a.x < b.x) {
        const Mini t = a;
        a = b;
        b = t;
    }
    const int32_t shift = a.x - b.x;
    const int32_t low = shift > 31 ? 0 : b.m >> shift;
    return to_float(a.m + low, a.x);
}

// m * 2^s for an exponent change s; the caller rules out overflow.
inline int32_t shifted(int32_t m, int32_t s)
{
    return s >= 0 ? m << s : (s < -31 ? 0 : m >> -s);
}

// a - b, exact except for the bits of the smaller operand below the larger one's
// 2^-23 ulp (as in float subtraction, but without rounding the result).
Mini difference(float a, float b)
{
    const Mini ma = mini_of(a);
    const Mini mb = mini_of(b);
    if (mb.m == 0) {
        return ma;
    }
    if (ma.m == 0) {
        return {-mb.m, mb.x};
    }
    if (ma.x >= mb.x) {
        return {ma.m - shifted(mb.m, mb.x - ma.x), ma.x};
    }
    return {shifted(ma.m, ma.x - mb.x) - mb.m, mb.x};
}

// Three values to a common exponent, the largest with its top bit at bit `top`.
int32_t common_exponent(const Mini *v, int top, int32_t *out)
{
    int32_t best = NO_EXPONENT * 4;
    for (int k = 0; k < 3; k++) {
        if (v[k].m != 0) {
            const int32_t bit = msb32(magnitude(v[k].m)) + v[k].x;
            best = bit > best ? bit : best;
        }
    }
    const int32_t x = best - top;
    for (int k = 0; k < 3; k++) {
        out[k] = v[k].m == 0 ? 0 : shifted(v[k].m, v[k].x - x);
    }
    return x;
}

// A 64-bit value s * 2^x as m * 2^x' with m of 30 significant bits.
Mini from_wide(int64_t s, int32_t x)
{
    if (s == 0) {
        return {0, NO_EXPONENT};
    }
    const uint64_t mag = s < 0 ? 0 - uint64_t(s) : uint64_t(s);
    const uint32_t high = uint32_t(mag >> 32);
    const int bit = high != 0 ? 32 + msb32(high) : msb32(uint32_t(mag));
    const int shift = bit - 29;
    return {int32_t(shift >= 0 ? s >> shift : s << -shift), x + shift};
}

// Per-state scale: P_kk / 4^e in [1/4, 1).
inline int32_t state_exponent(float variance)
{
    const int32_t exponent = int32_t((bits_of(variance) >> 23) & 0xff);
    return exponent == 0 ? NO_EXPONENT : (exponent - 125) >> 1;
}

// Rows 0..9 of F, unscaled. False if an input is outside its range.
bool build_f(const CovInputs &in, Row *rows)
{
    bool saturated = false;
    int32_t q[4];
    for (int i = 0; i < 4; i++) {
        q[i] = to_fixed(bits_of(in.q[i]), -30, saturated);
    }
    // Equal noise on the three axes, as ArduPilot sets it outside the quaternion reset.
    if (saturated || in.da_var[0] != in.da_var[1] || in.da_var[0] != in.da_var[2] ||
        in.dv_var[0] != in.dv_var[1] || in.dv_var[0] != in.dv_var[2]) {
        return false;
    }
    // Bias-corrected delta angle and delta velocity, each vector with one exponent.
    Mini diff[3];
    int32_t da[3];
    int32_t dv[3];
    for (int k = 0; k < 3; k++) {
        diff[k] = difference(in.da[k], in.da_b[k]);
    }
    const int32_t da_x = common_exponent(diff, 29, da);
    for (int k = 0; k < 3; k++) {
        diff[k] = difference(in.dv[k], in.dv_b[k]);
    }
    const int32_t dv_x = common_exponent(diff, 27, dv);
    const int32_t ax = da[0], ay = da[1], az = da[2];
    const int32_t vx = dv[0], vy = dv[1], vz = dv[2];
    const int32_t q0 = q[0], q1 = q[1], q2 = q[2], q3 = q[3];

    // Quaternion rows: 0.5 * delta angle, 0.5 * q (LSB 2^-31), 1.
    const uint8_t quat_col[7] = {0, 1, 2, 3, 10, 11, 12};
    const int32_t quat_m[4][7] = {{1 << 30, -ax, -ay, -az, q1, q2, q3},
                                  {ax, 1 << 30, az, -ay, -q0, q3, -q2},
                                  {ay, -az, 1 << 30, ax, -q3, -q0, q1},
                                  {az, ay, -ax, 1 << 30, q2, -q1, -q0}};
    for (int i = 0; i < 4; i++) {
        rows[i].count = 7;
        for (int t = 0; t < 7; t++) {
            rows[i].col[t] = quat_col[t];
            rows[i].raw[t] = {quat_m[i][t], t < 4 ? da_x - 1 : -31};
        }
        rows[i].raw[i] = {1 << 30, -30};
    }

    // Velocity rows: d(rotated dv)/dq (|dv| < 2^27 and |q| <= 2^30, so the sums of
    // up to four products stay below 2^60 and fit 32 bits after >> 30; the
    // factor 2 goes into the exponent) and minus the rotation matrix (LSB 2^-30).
    auto dq = [](int32_t v, int32_t qq) { return int64_t(v) * qq; };
    const int64_t vel_q[3][4] = {
        {dq(vz, q2) - dq(vy, q3), dq(vy, q2) + dq(vz, q3), dq(vz, q0) + dq(vy, q1) - 2 * dq(vx, q2),
         -(dq(vy, q0) - dq(vz, q1) + 2 * dq(vx, q3))},
        {-(dq(vz, q1) - dq(vx, q3)), -(dq(vz, q0) + 2 * dq(vy, q1) - dq(vx, q2)),
         dq(vz, q3) + dq(vx, q1), dq(vz, q2) - 2 * dq(vy, q3) + dq(vx, q0)},
        {dq(vy, q1) - dq(vx, q2), dq(vy, q0) - 2 * dq(vz, q1) + dq(vx, q3),
         -(2 * dq(vz, q2) - dq(vy, q3) + dq(vx, q0)), dq(vy, q2) + dq(vx, q1)}};
    auto qq = [](int32_t a, int32_t b) { return int64_t(a) * b; };
    const int64_t one = 1ll << 60;
    const int64_t rot[3][3] = {
        {2 * (qq(q2, q2) + qq(q3, q3)) - one, 2 * (qq(q0, q3) - qq(q1, q2)),
         -2 * (qq(q1, q3) + qq(q0, q2))},
        {-2 * (qq(q1, q2) + qq(q0, q3)), 2 * (qq(q3, q3) + qq(q1, q1)) - one,
         2 * (qq(q0, q1) - qq(q2, q3))},
        {2 * (qq(q0, q2) - qq(q1, q3)), -2 * (qq(q2, q3) + qq(q0, q1)),
         2 * (qq(q2, q2) + qq(q1, q1)) - one}};
    const uint8_t vel_col[7] = {0, 1, 2, 3, 13, 14, 15};
    int32_t rot30[3][3];
    for (int i = 0; i < 3; i++) {
        Row &row = rows[4 + i];
        row.count = 8;
        for (int t = 0; t < 4; t++) {
            row.col[t] = vel_col[t];
            row.raw[t] = {int32_t(vel_q[i][t] >> 30), dv_x + 1};
        }
        for (int t = 0; t < 3; t++) {
            rot30[i][t] = int32_t(rot[i][t] >> 30);
            row.col[4 + t] = vel_col[4 + t];
            row.raw[4 + t] = {rot30[i][t], -30};
        }
        row.col[7] = uint8_t(4 + i);
        row.raw[7] = {1 << 30, -30};
    }

    // Position rows: dt and 1.
    const Mini dt = mini_of(in.dt);
    for (int i = 0; i < 3; i++) {
        Row &row = rows[7 + i];
        row.count = 2;
        row.col[0] = uint8_t(4 + i);
        row.raw[0] = dt;
        row.col[1] = uint8_t(7 + i);
        row.raw[1] = {1 << 30, -30};
    }

    return true;
}

// Noise G Q G^T for rows first..first+count-1 of F (0..3 or 4..6): G is F's bias
// columns, entries 4..6 of those rows, which share one exponent. Lower triangle,
// by index.
void build_noise(const Row *rows, int first, int count, float variance, Mini *noise)
{
    const Mini var = mini_of(variance);
    int index = 0;
    for (int i = 0; i < count; i++) {
        for (int j = 0; j <= i; j++, index++) {
            const Mini *a = rows[first + i].raw + 4;
            const Mini *b = rows[first + j].raw + 4;
            int64_t sum = 0;
            for (int k = 0; k < 3; k++) {
                sum += int64_t(a[k].m) * b[k].m;
            }
            const Mini s = from_wide(sum, a[0].x + b[0].x);
            const int64_t p = int64_t(s.m) * var.m;
            noise[index] = {int32_t(p >> 24), s.x + var.x + 24};
        }
    }
}

// F' = F S: row exponent from the largest entry, entries to 30 bits plus sign.
void scale_rows(Row *rows, const int32_t *e)
{
    for (int i = 0; i < 10; i++) {
        Row &row = rows[i];
        int32_t top = NO_EXPONENT * 4;
        for (int t = 0; t < row.count; t++) {
            if (row.raw[t].m != 0) {
                const int32_t bit = msb32(magnitude(row.raw[t].m)) + row.raw[t].x + e[row.col[t]];
                top = bit > top ? bit : top;
            }
        }
        row.L = top - 29;
        for (int t = 0; t < row.count; t++) {
            const int32_t shift = row.raw[t].x + e[row.col[t]] - row.L;
            const int32_t m = row.raw[t].m;
            row.c[t] = shift >= 0 ? m << shift : (shift < -31 ? 0 : m >> -shift);
        }
    }
}

int32_t qt[24][16];  // Q transposed: qt[j][k] = Q_kj, k < 16
int32_t a_rows[10][24]; // A = F' Q, row i in units of 2^(L_i + 2)

#ifdef FX_CHECK
inline void check_sum(int64_t wide, int32_t narrow)
{
    if (wide != int64_t(narrow)) {
        fixed_counters.sum_overflow++;
    }
}
#endif

// Row i of A = F' Q, columns 0..ncol-1, for a row of F whose nonzero columns are
// COL... (in the order of Row::col). Q's columns are contiguous in qt, so every
// product is one load with a constant offset, one mulh and one add.
template <int... COL> void row_times_q(const Row &row, int ncol, int32_t *out)
{
    constexpr int count = sizeof...(COL);
    constexpr int col[count] = {COL...};
    int32_t c[count];
    for (int t = 0; t < count; t++) {
        c[t] = row.c[t];
    }
    for (int j = 0; j < ncol; j++) {
        const int32_t *q = qt[j];
        int32_t sum = 0;
#ifdef FX_CHECK
        int64_t wide = 0;
#endif
#pragma GCC unroll 8
        for (int t = 0; t < count; t++) {
            sum += mulh(c[t], q[col[t]]);
#ifdef FX_CHECK
            wide += mulh(c[t], q[col[t]]);
#endif
        }
#ifdef FX_CHECK
        check_sum(wide, sum);
#endif
        out[j] = sum;
    }
}

// Row i of A times row j of F' (columns COL..., in the order of Row::col).
template <typename Acc, int... COL> inline Acc dot(const int32_t *an, const int32_t *c)
{
    constexpr int count = sizeof...(COL);
    constexpr int col[count] = {COL...};
    Acc sum = 0;
#pragma GCC unroll 8
    for (int t = 0; t < count; t++) {
        sum += mulh(an[col[t]], c[t]);
    }
    return sum;
}

template <typename Acc> Acc a_times_f_row(const int32_t *an, const Row *rows, int j)
{
    const int32_t *c = rows[j].c;
    switch (j) {
    case 0:
    case 1:
    case 2:
    case 3:
        return dot<Acc, 0, 1, 2, 3, 10, 11, 12>(an, c);
    case 4:
        return dot<Acc, 0, 1, 2, 3, 13, 14, 15, 4>(an, c);
    case 5:
        return dot<Acc, 0, 1, 2, 3, 13, 14, 15, 5>(an, c);
    case 6:
        return dot<Acc, 0, 1, 2, 3, 13, 14, 15, 6>(an, c);
    case 7:
        return dot<Acc, 4, 7>(an, c);
    case 8:
        return dot<Acc, 5, 8>(an, c);
    default:
        return dot<Acc, 6, 9>(an, c);
    }
}

// A = F' Q for rows 0..9 (column order as in build_f).
void f_times_q(const Row *rows, int ncol)
{
    for (int i = 0; i < 4; i++) {
        row_times_q<0, 1, 2, 3, 10, 11, 12>(rows[i], ncol, a_rows[i]);
    }
    row_times_q<0, 1, 2, 3, 13, 14, 15, 4>(rows[4], ncol, a_rows[4]);
    row_times_q<0, 1, 2, 3, 13, 14, 15, 5>(rows[5], ncol, a_rows[5]);
    row_times_q<0, 1, 2, 3, 13, 14, 15, 6>(rows[6], ncol, a_rows[6]);
    row_times_q<4, 7>(rows[7], ncol, a_rows[7]);
    row_times_q<5, 8>(rows[8], ncol, a_rows[8]);
    row_times_q<6, 9>(rows[9], ncol, a_rows[9]);
}

}

bool kernel_fixed(float (*P)[24], const CovInputs &in)
{
    const int n = int(in.state_index_lim) + 1;
    const int ncol = n > 16 ? n : 16;
    PROFILE(0);
    static Row rows[10];
    static Mini noise_quat[10];
    static Mini noise_vel[6];
    if (!build_f(in, rows)) {
        fixed_counters.fallback++;
        return false;
    }
    build_noise(rows, 0, 4, in.da_var[0], noise_quat);
    build_noise(rows, 4, 3, in.dv_var[0], noise_vel);

    int32_t e[24];
    for (int k = 0; k < ncol; k++) {
        e[k] = state_exponent(P[k][k]);
    }
    scale_rows(rows, e);
    PROFILE(1);

    // Q = S^-1 P S^-1 for rows 0..15 (both triangles from the upper one).
    bool saturated = false;
    for (int j = 0; j < ncol; j++) {
        const int kmax = j < 16 ? j : 15;
        for (int k = 0; k <= kmax; k++) {
            const int32_t v = to_fixed(bits_of(P[k][j]), -30 + e[k] + e[j], saturated);
            qt[j][k] = v;
            if (j < 16) {
                qt[k][j] = v;
            }
        }
    }
    if (saturated) {
        fixed_counters.input_saturated++;
    }

    PROFILE(2);
    f_times_q(rows, ncol);
    PROFILE(3);

    // Hold rows/columns 7 and 8 if the horizontal position variance exceeds 1e4
    // (positive floats compare as integers).
    const bool hold_position =
        bits_of(sum_to_float(mini_of(P[7][7]), mini_of(P[8][8]))) > bits_of(1e4f);

    // P' rows 0..9 go straight into P: A holds everything the rest needs.
    for (int i = 0; i < 10 && i < n; i++) {
        // Row i of A (columns 0..15) normalised to 29 bits for the second product.
        uint32_t any = 0;
        for (int l = 0; l < 16; l++) {
            any |= magnitude(a_rows[i][l]);
        }
        const int s = any == 0 ? 0 : 29 - msb32(any);
        int32_t an[16];
        for (int l = 0; l < 16; l++) {
            an[l] = s >= 0 ? a_rows[i][l] << s : a_rows[i][l] >> -s;
        }
        const bool row_held = hold_position && (i == 7 || i == 8);
        for (int j = i; j < 10; j++) {
            const int32_t sum = a_times_f_row<int32_t>(an, rows, j);
#ifdef FX_CHECK
            check_sum(a_times_f_row<int64_t>(an, rows, j), sum);
#endif
            if (row_held || (hold_position && (j == 7 || j == 8))) {
                continue;
            }
            const Mini value = {sum, rows[i].L + rows[j].L + 34 - s};
            float result;
            if (j < 4) {
                result = sum_to_float(value, noise_quat[j * (j + 1) / 2 + i]);
            } else if (i >= 4 && j < 7) {
                result = sum_to_float(value, noise_vel[(j - 4) * (j - 3) / 2 + i - 4]);
            } else {
                result = to_float(value.m, value.x);
            }
            P[i][j] = result;
            P[j][i] = result;
        }
        if (row_held) {
            continue;
        }
        for (int j = 10; j < n; j++) {
            const float result = to_float(a_rows[i][j], rows[i].L + 2 + e[j]);
            P[i][j] = result;
            P[j][i] = result;
        }
    }

    PROFILE(4);
    for (int i = 10; i < n; i++) {
        P[i][i] = sum_to_float(mini_of(P[i][i]), mini_of(in.process_noise[i - 10]));
        for (int j = i + 1; j < n; j++) {
            P[j][i] = P[i][j];
        }
    }
    PROFILE(5);
    return true;
}
