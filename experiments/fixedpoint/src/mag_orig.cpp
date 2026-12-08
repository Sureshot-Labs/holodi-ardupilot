// ArduPilot's own magnetometer-fusion arithmetic (the mag_*.inc files cut out of
// AP_NavEKF3_MagFusion.cpp and AP_NavEKF3_core.cpp by tools/gen_magfusion.py),
// compiled stand-alone: in single precision exactly as in the EKF, and in double
// precision as a reference. Built with ArduPilot's flags (-O2
// -fsingle-precision-constant). The locals carry the names of the members and
// locals the extracted code uses.

#include <string.h>

#include "mag_kernel.h"

#ifdef MAG_PROFILE
extern "C" uint64_t bench_instret(void);
uint64_t mag_profile[MAG_PROFILE_STAGES];
#define PROFILE(stage) (mag_profile[stage] += bench_instret())
#else
#define PROFILE(stage) ((void)0)
#endif

// The extracted if-chain sets H_MAG for every axis 0..2, which the compiler cannot
// see; ArduPilot declares H_MAG and H_MAG_unit_index uninitialised in the same way.
#pragma GCC diagnostic ignored "-Wmaybe-uninitialized"

namespace {

template <typename T> void innov(const T (*P)[24], const MagInputs &in, T *varInnovMag)
{
    typedef T ftype;
    const ftype q0 = in.q[0], q1 = in.q[1], q2 = in.q[2], q3 = in.q[3];
    const ftype magD = in.mag_d;
    const ftype R_MAG = in.r;
    ftype SH_MAG[9];
    for (int i = 0; i < 9; i++) {
        SH_MAG[i] = in.sh[i];
    }
#include "mag_innov.inc"
}

// KHP and Kfusion are ArduPilot's static scratch matrix and gain vector. They are
// file-scope arrays here as well (not pointer arguments), so that the compiler sees,
// as in the EKF, that the stores to KHP do not alias Kfusion and hoists
// Kfusion[i] * H_MAG[k] out of the inner loop.
template <typename T>
bool axis_update(T (*P)[24], T (&KHP)[24][24], const MagInputs &in, uint8_t obsIndex, T var,
                 T (&Kfusion)[24])
{
    typedef T ftype;
    typedef T Vector5[5];
    const uint8_t stateIndexLim = uint8_t(in.state_index_lim);
    const ftype q0 = in.q[0], q1 = in.q[1], q2 = in.q[2], q3 = in.q[3];
    const ftype magD = in.mag_d;
    ftype SH_MAG[9];
    for (int i = 0; i < 9; i++) {
        SH_MAG[i] = in.sh[i];
    }
    const bool inhibitDelAngBiasStates = in.inhibit_dang_bias;
    const bool inhibitDelVelBiasStates = in.inhibit_dvel_bias;
    const bool *dvelBiasAxisInhibit = in.dvel_axis_inhibit;
    const bool inhibitMagStates = in.inhibit_mag;
    const bool inhibitWindStates = in.inhibit_wind;
    const bool treatWindStatesAsTruth = in.wind_as_truth;
    const ftype varInnovMag[3] = {var, var, var}; // only [obsIndex] is read
    bool magFusePerformed = false;                // set by the extracted code
    ftype H_MAG[24];
    int H_MAG_unit_index;

    PROFILE(0);
#include "mag_hk.inc"
    PROFILE(1);
#include "mag_khp.inc"
    PROFILE(2);
    (void)magFusePerformed;
    if (!healthyFusion) {
        PROFILE(3);
        PROFILE(4);
        return false;
    }
#include "mag_update.inc"
    PROFILE(3);
#include "mag_symmetry.inc"
    PROFILE(4);
    return true;
}

float khp_f[24][24];
double khp_d[24][24];
float kfusion_f[24];
double kfusion_d[24];
double work_d[24][24];

}

void mag_innov_orig(const float (*P)[24], const MagInputs &in, float *var)
{
    innov<float>(P, in, var);
}

bool mag_axis_orig(float (*P)[24], const MagInputs &in, int axis, float var, float *K)
{
    const bool healthy = axis_update<float>(P, khp_f, in, uint8_t(axis), var, kfusion_f);
    memcpy(K, kfusion_f, sizeof kfusion_f);
    return healthy;
}

void mag_innov_double(const float (*P)[24], const MagInputs &in, double *var)
{
    for (int i = 0; i < 24; i++) {
        for (int j = 0; j < 24; j++) {
            work_d[i][j] = P[i][j];
        }
    }
    innov<double>(work_d, in, var);
}

bool mag_axis_double(double (*P)[24], const MagInputs &in, int axis, double var, double *K)
{
    const bool healthy = axis_update<double>(P, khp_d, in, uint8_t(axis), var, kfusion_d);
    memcpy(K, kfusion_d, sizeof kfusion_d);
    return healthy;
}
