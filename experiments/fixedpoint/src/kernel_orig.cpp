// ArduPilot's own covariance-prediction block (kernel_orig.inc, cut out of
// AP_NavEKF3_core.cpp by tools/gen_kernel.py), compiled stand-alone: in single
// precision exactly as in the EKF, and in double precision as a reference.
// Built with ArduPilot's flags (-O2 -fsingle-precision-constant).

#include "cov_kernel.h"

namespace {

template <typename T> inline T sq(T x) { return x * x; }

// Runs the original block on P (T[24][24]); nextP is the block's scratch matrix,
// which ArduPilot keeps in the member KHP.
template <typename T> void run_block(T (*P)[24], T (*nextP)[24], const CovInputs &in)
{
    typedef T ftype;
    const uint8_t stateIndexLim = uint8_t(in.state_index_lim);
    const ftype q0 = in.q[0], q1 = in.q[1], q2 = in.q[2], q3 = in.q[3];
    const ftype dax = in.da[0], day = in.da[1], daz = in.da[2];
    const ftype dax_b = in.da_b[0], day_b = in.da_b[1], daz_b = in.da_b[2];
    const ftype dvx = in.dv[0], dvy = in.dv[1], dvz = in.dv[2];
    const ftype dvx_b = in.dv_b[0], dvy_b = in.dv_b[1], dvz_b = in.dv_b[2];
    const ftype dt = in.dt;
    const ftype daxVar = in.da_var[0], dayVar = in.da_var[1], dazVar = in.da_var[2];
    const ftype dvxVar = in.dv_var[0], dvyVar = in.dv_var[1], dvzVar = in.dv_var[2];
    ftype processNoiseVariance[14];
    for (int i = 0; i < 14; i++) {
        processNoiseVariance[i] = in.process_noise[i];
    }

#include "kernel_orig.inc"
}

float scratch_f[24][24];
double scratch_d[24][24];
double work_d[24][24];

}

void kernel_orig(float (*P)[24], const CovInputs &in) { run_block<float>(P, scratch_f, in); }

void kernel_double(const float (*P)[24], const CovInputs &in, double (*out)[24])
{
    for (int i = 0; i < 24; i++) {
        for (int j = 0; j < 24; j++) {
            work_d[i][j] = P[i][j];
        }
    }
    run_block<double>(work_d, scratch_d, in);
    for (int i = 0; i < 24; i++) {
        for (int j = 0; j < 24; j++) {
            out[i][j] = work_d[i][j];
        }
    }
}
