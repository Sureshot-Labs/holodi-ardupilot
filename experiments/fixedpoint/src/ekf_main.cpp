// EKF3 bench of harness/benches/ardupilot/ekf3, with the experiment's copy of
// AP_NavEKF3_core.cpp (its covariance block hooked, see fxp_hook.h). Prints
// what the original prints (STATE, EKF lines) and in addition:
//   TRACE t_ms=<ms> <words>   10 times a second: filter state, covariance
//                             diagonal and true trajectory as float bits
//                             and the innovation test ratios (velocity, position, height,
//                             magnetometer x y z; sqrt of ArduPilot's test ratios)
//   REJECT t_ms=<ms> kind=<k> ratio=<bits>   a measurement EKF3 rejected (ratio >= 1)
//   INNOV phase=<p> kind=<k> events=.. rejected=.. ratio_max=<bits>
//                             fusion events per phase (a new test ratio is an event)
//   FXP ... / ERR ...         the covariance hook's per-phase summary
//   FXM ... / MERR ...        the magnetometer hook's summary, if it is linked

// ArduPilot poisons the double-precision libm names unless this is set.
#define AP_MATH_ALLOW_DOUBLE_FUNCTIONS 1

#include <AP_DAL/AP_DAL.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_NavEKF3/AP_NavEKF3.h>

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "fxp_hook.h"
#include "scenario.h"

extern "C" {
#include "bench.h"
#include "bench_platform.h"

typedef void (*init_fn)(void);
extern init_fn __init_array_start[];
extern init_fn __init_array_end[];
}

// Linked only in the magnetometer-fusion variants (src/fxm_hook.cpp).
void fxm_report() __attribute__((weak));

namespace {

const uint32_t MAX_FRAMES = uint32_t(SCENARIO_END_S * SCENARIO_LOOP_HZ);
const uint32_t TRACE_EVERY = SCENARIO_LOOP_HZ / 10;

NavEKF3 ekf3;
uint32_t samples[MAX_FRAMES];

struct phase {
    const char *name;
    double from_s;
    double to_s;
};

const phase PHASES[] = {
    {"ground", 45.0, SCENARIO_ARM_S},
    {"climb", SCENARIO_TAKEOFF_S, SCENARIO_MANOEUVRE_S},
    {"manoeuvre", SCENARIO_MANOEUVRE_S, SCENARIO_END_S},
};

void update_filter(uint32_t) { ekf3.UpdateFilter(); }

unsigned long bits(float value);

// Innovation consistency: ArduPilot keeps the last test ratio of each measurement
// kind; a changed value is a new fusion event, a value >= 1 a rejection.
const char *const KINDS[] = {"vel", "pos", "hgt", "mag"};
constexpr int NKINDS = 4;
struct Innov {
    uint32_t events;
    uint32_t rejected;
    float ratio_max;
};
Innov innov[3][NKINDS];
float last_ratio[NKINDS];
float ratios[6];

void track_innovations(uint32_t frame)
{
    float vel = 0, pos = 0, hgt = 0, tas = 0;
    Vector3f mag;
    Vector2f offset;
    ekf3.getVariances(vel, pos, hgt, mag, tas, offset);
    const float now[6] = {vel, pos, hgt, mag.x, mag.y, mag.z};
    memcpy(ratios, now, sizeof ratios);
    const float kind_ratio[NKINDS] = {vel, pos, hgt, fmaxf(mag.x, fmaxf(mag.y, mag.z))};
    for (int k = 0; k < NKINDS; k++) {
        if (kind_ratio[k] == last_ratio[k]) {
            continue;
        }
        last_ratio[k] = kind_ratio[k];
        const bool rejected = kind_ratio[k] >= 1.0f;
        if (rejected) {
            printf("REJECT t_ms=%lu kind=%s ratio=%08lx\n",
                   (unsigned long)(uint64_t(frame) * 1000u / SCENARIO_LOOP_HZ), KINDS[k],
                   bits(kind_ratio[k]));
        }
        for (int p = 0; p < 3; p++) {
            const double t = double(frame) / SCENARIO_LOOP_HZ;
            if (t >= PHASES[p].from_s && t < PHASES[p].to_s) {
                Innov &in = innov[p][k];
                in.events++;
                in.rejected += rejected ? 1 : 0;
                in.ratio_max = fmaxf(in.ratio_max, kind_ratio[k]);
            }
        }
    }
}

void report_phase(const phase &p)
{
    const uint32_t first = uint32_t(p.from_s * SCENARIO_LOOP_HZ);
    const uint32_t count = uint32_t(p.to_s * SCENARIO_LOOP_HZ) - first;
    uint64_t sum = 0;
    uint32_t max = 0;
    for (uint32_t i = 0; i < count; i++) {
        sum += samples[first + i];
        max = samples[first + i] > max ? samples[first + i] : max;
    }
    printf("EKF phase=%s calls=%lu insn_mean=%lu insn_max=%lu insn_per_s=%lu\n", p.name,
           (unsigned long)count, (unsigned long)(sum / count), (unsigned long)max,
           (unsigned long)(sum / uint64_t(p.to_s - p.from_s)));
}

unsigned long bits(float value)
{
    uint32_t word;
    memcpy(&word, &value, sizeof word);
    return (unsigned long)word;
}

void trace(uint32_t frame)
{
    float words[72];
    int n = 0;
    Quaternion quat;
    Vector3f vel, gyro_bias, accel_bias, mag_ned, mag_xyz, euler;
    Vector2p pos_ne;
    postype_t pos_d = 0;
    ekf3.getQuaternion(quat);
    ekf3.getVelNED(vel);
    ekf3.getPosNE(pos_ne);
    ekf3.getPosD(pos_d);
    ekf3.getGyroBias(-1, gyro_bias);
    ekf3.getAccelBias(-1, accel_bias);
    ekf3.getMagNED(mag_ned);
    ekf3.getMagXYZ(mag_xyz);
    ekf3.getEulerAngles(euler);
    const float state[] = {quat.q1, quat.q2, quat.q3, quat.q4, vel.x, vel.y, vel.z,
                           float(pos_ne.x), float(pos_ne.y), float(pos_d), gyro_bias.x,
                           gyro_bias.y, gyro_bias.z, accel_bias.x, accel_bias.y, accel_bias.z,
                           mag_ned.x, mag_ned.y, mag_ned.z, mag_xyz.x, mag_xyz.y, mag_xyz.z,
                           euler.x, euler.y, euler.z};
    for (float v : state) {
        words[n++] = v;
    }
    for (int i = 0; i < 24; i++) {
        words[n++] = fxp_last_p != nullptr ? fxp_last_p[i][i] : 0.0f;
    }
    scenario_truth truth;
    scenario_truth_at(frame, truth);
    for (int i = 0; i < 3; i++) {
        words[n++] = float(truth.pos_ned[i]);
    }
    for (int i = 0; i < 3; i++) {
        words[n++] = float(truth.vel_ned[i]);
    }
    for (int i = 0; i < 3; i++) {
        words[n++] = float(truth.euler[i]);
    }
    for (float r : ratios) {
        words[n++] = r;
    }
    printf("TRACE t_ms=%lu", (unsigned long)(uint64_t(frame) * 1000u / SCENARIO_LOOP_HZ));
    for (int i = 0; i < n; i++) {
        printf(" %08lx", bits(words[i]));
    }
    printf("\n");
}

}

extern "C" void bench_main(void)
{
    for (init_fn *fn = __init_array_start; fn != __init_array_end; fn++) {
        (*fn)();
    }
    AP_DAL &dal = AP::dal();
    bool initialised = false;
    uint32_t frame = 0;
    for (; scenario_feed(dal, frame); frame++) {
        fxp_frame = frame;
        if (!initialised) {
            initialised = ekf3.InitialiseFilter();
            continue;
        }
        samples[frame] = bench_count_once(update_filter, frame);
        track_innovations(frame);
        if (frame % TRACE_EVERY == 0) {
            trace(frame);
        }
    }
    if (!initialised) {
        printf("ERROR the filter never initialised\n");
        exit(2);
    }
    for (const phase &p : PHASES) {
        report_phase(p);
    }
    for (int p = 0; p < 3; p++) {
        for (int k = 0; k < NKINDS; k++) {
            const Innov &in = innov[p][k];
            printf("INNOV phase=%s kind=%s events=%lu rejected=%lu ratio_max=%08lx\n",
                   PHASES[p].name, KINDS[k], (unsigned long)in.events,
                   (unsigned long)in.rejected, bits(in.ratio_max));
        }
    }
    fxp_report();
    if (fxm_report) {
        fxm_report();
    }
}
