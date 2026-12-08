// EKF3 bench of harness/benches/ardupilot/ekf3 for the differential run of the
// integer libm (run.sh in this directory): the same simulated flight, with
// everything the filter outputs printed so that two builds can be compared.
//
//   TRACE t_ms=<ms> status=<hex> hash=<hex> <words>
//       10 times a second, float bits: quaternion (4), velocity NED (3),
//       position NED (3), gyro bias (3), accel bias (3), earth field (3), body
//       field (3), Euler angles (3), covariance diagonal (24), truth position,
//       velocity, Euler angles (9), innovation test ratios velocity, position,
//       height, magnetometer x y z (6), innovations velocity, position,
//       magnetometer, airspeed, yaw (11). hash: FNV-1a over the filter's
//       outputs of every frame so far (as in experiments/pgo): two runs with
//       the same hash computed the same bits in every frame up to there.
//   REJECT t_ms=<ms> kind=<k> ratio=<bits>   a measurement EKF3 rejected (ratio >= 1)
//   INNOV phase=<p> kind=<k> events=.. rejected=.. ratio_max=<bits>
//   LIBM ...                                 only with the counting wrappers (libm_wrap.c)

// ArduPilot poisons the double-precision libm names unless this is set.
#define AP_MATH_ALLOW_DOUBLE_FUNCTIONS 1

// The covariance matrix of a core is private.
#define private public
#include <AP_NavEKF3/AP_NavEKF3.h>
#include <AP_NavEKF3/AP_NavEKF3_core.h>
#undef private

#include <AP_DAL/AP_DAL.h>
#include <AP_HAL/AP_HAL.h>

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "scenario.h"

extern "C" {
#include "bench.h"
#include "bench_platform.h"

typedef void (*init_fn)(void);
extern init_fn __init_array_start[];
extern init_fn __init_array_end[];

// Linked only in the build with the counting wrappers.
void libm_diff_report(void) __attribute__((weak));
}

namespace {

const uint32_t TRACE_EVERY = SCENARIO_LOOP_HZ / 10;

NavEKF3 ekf3;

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

uint32_t state_hash = 2166136261u;

template <typename T> void fold(const T &value)
{
    unsigned char bytes[sizeof(T)];
    memcpy(bytes, &value, sizeof(T));
    for (unsigned char byte : bytes) {
        state_hash = (state_hash ^ byte) * 16777619u;
    }
}

unsigned long bits(float value)
{
    uint32_t word;
    memcpy(&word, &value, sizeof word);
    return (unsigned long)word;
}

unsigned long t_ms(uint32_t frame)
{
    return (unsigned long)(uint64_t(frame) * 1000u / SCENARIO_LOOP_HZ);
}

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

constexpr int WORDS = 75;
float words[WORDS];

// Everything the filter reports after this frame's update, into words[].
void collect(uint32_t frame)
{
    int n = 0;
    Quaternion quat;
    Vector3f vel, gyro_bias, accel_bias, mag_ned, mag_xyz, euler;
    Vector3f vel_innov, pos_innov, mag_innov, mag_ratio;
    Vector2p pos_ne;
    Vector2f offset;
    postype_t pos_d = 0;
    float tas_innov = 0, yaw_innov = 0, vel_ratio = 0, pos_ratio = 0, hgt_ratio = 0, tas_ratio = 0;
    ekf3.getQuaternion(quat);
    ekf3.getVelNED(vel);
    ekf3.getPosNE(pos_ne);
    ekf3.getPosD(pos_d);
    ekf3.getGyroBias(-1, gyro_bias);
    ekf3.getAccelBias(-1, accel_bias);
    ekf3.getMagNED(mag_ned);
    ekf3.getMagXYZ(mag_xyz);
    ekf3.getEulerAngles(euler);
    ekf3.getVariances(vel_ratio, pos_ratio, hgt_ratio, mag_ratio, tas_ratio, offset);
    ekf3.getInnovations(vel_innov, pos_innov, mag_innov, tas_innov, yaw_innov);
    const float state[] = {quat.q1,      quat.q2,      quat.q3,      quat.q4,      vel.x,
                           vel.y,        vel.z,        float(pos_ne.x), float(pos_ne.y),
                           float(pos_d), gyro_bias.x,  gyro_bias.y,  gyro_bias.z,  accel_bias.x,
                           accel_bias.y, accel_bias.z, mag_ned.x,    mag_ned.y,    mag_ned.z,
                           mag_xyz.x,    mag_xyz.y,    mag_xyz.z,    euler.x,      euler.y,
                           euler.z};
    for (float v : state) {
        words[n++] = v;
    }
    for (int i = 0; i < 24; i++) {
        words[n++] = float(ekf3.core[0].P[i][i]);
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
    const float rest[] = {vel_ratio,   pos_ratio,   hgt_ratio,   mag_ratio.x, mag_ratio.y,
                          mag_ratio.z, vel_innov.x, vel_innov.y, vel_innov.z, pos_innov.x,
                          pos_innov.y, pos_innov.z, mag_innov.x, mag_innov.y, mag_innov.z,
                          tas_innov,   yaw_innov};
    for (float v : rest) {
        words[n++] = v;
    }
    if (n != WORDS) {
        printf("ERROR %d trace words, expected %d\n", n, WORDS);
        exit(2);
    }
    // The truth is not an output of the filter.
    for (int i = 0; i < WORDS; i++) {
        if (i < 49 || i >= 58) {
            fold(words[i]);
        }
    }

    const float kind_ratio[NKINDS] = {vel_ratio, pos_ratio, hgt_ratio,
                                      fmaxf(mag_ratio.x, fmaxf(mag_ratio.y, mag_ratio.z))};
    for (int k = 0; k < NKINDS; k++) {
        if (kind_ratio[k] == last_ratio[k]) {
            continue;
        }
        last_ratio[k] = kind_ratio[k];
        const bool rejected = kind_ratio[k] >= 1.0f;
        if (rejected) {
            printf("REJECT t_ms=%lu kind=%s ratio=%08lx\n", t_ms(frame), KINDS[k],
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

void trace(uint32_t frame)
{
    nav_filter_status status;
    ekf3.getFilterStatus(status);
    uint16_t faults = 0;
    ekf3.getFilterFaults(faults);
    printf("TRACE t_ms=%lu status=%05lx faults=%04x healthy=%d hash=%08lx", t_ms(frame),
           (unsigned long)status.value, unsigned(faults), int(ekf3.healthy()),
           (unsigned long)state_hash);
    for (int i = 0; i < WORDS; i++) {
        printf(" %08lx", bits(words[i]));
    }
    printf("\n");
}

void update_filter(uint32_t) { ekf3.UpdateFilter(); }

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
        if (!initialised) {
            initialised = ekf3.InitialiseFilter();
            if (initialised) {
                printf("INFO filter initialised at frame %lu\n", (unsigned long)frame);
            }
            continue;
        }
        bench_count_once(update_filter, frame);
        collect(frame);
        if (frame % TRACE_EVERY == 0) {
            trace(frame);
        }
    }
    if (!initialised) {
        printf("ERROR the filter never initialised\n");
        exit(2);
    }
    printf("END frames=%lu hash=%08lx\n", (unsigned long)frame, (unsigned long)state_hash);
    for (int p = 0; p < 3; p++) {
        for (int k = 0; k < NKINDS; k++) {
            const Innov &in = innov[p][k];
            printf("INNOV phase=%s kind=%s events=%lu rejected=%lu ratio_max=%08lx\n",
                   PHASES[p].name, KINDS[k], (unsigned long)in.events,
                   (unsigned long)in.rejected, bits(in.ratio_max));
        }
    }
    if (libm_diff_report) {
        libm_diff_report();
    }
}
