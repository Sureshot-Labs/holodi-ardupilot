// ArduPilot's EKF3 (NavEKF3, unmodified) flown through a simulated quadcopter
// flight. Every NavEKF3::UpdateFilter() call, one per 400 Hz main-loop frame,
// is measured on its own.
//
// Output:
//   STATE t_ms=<ms> ...  filter status and error against the true trajectory
//   EKF phase=<p> ...    statistics of UpdateFilter() in that phase, in the
//                        platform's unit: instructions in QEMU, timer ticks
//                        on a board (see ../../../../dabao)

// ArduPilot poisons the double-precision libm names unless this is set.
#define AP_MATH_ALLOW_DOUBLE_FUNCTIONS 1

#include <AP_DAL/AP_DAL.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_NavEKF3/AP_NavEKF3.h>
#include <AP_NavEKF3/AP_NavEKF3_core.h>

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "scenario.h"

extern "C" {
#include "bench.h"
#include "bench_platform.h"

#ifdef __riscv
typedef void (*init_fn)(void);
extern init_fn __init_array_start[];
extern init_fn __init_array_end[];
#endif
}

namespace {

const uint32_t MAX_FRAMES = uint32_t(SCENARIO_END_S * SCENARIO_LOOP_HZ);

NavEKF3 ekf3;
uint32_t samples[MAX_FRAMES];

struct phase {
    const char *name;
    double from_s;
    double to_s;
};

// "ground" starts once the filter is aligned and uses GPS.
const phase PHASES[] = {
    {"ground", 45.0, SCENARIO_ARM_S},
    {"climb", SCENARIO_TAKEOFF_S, SCENARIO_MANOEUVRE_S},
    {"manoeuvre", SCENARIO_MANOEUVRE_S, SCENARIO_END_S},
};

void update_filter(uint32_t) { ekf3.UpdateFilter(); }

int compare_u32(const void *a, const void *b)
{
    const uint32_t x = *static_cast<const uint32_t *>(a);
    const uint32_t y = *static_cast<const uint32_t *>(b);
    return x < y ? -1 : (x > y ? 1 : 0);
}

void report_phase(const phase &p)
{
    const uint32_t first = uint32_t(p.from_s * SCENARIO_LOOP_HZ);
    const uint32_t count = uint32_t(p.to_s * SCENARIO_LOOP_HZ) - first;
    uint32_t *sorted = static_cast<uint32_t *>(malloc(count * sizeof(uint32_t)));
    if (sorted == nullptr) {
        printf("ERROR out of memory in report_phase\n");
        exit(2);
    }
    uint64_t sum = 0;
    for (uint32_t i = 0; i < count; i++) {
        sorted[i] = samples[first + i];
        sum += sorted[i];
    }
    qsort(sorted, count, sizeof(uint32_t), compare_u32);
    // Calls that cost more than half of the most expensive one.
    uint32_t heavy = 0;
    while (heavy < count && sorted[count - 1 - heavy] > sorted[count - 1] / 2) {
        heavy++;
    }
    printf("EKF phase=%s calls=%lu insn_mean=%lu insn_p50=%lu insn_p90=%lu insn_p99=%lu "
           "insn_max=%lu heavy_calls=%lu insn_per_s=%lu\n",
           p.name, (unsigned long)count, (unsigned long)(sum / count),
           (unsigned long)sorted[count / 2], (unsigned long)sorted[count - 1 - count / 10],
           (unsigned long)sorted[count - 1 - count / 100], (unsigned long)sorted[count - 1],
           (unsigned long)heavy, (unsigned long)(sum / uint64_t(p.to_s - p.from_s)));
    free(sorted);
}

double wrap_pi(double angle)
{
    const double pi = 3.14159265358979323846;
    while (angle > pi) {
        angle -= 2.0 * pi;
    }
    while (angle < -pi) {
        angle += 2.0 * pi;
    }
    return angle;
}

long rounded(double value) { return long(value < 0.0 ? value - 0.5 : value + 0.5); }

void report_state(uint32_t frame)
{
    scenario_truth truth;
    scenario_truth_at(frame, truth);

    Vector2p pos_ne;
    postype_t pos_d = 0;
    Vector3f vel;
    Vector3f euler;
    const bool have_pos = ekf3.getPosNE(pos_ne) && ekf3.getPosD(pos_d);
    ekf3.getVelNED(vel);
    ekf3.getEulerAngles(euler);
    nav_filter_status status;
    ekf3.getFilterStatus(status);

    const double dn = double(pos_ne.x) - truth.pos_ned[0];
    const double de = double(pos_ne.y) - truth.pos_ned[1];
    const double dd = double(pos_d) - truth.pos_ned[2];
    const double dvn = double(vel.x) - truth.vel_ned[0];
    const double dve = double(vel.y) - truth.vel_ned[1];
    const double dvd = double(vel.z) - truth.vel_ned[2];
    // Integers only: the board's printf has no floating-point support.
    const double to_mdeg = 57295.77951308232;
    printf("STATE t_ms=%lu healthy=%d have_pos=%d status=0x%05lx pos_err_mm=%ld vel_err_mms=%ld "
           "roll_err_mdeg=%ld pitch_err_mdeg=%ld yaw_err_mdeg=%ld\n",
           (unsigned long)(uint64_t(frame) * 1000u / SCENARIO_LOOP_HZ), int(ekf3.healthy()),
           int(have_pos), (unsigned long)status.value,
           rounded(sqrt(dn * dn + de * de + dd * dd) * 1000.0),
           rounded(sqrt(dvn * dvn + dve * dve + dvd * dvd) * 1000.0),
           rounded(wrap_pi(double(euler.x) - truth.euler[0]) * to_mdeg),
           rounded(wrap_pi(double(euler.y) - truth.euler[1]) * to_mdeg),
           rounded(wrap_pi(double(euler.z) - truth.euler[2]) * to_mdeg));
}

}

extern "C" void bench_main(void)
{
#ifdef __riscv
    // The harness startup code is C and does not run C++ constructors.
    for (init_fn *fn = __init_array_start; fn != __init_array_end; fn++) {
        (*fn)();
    }
#endif
    printf("INFO bench=ekf3 loop_hz=%u cores=1 ekf_double=%d postype_double=%d counts=%d\n",
           SCENARIO_LOOP_HZ, int(HAL_WITH_EKF_DOUBLE), int(HAL_WITH_POSTYPE_DOUBLE),
           bench_platform_counts);

    // The instance EKF3 reads from (it creates the singleton on first use).
    AP_DAL &dal = AP::dal();
    bool initialised = false;
    uint32_t frame = 0;
    for (; scenario_feed(dal, frame); frame++) {
        if (!initialised) {
            initialised = ekf3.InitialiseFilter();
            if (initialised) {
                printf("INFO filter initialised at frame %lu, core size %lu bytes\n",
                       (unsigned long)frame, (unsigned long)sizeof(NavEKF3_core));
            }
            continue;
        }
        samples[frame] = bench_count_once(update_filter, frame);
        if (frame % (5u * SCENARIO_LOOP_HZ) == 0) {
            report_state(frame);
        }
    }
    report_state(frame - 1);

    if (!initialised) {
        printf("ERROR the filter never initialised\n");
        exit(2);
    }
    for (const phase &p : PHASES) {
        report_phase(p);
    }
}
