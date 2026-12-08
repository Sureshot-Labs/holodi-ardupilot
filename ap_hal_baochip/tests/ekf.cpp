// ArduPilot's EKF3 on the simulated flight, as in harness/benches/ardupilot/ekf3.

// ArduPilot poisons the double-precision libm names unless this is set.
#define AP_MATH_ALLOW_DOUBLE_FUNCTIONS 1

#include "ekf.h"

#include <AP_DAL/AP_DAL.h>
#include <AP_NavEKF3/AP_NavEKF3.h>

#include <math.h>
#include <stdio.h>

#include "scenario.h"

namespace {

NavEKF3 ekf3;
bool initialised;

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

}

bool ekf_feed(uint32_t frame) { return scenario_feed(AP::dal(), frame); }

bool ekf_initialised() { return initialised; }

void ekf_step(uint32_t frame)
{
    if (initialised) {
        ekf3.UpdateFilter();
        return;
    }
    initialised = ekf3.InitialiseFilter();
    if (initialised) {
        printf("LOOP ekf_initialised frame=%lu\n", (unsigned long)frame);
    }
}

// Same line as the ekf3 benchmark prints, so the two can be compared.
void ekf_report_state(uint32_t frame)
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
