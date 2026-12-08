// Control bench of harness/benches/ardupilot/control for the differential run
// of the integer libm (run.sh in this directory): ArduCopter's attitude
// controller and motor mixer (unmodified classes) on a quad X frame, run the
// way the stabilize flight mode runs them each loop, with their outputs
// printed every frame so that two builds can be compared.
//
//   TRACE frame=<n> pwm=<us>,<us>,<us>,<us> limit=<bits> <words>
//       limit: the mixer's limit flags roll, pitch, yaw, throttle lower, upper
//       (bits 0..4), which freeze the rate controllers' integrators.
//       float bits: motor mixer inputs roll, pitch, yaw, throttle (4), thrust
//       of the four motors (4), body rate targets (3), attitude target Euler
//       angles (3), true Euler angles (3), integrators of the roll, pitch and
//       yaw rate controllers (3)
//   LIBM ...   only with the counting wrappers (libm_wrap.c)

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define AP_MATH_ALLOW_DOUBLE_FUNCTIONS 1

// The benchmark writes attitude and gyro straight into the estimator's and
// the inertial sensor's result fields, which are private, and reads the motor
// thrusts, which are protected.
#define private public
#define protected public
#include <AP_AHRS/AP_AHRS.h>
#include <AP_AHRS/AP_AHRS_View.h>
#include <AP_InertialSensor/AP_InertialSensor.h>
#include <AP_Motors/AP_MotorsMatrix.h>
#undef private
#undef protected

#include <AC_AttitudeControl/AC_AttitudeControl_Multi.h>
#include <AP_Motors/AP_MotorsMatrix.h>
#include <SRV_Channel/SRV_Channel.h>

#include "bench_hal.h"
#include "scenario.h"

extern "C" {
#include "bench.h"
#include "bench_platform.h"

#ifdef __riscv
typedef void (*init_fn)(void);
extern init_fn __init_array_start[];
extern init_fn __init_array_end[];
#endif

// Linked only in the build with the counting wrappers.
void libm_diff_report(void) __attribute__((weak));
}

AP_AHRS &bench_ahrs();
AP_InertialSensor &bench_ins();

namespace {

SRV_Channels servo_channels;
AP_MotorsMatrix motors(SCENARIO_LOOP_HZ);
AP_AHRS_View *view;
AC_AttitudeControl_Multi *attitude_control;

float target_roll_rad;
float target_pitch_rad;
float target_yaw_rate_rads;
float pilot_throttle;

void flight_mode(uint32_t)
{
    motors.set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);
    attitude_control->input_euler_angle_roll_pitch_euler_rate_yaw_rad(
        target_roll_rad, target_pitch_rad, target_yaw_rate_rads);
    attitude_control->set_throttle_out(pilot_throttle, true, 0.0f);
}

void rate_controller(uint32_t)
{
    const float dt = 1.0f / SCENARIO_LOOP_HZ;
    attitude_control->set_dt_s(dt);
    motors.set_dt_s(dt);
    attitude_control->rate_controller_run();
    attitude_control->rate_controller_target_reset();
}

void motors_output(uint32_t)
{
    SRV_Channels::calc_pwm();
    servo_channels.cork();
    SRV_Channels::output_ch_all();
    motors.output();
    servo_channels.push();
}

void view_update(uint32_t) { view->update(); }

struct stage {
    const char *name;
    bench_fn fn;
    uint64_t sum;
    uint32_t max;
};

unsigned long bits(float value)
{
    uint32_t word;
    memcpy(&word, &value, sizeof word);
    return (unsigned long)word;
}

void trace(uint32_t frame, const scenario_truth &truth)
{
    const Vector3f rates = attitude_control->rate_bf_targets();
    const Vector3f target = attitude_control->get_att_target_euler_rad();
    const float words[] = {motors.get_roll(),
                           motors.get_pitch(),
                           motors.get_yaw(),
                           motors.get_throttle(),
                           motors._thrust_rpyt_out[0],
                           motors._thrust_rpyt_out[1],
                           motors._thrust_rpyt_out[2],
                           motors._thrust_rpyt_out[3],
                           rates.x,
                           rates.y,
                           rates.z,
                           target.x,
                           target.y,
                           target.z,
                           float(truth.euler[0]),
                           float(truth.euler[1]),
                           float(truth.euler[2]),
                           attitude_control->get_rate_roll_pid().get_i(),
                           attitude_control->get_rate_pitch_pid().get_i(),
                           attitude_control->get_rate_yaw_pid().get_i()};
    const unsigned limit = unsigned(motors.limit.roll) | unsigned(motors.limit.pitch) << 1 |
                           unsigned(motors.limit.yaw) << 2 |
                           unsigned(motors.limit.throttle_lower) << 3 |
                           unsigned(motors.limit.throttle_upper) << 4;
    printf("TRACE frame=%lu pwm=%u,%u,%u,%u limit=%02x", (unsigned long)frame, bench_pwm_us[0],
           bench_pwm_us[1], bench_pwm_us[2], bench_pwm_us[3], limit);
    for (float word : words) {
        printf(" %08lx", bits(word));
    }
    printf("\n");
}

stage STAGES[] = {
    {"ahrs_view_update", view_update, 0, 0},
    {"flight_mode_stabilize", flight_mode, 0, 0},
    {"rate_controller", rate_controller, 0, 0},
    {"motors_output", motors_output, 0, 0},
};

}

extern "C" void bench_main(void)
{
#ifdef __riscv
    // The harness startup code is C and does not run C++ constructors.
    for (init_fn *fn = __init_array_start; fn != __init_array_end; fn++) {
        (*fn)();
    }
#endif
    printf("INFO bench=ap_control loop_hz=%u frame=quad_x counts=%d\n", SCENARIO_LOOP_HZ,
           bench_platform_counts);

    AP_AHRS &ahrs = bench_ahrs();
    AP_InertialSensor &ins = bench_ins();
    view = new AP_AHRS_View(ahrs, ROTATION_NONE);
    attitude_control = new AC_AttitudeControl_Multi(*view, motors);

    motors.init(AP_Motors::MOTOR_FRAME_QUAD, AP_Motors::MOTOR_FRAME_TYPE_X);
    motors.set_update_rate(490);
    motors.armed(true);
    motors.set_interlock(true);
    attitude_control->parameter_sanity_check();

    // Two unmeasured seconds first: the motors spool up from ground idle.
    const uint32_t first = uint32_t(SCENARIO_MANOEUVRE_S * SCENARIO_LOOP_HZ);
    const uint32_t last = uint32_t(SCENARIO_END_S * SCENARIO_LOOP_HZ);
    const uint32_t warm_up = 2u * SCENARIO_LOOP_HZ;
    uint32_t pwm_min = 0xFFFFu;
    uint32_t pwm_max = 0;
    uint32_t pwm_hash = 2166136261u;
    for (uint32_t frame = first - warm_up; frame < last; frame++) {
        scenario_set_time(frame);
        scenario_truth truth;
        scenario_truth_at(frame, truth);

        // Estimator and gyro results as the attitude estimator would leave them.
        Matrix3f rotation;
        rotation.from_euler(float(truth.euler[0]), float(truth.euler[1]), float(truth.euler[2]));
        ahrs.state.dcm_matrix = rotation;
        const Vector3f gyro(float(truth.body_rates[0]), float(truth.body_rates[1]),
                            float(truth.body_rates[2]));
        ahrs.state.gyro_estimate = gyro;
        ins._gyro[0] = gyro;

        // The pilot asks for where the vehicle will be a quarter second ahead.
        scenario_truth ahead;
        scenario_truth_at(frame + SCENARIO_LOOP_HZ / 4u, ahead);
        target_roll_rad = float(ahead.euler[0]);
        target_pitch_rad = float(ahead.euler[1]);
        target_yaw_rate_rads = float(truth.body_rates[2]);
        pilot_throttle = 0.4f + 0.1f * float(sin(double(frame) * 0.01));

        // ArduCopter's pre-takeoff check releases the motors once they idle.
        motors.set_spoolup_block(false);

        const bool measured = frame >= first;
        for (stage &s : STAGES) {
            const uint32_t count = bench_count_once(s.fn, frame);
            if (!measured) {
                continue;
            }
            s.sum += count;
            if (count > s.max) {
                s.max = count;
            }
        }
        trace(frame, truth);
        if (!measured) {
            continue;
        }
        for (uint8_t i = 0; i < 4; i++) {
            // FNV-1a over every motor command of the measured flight.
            pwm_hash = (pwm_hash ^ bench_pwm_us[i]) * 16777619u;
            if (bench_pwm_us[i] < pwm_min) {
                pwm_min = bench_pwm_us[i];
            }
            if (bench_pwm_us[i] > pwm_max) {
                pwm_max = bench_pwm_us[i];
            }
        }
    }

    const uint32_t calls = last - first;
    uint64_t total = 0;
    for (const stage &s : STAGES) {
        printf("STAT name=%s calls=%lu insn_mean=%lu insn_max=%lu\n", s.name, (unsigned long)calls,
               (unsigned long)(s.sum / calls), (unsigned long)s.max);
        total += s.sum;
    }
    printf("STAT name=control_total calls=%lu insn_mean=%lu insn_per_s=%lu\n", (unsigned long)calls,
           (unsigned long)(total / calls), (unsigned long)(total / calls * SCENARIO_LOOP_HZ));
    // Integers only: the board's printf has no floating-point support.
    printf("OUT spool_state=%d armed=%d interlock=%d throttle_milli=%ld roll_milli=%ld "
           "pitch_milli=%ld yaw_milli=%ld\n",
           int(motors.get_spool_state()), int(motors.armed()), int(motors.get_interlock()),
           long(motors.get_throttle() * 1000.0f), long(motors.get_roll() * 1000.0f),
           long(motors.get_pitch() * 1000.0f), long(motors.get_yaw() * 1000.0f));
    printf("OUT motor_pwm_us min=%lu max=%lu last=%u,%u,%u,%u hash=0x%08lx\n",
           (unsigned long)pwm_min, (unsigned long)pwm_max, bench_pwm_us[0], bench_pwm_us[1],
           bench_pwm_us[2], bench_pwm_us[3], (unsigned long)pwm_hash);
    if (libm_diff_report) {
        libm_diff_report();
    }
}
