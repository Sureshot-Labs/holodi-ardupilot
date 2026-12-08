// A small rigid-body model of a quadcopter (X frame, ArduPilot's motor
// order) for the live cases: ArduPilot's four motor outputs go in, the body
// rates and the specific force that an IMU would measure come out, and the
// attitude, velocity and position are kept for the other sensors.
//
// Single precision and no library calls in step(): the chip has no FPU, and
// the model runs once per IMU sample in the vehicle's own time. It knows
// nothing of ArduPilot or the HAL, so the host test (live/test/run.sh)
// compiles it alone.
//
// Frames: body x forward, y right, z down; world north, east, down with the
// ground at down = 0. What is left out: propeller gyroscopics, ground effect,
// wind, battery sag, a bounce at touchdown (the vehicle stops where it meets
// the ground and stands level).
#pragma once

#include <stdint.h>

namespace Quad {

const float GRAVITY_ACCEL = 9.80665f;
// ArduPilot's defaults, which the vehicle uses to turn a thrust demand into
// a motor output: MOT_SPIN_MIN, MOT_SPIN_MAX, MOT_THST_EXPO, and outputs of
// 1000 to 2000 us. The model inverts that curve, so a motor gives the thrust
// that ArduPilot asked of it.
const float SPIN_MIN = 0.15f;
const float SPIN_MAX = 0.95f;
const float THRUST_EXPO = 0.65f;
const float PWM_MIN_US = 1000.0f;
const float PWM_RANGE_US = 1000.0f;
// All four motors at full thrust accelerate the vehicle by this much: it
// hovers at 35% thrust, ArduPilot's default MOT_THST_HOVER.
const float HOVER_THRUST = 0.35f;
const float MAX_THRUST_MSS = GRAVITY_ACCEL / HOVER_THRUST;
// A motor follows its command as a first-order lag.
const float MOTOR_LAG_S = 0.03f;
// Angular acceleration per unit of thrust difference (thrust as a fraction
// of one motor's maximum, summed over the four motors with their signs).
// With ArduPilot's default rate gains the roll and pitch rate loops cross
// over near 13 rad/s and the yaw rate loop near 9 rad/s.
const float ROLL_PITCH_RADSS = 50.0f;
const float YAW_RADSS = 25.0f;
// Linear drag: deceleration per m/s, and per rad/s.
const float DRAG_PER_S = 0.35f;
const float SPIN_DRAG_PER_S = 0.5f;
// The longest step the model takes; a longer one is cut to this.
const float MAX_STEP_S = 0.005f;

struct State {
    // Thrust of each motor as a fraction of its maximum, after the lag.
    float motor[4];
    // Body rates, rad/s.
    float rate[3];
    // Body to world, row-major: world = R * body.
    float rotation[9];
    float velocity[3];
    float position[3];
    bool on_ground;
    uint32_t steps;
};

// What the IMU measures during the step: body rates and specific force.
struct Imu {
    float gyro[3];
    float accel[3];
};

// At rest on the ground at the origin, level, nose towards `yaw_rad`.
void reset(State &state, float yaw_rad);

// Advances the model by `dt_s`. `pwm_us` are ArduPilot's motor outputs 1 to
// 4 (front right, back left, front left, back right); a disarmed vehicle's
// motors give no thrust whatever the outputs say.
void step(State &state, const uint16_t pwm_us[4], bool armed, float dt_s, Imu &imu);

// A world vector (the earth's magnetic field) as the body sees it.
void to_body(const State &state, const float world[3], float body[3]);

// Roll, pitch, yaw in radians. Uses libm: for logs and tests, not per step.
void euler(const State &state, float angles[3]);

}
