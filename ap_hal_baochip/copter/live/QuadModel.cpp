// See QuadModel.h.

#include "QuadModel.h"

#include <math.h>

namespace {

// The rotation matrix is made orthonormal again every this many steps.
const uint32_t RENORMALISE_STEPS = 32;

// ArduPilot's quad X mixer: which way each motor turns the body.
const float ROLL_SIGN[4] = {-1.0f, 1.0f, 1.0f, -1.0f};
const float PITCH_SIGN[4] = {1.0f, -1.0f, 1.0f, -1.0f};
const float YAW_SIGN[4] = {1.0f, 1.0f, -1.0f, -1.0f};

// The thrust ArduPilot asked for with this output: the inverse of
// AP_Motors' spin range and thrust curve.
float commanded_thrust(uint16_t pwm_us)
{
    const float throttle = (float(pwm_us) - Quad::PWM_MIN_US) * (1.0f / Quad::PWM_RANGE_US);
    float actuator = (throttle - Quad::SPIN_MIN) * (1.0f / (Quad::SPIN_MAX - Quad::SPIN_MIN));
    if (actuator <= 0.0f) {
        return 0.0f;
    }
    if (actuator > 1.0f) {
        actuator = 1.0f;
    }
    return actuator * ((1.0f - Quad::THRUST_EXPO) + Quad::THRUST_EXPO * actuator);
}

void set_level(Quad::State &state, float yaw_rad)
{
    const float c = cosf(yaw_rad);
    const float s = sinf(yaw_rad);
    const float level[9] = {c, -s, 0.0f, s, c, 0.0f, 0.0f, 0.0f, 1.0f};
    for (int i = 0; i < 9; i++) {
        state.rotation[i] = level[i];
    }
}

// The vehicle stands on the ground: level, at rest, heading kept.
void land(Quad::State &state)
{
    set_level(state, atan2f(state.rotation[3], state.rotation[0]));
    for (int i = 0; i < 3; i++) {
        state.rate[i] = 0.0f;
        state.velocity[i] = 0.0f;
    }
    state.position[2] = 0.0f;
    state.on_ground = true;
}

// R = R * (I + skew(angle)): a small rotation about the body axes.
void rotate(float r[9], const float angle[3])
{
    for (int row = 0; row < 9; row += 3) {
        const float x = r[row];
        const float y = r[row + 1];
        const float z = r[row + 2];
        r[row] = x + y * angle[2] - z * angle[1];
        r[row + 1] = y + z * angle[0] - x * angle[2];
        r[row + 2] = z + x * angle[1] - y * angle[0];
    }
}

// Rows made orthogonal and of length one again (as AP_Math's Matrix3::normalize).
void renormalise(float r[9])
{
    const float error = r[0] * r[3] + r[1] * r[4] + r[2] * r[5];
    float a[3];
    float b[3];
    for (int i = 0; i < 3; i++) {
        a[i] = r[i] - 0.5f * error * r[3 + i];
        b[i] = r[3 + i] - 0.5f * error * r[i];
    }
    const float c[3] = {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2],
                        a[0] * b[1] - a[1] * b[0]};
    const float *rows[3] = {a, b, c};
    for (int row = 0; row < 3; row++) {
        const float *v = rows[row];
        const float scale = 1.0f / sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
        for (int i = 0; i < 3; i++) {
            r[3 * row + i] = v[i] * scale;
        }
    }
}

}

namespace Quad {

void reset(State &state, float yaw_rad)
{
    state = {};
    set_level(state, yaw_rad);
    state.on_ground = true;
}

void step(State &state, const uint16_t pwm_us[4], bool armed, float dt_s, Imu &imu)
{
    if (dt_s > MAX_STEP_S) {
        dt_s = MAX_STEP_S;
    }
    state.steps++;
    float lag = dt_s * (1.0f / MOTOR_LAG_S);
    if (lag > 1.0f) {
        lag = 1.0f;
    }
    float thrust = 0.0f;
    float torque[3] = {0.0f, 0.0f, 0.0f};
    for (int i = 0; i < 4; i++) {
        const float wanted = armed ? commanded_thrust(pwm_us[i]) : 0.0f;
        state.motor[i] += (wanted - state.motor[i]) * lag;
        thrust += state.motor[i];
        torque[0] += ROLL_SIGN[i] * state.motor[i];
        torque[1] += PITCH_SIGN[i] * state.motor[i];
        torque[2] += YAW_SIGN[i] * state.motor[i];
    }
    // Thrust acts along -z of the body.
    const float thrust_mss = thrust * (0.25f * MAX_THRUST_MSS);
    const float *r = state.rotation;
    float accel[3];
    for (int i = 0; i < 3; i++) {
        accel[i] = -r[3 * i + 2] * thrust_mss - DRAG_PER_S * state.velocity[i];
    }
    accel[2] += GRAVITY_ACCEL;

    if (state.on_ground && accel[2] >= 0.0f) {
        // Not enough thrust to lift off: the ground carries the rest.
        imu.gyro[0] = imu.gyro[1] = imu.gyro[2] = 0.0f;
        imu.accel[0] = imu.accel[1] = 0.0f;
        imu.accel[2] = -GRAVITY_ACCEL;
        return;
    }
    state.on_ground = false;

    float angle[3];
    for (int i = 0; i < 3; i++) {
        const float gain = i == 2 ? YAW_RADSS : ROLL_PITCH_RADSS;
        state.rate[i] += (gain * torque[i] - SPIN_DRAG_PER_S * state.rate[i]) * dt_s;
        angle[i] = state.rate[i] * dt_s;
        imu.gyro[i] = state.rate[i];
    }
    // Specific force: thrust and drag, without gravity, in body axes.
    const float drag[3] = {-DRAG_PER_S * state.velocity[0], -DRAG_PER_S * state.velocity[1],
                           -DRAG_PER_S * state.velocity[2]};
    to_body(state, drag, imu.accel);
    imu.accel[2] -= thrust_mss;

    rotate(state.rotation, angle);
    if (state.steps % RENORMALISE_STEPS == 0) {
        renormalise(state.rotation);
    }
    for (int i = 0; i < 3; i++) {
        state.velocity[i] += accel[i] * dt_s;
        state.position[i] += state.velocity[i] * dt_s;
    }
    if (state.position[2] >= 0.0f) {
        land(state);
    }
}

void to_body(const State &state, const float world[3], float body[3])
{
    const float *r = state.rotation;
    for (int i = 0; i < 3; i++) {
        body[i] = r[i] * world[0] + r[3 + i] * world[1] + r[6 + i] * world[2];
    }
}

void euler(const State &state, float angles[3])
{
    const float *r = state.rotation;
    angles[0] = atan2f(r[7], r[8]);
    angles[1] = -asinf(r[6] < -1.0f ? -1.0f : (r[6] > 1.0f ? 1.0f : r[6]));
    angles[2] = atan2f(r[3], r[0]);
}

}
