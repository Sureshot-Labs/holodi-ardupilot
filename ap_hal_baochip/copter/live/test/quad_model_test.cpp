// Host test of live/QuadModel.cpp: signs, equilibrium, ground contact and the
// consistency of what the IMU reads with how the vehicle moves.

#include <math.h>
#include <stdio.h>

#include "QuadModel.h"

namespace {

const float DT_S = 0.001f;
int failures;

#define CHECK(condition)                                                    \
    do {                                                                    \
        if (!(condition)) {                                                 \
            printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #condition);      \
            failures++;                                                     \
        }                                                                   \
    } while (0)

// The output with which ArduPilot asks one motor for `thrust` (0..1).
uint16_t pwm_for(float thrust)
{
    const float e = Quad::THRUST_EXPO;
    const float actuator = (-(1.0f - e) + sqrtf((1.0f - e) * (1.0f - e) + 4.0f * e * thrust)) /
                           (2.0f * e);
    const float throttle = Quad::SPIN_MIN + (Quad::SPIN_MAX - Quad::SPIN_MIN) * actuator;
    return uint16_t(lrintf(Quad::PWM_MIN_US + Quad::PWM_RANGE_US * throttle));
}

struct Flight {
    Quad::State state;
    Quad::Imu imu;
    uint16_t pwm[4];
    bool armed = true;

    Flight() { Quad::reset(state, 0.0f); }
    void all(float thrust)
    {
        for (uint16_t &output : pwm) {
            output = pwm_for(thrust);
        }
    }
    void run(float seconds, float dt_s = DT_S)
    {
        for (float t = 0.0f; t < seconds; t += dt_s) {
            Quad::step(state, pwm, armed, dt_s, imu);
        }
    }
    // Up to 5 m and then hovering there, nearly at rest.
    void climb_and_hover()
    {
        all(0.5f);
        while (state.position[2] > -5.0f) {
            run(DT_S);
        }
        all(Quad::HOVER_THRUST);
        run(15.0f);
    }
};

void test_rest()
{
    Flight f;
    f.armed = false;
    f.all(1.0f);
    f.run(1.0f);
    CHECK(f.state.on_ground);
    CHECK(f.state.position[2] == 0.0f);
    CHECK(f.imu.gyro[0] == 0.0f && f.imu.gyro[1] == 0.0f && f.imu.gyro[2] == 0.0f);
    CHECK(f.imu.accel[0] == 0.0f && f.imu.accel[1] == 0.0f);
    CHECK(fabsf(f.imu.accel[2] + Quad::GRAVITY_ACCEL) < 1e-4f);
    // Armed at ground idle (MOT_SPIN_ARM, below MOT_SPIN_MIN): no thrust either.
    f.armed = true;
    for (uint16_t &output : f.pwm) {
        output = 1100;
    }
    f.run(1.0f);
    CHECK(f.state.on_ground);
    CHECK(f.state.motor[0] == 0.0f);
}

void test_hover_thrust()
{
    Flight below;
    below.all(Quad::HOVER_THRUST * 0.97f);
    below.run(2.0f);
    CHECK(below.state.on_ground);

    Flight above;
    above.all(Quad::HOVER_THRUST * 1.03f);
    above.run(2.0f);
    CHECK(!above.state.on_ground);
    CHECK(above.state.position[2] < -0.1f);

    Flight f;
    f.climb_and_hover();
    CHECK(fabsf(f.state.velocity[2]) < 0.05f);
    CHECK(fabsf(f.imu.accel[2] + Quad::GRAVITY_ACCEL) < 0.05f);
    CHECK(fabsf(f.state.position[0]) < 1e-3f && fabsf(f.state.position[1]) < 1e-3f);
}

void test_full_thrust()
{
    Flight f;
    f.all(1.0f);
    f.run(0.5f);
    // After the motor lag the specific force is the full thrust, less drag.
    CHECK(f.imu.accel[2] < -0.9f * Quad::MAX_THRUST_MSS);
    CHECK(f.imu.accel[2] > -1.01f * Quad::MAX_THRUST_MSS);
    CHECK(f.state.motor[0] > 0.99f && f.state.motor[0] <= 1.0f);
    // An output above the range gives no more than full thrust.
    for (uint16_t &output : f.pwm) {
        output = 2200;
    }
    f.run(0.5f);
    CHECK(f.state.motor[0] <= 1.0f);
}

// More thrust on `strong` (motor numbers 1..4) for a moment: which way the
// body turns and then drifts.
Flight nudge(int strong_a, int strong_b)
{
    Flight f;
    f.climb_and_hover();
    f.pwm[strong_a - 1] = pwm_for(Quad::HOVER_THRUST + 0.02f);
    f.pwm[strong_b - 1] = pwm_for(Quad::HOVER_THRUST + 0.02f);
    for (int i = 0; i < 4; i++) {
        if (i != strong_a - 1 && i != strong_b - 1) {
            f.pwm[i] = pwm_for(Quad::HOVER_THRUST - 0.02f);
        }
    }
    f.run(0.1f);
    return f;
}

void test_signs()
{
    float angles[3];
    // Left motors (back left 2, front left 3): roll right, drift east.
    Flight roll = nudge(2, 3);
    CHECK(roll.imu.gyro[0] > 0.1f);
    CHECK(fabsf(roll.imu.gyro[1]) < 1e-3f && fabsf(roll.imu.gyro[2]) < 1e-3f);
    roll.all(Quad::HOVER_THRUST);
    roll.run(0.3f);
    Quad::euler(roll.state, angles);
    CHECK(angles[0] > 0.02f);
    CHECK(roll.state.velocity[1] > 0.0f);
    CHECK(fabsf(roll.state.velocity[0]) < 1e-3f);

    // Front motors (front right 1, front left 3): nose up, drift backwards.
    Flight pitch = nudge(1, 3);
    CHECK(pitch.imu.gyro[1] > 0.1f);
    CHECK(fabsf(pitch.imu.gyro[0]) < 1e-3f && fabsf(pitch.imu.gyro[2]) < 1e-3f);
    pitch.all(Quad::HOVER_THRUST);
    pitch.run(0.3f);
    Quad::euler(pitch.state, angles);
    CHECK(angles[1] > 0.02f);
    CHECK(pitch.state.velocity[0] < 0.0f);

    // The motors ArduPilot calls counter-clockwise (1 and 2): yaw to the right.
    Flight yaw = nudge(1, 2);
    CHECK(yaw.imu.gyro[2] > 0.05f);
    CHECK(fabsf(yaw.imu.gyro[0]) < 1e-3f && fabsf(yaw.imu.gyro[1]) < 1e-3f);
    yaw.all(Quad::HOVER_THRUST);
    yaw.run(0.3f);
    Quad::euler(yaw.state, angles);
    CHECK(angles[2] > 0.01f);
    CHECK(fabsf(angles[0]) < 1e-3f && fabsf(angles[1]) < 1e-3f);
}

void test_rotation_stays_orthonormal()
{
    Flight f;
    f.all(1.0f);
    f.run(3.0f);
    // Two seconds of tumbling, high above the ground.
    f.pwm[0] = pwm_for(0.9f);
    f.pwm[1] = pwm_for(0.95f);
    f.run(2.0f);
    CHECK(!f.state.on_ground);
    CHECK(fabsf(f.state.rate[0]) > 2.0f);
    const float *r = f.state.rotation;
    for (int a = 0; a < 3; a++) {
        for (int b = 0; b < 3; b++) {
            float dot = 0.0f;
            for (int i = 0; i < 3; i++) {
                dot += r[3 * a + i] * r[3 * b + i];
            }
            CHECK(fabsf(dot - (a == b ? 1.0f : 0.0f)) < 2e-3f);
        }
    }
}

void test_landing()
{
    Flight f;
    f.climb_and_hover();
    f.pwm[1] = pwm_for(Quad::HOVER_THRUST + 0.01f);
    f.run(0.2f);
    f.armed = false;
    f.run(5.0f);
    CHECK(f.state.on_ground);
    CHECK(f.state.position[2] == 0.0f);
    CHECK(f.state.velocity[0] == 0.0f && f.state.velocity[2] == 0.0f);
    float angles[3];
    Quad::euler(f.state, angles);
    CHECK(fabsf(angles[0]) < 1e-6f && fabsf(angles[1]) < 1e-6f);
    CHECK(fabsf(f.imu.accel[2] + Quad::GRAVITY_ACCEL) < 1e-4f);
    // And it takes off again.
    f.armed = true;
    f.all(0.5f);
    f.run(1.0f);
    CHECK(!f.state.on_ground);
}

// What an estimator does with the IMU: the specific force turned to the
// world, plus gravity, integrated, must give the model's own velocity.
void test_imu_matches_motion()
{
    Flight f;
    f.climb_and_hover();
    f.pwm[1] = pwm_for(Quad::HOVER_THRUST + 0.015f);
    f.pwm[2] = pwm_for(Quad::HOVER_THRUST + 0.02f);
    f.pwm[0] = pwm_for(Quad::HOVER_THRUST - 0.01f);
    double velocity[3] = {f.state.velocity[0], f.state.velocity[1], f.state.velocity[2]};
    for (int n = 0; n < 1500; n++) {
        const Quad::State before = f.state;
        Quad::step(f.state, f.pwm, true, DT_S, f.imu);
        for (int i = 0; i < 3; i++) {
            double world = 0.0;
            for (int j = 0; j < 3; j++) {
                world += double(before.rotation[3 * i + j]) * double(f.imu.accel[j]);
            }
            velocity[i] += (world + (i == 2 ? double(Quad::GRAVITY_ACCEL) : 0.0)) * double(DT_S);
        }
    }
    CHECK(!f.state.on_ground);
    for (int i = 0; i < 3; i++) {
        CHECK(fabs(velocity[i] - double(f.state.velocity[i])) < 0.01);
    }
}

void test_long_step_is_cut()
{
    Flight f;
    f.all(1.0f);
    f.run(0.2f);
    const float before = f.state.position[2];
    const float speed = f.state.velocity[2];
    Quad::step(f.state, f.pwm, true, 10.0f, f.imu);
    // No more than MAX_STEP_S of motion, at an acceleration below full thrust.
    const float most = (fabsf(speed) + Quad::MAX_THRUST_MSS * Quad::MAX_STEP_S) * Quad::MAX_STEP_S;
    CHECK(fabsf(f.state.position[2] - before) <= most);
}

void test_to_body()
{
    Quad::State state;
    Quad::reset(state, float(M_PI) / 2.0f);
    // Nose to the east: north is on the left (-y of the body).
    const float north[3] = {1.0f, 0.0f, 0.0f};
    float body[3];
    Quad::to_body(state, north, body);
    CHECK(fabsf(body[0]) < 1e-6f && fabsf(body[1] + 1.0f) < 1e-6f && fabsf(body[2]) < 1e-6f);
    float angles[3];
    Quad::euler(state, angles);
    CHECK(fabsf(angles[2] - float(M_PI) / 2.0f) < 1e-6f);
}

}

int main()
{
    test_rest();
    test_hover_thrust();
    test_full_thrust();
    test_signs();
    test_rotation_stays_orthonormal();
    test_landing();
    test_imu_matches_motion();
    test_long_step_is_cut();
    test_to_body();
    if (failures != 0) {
        printf("quad model: %d checks failed\n", failures);
        return 1;
    }
    printf("quad model: all checks passed\n");
    return 0;
}
