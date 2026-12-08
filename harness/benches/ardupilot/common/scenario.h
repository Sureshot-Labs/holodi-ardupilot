// Simulated flight that feeds the EKF: truth trajectory and sensor samples.
#pragma once

#include <stdint.h>

#include <AP_DAL/AP_DAL.h>

// Main-loop rate of ArduCopter; one EKF update per frame.
#define SCENARIO_LOOP_HZ 400u
#define SCENARIO_FRAME_US (1000000u / SCENARIO_LOOP_HZ)

// EKF3 starts using GPS about 40 s after start-up, once it has learned the
// gyro bias; ArduCopter refuses to arm before that.
#define SCENARIO_ARM_S 60.0
#define SCENARIO_TAKEOFF_S 62.0
#define SCENARIO_MANOEUVRE_S 70.0
#define SCENARIO_END_S 110.0

struct scenario_truth {
    double pos_ned[3];
    double vel_ned[3];
    double euler[3];      // roll, pitch, yaw in rad
    double body_rates[3]; // gyro, rad/s
    double thrust_accel;  // accelerometer reading along -z body, m/s^2
};

// Clock seen by ArduPilot (AP_HAL::micros64 and friends).
uint64_t scenario_time_us(void);

// Writes the sensor data of frame `frame` (0, 1, ...) into the DAL, in the
// order a replay log holds it. Returns false after the last frame.
bool scenario_feed(AP_DAL &dal, uint32_t frame);

void scenario_truth_at(uint32_t frame, scenario_truth &truth);

// Sets the clock to frame `frame` without feeding sensors.
void scenario_set_time(uint32_t frame);
