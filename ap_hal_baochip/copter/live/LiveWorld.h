// The simulated world of the live cases (build.sh copter-ramwide-gcs): a
// closed loop. The quadcopter model of QuadModel.h is driven by the motor
// outputs ArduPilot writes, and what it does is what the simulated IMU,
// compass, barometer and GPS receiver of SimSensors.cpp and SimWorld.cpp
// report. Nothing is prescribed: the vehicle stays on the ground until
// ArduPilot flies it.
//
// The model advances once per IMU sample, in the HAL's 1 kHz timer thread
// and in the vehicle's own time, so its cost is part of the processor load
// (cost() says how much).
#pragma once

#include <stdint.h>

namespace Live {

// Registers the world's step with the timer thread. Call before the
// simulated IMU registers its sampling, so that each sample is the step's.
void world_start();

// The true state, for the log.
struct Truth {
    float position_m[3];
    float velocity_ms[3];
    // roll, pitch, yaw
    float euler_rad[3];
    bool on_ground;
};
void truth(Truth &out);

// Position and velocity as they were `age_ms` ago (to within 20 ms), for
// the GPS receiver. False until the world is that old.
bool state_before(uint32_t age_ms, double position_m[3], double velocity_ms[3]);

// Steps taken and the processor time they took, in ticks of the port's timer.
struct Cost {
    uint32_t steps;
    uint64_t ticks;
};
void cost(Cost &out);

}
