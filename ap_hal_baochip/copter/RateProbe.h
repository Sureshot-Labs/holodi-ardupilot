// Measures the path from a gyro sample to the motor outputs of the whole
// vehicle, whichever thread runs the rate controller: the main loop, or
// Copter's rate thread (FSTRATE_ENABLE, ArduCopter/rate_thread.cpp).
//
// It stands between the vehicle and the HAL's motor output driver and sees
// every push(); the simulated IMU tells it about every gyro sample. Nothing
// in ArduPilot is changed: what the probe knows about the rate thread it
// reads from AP_InertialSensor's rate buffer.
#pragma once

#include <stdint.h>

class AP_InertialSensor;
namespace Baochip {
class RCOutput;
}

namespace RateProbe {

// Puts the probe in place of hal.rcout; it passes every call on.
void install();

// The HAL's driver behind the probe.
const Baochip::RCOutput *driver();

// From the simulated IMU's 1 kHz sampling, just before it hands its gyro
// sample to the front end.
void note_gyro_sample(const AP_InertialSensor &imu);

// From the main thread, when the front end publishes the latest gyro sample
// for the main loop.
void note_main_loop_sample();

// From the test's thread, with the clock stopped.
void begin_phase();
void end_phase(const char *name);

}
